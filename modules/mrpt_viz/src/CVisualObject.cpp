/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/

#include <mrpt/containers/yaml.h>
#include <mrpt/math/TPose3D.h>
#include <mrpt/math/utils.h>
#include <mrpt/poses/CPoint2D.h>
#include <mrpt/poses/CPoint3D.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/stl_serialization.h>
#include <mrpt/viz/CText.h>
#include <mrpt/viz/CVisualObject.h>  // Include these before windows.h!!

#include <atomic>
#include <cmath>
#include <mutex>

using namespace std;
using namespace mrpt;
using namespace mrpt::viz;

IMPLEMENTS_VIRTUAL_SERIALIZABLE(CVisualObject, CSerializable, mrpt::viz)

namespace
{
std::atomic<uint64_t> globalSceneChangeCount{1};
std::atomic<uint64_t> globalSceneStructureChangeCount{1};

void checkDetailMapUVScale(const mrpt::math::TPoint2Df& uvScale)
{
  ASSERTMSG_(
      std::isfinite(uvScale.x) && std::isfinite(uvScale.y) && uvScale.x > 0 && uvScale.y > 0,
      mrpt::format(
          "Detail map scale must be positive and finite, got (%f, %f)",
          static_cast<double>(uvScale.x), static_cast<double>(uvScale.y)));
}
}  // namespace

uint64_t mrpt::viz::sceneChangeCount()
{
  return globalSceneChangeCount.load(std::memory_order_acquire);
}

void mrpt::viz::notifySceneChange()
{
  globalSceneChangeCount.fetch_add(1, std::memory_order_acq_rel);
}

uint64_t mrpt::viz::sceneStructureChangeCount()
{
  return globalSceneStructureChangeCount.load(std::memory_order_acquire);
}

void mrpt::viz::notifySceneStructureChange()
{
  globalSceneStructureChangeCount.fetch_add(1, std::memory_order_acq_rel);
  notifySceneChange();
}

void CVisualObject::updateBuffersIfNeeded() const
{
  // Read the version before regenerating: a change made meanwhile will
  // trigger another regeneration next time.
  const uint64_t v = dataVersion();
  if (m_buffersVersion.value.load(std::memory_order_acquire) == v)
  {
    return;
  }
  updateBuffers();
  m_buffersVersion.value.store(v, std::memory_order_release);
}

void CVisualObject::writeToStreamRender(mrpt::serialization::CArchive& out) const
{
  std::shared_lock<std::shared_mutex> lckRead(m_stateMtx.data);
  const auto& _ = m_state;

  // MRPT 0.9.5 svn 2774 (Dec 14th 2011):
  // Added support of versioning at this level of serialization too.
  // Should have been done from the beginning, terrible mistake on my part.
  // Now, the only solution is something as ugly as this:
  //
  // For reference: In the past this started as:
  // out << m_name << (float)(m_color.R) << (float)(m_color.G) <<
  // (float)(m_color.B) << (float)(m_color.A);
  // ...

  // can't be >31 (but it would be mad getting to that situation!)
  const uint8_t serialization_version = 4;

  const bool all_scales_equal = (_.scale_x == _.scale_y && _.scale_z == _.scale_x);
  const bool all_scales_unity = (all_scales_equal && _.scale_x == 1.0f);

  const uint8_t magic_signature[2] = {
      0xFF,
      // bit7: fixed to 1 to mark this new header format
      // bit6: whether the 3 scale{x,y,z} are equal to 1.0
      // bit5: whether the 3 scale{x,y,z} are equal to each other
      static_cast<uint8_t>(
          serialization_version | (all_scales_unity ? 0xC0 : (all_scales_equal ? 0xA0 : 0x80)))};

  out << magic_signature[0] << magic_signature[1];

  // "m_name"
  const auto nameLen = static_cast<uint16_t>(_.name.size());
  out << nameLen;
  if (nameLen != 0)
  {
    out.WriteBuffer(_.name.c_str(), _.name.size());
  }

  // Color, as u8:
  out << _.color.R << _.color.G << _.color.B << _.color.A;

  // the rest of fields:
  out << static_cast<float>(_.pose.x()) << static_cast<float>(_.pose.y())
      << static_cast<float>(_.pose.z()) << static_cast<float>(_.pose.yaw())
      << static_cast<float>(_.pose.pitch()) << static_cast<float>(_.pose.roll());

  if (!all_scales_unity)
  {
    if (all_scales_equal)
    {
      out << _.scale_x;
    }
    else
    {
      out << _.scale_x << _.scale_y << _.scale_z;
    }
  }

  out << _.show_name << _.visible;
  out << _.representativePoint;                        // v1
  out << _.materialShininess << _.castShadows;         // v2
  out << _.materialSpecularExponent;                   // v3
  out << _.materialEmissive.R << _.materialEmissive.G  // v4
      << _.materialEmissive.B;
}

void CVisualObject::readFromStreamRender(mrpt::serialization::CArchive& in)
{
  // MRPT 0.9.5 svn 2774 (Dec 14th 2011):
  // See comments in CVisualObject::writeToStreamRender() for the employed
  // serialization mechanism.
  //
  // MRPT 1.9.9 (Aug 2019): Was
  // union {
  //  uint8_t magic_signature[2 + 2];
  //    (the extra 4 bytes will be used only for the old format)
  //  uint32_t magic_signature_uint32;
  //    So we can interpret the 4bytes above as a 32bit number cleanly.
  // };
  // Get rid of the "old" serialization format to avoid using "union".

  uint8_t magic_signature[2];

  in >> magic_signature[0] >> magic_signature[1];

  const bool is_new_format = (magic_signature[0] == 0xFF) && ((magic_signature[1] & 0x80) != 0);

  std::unique_lock<std::shared_mutex> lckWrite(m_stateMtx.data);
  auto& _ = m_state;

  if (is_new_format)
  {
    // NEW FORMAT:
    uint8_t serialization_version = (magic_signature[1] & 0x1F);
    const bool all_scales_unity = ((magic_signature[1] & 0x40) != 0);
    const bool all_scales_equal_but_not_unity = ((magic_signature[1] & 0x20) != 0);

    switch (serialization_version)
    {
      case 0:
      case 1:
      case 2:
      case 3:
      case 4:
      {
        // "m_name"
        uint16_t nameLen = 0;
        in >> nameLen;
        _.name.resize(nameLen);
        if (nameLen)
        {
          in.ReadBuffer(reinterpret_cast<void*>(&_.name[0]), _.name.size());
        }

        // Color, as u8:
        in >> _.color.R >> _.color.G >> _.color.B >> _.color.A;

        // the rest of fields:
        float x, y, z, yaw, pitch, roll;
        in >> x >> y >> z >> yaw >> pitch >> roll;
        _.pose.x(x);
        _.pose.y(y);
        _.pose.z(z);
        _.pose.setYawPitchRoll(yaw, pitch, roll);

        if (all_scales_unity)
          _.scale_x = _.scale_y = _.scale_z = 1;
        else
        {
          if (all_scales_equal_but_not_unity)
          {
            in >> _.scale_x;
            _.scale_y = _.scale_z = _.scale_x;
          }
          else
          {
            in >> _.scale_x >> _.scale_y >> _.scale_z;
          }
        }

        in >> _.show_name >> _.visible;
        if (serialization_version >= 1)
        {
          in >> _.representativePoint;
        }
        else
        {
          _.representativePoint = mrpt::math::TPoint3Df(0, 0, 0);
        }

        if (serialization_version >= 2)
        {
          in >> _.materialShininess >> _.castShadows;
        }
        else
        {
          // default
          _.materialShininess = 0.2f;
          _.castShadows = true;
        }

        if (serialization_version >= 3)
        {
          in >> _.materialSpecularExponent;
        }
        else
        {
          _.materialSpecularExponent = 32.0f;
        }

        if (serialization_version >= 4)
        {
          in >> _.materialEmissive.R >> _.materialEmissive.G >> _.materialEmissive.B;
        }
        else
        {
          _.materialEmissive = mrpt::img::TColorf(0, 0, 0, 0);
        }
      }
      break;
      default:
        THROW_EXCEPTION_FMT(
            "Can't parse CVisualObject standard data field: corrupt "
            "data stream or format in a newer MRPT format? "
            "(serialization version=%u)",
            static_cast<unsigned int>(serialization_version));
    };
  }
  else
  {
    // OLD FORMAT:
    THROW_EXCEPTION("Serialized object is too old! Unsupported format.");
  }
  lckWrite.unlock();

  // The whole state may have changed, if this object is being reused:
  notifyChange();
  notifyTransformChange();
}

/*--------------------------------------------------------------
          setPose
  ---------------------------------------------------------------*/
CVisualObject& CVisualObject::setPose(const mrpt::poses::CPose3D& o)
{
  m_stateMtx.data.lock();
  m_state.pose = o;
  m_stateMtx.data.unlock();
  notifyTransformChange();
  return *this;
}
CVisualObject& CVisualObject::setPose(const mrpt::poses::CPose2D& o)
{
  return setPose(mrpt::poses::CPose3D(o));
}
CVisualObject& CVisualObject::setPose(const mrpt::math::TPose3D& o)
{
  return setPose(mrpt::poses::CPose3D(o));
}
CVisualObject& CVisualObject::setPose(const mrpt::math::TPose2D& o)
{
  return setPose(mrpt::poses::CPose3D(o));
}

CVisualObject& CVisualObject::setPose(const mrpt::poses::CPoint3D& o)
{
  m_stateMtx.data.lock();
  m_state.pose.setFromValues(o.x(), o.y(), o.z(), 0, 0, 0);
  m_stateMtx.data.unlock();
  notifyTransformChange();
  return *this;
}
CVisualObject& CVisualObject::setPose(const mrpt::poses::CPoint2D& o)
{
  m_stateMtx.data.lock();
  m_state.pose.setFromValues(o.x(), o.y(), 0, 0, 0, 0);
  m_stateMtx.data.unlock();
  notifyTransformChange();
  return *this;
}

mrpt::math::TPose3D CVisualObject::getPose() const
{
  std::shared_lock<std::shared_mutex> lckRead(m_stateMtx.data);
  return m_state.pose.asTPose();
}
bool CVisualObject::traceRay(const mrpt::poses::CPose3D&, double&) const { return false; }

CVisualObject& CVisualObject::setColor_u8(const mrpt::img::TColor& c)
{
  {
    std::unique_lock<std::shared_mutex> lckWrite(m_stateMtx.data);
    m_state.color.R = c.R;
    m_state.color.G = c.G;
    m_state.color.B = c.B;
    m_state.color.A = c.A;
    notifyChange();
  }
  return *this;
}

CText& CVisualObject::labelObject() const
{
  if (!m_label_obj)
  {
    m_label_obj = std::make_shared<mrpt::viz::CText>();
    m_label_obj->setString(getName());
  }
  return *m_label_obj;
}

std::shared_ptr<mrpt::viz::CText> CVisualObject::labelObjectPtr() const
{
  labelObject();  // ensure created
  return m_label_obj;
}

void CVisualObject::toYAMLMap(mrpt::containers::yaml& propertiesMap) const
{
  propertiesMap["name"] = getName();
  propertiesMap["show_name"] = isShowNameEnabled();
  propertiesMap["location"] = getPose().asString();
  propertiesMap["visible"] = isVisible();
}

#ifdef MRPT_OPENGL_PROFILER
mrpt::system::CTimeLogger& mrpt::viz::opengl_profiler()
{
  static mrpt::system::CTimeLogger tl;
  return tl;
}
#endif

auto CVisualObject::getBoundingBoxLocalf() const -> mrpt::math::TBoundingBoxf
{
  // Must hold the lock before reading m_cachedLocalBBox to avoid a race
  // with notifyChange() clearing it from another thread:
  std::unique_lock<std::shared_mutex> lckWrite(m_outdatedStateMtx.data);
  if (!m_cachedLocalBBox) m_cachedLocalBBox = internalBoundingBoxLocal();
  return m_cachedLocalBBox.value();
}

auto CVisualObject::getBoundingBoxLocal() const -> mrpt::math::TBoundingBox
{
  const auto& bb = getBoundingBoxLocalf();
  return {bb.min.cast<double>(), bb.max.cast<double>()};
}

void VisualObjectParams_Triangles::params_serialize(mrpt::serialization::CArchive& out) const
{
  out.WriteAs<uint8_t>(0);  // serialization version
  out << m_enableLight << static_cast<uint8_t>(m_cullface);
}
void VisualObjectParams_Triangles::params_deserialize(mrpt::serialization::CArchive& in)
{
  const auto version = in.ReadAs<uint8_t>();

  switch (version)
  {
    case 0:
      in >> m_enableLight;
      m_cullface = static_cast<TCullFace>(in.ReadAs<uint8_t>());
      break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

const math::TBoundingBoxf VisualObjectParams_Triangles::trianglesBoundingBox() const
{
  mrpt::math::TBoundingBoxf bb;

  std::shared_lock<std::shared_mutex> readLock(m_trianglesMtx.data);

  if (m_triangles.empty()) return bb;

  bb = mrpt::math::TBoundingBoxf::PlusMinusInfinity();

  for (const auto& t : m_triangles)
    for (int i = 0; i < 3; i++) bb.updateWithPoint(t.vertices[i].xyzrgba.pt);

  return bb;
}

void VisualObjectParams_Lines::params_serialize(serialization::CArchive& out) const
{
  out.WriteAs<uint8_t>(0);  // serialization version
  out << m_lineWidth << m_antiAliasing;
}

void VisualObjectParams_Lines::params_deserialize(serialization::CArchive& in)
{
  const auto version = in.ReadAs<uint8_t>();

  switch (version)
  {
    case 0:
      in >> m_lineWidth >> m_antiAliasing;
      break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

void VisualObjectParams_Points::params_serialize(serialization::CArchive& out) const
{
  out.WriteAs<uint8_t>(1);  // serialization version
  out << m_pointSize << m_variablePointSize << m_variablePointSize_K
      << m_variablePointSize_DepthScale;
  // v1:
  out << m_hideBackFacing << m_backFacingMaxAngle_deg << m_direction_buffer_data;
}

void VisualObjectParams_Points::params_deserialize(serialization::CArchive& in)
{
  const auto version = in.ReadAs<uint8_t>();

  switch (version)
  {
    case 0:
    case 1:
      in >> m_pointSize >> m_variablePointSize >> m_variablePointSize_K >>
          m_variablePointSize_DepthScale;
      if (version >= 1)
      {
        in >> m_hideBackFacing >> m_backFacingMaxAngle_deg >> m_direction_buffer_data;
      }
      else
      {
        m_hideBackFacing = false;
        m_backFacingMaxAngle_deg = 90.0f;
        m_direction_buffer_data.clear();
      }
      break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

void VisualObjectParams_Points::setPointDirections(std::vector<mrpt::math::TPoint3Df> directions)
{
  std::unique_lock<std::shared_mutex> wfWriteLock(m_pointsMtx.data);
  m_direction_buffer_data = std::move(directions);
  wfWriteLock.unlock();
  CVisualObject::notifyChange();
}

void VisualObjectParams_Points::enableHideBackFacingPoints(bool enable)
{
  m_hideBackFacing = enable;
  CVisualObject::notifyChange();
}

void VisualObjectParams_Points::setBackFacingMaxAngle(float degrees)
{
  ASSERT_(std::isfinite(degrees));
  ASSERT_GE_(degrees, 0.0f);
  ASSERT_LE_(degrees, 180.0f);
  m_backFacingMaxAngle_deg = degrees;
  CVisualObject::notifyChange();
}

const math::TBoundingBoxf VisualObjectParams_Points::verticesBoundingBox() const
{
  std::shared_lock<std::shared_mutex> wfReadLock(VisualObjectParams_Points::m_pointsMtx.data);

  mrpt::math::TBoundingBoxf bb;

  if (m_vertex_buffer_data.empty()) return bb;

  bb = mrpt::math::TBoundingBoxf::PlusMinusInfinity();

  for (const auto& p : m_vertex_buffer_data) bb.updateWithPoint(p);

  return bb;
}

mrpt::math::TBoundingBoxf VisualObjectParams_TexturedTriangles::trianglesBoundingBox() const
{
  mrpt::math::TBoundingBoxf bb;

  std::shared_lock<std::shared_mutex> readLock(m_trianglesMtx.data);

  if (m_triangles.empty())
  {
    return bb;
  }

  bb = mrpt::math::TBoundingBoxf::PlusMinusInfinity();

  for (const auto& t : m_triangles)
  {
    for (int i = 0; i < 3; i++)
    {
      bb.updateWithPoint(t.vertices[i].xyzrgba.pt);
    }
  }

  return bb;
}

void VisualObjectParams_TexturedTriangles::writeToStreamTexturedObject(
    serialization::CArchive& out) const
{
  uint8_t ver = 7;

  out << ver;
  out << m_enableTransparency << m_textureInterpolate << m_textureUseMipMaps;
  out << m_textureImage;
  if (m_enableTransparency)
  {
    out << m_textureImageAlpha;
  }
  out << m_textureImageAssigned;
  out << m_enableLight << static_cast<uint8_t>(m_cullface);  // v2
  // v4: normal map
  out << m_normalMapAssigned;
  if (m_normalMapAssigned)
  {
    out << m_normalMapImage;
  }
  // v5: alpha mode
  out << static_cast<uint8_t>(m_alphaMode) << m_alphaCutoff;
  // v6: emissive map
  out << m_emissiveMapAssigned;
  if (m_emissiveMapAssigned)
  {
    out << m_emissiveMapImage;
  }
  // v7: detail maps
  out << m_detailMapAssigned;
  if (m_detailMapAssigned)
  {
    out << m_detailMapImage;
  }
  out << m_detailNormalMapAssigned;
  if (m_detailNormalMapAssigned)
  {
    out << m_detailNormalMapImage;
  }
  out << m_detailMapUVScale.x << m_detailMapUVScale.y;
}

void VisualObjectParams_TexturedTriangles::readFromStreamTexturedObject(serialization::CArchive& in)
{
  uint8_t version = 0;
  in >> version;

  switch (version)
  {
    case 0:
    case 1:
    case 2:
    case 3:
    case 4:
    case 5:
    case 6:
    case 7:
    {
      in >> m_enableTransparency >> m_textureInterpolate;
      if (version >= 3)
      {
        in >> m_textureUseMipMaps;
      }
      else
      {
        m_textureUseMipMaps = true;
      }
      in >> m_textureImage;
      if (m_enableTransparency)
      {
        in >> m_textureImageAlpha;
        assignImage(m_textureImage, m_textureImageAlpha);
      }
      else
      {
        assignImage(m_textureImage);
      }
      if (version >= 1)
      {
        in >> m_textureImageAssigned;
      }
      else
      {
        m_textureImageAssigned = true;
      }

      if (version >= 2)
      {
        in >> m_enableLight;
        m_cullface = static_cast<TCullFace>(in.ReadAs<uint8_t>());
      }

      if (version >= 4)
      {
        in >> m_normalMapAssigned;
        if (m_normalMapAssigned)
        {
          in >> m_normalMapImage;
        }
      }
      if (version >= 5)
      {
        const auto mode = in.ReadAs<uint8_t>();
        ASSERT_LE_(mode, static_cast<uint8_t>(TAlphaMode::Blend));
        m_alphaMode = static_cast<TAlphaMode>(mode);
        in >> m_alphaCutoff;
      }
      else
      {
        m_alphaMode = TAlphaMode::Auto;
        m_alphaCutoff = 0.5f;
      }
      if (version >= 6)
      {
        in >> m_emissiveMapAssigned;
        if (m_emissiveMapAssigned)
        {
          in >> m_emissiveMapImage;
        }
      }
      else
      {
        m_emissiveMapAssigned = false;
      }
      clearDetailMaps();
      if (version >= 7)
      {
        in >> m_detailMapAssigned;
        if (m_detailMapAssigned)
        {
          in >> m_detailMapImage;
          ASSERTMSG_(!m_detailMapImage.isEmpty(), "Detail map image is empty");
        }
        in >> m_detailNormalMapAssigned;
        if (m_detailNormalMapAssigned)
        {
          in >> m_detailNormalMapImage;
          ASSERTMSG_(!m_detailNormalMapImage.isEmpty(), "Detail normal map image is empty");
        }
        in >> m_detailMapUVScale.x >> m_detailMapUVScale.y;
        checkDetailMapUVScale(m_detailMapUVScale);
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };

  CVisualObject::notifyChange();
}

void VisualObjectParams_TexturedTriangles::assignImage(
    const mrpt::img::CImage& img, const mrpt::img::CImage& imgAlpha)
{
  MRPT_START

  CVisualObject::notifyChange();

  // m_glTexture.unloadTexture();

  // Make a copy:
  m_textureImage = img;
  m_textureImageAlpha = imgAlpha;
  m_textureImageAssigned = true;

  m_enableTransparency = true;
  detectAlphaMode();

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignImage(const mrpt::img::CImage& img)
{
  MRPT_START

  CVisualObject::notifyChange();

  // m_glTexture.unloadTexture();

  // Make a shallow copy:
  m_textureImage = img;
  m_textureImageAssigned = true;

  m_enableTransparency = false;
  detectAlphaMode();

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignImage(
    mrpt::img::CImage&& img, mrpt::img::CImage&& imgAlpha)
{
  MRPT_START

  CVisualObject::notifyChange();

  // m_glTexture.unloadTexture();

  m_textureImage = std::move(img);
  m_textureImageAlpha = std::move(imgAlpha);
  m_textureImageAssigned = true;

  m_enableTransparency = true;
  detectAlphaMode();

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignImage(mrpt::img::CImage&& img)
{
  MRPT_START

  CVisualObject::notifyChange();

  // mrpt::img::m_glTexture.unloadTexture();

  m_textureImage = std::move(img);
  m_textureImageAssigned = true;

  m_enableTransparency = false;
  detectAlphaMode();

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::detectAlphaMode()
{
  // Alpha from the separate alpha image, or the 4th channel of the texture:
  const mrpt::img::CImage* img = nullptr;
  int step = 1;
  int offset = 0;
  if (m_enableTransparency && !m_textureImageAlpha.isEmpty())
  {
    img = &m_textureImageAlpha;
  }
  else if (m_textureImage.channels() == mrpt::img::CH_RGBA)
  {
    img = &m_textureImage;
    step = 4;
    offset = 3;
  }
  if (img == nullptr || img->isEmpty())
  {
    m_detectedAlphaMode = TAlphaMode::Opaque;
    return;
  }
  // 8-bit alpha values (this also loads lazy-load images):
  const auto img8 = img->toPixelDepth(mrpt::img::PixelDepth::D8U);

  // Count partially and fully transparent pixels:
  size_t partial = 0;
  size_t transparent = 0;
  const int32_t w = img8.getWidth();
  const int32_t h = img8.getHeight();
  for (int32_t y = 0; y < h; y++)
  {
    const uint8_t* row = img8.ptrLine<uint8_t>(y);
    for (int32_t x = 0; x < w; x++)
    {
      const uint8_t a = row[x * step + offset];
      if (a < 8)
      {
        transparent++;
      }
      else if (a < 248)
      {
        partial++;
      }
    }
  }
  const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
  if (transparent == 0 && partial == 0)
  {
    m_detectedAlphaMode = TAlphaMode::Opaque;
  }
  else if (partial * 20 <= total)
  {
    // At most 5% of semi-transparent pixels (e.g. antialiased edges):
    m_detectedAlphaMode = TAlphaMode::Mask;
  }
  else
  {
    m_detectedAlphaMode = TAlphaMode::Blend;
  }
}

float VisualObjectParams_TexturedTriangles::effectiveAlphaCutoff() const
{
  if (m_alphaMode == TAlphaMode::Opaque)
  {
    return -1.0f;
  }
  return effectiveAlphaMode() == TAlphaMode::Mask ? m_alphaCutoff : 0.0f;
}

void VisualObjectParams_TexturedTriangles::assignNormalMap(const mrpt::img::CImage& img)
{
  MRPT_START

  CVisualObject::notifyChange();

  m_normalMapImage = img;
  m_normalMapAssigned = true;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignNormalMap(mrpt::img::CImage&& img)
{
  MRPT_START

  CVisualObject::notifyChange();

  m_normalMapImage = std::move(img);
  m_normalMapAssigned = true;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignEmissiveMap(const mrpt::img::CImage& img)
{
  MRPT_START

  CVisualObject::notifyChange();

  m_emissiveMapImage = img;
  m_emissiveMapAssigned = true;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignEmissiveMap(mrpt::img::CImage&& img)
{
  MRPT_START

  CVisualObject::notifyChange();

  m_emissiveMapImage = std::move(img);
  m_emissiveMapAssigned = true;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignDetailMap(
    const mrpt::img::CImage& img, const mrpt::math::TPoint2Df& uvScale)
{
  assignDetailMap(mrpt::img::CImage(img), uvScale);
}

void VisualObjectParams_TexturedTriangles::assignDetailMap(
    mrpt::img::CImage&& img, const mrpt::math::TPoint2Df& uvScale)
{
  MRPT_START

  ASSERTMSG_(!img.isEmpty(), "Detail map image is empty");
  checkDetailMapUVScale(uvScale);

  CVisualObject::notifyChange();

  m_detailMapImage = std::move(img);
  m_detailMapAssigned = true;
  m_detailMapUVScale = uvScale;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::assignDetailNormalMap(const mrpt::img::CImage& img)
{
  assignDetailNormalMap(mrpt::img::CImage(img));
}

void VisualObjectParams_TexturedTriangles::assignDetailNormalMap(mrpt::img::CImage&& img)
{
  MRPT_START

  ASSERTMSG_(!img.isEmpty(), "Detail normal map image is empty");

  CVisualObject::notifyChange();

  m_detailNormalMapImage = std::move(img);
  m_detailNormalMapAssigned = true;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::setDetailMapUVScale(const mrpt::math::TPoint2Df& uvScale)
{
  MRPT_START

  checkDetailMapUVScale(uvScale);

  CVisualObject::notifyChange();

  m_detailMapUVScale = uvScale;

  MRPT_END
}

void VisualObjectParams_TexturedTriangles::clearDetailMaps()
{
  CVisualObject::notifyChange();

  m_detailMapAssigned = false;
  m_detailMapImage = mrpt::img::CImage();
  m_detailNormalMapAssigned = false;
  m_detailNormalMapImage = mrpt::img::CImage();
  m_detailMapUVScale = {1.0f, 1.0f};
}
