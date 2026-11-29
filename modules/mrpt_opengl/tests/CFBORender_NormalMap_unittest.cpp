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

/** Offscreen rendering tests of normal maps on lit textured triangles: a
 *  synthetic "dome" normal map must be lit on the side facing the light.
 */

#include <gtest/gtest.h>
#include <mrpt/core/config.h>  // MRPT_IS_BIG_ENDIAN
#include <mrpt/math/CMatrixDynamic.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/opengl/config.h>  // for MRPT_HAS_*
#include <mrpt/viz/CCamera.h>
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mrpt/viz/CTexturedPlane.h>
#include <mrpt/viz/Scene.h>
#include <mrpt/viz/Viewport.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "render_pixel_utils.h"

#if MRPT_HAS_OPENGL && MRPT_HAS_EGL
#define RUN_OFFSCREEN_RENDER_TESTS
#endif

#if defined(RUN_OFFSCREEN_RENDER_TESTS)

using namespace mrpt::opengl::testing;

namespace
{
constexpr int W = 160;
constexpr int H = 160;

/** Returns null if this machine cannot create an offscreen rendering context. */
std::unique_ptr<mrpt::opengl::CFBORender> makeRenderer()
{
  try
  {
    return std::make_unique<mrpt::opengl::CFBORender>(W, H);
  }
  catch (const std::exception&)
  {
    return nullptr;
  }
}

mrpt::img::CImage solidImage(uint8_t r, uint8_t g, uint8_t b)
{
  mrpt::img::CImage im(8, 8, mrpt::img::CH_RGB);
  for (int y = 0; y < 8; y++)
  {
    for (int x = 0; x < 8; x++)
    {
      im.at<uint8_t>(x, y, 0) = r;
      im.at<uint8_t>(x, y, 1) = g;
      im.at<uint8_t>(x, y, 2) = b;
    }
  }
  return im;
}

/** Tangent-space normal map of a dome, in the usual OpenGL convention: red is
 *  the image right direction, green the image up direction. */
mrpt::img::CImage domeNormalMap()
{
  constexpr int N = 64;
  mrpt::img::CImage im(N, N, mrpt::img::CH_RGB);
  for (int row = 0; row < N; row++)
  {
    for (int col = 0; col < N; col++)
    {
      const double x = (col + 0.5) / N * 2 - 1;
      const double y = 1 - (row + 0.5) / N * 2;
      double nx = 0;
      double ny = 0;
      if (x * x + y * y < 0.64)
      {
        nx = x / 0.8;
        ny = y / 0.8;
      }
      const double nz = std::sqrt(std::max(0.0, 1 - nx * nx - ny * ny));
      im.at<uint8_t>(col, row, 0) = static_cast<uint8_t>((nx * 0.5 + 0.5) * 255);
      im.at<uint8_t>(col, row, 1) = static_cast<uint8_t>((ny * 0.5 + 0.5) * 255);
      im.at<uint8_t>(col, row, 2) = static_cast<uint8_t>((nz * 0.5 + 0.5) * 255);
    }
  }
  return im;
}

/** Objects spanning [-1,1]^2 with up normals, to be tested: */
enum class Surface
{
  Plane,              //!< CTexturedPlane (u along +x, v along +y)
  MirroredPlane,      //!< CTexturedPlane, mirrored by its scale (-1,1,1)
  MirroredUV,         //!< triangles with u along +y, v along +x
  ClockwiseTris,      //!< triangles wound clockwise seen from above, mapped as Plane
  ClockwiseTangents,  //!< ClockwiseTris, with per-vertex tangents
  Mesh,               //!< CMesh (u along +y, v along +x)
  MeshReversedX,      //!< CMesh with a decreasing x range (clockwise triangles)
  MeshReversedY       //!< CMesh with a decreasing y range (clockwise triangles)
};

/** Renders a white square (with or without the dome normal map) seen from
 *  above (+X to the right, +Y up), lit by a directional light. */
mrpt::img::CImage renderPlane(
    mrpt::opengl::CFBORender& r,
    bool withNormalMap,
    const mrpt::math::TVector3Df& lightDir,
    bool shadows,
    Surface surface = Surface::Plane)
{
  auto scene = mrpt::viz::Scene::Create();
  auto vp = scene->getViewport();
  auto& lp = vp->lightParameters();
  lp.lights.clear();
  mrpt::viz::TLight sun;
  sun.type = mrpt::viz::TLightType::Directional;
  sun.direction = lightDir;
  sun.diffuse = 1.0f;
  sun.specular = 0.0f;
  lp.lights.push_back(sun);
  lp.ambient = 0.05f;
  vp->enableShadowCasting(shadows);

  if (surface == Surface::Plane || surface == Surface::MirroredPlane)
  {
    auto plane = mrpt::viz::CTexturedPlane::Create(-1, 1, -1, 1);
    plane->enableLighting(true);
    plane->assignImage(solidImage(0xff, 0xff, 0xff));
    if (withNormalMap)
    {
      plane->assignNormalMap(domeNormalMap());
    }
    if (surface == Surface::MirroredPlane)
    {
      plane->setScale(-1.0f, 1.0f, 1.0f);
    }
    scene->insert(plane);
  }
  else if (
      surface == Surface::MirroredUV || surface == Surface::ClockwiseTris ||
      surface == Surface::ClockwiseTangents)
  {
    const bool mirrored = surface == Surface::MirroredUV;
    const bool withTangents = surface == Surface::ClockwiseTangents;
    auto obj = mrpt::viz::CSetOfTexturedTriangles::Create();
    const auto addTri = [&obj, mirrored, withTangents](std::array<mrpt::math::TPoint2Df, 3> xy)
    {
      if (!mirrored)
      {
        std::swap(xy[1], xy[2]);
      }
      mrpt::viz::CSetOfTexturedTriangles::TTriangle t;
      for (int i = 0; i < 3; i++)
      {
        t.vertices[i].xyzrgba.pt = {xy[i].x, xy[i].y, 0};
        t.vertices[i].normal = {0, 0, 1};
        if (mirrored)
        {
          t.vertices[i].uv = {(xy[i].y + 1) * 0.5f, (xy[i].x + 1) * 0.5f};
        }
        else
        {
          t.vertices[i].uv = {(xy[i].x + 1) * 0.5f, (xy[i].y + 1) * 0.5f};
        }
      }
      if (withTangents)
      {
        t.computeTangents();
      }
      t.setColor(mrpt::img::TColor(0xff, 0xff, 0xff));
      obj->insertTriangle(t);
    };
    addTri({
        {{-1, -1}, {1, -1}, {1, 1}}
    });
    addTri({
        {{-1, -1}, {1, 1}, {-1, 1}}
    });
    obj->enableLight(true);
    obj->assignImage(solidImage(0xff, 0xff, 0xff));
    if (withNormalMap)
    {
      obj->assignNormalMap(domeNormalMap());
    }
    scene->insert(obj);
  }
  else
  {
    const float x0 = surface == Surface::MeshReversedX ? 1.0f : -1.0f;
    const float y0 = surface == Surface::MeshReversedY ? 1.0f : -1.0f;
    auto mesh = mrpt::viz::CMesh::Create(false, x0, -x0, y0, -y0);
    mrpt::math::CMatrixFloat Z(8, 8);
    Z.setZero();
    mesh->assignImageAndZ(solidImage(0xff, 0xff, 0xff), Z);
    mesh->enableLight(true);
    if (withNormalMap)
    {
      mesh->assignNormalMap(domeNormalMap());
    }
    scene->insert(mesh);
  }

  auto& cam = vp->getCamera();
  cam.setPointingAt(0, 0, 0);
  cam.setZoomDistance(3.0f);
  cam.setAzimuthDegrees(-90);
  cam.setElevationDegrees(90);

  mrpt::img::CImage frame(W, H, mrpt::img::CH_RGB);
  r.render_RGB(*scene, frame);
  return frame;
}

/** Mean gray level of a rectangular region (pixel coordinates). */
double meanGray(const mrpt::img::CImage& im, int x0, int y0, int x1, int y1)
{
  double sum = 0;
  int n = 0;
  for (int y = y0; y < y1; y++)
  {
    for (int x = x0; x < x1; x++)
    {
      const RGB p = pixelRGB(im, x, y);
      sum += (p.r + p.g + p.b) / 3.0;
      n++;
    }
  }
  return sum / n;
}

void checkDomeShading(bool shadows, Surface surface = Surface::Plane)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }

  // Inner square of the dome, split into halves:
  constexpr int c = W / 2;
  constexpr int d = W / 6;

  // Light coming from +X (screen right):
  const auto fromX = renderPlane(*r, true, {-1.0f, 0.0f, -0.5f}, shadows, surface);
  EXPECT_GT(meanGray(fromX, c, c - d, c + d, c + d), meanGray(fromX, c - d, c - d, c, c + d) + 30);

  // Light coming from +Y (screen up, lower pixel rows):
  const auto fromY = renderPlane(*r, true, {0.0f, -1.0f, -0.5f}, shadows, surface);
  EXPECT_GT(meanGray(fromY, c - d, c - d, c + d, c), meanGray(fromY, c - d, c, c + d, c + d) + 30);

  // Without the normal map, the flat plane is evenly lit:
  const auto flat = renderPlane(*r, false, {0.0f, -1.0f, -0.5f}, shadows, surface);
  EXPECT_NEAR(meanGray(flat, c - d, c - d, c + d, c), meanGray(flat, c - d, c, c + d, c + d), 5.0);
}

/** Renders, from above, a lit plane with a solid color and no texture. */
RGB renderColoredPlaneCenter(mrpt::opengl::CFBORender& r, bool shadows)
{
  auto scene = mrpt::viz::Scene::Create();
  auto vp = scene->getViewport();
  vp->enableShadowCasting(shadows);

  auto plane = mrpt::viz::CTexturedPlane::Create(-1, 1, -1, 1);
  plane->enableLighting(true);
  plane->setColor_u8(0x20, 0xc0, 0x20);
  scene->insert(plane);

  auto& cam = vp->getCamera();
  cam.setPointingAt(0, 0, 0);
  cam.setZoomDistance(3.0f);
  cam.setAzimuthDegrees(-90);
  cam.setElevationDegrees(90);

  mrpt::img::CImage frame(W, H, mrpt::img::CH_RGB);
  r.render_RGB(*scene, frame);
  return pixelRGB(frame, W / 2, H / 2);
}

}  // namespace

TEST(CFBORender, NormalMapDomeLitFromLightSide) { checkDomeShading(false); }

TEST(CFBORender, NormalMapDomeLitFromLightSideWithShadows)
{
#if MRPT_IS_BIG_ENDIAN
  GTEST_SKIP() << "Shadows rendering not tested on big-endian hosts";
#endif
  checkDomeShading(true);
}

TEST(CFBORender, NormalMapDomeLitFromLightSideMirroredUV)
{
  checkDomeShading(false, Surface::MirroredUV);
}

// A mirrored model matrix mirrors the relief too, keeping it lit correctly:
TEST(CFBORender, NormalMapDomeLitFromLightSideMirroredScale)
{
  checkDomeShading(false, Surface::MirroredPlane);
}

// The relief follows the vertex normals, not the triangle winding:
TEST(CFBORender, NormalMapDomeLitFromLightSideClockwise)
{
  checkDomeShading(false, Surface::ClockwiseTris);
  SCOPED_TRACE("with per-vertex tangents");
  checkDomeShading(false, Surface::ClockwiseTangents);
}

TEST(CFBORender, NormalMapDomeLitFromLightSideOnMesh)
{
  const std::vector<std::pair<Surface, std::string>> meshes = {
      {         Surface::Mesh,            "mesh"},
      {Surface::MeshReversedX, "mesh reversed x"},
      {Surface::MeshReversedY, "mesh reversed y"}
  };
  for (const auto& [s, name] : meshes)
  {
    SCOPED_TRACE(name);
    checkDomeShading(false, s);
  }
}

// The plane color must be kept with or without shadows:
TEST(CFBORender, UntexturedPlaneKeepsItsColorWhenLit)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  for (const bool shadows : {false, true})
  {
#if MRPT_IS_BIG_ENDIAN
    if (shadows)
    {
      continue;  // shadows rendering not tested on big-endian hosts
    }
#endif
    const RGB c = renderColoredPlaneCenter(*r, shadows);
    EXPECT_GT(c.g, c.r + 60) << "shadows: " << shadows;
    EXPECT_GT(c.g, c.b + 60) << "shadows: " << shadows;
  }
}

#endif  // RUN_OFFSCREEN_RENDER_TESTS
