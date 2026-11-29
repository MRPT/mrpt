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

/** Detail maps of textured triangles: API, change tracking and serialization
 * (including streams written before detail maps existed).
 */

#include <gtest/gtest.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/math/CMatrixDynamic.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mrpt/viz/CTexturedPlane.h>

#include <cstring>
#include <limits>

#include "legacy_serialization.h"

using namespace mrpt::viz;

static_assert(MRPT_VIZ_HAS_DETAIL_MAPS == 1, "Feature macro must be defined");

namespace
{
mrpt::img::CImage grayImage(int w, int h, uint8_t value)
{
  mrpt::img::CImage im(w, h, mrpt::img::CH_RGB);
  for (int y = 0; y < h; y++)
  {
    for (int x = 0; x < w; x++)
    {
      for (int8_t c = 0; c < 3; c++)
      {
        im.at<uint8_t>(x, y, c) = value;
      }
    }
  }
  return im;
}

/** Serializes `src` and reads it back into `dst`. */
void roundTrip(
    const mrpt::serialization::CSerializable& src, mrpt::serialization::CSerializable& dst)
{
  mrpt::io::CMemoryStream buf;
  auto arch = mrpt::serialization::archiveFrom(buf);
  arch << src;
  buf.Seek(0);
  arch >> dst;
}

void expectSameDetailMaps(
    const VisualObjectParams_TexturedTriangles& a, const VisualObjectParams_TexturedTriangles& b)
{
  ASSERT_EQ(a.detailMapHasBeenAssigned(), b.detailMapHasBeenAssigned());
  ASSERT_EQ(a.detailNormalMapHasBeenAssigned(), b.detailNormalMapHasBeenAssigned());
  EXPECT_EQ(a.detailMapUVScale(), b.detailMapUVScale());
  if (a.detailMapHasBeenAssigned())
  {
    EXPECT_EQ(a.getDetailMapImage().getWidth(), b.getDetailMapImage().getWidth());
    EXPECT_EQ(a.getDetailMapImage().getHeight(), b.getDetailMapImage().getHeight());
    EXPECT_EQ(
        a.getDetailMapImage().at<uint8_t>(1, 2, 0), b.getDetailMapImage().at<uint8_t>(1, 2, 0));
  }
  if (a.detailNormalMapHasBeenAssigned())
  {
    EXPECT_EQ(a.getDetailNormalMapImage().getWidth(), b.getDetailNormalMapImage().getWidth());
    EXPECT_EQ(
        a.getDetailNormalMapImage().at<uint8_t>(0, 0, 2),
        b.getDetailNormalMapImage().at<uint8_t>(0, 0, 2));
  }
}

/** A CTexturedPlane with the given detail maps (empty images: not assigned) */
CTexturedPlane::Ptr planeWithDetail(
    const mrpt::img::CImage& detail,
    const mrpt::img::CImage& detailNormal,
    const mrpt::math::TPoint2Df& uvScale)
{
  auto plane = CTexturedPlane::Create(-1, 1, -2, 2);
  plane->assignImage(grayImage(8, 8, 200));
  if (!detail.isEmpty())
  {
    plane->assignDetailMap(detail, uvScale);
  }
  if (!detailNormal.isEmpty())
  {
    plane->assignDetailNormalMap(detailNormal);
  }
  plane->setDetailMapUVScale(uvScale);
  return plane;
}
}  // namespace

TEST(DetailMaps, DefaultsAndAssignment)
{
  auto plane = CTexturedPlane::Create();
  EXPECT_FALSE(plane->detailMapHasBeenAssigned());
  EXPECT_FALSE(plane->detailNormalMapHasBeenAssigned());
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(1.0f, 1.0f));

  plane->assignDetailMap(grayImage(16, 8, 128), {40.0f, 20.0f});
  EXPECT_TRUE(plane->detailMapHasBeenAssigned());
  EXPECT_FALSE(plane->detailNormalMapHasBeenAssigned());
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(40.0f, 20.0f));
  EXPECT_EQ(plane->getDetailMapImage().getWidth(), 16U);
  EXPECT_EQ(plane->getDetailMapImage().getHeight(), 8U);

  mrpt::img::CImage nm = grayImage(4, 4, 255);
  plane->assignDetailNormalMap(std::move(nm));
  EXPECT_TRUE(plane->detailNormalMapHasBeenAssigned());
  EXPECT_EQ(plane->getDetailNormalMapImage().getWidth(), 4U);

  // The move overload of the detail map, and a scale change:
  mrpt::img::CImage d = grayImage(2, 2, 100);
  plane->assignDetailMap(std::move(d), {3.0f, 5.0f});
  EXPECT_EQ(plane->getDetailMapImage().getWidth(), 2U);
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(3.0f, 5.0f));

  // Other maps are not touched:
  EXPECT_FALSE(plane->normalMapHasBeenAssigned());
  EXPECT_FALSE(plane->emissiveMapHasBeenAssigned());

  plane->clearDetailMaps();
  EXPECT_FALSE(plane->detailMapHasBeenAssigned());
  EXPECT_FALSE(plane->detailNormalMapHasBeenAssigned());
  EXPECT_TRUE(plane->getDetailMapImage().isEmpty());
  EXPECT_TRUE(plane->getDetailNormalMapImage().isEmpty());
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(1.0f, 1.0f));
}

// Images are shallow copies, so objects with the same detail map image can
// share one GPU texture:
TEST(DetailMaps, ImagesAreShared)
{
  const mrpt::img::CImage img = grayImage(4, 4, 10);
  auto a = CTexturedPlane::Create();
  auto b = CTexturedPlane::Create();
  a->assignDetailMap(img, {2.0f, 2.0f});
  b->assignDetailMap(img, {3.0f, 3.0f});
  b->assignDetailNormalMap(img);
  EXPECT_EQ(a->getDetailMapImage().ptrLine<uint8_t>(0), img.ptrLine<uint8_t>(0));
  EXPECT_EQ(b->getDetailMapImage().ptrLine<uint8_t>(0), img.ptrLine<uint8_t>(0));
  EXPECT_EQ(b->getDetailNormalMapImage().ptrLine<uint8_t>(0), img.ptrLine<uint8_t>(0));
}

TEST(DetailMaps, InvalidScaleThrows)
{
  auto plane = CTexturedPlane::Create();
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (const mrpt::math::TPoint2Df bad :
       {mrpt::math::TPoint2Df(0.0f, 1.0f), mrpt::math::TPoint2Df(1.0f, -2.0f),
        mrpt::math::TPoint2Df(inf, 1.0f), mrpt::math::TPoint2Df(1.0f, nan)})
  {
    EXPECT_ANY_THROW(plane->assignDetailMap(grayImage(2, 2, 128), bad));
    EXPECT_ANY_THROW(plane->setDetailMapUVScale(bad));
  }
  EXPECT_FALSE(plane->detailMapHasBeenAssigned());
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(1.0f, 1.0f));
}

TEST(DetailMaps, EmptyImagesThrow)
{
  auto plane = CTexturedPlane::Create();
  const mrpt::img::CImage empty;
  EXPECT_ANY_THROW(plane->assignDetailMap(empty, {2.0f, 2.0f}));
  EXPECT_ANY_THROW(plane->assignDetailMap(mrpt::img::CImage(), {2.0f, 2.0f}));
  EXPECT_ANY_THROW(plane->assignDetailNormalMap(empty));
  EXPECT_ANY_THROW(plane->assignDetailNormalMap(mrpt::img::CImage()));
  EXPECT_FALSE(plane->detailMapHasBeenAssigned());
  EXPECT_FALSE(plane->detailNormalMapHasBeenAssigned());
}

// A detail normal map alone, tiled with its own scale:
TEST(DetailMaps, NormalMapAloneWithScale)
{
  auto plane = CTexturedPlane::Create();
  plane->assignDetailNormalMap(grayImage(4, 4, 128));
  plane->setDetailMapUVScale({25.0f, 50.0f});
  EXPECT_FALSE(plane->detailMapHasBeenAssigned());
  EXPECT_TRUE(plane->detailNormalMapHasBeenAssigned());
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(25.0f, 50.0f));

  // assignDetailMap() sets the scale too:
  plane->assignDetailMap(grayImage(4, 4, 128), {3.0f, 4.0f});
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(3.0f, 4.0f));
}

TEST(DetailMaps, ChangesAreDataChanges)
{
  auto plane = CTexturedPlane::Create();
  auto v = plane->dataVersion();
  auto scene = sceneChangeCount();

  plane->assignDetailMap(grayImage(2, 2, 128), {4.0f, 4.0f});
  EXPECT_GT(plane->dataVersion(), v);
  EXPECT_GT(sceneChangeCount(), scene);
  v = plane->dataVersion();

  plane->assignDetailMap(mrpt::img::CImage(grayImage(2, 2, 64)), {4.0f, 4.0f});
  EXPECT_GT(plane->dataVersion(), v);
  v = plane->dataVersion();

  plane->assignDetailNormalMap(grayImage(2, 2, 128));
  EXPECT_GT(plane->dataVersion(), v);
  v = plane->dataVersion();

  plane->assignDetailNormalMap(mrpt::img::CImage(grayImage(2, 2, 128)));
  EXPECT_GT(plane->dataVersion(), v);
  v = plane->dataVersion();

  plane->setDetailMapUVScale({7.0f, 8.0f});
  EXPECT_GT(plane->dataVersion(), v);
  v = plane->dataVersion();

  plane->clearDetailMaps();
  EXPECT_GT(plane->dataVersion(), v);
}

TEST(DetailMaps, SerializationRoundTrip)
{
  const auto detail = grayImage(6, 4, 77);
  auto normal = grayImage(3, 3, 128);
  normal.at<uint8_t>(0, 0, 2) = 250;
  const mrpt::img::CImage none;

  const std::vector<CTexturedPlane::Ptr> sources = {
      planeWithDetail(detail, normal, {12.5f, 7.0f}), planeWithDetail(detail, none, {3.0f, 4.0f}),
      planeWithDetail(none, normal, {20.0f, 30.0f}), planeWithDetail(none, none, {1.0f, 1.0f})};

  for (const auto& src : sources)
  {
    // Into a new object:
    CTexturedPlane fresh;
    roundTrip(*src, fresh);
    expectSameDetailMaps(*src, fresh);
    EXPECT_TRUE(fresh.textureImageHasBeenAssigned());

    // Into a reused object that already had other detail maps:
    auto reused = planeWithDetail(grayImage(2, 2, 1), grayImage(2, 2, 2), {9.0f, 9.0f});
    roundTrip(*src, *reused);
    expectSameDetailMaps(*src, *reused);
  }
}

TEST(DetailMaps, SerializationOfAllTexturedClasses)
{
  const auto detail = grayImage(4, 4, 33);
  const auto normal = grayImage(4, 4, 128);

  {
    CSetOfTexturedTriangles src;
    CSetOfTexturedTriangles::TTriangle t;
    src.insertTriangle(t);
    src.assignImage(grayImage(4, 4, 200));
    src.assignDetailMap(detail, {5.0f, 6.0f});
    src.assignDetailNormalMap(normal);
    CSetOfTexturedTriangles dst;
    roundTrip(src, dst);
    expectSameDetailMaps(src, dst);
    EXPECT_EQ(dst.getTrianglesCount(), 1U);
  }
  {
    CMesh src(false, -10.0f, 10.0f, -10.0f, 10.0f);
    mrpt::math::CMatrixFloat Z(4, 4);
    Z.setZero();
    src.assignImageAndZ(grayImage(8, 8, 200), Z);
    src.assignDetailMap(detail, {50.0f, 50.0f});
    src.assignDetailNormalMap(normal);
    CMesh dst;
    roundTrip(src, dst);
    expectSameDetailMaps(src, dst);
  }
}

// Streams from before detail maps (textured objects block version 6) must
// still load, without detail maps even if the object being read into had them.
TEST(DetailMaps, ReadsStreamsWithoutDetailMaps)
{
  mrpt::io::CMemoryStream buf;
  mrpt_test::writeLegacyObjectFrame(
      buf, "mrpt::viz::CTexturedPlane", 3,
      [](mrpt::serialization::CArchive& a)
      {
        mrpt_test::writeLegacyRenderHeader(a);
        a << -1.0f << 1.0f << -2.0f << 2.0f;  // plane corners
        a << 2.0f << 3.0f;                    // texture repeat

        // Textured objects block, version 6:
        a << static_cast<uint8_t>(6);
        a << false << true << true;  // transparency, interpolation, mipmaps
        a << grayImage(4, 4, 150);
        a << true;                             // texture assigned
        a << true << static_cast<uint8_t>(0);  // light, cull face
        a << false;                            // no normal map
        a << static_cast<uint8_t>(0) << 0.5f;  // alpha mode, cutoff
        a << false;                            // no emissive map
      });

  auto plane = planeWithDetail(grayImage(2, 2, 1), grayImage(2, 2, 2), {9.0f, 9.0f});
  auto arch = mrpt::serialization::archiveFrom(buf);
  arch >> *plane;

  EXPECT_TRUE(plane->textureImageHasBeenAssigned());
  EXPECT_EQ(plane->getTextureImage().getWidth(), 4U);
  EXPECT_TRUE(plane->textureLinearInterpolation());
  EXPECT_FALSE(plane->detailMapHasBeenAssigned());
  EXPECT_FALSE(plane->detailNormalMapHasBeenAssigned());
  EXPECT_EQ(plane->detailMapUVScale(), mrpt::math::TPoint2Df(1.0f, 1.0f));
}

// Corrupt detail map scales are rejected when reading:
TEST(DetailMaps, ReadingInvalidScaleThrows)
{
  auto src = planeWithDetail(grayImage(2, 2, 100), mrpt::img::CImage(), {4.0f, 4.0f});
  mrpt::io::CMemoryStream buf;
  auto arch = mrpt::serialization::archiveFrom(buf);
  arch << *src;

  // The scale (two floats) is the last field, before the end-of-object flag:
  const auto n = static_cast<size_t>(buf.getTotalBytesCount());
  ASSERT_GT(n, 9U);
  auto* data = static_cast<uint8_t*>(buf.getRawBufferData());
  std::memset(data + n - 9, 0, 4);  // uvScale.x = 0

  buf.Seek(0);
  CTexturedPlane dst;
  EXPECT_ANY_THROW(arch >> dst);
}
