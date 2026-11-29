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

/** Offscreen rendering tests of detail maps on textured triangles: tiling
 *  period, brightness, detail normal maps, and identical output without them.
 */

#include <gtest/gtest.h>
#include <mrpt/math/CMatrixDynamic.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/opengl/config.h>  // for MRPT_HAS_*
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CTexturedPlane.h>
#include <mrpt/viz/Scene.h>
#include <mrpt/viz/Viewport.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

#include "render_pixel_utils.h"

#if MRPT_HAS_OPENGL && MRPT_HAS_EGL
#define RUN_OFFSCREEN_RENDER_TESTS
#endif

#if defined(RUN_OFFSCREEN_RENDER_TESTS)

using namespace mrpt::opengl::testing;

namespace
{
constexpr int W = 200;
constexpr int H = 200;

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

/** Gray checkerboard of 2x2 cells (one tiling period), with values lo/hi. */
mrpt::img::CImage checkerImage(uint8_t lo, uint8_t hi)
{
  constexpr int N = 64;
  mrpt::img::CImage im(N, N, mrpt::img::CH_RGB);
  for (int y = 0; y < N; y++)
  {
    for (int x = 0; x < N; x++)
    {
      const uint8_t v = ((x < N / 2) == (y < N / 2)) ? lo : hi;
      for (int8_t c = 0; c < 3; c++)
      {
        im.at<uint8_t>(x, y, c) = v;
      }
    }
  }
  return im;
}

/** Tangent-space normal map of a dome (OpenGL convention: red is the image
 *  right direction, green the image up direction). */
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

/** Constant normal map, tilted towards the image right (+u) direction. */
mrpt::img::CImage tiltedNormalMap()
{
  const double nx = 0.5;
  const double nz = std::sqrt(1 - nx * nx);
  return solidImage(
      static_cast<uint8_t>((nx * 0.5 + 0.5) * 255), 128,
      static_cast<uint8_t>((nz * 0.5 + 0.5) * 255));
}

struct RenderOptions
{
  bool lit = false;
  bool shadows = false;
};

/** Renders the objects seen from straight above (+X to the right, +Y up),
 *  over a blue background, lit by a directional light from +X. */
mrpt::img::CImage renderTopView(
    mrpt::opengl::CFBORender& r,
    const std::vector<mrpt::viz::CVisualObject::Ptr>& objs,
    const RenderOptions& ro)
{
  auto scene = mrpt::viz::Scene::Create();
  auto vp = scene->getViewport();
  vp->setCustomBackgroundColor(mrpt::img::TColorf(0, 0, 1));
  auto& lp = vp->lightParameters();
  lp.lights.clear();
  mrpt::viz::TLight sun;
  sun.type = mrpt::viz::TLightType::Directional;
  sun.direction = {-1.0f, 0.0f, -0.5f};
  sun.diffuse = 1.0f;
  sun.specular = 0.0f;
  lp.lights.push_back(sun);
  lp.ambient = 0.05f;
  vp->enableShadowCasting(ro.shadows);

  for (const auto& o : objs)
  {
    scene->insert(o);
  }

  auto& cam = vp->getCamera();
  cam.setPointingAt(0, 0, 0);
  cam.setZoomDistance(4.5f);
  cam.setAzimuthDegrees(-90);
  cam.setElevationDegrees(90);

  mrpt::img::CImage frame(W, H, mrpt::img::CH_RGB);
  r.render_RGB(*scene, frame);
  return frame;
}

/** A plane spanning [-1,1]^2 with a solid texture of the given gray level */
mrpt::viz::CTexturedPlane::Ptr grayPlane(uint8_t gray, bool lit)
{
  auto plane = mrpt::viz::CTexturedPlane::Create(-1, 1, -1, 1);
  plane->enableLighting(lit);
  plane->assignImage(solidImage(gray, gray, gray));
  return plane;
}

bool isBackground(const RGB& p) { return p.b > p.r + 80; }

/** Number of runs of pixels above/below `mid` along a horizontal (or
 *  vertical) line through the image center, within the rendered object.
 *  Pixels within +-margin of mid (cell borders) are skipped. */
int countRuns(const mrpt::img::CImage& im, bool horizontal, int mid, int margin = 12)
{
  int runs = 0;
  int last = 0;
  const int n = horizontal ? W : H;
  for (int i = 0; i < n; i++)
  {
    const RGB p = horizontal ? pixelRGB(im, i, H / 2) : pixelRGB(im, W / 2, i);
    if (isBackground(p))
    {
      continue;
    }
    const int v = (p.r + p.g + p.b) / 3;
    int s = 0;
    if (v > mid + margin)
    {
      s = 1;
    }
    else if (v < mid - margin)
    {
      s = -1;
    }
    if (s != 0 && s != last)
    {
      runs++;
      last = s;
    }
  }
  return runs;
}

double srgbToLinear(double c)
{
  c /= 255.0;
  return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
}

/** Mean gray level (sRGB or linear) of the non-background pixels of the
 *  central region of the image. */
double meanLevel(const mrpt::img::CImage& im, bool linear)
{
  double sum = 0;
  int n = 0;
  for (int y = H / 4; y < 3 * H / 4; y++)
  {
    for (int x = W / 4; x < 3 * W / 4; x++)
    {
      const RGB p = pixelRGB(im, x, y);
      if (isBackground(p))
      {
        continue;
      }
      const double v = (p.r + p.g + p.b) / 3.0;
      sum += linear ? srgbToLinear(v) : v;
      n++;
    }
  }
  return n > 0 ? sum / n : 0;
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

bool samePixels(const mrpt::img::CImage& a, const mrpt::img::CImage& b)
{
  if (a.getWidth() != b.getWidth() || a.getHeight() != b.getHeight() ||
      a.channels() != b.channels())
  {
    return false;
  }
  const size_t rowBytes = a.getWidth() * a.channels();
  for (int y = 0; y < static_cast<int>(a.getHeight()); y++)
  {
    if (std::memcmp(a.ptrLine<uint8_t>(y), b.ptrLine<uint8_t>(y), rowBytes) != 0)
    {
      return false;
    }
  }
  return true;
}

const std::vector<RenderOptions> allVariants = {
    {false, false}, // unlit
    { true, false}, // lit
    { true,  true}, // lit with shadows
};

}  // namespace

// The detail map repeats uvScale times per unit of the main texture
// coordinates, along each axis:
TEST(CFBORender, DetailMapTilingPeriod)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  const auto checker = checkerImage(64, 192);

  for (const auto& ro : allVariants)
  {
    auto plane = grayPlane(128, ro.lit);
    const auto ref = renderTopView(*r, {plane}, ro);
    const int mid = static_cast<int>(meanLevel(ref, false));

    plane->assignDetailMap(checker, {4.0f, 2.0f});
    auto im = renderTopView(*r, {plane}, ro);
    // Each period has two cells:
    EXPECT_EQ(countRuns(im, true, mid), 8) << "lit=" << ro.lit << " shadows=" << ro.shadows;
    EXPECT_EQ(countRuns(im, false, mid), 4) << "lit=" << ro.lit << " shadows=" << ro.shadows;

    // With the main texture repeated twice along u, so is the detail map:
    plane->setTextureRepeat(2.0f, 1.0f);
    im = renderTopView(*r, {plane}, ro);
    EXPECT_EQ(countRuns(im, true, mid), 16) << "lit=" << ro.lit << " shadows=" << ro.shadows;
    EXPECT_EQ(countRuns(im, false, mid), 4) << "lit=" << ro.lit << " shadows=" << ro.shadows;
  }
}

// CMesh texture coordinates span the whole mesh, with u along +y and v along
// +x, as documented:
TEST(CFBORender, DetailMapTilingOnMesh)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  auto mesh = mrpt::viz::CMesh::Create(false, -1.0f, 1.0f, -1.0f, 1.0f);
  mrpt::math::CMatrixFloat Z(8, 8);
  Z.setZero();
  mesh->assignImageAndZ(solidImage(128, 128, 128), Z);
  mesh->enableLight(false);
  const auto ref = renderTopView(*r, {mesh}, {});
  const int mid = static_cast<int>(meanLevel(ref, false));

  mesh->assignDetailMap(checkerImage(64, 192), {4.0f, 2.0f});
  const auto im = renderTopView(*r, {mesh}, {});
  EXPECT_EQ(countRuns(im, true, mid), 4);   // along x: v
  EXPECT_EQ(countRuns(im, false, mid), 8);  // along y: u
}

// A detail map with an average of 50% gray keeps the brightness:
TEST(CFBORender, DetailMapKeepsMeanBrightness)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  for (const auto& ro : allVariants)
  {
    auto plane = grayPlane(160, ro.lit);
    const auto ref = renderTopView(*r, {plane}, ro);

    // A solid mid-gray detail map keeps every pixel:
    plane->assignDetailMap(solidImage(128, 128, 128), {8.0f, 8.0f});
    const auto gray = renderTopView(*r, {plane}, ro);
    EXPECT_NEAR(meanLevel(gray, false), meanLevel(ref, false), 1.5)
        << "lit=" << ro.lit << " shadows=" << ro.shadows;
    for (int i = 0; i < 20; i++)
    {
      const int x = W / 4 + i * 5;
      const int y = H / 4 + i * 3;
      const RGB a = pixelRGB(ref, x, y);
      const RGB b = pixelRGB(gray, x, y);
      EXPECT_TRUE(isNear(a, b, 2)) << "x=" << x << " y=" << y;
    }

    // A checker averaging 50% gray keeps the mean (linear) brightness, while
    // changing pixels:
    plane->assignDetailMap(checkerImage(64, 192), {8.0f, 8.0f});
    const auto checker = renderTopView(*r, {plane}, ro);
    const double refLin = meanLevel(ref, true);
    EXPECT_NEAR(meanLevel(checker, true), refLin, 0.04 * refLin)
        << "lit=" << ro.lit << " shadows=" << ro.shadows;
    EXPECT_FALSE(samePixels(checker, ref));
  }
}

// A dome detail normal map is lit on the side facing the light, also over a
// main normal map:
TEST(CFBORender, DetailNormalMapShading)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  // Central square of the plane, split into the left/right halves:
  constexpr int c = W / 2;
  constexpr int d = W / 6;

  for (const bool shadows : {false, true})
  {
    const RenderOptions ro{true, shadows};
    auto plane = grayPlane(200, true);

    const auto flat = renderTopView(*r, {plane}, ro);
    EXPECT_NEAR(
        meanGray(flat, c, c - d, c + d, c + d), meanGray(flat, c - d, c - d, c, c + d), 3.0);

    // Without a detail color map (scale 1: one dome over the plane):
    plane->assignDetailNormalMap(domeNormalMap());
    const auto dome = renderTopView(*r, {plane}, ro);
    EXPECT_GT(meanGray(dome, c, c - d, c + d, c + d), meanGray(dome, c - d, c - d, c, c + d) + 30)
        << "shadows=" << shadows;

    // Over a main normal map tilted towards the light, the whole plane is
    // brighter, but the dome is still visible:
    plane->assignNormalMap(tiltedNormalMap());
    const auto both = renderTopView(*r, {plane}, ro);
    EXPECT_GT(meanGray(both, c, c - d, c + d, c + d), meanGray(both, c - d, c - d, c, c + d) + 20)
        << "shadows=" << shadows;
    EXPECT_GT(
        meanGray(both, c - d, c - d, c + d, c + d), meanGray(dome, c - d, c - d, c + d, c + d))
        << "shadows=" << shadows;

    // A flat detail normal map keeps the main normal map:
    const auto mainOnly = [&]()
    {
      auto p = grayPlane(200, true);
      p->assignNormalMap(tiltedNormalMap());
      return renderTopView(*r, {p}, ro);
    }();
    plane->assignDetailNormalMap(solidImage(128, 128, 255));
    const auto flatDetail = renderTopView(*r, {plane}, ro);
    EXPECT_NEAR(
        meanGray(flatDetail, c - d, c - d, c + d, c + d),
        meanGray(mainOnly, c - d, c - d, c + d, c + d), 2.0)
        << "shadows=" << shadows;
    EXPECT_GT(
        meanGray(mainOnly, c - d, c - d, c + d, c + d),
        meanGray(flat, c - d, c - d, c + d, c + d) + 20)
        << "shadows=" << shadows;
  }
}

// Without detail maps, the output is exactly the same as if they did not
// exist, also after removing them, and for objects drawn after (or before)
// one with detail maps:
TEST(CFBORender, NoDetailMapsKeepsOutputUnchanged)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  for (const auto& ro : allVariants)
  {
    auto plane = grayPlane(170, ro.lit);
    plane->setPlaneCorners(-1.0f, -0.1f, -1.0f, 1.0f);
    const auto ref = renderTopView(*r, {plane}, ro);

    plane->assignDetailMap(checkerImage(64, 192), {4.0f, 4.0f});
    plane->assignDetailNormalMap(domeNormalMap());
    const auto withDetail = renderTopView(*r, {plane}, ro);
    EXPECT_FALSE(samePixels(withDetail, ref));

    plane->clearDetailMaps();
    const auto cleared = renderTopView(*r, {plane}, ro);
    EXPECT_TRUE(samePixels(cleared, ref)) << "lit=" << ro.lit << " shadows=" << ro.shadows;

    // Another object at the right half of the image, without and with detail
    // maps (same scene bounding box, hence the same shadow maps):
    auto other = grayPlane(170, ro.lit);
    other->setPlaneCorners(0.1f, 1.0f, -1.0f, 1.0f);
    const auto refTwo = renderTopView(*r, {plane, other}, ro);
    other->assignDetailMap(checkerImage(64, 192), {4.0f, 4.0f});
    other->assignDetailNormalMap(domeNormalMap());
    for (const bool otherFirst : {false, true})
    {
      const auto im = otherFirst ? renderTopView(*r, {other, plane}, ro)
                                 : renderTopView(*r, {plane, other}, ro);
      int differentPixels = 0;
      for (int y = 0; y < H; y++)
      {
        for (int x = 0; x < W / 2; x++)
        {
          const RGB a = pixelRGB(im, x, y);
          const RGB b = pixelRGB(refTwo, x, y);
          if (a.r != b.r || a.g != b.g || a.b != b.b)
          {
            differentPixels++;
          }
        }
      }
      EXPECT_EQ(differentPixels, 0)
          << "lit=" << ro.lit << " shadows=" << ro.shadows << " otherFirst=" << otherFirst;
    }
  }
}

#endif  // RUN_OFFSCREEN_RENDER_TESTS
