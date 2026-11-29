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
 *  period, brightness, detail normal maps, updates, alpha, instancing, and
 *  unchanged output without them.
 */

#include <gtest/gtest.h>
#include <mrpt/core/config.h>  // MRPT_IS_BIG_ENDIAN
#include <mrpt/math/CMatrixDynamic.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/opengl/config.h>  // for MRPT_HAS_*
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/CTexturedPlane.h>
#include <mrpt/viz/Scene.h>
#include <mrpt/viz/Viewport.h>

#include <algorithm>
#include <cmath>
#include <cstring>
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
  /** Direction of the light rays (unit vector), coming from +X by default */
  mrpt::math::TVector3Df lightDir{-0.894427f, 0.0f, -0.447214f};
};

/** A scene with the objects seen from straight above (+X to the right, +Y
 *  up), over a blue background, lit by one directional light. */
mrpt::viz::Scene::Ptr topViewScene(
    const std::vector<mrpt::viz::CVisualObject::Ptr>& objs, const RenderOptions& ro)
{
  auto scene = mrpt::viz::Scene::Create();
  auto vp = scene->getViewport();
  vp->setCustomBackgroundColor(mrpt::img::TColorf(0, 0, 1));
  auto& lp = vp->lightParameters();
  lp.lights.clear();
  mrpt::viz::TLight sun;
  sun.type = mrpt::viz::TLightType::Directional;
  sun.direction = ro.lightDir;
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
  return scene;
}

mrpt::img::CImage render(mrpt::opengl::CFBORender& r, const mrpt::viz::Scene& scene)
{
  mrpt::img::CImage frame(W, H, mrpt::img::CH_RGB);
  r.render_RGB(scene, frame);
  return frame;
}

mrpt::img::CImage renderTopView(
    mrpt::opengl::CFBORender& r,
    const std::vector<mrpt::viz::CVisualObject::Ptr>& objs,
    const RenderOptions& ro)
{
  return render(r, *topViewScene(objs, ro));
}

/** A plane spanning [-1,1]^2 with a solid texture of the given gray level */
mrpt::viz::CTexturedPlane::Ptr grayPlane(uint8_t gray, bool lit)
{
  auto plane = mrpt::viz::CTexturedPlane::Create(-1, 1, -1, 1);
  plane->enableLighting(lit);
  plane->assignImage(solidImage(gray, gray, gray));
  return plane;
}

/** A flat CMesh spanning [-1,1]^2 with a solid texture. Its texture
 *  coordinates are mirrored with respect to the plane: u along +y, v along
 *  +x (or -x, with reversedX, which also makes its triangles clockwise). */
mrpt::viz::CMesh::Ptr grayMesh(uint8_t gray, bool lit, bool reversedX = false)
{
  const float x0 = reversedX ? 1.0f : -1.0f;
  auto mesh = mrpt::viz::CMesh::Create(false, x0, -x0, -1.0f, 1.0f);
  mrpt::math::CMatrixFloat Z(8, 8);
  Z.setZero();
  mesh->assignImageAndZ(solidImage(gray, gray, gray), Z);
  mesh->enableLight(lit);
  return mesh;
}

bool isBackground(const RGB& p) { return p.b > p.r + 80; }

/** First and last non-background pixel along the central row (horizontal)
 *  or column. */
std::pair<int, int> objectExtent(const mrpt::img::CImage& im, bool horizontal)
{
  int first = -1;
  int last = -1;
  const int n = horizontal ? W : H;
  for (int i = 0; i < n; i++)
  {
    const RGB p = horizontal ? pixelRGB(im, i, H / 2) : pixelRGB(im, W / 2, i);
    if (!isBackground(p))
    {
      if (first < 0)
      {
        first = i;
      }
      last = i;
    }
  }
  return {first, last};
}

/** Number of runs of pixels above/below `mid` along a horizontal (or
 *  vertical) probe line across the objects. The probe line passes through
 *  the middle of a checker cell, given the number of cells of the object
 *  across the probe direction. Pixels within +-margin of mid (cell borders)
 *  are skipped, and runs restart at the background. */
int countRuns(
    const mrpt::img::CImage& im, bool horizontal, int cellsAcross, int mid, int margin = 12)
{
  const auto [lo, hi] = objectExtent(im, !horizontal);
  if (lo < 0)
  {
    return 0;
  }
  const int line = static_cast<int>(std::lround(lo + (hi - lo) * (0.5 + 0.5 / cellsAcross)));
  int runs = 0;
  int last = 0;
  const int n = horizontal ? W : H;
  for (int i = 0; i < n; i++)
  {
    const RGB p = horizontal ? pixelRGB(im, i, line) : pixelRGB(im, line, i);
    if (isBackground(p))
    {
      last = 0;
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

double linearToSrgb(double c)
{
  const double v = c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1 / 2.4) - 0.055;
  return 255.0 * v;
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

/** Number of pixels in the region that differ from `ref` by more than tol */
int differentPixels(
    const mrpt::img::CImage& a, const mrpt::img::CImage& b, int x0, int x1, int tol = 0)
{
  int n = 0;
  for (int y = 0; y < H; y++)
  {
    for (int x = x0; x < x1; x++)
    {
      if (!isNear(pixelRGB(a, x, y), pixelRGB(b, x, y), tol))
      {
        n++;
      }
    }
  }
  return n;
}

// Shadows are not tested on big-endian hosts, whose software renderer hangs in
// shadow passes:
#if MRPT_IS_BIG_ENDIAN
const std::vector<bool> shadowOptions = {false};
#else
const std::vector<bool> shadowOptions = {false, true};
#endif

const std::vector<RenderOptions> allVariants = {
    {false, false, {-0.894427f, 0.0f, -0.447214f}}, // unlit
    { true, false, {-0.894427f, 0.0f, -0.447214f}}, // lit
#if !MRPT_IS_BIG_ENDIAN
    { true,  true, {-0.894427f, 0.0f, -0.447214f}}, // lit with shadows
#endif
};

std::string variantName(const RenderOptions& ro)
{
  return std::string("lit=") + (ro.lit ? "1" : "0") + " shadows=" + (ro.shadows ? "1" : "0");
}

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

    // Each period has two cells:
    plane->assignDetailMap(checker, {4.0f, 2.0f});
    auto im = renderTopView(*r, {plane}, ro);
    EXPECT_EQ(countRuns(im, true, 4, mid), 8) << variantName(ro);
    EXPECT_EQ(countRuns(im, false, 8, mid), 4) << variantName(ro);

    // With the main texture repeated twice along u, so is the detail map:
    plane->setTextureRepeat(2.0f, 1.0f);
    im = renderTopView(*r, {plane}, ro);
    EXPECT_EQ(countRuns(im, true, 4, mid), 16) << variantName(ro);
    EXPECT_EQ(countRuns(im, false, 16, mid), 4) << variantName(ro);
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
  auto mesh = grayMesh(128, false);
  const auto ref = renderTopView(*r, {mesh}, {});
  const int mid = static_cast<int>(meanLevel(ref, false));

  mesh->assignDetailMap(checkerImage(64, 192), {4.0f, 2.0f});
  const auto im = renderTopView(*r, {mesh}, {});
  EXPECT_EQ(countRuns(im, true, 8, mid), 4);   // along x: v
  EXPECT_EQ(countRuns(im, false, 4, mid), 8);  // along y: u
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
    EXPECT_NEAR(meanLevel(gray, false), meanLevel(ref, false), 1.5) << variantName(ro);
    EXPECT_EQ(differentPixels(gray, ref, W / 4, 3 * W / 4, 2), 0) << variantName(ro);

    // A checker averaging 50% gray keeps the mean (linear) brightness, while
    // changing pixels:
    plane->assignDetailMap(checkerImage(64, 192), {8.0f, 8.0f});
    const auto checker = renderTopView(*r, {plane}, ro);
    const double refLin = meanLevel(ref, true);
    EXPECT_NEAR(meanLevel(checker, true), refLin, 0.04 * refLin) << variantName(ro);
    EXPECT_GT(differentPixels(checker, ref, 0, W), 0) << variantName(ro);
  }
}

// A dome detail normal map is lit on the side facing the light, for lights
// from +X and +Y (green-up convention), with plane and CMesh texture
// coordinates (the latter, mirrored), alone or over a main normal map. Also
// on a mesh with clockwise triangles, since the relief follows the normals:
TEST(CFBORender, DetailNormalMapShading)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  // Central square of the object, split into halves:
  constexpr int c = W / 2;
  constexpr int d = W / 6;
  const mrpt::math::TVector3Df fromX{-0.894427f, 0.0f, -0.447214f};
  const mrpt::math::TVector3Df fromY{0.0f, -0.894427f, -0.447214f};

  for (const bool shadows : shadowOptions)
  {
    for (const std::string kind : {"plane", "mesh", "reversed mesh"})
    {
      const auto makeObj = [&kind]() -> mrpt::viz::CVisualObject::Ptr
      {
        if (kind == "plane")
        {
          return grayPlane(200, true);
        }
        return grayMesh(200, true, kind == "reversed mesh");
      };
      const std::string name = kind + " shadows=" + (shadows ? "1" : "0");
      auto obj = makeObj();
      auto* tt = dynamic_cast<mrpt::viz::VisualObjectParams_TexturedTriangles*>(obj.get());
      ASSERT_TRUE(tt != nullptr);

      const auto flat = renderTopView(*r, {obj}, {true, shadows, fromX});
      EXPECT_NEAR(
          meanGray(flat, c, c - d, c + d, c + d), meanGray(flat, c - d, c - d, c, c + d), 3.0)
          << name;

      // Without a detail color map (scale 1: one dome over the object):
      tt->assignDetailNormalMap(domeNormalMap());
      const auto domeX = renderTopView(*r, {obj}, {true, shadows, fromX});
      EXPECT_GT(
          meanGray(domeX, c, c - d, c + d, c + d), meanGray(domeX, c - d, c - d, c, c + d) + 30)
          << name;

      // Light from +Y (screen up, lower pixel rows):
      const auto domeY = renderTopView(*r, {obj}, {true, shadows, fromY});
      EXPECT_GT(
          meanGray(domeY, c - d, c - d, c + d, c), meanGray(domeY, c - d, c, c + d, c + d) + 30)
          << name;
    }

    // Over a main normal map tilted towards the light (+u, i.e. +X on the
    // plane), the plane is brighter, but the dome is still visible:
    const RenderOptions ro{true, shadows, fromX};
    auto plane = grayPlane(200, true);
    plane->assignDetailNormalMap(domeNormalMap());
    const auto dome = renderTopView(*r, {plane}, ro);
    plane->assignNormalMap(tiltedNormalMap());
    const auto both = renderTopView(*r, {plane}, ro);
    EXPECT_GT(meanGray(both, c, c - d, c + d, c + d), meanGray(both, c - d, c - d, c, c + d) + 20)
        << "shadows=" << shadows;
    EXPECT_GT(
        meanGray(both, c - d, c - d, c + d, c + d), meanGray(dome, c - d, c - d, c + d, c + d))
        << "shadows=" << shadows;

    // A flat detail normal map keeps the main normal map:
    auto mainOnly = grayPlane(200, true);
    mainOnly->assignNormalMap(tiltedNormalMap());
    const auto mainOnlyIm = renderTopView(*r, {mainOnly}, ro);
    plane->assignDetailNormalMap(solidImage(128, 128, 255));
    const auto flatDetail = renderTopView(*r, {plane}, ro);
    EXPECT_NEAR(
        meanGray(flatDetail, c - d, c - d, c + d, c + d),
        meanGray(mainOnlyIm, c - d, c - d, c + d, c + d), 2.0)
        << "shadows=" << shadows;
  }
}

// Without detail maps, the output is the analytic one: exactly the texture
// color if unlit, and Lambertian shading if lit:
TEST(CFBORender, NoDetailMapsAbsoluteOutput)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  for (const bool lit : {false, true})
  {
    const RenderOptions ro{
        lit, false, {-0.894427f, 0.0f, -0.447214f}
    };
    auto plane = grayPlane(170, lit);
    const auto check = [&](const mrpt::img::CImage& im, const char* when)
    {
      // ambient (white hemisphere) + diffuse * cos(angle between the normal
      // and the light):
      const double expected = lit ? linearToSrgb(srgbToLinear(170) * (0.05 + 0.447214)) : 170.0;
      int n = 0;
      for (int y = H / 4; y < 3 * H / 4; y++)
      {
        for (int x = W / 4; x < 3 * W / 4; x++)
        {
          const RGB p = pixelRGB(im, x, y);
          if (lit)
          {
            EXPECT_NEAR(p.r, expected, 1.0) << when << " x=" << x << " y=" << y;
          }
          else
          {
            EXPECT_EQ(p.r, 170) << when << " x=" << x << " y=" << y;
          }
          EXPECT_EQ(p.r, p.g);
          EXPECT_EQ(p.r, p.b);
          n++;
          if (HasFailure())
          {
            return;
          }
        }
      }
      EXPECT_GT(n, 0);
    };
    check(renderTopView(*r, {plane}, ro), "never assigned");

    plane->assignDetailMap(checkerImage(64, 192), {4.0f, 4.0f});
    plane->assignDetailNormalMap(domeNormalMap());
    plane->clearDetailMaps();
    check(renderTopView(*r, {plane}, ro), "cleared");
  }
}

// Without detail maps, the output does not change, also after removing them,
// and for objects drawn after (or before) one with detail maps:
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
    EXPECT_GT(differentPixels(withDetail, ref, 0, W), 0);

    plane->clearDetailMaps();
    const auto cleared = renderTopView(*r, {plane}, ro);
    EXPECT_EQ(differentPixels(cleared, ref, 0, W), 0) << variantName(ro);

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
      EXPECT_EQ(differentPixels(im, refTwo, 0, W / 2), 0)
          << variantName(ro) << " otherFirst=" << otherFirst;
    }
  }
}

// Changes of the detail maps of an object in an already compiled scene:
TEST(CFBORender, DetailMapsUpdateCompiledScene)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  for (const auto& ro : allVariants)
  {
    auto plane = grayPlane(128, ro.lit);
    const auto scene = topViewScene({plane}, ro);
    const auto ref = render(*r, *scene);
    const int mid = static_cast<int>(meanLevel(ref, false));

    plane->assignDetailMap(checkerImage(64, 192), {4.0f, 2.0f});
    auto im = render(*r, *scene);
    EXPECT_EQ(countRuns(im, true, 4, mid), 8) << variantName(ro);

    plane->setDetailMapUVScale({2.0f, 3.0f});
    im = render(*r, *scene);
    EXPECT_EQ(countRuns(im, true, 6, mid), 4) << variantName(ro);
    EXPECT_EQ(countRuns(im, false, 4, mid), 6) << variantName(ro);

    plane->assignDetailMap(solidImage(128, 128, 128), {2.0f, 3.0f});
    im = render(*r, *scene);
    EXPECT_EQ(differentPixels(im, ref, 0, W, 2), 0) << variantName(ro);

    plane->clearDetailMaps();
    im = render(*r, *scene);
    EXPECT_EQ(differentPixels(im, ref, 0, W), 0) << variantName(ro);
  }
}

// Detail maps do not change the alpha of blended textures:
TEST(CFBORender, DetailMapKeepsAlpha)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  const auto halfAlpha = [](uint8_t gray)
  {
    auto plane = mrpt::viz::CTexturedPlane::Create(-1, 1, -1, 1);
    mrpt::img::CImage alpha(8, 8, mrpt::img::CH_GRAY);
    for (int y = 0; y < 8; y++)
    {
      for (int x = 0; x < 8; x++)
      {
        alpha.at<uint8_t>(x, y) = 128;
      }
    }
    plane->assignImage(solidImage(gray, gray, gray), alpha);
    return plane;
  };
  // A black detail map makes the plane color black, but it is still half
  // transparent over the blue background:
  const auto black = renderTopView(*r, {halfAlpha(0)}, {});
  auto plane = halfAlpha(200);
  plane->assignDetailMap(solidImage(0, 0, 0), {4.0f, 4.0f});
  const auto detailed = renderTopView(*r, {plane}, {});
  EXPECT_EQ(differentPixels(detailed, black, 0, W, 1), 0);
  const RGB p = pixelRGB(detailed, W / 2, H / 2);
  EXPECT_LT(p.r, 5);
  EXPECT_GT(p.b, 100);
  EXPECT_LT(p.b, 250);
}

// Several copies of one object with detail maps, drawn instanced:
TEST(CFBORender, DetailMapOnInstancedCopies)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "No offscreen rendering context available";
  }
  auto plane = grayPlane(128, false);
  plane->setPlaneCorners(-0.3f, 0.3f, -0.3f, 0.3f);
  plane->setAlphaMode(mrpt::viz::TAlphaMode::Opaque);  // only opaque ones are instanced
  std::vector<mrpt::viz::CVisualObject::Ptr> copies;
  for (const double x : {-0.7, 0.0, 0.7})
  {
    auto grp = mrpt::viz::CSetOfObjects::Create();
    grp->insert(plane);
    grp->setLocation(x, 0, 0);
    copies.push_back(grp);
  }
  const auto ref = renderTopView(*r, copies, {});
  const int mid = static_cast<int>(meanLevel(ref, false));

  plane->assignDetailMap(checkerImage(64, 192), {2.0f, 2.0f});
  const auto im = renderTopView(*r, copies, {});
  EXPECT_GT(r->compiledScene()->getViewport("main")->lastRenderStats().numInstancedDrawCalls, 0U);
  EXPECT_EQ(countRuns(im, true, 4, mid), 3 * 4);
}

#endif  // RUN_OFFSCREEN_RENDER_TESTS
