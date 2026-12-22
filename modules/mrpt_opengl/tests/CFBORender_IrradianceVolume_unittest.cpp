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

// Offscreen rendering tests of precomputed light (mrpt::viz::CIrradianceVolume)

#include <gtest/gtest.h>
#include <mrpt/core/config.h>  // MRPT_IS_BIG_ENDIAN
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/opengl/config.h>  // for MRPT_HAS_*
#include <mrpt/viz/CIrradianceVolume.h>
#include <mrpt/viz/CSetOfTriangles.h>
#include <mrpt/viz/CTexturedPlane.h>
#include <mrpt/viz/Scene.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "render_pixel_utils.h"

#if MRPT_HAS_OPENGL && MRPT_HAS_EGL
#define RUN_OFFSCREEN_RENDER_TESTS
#endif

#if defined(RUN_OFFSCREEN_RENDER_TESTS)

using namespace mrpt::opengl::testing;
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3Df;
using mrpt::viz::CIrradianceVolume;

namespace
{
constexpr int W = 128;
constexpr int H = 96;
constexpr float PLANE_HALF_SIZE = 1.0f;
constexpr float METERS_PER_PIXEL = 2.0f / 96;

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

/** A white horizontal square of 2 x 2 meters at height z, without any light but the ambient, seen
 * from above by an orthogonal camera. */
mrpt::viz::Scene::Ptr makeScene(float z, bool textured, bool shadows)
{
  auto scene = mrpt::viz::Scene::Create();
  const float h = PLANE_HALF_SIZE;
  if (textured)
  {
    auto plane = mrpt::viz::CTexturedPlane::Create(-h, h, -h, h);
    mrpt::img::CImage white(8, 8, mrpt::img::CH_RGB);
    white.filledRectangle({0, 0}, {7, 7}, mrpt::img::TColor::white());
    plane->assignImage(white);
    plane->enableLighting();
    plane->setLocation(0, 0, z);
    plane->materialShininess(0);
    scene->insert(plane);
  }
  else
  {
    auto tris = mrpt::viz::CSetOfTriangles::Create();
    const TPoint3Df a(-h, -h, z);
    const TPoint3Df b(h, -h, z);
    const TPoint3Df c(h, h, z);
    const TPoint3Df d(-h, h, z);
    for (const auto& t : {mrpt::viz::TTriangle(a, b, c), mrpt::viz::TTriangle(a, c, d)})
    {
      auto tri = t;
      tri.setColor(mrpt::img::TColor::white());
      tri.computeNormals();
      tris->insertTriangle(tri);
    }
    tris->materialShininess(0);
    scene->insert(tris);
  }

  auto vp = scene->getViewport();
  vp->setCustomBackgroundColor({0, 0, 0});
  vp->enableShadowCasting(shadows, 256, 256);
  auto& lp = vp->lightParameters();
  lp.lights.clear();
  lp.ambient = 0.125f;

  auto& cam = scene->getViewport()->getCamera();
  cam.setProjectiveModel(false);
  cam.setPointingAt(0, 0, z);
  cam.setZoomDistance(2 * METERS_PER_PIXEL * H);  // the image covers half of it
  cam.setAzimuthDegrees(-90);
  cam.setElevationDegrees(90);
  return scene;
}

std::vector<float> renderLinear(mrpt::opengl::CFBORender& r, const mrpt::viz::Scene& scene)
{
  std::vector<float> rgb;
  r.render_RGB_linear(scene, rgb);
  EXPECT_EQ(rgb.size(), 3U * W * H);
  return rgb;
}

/** World coordinates seen by a pixel */
TPoint3Df pointOfPixel(int px, int py, float z)
{
  return {
      (static_cast<float>(px) + 0.5f - 0.5f * W) * METERS_PER_PIXEL,
      (0.5f * H - static_cast<float>(py) - 0.5f) * METERS_PER_PIXEL, z};
}

/** A volume with random light, walls and solids, which covers most of the plane */
CIrradianceVolume::Ptr makeRandomVolume(bool withWalls)
{
  auto vol = CIrradianceVolume::Create();
  vol->setGrid({9, 9, 5}, {-0.8f, -0.8f, -0.33f}, 0.2f);
  std::mt19937 rng(1234);
  std::uniform_real_distribution<float> light(0.5f, 3.0f);
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  for (size_t i = 0; i < vol->probes().size(); i++)
  {
    auto& p = vol->probe(i, 0, 0);
    for (auto& ch : p.light)
    {
      ch = {light(rng), unit(rng) - 0.5f, unit(rng) - 0.5f, unit(rng) - 0.5f};
    }
    if (withWalls)
    {
      p.valid = unit(rng) > 0.1f;
      for (auto& d : p.freeDistance)
      {
        // Multiples of the resolution of the shader
        d = unit(rng) < 0.3f ? 0.2f * std::floor(unit(rng) * 31.0f) / 31.0f + 1e-5f
                             : CIrradianceVolume::FAR_AWAY;
      }
    }
  }
  return vol;
}

/** Shadow casting modes to test: the software GL renderer available on
 * big-endian hosts hangs in shadow render passes. */
std::vector<bool> shadowModesToTest()
{
#if MRPT_IS_BIG_ENDIAN
  return {false};
#else
  return {false, true};
#endif
}

}  // namespace

TEST(CFBORender_IrradianceVolume, SameLightAsInTheCPU)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "Cannot create an offscreen rendering context.";
  }
  for (const bool shadows : shadowModesToTest())
  {
    for (const bool textured : {false, true})
    {
      for (const bool walls : {false, true})
      {
        const float z = 0.11f;
        auto scene = makeScene(z, textured, shadows);
        const auto vol = makeRandomVolume(walls);
        scene->getViewport()->lightParameters().irradiance_volume = vol;
        const auto rgb = renderLinear(*r, *scene);

        int numInside = 0;
        int numOutside = 0;
        int numDifferent = 0;
        float maxError = 0;
        for (int y = 0; y < H; y++)
        {
          for (int x = 0; x < W; x++)
          {
            const auto p = pointOfPixel(x, y, z);
            const float distToBorder = std::max(std::abs(p.x), std::abs(p.y));
            if (distToBorder > PLANE_HALF_SIZE - 0.03f)
            {
              continue;
            }
            const float* pixel = &rgb[3 * (static_cast<size_t>(y) * W + x)];
            const auto l = vol->lightAt(p, {0, 0, 1});
            // Out of the volume, there is only ambient light:
            const mrpt::img::TColorf expected =
                l.value_or(mrpt::img::TColorf(0.125f, 0.125f, 0.125f));
            (l ? numInside : numOutside)++;
            const float error = std::max(
                {std::abs(pixel[0] - expected.R), std::abs(pixel[1] - expected.G),
                 std::abs(pixel[2] - expected.B)});
            // Pixels at the edges of cells may fall at any side:
            if (error > 0.02f)
            {
              numDifferent++;
            }
            else
            {
              maxError = std::max(maxError, error);
            }
          }
        }
        EXPECT_GT(numInside, 5000);
        EXPECT_GT(numOutside, 500);
        EXPECT_LE(numDifferent, 0.02 * numInside)
            << "shadows=" << shadows << " textured=" << textured << " walls=" << walls;
      }
    }
  }
}

TEST(CFBORender_IrradianceVolume, SurfacesSeenFromBehind)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "Cannot create an offscreen rendering context.";
  }
  // Light from below only:
  auto vol = CIrradianceVolume::Create();
  vol->setGrid({3, 3, 3}, {-2, -2, -2}, 2.0f);
  for (size_t i = 0; i < vol->probes().size(); i++)
  {
    vol->probe(i, 0, 0).light.fill({1.0f, 0, 0, -1.0f});
  }
  for (const bool textured : {false, true})
  {
    auto scene = makeScene(0, textured, false);
    scene->getViewport()->lightParameters().irradiance_volume = vol;
    const size_t center = 3 * ((H / 2) * W + W / 2);
    EXPECT_NEAR(renderLinear(*r, *scene).at(center), 0.0f, 0.01f);

    // The camera sees the bottom side now:
    scene->getViewport()->getCamera().setElevationDegrees(-90);
    EXPECT_NEAR(renderLinear(*r, *scene).at(center), 2.0f, 0.01f);
  }
}

TEST(CFBORender_IrradianceVolume, GlossySurfacesReflectTheLight)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "Cannot create an offscreen rendering context.";
  }
  auto vol = CIrradianceVolume::Create();
  vol->setGrid({3, 3, 3}, {-2, -2, -2}, 2.0f);
  for (size_t i = 0; i < vol->probes().size(); i++)
  {
    vol->probe(i, 0, 0).light.fill({1.0f, 0, 0, 0});
  }
  auto scene = makeScene(0, true, false);
  scene->getViewport()->lightParameters().irradiance_volume = vol;
  auto& plane = *scene->getByClass<mrpt::viz::CTexturedPlane>();
  plane.materialShininess(1.0f);
  const size_t center = 3 * ((H / 2) * W + W / 2);
  EXPECT_NEAR(renderLinear(*r, *scene).at(center), 1.04f, 0.01f);
  scene->getViewport()->getCamera().setElevationDegrees(15);
  const float grazing = renderLinear(*r, *scene).at(center);
  EXPECT_NEAR(
      grazing, 1.04f + 0.96f * std::pow(1.0f - std::sin(mrpt::DEG2RAD(15.0f)), 5.0f), 0.02f);
}

TEST(CFBORender_IrradianceVolume, CanBeChangedAndRemoved)
{
  auto r = makeRenderer();
  if (!r)
  {
    GTEST_SKIP() << "Cannot create an offscreen rendering context.";
  }
  auto scene = makeScene(0, true, false);
  auto& volume = scene->getViewport()->lightParameters().irradiance_volume;
  const size_t center = 3 * ((H / 2) * W + W / 2);
  const auto before = renderLinear(*r, *scene);
  EXPECT_NEAR(before.at(center), 0.125f, 0.002f);

  for (const float level : {0.5f, 7.0f})
  {
    auto vol = CIrradianceVolume::Create();
    vol->setGrid({3, 3, 3}, {-2, -2, -2}, 2.0f);
    for (size_t i = 0; i < vol->probes().size(); i++)
    {
      vol->probe(i, 0, 0).light.fill({level, 0, 0, 0});
    }
    volume = vol;
    EXPECT_NEAR(renderLinear(*r, *scene).at(center), level, 0.01f * level);
  }

  // An empty volume is like none:
  volume = CIrradianceVolume::Create();
  EXPECT_EQ(renderLinear(*r, *scene), before);
  volume.reset();
  EXPECT_EQ(renderLinear(*r, *scene), before);
}

#endif  // RUN_OFFSCREEN_RENDER_TESTS
