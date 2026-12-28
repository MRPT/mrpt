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

// CFBORender high dynamic range: exposure, white balance, glow, tone curve,
// and linear light output.

#include <gtest/gtest.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/opengl/FrameBuffer.h>
#include <mrpt/opengl/config.h>  // for MRPT_HAS_*
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/Scene.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "render_pixel_utils.h"

#if MRPT_HAS_OPENGL && MRPT_HAS_EGL
#define RUN_OFFSCREEN_RENDER_TESTS

#include <mrpt/opengl/opengl_api.h>
#endif

#if defined(RUN_OFFSCREEN_RENDER_TESTS)

using namespace mrpt::opengl::testing;
using mrpt::math::TPoint3D;
using mrpt::opengl::CFBORender;
using HDR = mrpt::opengl::CFBORender::HDRParameters;

namespace
{
constexpr int W = 320;
constexpr int H = 240;

// Pixels well inside each half of the image of twoPanelsScene():
constexpr int LEFT_U = W / 4;
constexpr int RIGHT_U = 3 * W / 4;
constexpr int MID_V = H / 2;

std::unique_ptr<CFBORender> makeRenderer(int width = W, int height = H)
{
  try
  {
    return std::make_unique<CFBORender>(width, height);
  }
  catch (const std::exception&)
  {
    return nullptr;
  }
}

mrpt::img::TCamera pinholeCamera(int width = W, int height = H)
{
  mrpt::img::TCamera c;
  c.ncols = width;
  c.nrows = height;
  c.fx(200.0 * width / W);
  c.fy(200.0 * width / W);
  c.cx(width / 2.0);
  c.cy(height / 2.0);
  return c;
}

/** A panel facing a camera at the origin that looks along +Z */
void addPanel(
    mrpt::viz::Scene& scene, double x0, double x1, double halfHeight, const mrpt::img::TColorf& c)
{
  auto box = mrpt::viz::CBox::Create(TPoint3D(x0, -halfHeight, 2.0), TPoint3D(x1, halfHeight, 2.1));
  box->setColor(c);
  box->enableBoxBorder(false);
  box->materialSpecularExponent(1.0f);
  box->materialShininess(0.0f);
  scene.insert(box);
}

mrpt::viz::Scene::Ptr emptyScene(const mrpt::img::TColorf& light, float intensity)
{
  auto scene = mrpt::viz::Scene::Create();
  auto vp = scene->getViewport();
  vp->setCustomBackgroundColor({0.0f, 0.0f, 0.0f});

  // One light, right from the camera, and nothing else:
  auto& lp = vp->lightParameters();
  lp.ambient = 0.0f;
  lp.lights.clear();
  lp.lights.push_back(mrpt::viz::TLight::Directional({0.0f, 0.0f, 1.0f}, light, intensity, 0.0f));

  auto& cam = vp->getCamera();
  cam.set6DOFMode(true);
  cam.setPose(mrpt::poses::CPose3D());
  cam.setProjectiveFromPinhole(pinholeCamera());
  return scene;
}

/** The left half of the image reflects 1/2 of the light, the right half all of it. */
mrpt::viz::Scene::Ptr twoPanelsScene(
    float intensity, const mrpt::img::TColorf& light = {1.0f, 1.0f, 1.0f})
{
  auto scene = emptyScene(light, intensity);
  addPanel(*scene, -5.0, 0.0, 5.0, {0.5f, 0.5f, 0.5f});
  addPanel(*scene, 0.0, 5.0, 5.0, {1.0f, 1.0f, 1.0f});
  return scene;
}

/** All effects off: just the tone curve that clips, and a fixed exposure. */
HDR manualExposure(float ev)
{
  HDR p;
  p.enabled = true;
  p.exposureMode = HDR::ExposureMode::Manual;
  p.exposureEV = ev;
  p.whiteBalance = 0.0f;
  p.glow = 0.0f;
  p.toneCurve = HDR::ToneCurve::Clip;
  return p;
}

HDR autoExposure()
{
  HDR p = manualExposure(0.0f);
  p.exposureMode = HDR::ExposureMode::Automatic;
  return p;
}

mrpt::img::CImage render(CFBORender& r, const mrpt::viz::Scene& scene)
{
  mrpt::img::CImage frame;
  r.render_RGB(scene, frame);
  return frame;
}

int maxDifference(const mrpt::img::CImage& a, const mrpt::img::CImage& b)
{
  int worst = 0;
  for (int v = 0; v < static_cast<int>(a.getHeight()); v++)
  {
    for (int u = 0; u < static_cast<int>(a.getWidth()); u++)
    {
      const auto p = pixelRGB(a, u, v);
      const auto q = pixelRGB(b, u, v);
      worst = std::max({worst, std::abs(p.r - q.r), std::abs(p.g - q.g), std::abs(p.b - q.b)});
    }
  }
  return worst;
}

double meanLevel(const mrpt::img::CImage& im)
{
  double sum = 0;
  for (int v = 0; v < static_cast<int>(im.getHeight()); v++)
  {
    for (int u = 0; u < static_cast<int>(im.getWidth()); u++)
    {
      const auto p = pixelRGB(im, u, v);
      sum += p.r + p.g + p.b;
    }
  }
  return sum / (3.0 * static_cast<double>(im.getWidth()) * static_cast<double>(im.getHeight()));
}

/** Linear light in [0,1] to an 8-bit sRGB level */
int sRGBLevel(double c)
{
  c = std::min(c, 1.0);
  const double s = c <= 0.0031308 ? 12.92 * c : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
  return static_cast<int>(std::lround(255.0 * s));
}
}  // namespace

#define MAKE_RENDERER_OR_SKIP(NAME_)                           \
  auto NAME_ = makeRenderer();                                 \
  if (!(NAME_))                                                \
  {                                                            \
    GTEST_SKIP() << "No offscreen OpenGL rendering available"; \
  }

TEST(CFBORender_HDR, OffByDefaultAndDisablingItRestoresTheImage)
{
  MAKE_RENDERER_OR_SKIP(r);
  EXPECT_FALSE(r->getHDR().enabled);

  const auto scene = twoPanelsScene(0.7f);
  const auto before = render(*r, *scene);

  HDR p = autoExposure();
  p.glow = 0.2f;
  p.toneCurve = HDR::ToneCurve::Filmic;
  r->setHDR(p);
  EXPECT_TRUE(r->getHDR().enabled);
  EXPECT_GT(maxDifference(before, render(*r, *scene)), 5);

  p.enabled = false;
  r->setHDR(p);
  EXPECT_EQ(maxDifference(before, render(*r, *scene)), 0);
}

TEST(CFBORender_HDR, NeutralSettingsGiveTheUsualImage)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(0.7f);
  const auto usual = render(*r, *scene);
  r->setHDR(manualExposure(0.0f));
  // Up to rounding:
  EXPECT_LE(maxDifference(usual, render(*r, *scene)), 1);
}

TEST(CFBORender_HDR, BackgroundColorIsKept)
{
  MAKE_RENDERER_OR_SKIP(r);
  auto scene = mrpt::viz::Scene::Create();
  scene->getViewport()->setCustomBackgroundColor({0.8f, 0.5f, 0.02f});
  const auto usual = render(*r, *scene);
  EXPECT_TRUE(isNear(pixelRGB(usual, LEFT_U, MID_V), RGB{204, 128, 5}, 1));
  r->setHDR(manualExposure(0.0f));
  EXPECT_LE(maxDifference(usual, render(*r, *scene)), 1);

  // The next image without HDR is not affected:
  r->setHDR({});
  EXPECT_EQ(maxDifference(usual, render(*r, *scene)), 0);
}

TEST(CFBORender_HDR, GammaCorrectionFlagIsIgnored)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(0.7f);
  auto& gamma = scene->getViewport()->lightParameters().gamma_correction;
  const auto usual = render(*r, *scene);
  gamma = false;
  EXPECT_GT(maxDifference(usual, render(*r, *scene)), 20);

  // The light is always linear, and always encoded into sRGB images:
  r->setHDR(manualExposure(0.0f));
  const auto withoutGamma = render(*r, *scene);
  gamma = true;
  EXPECT_EQ(maxDifference(withoutGamma, render(*r, *scene)), 0);
  EXPECT_LE(maxDifference(withoutGamma, usual), 1);
}

TEST(CFBORender_HDR, VeryBrightSurfacesStayDistinct)
{
  MAKE_RENDERER_OR_SKIP(r);
  // Surfaces 10 and 20 times brighter than white:
  const auto scene = twoPanelsScene(20.0f);

  const auto usual = render(*r, *scene);
  EXPECT_EQ(pixelRGB(usual, LEFT_U, MID_V).g, 255);
  EXPECT_EQ(pixelRGB(usual, RIGHT_U, MID_V).g, 255);

  r->setHDR(manualExposure(-5.0f));  // 1/32
  const auto im = render(*r, *scene);
  EXPECT_NEAR(pixelRGB(im, LEFT_U, MID_V).g, sRGBLevel(10.0 / 32), 2);
  EXPECT_NEAR(pixelRGB(im, RIGHT_U, MID_V).g, sRGBLevel(20.0 / 32), 2);
  EXPECT_EQ(r->lastExposureEV(), -5.0f);

  // The filmic curve does not clip them, even without lowering the exposure as much:
  HDR p = manualExposure(-3.0f);
  p.toneCurve = HDR::ToneCurve::Filmic;
  r->setHDR(p);
  const auto filmic = render(*r, *scene);
  EXPECT_LT(pixelRGB(filmic, LEFT_U, MID_V).g + 10, pixelRGB(filmic, RIGHT_U, MID_V).g);
  EXPECT_LT(pixelRGB(filmic, RIGHT_U, MID_V).g, 255);
}

TEST(CFBORender_HDR, AutomaticExposureCompensatesTheSceneLight)
{
  MAKE_RENDERER_OR_SKIP(r);
  r->setHDR(autoExposure());

  const auto dim = render(*r, *twoPanelsScene(0.5f));
  const float evDim = r->lastExposureEV();
  const auto bright = render(*r, *twoPanelsScene(4.0f));
  const float evBright = r->lastExposureEV();

  EXPECT_NEAR(meanLevel(dim), meanLevel(bright), 2.0);
  EXPECT_NEAR(evDim - evBright, 3.0f, 0.05f);  // 8 times more light: 3 stops

  // The log-average luminance of the image is the key:
  const double logAverage = std::sqrt(0.5 * 1.0) * 4.0;
  EXPECT_NEAR(evBright, std::log2(r->getHDR().autoKey / logAverage), 0.1);
}

TEST(CFBORender_HDR, AutomaticExposureIncludesTheGlow)
{
  // Most of the image is dark, except a small and very bright area. The second
  // size is not a multiple of the blocks used to measure the light.
  const auto scene = emptyScene({1.0f, 1.0f, 1.0f}, 20.0f);
  addPanel(*scene, -5.0, 0.5, 5.0, {0.001f, 0.001f, 0.001f});
  addPanel(*scene, 0.5, 0.8, 0.3, {1.0f, 1.0f, 1.0f});
  for (const auto& [width, height] : std::vector<std::pair<int, int>>{
           { 320, 240},
           {1030, 590}
  })
  {
    auto r = makeRenderer(width, height);
    if (!r)
    {
      GTEST_SKIP() << "No offscreen OpenGL rendering available";
    }
    scene->getViewport()->getCamera().setProjectiveFromPinhole(pinholeCamera(width, height));
    float evWithoutGlow = 0;
    for (const float glow : {0.0f, 0.2f})
    {
      auto p = autoExposure();
      p.glow = glow;
      p.autoMinEV = -20.0f;
      p.autoMaxEV = 14.0f;
      r->setHDR(p);
      std::vector<float> light;
      r->render_RGB_linear(*scene, light);
      (void)render(*r, *scene);

      // The log-average of the light of complete blocks of pixels:
      int block = 4;
      while (std::max((width + 3) / 4 * 4, (height + 3) / 4 * 4) / block > 64)
      {
        block *= 2;
      }
      double sumLog = 0;
      int numBlocks = 0;
      for (int v0 = 0; v0 + block <= height; v0 += block)
      {
        for (int u0 = 0; u0 + block <= width; u0 += block)
        {
          double sum = 0;
          for (int v = v0; v < v0 + block; v++)
          {
            for (int u = u0; u < u0 + block; u++)
            {
              sum += light[3 * (static_cast<size_t>(v) * width + u)];
            }
          }
          sumLog += std::log2(1e-4 + sum / (block * block));
          numBlocks++;
        }
      }
      // Glow is only evaluated at the center of the blocks:
      EXPECT_NEAR(
          r->lastExposureEV(), std::log2(p.autoKey) - sumLog / numBlocks, glow > 0 ? 0.1 : 0.02)
          << "width=" << width << " glow=" << glow;
      if (glow == 0)
      {
        evWithoutGlow = r->lastExposureEV();
      }
      else
      {
        EXPECT_LT(r->lastExposureEV(), evWithoutGlow - 0.5f);
      }
    }
  }
}

TEST(CFBORender_HDR, AutomaticExposureLimits)
{
  MAKE_RENDERER_OR_SKIP(r);
  HDR p = autoExposure();
  p.autoMinEV = -1.0f;
  p.autoMaxEV = 1.0f;
  r->setHDR(p);

  (void)render(*r, *twoPanelsScene(100.0f));
  EXPECT_FLOAT_EQ(r->lastExposureEV(), p.autoMinEV);
  (void)render(*r, *twoPanelsScene(0.001f));
  EXPECT_FLOAT_EQ(r->lastExposureEV(), p.autoMaxEV);

  // Nothing to see at all:
  const auto black = render(*r, *emptyScene({1.0f, 1.0f, 1.0f}, 1.0f));
  EXPECT_FLOAT_EQ(r->lastExposureEV(), p.autoMaxEV);
  EXPECT_EQ(meanLevel(black), 0.0);

  // New limits also apply to an exposure that is locked:
  p.autoAdaptation = 0.0f;
  p.autoMaxEV = 0.5f;
  r->setHDR(p);
  (void)render(*r, *twoPanelsScene(0.001f));
  EXPECT_FLOAT_EQ(r->lastExposureEV(), p.autoMaxEV);
}

TEST(CFBORender_HDR, AutomaticExposureAdaptation)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto dim = twoPanelsScene(0.5f);
  const auto bright = twoPanelsScene(4.0f);

  // The first image is always well exposed, even if locked:
  HDR p = autoExposure();
  p.autoAdaptation = 0.0f;
  r->setHDR(p);
  const auto dimImage = render(*r, *dim);
  const float evDim = r->lastExposureEV();
  EXPECT_NEAR(evDim, std::log2(p.autoKey / (std::sqrt(0.5) * 0.5)), 0.1);

  // Locked: the light changes, the exposure does not.
  const auto lockedImage = render(*r, *bright);
  EXPECT_EQ(r->lastExposureEV(), evDim);
  EXPECT_GT(meanLevel(lockedImage), meanLevel(dimImage) + 40);

  // Half way (in stops) in each image. Changing the settings keeps the current exposure:
  p.autoAdaptation = 0.5f;
  r->setHDR(p);
  (void)render(*r, *bright);
  EXPECT_NEAR(r->lastExposureEV(), evDim - 1.5f, 0.05f);
  (void)render(*r, *bright);
  EXPECT_NEAR(r->lastExposureEV(), evDim - 2.25f, 0.05f);
}

TEST(CFBORender_HDR, WhiteBalance)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(0.8f, {1.0f, 0.8f, 0.5f});

  const auto redMinusBlue = [&](float strength)
  {
    HDR p = autoExposure();
    p.whiteBalance = strength;
    r->setHDR(p);
    const auto px = pixelRGB(render(*r, *scene), LEFT_U, MID_V);
    return px.r - px.b;
  };
  const int none = redMinusBlue(0.0f);
  const int half = redMinusBlue(0.5f);
  const int full = redMinusBlue(1.0f);
  EXPECT_GT(none, 25);
  EXPECT_LT(half, none - 8);
  EXPECT_GT(half, full + 8);
  EXPECT_NEAR(full, 0, 3);
}

TEST(CFBORender_HDR, GlowSpreadsLightAroundBrightAreas)
{
  MAKE_RENDERER_OR_SKIP(r);
  // A narrow and very bright panel at the image center, all the rest is black:
  const auto scene = emptyScene({1.0f, 1.0f, 1.0f}, 10.0f);
  addPanel(*scene, -0.1, 0.1, 0.1, {1.0f, 1.0f, 1.0f});

  HDR p = manualExposure(0.0f);
  r->setHDR(p);
  const auto sharp = render(*r, *scene);
  p.glow = 0.05f;
  r->setHDR(p);
  const auto glow = render(*r, *scene);

  EXPECT_EQ(pixelRGB(sharp, W / 2, MID_V).g, 255);
  EXPECT_EQ(pixelRGB(glow, W / 2, MID_V).g, 255);

  const int nearby = pixelRGB(glow, W / 2 + 18, MID_V).g;
  const int away = pixelRGB(glow, W / 2 + 60, MID_V).g;
  EXPECT_EQ(pixelRGB(sharp, W / 2 + 18, MID_V).g, 0);
  EXPECT_GT(nearby, 20);
  EXPECT_LT(away, nearby);

  // The scene is symmetric, so the glow must be too. Vertically, up to the
  // size of its blocks of pixels, since the image center is not between two:
  int worstX = 0;
  int worstY = 0;
  for (int v = 0; v < H; v++)
  {
    for (int u = 0; u < W; u++)
    {
      const int c = pixelRGB(glow, u, v).g;
      worstX = std::max(worstX, std::abs(c - pixelRGB(glow, W - 1 - u, v).g));
      worstY = std::max(worstY, std::abs(c - pixelRGB(glow, u, H - 1 - v).g));
    }
  }
  EXPECT_LE(worstX, 1);
  EXPECT_LE(worstY, 5);
}

TEST(CFBORender_HDR, LinearLightOutput)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(20.0f);

  // Exposure, tone curve and noise are not applied:
  HDR p = autoExposure();
  p.toneCurve = HDR::ToneCurve::Filmic;
  r->setRGBNoise(20.0f);
  for (const bool enabled : {false, true})
  {
    p.enabled = enabled;
    r->setHDR(p);
    std::vector<float> light;
    r->render_RGB_linear(*scene, light);
    ASSERT_EQ(light.size(), static_cast<size_t>(W * H * 3));
    for (int ch = 0; ch < 3; ch++)
    {
      EXPECT_NEAR(light[3 * (MID_V * W + LEFT_U) + ch], 10.0f, 0.1f);
      EXPECT_NEAR(light[3 * (MID_V * W + RIGHT_U) + ch], 20.0f, 0.1f);
    }
  }

  // The same rows and columns as in the 8-bit images, with lens distortion too:
  r->setRGBNoise(0.0f);
  r->setHDR(HDR());
  auto cam = pinholeCamera();
  cam.distortion = mrpt::img::DistortionModel::plumb_bob;
  cam.k1(-0.3);
  cam.k2(0.05);
  r->setLensDistortion(cam);
  const auto mark = emptyScene({1.0f, 1.0f, 1.0f}, 0.5f);
  addPanel(*mark, 0.5, 0.9, 0.2, {1.0f, 1.0f, 1.0f});
  addPanel(*mark, 0.5, 0.6, 0.6, {1.0f, 0.0f, 0.0f});
  const auto image = render(*r, *mark);
  std::vector<float> light;
  r->render_RGB_linear(*mark, light);
  int different = 0;
  for (int v = 0; v < H; v++)
  {
    for (int u = 0; u < W; u++)
    {
      const float* c = &light[3 * (v * W + u)];
      const RGB expected{sRGBLevel(c[0]), sRGBLevel(c[1]), sRGBLevel(c[2])};
      different += isNear(expected, pixelRGB(image, u, v), 3) ? 0 : 1;
    }
  }
  EXPECT_EQ(different, 0);
}

TEST(CFBORender_HDR, WorksWithLensDistortionNoiseAndDepth)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(4.0f);

  mrpt::img::CImage rgb;
  mrpt::math::CMatrixFloat depth;
  mrpt::math::CMatrixFloat depthHDR;
  r->render_RGBD(*scene, rgb, depth);
  r->setHDR(autoExposure());
  r->render_RGBD(*scene, rgb, depthHDR);
  EXPECT_TRUE(depth == depthHDR);
  const auto left = pixelRGB(rgb, LEFT_U, MID_V);
  const auto right = pixelRGB(rgb, RIGHT_U, MID_V);
  EXPECT_LT(left.g + 20, right.g);

  // Same exposure for the same scene, distorted and noisy:
  auto cam = pinholeCamera();
  cam.distortion = mrpt::img::DistortionModel::plumb_bob;
  cam.k1(-0.3);
  cam.k2(0.05);
  r->setLensDistortion(cam);
  r->setRGBNoise(2.0f);
  const auto im = render(*r, *scene);
  EXPECT_TRUE(isNear(pixelRGB(im, LEFT_U, MID_V), left, 12));
  EXPECT_TRUE(isNear(pixelRGB(im, RIGHT_U, MID_V), right, 12));
}

TEST(CFBORender_HDR, LightOutOfTheFloatRangeDoesNotBreakTheImage)
{
  MAKE_RENDERER_OR_SKIP(r);
  HDR p = autoExposure();
  p.glow = 0.05f;
  p.whiteBalance = 0.5f;
  r->setHDR(p);
  const auto im = render(*r, *twoPanelsScene(1e7f));
  EXPECT_TRUE(std::isfinite(r->lastExposureEV()));
  EXPECT_GT(pixelRGB(im, LEFT_U, MID_V).g, 200);
  EXPECT_GT(pixelRGB(im, RIGHT_U, MID_V).g, 200);
}

TEST(CFBORender_HDR, SmallImages)
{
  for (const int size : {1, 3, 8, 33})
  {
    auto r = makeRenderer(size, size);
    if (!r)
    {
      GTEST_SKIP() << "No offscreen OpenGL rendering available";
    }
    HDR p = autoExposure();
    p.glow = 0.1f;
    r->setHDR(p);
    const auto scene = emptyScene({1.0f, 1.0f, 1.0f}, 3.0f);
    addPanel(*scene, -50.0, 50.0, 50.0, {1.0f, 1.0f, 1.0f});
    const auto im = render(*r, *scene);
    ASSERT_EQ(im.getWidth(), static_cast<size_t>(size));
    EXPECT_NEAR(pixelRGB(im, size / 2, size / 2).g, sRGBLevel(p.autoKey), 2) << "size=" << size;
  }
}

TEST(CFBORender_HDR, KeepsTheCurrentFrameBuffer)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(0.7f);
  (void)render(*r, *scene);

  // E.g. that of a user program that shares its OpenGL context:
  mrpt::opengl::FrameBuffer userFB;
  userFB.create(16, 16);
  userFB.bind();
  const auto expected = mrpt::opengl::FrameBuffer::CurrentBinding();
  const auto check = [&]()
  {
    const auto now = mrpt::opengl::FrameBuffer::CurrentBinding();
    EXPECT_EQ(now.drawFbId, expected.drawFbId);
    EXPECT_EQ(now.readFbId, expected.readFbId);
  };

  // Alternating 8-bit and floating point images:
  r->setRGBNoise(1.0f);
  std::vector<float> linear;
  for (int i = 0; i < 2; i++)
  {
    (void)render(*r, *scene);
    check();
    r->render_RGB_linear(*scene, linear);
    check();
  }
}

TEST(CFBORender_HDR, IgnoresAndKeepsThePixelPackSettings)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(0.7f);
  r->setHDR(autoExposure());
  const auto expected = render(*r, *scene);
  std::vector<float> expectedLinear;
  r->render_RGB_linear(*scene, expectedLinear);

  // E.g. those of a user program that shares its OpenGL context:
  const std::vector<std::pair<GLenum, GLint>> settings = {
      { GL_PACK_SWAP_BYTES, 1},
      {  GL_PACK_ALIGNMENT, 8},
      { GL_PACK_ROW_LENGTH, W},
      {  GL_PACK_SKIP_ROWS, 2},
      {GL_PACK_SKIP_PIXELS, 3}
  };
  for (const auto& [name, value] : settings)
  {
    glPixelStorei(name, value);
  }
  EXPECT_EQ(maxDifference(expected, render(*r, *scene)), 0);
  std::vector<float> linear;
  r->render_RGB_linear(*scene, linear);
  EXPECT_TRUE(linear == expectedLinear);
  // Rendering a scene leaves this enabled:
  EXPECT_EQ(glIsEnabled(GL_BLEND), GL_TRUE);
  for (const auto& [name, value] : settings)
  {
    GLint now = -1;
    glGetIntegerv(name, &now);
    EXPECT_EQ(now, value);
  }
}

TEST(CFBORender_HDR, FailedImagesHaveNoSideEffects)
{
  MAKE_RENDERER_OR_SKIP(r);
  const auto scene = twoPanelsScene(0.7f);
  r->setHDR(manualExposure(1.0f));
  (void)render(*r, *scene);
  EXPECT_FLOAT_EQ(r->lastExposureEV(), 1.0f);

  mrpt::opengl::FrameBuffer userFB;
  userFB.create(16, 16);
  userFB.bind();
  const auto expected = mrpt::opengl::FrameBuffer::CurrentBinding();

  // Make reading images fail, since they do not fit in this buffer:
  GLuint buffer = 0;
  glGenBuffers(1, &buffer);
  glBindBuffer(GL_PIXEL_PACK_BUFFER, buffer);
  glBufferData(GL_PIXEL_PACK_BUFFER, 16, nullptr, GL_STREAM_READ);

  r->setHDR(manualExposure(2.0f));
  mrpt::img::CImage im;
  EXPECT_THROW(r->render_RGB(*scene, im), std::exception);
  EXPECT_FLOAT_EQ(r->lastExposureEV(), 1.0f);
  std::vector<float> linear;
  EXPECT_THROW(r->render_RGB_linear(*scene, linear), std::exception);

  const auto now = mrpt::opengl::FrameBuffer::CurrentBinding();
  EXPECT_EQ(now.drawFbId, expected.drawFbId);
  EXPECT_EQ(now.readFbId, expected.readFbId);

  glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
  glDeleteBuffers(1, &buffer);
  (void)render(*r, *scene);
  EXPECT_FLOAT_EQ(r->lastExposureEV(), 2.0f);
}

TEST(CFBORender_HDR, InvalidSettings)
{
  MAKE_RENDERER_OR_SKIP(r);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const auto expectThrow = [&](float HDR::*field, float value)
  {
    HDR p;
    p.enabled = true;
    p.*field = value;
    EXPECT_THROW(r->setHDR(p), std::exception);
  };
  expectThrow(&HDR::exposureEV, nan);
  expectThrow(&HDR::exposureEV, 14.1f);
  expectThrow(&HDR::autoMaxEV, 14.1f);
  expectThrow(&HDR::autoKey, 0.0f);
  expectThrow(&HDR::autoMinEV, 100.0f);  // above the maximum
  expectThrow(&HDR::autoAdaptation, 1.1f);
  expectThrow(&HDR::whiteBalance, -0.1f);
  expectThrow(&HDR::glow, nan);
  EXPECT_FALSE(r->getHDR().enabled);
}

namespace
{
std::unique_ptr<CFBORender> makeAntialiasedRenderer(unsigned int samples)
{
  CFBORender::Parameters p(W, H);
  p.samples = samples;
  try
  {
    return std::make_unique<CFBORender>(p);
  }
  catch (const std::exception&)
  {
    return nullptr;
  }
}

/** A panel with slanted edges, on a black background */
mrpt::viz::Scene::Ptr slantedPanelScene(float intensity)
{
  auto scene = emptyScene({1.0f, 1.0f, 1.0f}, intensity);
  addPanel(*scene, -0.8, 0.8, 0.6, {1.0f, 1.0f, 1.0f});
  scene->getViewport()->getCamera().setPose(
      mrpt::poses::CPose3D::FromYawPitchRoll(mrpt::DEG2RAD(10.0), 0, 0));
  return scene;
}

/** Number of pixels neither black nor white */
int countGrayPixels(const mrpt::img::CImage& im)
{
  int n = 0;
  for (int v = 0; v < H; v++)
  {
    for (int u = 0; u < W; u++)
    {
      const int g = pixelRGB(im, u, v).g;
      n += (g > 10 && g < 245) ? 1 : 0;
    }
  }
  return n;
}
}  // namespace

TEST(CFBORender_Antialiasing, SmoothEdges)
{
  auto plain = makeAntialiasedRenderer(1);
  auto smooth = makeAntialiasedRenderer(4);
  if (!plain || !smooth)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  const auto scene = slantedPanelScene(1.0f);
  const int before = countGrayPixels(render(*plain, *scene));
  const int after = countGrayPixels(render(*smooth, *scene));
  EXPECT_EQ(before, 0);
  EXPECT_GT(after, 300);

  // Also in the images that need a second pass:
  auto cam = pinholeCamera();
  cam.setDistortionPlumbBob(-0.1, 0.01, 0, 0, 0);
  smooth->setLensDistortion(cam);
  plain->setLensDistortion(cam);
  EXPECT_GT(
      countGrayPixels(render(*smooth, *scene)), countGrayPixels(render(*plain, *scene)) + 200);
}

TEST(CFBORender_Antialiasing, AveragesLinearLight)
{
  const auto scene = slantedPanelScene(1.0f);
  // Any number of samples, also those that drivers round up:
  for (const unsigned int samples : {2U, 3U, 4U, 7U})
  {
    auto r = makeAntialiasedRenderer(samples);
    if (!r)
    {
      GTEST_SKIP() << "No offscreen OpenGL rendering available";
    }
    const auto image = render(*r, *scene);
    std::vector<float> linear;
    r->render_RGB_linear(*scene, linear);
    int partial = 0;
    for (int v = 0; v < H; v++)
    {
      for (int u = 0; u < W; u++)
      {
        const float covered = linear[3 * (static_cast<size_t>(v) * W + u)];
        const float srgb = covered <= 0.0031308f ? 12.92f * covered
                                                 : 1.055f * std::pow(covered, 1 / 2.4f) - 0.055f;
        ASSERT_NEAR(pixelRGB(image, u, v).r, 255.0f * srgb, 2.0f);
        partial += (covered > 0.1f && covered < 0.9f) ? 1 : 0;
      }
    }
    EXPECT_GT(partial, 200);

    // And the same with high dynamic range, as nothing is brighter than white:
    r->setHDR(manualExposure(0.0f));
    EXPECT_LE(maxDifference(image, render(*r, *scene)), 1) << "samples=" << samples;
  }
}

TEST(CFBORender_Antialiasing, GlowDoesNotDarkenBrightAreas)
{
  auto r = makeAntialiasedRenderer(4);
  if (!r)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  const auto scene = twoPanelsScene(1.5f);
  auto p = manualExposure(0.0f);
  p.glow = 0.3f;
  r->setHDR(p);
  auto plain = makeAntialiasedRenderer(1);
  ASSERT_TRUE(plain);
  plain->setHDR(p);
  const auto expected = pixelRGB(render(*plain, *scene), RIGHT_U, MID_V);
  EXPECT_TRUE(isNear(pixelRGB(render(*r, *scene), RIGHT_U, MID_V), expected, 1));
}

TEST(CFBORender_Antialiasing, RenderersDoNotAffectOthers)
{
  auto first = makeAntialiasedRenderer(4);
  auto second = makeAntialiasedRenderer(4);
  if (!first || !second)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  const auto scene = slantedPanelScene(1.0f);
  const auto expected = render(*first, *scene);
  EXPECT_EQ(maxDifference(expected, render(*second, *scene)), 0);

  // Destroy a renderer whose context is not the current one, then one that is:
  first.reset();
  EXPECT_EQ(maxDifference(expected, render(*second, *scene)), 0);
  auto third = makeAntialiasedRenderer(4);
  ASSERT_TRUE(third);
  EXPECT_EQ(maxDifference(expected, render(*third, *scene)), 0);
  third.reset();
  EXPECT_EQ(maxDifference(expected, render(*second, *scene)), 0);
}

TEST(CFBORender_Antialiasing, DoesNotDisableMultisampling)
{
  auto user = makeAntialiasedRenderer(1);  // its context stands for that of the user
  if (!user)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  EXPECT_EQ(glIsEnabled(GL_MULTISAMPLE), GL_TRUE);
  {
    mrpt::opengl::CFBORender::Parameters p(W, H);
    p.create_EGL_context = false;
    p.samples = 4;
    mrpt::opengl::CFBORender r(p);
    EXPECT_EQ(glGetError(), static_cast<GLenum>(GL_NO_ERROR));
    (void)render(r, *slantedPanelScene(1.0f));
  }
  EXPECT_EQ(glIsEnabled(GL_MULTISAMPLE), GL_TRUE);
}

TEST(CFBORender_Antialiasing, MaximumExposure)
{
  auto r = makeAntialiasedRenderer(4);
  if (!r)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  // As bright as the same scene with 2^14 times more light:
  const auto expected = [&]()
  {
    r->setHDR(manualExposure(0.0f));
    return render(*r, *slantedPanelScene(0.5f));
  }();
  r->setHDR(manualExposure(14.0f));
  // This light is a denormal 16-bit float, which some drivers round to zero:
  const auto dimScene = slantedPanelScene(std::exp2(-15.0f));
  std::vector<float> linear;
  r->render_RGB_linear(*dimScene, linear);
  if (*std::max_element(linear.begin(), linear.end()) == 0.0f)
  {
    GTEST_SKIP() << "This OpenGL driver does not support denormal 16-bit floats";
  }
  EXPECT_LE(maxDifference(expected, render(*r, *dimScene)), 2);
}

TEST(CFBORender_Antialiasing, SmoothEdgesOfVeryBrightAreas)
{
  auto r = makeAntialiasedRenderer(4);
  if (!r)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  const float light = 50.0f;
  const auto scene = slantedPanelScene(light);
  r->setHDR(manualExposure(0.0f));
  EXPECT_GT(countGrayPixels(render(*r, *scene)), 300);
  auto filmic = manualExposure(0.0f);
  filmic.toneCurve = HDR::ToneCurve::Filmic;
  r->setHDR(filmic);
  EXPECT_GT(countGrayPixels(render(*r, *scene)), 300);

  // Out of the edges, images are the same as without antialiasing:
  auto plain = makeAntialiasedRenderer(1);
  ASSERT_TRUE(plain);
  plain->setHDR(filmic);
  const auto flat = twoPanelsScene(0.7f, {1.0f, 0.5f, 0.2f});
  const auto expected = render(*plain, *flat);
  const auto actual = render(*r, *flat);
  for (const int u : {LEFT_U, RIGHT_U})
  {
    EXPECT_TRUE(isNear(pixelRGB(actual, u, MID_V), pixelRGB(expected, u, MID_V), 1));
  }

  // The linear light is the plain average of the samples:
  std::vector<float> linear;
  r->render_RGB_linear(*scene, linear);
  int partial = 0;
  for (size_t i = 0; i < linear.size(); i += 3)
  {
    const float covered = linear[i] / light;
    EXPECT_NEAR(4 * covered, std::round(4 * covered), 0.05f);
    partial += (covered > 0.1f && covered < 0.9f) ? 1 : 0;
  }
  EXPECT_GT(partial, 300);
}

TEST(CFBORender_Antialiasing, DepthDoesNotChange)
{
  auto plain = makeAntialiasedRenderer(1);
  auto smooth = makeAntialiasedRenderer(4);
  if (!plain || !smooth)
  {
    GTEST_SKIP() << "No offscreen OpenGL rendering available";
  }
  mrpt::math::CMatrixFloat expected;
  mrpt::math::CMatrixFloat depth;
  mrpt::img::CImage im;

  const auto scene = slantedPanelScene(1.0f);
  plain->render_depth(*scene, expected);
  smooth->render_RGBD(*scene, im, depth);
  EXPECT_TRUE(depth == expected);
  EXPECT_EQ(maxDifference(im, render(*smooth, *scene)), 0);

  // Seen at an angle, so depth changes within each pixel:
  scene->getViewport()->getCamera().setPose(
      mrpt::poses::CPose3D::FromXYZYawPitchRoll(0, 1.5, 0, mrpt::DEG2RAD(-35.0), 0, 0));
  plain->render_depth(*scene, expected);
  EXPECT_GT(expected.maxCoeff() - expected.minCoeff(), 0.5f);
  smooth->render_depth(*scene, depth);
  EXPECT_TRUE(depth == expected);
  smooth->render_RGBD(*scene, im, depth);
  EXPECT_TRUE(depth == expected);
}

#endif  // RUN_OFFSCREEN_RENDER_TESTS
