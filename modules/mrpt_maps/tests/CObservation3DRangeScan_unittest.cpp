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

#include <gtest/gtest.h>
#include <mrpt/containers/copy_container_typecasting.h>
#include <mrpt/img/CImage.h>
#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/CHistogram.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <test_mrpt_common.h>

#include <cmath>

using namespace mrpt;
using namespace std;

constexpr unsigned int TEST_RANGEIMG_WIDTH = 32;
constexpr unsigned int TEST_RANGEIMG_HEIGHT = 24;

constexpr float SECOND_LAYER_CONSTANT_RANGE = 50.0f;

void fillSampleObs(
    mrpt::obs::CObservation3DRangeScan& obs,
    mrpt::obs::T3DPointsProjectionParams& pp,
    int test_case)
{
  obs.hasRangeImage = true;

  // Create a second depth layer:
  obs.rangeImageOtherLayers.clear();
  mrpt::math::CMatrix_u16& ri_2nd = obs.rangeImageOtherLayers["LATEST"];

  obs.rangeImage_setSize(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);

  obs.rangeImage.setZero();

  obs.rangeUnits = 1e-3f;

  for (unsigned int r = 10; r < 16; r++)
    for (unsigned int c = 10; c <= r; c++)
      obs.rangeImage(r, c) = static_cast<uint16_t>(static_cast<float>(r) / obs.rangeUnits);

  ri_2nd.fill(static_cast<uint16_t>(SECOND_LAYER_CONSTANT_RANGE / obs.rangeUnits));

  obs.cameraParams.ncols = TEST_RANGEIMG_WIDTH;
  obs.cameraParams.nrows = TEST_RANGEIMG_HEIGHT;
  obs.cameraParams.cx(TEST_RANGEIMG_WIDTH / 2);
  obs.cameraParams.cy(TEST_RANGEIMG_HEIGHT / 2);
  obs.cameraParams.fx(TEST_RANGEIMG_WIDTH * 2);
  obs.cameraParams.fy(TEST_RANGEIMG_WIDTH * 2);

  // Test case:
  pp.USE_SSE2 = (test_case & 1) != 0;
  pp.takeIntoAccountSensorPoseOnRobot = (test_case & 2) != 0;
}

TEST(CObservation3DRangeScan, Project3D_noFilter)
{
  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;

  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), 21U) << " testcase flags: i=" << i << "\n";
  }
}

TEST(CObservation3DRangeScan, Project3D_filterMinMax1)
{
  mrpt::math::CMatrixF fMax(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH),
      fMin(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
  fMin(12, 12) = 11.5f;
  fMax(12, 12) = 12.5f;  // pass
  fMin(14, 14) = 15.5f;
  fMax(14, 14) = 16.5f;  // don't pass
  // Rest of points: filter=0.0f -> no filtering

  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;
  fp.rangeMask_min = &fMin;
  fp.rangeMask_max = &fMax;

  for (int i = 0; i < 8; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);
    fp.rangeCheckBetween = (i & 4) != 0;

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), 20U) << " testcase flags: i=" << i << "\n";
  }
}

TEST(CObservation3DRangeScan, Project3D_additionalLayers)
{
  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;

  pp.layer = "LATEST";

  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), TEST_RANGEIMG_HEIGHT * TEST_RANGEIMG_WIDTH)
        << " testcase flags: i=" << i << "\n";
  }
}

TEST(CObservation3DRangeScan, Project3D_filterMinMaxAllBetween)
{
  mrpt::math::CMatrixF fMax(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH),
      fMin(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
  // Default filter=0.0f -> no filtering
  for (int r = 10; r < 16; r++)
    for (int c = 10; c < 16; c++)
    {
      fMin(r, c) = static_cast<float>(r) - 0.1f;  // All points actually lie in between
      fMax(r, c) = static_cast<float>(r) + 0.1f;
    }

  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;
  fp.rangeMask_min = &fMin;
  fp.rangeMask_max = &fMax;

  for (int i = 0; i < 16; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);
    fp.rangeCheckBetween = (i & 8) != 0;

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), fp.rangeCheckBetween ? 21U : 0U)
        << " testcase flags: i=" << i << "\n";
  }
}

TEST(CObservation3DRangeScan, Project3D_filterMinMaxNoneBetween)
{
  mrpt::math::CMatrixF fMax(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH),
      fMin(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
  // Default filter=0.0f -> no filtering
  for (int r = 10; r < 16; r++)
    for (int c = 10; c < 16; c++)
    {
      fMin(r, c) = static_cast<float>(r) + 1.1f;  // No point lies in between
      fMax(r, c) = static_cast<float>(r) + 1.2f;
    }

  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;
  fp.rangeMask_min = &fMin;
  fp.rangeMask_max = &fMax;

  for (int i = 0; i < 16; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);
    fp.rangeCheckBetween = (i & 8) != 0;

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), fp.rangeCheckBetween ? 0U : 21U)
        << " testcase flags: i=" << i << "\n";
  }
}

TEST(CObservation3DRangeScan, Project3D_filterMin)
{
  mrpt::math::CMatrixF fMin(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
  // Default filter=0.0f -> no filtering
  for (int r = 10; r < 16; r++)
    for (int c = 10; c < 16; c++)
      fMin(r, c) = 14.5f;  // Only last row of points should pass this filter

  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;
  fp.rangeMask_min = &fMin;

  for (int i = 0; i < 8; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), 6U) << " testcase flags: i=" << i << "\n";
  }
}

TEST(CObservation3DRangeScan, Project3D_filterMax)
{
  mrpt::math::CMatrixF fMax(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
  // Default filter=0.0f -> no filtering
  for (int r = 10; r < 16; r++)
    for (int c = 10; c < 16; c++)
      fMax(r, c) = 11.5f;  // Only first 2 rows of points should pass this filter

  mrpt::obs::T3DPointsProjectionParams pp;
  mrpt::obs::TRangeImageFilterParams fp;
  fp.rangeMask_max = &fMax;

  for (int i = 0; i < 8; i++)  // test all combinations of flags
  {
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    o.unprojectInto(o, pp, fp);
    EXPECT_EQ(o.points3D_x.size(), 3U) << " testcase flags: i=" << i << "\n";
  }
}

// Range limits are inclusive, with or without SSE2 (the test image width is a multiple of 8).
TEST(CObservation3DRangeScan, Project3D_filterLimitsAreInclusive)
{
  for (int i = 0; i < 16; i++)  // test all combinations of flags
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    // Both limits equal to the actual range of each point:
    mrpt::math::CMatrixF fLimit(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
    for (unsigned int r = 0; r < TEST_RANGEIMG_HEIGHT; r++)
    {
      for (unsigned int c = 0; c < TEST_RANGEIMG_WIDTH; c++)
      {
        fLimit(r, c) = o.rangeImage(r, c) * o.rangeUnits;
      }
    }

    mrpt::obs::TRangeImageFilterParams fp;
    const bool useMin = (i & 4) != 0;
    const bool useMax = (i & 8) != 0;
    if (useMin)
    {
      fp.rangeMask_min = &fLimit;
    }
    if (useMax)
    {
      fp.rangeMask_max = &fLimit;
    }

    for (const bool between : {true, false})
    {
      fp.rangeCheckBetween = between;
      mrpt::maps::CSimplePointsMap pts;
      o.unprojectInto(pts, pp, fp);
      // rangeCheckBetween only matters if both limits are given:
      const size_t expected = (useMin && useMax && !between) ? 0U : 21U;
      EXPECT_EQ(pts.size(), expected) << " testcase flags: i=" << i << " between=" << between;
    }
  }
}

// Where only one of the two limits is given (the other one is zero), it applies as such,
// regardless of rangeCheckBetween, and with or without SSE2.
TEST(CObservation3DRangeScan, Project3D_filterOneLimitPerPixel)
{
  for (int i = 0; i < 8; i++)  // test all combinations of flags
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    // Rows 12 to 15 have ranges of 12 to 15 m (with 3 to 6 points):
    mrpt::math::CMatrixF fMin(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
    mrpt::math::CMatrixF fMax(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
    for (unsigned int c = 0; c < TEST_RANGEIMG_WIDTH; c++)
    {
      fMax(12, c) = o.rangeImage(12, 12) * o.rangeUnits;  // pass: equal to the range
      fMax(13, c) = 12.5f;                                // reject
      fMin(14, c) = 14.5f;                                // reject
      fMin(15, c) = o.rangeImage(15, 15) * o.rangeUnits;  // pass: equal to the range
    }

    mrpt::obs::TRangeImageFilterParams fp;
    fp.rangeMask_min = &fMin;
    fp.rangeMask_max = &fMax;
    fp.rangeCheckBetween = (i & 4) != 0;
    fp.mark_invalid_ranges = true;

    mrpt::maps::CSimplePointsMap pts;
    o.unprojectInto(pts, pp, fp);
    EXPECT_EQ(pts.size(), 21U - 4U - 5U) << " testcase flags: i=" << i;

    size_t nonZeroRanges = 0;
    for (unsigned int r = 0; r < TEST_RANGEIMG_HEIGHT; r++)
    {
      for (unsigned int c = 0; c < TEST_RANGEIMG_WIDTH; c++)
      {
        if (o.rangeImage(r, c) != 0)
        {
          nonZeroRanges++;
        }
      }
    }
    EXPECT_EQ(nonZeroRanges, pts.size()) << " testcase flags: i=" << i;
  }
}

// With onlyPointsWithIntensityColor, points out of the intensity image are not in the output
// (and the pixel indices match the output points).
TEST(CObservation3DRangeScan, Project3D_onlyPointsWithIntensityColor)
{
  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    for (const bool organized : {false, true})
    {
      mrpt::obs::T3DPointsProjectionParams pp;
      mrpt::obs::CObservation3DRangeScan o;
      fillSampleObs(o, pp, i);
      pp.onlyPointsWithIntensityColor = true;
      pp.MAKE_ORGANIZED = organized;

      // Same camera, but the intensity image only covers the top-left quarter, so only the
      // points of rows 10 and 11 project into it:
      o.cameraParamsIntensity = o.cameraParams;
      o.hasIntensityImage = true;
      o.intensityImage =
          mrpt::img::CImage(TEST_RANGEIMG_WIDTH / 2, TEST_RANGEIMG_HEIGHT / 2, mrpt::img::CH_RGB);
      o.intensityImage.filledRectangle(
          {0, 0}, {TEST_RANGEIMG_WIDTH / 2 - 1, TEST_RANGEIMG_HEIGHT / 2 - 1},
          mrpt::img::TColor(10, 20, 30));

      using P = mrpt::maps::CPointsMap;
      mrpt::maps::CGenericPointsMap pts;
      pts.registerField_uint8(P::POINT_FIELD_COLOR_Ru8);
      pts.registerField_uint8(P::POINT_FIELD_COLOR_Gu8);
      pts.registerField_uint8(P::POINT_FIELD_COLOR_Bu8);
      o.unprojectInto(pts, pp);

      if (organized)
      {
        EXPECT_EQ(pts.size(), TEST_RANGEIMG_WIDTH * TEST_RANGEIMG_HEIGHT) << " i=" << i;
        continue;
      }
      ASSERT_EQ(pts.size(), 3U) << " i=" << i;
      ASSERT_EQ(o.points3D_idxs_x.size(), pts.size());
      ASSERT_EQ(o.points3D_idxs_y.size(), pts.size());
      for (size_t k = 0; k < pts.size(); k++)
      {
        // In front of the sensor, with the color of the image:
        mrpt::math::TPoint3D pt;
        pts.getPoint(k, pt);
        EXPECT_GT(pt.x, 9.0) << " i=" << i << " k=" << k;
        EXPECT_LT(o.points3D_idxs_y[k], 12U);
        EXPECT_LT(o.points3D_idxs_x[k], 16U);
        EXPECT_EQ(pts.getPointField_uint8(k, P::POINT_FIELD_COLOR_Gu8), 20);
      }
    }
  }
}

// mark_invalid_ranges must clear all filtered-out pixels, with or without SSE2.
TEST(CObservation3DRangeScan, Project3D_markInvalidRanges)
{
  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    // Filter out all the points in row 12 (ranges: 12.0):
    mrpt::math::CMatrixF fMax(TEST_RANGEIMG_HEIGHT, TEST_RANGEIMG_WIDTH);
    for (unsigned int c = 0; c < TEST_RANGEIMG_WIDTH; c++)
    {
      fMax(12, c) = 11.5f;
    }
    mrpt::obs::TRangeImageFilterParams fp;
    fp.rangeMask_max = &fMax;
    fp.mark_invalid_ranges = true;

    mrpt::maps::CSimplePointsMap pts;
    o.unprojectInto(pts, pp, fp);
    EXPECT_EQ(pts.size(), 21U - 3U) << " testcase flags: i=" << i;

    size_t nonZeroRanges = 0;
    for (unsigned int r = 0; r < TEST_RANGEIMG_HEIGHT; r++)
    {
      for (unsigned int c = 0; c < TEST_RANGEIMG_WIDTH; c++)
      {
        if (o.rangeImage(r, c) != 0)
        {
          nonZeroRanges++;
        }
      }
    }
    EXPECT_EQ(nonZeroRanges, pts.size()) << " testcase flags: i=" << i;
  }
}

// Unprojecting into another container must not alter the observation own 3D points.
TEST(CObservation3DRangeScan, Project3D_intoOtherContainerKeepsObsPoints)
{
  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);

    o.unprojectInto(o, pp);
    ASSERT_TRUE(o.hasPoints3D);
    ASSERT_EQ(o.points3D_x.size(), 21U);
    const auto xs = o.points3D_x;
    const auto ys = o.points3D_y;
    const auto zs = o.points3D_z;
    const auto idxs_x = o.points3D_idxs_x;
    const auto idxs_y = o.points3D_idxs_y;

    // A different decimation, so the output has a different number of points:
    auto pp2 = pp;
    pp2.decimation = 2;
    mrpt::maps::CSimplePointsMap pts;
    o.unprojectInto(pts, pp2);
    EXPECT_GT(pts.size(), 0U);
    EXPECT_NE(pts.size(), xs.size());

    EXPECT_EQ(o.points3D_x, xs);
    EXPECT_EQ(o.points3D_y, ys);
    EXPECT_EQ(o.points3D_z, zs);
    EXPECT_EQ(o.points3D_idxs_x, idxs_x);
    EXPECT_EQ(o.points3D_idxs_y, idxs_y);

    // The observation can still be serialized:
    mrpt::io::CMemoryStream buf;
    auto arch = mrpt::serialization::archiveFrom(buf);
    EXPECT_NO_THROW(arch << o);
  }
}

TEST(CObservation3DRangeScan, LoadAndCheckFloorPoints)
{
  const string rawlog_fil = UNITTEST_BASEDIR() + string("/tests/test-3d-obs-ground.rawlog");
  if (!mrpt::system::fileExists(rawlog_fil))
  {
    GTEST_FAIL() << "ERROR: test due to missing file: " << rawlog_fil << "\n";
    return;
  }

  // Load sample 3D scan from file:
  mrpt::obs::CSensoryFrame sf;
  mrpt::io::CCompressedInputStream f(rawlog_fil);
  mrpt::serialization::archiveFrom(f) >> sf;

  auto obs = sf.getObservationByClass<mrpt::obs::CObservation3DRangeScan>();

  // Depth -> 3D points:
  mrpt::obs::T3DPointsProjectionParams pp;
  pp.takeIntoAccountSensorPoseOnRobot = true;
  mrpt::math::CHistogram hist(-0.15, 0.15, 30);
  std::vector<double> ptsz;
  std::vector<double> bin_x, bin_count;

  // decimation=1
  {
    mrpt::maps::CSimplePointsMap pts;
    obs->unprojectInto(pts, pp);

    mrpt::containers::copy_container_typecasting(pts.getPointsBufferRef_z(), ptsz);
    hist.add(ptsz);
    hist.getHistogram(bin_x, bin_count);

    /*
    //for (unsigned int i=0;i<bin_x.size();i++)
    //std::cout << "Hist[" << i << "] x=" << bin_x[i] << " count= " <<
    bin_count[i] << "\n";
    */

    EXPECT_LE(bin_count[11], 100);
    EXPECT_LE(bin_count[12], 1000);
    EXPECT_GE(bin_count[14], 12000);
    EXPECT_LE(bin_count[18], 700);
    EXPECT_LE(bin_count[19], 20);
  }

  // decimation=8
  {
    mrpt::maps::CSimplePointsMap pts;
    pp.decimation = 8;
    obs->unprojectInto(pts, pp);

    mrpt::containers::copy_container_typecasting(pts.getPointsBufferRef_z(), ptsz);
    hist.clear();
    hist.add(ptsz);
    hist.getHistogram(bin_x, bin_count);

    // for (unsigned int i = 0; i < bin_x.size(); i++)
    //	std::cout << "Hist[" << i << "] x=" << bin_x[i]
    //   << " count= " << bin_count[i] << "\n";
    /*
    Hist[11] x=-0.0362069 count= 0
    Hist[12] x=-0.0258621 count= 7
    Hist[13] x=-0.0155172 count= 24
    Hist[14] x=-0.00517241 count= 130
    Hist[15] x=0.00517241 count= 234
    Hist[16] x=0.0155172 count= 129
    Hist[17] x=0.0258621 count= 85
    Hist[18] x=0.0362069 count= 32
    Hist[19] x=0.0465517 count= 3
     */
    EXPECT_LE(bin_count[11], 2);
    EXPECT_LE(bin_count[12], 10);
    EXPECT_GE(bin_count[14], 100);
    EXPECT_LE(bin_count[18], 40);
    EXPECT_LE(bin_count[19], 5);
  }
}

TEST(CObservation3DRangeScan, SyntheticRange)
{
  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);
    const float R = 15.0f;
    o.rangeImage.fill(static_cast<uint16_t>(R / o.rangeUnits));

    // Ranges:
    o.range_is_depth = false;

    // x y z yaw pitch roll
    o.sensorPose = mrpt::poses::CPose3D::FromString("[1 2 3 0 0 0]");

    mrpt::maps::CSimplePointsMap pts;
    o.unprojectInto(pts, pp);

    EXPECT_EQ(pts.size(), TEST_RANGEIMG_WIDTH * TEST_RANGEIMG_HEIGHT);

    for (size_t j = 0; j < pts.size(); j++)
    {
      float px, py, pz;
      pts.getPoint(j, px, py, pz);

      mrpt::math::TPoint3D l;
      if (pp.takeIntoAccountSensorPoseOnRobot)
        o.sensorPose.inverseComposePoint(px, py, pz, l.x, l.y, l.z);
      else
        l = mrpt::math::TPoint3D(px, py, pz);

      EXPECT_NEAR(l.norm(), R, 2e-3);
    }
  }
}

TEST(CObservation3DRangeScan, SyntheticDepth)
{
  for (int i = 0; i < 4; i++)  // test all combinations of flags
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    mrpt::obs::CObservation3DRangeScan o;
    fillSampleObs(o, pp, i);
    const float R = 15.0f;
    o.rangeImage.fill(static_cast<uint16_t>(R / o.rangeUnits));

    // depth:
    o.range_is_depth = true;

    // x y z yaw pitch roll
    o.sensorPose = mrpt::poses::CPose3D::FromString("[1 2 3 0 0 0]");

    mrpt::maps::CSimplePointsMap pts;
    o.unprojectInto(pts, pp);

    EXPECT_EQ(pts.size(), TEST_RANGEIMG_WIDTH * TEST_RANGEIMG_HEIGHT);

    for (size_t j = 0; j < pts.size(); j++)
    {
      float px, py, pz;
      pts.getPoint(j, px, py, pz);

      mrpt::math::TPoint3D l;
      if (pp.takeIntoAccountSensorPoseOnRobot)
        o.sensorPose.inverseComposePoint(px, py, pz, l.x, l.y, l.z);
      else
        l = mrpt::math::TPoint3D(px, py, pz);

      EXPECT_NEAR(l.x, R, 2e-3);
    }
  }
}

namespace
{
constexpr int RGBD_DEPTH_W = 32;
constexpr int RGBD_DEPTH_H = 24;

// A flat wall 1 m ahead of a depth camera, plus an intensity image whose pixels encode their
// own coordinates (R: column, G: row), from a camera at the same pose.
void fillRgbdObs(mrpt::obs::CObservation3DRangeScan& o, int intensityW, int intensityH)
{
  o.hasRangeImage = true;
  o.range_is_depth = true;
  o.rangeUnits = 1e-3f;
  o.rangeImage_setSize(RGBD_DEPTH_H, RGBD_DEPTH_W);
  o.rangeImage.fill(1000);
  o.cameraParams.ncols = RGBD_DEPTH_W;
  o.cameraParams.nrows = RGBD_DEPTH_H;
  o.cameraParams.setIntrinsicParamsFromValues(40.0, 40.0, 15.5, 11.5);

  o.hasIntensityImage = true;
  o.intensityImage = mrpt::img::CImage(intensityW, intensityH, mrpt::img::CH_RGB);
  for (int r = 0; r < intensityH; r++)
  {
    for (int c = 0; c < intensityW; c++)
    {
      o.intensityImage.at<uint8_t>(c, r, 0) = static_cast<uint8_t>(c);
      o.intensityImage.at<uint8_t>(c, r, 1) = static_cast<uint8_t>(r);
      o.intensityImage.at<uint8_t>(c, r, 2) = 0;
    }
  }
}

mrpt::maps::CGenericPointsMap unprojectWithColor(mrpt::obs::CObservation3DRangeScan& o)
{
  using mrpt::maps::CPointsMap;
  mrpt::maps::CGenericPointsMap pts;
  pts.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Ru8);
  pts.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Gu8);
  pts.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Bu8);
  mrpt::obs::T3DPointsProjectionParams pp;
  o.unprojectInto(pts, pp);
  return pts;
}
}  // namespace

// Coinciding cameras with images of the same size: each point takes the intensity pixel of
// its own depth pixel, without projecting it.
TEST(CObservation3DRangeScan, ColorizeDirectCorrespondence)
{
  mrpt::obs::CObservation3DRangeScan o;
  fillRgbdObs(o, RGBD_DEPTH_W, RGBD_DEPTH_H);
  // Not used in this case:
  o.cameraParamsIntensity.setIntrinsicParamsFromValues(1.0, 1.0, 0.0, 0.0);

  const auto pts = unprojectWithColor(o);
  ASSERT_EQ(pts.size(), static_cast<size_t>(RGBD_DEPTH_W * RGBD_DEPTH_H));
  const auto& R =
      *pts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Ru8);
  const auto& G =
      *pts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Gu8);
  for (size_t i = 0; i < pts.size(); i++)
  {
    EXPECT_EQ(R[i], o.points3D_idxs_x[i]);
    EXPECT_EQ(G[i], o.points3D_idxs_y[i]);
  }
}

// Coinciding cameras, an intensity image with twice the depth resolution and lens
// distortion (e.g. depth registered to the color camera but published downscaled): points
// are projected into the intensity image, distortion included.
TEST(CObservation3DRangeScan, ColorizeProjectsWithIntensityDistortion)
{
  constexpr double k1 = 0.2;
  constexpr double fx = 80.0;
  constexpr double fy = 80.0;
  constexpr double cx = 31.5;
  constexpr double cy = 23.5;

  mrpt::obs::CObservation3DRangeScan o;
  fillRgbdObs(o, 2 * RGBD_DEPTH_W, 2 * RGBD_DEPTH_H);
  auto& ci = o.cameraParamsIntensity;
  ci.ncols = 2 * RGBD_DEPTH_W;
  ci.nrows = 2 * RGBD_DEPTH_H;
  ci.setIntrinsicParamsFromValues(fx, fy, cx, cy);
  ci.setDistortionPlumbBob(k1, 0.0, 0.0, 0.0, 0.0);

  const auto pts = unprojectWithColor(o);
  ASSERT_EQ(pts.size(), static_cast<size_t>(RGBD_DEPTH_W * RGBD_DEPTH_H));
  const auto& R =
      *pts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Ru8);
  const auto& G =
      *pts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Gu8);

  size_t checked = 0;
  size_t movedByDistortion = 0;
  for (size_t i = 0; i < pts.size(); i++)
  {
    float x = 0;
    float y = 0;
    float z = 0;
    pts.getPoint(i, x, y, z);
    // Depth camera frame (+X forward, +Y left, +Z up) to the optical frame of the
    // intensity camera (+Z forward, +X right, +Y down):
    const double xn = -y / x;
    const double yn = -z / x;
    const double radial = 1.0 + k1 * (xn * xn + yn * yn);
    const long u = std::lround(cx + fx * xn * radial);
    const long v = std::lround(cy + fy * yn * radial);
    if (u < 0 || v < 0 || u >= 2 * RGBD_DEPTH_W || v >= 2 * RGBD_DEPTH_H)
    {
      continue;
    }
    EXPECT_EQ(R[i], u) << "point " << i;
    EXPECT_EQ(G[i], v) << "point " << i;
    checked++;
    if (u != std::lround(cx + fx * xn) || v != std::lround(cy + fy * yn))
    {
      movedByDistortion++;
    }
  }
  EXPECT_GT(checked, pts.size() / 2);
  EXPECT_GT(movedByDistortion, 0U);
}
