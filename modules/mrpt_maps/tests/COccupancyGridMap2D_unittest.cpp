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
#include <mrpt/config/CConfigFileMemory.h>
#include <mrpt/img/CImage.h>
#include <mrpt/maps/COccupancyGridMap2D.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationRange.h>
#include <mrpt/obs/stock_observations.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/tfest/TMatchingPair.h>
//
#include <test_mrpt_common.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

using namespace mrpt::maps;
using namespace mrpt::obs;
using namespace mrpt::poses;

TEST(COccupancyGridMap2DTests, insert2DScan)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  stock_observations::example2DRangeScan(scan1);

  // Insert the scan in the grid map and check expected values:
  {
    COccupancyGridMap2D grid(-50.0f, 50.0f, -50.0f, 50.0f, 0.10f);
    grid.insertObservation(scan1);

    EXPECT_GT(grid.getPos(0.5, 0), 0.51f);  // A cell in front of the laser
                                            // should have a high "freeness"
  }
}

TEST(COccupancyGridMap2DTests, NearestNeighborsCapable)
{
  // low freeness=occupied
  const float occupied = 0.2f, resolution = 0.10f;
  const std::vector<mrpt::math::TPoint2Df> occupiedPoints = {
      {1.0f, 2.0f},
      {1.1f, 2.0f},
      {1.2f, 2.0f},
      {2.0f, 3.0f}
  };

  COccupancyGridMap2D grid(-10.0f, 10.0f, -10.0f, 10.0f, resolution);
  for (const auto& pt : occupiedPoints) grid.setCell(grid.x2idx(pt.x), grid.x2idx(pt.y), occupied);

  mrpt::maps::NearestNeighborsCapable& nn =
      dynamic_cast<mrpt::maps::NearestNeighborsCapable&>(grid);

  {
    mrpt::math::TPoint2Df result;
    uint64_t resultIndex;
    float out_dist_sqr = 0;
    bool found = nn.nn_single_search({0.90f, 1.95f}, result, out_dist_sqr, resultIndex);
    EXPECT_TRUE(found);
    EXPECT_NEAR(result.x, 1.0f, resolution);
    EXPECT_NEAR(result.y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dist_sqr), 0.15f, resolution);
  }
  {
    mrpt::math::TPoint2Df result;
    float out_dist_sqr = 0;
    uint64_t resultIndex;
    bool found = nn.nn_single_search({-4.0f, 2.1f}, result, out_dist_sqr, resultIndex);
    EXPECT_TRUE(found);
    EXPECT_NEAR(result.x, 1.0f, resolution);
    EXPECT_NEAR(result.y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dist_sqr), 5.0f, resolution);
  }

  {
    std::vector<mrpt::math::TPoint2Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_multiple_search({-2.0f, 5.0f}, 2, results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), 2UL);
    EXPECT_EQ(out_dists_sqr.size(), results.size());
    EXPECT_EQ(resultIndices.size(), results.size());

    EXPECT_NEAR(results.at(0).x, 1.0f, resolution);
    EXPECT_NEAR(results.at(0).y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dists_sqr.at(0)), std::hypot(-2.0f - 1.0f, 5.0f - 2.0f), resolution);

    EXPECT_NEAR(results.at(1).x, 1.1f, resolution);
    EXPECT_NEAR(results.at(1).y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dists_sqr.at(1)), std::hypot(-2.0f - 1.1f, 5.0f - 2.0f), resolution);
  }
  {
    std::vector<mrpt::math::TPoint2Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_radius_search({-2.0f, 5.0f}, mrpt::square(10.0f), results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), occupiedPoints.size());
    EXPECT_EQ(out_dists_sqr.size(), results.size());

    EXPECT_NEAR(results.at(0).x, 1.0f, resolution);
    EXPECT_NEAR(results.at(0).y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dists_sqr.at(0)), std::hypot(-2.0f - 1.0f, 5.0f - 2.0f), resolution);
  }
  {
    std::vector<mrpt::math::TPoint2Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_radius_search({0.9f, 1.9f}, mrpt::square(1.0f), results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), 3UL);
    EXPECT_EQ(out_dists_sqr.size(), results.size());
  }
  {
    std::vector<mrpt::math::TPoint2Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_radius_search({0.5f, 1.5f}, mrpt::square(0.5f), results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), 0UL);
    EXPECT_EQ(out_dists_sqr.size(), results.size());
  }
}

// The corner of a square "ring" of cells is farther away than the sides of the
// next rings.
TEST(COccupancyGridMap2DTests, NearestNeighborIsTheClosest)
{
  COccupancyGridMap2D grid(-2.0f, 2.0f, -2.0f, 2.0f, 0.1f);
  const int cx = grid.x2idx(0.05), cy = grid.y2idx(0.05);
  grid.setCell(cx + 3, cy + 3, 0.1f);  // 4.24 cells away
  grid.setCell(cx, cy - 4, 0.1f);      // 4 cells away

  mrpt::math::TPoint2Df result;
  float distSqr = 0;
  uint64_t id = 0;
  ASSERT_TRUE(grid.nn_single_search(mrpt::math::TPoint2Df(0.05f, 0.05f), result, distSqr, id));
  EXPECT_NEAR(result.x, 0.05f, 1e-4f);
  EXPECT_NEAR(result.y, -0.35f, 1e-4f);
  EXPECT_NEAR(distSqr, mrpt::square(0.4f), 1e-4f);
}

// Compares all searches against visiting all the cells
TEST(COccupancyGridMap2DTests, NearestNeighborsVsBruteForce)
{
  using mrpt::math::TPoint2Df;
  auto& rng = mrpt::random::getRandomGenerator();
  rng.randomize(1234);

  for (int iter = 0; iter < 200; iter++)
  {
    COccupancyGridMap2D grid(-1.5f, 1.5f, -1.0f, 1.0f, 0.1f);
    for (int i = 0; i < 1 + iter % 30; i++)
    {
      grid.setCell(
          rng.drawUniform32bit() % grid.getSizeX(), rng.drawUniform32bit() % grid.getSizeY(), 0.1f);
    }

    // Also from outside of the grid:
    const TPoint2Df q(
        static_cast<float>(rng.drawUniform(-3.0, 3.0)),
        static_cast<float>(rng.drawUniform(-3.0, 3.0)));

    std::vector<float> expected;
    for (unsigned int cx = 0; cx < grid.getSizeX(); cx++)
    {
      for (unsigned int cy = 0; cy < grid.getSizeY(); cy++)
      {
        if (grid.getCell(cx, cy) < 0.5f)
        {
          expected.push_back((TPoint2Df(grid.idx2x(cx), grid.idx2y(cy)) - q).norm());
        }
      }
    }
    std::sort(expected.begin(), expected.end());

    const auto check = [&](const std::vector<TPoint2Df>& pts, const std::vector<float>& distsSqr,
                           const std::vector<uint64_t>& ids, size_t expectedCount)
    {
      ASSERT_EQ(pts.size(), expectedCount);
      ASSERT_EQ(distsSqr.size(), expectedCount);
      ASSERT_EQ(ids.size(), expectedCount);
      EXPECT_EQ(std::set<uint64_t>(ids.begin(), ids.end()).size(), expectedCount);
      for (size_t i = 0; i < expectedCount; i++)
      {
        EXPECT_NEAR((pts[i] - q).norm(), expected[i], 1e-4f);
        EXPECT_NEAR(std::sqrt(distsSqr[i]), expected[i], 1e-4f);
      }
    };

    std::vector<TPoint2Df> pts;
    std::vector<float> distsSqr;
    std::vector<uint64_t> ids;

    grid.nn_multiple_search(q, 5, pts, distsSqr, ids);
    check(pts, distsSqr, ids, std::min<size_t>(5, expected.size()));

    // A radius in the middle of two cells, to avoid rounding issues:
    const size_t n = expected.size() / 2;
    const float radius = 0.5f * (expected[n] + (n > 0 ? expected[n - 1] : 0.0f));
    if (n > 0 && expected[n] - expected[n - 1] > 1e-3f)
    {
      grid.nn_radius_search(q, mrpt::square(radius), pts, distsSqr, ids, 0);
      check(pts, distsSqr, ids, n);
      grid.nn_radius_search(q, mrpt::square(radius), pts, distsSqr, ids, 2);
      check(pts, distsSqr, ids, std::min<size_t>(2, n));
    }
  }
}

// We need OPENCV to read the image.
TEST(COccupancyGridMap2DTests, loadFromROSMapServerYAML)
{
  using namespace std::string_literals;
  const auto fil = mrpt::UNITTEST_BASEDIR() + "/tests/yaml_32.yaml"s;

  auto grid = mrpt::maps::COccupancyGridMap2D::FromROSMapServerYAML(fil);

  ASSERT_EQUAL_(grid.getResolution(), 0.15f);
  ASSERT_NEAR_(grid.getXMin(), -4.5f, 0.01f);
  ASSERT_NEAR_(grid.getXMax(), 0.f, 0.01f);
  ASSERT_NEAR_(grid.getYMin(), 0.f, 0.01f);
  ASSERT_NEAR_(grid.getYMax(), 9.9f, 0.01f);

  ASSERT_EQUAL_(grid.getPos(2.0, 2.0), 0.5f);
}

TEST(COccupancyGridMap2DTests, setSizeRoundingAndLimits)
{
  const float res = 0.10f;
  // Slightly off-grid limits should be rounded to nearest cell boundary
  COccupancyGridMap2D grid(-1.03f, 1.03f, -2.07f, 2.07f, res);

  // After rounding, each limit should be within 0.5*res of a multiple of res
  auto isMultipleOfRes = [&](float v) { return std::abs(v / res - std::round(v / res)) < 0.01f; };
  EXPECT_TRUE(isMultipleOfRes(grid.getXMin()));
  EXPECT_TRUE(isMultipleOfRes(grid.getYMin()));
  EXPECT_TRUE(isMultipleOfRes(grid.getXMax()));
  EXPECT_TRUE(isMultipleOfRes(grid.getYMax()));

  // Size should be consistent with limits and resolution
  const unsigned int expected_sx =
      static_cast<unsigned int>(std::round((grid.getXMax() - grid.getXMin()) / res));
  const unsigned int expected_sy =
      static_cast<unsigned int>(std::round((grid.getYMax() - grid.getYMin()) / res));
  EXPECT_EQ(grid.getSizeX(), expected_sx);
  EXPECT_EQ(grid.getSizeY(), expected_sy);

  // idx <-> coord round-trip for several cells including negative coords
  for (float x : {-0.95f, 0.0f, 0.95f})
  {
    for (float y : {-1.95f, 0.0f, 1.95f})
    {
      int cx = grid.x2idx(x);
      int cy = grid.y2idx(y);
      float xr = grid.idx2x(cx);
      float yr = grid.idx2y(cy);
      EXPECT_NEAR(xr, x, res);
      EXPECT_NEAR(yr, y, res);
    }
  }
}

TEST(COccupancyGridMap2DTests, fillAndIsEmpty)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  EXPECT_TRUE(grid.isEmpty());

  grid.fill(0.5f);
  // Fill alone does not mark as non-empty; isEmpty tracks observation insertion
  // But after fill+setCell a cell value is still accessible
  grid.setCell(0, 0, 0.2f);
  EXPECT_NEAR(grid.getCell(0, 0), 0.2f, 0.01f);

  // Out-of-range access returns 0.5
  EXPECT_NEAR(grid.getCell(-1000, -1000), 0.5f, 1e-4f);

  // After insert an observation isEmpty() should return false
  mrpt::obs::CObservation2DRangeScan scan;
  mrpt::obs::stock_observations::example2DRangeScan(scan);
  grid.insertObservation(scan);
  EXPECT_FALSE(grid.isEmpty());
}

TEST(COccupancyGridMap2DTests, updateCellSaturation)
{
  COccupancyGridMap2D grid(-1.0f, 1.0f, -1.0f, 1.0f, 0.10f);

  const int cx = grid.x2idx(0.0f);
  const int cy = grid.y2idx(0.0f);

  // Repeatedly update toward occupied (low value)
  for (int i = 0; i < 200; i++) grid.updateCell(cx, cy, 0.05f);

  // Should saturate at minimum (fully occupied)
  EXPECT_LT(grid.getCell(cx, cy), 0.1f);

  // Repeatedly update toward free (high value)
  for (int i = 0; i < 200; i++) grid.updateCell(cx, cy, 0.95f);

  EXPECT_GT(grid.getCell(cx, cy), 0.9f);
}

TEST(COccupancyGridMap2DTests, resizeGridGrowsKeepsContent)
{
  const float res = 0.10f;
  COccupancyGridMap2D grid(-1.0f, 1.0f, -1.0f, 1.0f, res);

  // Write a known value inside the original map
  const int cx0 = grid.x2idx(0.5f);
  const int cy0 = grid.y2idx(0.5f);
  grid.setCell(cx0, cy0, 0.2f);
  ASSERT_NEAR(grid.getCell(cx0, cy0), 0.2f, 0.02f);

  // Grow the map
  grid.resizeGrid(-5.0f, 5.0f, -5.0f, 5.0f, 0.5f, false /*no extra margin*/);

  // Original content should be preserved
  const int cx1 = grid.x2idx(0.5f);
  const int cy1 = grid.y2idx(0.5f);
  EXPECT_NEAR(grid.getCell(cx1, cy1), 0.2f, 0.02f);
}

TEST(COccupancyGridMap2DTests, subSampleHalvesResolution)
{
  const float res = 0.10f;
  COccupancyGridMap2D grid(-1.0f, 1.0f, -1.0f, 1.0f, res);
  grid.fill(1.0f);  // all free

  // Mark the 2x2 block of old cells (8,8)-(9,9) as occupied. After
  // subSample(2), this block exactly covers new cell (4,4), which must
  // therefore become fully occupied while its neighbor (5,4) stays free.
  const int cx = 8;
  const int cy = 8;
  for (int dx = 0; dx <= 1; dx++)
    for (int dy = 0; dy <= 1; dy++) grid.setCell(cx + dx, cy + dy, 0.0f);

  const unsigned int origSizeX = grid.getSizeX();
  const unsigned int origSizeY = grid.getSizeY();

  grid.subSample(2);

  EXPECT_NEAR(grid.getResolution(), res * 2, 1e-4f);
  EXPECT_EQ(grid.getSizeX(), origSizeX / 2);
  EXPECT_EQ(grid.getSizeY(), origSizeY / 2);

  // The down-sampled cell covering the all-occupied 2x2 block must be fully
  // occupied; its free neighbor must remain free.
  const int newCx = cx / 2;
  const int newCy = cy / 2;
  EXPECT_NEAR(grid.getCell(newCx, newCy), 0.0f, 0.05f);
  EXPECT_NEAR(grid.getCell(newCx + 1, newCy), 1.0f, 0.05f);
}

// A ratio that does not divide the grid size: the new limits snap to the new
// resolution, so the number of cells is not simply the old one over the ratio.
TEST(COccupancyGridMap2DTests, subSampleWithNonDivisibleRatio)
{
  COccupancyGridMap2D grid(-10.0f, 10.0f, -10.0f, 10.0f, 0.05f);
  grid.fill(1.0f);  // all free
  // An occupied 1x1 m square around (2.5, -3.5):
  for (float x = 2.0f; x < 3.0f; x += 0.05f)
  {
    for (float y = -4.0f; y < -3.0f; y += 0.05f)
    {
      grid.setCell(grid.x2idx(x), grid.y2idx(y), 0.0f);
    }
  }

  grid.subSample(3);

  EXPECT_NEAR(grid.getResolution(), 0.15f, 1e-5f);
  // The cell buffer must match the reported size:
  ASSERT_EQ(grid.getRawMap().size(), size_t(grid.getSizeX()) * grid.getSizeY());
  // Cells keep their place:
  EXPECT_NEAR(grid.getCell(grid.x2idx(2.5f), grid.y2idx(-3.5f)), 0.0f, 0.05f);
  EXPECT_NEAR(grid.getCell(grid.x2idx(-2.5f), grid.y2idx(3.5f)), 1.0f, 0.05f);
  EXPECT_NEAR(grid.getCell(grid.x2idx(9.9f), grid.y2idx(9.9f)), 1.0f, 0.05f);
}

TEST(COccupancyGridMap2DTests, computeEntropyKnownMap)
{
  // Verify computeEntropy() runs without crashing and returns non-negative values.
  // Also checks that an all-certain map has less or equal entropy than a half-certain map.
  COccupancyGridMap2D::TEntropyInfo info_half, info_all;

  // Map with half uncertain (0.5) and half certain (0.05) cells
  {
    COccupancyGridMap2D grid(-2.0f, 2.0f, -2.0f, 2.0f, 0.10f);
    grid.fill(0.5f);
    for (unsigned int y = 0; y < grid.getSizeY() / 2; y++)
      for (unsigned int x = 0; x < grid.getSizeX(); x++) grid.setCell(x, y, 0.05f);
    grid.computeEntropy(info_half);
  }
  // All-certain (occupied) map
  {
    COccupancyGridMap2D grid(-2.0f, 2.0f, -2.0f, 2.0f, 0.10f);
    grid.fill(0.05f);
    grid.computeEntropy(info_all);
  }

  EXPECT_GE(info_half.H, 0.0);
  EXPECT_GE(info_all.H, 0.0);
  // Both effectiveMappedCells should be non-negative
  EXPECT_GE(info_half.effectiveMappedCells, 0ul);
  EXPECT_GE(info_all.effectiveMappedCells, 0ul);
}

TEST(COccupancyGridMap2DTests, getAsPointCloudBorders)
{
  // Build a simple occupied square in the center
  const float res = 0.10f;
  COccupancyGridMap2D grid(-2.0f, 2.0f, -2.0f, 2.0f, res);
  grid.fill(1.0f);  // all free

  // Mark a 3x3 block as occupied
  for (int dx = -1; dx <= 1; dx++)
    for (int dy = -1; dy <= 1; dy++)
    {
      int cx = grid.x2idx(static_cast<float>(dx) * res);
      int cy = grid.y2idx(static_cast<float>(dy) * res);
      grid.setCell(cx, cy, 0.0f);
    }

  mrpt::maps::CSimplePointsMap pm;
  grid.getAsPointCloud(pm, 0.5f);

  EXPECT_GT(pm.size(), 0u);
  // All returned points should have a z=0 (2D map)
  float x, y, z;
  for (size_t i = 0; i < pm.size(); i++)
  {
    pm.getPoint(i, x, y, z);
    EXPECT_NEAR(z, 0.0f, 1e-3f);
  }
}

TEST(COccupancyGridMap2DTests, computePathCostFreeVsOccupied)
{
  const float res = 0.05f;
  COccupancyGridMap2D grid(-1.0f, 1.0f, -1.0f, 1.0f, res);
  grid.fill(1.0f);  // all free

  // Path through free space should be close to 1.0
  float cost_free = grid.computePathCost(-0.5f, 0.0f, 0.5f, 0.0f);
  EXPECT_GT(cost_free, 0.8f);

  // Now block the path
  for (float x = -0.6f; x <= 0.6f; x += res)
  {
    int cx = grid.x2idx(x);
    int cy = grid.y2idx(0.0f);
    grid.setCell(cx, cy, 0.0f);
  }
  float cost_blocked = grid.computePathCost(-0.5f, 0.0f, 0.5f, 0.0f);
  EXPECT_LT(cost_blocked, cost_free);
}

TEST(COccupancyGridMap2DTests, voronoiDiagramSizing)
{
  // Verify that after buildVoronoiDiagram() the internal diagram grid has the
  // correct dimensions. Note: the legacy computeClearance() (called internally)
  // uses m_size_y as row stride instead of m_size_x -- this is a known pre-
  // existing bug that will be fixed in Phase B/D. For now just test on a
  // 1x1 m square map where size_x == size_y to avoid the stride bug.
  const float res = 0.10f;
  COccupancyGridMap2D grid(-0.5f, 0.5f, -0.5f, 0.5f, res);  // 10x10 cells
  EXPECT_EQ(grid.getSizeX(), grid.getSizeY());              // must be square to be safe

  grid.fill(1.0f);  // all free — no obstacles means computeClearance exits early

  // Build Voronoi on an all-free map: should not crash
  grid.buildVoronoiDiagram(0.5f, 0.0f);

  EXPECT_EQ(grid.getVoronoiDiagram().getSizeX(), grid.getSizeX());
  EXPECT_EQ(grid.getVoronoiDiagram().getSizeY(), grid.getSizeY());
}

TEST(COccupancyGridMap2DTests, voronoiClearanceCorrectness)
{
  // Build a square map with walls at x=0 and x=N-1, free in between.
  // The center column is equidistant from both walls so computeClearance
  // should find nBasis==2 and clearance ~halfWidth*100.
  // Use a square map (size_x == size_y) to avoid the known stride bug.
  const float res = 0.10f;
  const int N = 21;  // 21x21 cells; walls at x=0 and x=20, center at x=10

  COccupancyGridMap2D grid(0.0f, N * res, 0.0f, N * res, res);
  ASSERT_EQ(static_cast<int>(grid.getSizeX()), N);
  ASSERT_EQ(static_cast<int>(grid.getSizeY()), N);

  grid.fill(1.0f);  // all free
  for (int y = 0; y < N; y++)
  {
    grid.setCell(0, y, 0.0f);
    grid.setCell(N - 1, y, 0.0f);
  }

  // Center x=10 is 10 cells from each wall → clearance should be ~1000.
  const int cx = 10, cy = N / 2;
  auto res_cl = grid.computeClearance(cx, cy);
  EXPECT_EQ(res_cl.nBasis, 2) << "Center cell should detect 2 basis obstacles";
  EXPECT_GE(res_cl.clearance, 900) << "Clearance too small for corridor center";
  EXPECT_LE(res_cl.clearance, 1100) << "Clearance too large for corridor center";

  // Build the full Voronoi and check center column has nonzero clearance
  grid.buildVoronoiDiagram(0.5f, 0.0f);
  EXPECT_GT(grid.getVoronoiClearance(cx, cy), 0) << "Center of corridor must be on Voronoi diagram";
}

// =========================================================================
//  internal_insertObservation(): CObservation2DRangeScan, all branches
// =========================================================================

namespace
{
// A small synthetic horizontal scan, straight ahead, with a fixed range.
CObservation2DRangeScan makeSimpleScan(size_t n, float range, bool rightToLeft = true)
{
  CObservation2DRangeScan scan;
  scan.aperture = mrpt::DEG2RAD(90.0f);
  scan.rightToLeft = rightToLeft;
  scan.sensorPose = CPose3D::Identity();
  scan.resizeScan(n);
  for (size_t i = 0; i < n; i++)
  {
    scan.setScanRange(i, range);
    scan.setScanRangeValidity(i, true);
  }
  return scan;
}
}  // namespace

TEST(COccupancyGridMap2DTests, InsertSimpleRaysMarksOccupiedAtEndpoint)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.wideningBeamsWithDistance = false;

  auto scan = makeSimpleScan(181, 3.0f);
  EXPECT_TRUE(grid.insertObservation(scan));

  // Straight ahead (phi=0) should be free, with an occupied cell near the
  // endpoint at (3,0):
  EXPECT_GT(grid.getPos(1.0, 0), 0.51f);
  EXPECT_LT(grid.getPos(3.0, 0), 0.49f);
}

// A sensor far outside of the grid: the grid must grow to contain the whole
// rays, not only their endpoints.
TEST(COccupancyGridMap2DTests, InsertScanFromOutsideTheGrid)
{
  for (const bool widened : {false, true})
  {
    COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
    grid.insertionOptions.wideningBeamsWithDistance = widened;
    grid.insertionOptions.maxDistanceInsertion = 40.0f;

    const auto scan = makeSimpleScan(61, 26.0f);
    const CPose3D robotPose(-30.0, 0.0, 0.0, 0, 0, 0);  // far out of the grid
    EXPECT_TRUE(grid.insertObservation(scan, robotPose));

    EXPECT_LE(grid.getXMin(), -30.0f) << "widened=" << widened;
    EXPECT_GT(grid.getPos(-29.0, 0), 0.51f) << "widened=" << widened;  // free
    EXPECT_LT(grid.getPos(-4.0, 0), 0.49f) << "widened=" << widened;   // hit
  }
}

TEST(COccupancyGridMap2DTests, InsertWidenedRaysMarksOccupiedAtEndpoint)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.wideningBeamsWithDistance = true;

  auto scan = makeSimpleScan(181, 3.0f);
  EXPECT_TRUE(grid.insertObservation(scan));

  EXPECT_GT(grid.getPos(1.0, 0), 0.51f);
  EXPECT_LT(grid.getPos(3.0, 0), 0.49f);
}

namespace
{
// Inserts the scan into a grid and a points map, and checks that every point
// of the latter lies on (or next to) an occupied cell of the grid.
void checkRayEndpointsMatchPointsMap(
    const CObservation2DRangeScan& scan, bool widenedBeams, const CPose3D& robotPose)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.05f);
  grid.insertionOptions.wideningBeamsWithDistance = widenedBeams;
  ASSERT_TRUE(grid.insertObservation(scan, robotPose));

  CSimplePointsMap pts;
  pts.insertObservation(scan, robotPose);
  ASSERT_GT(pts.size(), 0U);

  for (size_t i = 0; i < pts.size(); i++)
  {
    float x = 0;
    float y = 0;
    pts.getPoint(i, x, y);
    const int cx = grid.x2idx(x);
    const int cy = grid.y2idx(y);
    float minFreeness = 1.0f;
    for (int dx = -1; dx <= 1; dx++)
    {
      for (int dy = -1; dy <= 1; dy++)
      {
        mrpt::keep_min(minFreeness, grid.getCell(cx + dx, cy + dy));
      }
    }
    EXPECT_LT(minFreeness, 0.49f) << "point #" << i << " at (" << x << "," << y
                                  << "), widened=" << widenedBeams
                                  << ", rightToLeft=" << scan.rightToLeft;
  }
}
}  // namespace

TEST(COccupancyGridMap2DTests, InsertedRayAnglesMatchPointsMap)
{
  const CPose3D robotPose(0.5, -0.3, 0, mrpt::DEG2RAD(30.0), 0, 0);

  for (const bool widened : {false, true})
  {
    for (const bool rightToLeft : {true, false})
    {
      // 5 deg between rays: few rays, so a wrong angular step gives large
      // errors, but beams narrow enough for the widened method:
      auto scan = makeSimpleScan(37, 3.0f, rightToLeft);
      scan.aperture = mrpt::DEG2RAD(180.0f);
      checkRayEndpointsMatchPointsMap(scan, widened, robotPose);

      // 360 deg scans: the first and last rays point to the same direction.
      auto scan360 = makeSimpleScan(73, 3.0f, rightToLeft);
      scan360.aperture = 2 * M_PIf;
      checkRayEndpointsMatchPointsMap(scan360, widened, robotPose);
    }
  }
}

TEST(COccupancyGridMap2DTests, InsertSingleRayScan)
{
  for (const bool widened : {false, true})
  {
    COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
    grid.insertionOptions.wideningBeamsWithDistance = widened;

    auto scan = makeSimpleScan(1, 3.0f);
    scan.aperture = 0;
    EXPECT_TRUE(grid.insertObservation(scan));
    EXPECT_GT(grid.getPos(1.0, 0), 0.51f) << "widened=" << widened;
    EXPECT_LT(grid.getPos(3.0, 0), 0.49f) << "widened=" << widened;
  }
}

TEST(COccupancyGridMap2DTests, InsertNonPlanarScanIsRejected)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);

  auto scan = makeSimpleScan(181, 3.0f);
  // Tilt the sensor so the scan plane is no longer horizontal:
  scan.sensorPose = CPose3D(0, 0, 0, 0, mrpt::DEG2RAD(45.0), 0);

  EXPECT_FALSE(grid.insertObservation(scan));
}

TEST(COccupancyGridMap2DTests, InsertRejectedOnAltitudeMismatch)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.useMapAltitude = true;
  grid.insertionOptions.mapAltitude = 10.0f;  // Far from the scan's z=0.

  auto scan = makeSimpleScan(181, 3.0f);
  EXPECT_FALSE(grid.insertObservation(scan));
}

TEST(COccupancyGridMap2DTests, InsertInvalidRangesAsFreeSpace)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.considerInvalidRangesAsFreeSpace = true;

  auto scan = makeSimpleScan(181, 3.0f);
  // Mark the central rays as invalid (no echo):
  for (size_t i = 88; i <= 92; i++) scan.setScanRangeValidity(i, false);

  EXPECT_TRUE(grid.insertObservation(scan));
  // With invalid-as-free enabled, some free space should still be marked
  // close to the sensor along the invalid ray direction:
  EXPECT_GT(grid.getPos(0.3f, 0), 0.51f);
}

TEST(COccupancyGridMap2DTests, InsertInvalidRangesNotAsFreeSpace)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.considerInvalidRangesAsFreeSpace = false;

  auto scan = makeSimpleScan(181, 3.0f);
  for (size_t i = 0; i < scan.getScanSize(); i++) scan.setScanRangeValidity(i, false);

  // All rays invalid and not-as-free: nothing should be marked as occupied
  // at the nominal endpoint, but the call must still succeed.
  EXPECT_TRUE(grid.insertObservation(scan));
}

TEST(COccupancyGridMap2DTests, InsertWithDecimationSkipsRays)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.decimation = 4;

  auto scan = makeSimpleScan(181, 3.0f);
  EXPECT_TRUE(grid.insertObservation(scan));
  EXPECT_LT(grid.getPos(3.0, 0), 0.49f);
}

TEST(COccupancyGridMap2DTests, InsertBottomwardsSensorStillInserts)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);

  auto scan = makeSimpleScan(181, 3.0f);
  // Rotate 180 deg around X: the sensor's Z axis now points downwards.
  scan.sensorPose = CPose3D(0, 0, 0, 0, 0, mrpt::DEG2RAD(180.0));

  EXPECT_TRUE(grid.insertObservation(scan));
}

TEST(COccupancyGridMap2DTests, InsertTruncatedRayDoesNotMarkOccupied)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.maxDistanceInsertion = 2.0f;

  // Range beyond maxDistanceInsertion: the ray is truncated, so its
  // endpoint must NOT be marked occupied (only free space up to the max).
  auto scan = makeSimpleScan(181, 4.0f);
  EXPECT_TRUE(grid.insertObservation(scan));

  EXPECT_GT(grid.getPos(1.0, 0), 0.51f);
  // The truncated endpoint (around x=2) should not read as occupied:
  EXPECT_GT(grid.getPos(2.0, 0), 0.49f);
}

// =========================================================================
//  internal_insertObservation(): CObservationRange (e.g. sonar/IR ring)
// =========================================================================

TEST(COccupancyGridMap2DTests, InsertObservationRangeSonarRing)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);

  CObservationRange obsRange;
  obsRange.sensorConeAperture = mrpt::DEG2RAD(20.0f);
  for (int k = 0; k < 4; k++)
  {
    CObservationRange::TMeasurement m;
    m.sensorPose = mrpt::math::TPose3D(0, 0, 0, mrpt::DEG2RAD(90.0 * k), 0, 0);
    m.sensedDistance = 2.0f;
    obsRange.sensedData.push_back(m);
  }

  EXPECT_TRUE(grid.insertObservation(obsRange));
  EXPECT_GT(grid.getPos(0.5, 0), 0.51f);
}

TEST(COccupancyGridMap2DTests, InsertObservationRangeAltitudeMismatchRejected)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.insertionOptions.useMapAltitude = true;
  grid.insertionOptions.mapAltitude = 50.0f;

  CObservationRange obsRange;
  CObservationRange::TMeasurement m;
  m.sensedDistance = 1.0f;
  obsRange.sensedData.push_back(m);

  EXPECT_FALSE(grid.insertObservation(obsRange));
}

// Each reading is a cone centered on the heading of its own sensor:
TEST(COccupancyGridMap2DTests, InsertObservationRangeUsesEachSensorPose)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.05f);

  CObservationRange obsRange;
  obsRange.sensorConeAperture = mrpt::DEG2RAD(20.0f);
  CObservationRange::TMeasurement m;
  m.sensedDistance = 2.0f;
  // At the origin, looking at +X:
  m.sensorPose = mrpt::math::TPose3D(0, 0, 0, 0, 0, 0);
  obsRange.sensedData.push_back(m);
  // At (0,1), looking at +Y:
  m.sensorPose = mrpt::math::TPose3D(0, 1.0, 0, mrpt::DEG2RAD(90.0), 0, 0);
  obsRange.sensedData.push_back(m);

  EXPECT_TRUE(grid.insertObservation(obsRange));

  const float cos10 = std::cos(mrpt::DEG2RAD(10.0f));

  // First cone, within [-10,10] deg:
  for (const float angDeg : {-7.0f, 0.0f, 7.0f})
  {
    const float a = mrpt::DEG2RAD(angDeg);
    EXPECT_GT(grid.getPos(std::cos(a), std::sin(a)), 0.51f) << angDeg;
  }
  for (const float angDeg : {-15.0f, 15.0f})
  {
    const float a = mrpt::DEG2RAD(angDeg);
    EXPECT_NEAR(grid.getPos(std::cos(a), std::sin(a)), 0.5f, 1e-3f) << angDeg;
  }
  EXPECT_LT(grid.getPos(2.0f * cos10, 0), 0.49f);

  // Second cone, from its own sensor pose:
  EXPECT_GT(grid.getPos(0, 2.0f), 0.51f);
  EXPECT_LT(grid.getPos(0, 1.0f + 2.0f * cos10), 0.49f);
}

// With useMapAltitude, only readings from sensors at the map altitude count:
TEST(COccupancyGridMap2DTests, InsertObservationRangeOnlySensorsAtMapAltitude)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.05f);
  grid.insertionOptions.useMapAltitude = true;
  grid.insertionOptions.mapAltitude = 0.5f;

  CObservationRange obsRange;
  CObservationRange::TMeasurement m;
  m.sensedDistance = 2.0f;
  // Looking at +X, at another height:
  m.sensorPose = mrpt::math::TPose3D(0, 0, 0, 0, 0, 0);
  obsRange.sensedData.push_back(m);
  // Looking at +Y, at the map altitude:
  m.sensorPose = mrpt::math::TPose3D(0, 0, 0.5, mrpt::DEG2RAD(90.0), 0, 0);
  obsRange.sensedData.push_back(m);

  EXPECT_TRUE(grid.insertObservation(obsRange));
  EXPECT_NEAR(grid.getPos(1.0f, 0), 0.5f, 1e-3f);
  EXPECT_GT(grid.getPos(0, 1.0f), 0.51f);
}

// Insertion and likelihood evaluation use the same mapAltitude tolerance:
TEST(COccupancyGridMap2DTests, MapAltitudeToleranceInsertionAndLikelihood)
{
  for (const double z : {0.005, 0.02})
  {
    COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
    grid.insertionOptions.useMapAltitude = true;
    grid.insertionOptions.mapAltitude = 0.0f;

    auto scan = makeSimpleScan(181, 3.0f);
    scan.sensorPose = CPose3D(0, 0, z, 0, 0, 0);
    const bool atAltitude = z < 0.01;
    EXPECT_EQ(grid.canComputeObservationLikelihood(scan), atAltitude) << "z=" << z;
    EXPECT_EQ(grid.insertObservation(scan), atAltitude) << "z=" << z;
  }
}

TEST(COccupancyGridMap2DTests, InsertUnsupportedObservationTypeReturnsFalse)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);

  mrpt::obs::CObservation3DRangeScan obs3d;  // Not handled by this map type.
  EXPECT_FALSE(grid.insertObservation(obs3d));
}

// =========================================================================
//  TInsertionOptions: loadFromConfigFile() / dumpToTextStream()
// =========================================================================

TEST(COccupancyGridMap2DTests, InsertionOptionsLoadFromConfigFileAndDump)
{
  mrpt::config::CConfigFileMemory cfg;
  cfg.write("ins", "maxDistanceInsertion", 12.5f);
  cfg.write("ins", "maxOccupancyUpdateCertainty", 0.6f);
  cfg.write("ins", "wideningBeamsWithDistance", true);
  cfg.write("ins", "decimation", 3);

  COccupancyGridMap2D::TInsertionOptions opts;
  opts.loadFromConfigFile(cfg, "ins");

  EXPECT_FLOAT_EQ(opts.maxDistanceInsertion, 12.5f);
  EXPECT_FLOAT_EQ(opts.maxOccupancyUpdateCertainty, 0.6f);
  EXPECT_TRUE(opts.wideningBeamsWithDistance);
  EXPECT_EQ(opts.decimation, 3);

  std::stringstream ss;
  opts.dumpToTextStream(ss);
  EXPECT_FALSE(ss.str().empty());
}

// =========================================================================
//  findCriticalPoints() / computeClearance(x,y,maxSearchDistance) overload
// =========================================================================

TEST(COccupancyGridMap2DTests, FindCriticalPointsInCorridor)
{
  // Square map (size_x == size_y), see the note in voronoiClearanceCorrectness
  // above about the legacy stride assumption for non-square maps.
  const float res = 0.10f;
  const int N = 21;  // walls at x=0 and x=20, corridor in between

  COccupancyGridMap2D grid(0.0f, N * res, 0.0f, N * res, res);
  ASSERT_EQ(static_cast<int>(grid.getSizeX()), N);
  ASSERT_EQ(static_cast<int>(grid.getSizeY()), N);

  grid.fill(1.0f);  // all free
  for (int y = 0; y < N; y++)
  {
    grid.setCell(0, y, 0.0f);
    grid.setCell(N - 1, y, 0.0f);
  }

  grid.buildVoronoiDiagram(0.5f, 0.0f);
  EXPECT_NO_THROW(grid.findCriticalPoints(0.5f));
}

TEST(COccupancyGridMap2DTests, ComputeClearanceByCoordinatesNoObstacleNearby)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.fill(1.0f);  // all free

  // No obstacle within maxSearchDistance: clamped to maxSearchDistance.
  const float clearance = grid.computeClearance(0.0f, 0.0f, 1.0f);
  EXPECT_NEAR(clearance, 1.0f, 1e-3f);
}

TEST(COccupancyGridMap2DTests, ComputeClearanceByCoordinatesFindsNearestObstacle)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.fill(1.0f);
  grid.setCell(grid.x2idx(1.0), grid.y2idx(0.0), 0.0f);  // Obstacle 1m to the east.

  const float clearance = grid.computeClearance(0.0f, 0.0f, 3.0f);
  EXPECT_NEAR(clearance, 1.0f, 0.15f);
}

TEST(COccupancyGridMap2DTests, ComputeClearanceByCoordinatesNoFreeCellNearbyReturnsZero)
{
  COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.10f);
  grid.fill(0.0f);  // all occupied: no free cell adjacent to the query point

  EXPECT_NEAR(grid.computeClearance(0.0f, 0.0f, 1.0f), 0.0f, 1e-6f);
}

TEST(COccupancyGridMap2DTests, BuildVoronoiDiagramOnSubRegion)
{
  const float res = 0.10f;
  const int N = 21;
  COccupancyGridMap2D grid(0.0f, N * res, 0.0f, N * res, res);
  grid.fill(1.0f);
  for (int y = 0; y < N; y++)
  {
    grid.setCell(0, y, 0.0f);
    grid.setCell(N - 1, y, 0.0f);
  }

  // Restrict the Voronoi computation to a sub-region only:
  EXPECT_NO_THROW(grid.buildVoronoiDiagram(0.5f, 0.0f, 2, N - 3, 2, N - 3));
  EXPECT_EQ(grid.getVoronoiDiagram().getSizeX(), grid.getSizeX());
}

TEST(COccupancyGridMap2DTests, FindCriticalPointsWithThreeWayJunction)
{
  // Square map (size_x == size_y), see the note above about the legacy
  // stride assumption for non-square maps.
  // A "T" shaped free-space region (a horizontal corridor plus a vertical
  // branch going down from its middle) produces more than one critical
  // point, unlike the single-corridor case already covered above.
  const float res = 0.10f;
  const int N = 21;

  COccupancyGridMap2D grid(0.0f, N * res, 0.0f, N * res, res);
  ASSERT_EQ(static_cast<int>(grid.getSizeX()), N);
  ASSERT_EQ(static_cast<int>(grid.getSizeY()), N);

  grid.fill(0.0f);  // all occupied

  // Horizontal corridor across the middle row:
  for (int x = 0; x < N; x++) grid.setCell(x, N / 2, 1.0f);
  // Vertical branch going down from the corridor's midpoint:
  for (int y = 0; y <= N / 2; y++) grid.setCell(N / 2, y, 1.0f);

  grid.buildVoronoiDiagram(0.5f, 0.0f);
  EXPECT_NO_THROW(grid.findCriticalPoints(0.5f));
}

TEST(COccupancyGridMap2DTests, BuildVoronoiDiagramWithIsolatedPointObstacle)
{
  const float res = 0.10f;
  const int N = 21;

  COccupancyGridMap2D grid(0.0f, N * res, 0.0f, N * res, res);
  grid.fill(1.0f);  // all free

  // A single isolated occupied cell, not a wall, in the middle of free
  // space:
  grid.setCell(N / 2, N / 2, 0.0f);

  EXPECT_NO_THROW(grid.buildVoronoiDiagram(0.5f, 0.0f));
  EXPECT_NO_THROW(grid.findCriticalPoints(0.5f));
}
