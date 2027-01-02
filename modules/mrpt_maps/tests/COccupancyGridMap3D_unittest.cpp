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
#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/COccupancyGridMap3D.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/obs/stock_observations.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/tfest/TMatchingPair.h>
#include <mrpt/viz/COctoMapVoxels.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <test_mrpt_common.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

TEST(COccupancyGridMap3DTests, insert2DScan)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  // Insert the scan in the grid map and check expected values:
  {
    mrpt::maps::COccupancyGridMap3D grid;
    grid.insertObservation(scan1);

    // A cell in front of the laser should have a high "freeness"
    EXPECT_GT(grid.getFreenessByPos(0.5, 0, 0), 0.53f);
  }
}

TEST(COccupancyGridMap3DTests, NearestNeighborsCapable)
{
  // low freeness=occupied
  const float occupied = 0.2f, resolution = 0.10f;
  const std::vector<mrpt::math::TPoint3Df> occupiedPoints = {
      {1.0f, 2.0f, 1.0f},
      {1.1f, 2.0f, 1.0f},
      {1.2f, 2.0f, 1.0f},
      {2.0f, 3.0f, 2.0f}
  };

  mrpt::maps::COccupancyGridMap3D grid({-10.0f, -10.0f, -5.0f}, {10.0f, 10.0f, 50.0f}, resolution);
  for (const auto& pt : occupiedPoints) grid.setFreenessByPos(pt.x, pt.y, pt.z, occupied);

  mrpt::maps::NearestNeighborsCapable& nn =
      dynamic_cast<mrpt::maps::NearestNeighborsCapable&>(grid);

  {
    mrpt::math::TPoint3Df result;
    uint64_t resultIndex;
    float out_dist_sqr = 0;
    bool found = nn.nn_single_search({0.90f, 1.95f, 1.0f}, result, out_dist_sqr, resultIndex);
    EXPECT_TRUE(found);
    EXPECT_NEAR(result.x, 1.0f, resolution);
    EXPECT_NEAR(result.y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dist_sqr), 0.15f, resolution);
  }
  {
    mrpt::math::TPoint3Df result;
    uint64_t resultIndex;
    float out_dist_sqr = 0;
    bool found = nn.nn_single_search({-4.0f, 2.1f, 1.0f}, result, out_dist_sqr, resultIndex);
    EXPECT_TRUE(found);
    EXPECT_NEAR(result.x, 1.0f, resolution);
    EXPECT_NEAR(result.y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dist_sqr), 5.0f, resolution);
  }

  {
    std::vector<mrpt::math::TPoint3Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_multiple_search({-2.0f, 5.0f, 1.0f}, 2, results, out_dists_sqr, resultIndices);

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
    std::vector<mrpt::math::TPoint3Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_radius_search(
        {-2.0f, 5.0f, 1.0f}, mrpt::square(10.0f), results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), occupiedPoints.size());
    EXPECT_EQ(out_dists_sqr.size(), results.size());

    EXPECT_NEAR(results.at(0).x, 1.0f, resolution);
    EXPECT_NEAR(results.at(0).y, 2.0f, resolution);
    EXPECT_NEAR(std::sqrt(out_dists_sqr.at(0)), std::hypot(-2.0f - 1.0f, 5.0f - 2.0f), resolution);
  }
  {
    std::vector<mrpt::math::TPoint3Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_radius_search(
        {0.9f, 1.9f, 1.0f}, mrpt::square(1.0f), results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), 3UL);
    EXPECT_EQ(out_dists_sqr.size(), results.size());
  }
  {
    std::vector<mrpt::math::TPoint3Df> results;
    std::vector<float> out_dists_sqr;
    std::vector<uint64_t> resultIndices;
    nn.nn_radius_search(
        {0.5f, 1.5f, 1.0f}, mrpt::square(0.5f), results, out_dists_sqr, resultIndices);

    EXPECT_EQ(results.size(), 0UL);
    EXPECT_EQ(out_dists_sqr.size(), results.size());
  }
}

TEST(COccupancyGridMap3DTests, NearestNeighborAboveAndBelow)
{
  using mrpt::math::TPoint3Df;
  for (const float obstacleZ : {-0.95f, 1.95f})
  {
    mrpt::maps::COccupancyGridMap3D grid({-2.0, -2.0, -1.0}, {2.0, 2.0, 2.0}, 0.1f);
    grid.setFreenessByPos(0.05f, 0.05f, obstacleZ, 0.1f);

    TPoint3Df result;
    float distSqr = 0;
    uint64_t id = 0;
    ASSERT_TRUE(grid.nn_single_search(TPoint3Df(0.05f, 0.05f, 0.55f), result, distSqr, id));
    EXPECT_NEAR(result.x, 0.05f, 1e-4f);
    EXPECT_NEAR(result.y, 0.05f, 1e-4f);
    EXPECT_NEAR(result.z, obstacleZ, 1e-4f);
    EXPECT_NEAR(std::sqrt(distSqr), std::abs(obstacleZ - 0.55f), 1e-4f);
  }
}

// Compares all searches against visiting all the cells
TEST(COccupancyGridMap3DTests, NearestNeighborsVsBruteForce)
{
  using mrpt::math::TPoint3Df;
  auto& rng = mrpt::random::getRandomGenerator();
  rng.randomize(1234);

  for (int iter = 0; iter < 200; iter++)
  {
    const unsigned int sizeX = 20, sizeY = 20, sizeZ = 15;
    mrpt::maps::COccupancyGridMap3D grid({-1.0, -1.0, -0.5}, {1.0, 1.0, 1.0}, 0.1f);
    for (int i = 0; i < 1 + iter % 30; i++)
    {
      grid.setCellFreeness(
          rng.drawUniform32bit() % sizeX, rng.drawUniform32bit() % sizeY,
          rng.drawUniform32bit() % sizeZ, 0.1f);
    }

    // Also from outside of the grid:
    const TPoint3Df q(
        static_cast<float>(rng.drawUniform(-2.0, 2.0)),
        static_cast<float>(rng.drawUniform(-2.0, 2.0)),
        static_cast<float>(rng.drawUniform(-2.0, 2.0)));

    std::vector<float> expected;
    for (unsigned int cx = 0; cx < sizeX; cx++)
    {
      for (unsigned int cy = 0; cy < sizeY; cy++)
      {
        for (unsigned int cz = 0; cz < sizeZ; cz++)
        {
          if (grid.getCellFreeness(cx, cy, cz) < 0.5f)
          {
            const TPoint3Df center(
                -1.0f + 0.1f * (static_cast<float>(cx) + 0.5f),
                -1.0f + 0.1f * (static_cast<float>(cy) + 0.5f),
                -0.5f + 0.1f * (static_cast<float>(cz) + 0.5f));
            expected.push_back((center - q).norm());
          }
        }
      }
    }
    std::sort(expected.begin(), expected.end());

    const auto check = [&](const std::vector<TPoint3Df>& pts, const std::vector<float>& distsSqr,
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

    std::vector<TPoint3Df> pts;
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

TEST(COccupancyGridMap3DTests, insertScan3D)
{
  using namespace std::string_literals;

  const auto fil = mrpt::UNITTEST_BASEDIR() + "/tests/test-3d-obs-ground.rawlog"s;
  if (!mrpt::system::fileExists(fil))
  {
    GTEST_FAIL() << "ERROR: test due to missing file: " << fil << "\n";
    return;
  }

  // Load sample 3D scan from file:
  mrpt::obs::CSensoryFrame sf;
  mrpt::io::CCompressedInputStream f(fil);
  mrpt::serialization::archiveFrom(f) >> sf;

  auto obs = sf.getObservationByClass<mrpt::obs::CObservation3DRangeScan>();
  ASSERT_(obs);

  {
    mrpt::maps::COccupancyGridMap3D grid;
    grid.insertObservation(*obs);

    // A cell between the camera (z=1.27, looking down) and the ground should
    // have a high "freeness"
    EXPECT_GT(grid.getFreenessByPos(0.4f, 0.1f, 0.6f), 0.53f);
  }
}

// =========================================================================
//  Likelihood: not implemented yet, so canCompute is false for all
//  observations and computeObservationLikelihood returns a neutral 0
// =========================================================================

TEST(COccupancyGridMap3DTests, CanComputeObservationLikelihood2DScanFalse)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  EXPECT_FALSE(grid.canComputeObservationLikelihood(scan1));
}

TEST(COccupancyGridMap3DTests, CanComputeObservationLikelihoodOtherTypeFalse)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation3DRangeScan scan3d;
  EXPECT_FALSE(grid.canComputeObservationLikelihood(scan3d));
}

TEST(COccupancyGridMap3DTests, ComputeObservationLikelihoodIsNeutral)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  EXPECT_EQ(grid.computeObservationLikelihood(scan1, mrpt::poses::CPose3D::Identity()), 0.0);
}

// =========================================================================
//  updateCell / fill / setSize / resizeGrid / isEmpty
// =========================================================================

TEST(COccupancyGridMap3DTests, IsEmptyBeforeAndAfterInsertion)
{
  mrpt::maps::COccupancyGridMap3D grid;
  EXPECT_TRUE(grid.isEmpty());

  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);
  EXPECT_FALSE(grid.isEmpty());
}

TEST(COccupancyGridMap3DTests, UpdateCellAndFill)
{
  mrpt::maps::COccupancyGridMap3D grid({-2.0f, -2.0f, -2.0f}, {2.0f, 2.0f, 2.0f}, 0.5f);
  // fill()/updateCell() are low-level cell manipulators that don't go
  // through OnPostSuccesfulInsertObs(), so isEmpty() (which only reflects
  // whether insertObservation() has ever succeeded) stays true; just check
  // neither call throws.
  EXPECT_NO_THROW(grid.fill(0.5f));
  EXPECT_NO_THROW(grid.updateCell(0, 0, 0, 0.9f));
}

TEST(COccupancyGridMap3DTests, SetSizeAndResizeGrid)
{
  mrpt::maps::COccupancyGridMap3D grid({-1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, 1.0f}, 0.5f);
  EXPECT_NO_THROW(grid.setSize({-2.0f, -2.0f, -2.0f}, {2.0f, 2.0f, 2.0f}, 0.5f));
  EXPECT_NO_THROW(grid.resizeGrid({-3.0f, -3.0f, -3.0f}, {3.0f, 3.0f, 3.0f}));
}

// =========================================================================
//  determineMatching2D / compute3DMatchingRatio
// =========================================================================

TEST(COccupancyGridMap3DTests, DetermineMatching2DNotImplementedThrows)
{
  // determineMatching2D() and compute3DMatchingRatio() are stubs (see
  // "Implement me!" in COccupancyGridMap3D.cpp) -- verify the documented
  // (if unfinished) behavior rather than a working match:
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  auto otherMap = mrpt::maps::CSimplePointsMap::Create();
  otherMap->insertPoint(0.5f, 0.0f, 0.0f);

  mrpt::maps::TMatchingParams params;
  params.maxDistForCorrespondence = 1.0f;
  mrpt::maps::TMatchingExtraResults extraResults;
  mrpt::tfest::TMatchingPairList correspondences;

  EXPECT_THROW(
      grid.determineMatching2D(
          otherMap.get(), mrpt::poses::CPose2D(0, 0, 0), correspondences, params, extraResults),
      std::exception);
}

TEST(COccupancyGridMap3DTests, Compute3DMatchingRatioNotImplementedThrows)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  mrpt::maps::CSimplePointsMap otherMap;
  otherMap.insertPoint(0.5f, 0.0f, 0.0f);

  mrpt::maps::TMatchingRatioParams params;
  EXPECT_THROW(
      grid.compute3DMatchingRatio(&otherMap, mrpt::poses::CPose3D::Identity(), params),
      std::exception);
}

// =========================================================================
//  getAsOctoMapVoxels / getVisualizationInto / saveMetricMapRepresentationToFile
// =========================================================================

TEST(COccupancyGridMap3DTests, GetAsOctoMapVoxels)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  mrpt::viz::COctoMapVoxels voxels;
  EXPECT_NO_THROW(grid.getAsOctoMapVoxels(voxels));
}

TEST(COccupancyGridMap3DTests, GetAsOctoMapVoxelsColors)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  // Default object color (opaque white) and COLOR_FROM_OCCUPANCY mode:
  mrpt::viz::COctoMapVoxels voxels;
  grid.getAsOctoMapVoxels(voxels);

  ASSERT_GT(voxels.getVoxelCount(mrpt::viz::VOXEL_SET_OCCUPIED), 0U);
  ASSERT_GT(voxels.getVoxelCount(mrpt::viz::VOXEL_SET_FREESPACE), 0U);

  const auto& occ = voxels.getVoxel(mrpt::viz::VOXEL_SET_OCCUPIED, 0).color;
  const auto& fre = voxels.getVoxel(mrpt::viz::VOXEL_SET_FREESPACE, 0).color;
  EXPECT_EQ(occ.A, 255);
  EXPECT_EQ(fre.A, 255);
  // Occupied voxels are darker than free ones:
  EXPECT_LT(occ.R, fre.R);
  EXPECT_GT(fre.R, 128);
}

TEST(COccupancyGridMap3DTests, GetAsOctoMapVoxelsAllColorModes)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  using VM = mrpt::viz::COctoMapVoxels;
  for (const auto mode :
       {VM::COLOR_FROM_HEIGHT, VM::TRANSPARENCY_FROM_OCCUPANCY, VM::TRANS_AND_COLOR_FROM_OCCUPANCY,
        VM::MIXED, VM::FIXED})
  {
    mrpt::viz::COctoMapVoxels voxels;
    voxels.setVisualizationMode(mode);
    grid.getAsOctoMapVoxels(voxels);
    ASSERT_GT(voxels.getVoxelCount(mrpt::viz::VOXEL_SET_OCCUPIED), 0U);
    ASSERT_GT(voxels.getVoxelCount(mrpt::viz::VOXEL_SET_FREESPACE), 0U);

    const auto& occ = voxels.getVoxel(mrpt::viz::VOXEL_SET_OCCUPIED, 0).color;
    const auto& fre = voxels.getVoxel(mrpt::viz::VOXEL_SET_FREESPACE, 0).color;
    switch (mode)
    {
      case VM::COLOR_FROM_HEIGHT:
      case VM::FIXED:
        EXPECT_EQ(occ.A, 255);
        EXPECT_EQ(fre.A, 255);
        break;
      case VM::TRANS_AND_COLOR_FROM_OCCUPANCY:
        EXPECT_EQ(occ.A, 50);
        EXPECT_LT(occ.R, fre.R);
        break;
      case VM::TRANSPARENCY_FROM_OCCUPANCY:
      case VM::MIXED:
        // Occupied voxels are more opaque than free ones:
        EXPECT_GT(occ.A, fre.A);
        break;
      default:
        break;
    }
  }
}

TEST(COccupancyGridMap3DTests, GetVisualizationInto)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  auto scene = mrpt::viz::CSetOfObjects::Create();
  EXPECT_NO_THROW(grid.getVisualizationInto(*scene));
}

TEST(COccupancyGridMap3DTests, SaveMetricMapRepresentationToFile)
{
  mrpt::maps::COccupancyGridMap3D grid;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  grid.insertObservation(scan1);

  static std::atomic<int> counter{0};
  const auto dir = std::filesystem::temp_directory_path();
  const std::string prefix =
      (dir / ("mrpt_COccupancyGridMap3D_unittest_" + std::to_string(static_cast<long>(getpid())) +
              "_" + std::to_string(counter++)))
          .string();

  EXPECT_NO_THROW(grid.saveMetricMapRepresentationToFile(prefix));
  std::filesystem::remove(prefix + "_binary.bt");
  std::filesystem::remove(prefix + "_3D.3Dscene");
}

// =========================================================================
//  Serialization round-trip
// =========================================================================

TEST(COccupancyGridMap3DTests, SerializeRoundTrip)
{
  mrpt::maps::COccupancyGridMap3D src;
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);
  src.insertObservation(scan1);

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << src;
  }
  buf.Seek(0);

  mrpt::serialization::CSerializable::Ptr obj;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar >> obj;
  }
  auto* dst = dynamic_cast<mrpt::maps::COccupancyGridMap3D*>(obj.get());
  ASSERT_NE(dst, nullptr);
  EXPECT_FALSE(dst->isEmpty());
}

// =========================================================================
//  TInsertionOptions / TRenderingOptions: load/save/serialize
// =========================================================================

TEST(COccupancyGridMap3DTests, InsertionOptionsConfigFileRoundTrip)
{
  mrpt::config::CConfigFileMemory cfg;
  cfg.write("ins", "maxDistanceInsertion", 20.0f);
  cfg.write("ins", "maxOccupancyUpdateCertainty", 0.7f);
  cfg.write("ins", "decimation", 2);

  mrpt::maps::COccupancyGridMap3D::TInsertionOptions opts;
  opts.loadFromConfigFile(cfg, "ins");
  EXPECT_NEAR(opts.maxDistanceInsertion, 20.0f, 1e-3f);
  EXPECT_NEAR(opts.maxOccupancyUpdateCertainty, 0.7f, 1e-3f);
  EXPECT_EQ(opts.decimation, 2u);

  mrpt::config::CConfigFileMemory cfg2;
  EXPECT_NO_THROW(opts.saveToConfigFile(cfg2, "ins"));
}

TEST(COccupancyGridMap3DTests, RenderingOptionsSerializeRoundTrip)
{
  mrpt::maps::COccupancyGridMap3D::TRenderingOptions opts;
  opts.generateGridLines = true;
  opts.generateOccupiedVoxels = false;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    opts.writeToStream(ar);
  }
  buf.Seek(0);

  mrpt::maps::COccupancyGridMap3D::TRenderingOptions dst;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    dst.readFromStream(ar);
  }
  EXPECT_TRUE(dst.generateGridLines);
  EXPECT_FALSE(dst.generateOccupiedVoxels);
}

// =========================================================================
//  TMapDefinition / optionsByName
// =========================================================================

TEST(COccupancyGridMap3DTests, MapDefinitionLoadAndCreate)
{
  const mrpt::config::CConfigFileMemory cfg(R""""(
[map_occ3d_00_creationOpts]
resolution=0.25

[map_occ3d_00_insertOpts]
maxDistanceInsertion=12.0
)"""");

  mrpt::maps::COccupancyGridMap3D::TMapDefinition def;
  def.loadFromConfigFile(cfg, "map_occ3d_00");

  std::stringstream ss;
  def.dumpToTextStream(ss);
  EXPECT_FALSE(ss.str().empty());

  auto map = mrpt::maps::COccupancyGridMap3D::CreateFromMapDefinition(def);
  ASSERT_NE(map, nullptr);
  EXPECT_NEAR(map->insertionOptions.maxDistanceInsertion, 12.0f, 1e-3f);
}

TEST(COccupancyGridMap3DTests, OptionsByName)
{
  mrpt::maps::COccupancyGridMap3D grid;
  const auto opts = grid.optionsByName();
  EXPECT_FALSE(opts.empty());
}

// =========================================================================
//  insertRay() / insertPointCloud()
// =========================================================================

TEST(COccupancyGridMap3DTests, InsertRayEndIsOccupiedFlag)
{
  const mrpt::math::TPoint3D sensor(0.05, 0.05, 0.05);
  const mrpt::math::TPoint3D end(1.05, 0.05, 0.05);

  mrpt::maps::COccupancyGridMap3D grid({-2, -2, -2}, {2, 2, 2}, 0.1f);
  grid.insertRay(sensor, end, false);
  EXPECT_GE(grid.getFreenessByPos(1.05f, 0.05f, 0.05f), 0.5f);
  EXPECT_GT(grid.getFreenessByPos(0.55f, 0.05f, 0.05f), 0.5f);

  grid.insertRay(sensor, end, true);
  EXPECT_LT(grid.getFreenessByPos(1.05f, 0.05f, 0.05f), 0.5f);
}

TEST(COccupancyGridMap3DTests, InsertPointCloudRangeLimits)
{
  const mrpt::math::TPoint3D sensor(0.05, 0.05, 0.05);
  mrpt::maps::CSimplePointsMap pts;
  pts.insertPoint(3.05f, 0.05f, 0.05f);

  // Beyond maxValidRange: free ray, but no obstacle at its end.
  {
    mrpt::maps::COccupancyGridMap3D grid({-5, -5, -5}, {5, 5, 5}, 0.1f);
    grid.insertPointCloud(sensor, pts, 2.0f);
    EXPECT_GE(grid.getFreenessByPos(3.05f, 0.05f, 0.05f), 0.5f);
    EXPECT_GT(grid.getFreenessByPos(2.55f, 0.05f, 0.05f), 0.5f);
  }
  // Beyond maxDistanceInsertion: the ray is truncated, with no obstacle.
  {
    mrpt::maps::COccupancyGridMap3D grid({-5, -5, -5}, {5, 5, 5}, 0.1f);
    grid.insertionOptions.maxDistanceInsertion = 1.5f;
    grid.insertPointCloud(sensor, pts);
    EXPECT_GT(grid.getFreenessByPos(1.25f, 0.05f, 0.05f), 0.5f);
    EXPECT_NEAR(grid.getFreenessByPos(2.05f, 0.05f, 0.05f), 0.5f, 1e-3f);
    EXPECT_NEAR(grid.getFreenessByPos(3.05f, 0.05f, 0.05f), 0.5f, 1e-3f);
  }
  // Within both limits: obstacle at the end.
  {
    mrpt::maps::COccupancyGridMap3D grid({-5, -5, -5}, {5, 5, 5}, 0.1f);
    grid.insertPointCloud(sensor, pts);
    EXPECT_LT(grid.getFreenessByPos(3.05f, 0.05f, 0.05f), 0.5f);
  }
  // Exactly at maxDistanceInsertion: still a valid echo (only longer rays are truncated).
  {
    mrpt::maps::COccupancyGridMap3D grid({-5, -5, -5}, {5, 5, 5}, 0.1f);
    grid.insertionOptions.maxDistanceInsertion = 1.0f;
    mrpt::maps::CSimplePointsMap pt1;
    pt1.insertPoint(1.25f, 0.25f, 0.25f);  // exact distance of 1.0
    grid.insertPointCloud({0.25, 0.25, 0.25}, pt1, 2.0f);
    EXPECT_LT(grid.getFreenessByPos(1.25f, 0.25f, 0.25f), 0.5f);
  }
}

// Rays must be traced from and to the actual points, not from the corners of
// their voxels: every free voxel must be crossed by (or touch) the segment.
TEST(COccupancyGridMap3DTests, InsertRayFollowsTheSegment)
{
  const double res = 0.1;
  const std::vector<std::pair<mrpt::math::TPoint3D, mrpt::math::TPoint3D>> rays = {
      {  {0.0, 0.0, 0.0},   {-3.0, -2.0, 1.0}},
      {{0.07, 0.03, 0.0}, {2.33, -1.27, -0.4}},
      {{-0.5, 0.25, 0.1},   {1.0, 3.11, 2.02}},
  };

  for (const auto& [a, b] : rays)
  {
    mrpt::maps::COccupancyGridMap3D grid({-4, -4, -4}, {4, 4, 4}, static_cast<float>(res));
    grid.insertRay(a, b, true);

    // The voxel with the sensor must be free:
    EXPECT_GT(
        grid.getFreenessByPos(
            static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z)),
        0.5f);

    const auto& g = grid.m_grid;
    const auto ab = b - a;
    double maxDist = 0;
    size_t nFree = 0;
    for (unsigned int cz = 0; cz < g.getSizeZ(); cz++)
    {
      for (unsigned int cy = 0; cy < g.getSizeY(); cy++)
      {
        for (unsigned int cx = 0; cx < g.getSizeX(); cx++)
        {
          if (grid.getCellFreeness(cx, cy, cz) <= 0.5f)
          {
            continue;
          }
          nFree++;
          const mrpt::math::TPoint3D c(
              g.idx2x(static_cast<int>(cx)) + 0.5 * res, g.idx2y(static_cast<int>(cy)) + 0.5 * res,
              g.idx2z(static_cast<int>(cz)) + 0.5 * res);
          double t = (c - a).x * ab.x + (c - a).y * ab.y + (c - a).z * ab.z;
          t = std::max(0.0, std::min(1.0, t / ab.sqrNorm()));
          maxDist = std::max(maxDist, (c - (a + ab * t)).norm());
        }
      }
    }
    EXPECT_GT(nFree, 0u);
    // Half the diagonal of a voxel:
    EXPECT_LE(maxDist, 0.5 * std::sqrt(3.0) * res + 1e-6);
  }
}

TEST(COccupancyGridMap3DTests, InsertionOptionsLoad3DRangeDecimationAndRaytrace)
{
  mrpt::config::CConfigFileMemory cfg;
  cfg.write("ins", "decimation_3d_range", 4);
  cfg.write("ins", "raytraceEmptyCells", false);

  mrpt::maps::COccupancyGridMap3D::TInsertionOptions opts;
  opts.loadFromConfigFile(cfg, "ins");
  EXPECT_EQ(opts.decimation_3d_range, 4u);
  EXPECT_FALSE(opts.raytraceEmptyCells);

  mrpt::config::CConfigFileMemory cfg2;
  opts.saveToConfigFile(cfg2, "ins");
  mrpt::maps::COccupancyGridMap3D::TInsertionOptions opts2;
  opts2.loadFromConfigFile(cfg2, "ins");
  EXPECT_EQ(opts2.decimation_3d_range, 4u);
  EXPECT_FALSE(opts2.raytraceEmptyCells);
}

TEST(COccupancyGridMap3DTests, InsertionOptionsRejectInvalidDecimations)
{
  for (const auto& [key, value] : std::vector<std::pair<std::string, int>>{
           {"decimation_3d_range",   0},
           {"decimation_3d_range", 256},
           {"decimation_3d_range",  -1},
           {         "decimation",   0}
  })
  {
    mrpt::config::CConfigFileMemory cfg;
    cfg.write("ins", key, value);
    mrpt::maps::COccupancyGridMap3D::TInsertionOptions opts;
    EXPECT_ANY_THROW(opts.loadFromConfigFile(cfg, "ins")) << key << "=" << value;
  }

  mrpt::config::CConfigFileMemory cfg;
  cfg.write("ins", "decimation_3d_range", 255);
  mrpt::maps::COccupancyGridMap3D::TInsertionOptions opts;
  EXPECT_NO_THROW(opts.loadFromConfigFile(cfg, "ins"));
  EXPECT_EQ(opts.decimation_3d_range, 255u);
}

// The insertion options are saved with the map:
TEST(COccupancyGridMap3DTests, SerializationKeepsInsertionOptions)
{
  mrpt::maps::COccupancyGridMap3D src({0, 0, 0}, {1, 1, 1}, 0.25f);
  src.insertionOptions.raytraceEmptyCells = false;
  src.insertionOptions.decimation_3d_range = 4;

  mrpt::io::CMemoryStream buf;
  auto ar = mrpt::serialization::archiveFrom(buf);
  ar << src;
  buf.Seek(0);
  mrpt::maps::COccupancyGridMap3D dst;
  ar >> dst;
  EXPECT_FALSE(dst.insertionOptions.raytraceEmptyCells);
  EXPECT_EQ(dst.insertionOptions.decimation_3d_range, 4u);
}

// =========================================================================
//  Serialization: the cell size tag
// =========================================================================

namespace
{
struct GridMap3DSerializationAccess : public mrpt::maps::COccupancyGridMap3D
{
  using mrpt::maps::COccupancyGridMap3D::COccupancyGridMap3D;
  using mrpt::maps::COccupancyGridMap3D::serializeFrom;
  using mrpt::maps::COccupancyGridMap3D::serializeTo;
};
}  // namespace

// Cells are 8-bit, but older streams (version 0) may be tagged as 16 bits:
TEST(COccupancyGridMap3DTests, SerializationCellSizeTag)
{
  GridMap3DSerializationAccess src({0, 0, 0}, {1, 1, 1}, 0.25f);
  src.setCellFreeness(1, 2, 3, 0.1f);

  std::vector<uint8_t> data;
  {
    mrpt::io::CMemoryStream buf;
    auto ar = mrpt::serialization::archiveFrom(buf);
    src.serializeTo(ar);
    const auto* p = static_cast<const uint8_t*>(buf.getRawBufferData());
    data.assign(p, p + buf.getTotalBytesCount());
  }
  ASSERT_FALSE(data.empty());
  EXPECT_EQ(data[0], 8);

  const auto readWith = [&data](uint8_t tag, uint8_t version)
  {
    auto bytes = data;
    bytes[0] = tag;
    mrpt::io::CMemoryStream buf;
    buf.assignMemoryNotOwn(bytes.data(), bytes.size());
    auto ar = mrpt::serialization::archiveFrom(buf);
    GridMap3DSerializationAccess dst;
    dst.serializeFrom(ar, version);
    return dst.getCellFreeness(1, 2, 3);
  };

  const float expected = src.getCellFreeness(1, 2, 3);
  EXPECT_FLOAT_EQ(readWith(8, 1), expected);
  EXPECT_FLOAT_EQ(readWith(8, 0), expected);
  EXPECT_FLOAT_EQ(readWith(16, 0), expected);
  EXPECT_ANY_THROW(readWith(16, 1));
}
