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
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/maps/CVoxelMap.h>
#include <mrpt/maps/CVoxelMapRGB.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/stock_observations.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/viz/COctoMapVoxels.h>

#include <algorithm>
#include <atomic>
#include <limits>
#include <sstream>
#include <thread>
#include <vector>

using mrpt::maps::CVoxelMap;
using mrpt::maps::CVoxelMapRGB;

namespace
{
// See the note in CColouredOctoMap_unittest.cpp: CVoxelMapRGB's 3D-scan path
// unprojects a range image with the camera intrinsics (and takes colors from
// the intensity image); it only uses points3D_* if there is no range image.
mrpt::obs::CObservation3DRangeScan makeRangeImageScan()
{
  mrpt::obs::CObservation3DRangeScan o;
  o.hasRangeImage = true;
  o.range_is_depth = true;
  o.rangeUnits = 0.001f;
  o.cameraParams.ncols = 8;
  o.cameraParams.nrows = 8;
  o.cameraParams.setIntrinsicParamsFromValues(100, 100, 4, 4);
  o.rangeImage.setSize(8, 8);
  o.rangeImage.fill(2000);  // 2000 * rangeUnits = 2.0 m depth
  o.sensorPose = mrpt::poses::CPose3D::Identity();
  return o;
}

/** Runs the same function in several threads at once */
template <typename FUNCTION>
void runInSeveralThreads(const FUNCTION& f)
{
  constexpr int numThreads = 4;
  std::atomic_int numReady{0};
  std::vector<std::thread> threads;
  for (int i = 0; i < numThreads; i++)
  {
    threads.emplace_back(
        [&]()
        {
          numReady++;
          while (numReady < numThreads)
          {
            std::this_thread::yield();
          }
          f();
        });
  }
  for (auto& t : threads)
  {
    t.join();
  }
}
}  // namespace

// =========================================================================
//  CVoxelMap: basic construction and isEmpty
// =========================================================================

TEST(CVoxelMap, EmptyOnConstruction)
{
  CVoxelMap m(0.1);
  EXPECT_TRUE(m.isEmpty());
}

// =========================================================================
//  updateVoxel and getPointOccupancy
// =========================================================================

TEST(CVoxelMap, UpdateAndQueryOccupancy)
{
  CVoxelMap m(0.1);

  // Mark a voxel as occupied several times to push log-odds high
  for (int i = 0; i < 10; ++i) m.updateVoxel(0.0, 0.0, 0.0, /*occupied=*/true);

  EXPECT_FALSE(m.isEmpty());

  double prob = 0.0;
  bool found = m.getPointOccupancy(0.0, 0.0, 0.0, prob);
  EXPECT_TRUE(found);
  EXPECT_GT(prob, 0.5);  // must be classified as occupied
}

TEST(CVoxelMap, MarkFreeVoxel)
{
  CVoxelMap m(0.1);

  // Mark a voxel as free several times
  for (int i = 0; i < 10; ++i) m.updateVoxel(1.0, 1.0, 1.0, /*occupied=*/false);

  double prob = 0.0;
  bool found = m.getPointOccupancy(1.0, 1.0, 1.0, prob);
  EXPECT_TRUE(found);
  EXPECT_LT(prob, 0.5);  // must be classified as free
}

// A single observation of an unknown voxel must leave it at the probability of
// the sensor model: P(occupied | miss) = prob_miss, P(occupied | hit) = prob_hit.
TEST(CVoxelMap, SingleUpdateMatchesSensorModel)
{
  for (const double probMiss : {0.30, 0.45})
  {
    CVoxelMap m(0.1);
    m.insertionOptions.prob_miss = probMiss;
    m.updateVoxel(1.0, 1.0, 1.0, /*occupied=*/false);

    double prob = 0.0;
    ASSERT_TRUE(m.getPointOccupancy(1.0, 1.0, 1.0, prob));
    EXPECT_NEAR(prob, probMiss, 0.02) << "prob_miss=" << probMiss;
  }

  CVoxelMap m(0.1);
  m.insertionOptions.prob_hit = 0.65;
  m.updateVoxel(1.0, 1.0, 1.0, /*occupied=*/true);
  double prob = 0.0;
  ASSERT_TRUE(m.getPointOccupancy(1.0, 1.0, 1.0, prob));
  EXPECT_NEAR(prob, 0.65, 0.02);
}

// Same for voxels crossed by a ray: the lower prob_miss, the stronger the miss.
TEST(CVoxelMap, RayMissMatchesSensorModel)
{
  for (const double probMiss : {0.30, 0.45})
  {
    CVoxelMap m(0.1);
    m.insertionOptions.ray_trace_free_space = true;
    m.insertionOptions.prob_miss = probMiss;

    auto pc = mrpt::maps::CSimplePointsMap::Create();
    pc->insertPoint(1.05f, 0.05f, 0.05f);

    mrpt::obs::CObservationPointCloud obs;
    obs.pointcloud = pc;
    obs.sensorPose = mrpt::poses::CPose3D::Identity();
    ASSERT_TRUE(m.insertObservation(obs));

    double prob = 0.0;
    ASSERT_TRUE(m.getPointOccupancy(0.55, 0.05, 0.05, prob));
    EXPECT_NEAR(prob, probMiss, 0.02) << "prob_miss=" << probMiss;
  }
}

// A ray ending in the voxel of the sensor has no free voxels, but its end is
// still an obstacle.
TEST(CVoxelMap, RayEndingInTheSensorVoxelMarksItOccupied)
{
  CVoxelMap m(0.1);
  m.insertionOptions.ray_trace_free_space = true;

  auto pc = mrpt::maps::CSimplePointsMap::Create();
  pc->insertPoint(0.05f, 0.05f, 0.05f);

  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pc;
  obs.sensorPose = mrpt::poses::CPose3D::Identity();
  ASSERT_TRUE(m.insertObservation(obs));

  double prob = 0.0;
  ASSERT_TRUE(m.getPointOccupancy(0.05, 0.05, 0.05, prob));
  EXPECT_GT(prob, 0.5);
}

// Repeated observations must saturate at [clamp_min, clamp_max].
TEST(CVoxelMap, RepeatedUpdatesSaturateAtClamps)
{
  CVoxelMap m(0.1);
  m.insertionOptions.clamp_min = 0.20;
  m.insertionOptions.clamp_max = 0.80;

  for (int i = 0; i < 100; i++)
  {
    m.updateVoxel(1.0, 1.0, 1.0, /*occupied=*/false);
    m.updateVoxel(2.0, 2.0, 2.0, /*occupied=*/true);
  }

  double prob = 0.0;
  ASSERT_TRUE(m.getPointOccupancy(1.0, 1.0, 1.0, prob));
  EXPECT_NEAR(prob, 0.20, 0.02);
  ASSERT_TRUE(m.getPointOccupancy(2.0, 2.0, 2.0, prob));
  EXPECT_NEAR(prob, 0.80, 0.02);
}

TEST(CVoxelMap, QueryUnknownVoxel)
{
  CVoxelMap m(0.1);

  double prob = 0.0;
  bool found = m.getPointOccupancy(999.0, 999.0, 999.0, prob);
  EXPECT_FALSE(found);
}

// =========================================================================
//  getOccupiedVoxels
// =========================================================================

TEST(CVoxelMap, GetOccupiedVoxels)
{
  CVoxelMap m(0.1);
  m.insertionOptions.prob_hit = 0.9;
  m.insertionOptions.clamp_max = 0.99;

  // Insert three well-separated occupied voxels
  for (int i = 0; i < 15; ++i)
  {
    m.updateVoxel(0.0, 0.0, 0.0, true);
    m.updateVoxel(1.0, 0.0, 0.0, true);
    m.updateVoxel(0.0, 1.0, 0.0, true);
  }

  auto pts = m.getOccupiedVoxels();
  ASSERT_NE(pts, nullptr);
  EXPECT_EQ(pts->size(), 3u);
}

// =========================================================================
//  Queries do not interfere with updates, nor with other queries
// =========================================================================

TEST(CVoxelMap, UpdateNextToAnUnknownVoxelJustQueried)
{
  CVoxelMap m(0.1);

  double prob = 0.0;
  EXPECT_FALSE(m.getPointOccupancy(1.05, 1.05, 1.05, prob));

  m.updateVoxel(1.05, 1.05, 1.05, true);
  EXPECT_TRUE(m.getPointOccupancy(1.05, 1.05, 1.05, prob));
  EXPECT_GT(prob, 0.5);
}

TEST(CVoxelMap, OccupancyQueriesFromSeveralThreads)
{
  // Occupied and free voxels, in alternate blocks:
  constexpr int numBlocks = 50;
  constexpr double blockSize = 0.8;
  CVoxelMap m(0.1);
  for (int i = 0; i < numBlocks; i++)
  {
    m.updateVoxel(blockSize * i + 0.05, 0.05, 0.05, i % 2 == 0);
  }

  std::atomic_int numWrong{0};
  runInSeveralThreads(
      [&]()
      {
        for (int k = 0; k < 20000; k++)
        {
          const int i = k % numBlocks;
          double prob = 0.0;
          const bool found = m.getPointOccupancy(blockSize * i + 0.05, 0.05, 0.05, prob);
          if (!found || (prob > 0.5) != (i % 2 == 0))
          {
            numWrong++;
          }
        }
      });
  EXPECT_EQ(numWrong, 0);
}

// The point cloud and the bounding box are computed by the first query:
TEST(CVoxelMap, FirstOccupiedVoxelsFromSeveralThreads)
{
  constexpr int numVoxels = 2000;
  for (int round = 0; round < 50; round++)
  {
    CVoxelMap m(0.1);
    for (int i = 0; i < numVoxels; i++)
    {
      m.updateVoxel(0.1 * i + 0.05, 0.05, 0.05, true);
    }

    std::atomic_int numWrong{0};
    runInSeveralThreads(
        [&]()
        {
          const mrpt::maps::CSimplePointsMap::ConstPtr occupied =
              static_cast<const CVoxelMap&>(m).getOccupiedVoxels();
          const auto bb = m.boundingBox();
          if (occupied->size() != static_cast<size_t>(numVoxels) ||
              std::abs(bb.max.x - bb.min.x - 0.1f * (numVoxels - 1)) > 1e-2f)
          {
            numWrong++;
          }
        });
    ASSERT_EQ(numWrong, 0) << "round=" << round;
  }
}

// =========================================================================
//  The cached point cloud follows all the kinds of updates
// =========================================================================

TEST(CVoxelMap, UpdatesByCellCoordinatesChangeOccupiedVoxels)
{
  CVoxelMap m(0.1);
  m.updateVoxel(0.05, 0.05, 0.05, true);
  EXPECT_EQ(m.getOccupiedVoxels()->size(), 1U);

  const auto logoddHit = CVoxelMap::p2l(0.9f);
  const auto minLogodd = CVoxelMap::p2l(0.05f);
  m.updateCell_fast_occupied({5, 0, 0}, logoddHit, minLogodd);
  EXPECT_EQ(m.getOccupiedVoxels()->size(), 2U);

  const auto maxLogodd = CVoxelMap::p2l(0.95f);
  m.updateCell_fast_free({0, 0, 0}, logoddHit, maxLogodd);
  EXPECT_EQ(m.getOccupiedVoxels()->size(), 1U);
}

// =========================================================================
//  clear
// =========================================================================

TEST(CVoxelMap, UpdateAfterClear)
{
  CVoxelMap m(0.1);
  m.updateVoxel(0.05, 0.05, 0.05, true);
  m.clear();
  m.updateVoxel(0.05, 0.05, 0.05, false);

  EXPECT_FALSE(m.isEmpty());
  double prob = 0.0;
  EXPECT_TRUE(m.getPointOccupancy(0.05, 0.05, 0.05, prob));
  EXPECT_LT(prob, 0.5);
}

TEST(CVoxelMap, ClearKeepsTheParametersOfTheGrid)
{
  CVoxelMap m(0.2, 3, 2);
  m.updateVoxel(0.05, 0.05, 0.05, true);
  m.clear();
  EXPECT_EQ(m.grid().resolution, 0.2);
  EXPECT_EQ(m.grid().INNER_BITS, 3U);
  EXPECT_EQ(m.grid().LEAF_BITS, 2U);
}

TEST(CVoxelMap, Clear)
{
  CVoxelMap m(0.1);
  m.updateVoxel(0.0, 0.0, 0.0, true);
  EXPECT_FALSE(m.isEmpty());

  m.clear();
  EXPECT_TRUE(m.isEmpty());
}

// =========================================================================
//  Serialization round-trip
// =========================================================================

TEST(CVoxelMap, SerializeRoundTrip)
{
  CVoxelMap src(0.1);
  for (int i = 0; i < 5; ++i) src.updateVoxel(0.0, 0.0, 0.0, true);
  for (int i = 0; i < 5; ++i) src.updateVoxel(1.0, 0.0, 0.0, false);

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    ar << src;
  }
  buf.Seek(0);

  // CVoxelMap copy assignment is not implemented (Bonxai limitation).
  // Deserialize into a Ptr and access via pointer.
  CVoxelMap::Ptr dst;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    mrpt::serialization::CSerializable::Ptr obj;
    ar >> obj;
    ASSERT_NE(obj, nullptr);
    dst = std::dynamic_pointer_cast<CVoxelMap>(obj);
    ASSERT_NE(dst, nullptr);
  }

  EXPECT_FALSE(dst->isEmpty());
  double prob = 0;
  EXPECT_TRUE(dst->getPointOccupancy(0.0, 0.0, 0.0, prob));
  EXPECT_GT(prob, 0.5);
}

// =========================================================================
//  insertPointCloudAsEndPoints
// =========================================================================

TEST(CVoxelMap, InsertPointCloudAsEndPoints)
{
  CVoxelMap m(0.1);

  mrpt::math::TPoint3D sensorOrg{0, 0, 0};
  mrpt::maps::CSimplePointsMap pts;
  for (int i = 1; i <= 10; ++i) pts.insertPoint(float(i) * 0.5f, 0.0f, 0.0f);

  m.insertPointCloudAsEndPoints(pts, sensorOrg);
  EXPECT_FALSE(m.isEmpty());
}

// =========================================================================
//  CVoxelMapRGB: smoke tests
// =========================================================================

TEST(CVoxelMapRGB, EmptyOnConstruction)
{
  CVoxelMapRGB m(0.1);
  EXPECT_TRUE(m.isEmpty());
}

TEST(CVoxelMapRGB, UpdateAndClear)
{
  CVoxelMapRGB m(0.1);
  for (int i = 0; i < 5; ++i) m.updateVoxel(0.0, 0.0, 0.0, true);
  EXPECT_FALSE(m.isEmpty());
  m.clear();
  EXPECT_TRUE(m.isEmpty());
}

// =========================================================================
//  CVoxelMap: internal_insertObservation() via generic / point-cloud
//  observations, insertPointCloudAsRays, remove_voxels_farther_than,
//  internal_computeObservationLikelihood
// =========================================================================

TEST(CVoxelMap, InsertGeneric2DScanObservation)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CVoxelMap m(0.1);
  EXPECT_TRUE(m.insertObservation(scan1));
  EXPECT_FALSE(m.isEmpty());
}

TEST(CVoxelMap, InsertUnhandledObservationTypeReturnsFalse)
{
  CVoxelMap m(0.1);
  mrpt::obs::CObservation3DRangeScan noPoints;
  noPoints.hasPoints3D = false;
  noPoints.hasRangeImage = false;
  EXPECT_FALSE(m.insertObservation(noPoints));
  EXPECT_TRUE(m.isEmpty());
}

TEST(CVoxelMap, InsertObservationPointCloudAsRays)
{
  CVoxelMap m(0.1);
  m.insertionOptions.ray_trace_free_space = true;

  auto pc = mrpt::maps::CSimplePointsMap::Create();
  for (int i = 1; i <= 5; ++i) pc->insertPoint(float(i) * 0.5f, 0.0f, 0.0f);

  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pc;
  obs.sensorPose = mrpt::poses::CPose3D::Identity();

  EXPECT_TRUE(m.insertObservation(obs));
  EXPECT_FALSE(m.isEmpty());
}

TEST(CVoxelMap, InsertObservationPointCloudEmptyReturnsFalse)
{
  CVoxelMap m(0.1);
  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = mrpt::maps::CSimplePointsMap::Create();  // empty
  EXPECT_FALSE(m.insertObservation(obs));
}

TEST(CVoxelMap, RemoveVoxelsFartherThan)
{
  CVoxelMap m(0.1);
  m.insertionOptions.remove_voxels_farther_than = 0.5;

  // Insert a nearby and a far voxel:
  m.updateVoxel(0.0, 0.0, 0.0, true);
  m.updateVoxel(5.0, 0.0, 0.0, true);

  auto pc = mrpt::maps::CSimplePointsMap::Create();
  pc->insertPoint(0.05f, 0.0f, 0.0f);  // Close to the sensor origin.

  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pc;
  obs.sensorPose = mrpt::poses::CPose3D::Identity();

  // Triggers the "remove voxels farther than" pruning pass before insertion:
  EXPECT_TRUE(m.insertObservation(obs));
}

TEST(CVoxelMap, ComputeObservationLikelihoodFinite)
{
  CVoxelMap m(0.1);
  for (int i = 0; i < 5; ++i) m.updateVoxel(0.0, 0.0, 0.0, true);

  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  const double lik = m.computeObservationLikelihood(scan1, mrpt::poses::CPose3D::Identity());
  EXPECT_TRUE(std::isfinite(lik));
}

TEST(CVoxelMap, ComputeObservationLikelihoodEmptyPointsReturnsZero)
{
  CVoxelMap m(0.1);
  mrpt::obs::CObservation3DRangeScan noPoints;
  noPoints.hasPoints3D = false;
  noPoints.hasRangeImage = false;
  EXPECT_NEAR(
      m.computeObservationLikelihood(noPoints, mrpt::poses::CPose3D::Identity()), 0.0, 1e-9);
}

TEST(CVoxelMap, MapDefinitionLoadAndCreate)
{
  const mrpt::config::CConfigFileMemory cfg(R""""(
[map_voxel_00_creationOpts]
resolution=0.2

[map_voxel_00_insertOpts]
max_range=10.0
ray_trace_free_space=true
)"""");

  CVoxelMap::TMapDefinition def;
  def.loadFromConfigFile(cfg, "map_voxel_00");
  EXPECT_NEAR(def.resolution, 0.2, 1e-6);

  std::stringstream ss;
  def.dumpToTextStream(ss);
  EXPECT_FALSE(ss.str().empty());

  auto map = CVoxelMap::CreateFromMapDefinition(def);
  ASSERT_NE(map, nullptr);
  EXPECT_NEAR(map->insertionOptions.max_range, 10.0, 1e-6);
  EXPECT_TRUE(map->insertionOptions.ray_trace_free_space);
}

// =========================================================================
//  TVoxelMap_InsertionOptions / TVoxelMap_LikelihoodOptions /
//  TVoxelMap_RenderingOptions: load/save/serialize round-trips
// =========================================================================

TEST(CVoxelMap, InsertionOptionsConfigFileRoundTrip)
{
  mrpt::maps::TVoxelMap_InsertionOptions opts;
  opts.max_range = 12.5;
  opts.prob_hit = 0.8;
  opts.decimation = 3;
  opts.remove_voxels_farther_than = 5.0;

  mrpt::config::CConfigFileMemory cfg;
  opts.saveToConfigFile(cfg, "ins");

  mrpt::maps::TVoxelMap_InsertionOptions loaded;
  loaded.loadFromConfigFile(cfg, "ins");
  EXPECT_NEAR(loaded.max_range, 12.5, 1e-6);
  EXPECT_NEAR(loaded.prob_hit, 0.8, 1e-6);
  EXPECT_EQ(loaded.decimation, 3u);
  EXPECT_NEAR(loaded.remove_voxels_farther_than, 5.0, 1e-6);
}

TEST(CVoxelMap, InsertionOptionsSerializeRoundTrip)
{
  mrpt::maps::TVoxelMap_InsertionOptions opts;
  opts.max_range = 7.5;
  opts.remove_voxels_farther_than = 3.0;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    opts.writeToStream(ar);
  }
  buf.Seek(0);

  mrpt::maps::TVoxelMap_InsertionOptions dst;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    dst.readFromStream(ar);
  }
  EXPECT_NEAR(dst.max_range, 7.5, 1e-6);
  EXPECT_NEAR(dst.remove_voxels_farther_than, 3.0, 1e-6);
}

TEST(CVoxelMap, RenderingOptionsSerializeRoundTrip)
{
  mrpt::maps::TVoxelMap_RenderingOptions opts;
  opts.generateOccupiedVoxels = false;
  opts.occupiedThreshold = 0.7f;

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    opts.writeToStream(ar);
  }
  buf.Seek(0);

  mrpt::maps::TVoxelMap_RenderingOptions dst;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    dst.readFromStream(ar);
  }
  EXPECT_FALSE(dst.generateOccupiedVoxels);
  EXPECT_NEAR(dst.occupiedThreshold, 0.7f, 1e-3f);
}

TEST(CVoxelMap, LikelihoodOptionsConfigFileAndSerializeRoundTrip)
{
  mrpt::maps::TVoxelMap_LikelihoodOptions opts;
  opts.decimate_up_to = 42;
  opts.occupiedThreshold = 0.65;

  mrpt::config::CConfigFileMemory cfg;
  opts.saveToConfigFile(cfg, "lik");

  mrpt::maps::TVoxelMap_LikelihoodOptions loaded;
  loaded.loadFromConfigFile(cfg, "lik");
  EXPECT_EQ(loaded.decimate_up_to, 42);
  EXPECT_NEAR(loaded.occupiedThreshold, 0.65, 1e-6);

  mrpt::io::CMemoryStream buf;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    opts.writeToStream(ar);
  }
  buf.Seek(0);
  mrpt::maps::TVoxelMap_LikelihoodOptions dst;
  {
    auto ar = mrpt::serialization::archiveFrom(buf);
    dst.readFromStream(ar);
  }
  EXPECT_EQ(dst.decimate_up_to, 42);
  EXPECT_NEAR(dst.occupiedThreshold, 0.65, 1e-6);
}

// =========================================================================
//  CVoxelMapRGB: 3D-scan-with-color path, generic path, likelihood,
//  TMapDefinition
// =========================================================================

TEST(CVoxelMapRGB, Insert3DScanWithColour)
{
  CVoxelMapRGB m(0.1);
  EXPECT_TRUE(m.insertObservation(makeRangeImageScan()));
  EXPECT_FALSE(m.isEmpty());
}

TEST(CVoxelMapRGB, Insert3DScanColorsFromIntensityImage)
{
  auto obs = makeRangeImageScan();
  obs.cameraParamsIntensity = obs.cameraParams;
  const mrpt::img::TColor color(10, 20, 30);
  obs.hasIntensityImage = true;
  obs.intensityImage = mrpt::img::CImage(8, 8, mrpt::img::CH_RGB);
  obs.intensityImage.filledRectangle({0, 0}, {7, 7}, color);

  CVoxelMapRGB m(0.1);
  ASSERT_TRUE(m.insertObservation(obs));

  mrpt::viz::COctoMapVoxels gl;
  gl.setVisualizationMode(mrpt::viz::COctoMapVoxels::COLOR_FROM_RGB_DATA);
  m.getAsOctoMapVoxels(gl);
  const size_t n = gl.getVoxelCount(mrpt::viz::VOXEL_SET_OCCUPIED);
  ASSERT_GT(n, 0U);
  for (size_t i = 0; i < n; i++)
  {
    const auto& c = gl.getVoxel(mrpt::viz::VOXEL_SET_OCCUPIED, i).color;
    EXPECT_EQ(c.R, color.R) << "voxel " << i;
    EXPECT_EQ(c.G, color.G) << "voxel " << i;
    EXPECT_EQ(c.B, color.B) << "voxel " << i;
  }
}

// The color of each voxel is the average of all its observations: it must not
// drift when the same color is observed many times.
TEST(CVoxelMapRGB, Insert3DScanColorAverageDoesNotDrift)
{
  auto obs = makeRangeImageScan();
  obs.cameraParamsIntensity = obs.cameraParams;
  const mrpt::img::TColor color(10, 20, 30);
  obs.hasIntensityImage = true;
  obs.intensityImage = mrpt::img::CImage(8, 8, mrpt::img::CH_RGB);
  obs.intensityImage.filledRectangle({0, 0}, {7, 7}, color);

  CVoxelMapRGB m(0.1);
  for (int k = 0; k < 50; k++)
  {
    ASSERT_TRUE(m.insertObservation(obs));
  }

  mrpt::viz::COctoMapVoxels gl;
  gl.setVisualizationMode(mrpt::viz::COctoMapVoxels::COLOR_FROM_RGB_DATA);
  m.getAsOctoMapVoxels(gl);
  const size_t n = gl.getVoxelCount(mrpt::viz::VOXEL_SET_OCCUPIED);
  ASSERT_GT(n, 0U);
  for (size_t i = 0; i < n; i++)
  {
    const auto& c = gl.getVoxel(mrpt::viz::VOXEL_SET_OCCUPIED, i).color;
    EXPECT_EQ(c.R, color.R) << "voxel " << i;
    EXPECT_EQ(c.G, color.G) << "voxel " << i;
    EXPECT_EQ(c.B, color.B) << "voxel " << i;
  }
}

TEST(CVoxelMapRGB, Insert3DScanWithPointsOnly)
{
  mrpt::obs::CObservation3DRangeScan obs;
  obs.sensorPose = mrpt::poses::CPose3D(0, 0, 1.0, 0, 0, 0);
  obs.hasPoints3D = true;
  obs.points3D_x = {1.0f, 2.0f, 0.0f};  // the last one is invalid: (0,0,0)
  obs.points3D_y = {0.0f, 0.0f, 0.0f};
  obs.points3D_z = {0.0f, 0.0f, 0.0f};
  obs.points3D_idxs_x = {0, 1, 2};
  obs.points3D_idxs_y = {0, 0, 0};

  CVoxelMapRGB m(0.1);
  // Only the end points (the rays are aligned: the second one would free the
  // first end point):
  m.insertionOptions.ray_trace_free_space = false;
  const mrpt::poses::CPose3D robotPose(10.0, 0, 0, 0, 0, 0);
  ASSERT_TRUE(m.insertObservation(obs, robotPose));

  // Voxel centers near the points in the world frame:
  const auto occ = m.getOccupiedVoxels();
  ASSERT_EQ(occ->size(), 2U);
  for (const double x : {11.0, 12.0})
  {
    double minDist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < occ->size(); i++)
    {
      mrpt::math::TPoint3D p;
      occ->getPoint(i, p);
      minDist = std::min(minDist, (p - mrpt::math::TPoint3D(x, 0, 1.0)).norm());
    }
    EXPECT_LT(minDist, 0.2) << "x=" << x;
  }
}

// 3D scans, with or without colors, follow ray_trace_free_space as other observations:
TEST(CVoxelMapRGB, Insert3DScanRayTracesFreeSpace)
{
  mrpt::obs::CObservation3DRangeScan pointsOnly;
  pointsOnly.hasPoints3D = true;
  pointsOnly.points3D_x = {2.0f};
  pointsOnly.points3D_y = {0.0f};
  pointsOnly.points3D_z = {0.0f};
  pointsOnly.points3D_idxs_x = {0};
  pointsOnly.points3D_idxs_y = {0};

  auto colored = makeRangeImageScan();  // depth: 2.0 m
  colored.cameraParamsIntensity = colored.cameraParams;
  colored.hasIntensityImage = true;
  colored.intensityImage = mrpt::img::CImage(8, 8, mrpt::img::CH_RGB);
  colored.intensityImage.filledRectangle({0, 0}, {7, 7}, mrpt::img::TColor(10, 20, 30));

  for (const auto* obs : {&pointsOnly, &colored})
  {
    const bool isColored = obs == &colored;
    for (const bool rayTrace : {true, false})
    {
      CVoxelMapRGB m(0.1);
      m.insertionOptions.ray_trace_free_space = rayTrace;
      ASSERT_TRUE(m.insertObservation(*obs));

      // The ray end voxel (+X is forward in the colored scan too):
      double prob = 0;
      ASSERT_TRUE(m.getPointOccupancy(2.05, 0.0, 0.0, prob)) << "colored=" << isColored;
      EXPECT_GT(prob, 0.5);

      // A voxel halfway:
      if (rayTrace)
      {
        ASSERT_TRUE(m.getPointOccupancy(1.05, 0.0, 0.0, prob)) << "colored=" << isColored;
        EXPECT_LT(prob, 0.5);
      }
      else
      {
        EXPECT_FALSE(m.getPointOccupancy(1.05, 0.0, 0.0, prob)) << "colored=" << isColored;
      }
    }
  }
}

TEST(CVoxelMapRGB, InsertGeneric2DScanObservation)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CVoxelMapRGB m(0.1);
  EXPECT_TRUE(m.insertObservation(scan1));
  EXPECT_FALSE(m.isEmpty());
}

TEST(CVoxelMapRGB, ComputeObservationLikelihoodFinite)
{
  CVoxelMapRGB m(0.1);
  for (int i = 0; i < 5; ++i) m.updateVoxel(0.0, 0.0, 0.0, true);

  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  const double lik = m.computeObservationLikelihood(scan1, mrpt::poses::CPose3D::Identity());
  EXPECT_TRUE(std::isfinite(lik));
}

TEST(CVoxelMapRGB, MapDefinitionLoadAndCreate)
{
  const mrpt::config::CConfigFileMemory cfg(R""""(
[map_voxelrgb_00_creationOpts]
resolution=0.15

[map_voxelrgb_00_insertOpts]
prob_hit=0.85
)"""");

  CVoxelMapRGB::TMapDefinition def;
  def.loadFromConfigFile(cfg, "map_voxelrgb_00");
  EXPECT_NEAR(def.resolution, 0.15, 1e-6);

  std::stringstream ss;
  def.dumpToTextStream(ss);
  EXPECT_FALSE(ss.str().empty());

  auto map = CVoxelMapRGB::CreateFromMapDefinition(def);
  ASSERT_NE(map, nullptr);
  EXPECT_NEAR(map->insertionOptions.prob_hit, 0.85, 1e-6);
}

// =========================================================================
//  CVoxelMapRGB: serialization round-trip, remove_voxels_farther_than,
//  ray_trace_free_space toggle, empty 3D scan, TMapDefinition dump
// =========================================================================

TEST(CVoxelMapRGB, SerializeRoundTrip)
{
  CVoxelMapRGB src(0.1);
  ASSERT_TRUE(src.insertObservation(makeRangeImageScan()));
  ASSERT_FALSE(src.isEmpty());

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
  auto* dst = dynamic_cast<CVoxelMapRGB*>(obj.get());
  ASSERT_NE(dst, nullptr);
  EXPECT_FALSE(dst->isEmpty());

  // Compare occupancy at a known occupied voxel (whichever one was reported
  // by the source map, so the test does not depend on the exact projection
  // geometry of the range image):
  auto occSrc = src.getOccupiedVoxels();
  ASSERT_GT(occSrc->size(), 0u);
  EXPECT_EQ(occSrc->size(), dst->getOccupiedVoxels()->size());

  const auto& xs = occSrc->getPointsBufferRef_x();
  const auto& ys = occSrc->getPointsBufferRef_y();
  const auto& zs = occSrc->getPointsBufferRef_z();

  double probSrc = 0;
  double probDst = 0;
  ASSERT_TRUE(src.getPointOccupancy(xs[0], ys[0], zs[0], probSrc));
  ASSERT_TRUE(dst->getPointOccupancy(xs[0], ys[0], zs[0], probDst));
  EXPECT_NEAR(probSrc, probDst, 1e-6);

  // Compare per-voxel colour data round-tripped through the RGB-from-data
  // rendering path (CVoxelMapRGB has no direct public colour getter):
  mrpt::viz::COctoMapVoxels voxelsSrc;
  mrpt::viz::COctoMapVoxels voxelsDst;
  voxelsSrc.setVisualizationMode(mrpt::viz::COctoMapVoxels::COLOR_FROM_RGB_DATA);
  voxelsDst.setVisualizationMode(mrpt::viz::COctoMapVoxels::COLOR_FROM_RGB_DATA);
  src.getAsOctoMapVoxels(voxelsSrc);
  dst->getAsOctoMapVoxels(voxelsDst);

  ASSERT_GT(voxelsSrc.getVoxelCount(0), 0u);
  ASSERT_EQ(voxelsSrc.getVoxelCount(0), voxelsDst.getVoxelCount(0));
  const auto& vSrc = voxelsSrc.getVoxel(0, 0);
  const auto& vDst = voxelsDst.getVoxel(0, 0);
  EXPECT_EQ(vSrc.color.R, vDst.color.R);
  EXPECT_EQ(vSrc.color.G, vDst.color.G);
  EXPECT_EQ(vSrc.color.B, vDst.color.B);
}

TEST(CVoxelMapRGB, RemoveVoxelsFartherThanResetsFarVoxels)
{
  CVoxelMapRGB m(0.1);
  m.insertionOptions.remove_voxels_farther_than = 0.5;

  // Occupy a voxel that will end up far from the next sensor position:
  m.updateVoxel(5.0, 0.0, 0.0, true);

  double probBefore = 0;
  ASSERT_TRUE(m.getPointOccupancy(5.0, 0.0, 0.0, probBefore));
  EXPECT_GT(probBefore, 0.5);

  // Insert a generic observation from a sensor placed far from that voxel:
  // this exercises the "remove_voxels_farther_than" pruning pass, which
  // resets the occupancy of far voxels back to log-odds zero (i.e. an
  // "unseen" 0.5 probability), rather than erasing them from the grid.
  auto pc = mrpt::maps::CSimplePointsMap::Create();
  pc->insertPoint(0.05f, 0.0f, 0.0f);

  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = pc;
  obs.sensorPose = mrpt::poses::CPose3D::Identity();

  EXPECT_TRUE(m.insertObservation(obs));

  double probAfter = 0;
  ASSERT_TRUE(m.getPointOccupancy(5.0, 0.0, 0.0, probAfter));
  EXPECT_NEAR(probAfter, 0.5, 1e-3);
}

// Also if the observation has no points, the cached point cloud must follow the removed voxels:
TEST(CVoxelMapRGB, RemoveVoxelsFartherThanWithoutNewPoints)
{
  CVoxelMapRGB m(0.1);
  m.insertionOptions.remove_voxels_farther_than = 0.5;
  m.updateVoxel(5.0, 0.0, 0.0, true);
  EXPECT_EQ(m.getOccupiedVoxels()->size(), 1U);

  mrpt::obs::CObservation3DRangeScan noPoints;
  noPoints.hasPoints3D = false;
  noPoints.hasRangeImage = false;
  EXPECT_FALSE(m.insertObservation(noPoints));
  EXPECT_EQ(m.getOccupiedVoxels()->size(), 0U);
}

TEST(CVoxelMapRGB, InsertGenericObservationAsEndPoints)
{
  // The existing "InsertGeneric2DScanObservation" test uses the default
  // ray_trace_free_space=true (insertPointCloudAsRays); this one covers the
  // complementary insertPointCloudAsEndPoints branch.
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CVoxelMapRGB m(0.1);
  m.insertionOptions.ray_trace_free_space = false;
  EXPECT_TRUE(m.insertObservation(scan1));
  EXPECT_FALSE(m.isEmpty());
}

TEST(CVoxelMapRGB, Insert3DScanNoPointsReturnsFalse)
{
  CVoxelMapRGB m(0.1);
  mrpt::obs::CObservation3DRangeScan noPoints;
  noPoints.hasPoints3D = false;
  noPoints.hasRangeImage = false;
  EXPECT_FALSE(m.insertObservation(noPoints));
  EXPECT_TRUE(m.isEmpty());
}

TEST(CVoxelMapRGB, DumpToTextStreamMapSpecificContainsResolution)
{
  const mrpt::config::CConfigFileMemory cfg(R""""(
[map_voxelrgb_01_creationOpts]
resolution=0.25
)"""");

  CVoxelMapRGB::TMapDefinition def;
  def.loadFromConfigFile(cfg, "map_voxelrgb_01");

  std::ostringstream ss;
  def.dumpToTextStream(ss);
  EXPECT_NE(ss.str().find("resolution"), std::string::npos);
}
