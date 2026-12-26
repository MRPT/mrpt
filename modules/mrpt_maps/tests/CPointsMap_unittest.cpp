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
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/io/detect_compression.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/KDTreeCapable.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationVelodyneScan.h>
#include <mrpt/obs/stock_observations.h>
#include <mrpt/poses/CPoint2D.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/poses/CPose3D.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <process.h>  // _getpid()
#else
#include <unistd.h>  // getpid()
#endif

using namespace mrpt;
using namespace mrpt::maps;
using namespace mrpt::obs;
using namespace mrpt::poses;
using namespace mrpt::math;
using namespace std;

namespace
{
constexpr size_t demo9_N = 9;
constexpr std::array<float, demo9_N> demo9_xs{0, 0, 0, 1, 1, 1, 2, 2, 2};
constexpr std::array<float, demo9_N> demo9_ys{0, 1, 2, 0, 1, 2, 0, 1, 2};
constexpr std::array<float, demo9_N> demo9_zs{0, 1, 2, 0, 1, 2, 0, 1, 2};

template <class MAP>
[[nodiscard]] MAP load_demo_9pts_map()
{
  MAP pts;
  for (size_t i = 0; i < demo9_N; i++)
  {
    pts.insertPoint(demo9_xs[i], demo9_ys[i], demo9_zs[i]);
  }
  return pts;
}

template <class MAP>
void do_test_insertPoints()
{
  // test 1: Insert and check expected values:
  {
    const MAP pts = load_demo_9pts_map<MAP>();

    EXPECT_EQ(pts.size(), demo9_N);

    for (size_t i = 0; i < demo9_N; i++)
    {
      auto [x, y, z] = [&]()
      {
        mrpt::math::TPoint3Df pt;
        pts.getPoint(i, pt.x, pt.y, pt.z);
        return std::tuple{pt.x, pt.y, pt.z};
      }();
      EXPECT_EQ(x, demo9_xs[i]);
      EXPECT_EQ(y, demo9_ys[i]);
      EXPECT_EQ(z, demo9_zs[i]);
    }
  }

  // test 2: Copy between maps
  {
    const MAP pts1 = load_demo_9pts_map<MAP>();

    const MAP pts2 = pts1;  // NOLINT
    const MAP pts3 = pts1;  // NOLINT

    EXPECT_EQ(pts1.size(), pts2.size());
    EXPECT_EQ(pts2.size(), pts3.size());
    for (size_t i = 0; i < demo9_N; i++)
    {
      float x2, y2, z2;  // NOLINT
      float x3, y3, z3;  // NOLINT
      pts2.getPoint(i, x2, y2, z2);
      pts3.getPoint(i, x3, y3, z3);
      EXPECT_EQ(x2, x3);
      EXPECT_EQ(y2, y3);
      EXPECT_EQ(z2, z3);
    }
  }

  // test 3: Insert a map into another
  {
    const MAP pts1 = load_demo_9pts_map<MAP>();

    EXPECT_EQ(pts1.size(), demo9_N);

    MAP pts;

    // Insert with += syntax;
    pts += pts1;

    // Insert via method:
    pts.insertAnotherMap(&pts1, {}, false /* filter out */);

    for (size_t i = 0; i < 2 * demo9_N; i++)
    {
      float x, y, z;  // NOLINT
      pts.getPoint(i, x, y, z);
      EXPECT_EQ(x, demo9_xs[i % demo9_N]);
      EXPECT_EQ(y, demo9_ys[i % demo9_N]);
      EXPECT_EQ(z, demo9_zs[i % demo9_N]);
    }
    EXPECT_EQ(pts.size(), 2 * demo9_N);
  }

  // test 4: Insert a map into another with (0,0,0) filter:
  {
    const MAP pts1 = load_demo_9pts_map<MAP>();

    EXPECT_EQ(pts1.size(), demo9_N);

    MAP pts;
    pts.insertAnotherMap(&pts1, {}, true /* filter out */);

    EXPECT_EQ(pts.size(), demo9_N - 1);
  }
}

template <class MAP>
void do_test_clipOutOfRangeInZ()
{
  const MAP pts0 = load_demo_9pts_map<MAP>();

  // Clip: z=[-10,-1] -> 0 pts
  {
    MAP pts;
    pts0.clipOutOfRangeInZ(-10, -1, pts);
    EXPECT_EQ(pts.size(), 0u);
  }

  // Clip: z=[-10,10] -> 9 pts
  {
    MAP pts;
    pts0.clipOutOfRangeInZ(-10, 10, pts);
    EXPECT_EQ(pts.size(), 9u);
  }

  // Clip: z=[0.5,1.5] -> 3 pts
  {
    MAP pts;
    pts0.clipOutOfRangeInZ(0.5, 1.5, pts);
    EXPECT_EQ(pts.size(), 3u);
  }
}

template <class MAP>
void do_test_clipOutOfRange()
{
  const MAP pts0 = load_demo_9pts_map<MAP>();

  // Clip:
  {
    TPoint2D pivot(0, 0);
    const float radius = 0.5;

    MAP pts;
    pts0.clipOutOfRange(pivot, radius, pts);
    EXPECT_EQ(pts.size(), 1u);
  }

  // Clip:
  {
    TPoint2D pivot(-10, -10);
    const float radius = 1;

    MAP pts;
    pts0.clipOutOfRange(pivot, radius, pts);
    EXPECT_EQ(pts.size(), 0u);
  }

  // Clip:
  {
    TPoint2D pivot(0, 0);
    const float radius = 1.1f;

    MAP pts;
    pts0.clipOutOfRange(pivot, radius, pts);
    EXPECT_EQ(pts.size(), 3u);
  }
}

template <class MAP>
void do_tests_loadSaveStreams()
{
  const MAP pts0 = load_demo_9pts_map<MAP>();

  EXPECT_EQ(pts0.size(), 9u);

  auto lmb1 = [&]() -> std::string
  {
    std::stringstream ss;
    bool ret = pts0.save3D_to_text_stream(ss);
    EXPECT_TRUE(ret);
    return ss.str();
  };

  // Correct format:
  {
    MAP pts1;
    std::stringstream ss;
    ss.str(lmb1());
    bool ret = pts1.load3D_from_text_stream(ss);
    EXPECT_TRUE(ret);
    EXPECT_EQ(pts0.size(), pts1.size());
  }
  {
    MAP pts1;
    std::stringstream ss;
    ss.str("0 1\n1 2\n 3 4\n");
    bool ret = pts1.load2D_from_text_stream(ss);
    EXPECT_TRUE(ret);
    EXPECT_EQ(pts1.size(), 3u);
  }
  // Incorrect format:
  {
    MAP pts1;
    std::stringstream ss;
    ss.str("0 1\n1 2\n 3 4\n");
    std::string errMsg;
    bool ret = pts1.load3D_from_text_stream(ss, errMsg);
    EXPECT_FALSE(ret);
    EXPECT_EQ(pts1.size(), 0u);
  }
  {
    MAP pts1;
    std::stringstream ss;
    ss.str("0 1 3\n1 2 3 4\n3 4\n");
    std::string errMsg;
    bool ret = pts1.load3D_from_text_stream(ss, errMsg);
    EXPECT_FALSE(ret);
  }
  {
    MAP pts1;
    std::stringstream ss;
    ss.str("0 1\n1 2 3 4\n3 4\n");
    std::string errMsg;
    bool ret = pts1.load3D_from_text_stream(ss, errMsg);
    EXPECT_FALSE(ret);
  }
}

}  // namespace

namespace
{
/// Portable current-process id, used to build unique temp file names.
long currentProcessId()
{
#ifdef _WIN32
  return static_cast<long>(_getpid());
#else
  return static_cast<long>(getpid());
#endif
}

/// Builds a unique path in the system temp directory for round-trip file tests.
std::string makeTempFilePath(const std::string& suffix)
{
  static std::atomic<int> counter{0};
  const auto dir = std::filesystem::temp_directory_path();
  const std::string fname = "mrpt_CPointsMap_unittest_" + std::to_string(currentProcessId()) + "_" +
                            std::to_string(counter++) + suffix;
  return (dir / fname).string();
}
}  // namespace

TEST(CSimplePointsMapTests, insertPoints) { do_test_insertPoints<CSimplePointsMap>(); }

TEST(CSimplePointsMapTests, clipOutOfRangeInZ) { do_test_clipOutOfRangeInZ<CSimplePointsMap>(); }

TEST(CSimplePointsMapTests, clipOutOfRange) { do_test_clipOutOfRange<CSimplePointsMap>(); }

TEST(CSimplePointsMapTests, loadSaveStreams) { do_tests_loadSaveStreams<CSimplePointsMap>(); }

// ----------------------------------------------------------------------
// Tests for CGenericPointsMap custom field capabilities
// ----------------------------------------------------------------------

TEST(CGenericPointsMap, CustomFieldsLifecycle)
{
  CGenericPointsMap pts;

  // 1. Registration
  EXPECT_TRUE(pts.registerField_float("pressure"));
  EXPECT_TRUE(pts.registerField_double("timestamp"));
  EXPECT_TRUE(pts.registerField_uint16("class_id"));

  // Ensure duplicate registration returns true (idempotent) or handles gracefully,
  // but strict check: hasPointField should be true.
  EXPECT_TRUE(pts.hasPointField("pressure"));
  EXPECT_TRUE(pts.hasPointField("timestamp"));
  EXPECT_TRUE(pts.hasPointField("class_id"));
  EXPECT_FALSE(pts.hasPointField("non_existent"));

  // Check field name listings
  {
    const auto f_names = pts.getPointFieldNames_float();
    const auto d_names = pts.getPointFieldNames_double();
    const auto u_names = pts.getPointFieldNames_uint16();

    // Note: "x", "y", "z" are always in float names
    EXPECT_NE(std::find(f_names.begin(), f_names.end(), "pressure"), f_names.end());
    EXPECT_NE(std::find(d_names.begin(), d_names.end(), "timestamp"), d_names.end());
    EXPECT_NE(std::find(u_names.begin(), u_names.end(), "class_id"), u_names.end());
  }

  // 2. Insertion (Synchronized)
  const size_t N = 5;
  for (size_t i = 0; i < N; i++)
  {
    // Standard XYZ insert
    pts.insertPointFast(static_cast<float>(i), 0.0f, 0.0f);

    // Custom fields insert (Must match size of XYZ)
    pts.insertPointField_float("pressure", static_cast<float>(i) * 10);
    pts.insertPointField_double("timestamp", static_cast<double>(i) * 1000.0);
    pts.insertPointField_uint16("class_id", static_cast<uint16_t>(i + 1));
  }

  EXPECT_EQ(pts.size(), N);

  // 3. Random Access (Getters)
  for (size_t i = 0; i < N; i++)
  {
    EXPECT_FLOAT_EQ(pts.getPointField_float(i, "pressure"), static_cast<float>(i * 10));
    EXPECT_DOUBLE_EQ(pts.getPointField_double(i, "timestamp"), static_cast<double>(i) * 1000.0);
    EXPECT_EQ(pts.getPointField_uint16(i, "class_id"), static_cast<uint16_t>(i + 1));
  }

  // 4. Random Access (Setters)
  pts.setPointField_float(0, "pressure", 99.9f);
  pts.setPointField_double(0, "timestamp", 888.88);
  pts.setPointField_uint16(0, "class_id", 55);

  EXPECT_FLOAT_EQ(pts.getPointField_float(0, "pressure"), 99.9f);
  EXPECT_DOUBLE_EQ(pts.getPointField_double(0, "timestamp"), 888.88);
  EXPECT_EQ(pts.getPointField_uint16(0, "class_id"), 55);

  // 5. Resize behavior
  // Resizing should resize auxiliary fields and initialize new elements to 0
  pts.resize(N + 2);
  EXPECT_EQ(pts.size(), N + 2);
  // Check old value preserved
  EXPECT_EQ(pts.getPointField_uint16(0, "class_id"), 55);
  // Check new value is zero-initialized
  EXPECT_EQ(pts.getPointField_float(N, "pressure"), 0.0f);
  EXPECT_EQ(pts.getPointField_uint16(N + 1, "class_id"), 0);

  // 6. Unregistration
  EXPECT_TRUE(pts.unregisterField("pressure"));
  EXPECT_FALSE(pts.hasPointField("pressure"));
  // Trying to access a removed field: Returns 0 if field does not exist
  EXPECT_EQ(pts.getPointField_float(0, "pressure"), 0.0f);
}

TEST(CGenericPointsMap, DeepCopy)
{
  CGenericPointsMap pts1;
  pts1.registerField_float("intensity");

  pts1.insertPointFast(1, 1, 1);
  pts1.insertPointField_float("intensity", 0.5f);

  pts1.insertPointFast(2, 2, 2);
  pts1.insertPointField_float("intensity", 1.0f);

  // Copy Constructor
  const CGenericPointsMap pts2 = pts1;

  EXPECT_EQ(pts1.size(), pts2.size());
  EXPECT_TRUE(pts2.hasPointField("intensity"));
  EXPECT_FLOAT_EQ(pts2.getPointField_float(1, "intensity"), 1.0f);

  // Modify original, ensure copy is independent
  pts1.setPointField_float(1, "intensity", 0.0f);
  EXPECT_FLOAT_EQ(pts1.getPointField_float(1, "intensity"), 0.0f);
  EXPECT_FLOAT_EQ(pts2.getPointField_float(1, "intensity"), 1.0f);
}

TEST(CGenericPointsMap, DirectVectorAccess)
{
  CGenericPointsMap pts;
  pts.registerField_float("temperature");

  pts.resize(10);

  // Access via reference
  auto* vec = pts.getPointsBufferRef_float_field("temperature");
  ASSERT_TRUE(vec != nullptr);
  ASSERT_EQ(vec->size(), 10u);

  // Modify vector directly
  (*vec)[5] = 37.5f;

  // Read back via API
  EXPECT_FLOAT_EQ(pts.getPointField_float(5, "temperature"), 37.5f);
}

// Verify that standard maps (CSimplePointsMap) behave correctly (reject custom fields)
TEST(CSimplePointsMapTests, RejectCustomFields)
{
  CSimplePointsMap pts;

  // Should return false as CSimplePointsMap doesn't support dynamic fields
  EXPECT_FALSE(pts.registerField_float("my_custom_float"));
  EXPECT_FALSE(pts.registerField_double("my_custom_double"));
  EXPECT_FALSE(pts.registerField_uint16("my_custom_uint"));

  // Should return false/empty
  EXPECT_FALSE(pts.hasPointField("my_custom_float"));

  // Standard fields should still work
  EXPECT_TRUE(pts.hasPointField("x"));
  EXPECT_TRUE(pts.hasPointField("y"));
  EXPECT_TRUE(pts.hasPointField("z"));
}

TEST(CSimplePointsMapTests, insert2DScan)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  // Insert the scan:
  mrpt::maps::CSimplePointsMap pnt;
  pnt.insertObservation(scan1);
  EXPECT_EQ(pnt.size(), 267UL);
}

TEST(CGenericPointsMapTests, insert2DScan)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  // Insert the scan:
  mrpt::maps::CGenericPointsMap pnt;
  pnt.registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);

  pnt.insertObservation(scan1);
  ASSERT_EQUAL_(pnt.size(), 267UL);

  const auto* ts =
      pnt.getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  ASSERT_(ts != nullptr);

  EXPECT_EQ(ts->size(), pnt.size());
  EXPECT_NEAR((*ts).at(0), 0.0f, 1e-3f);
  EXPECT_NEAR(*(*ts).rbegin(), 0.025f, 1e-3f);
}

// ----------------------------------------------------------------------
// Tests for the KDTreeCapable / NearestNeighborsCapable interfaces, as
// implemented by CPointsMap over the 3x3x3 demo point cloud:
//   (0,0,0) (0,1,1) (0,2,2)
//   (1,0,0) (1,1,1) (1,2,2)
//   (2,0,0) (2,1,1) (2,2,2)
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, kdTreeClosestPoint2D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  float closestX, closestY, distSqr;
  const size_t idx = pts.kdTreeClosestPoint2D(0.1f, 0.1f, closestX, closestY, distSqr);

  // Closest point to (0.1,0.1) is (0,0,0), index 0:
  EXPECT_EQ(idx, 0u);
  EXPECT_FLOAT_EQ(closestX, 0.0f);
  EXPECT_FLOAT_EQ(closestY, 0.0f);
  EXPECT_NEAR(distSqr, 0.02f, 1e-5f);
}

TEST(CSimplePointsMapTests, kdTreeClosestPoint3D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  float closestX, closestY, closestZ, distSqr;
  const size_t idx =
      pts.kdTreeClosestPoint3D(2.1f, 2.1f, 2.1f, closestX, closestY, closestZ, distSqr);

  // Closest point to (2.1,2.1,2.1) is (2,2,2), the last point, index 8:
  EXPECT_EQ(idx, demo9_N - 1);
  EXPECT_FLOAT_EQ(closestX, 2.0f);
  EXPECT_FLOAT_EQ(closestY, 2.0f);
  EXPECT_FLOAT_EQ(closestZ, 2.0f);
  EXPECT_NEAR(distSqr, 0.03f, 1e-5f);
}

TEST(CSimplePointsMapTests, kdTreeSeesPointsChangedAfterQuery)
{
  auto pts = load_demo_9pts_map<CSimplePointsMap>();

  float x = 0;
  float y = 0;
  float z = 0;
  float distSqr = 0;
  EXPECT_EQ(pts.kdTreeClosestPoint3D(20.f, 20.f, 20.f, x, y, z, distSqr), demo9_N - 1);

  // Many per-point changes after a query, only the first one finds the index
  // up to date:
  for (int i = 0; i < 100; i++)
  {
    pts.insertPoint(10.f + 0.01f * static_cast<float>(i), 10.f, 10.f);
  }
  EXPECT_EQ(pts.kdTreeClosestPoint3D(20.f, 20.f, 20.f, x, y, z, distSqr), demo9_N + 99);

  // Build the 2D index too, then move a point with setPoint():
  EXPECT_EQ(pts.kdTreeClosestPoint2D(0.f, 0.f, x, y, distSqr), 0U);
  pts.setPoint(3, -5.f, -5.f, -5.f);
  pts.setPoint(4, 50.f, 50.f, 50.f);
  EXPECT_EQ(pts.kdTreeClosestPoint2D(-5.f, -5.f, x, y, distSqr), 3U);
  EXPECT_EQ(pts.kdTreeClosestPoint3D(50.f, 50.f, 50.f, x, y, z, distSqr), 4U);

  // Points copied from another map with insertPointFrom():
  CSimplePointsMap other;
  other.insertPoint(-30.f, 0.f, 0.f);
  other.insertPoint(-31.f, 0.f, 0.f);
  const auto ctx = pts.prepareForInsertPointsFrom(other);
  pts.insertPointFrom(0, ctx);
  pts.insertPointFrom(1, ctx);
  const size_t n = pts.size();
  EXPECT_EQ(pts.kdTreeClosestPoint3D(-31.f, 0.f, 0.f, x, y, z, distSqr), n - 1);
  EXPECT_NEAR(distSqr, 0.0f, 1e-6f);
}

TEST(CSimplePointsMapTests, kdTreeSeesTheFirstPointsAfterQueryOfEmptyMap)
{
  CSimplePointsMap pts;
  TPoint3Df result;
  float distSqr = 0;
  uint64_t index = 0;
  EXPECT_FALSE(pts.nn_single_search(TPoint3Df(1, 2, 3), result, distSqr, index));

  // Without mark_as_modified():
  pts.insertPointFast(10, 20, 30);
  pts.insertPointFast(1, 2, 3);
  ASSERT_TRUE(pts.nn_single_search(TPoint3Df(1, 2, 3), result, distSqr, index));
  EXPECT_EQ(index, 1U);
}

TEST(CSimplePointsMapTests, kdTreeNClosestPoint2D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::vector<float> xs, ys, dists;
  const auto idxs = pts.kdTreeNClosestPoint2D(0.0f, 0.0f, 3, xs, ys, dists);

  ASSERT_EQ(idxs.size(), 3u);
  ASSERT_EQ(xs.size(), 3u);
  ASSERT_EQ(ys.size(), 3u);
  ASSERT_EQ(dists.size(), 3u);

  // The query point (0,0) coincides with point index 0, so it must be the
  // first (closest) result, with zero distance:
  EXPECT_EQ(idxs[0], 0u);
  EXPECT_FLOAT_EQ(dists[0], 0.0f);

  // Distances must be sorted in increasing order:
  EXPECT_LE(dists[0], dists[1]);
  EXPECT_LE(dists[1], dists[2]);
}

TEST(CSimplePointsMapTests, kdTreeRadiusSearch2D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::vector<nanoflann::ResultItem<size_t, float>> results;
  // maxRadiusSqr=0.5: only the exact match (distSqr=0) is closer than the
  // next nearest points, which are all at distSqr=1:
  const size_t count = pts.kdTreeRadiusSearch2D(0.0f, 0.0f, 0.5f, results);

  EXPECT_EQ(count, 1u);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].first, 0u);
}

TEST(CSimplePointsMapTests, nn_single_search_2D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  TPoint2Df result;
  float distSqr = 0;
  uint64_t resultIdx = 0;
  const bool found = pts.nn_single_search({0.1f, 0.1f}, result, distSqr, resultIdx);

  ASSERT_TRUE(found);
  EXPECT_EQ(resultIdx, 0u);
  EXPECT_FLOAT_EQ(result.x, 0.0f);
  EXPECT_FLOAT_EQ(result.y, 0.0f);
}

TEST(CSimplePointsMapTests, nn_single_search_3D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  TPoint3Df result;
  float distSqr = 0;
  uint64_t resultIdx = 0;
  const bool found = pts.nn_single_search({2.1f, 2.1f, 2.1f}, result, distSqr, resultIdx);

  ASSERT_TRUE(found);
  EXPECT_EQ(resultIdx, demo9_N - 1);
  EXPECT_FLOAT_EQ(result.x, 2.0f);
  EXPECT_FLOAT_EQ(result.y, 2.0f);
  EXPECT_FLOAT_EQ(result.z, 2.0f);
}

TEST(CSimplePointsMapTests, nn_multiple_search_2D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::vector<TPoint2Df> results;
  std::vector<float> dists;
  std::vector<uint64_t> idxs;
  pts.nn_multiple_search({0.0f, 0.0f}, 3, results, dists, idxs);

  ASSERT_EQ(results.size(), 3u);
  ASSERT_EQ(dists.size(), 3u);
  ASSERT_EQ(idxs.size(), 3u);

  // The query point coincides with point index 0:
  EXPECT_EQ(idxs[0], 0u);
  EXPECT_FLOAT_EQ(dists[0], 0.0f);
  EXPECT_LE(dists[0], dists[1]);
  EXPECT_LE(dists[1], dists[2]);
}

TEST(CSimplePointsMapTests, nn_radius_search_3D)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::vector<TPoint3Df> results;
  std::vector<float> dists;
  std::vector<uint64_t> idxs;
  // search_radius_sqr=0.5: only the exact match (distSqr=0) is closer than
  // the next nearest points, which are all at distSqr=1:
  pts.nn_radius_search({0.0f, 0.0f, 0.0f}, 0.5f, results, dists, idxs, 0);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(idxs[0], 0u);
  ASSERT_EQ(idxs.size(), 1u);
  ASSERT_EQ(dists.size(), 1u);
  EXPECT_FLOAT_EQ(dists[0], 0.0f);
}

// ----------------------------------------------------------------------
// Tests for KDTreeCapable::kdtree_save_index_2D/3D() and
// kdtree_load_index_2D/3D(), over the same 3x3x3 demo point cloud.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, kdtreeSaveLoadIndex3D)
{
#if !defined(MRPT_HAS_KDTREE_SAVE_LOAD_INDEX)
  GTEST_SKIP() << "Requires nanoflann >= v1.5.0";
#endif
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::stringstream ss;
  ASSERT_TRUE(pts.kdtree_save_index_3D(ss));

  // A fresh map with the identical points (same count) can load the index:
  auto pts2 = load_demo_9pts_map<CSimplePointsMap>();
  pts2.kdtree_load_index_3D(ss);

  float closestX, closestY, closestZ, distSqr;
  const size_t idx =
      pts2.kdTreeClosestPoint3D(2.1f, 2.1f, 2.1f, closestX, closestY, closestZ, distSqr);

  EXPECT_EQ(idx, demo9_N - 1);
  EXPECT_FLOAT_EQ(closestX, 2.0f);
  EXPECT_FLOAT_EQ(closestY, 2.0f);
  EXPECT_FLOAT_EQ(closestZ, 2.0f);
  EXPECT_NEAR(distSqr, 0.03f, 1e-5f);
}

TEST(CSimplePointsMapTests, kdtreeSaveLoadIndex2D)
{
#if !defined(MRPT_HAS_KDTREE_SAVE_LOAD_INDEX)
  GTEST_SKIP() << "Requires nanoflann >= v1.5.0";
#endif
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::stringstream ss;
  ASSERT_TRUE(pts.kdtree_save_index_2D(ss));

  auto pts2 = load_demo_9pts_map<CSimplePointsMap>();
  pts2.kdtree_load_index_2D(ss);

  float closestX, closestY, distSqr;
  const size_t idx = pts2.kdTreeClosestPoint2D(0.1f, 0.1f, closestX, closestY, distSqr);

  EXPECT_EQ(idx, 0u);
  EXPECT_FLOAT_EQ(closestX, 0.0f);
  EXPECT_FLOAT_EQ(closestY, 0.0f);
  EXPECT_NEAR(distSqr, 0.02f, 1e-5f);
}

TEST(CSimplePointsMapTests, kdtreeSaveIndexAfterOtherDimensionQueried)
{
#if !defined(MRPT_HAS_KDTREE_SAVE_LOAD_INDEX)
  GTEST_SKIP() << "Requires nanoflann >= v1.5.0";
#endif
  // Regression test: querying one dimension first must not make the other
  // dimension's save_index() spuriously return false (shared uptodate flag).
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  float cx, cy, cz, distSqr;
  pts.kdTreeClosestPoint2D(0.1f, 0.1f, cx, cy, distSqr);

  std::stringstream ss;
  ASSERT_TRUE(pts.kdtree_save_index_3D(ss));

  auto pts2 = load_demo_9pts_map<CSimplePointsMap>();
  pts2.kdtree_load_index_3D(ss);
  const size_t idx = pts2.kdTreeClosestPoint3D(2.1f, 2.1f, 2.1f, cx, cy, cz, distSqr);
  EXPECT_EQ(idx, demo9_N - 1);
}

TEST(CSimplePointsMapTests, kdtreeSaveIndexEmptyMap)
{
#if !defined(MRPT_HAS_KDTREE_SAVE_LOAD_INDEX)
  GTEST_SKIP() << "Requires nanoflann >= v1.5.0";
#endif
  const CSimplePointsMap emptyPts;

  std::stringstream ss2D, ss3D;
  // No points: nothing is written, and the call returns false.
  EXPECT_FALSE(emptyPts.kdtree_save_index_2D(ss2D));
  EXPECT_FALSE(emptyPts.kdtree_save_index_3D(ss3D));
}

TEST(CSimplePointsMapTests, kdtreeLoadIndexPointCountMismatchThrows)
{
#if !defined(MRPT_HAS_KDTREE_SAVE_LOAD_INDEX)
  GTEST_SKIP() << "Requires nanoflann >= v1.5.0";
#endif
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();

  std::stringstream ss;
  ASSERT_TRUE(pts.kdtree_save_index_3D(ss));

  // A map with a different point count must fail the point-count header
  // check performed by kdtree_load_index_3D().
  CSimplePointsMap mismatched;
  mismatched.insertPoint(0.0f, 0.0f, 0.0f);

  EXPECT_THROW(mismatched.kdtree_load_index_3D(ss), std::exception);
}

// ----------------------------------------------------------------------
// Tests for text file/stream save & load (2D and 3D formats).
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, save2DTextFileRoundTrip)
{
  const auto pts0 = load_demo_9pts_map<CSimplePointsMap>();
  const std::string file = makeTempFilePath("_2d.txt");

  ASSERT_TRUE(pts0.save2D_to_text_file(file));

  CSimplePointsMap pts1;
  ASSERT_TRUE(pts1.load2D_from_text_file(file));
  EXPECT_EQ(pts1.size(), pts0.size());

  for (size_t i = 0; i < pts1.size(); i++)
  {
    float x, y, z;
    pts1.getPoint(i, x, y, z);
    EXPECT_FLOAT_EQ(x, demo9_xs[i]);
    EXPECT_FLOAT_EQ(y, demo9_ys[i]);
    // z is not stored in the 2D format:
    EXPECT_FLOAT_EQ(z, 0.0f);
  }

  std::filesystem::remove(file);
}

TEST(CSimplePointsMapTests, save3DTextFileRoundTrip)
{
  const auto pts0 = load_demo_9pts_map<CSimplePointsMap>();
  const std::string file = makeTempFilePath("_3d.txt");

  ASSERT_TRUE(pts0.save3D_to_text_file(file));

  CSimplePointsMap pts1;
  ASSERT_TRUE(pts1.load3D_from_text_file(file));
  EXPECT_EQ(pts1.size(), pts0.size());

  for (size_t i = 0; i < pts1.size(); i++)
  {
    float x, y, z;
    pts1.getPoint(i, x, y, z);
    EXPECT_FLOAT_EQ(x, demo9_xs[i]);
    EXPECT_FLOAT_EQ(y, demo9_ys[i]);
    EXPECT_FLOAT_EQ(z, demo9_zs[i]);
  }

  std::filesystem::remove(file);
}

TEST(CSimplePointsMapTests, save2DToTextFileBadPathReturnsFalse)
{
  const auto pts0 = load_demo_9pts_map<CSimplePointsMap>();
  EXPECT_FALSE(pts0.save2D_to_text_file("/nonexistent_dir_xyz_abc/out.txt"));
}

TEST(CSimplePointsMapTests, save3DToTextFileBadPathReturnsFalse)
{
  const auto pts0 = load_demo_9pts_map<CSimplePointsMap>();
  EXPECT_FALSE(pts0.save3D_to_text_file("/nonexistent_dir_xyz_abc/out.txt"));
}

TEST(CSimplePointsMapTests, load2Dor3DFromTextFileNonexistentReturnsFalse)
{
  CSimplePointsMap pts;
  EXPECT_FALSE(pts.load2D_from_text_file("/nonexistent_dir_xyz_abc/in.txt"));
  EXPECT_FALSE(pts.load3D_from_text_file("/nonexistent_dir_xyz_abc/in.txt"));
}

TEST(CSimplePointsMapTests, load3DFromTextStreamErrorWithoutErrMsgGoesToStderr)
{
  // Same malformed content as the errMsg-based test, but calling the overload
  // without an output error string, to exercise the std::cerr fallback path.
  CSimplePointsMap pts;
  std::stringstream ss;
  ss.str("0 1\n1 2\n 3 4\n");
  const bool ret = pts.load3D_from_text_stream(ss);
  EXPECT_FALSE(ret);
  EXPECT_EQ(pts.size(), 0u);
}

// ----------------------------------------------------------------------
// Tests for changeCoordinatesReference() overloads.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, changeCoordinatesReferencePose2D)
{
  CSimplePointsMap pts;
  pts.insertPoint(1.0f, 0.0f, 0.0f);

  pts.changeCoordinatesReference(CPose2D(2.0, 3.0, 0.0));

  float x, y, z;
  pts.getPoint(0, x, y, z);
  EXPECT_NEAR(x, 3.0f, 1e-5f);
  EXPECT_NEAR(y, 3.0f, 1e-5f);
  EXPECT_NEAR(z, 0.0f, 1e-5f);
}

TEST(CSimplePointsMapTests, changeCoordinatesReferencePose3D)
{
  CSimplePointsMap pts;
  pts.insertPoint(1.0f, 0.0f, 0.0f);

  pts.changeCoordinatesReference(CPose3D(2.0, 3.0, 4.0, 0.0, 0.0, 0.0));

  float x, y, z;
  pts.getPoint(0, x, y, z);
  EXPECT_NEAR(x, 3.0f, 1e-5f);
  EXPECT_NEAR(y, 3.0f, 1e-5f);
  EXPECT_NEAR(z, 4.0f, 1e-5f);
}

TEST(CSimplePointsMapTests, changeCoordinatesReferenceOtherMapAndBase)
{
  CSimplePointsMap other;
  other.insertPoint(1.0f, 0.0f, 0.0f);

  CSimplePointsMap pts;
  pts.insertPoint(-100.0f, -100.0f, -100.0f);  // Should be discarded by the copy.

  pts.changeCoordinatesReference(other, CPose3D(2.0, 3.0, 4.0, 0.0, 0.0, 0.0));

  ASSERT_EQ(pts.size(), 1u);
  float x, y, z;
  pts.getPoint(0, x, y, z);
  EXPECT_NEAR(x, 3.0f, 1e-5f);
  EXPECT_NEAR(y, 3.0f, 1e-5f);
  EXPECT_NEAR(z, 4.0f, 1e-5f);
}

// ----------------------------------------------------------------------
// Tests for determineMatching2D / determineMatching3D / compute3DMatchingRatio.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, determineMatching2DFindsCorrespondences)
{
  CSimplePointsMap globalMap;
  globalMap.insertPoint(0.0f, 0.0f, 0.0f);
  globalMap.insertPoint(1.0f, 0.0f, 0.0f);
  globalMap.insertPoint(0.0f, 1.0f, 0.0f);

  CSimplePointsMap otherMap;
  otherMap.insertPoint(0.05f, 0.02f, 0.0f);
  otherMap.insertPoint(1.02f, -0.03f, 0.0f);

  mrpt::maps::TMatchingParams params;
  params.maxDistForCorrespondence = 0.5f;
  mrpt::maps::TMatchingExtraResults extraResults;
  mrpt::tfest::TMatchingPairList correspondences;

  globalMap.determineMatching2D(&otherMap, CPose2D(0, 0, 0), correspondences, params, extraResults);

  EXPECT_EQ(correspondences.size(), 2u);
  EXPECT_GT(extraResults.correspondencesRatio, 0.0f);
}

TEST(CSimplePointsMapTests, determineMatching2DAngularConstraintExtendsRange)
{
  // Note: determineMatching2D() has a coarse bounding-box overlap
  // pre-filter that is not expanded by maxDistForCorrespondence /
  // maxAngularDistForCorrespondence, so it can early-reject valid
  // correspondences when the two (possibly single-point) maps' bounding
  // boxes don't literally touch. A second global-map point is added here,
  // beyond the one actually expected to match, purely to make the two
  // maps' bounding boxes overlap so that pre-filter doesn't mask the
  // angular-distance behavior under test.
  CSimplePointsMap globalMap;
  globalMap.insertPoint(10.0f, 0.0f, 0.0f);
  globalMap.insertPoint(10.2f, 0.0f, 0.0f);

  CSimplePointsMap otherMap;
  otherMap.insertPoint(10.1f, 0.0f, 0.0f);  // 0.1 m away from the pivot-distant point.

  mrpt::maps::TMatchingParams paramsNoAngular;
  paramsNoAngular.maxDistForCorrespondence = 0.01f;
  paramsNoAngular.maxAngularDistForCorrespondence = 0.0f;
  mrpt::maps::TMatchingExtraResults extraNoAngular;
  mrpt::tfest::TMatchingPairList corrsNoAngular;
  globalMap.determineMatching2D(
      &otherMap, CPose2D(0, 0, 0), corrsNoAngular, paramsNoAngular, extraNoAngular);
  EXPECT_TRUE(corrsNoAngular.empty());

  mrpt::maps::TMatchingParams paramsAngular;
  paramsAngular.maxDistForCorrespondence = 0.01f;
  paramsAngular.maxAngularDistForCorrespondence = 0.02f;
  paramsAngular.angularDistPivotPoint = TPoint3D(0, 0, 0);
  mrpt::maps::TMatchingExtraResults extraAngular;
  mrpt::tfest::TMatchingPairList corrsAngular;
  globalMap.determineMatching2D(
      &otherMap, CPose2D(0, 0, 0), corrsAngular, paramsAngular, extraAngular);
  EXPECT_EQ(corrsAngular.size(), 1u);
}

TEST(CSimplePointsMapTests, determineMatching3DFindsCorrespondences)
{
  const auto globalMap = load_demo_9pts_map<CSimplePointsMap>();
  const auto otherMap = load_demo_9pts_map<CSimplePointsMap>();

  mrpt::maps::TMatchingParams params;
  params.maxDistForCorrespondence = 0.1f;
  mrpt::maps::TMatchingExtraResults extraResults;
  mrpt::tfest::TMatchingPairList correspondences;

  globalMap.determineMatching3D(
      &otherMap, CPose3D::Identity(), correspondences, params, extraResults);

  EXPECT_EQ(correspondences.size(), demo9_N);
  EXPECT_FLOAT_EQ(extraResults.correspondencesRatio, 1.0f);
}

TEST(CSimplePointsMapTests, determineMatching3DEmptyGlobalMapReturnsNoCorrespondences)
{
  CSimplePointsMap emptyMap;
  const auto otherMap = load_demo_9pts_map<CSimplePointsMap>();

  mrpt::maps::TMatchingParams params;
  mrpt::maps::TMatchingExtraResults extraResults;
  mrpt::tfest::TMatchingPairList correspondences;

  emptyMap.determineMatching3D(
      &otherMap, CPose3D::Identity(), correspondences, params, extraResults);

  EXPECT_TRUE(correspondences.empty());
}

TEST(CSimplePointsMapTests, compute3DMatchingRatioIdenticalClouds)
{
  const auto globalMap = load_demo_9pts_map<CSimplePointsMap>();
  const auto otherMap = load_demo_9pts_map<CSimplePointsMap>();

  mrpt::maps::TMatchingRatioParams mrp;
  mrp.maxDistForCorr = 0.1f;

  const float ratio = globalMap.compute3DMatchingRatio(&otherMap, CPose3D::Identity(), mrp);
  EXPECT_FLOAT_EQ(ratio, 1.0f);
}

// ----------------------------------------------------------------------
// Tests for boundingBox().
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, boundingBoxEmptyMap)
{
  const CSimplePointsMap emptyMap;
  const auto bb = emptyMap.boundingBox();
  EXPECT_FLOAT_EQ(bb.min.x, 0.0f);
  EXPECT_FLOAT_EQ(bb.min.y, 0.0f);
  EXPECT_FLOAT_EQ(bb.min.z, 0.0f);
  EXPECT_FLOAT_EQ(bb.max.x, 0.0f);
  EXPECT_FLOAT_EQ(bb.max.y, 0.0f);
  EXPECT_FLOAT_EQ(bb.max.z, 0.0f);
}

TEST(CSimplePointsMapTests, boundingBoxNonEmptyMap)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();
  const auto bb = pts.boundingBox();
  EXPECT_FLOAT_EQ(bb.min.x, 0.0f);
  EXPECT_FLOAT_EQ(bb.min.y, 0.0f);
  EXPECT_FLOAT_EQ(bb.min.z, 0.0f);
  EXPECT_FLOAT_EQ(bb.max.x, 2.0f);
  EXPECT_FLOAT_EQ(bb.max.y, 2.0f);
  EXPECT_FLOAT_EQ(bb.max.z, 2.0f);
}

TEST(CSimplePointsMapTests, boundingBoxOfNegativeCoordinates)
{
  // Sizes below and above the 4-point packets of the vectorized path:
  for (const size_t n : {size_t(1), size_t(3), size_t(4), size_t(9)})
  {
    CSimplePointsMap pts;
    for (size_t i = 0; i < n; i++)
    {
      const auto k = static_cast<float>(i);
      pts.insertPoint(-1.0f - k, -10.0f - k, -1.5f);
    }
    const auto bb = pts.boundingBox();
    const auto nf = static_cast<float>(n);
    EXPECT_FLOAT_EQ(bb.min.x, -nf) << "n=" << n;
    EXPECT_FLOAT_EQ(bb.max.x, -1.0f) << "n=" << n;
    EXPECT_FLOAT_EQ(bb.min.y, -9.0f - nf) << "n=" << n;
    EXPECT_FLOAT_EQ(bb.max.y, -10.0f) << "n=" << n;
    EXPECT_FLOAT_EQ(bb.min.z, -1.5f) << "n=" << n;
    EXPECT_FLOAT_EQ(bb.max.z, -1.5f) << "n=" << n;
  }
}

namespace
{
/** Gives access to the cache of the bounding box */
class PointsMapWithVisibleCache : public CSimplePointsMap
{
 public:
  using CPointsMap::m_boundingBox;
  using CPointsMap::m_boundingBoxIsUpdated;
  using CPointsMap::m_boundingBoxMtx;
};
}  // namespace

// Points may be added to an empty map that was read before, without telling that it has changed:
TEST(CSimplePointsMapTests, pointsAddedAfterBoundingBoxOfEmptyMap)
{
  constexpr size_t numPoints = 500;

  for (const bool queryTreeToo : {false, true})
  {
    CSimplePointsMap pts;
    TPoint3Df result;
    float distSqr = 0;
    uint64_t index = 0;
    EXPECT_EQ(pts.boundingBox().max, TPoint3Df(0, 0, 0));
    if (queryTreeToo)
    {
      EXPECT_FALSE(pts.nn_single_search(TPoint3Df(1, 2, 3), result, distSqr, index));
    }

    for (size_t i = 0; i < numPoints; i++)
    {
      const auto k = static_cast<float>(i);
      pts.insertPointFast(1.0f + k, 2.0f + static_cast<float>((37 * i) % numPoints), -5.0f - k);
    }

    // The tree is built with the bounding box:
    ASSERT_TRUE(pts.nn_single_search(TPoint3Df(101, 202, -105), result, distSqr, index));
    size_t closest = 0;
    float minDistSqr = std::numeric_limits<float>::max();
    for (size_t i = 0; i < numPoints; i++)
    {
      TPoint3Df p;
      pts.getPointFast(i, p.x, p.y, p.z);
      const float d = (p - TPoint3Df(101, 202, -105)).sqrNorm();
      if (d < minDistSqr)
      {
        minDistSqr = d;
        closest = i;
      }
    }
    EXPECT_EQ(index, closest);
    TPoint2Df result2D;
    EXPECT_TRUE(pts.nn_single_search(TPoint2Df(1, 2), result2D, distSqr, index));
    EXPECT_EQ(index, 0U);

    const auto bb = pts.boundingBox();
    EXPECT_EQ(bb.min, TPoint3Df(1, 2, -4.0f - static_cast<float>(numPoints)));
    EXPECT_EQ(bb.max, TPoint3Df(numPoints, 1.0f + static_cast<float>(numPoints), -5));
  }
}

namespace
{
/** As those that nanoflann asks for */
struct Interval
{
  float low = 0;
  float high = 0;
};
}  // namespace

// The k-d trees must not depend on a bounding box that was asked for before adding points without
// telling it: with a wrong box they are other trees, and building them may even crash.
TEST(CSimplePointsMapTests, kdTreeDoesNotUseAnOutdatedBoundingBox)
{
  constexpr size_t numPoints = 500;

  for (const size_t numBefore : {0, 3, 20})
  {
    CSimplePointsMap pts;
    for (size_t i = 0; i < numPoints; i++)
    {
      if (i == numBefore)
      {
        pts.boundingBox();
      }
      // Without mark_as_modified():
      const auto k = static_cast<float>(i);
      pts.insertPointFast(1.0f + k, 2.0f + static_cast<float>((37 * i) % numPoints), -5.0f - k);
    }

    // The box that the trees are built with:
    std::array<Interval, 3> box;
    ASSERT_TRUE(pts.kdtree_get_bbox(box));
    const auto maxCoord = static_cast<float>(numPoints);
    EXPECT_EQ(box[0].low, 1.0f) << "numBefore=" << numBefore;
    EXPECT_EQ(box[0].high, maxCoord) << "numBefore=" << numBefore;
    EXPECT_EQ(box[1].low, 2.0f) << "numBefore=" << numBefore;
    EXPECT_EQ(box[1].high, maxCoord + 1.0f) << "numBefore=" << numBefore;
    EXPECT_EQ(box[2].low, -maxCoord - 4.0f) << "numBefore=" << numBefore;
    EXPECT_EQ(box[2].high, -5.0f) << "numBefore=" << numBefore;

    float distSqr = 0;
    EXPECT_EQ(pts.kdTreeClosestPoint3D(101.0f, 202.0f, -105.0f, distSqr), 100U);
    EXPECT_EQ(distSqr, 0.0f);
    EXPECT_EQ(pts.kdTreeClosestPoint2D(101.0f, 202.0f, distSqr), 100U);
    EXPECT_EQ(distSqr, 0.0f);
  }
}

// The box that the k-d trees are built with is that of the valid coordinates, and always finite.
// The searches cannot be tested with NaN: whether they work depends on the version of nanoflann.
TEST(CSimplePointsMapTests, kdTreeBoundingBoxIgnoresNaN)
{
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  const auto getBoxes = [](const CSimplePointsMap& pts)
  {
    std::array<Interval, 3> box3D;
    EXPECT_TRUE(pts.kdtree_get_bbox(box3D));
    std::array<Interval, 2> box2D;
    EXPECT_TRUE(pts.kdtree_get_bbox(box2D));
    for (size_t d = 0; d < box2D.size(); d++)
    {
      EXPECT_EQ(box2D[d].low, box3D[d].low);
      EXPECT_EQ(box2D[d].high, box3D[d].high);
    }
    return box3D;
  };

  // Clouds from sensors may start with an invalid point. Also one in the middle and at the end:
  for (const size_t numPoints : {1000, 20000})
  {
    for (const size_t invalid : {size_t(0), numPoints / 2, numPoints - 1})
    {
      CSimplePointsMap pts;
      for (size_t i = 0; i < numPoints; i++)
      {
        const auto k = static_cast<float>(i);
        const bool isValid = i != invalid;
        pts.insertPoint(isValid ? k + 1.0f : nan, isValid ? -k : nan, isValid ? 0.5f : nan);
      }
      const auto box = getBoxes(pts);
      const auto n = static_cast<float>(numPoints);
      EXPECT_EQ(box[0].low, invalid == 0 ? 2.0f : 1.0f);
      EXPECT_EQ(box[0].high, invalid + 1 == numPoints ? n - 1.0f : n);
      EXPECT_EQ(box[1].low, invalid + 1 == numPoints ? 2.0f - n : 1.0f - n);
      EXPECT_EQ(box[1].high, invalid == 0 ? -1.0f : 0.0f);
      EXPECT_EQ(box[2].low, 0.5f);
      EXPECT_EQ(box[2].high, 0.5f);
    }
  }

  // Points with NaN in some axes only, and no valid coordinate at all in the last one:
  CSimplePointsMap pts;
  pts.insertPoint(nan, 5, nan);
  pts.insertPoint(1, nan, nan);
  pts.insertPoint(-2, -7, nan);
  const auto box = getBoxes(pts);
  EXPECT_EQ(box[0].low, -2.0f);
  EXPECT_EQ(box[0].high, 1.0f);
  EXPECT_EQ(box[1].low, -7.0f);
  EXPECT_EQ(box[1].high, 5.0f);
  EXPECT_EQ(box[2].low, 0.0f);
  EXPECT_EQ(box[2].high, 0.0f);
}

// Several threads may read an empty map at once: nothing is written, and no lock is taken
TEST(CSimplePointsMapTests, boundingBoxOfEmptyMapWritesNothing)
{
  PointsMapWithVisibleCache pts;
  const TBoundingBoxf notUsed({1, 2, 3}, {4, 5, 6});
  pts.m_boundingBox = notUsed;

  std::unique_lock<std::mutex> lck(pts.m_boundingBoxMtx);
  auto box = std::async(std::launch::async, [&pts]() { return pts.boundingBox(); });
  const bool finished = box.wait_for(std::chrono::seconds(20)) == std::future_status::ready;
  lck.unlock();

  EXPECT_TRUE(finished);
  EXPECT_EQ(box.get().max, TPoint3Df(0, 0, 0));
  EXPECT_FALSE(pts.m_boundingBoxIsUpdated);
  EXPECT_EQ(pts.m_boundingBox.min, notUsed.min);
  EXPECT_EQ(pts.m_boundingBox.max, notUsed.max);
}

// The first readers of a new map may be several threads at once:
TEST(CSimplePointsMapTests, boundingBoxFromSeveralThreads)
{
  // The last points, out of the packets of the vectorized path, set the maximum:
  constexpr size_t numPoints = 1003;
  constexpr float farAway = 5000.0f;
  CSimplePointsMap pts;
  for (size_t i = 0; i < numPoints; i++)
  {
    const auto k = static_cast<float>(i);
    pts.insertPoint(i + 1 == numPoints ? farAway : k, -k, 1.0f);
  }

  constexpr int numThreads = 4;
  constexpr int numRounds = 30000;
  std::atomic_int round{0};
  std::atomic_int numDone{0};
  std::atomic_int numWrong{0};

  const auto reader = [&]()
  {
    for (int i = 1; i <= numRounds; i++)
    {
      while (round < i)
      {
        std::this_thread::yield();
      }
      const auto bb = pts.boundingBox();
      if (bb.min.x != 0.0f || bb.max.x != farAway || bb.min.y != -1002.0f || bb.max.y != 0.0f)
      {
        numWrong++;
      }
      numDone++;
    }
  };

  std::vector<std::thread> threads;
  for (int i = 0; i < numThreads; i++)
  {
    threads.emplace_back(reader);
  }
  for (int i = 1; i <= numRounds; i++)
  {
    pts.mark_as_modified();
    numDone = 0;
    round = i;
    while (numDone < numThreads)
    {
      std::this_thread::yield();
    }
  }
  for (auto& t : threads)
  {
    t.join();
  }
  EXPECT_EQ(numWrong, 0);
}

// ----------------------------------------------------------------------
// Tests for extractCylinder() and extractPoints().
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, extractCylinderKeepsPointsInside)
{
  auto pts = load_demo_9pts_map<CSimplePointsMap>();

  CSimplePointsMap outMap;
  pts.extractCylinder(TPoint2D(1, 1), 0.5, -10, 10, outMap);

  // Only the point at (1,1,1) lies within a radius of 0.5 from (1,1):
  ASSERT_EQ(outMap.size(), 1u);
  float x, y, z;
  outMap.getPoint(0, x, y, z);
  EXPECT_FLOAT_EQ(x, 1.0f);
  EXPECT_FLOAT_EQ(y, 1.0f);
  EXPECT_FLOAT_EQ(z, 1.0f);
}

TEST(CSimplePointsMapTests, extractPointsKeepsPointsInsideBoundingBox)
{
  auto pts = load_demo_9pts_map<CSimplePointsMap>();

  const TBoundingBoxf bbox({-0.5f, -0.5f, -0.5f}, {1.5f, 1.5f, 1.5f});
  CSimplePointsMap outMap;
  pts.extractPoints(bbox, outMap);

  // Points (0,0,0) (0,1,1) (1,0,0) (1,1,1) fall inside the box:
  EXPECT_EQ(outMap.size(), 4u);
}

// ----------------------------------------------------------------------
// Test for compute3DDistanceToMesh().
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, compute3DDistanceToMeshSmoke)
{
  CSimplePointsMap globalMap;
  globalMap.insertPoint(0.0f, 0.0f, 0.0f);
  globalMap.insertPoint(1.0f, 0.0f, 0.0f);
  globalMap.insertPoint(0.0f, 1.0f, 0.0f);
  globalMap.insertPoint(1.0f, 1.0f, 0.0f);

  CSimplePointsMap otherMap;
  otherMap.insertPoint(0.33f, 0.33f, 0.0f);

  mrpt::tfest::TMatchingPairList correspondences;
  float correspondencesRatio = 0;

  globalMap.compute3DDistanceToMesh(
      &otherMap, CPose3D::Identity(), 1.0f, correspondences, correspondencesRatio);

  EXPECT_GT(correspondences.size(), 0u);
  EXPECT_GT(correspondencesRatio, 0.0f);
}

// ----------------------------------------------------------------------
// Tests for internal_computeObservationLikelihood() and insertObservation()
// branching on the runtime type of the input CObservation.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, computeObservationLikelihood2DScanHorizontal)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CSimplePointsMap globalMap;
  globalMap.insertObservation(scan1);

  const double ll = globalMap.computeObservationLikelihood(scan1, CPose3D::Identity());
  EXPECT_TRUE(std::isfinite(ll));
  EXPECT_LE(ll, 0.0);
}

TEST(CSimplePointsMapTests, computeObservationLikelihood2DScanNonHorizontal)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CSimplePointsMap globalMap;
  globalMap.insertObservation(scan1);

  // A non-horizontal "takenFrom" pose forces the generic 3D likelihood branch:
  const CPose3D takenFrom(0, 0, 0, 0.0_deg, 20.0_deg, 0.0_deg);
  const double ll = globalMap.computeObservationLikelihood(scan1, takenFrom);
  EXPECT_TRUE(std::isfinite(ll));
}

TEST(CSimplePointsMapTests, computeObservationLikelihoodVelodyneScan)
{
  CSimplePointsMap globalMap = load_demo_9pts_map<CSimplePointsMap>();

  mrpt::obs::CObservationVelodyneScan scan;
  scan.point_cloud.x = {0.0f, 1.0f, 2.0f};
  scan.point_cloud.y = {0.0f, 0.0f, 0.0f};
  scan.point_cloud.z = {0.0f, 0.0f, 0.0f};
  scan.point_cloud.intensity = {0, 0, 0};

  const double ll = globalMap.computeObservationLikelihood(scan, CPose3D::Identity());
  EXPECT_TRUE(std::isfinite(ll));
  EXPECT_NE(ll, -100.0);
}

TEST(CSimplePointsMapTests, computeObservationLikelihoodPointCloud)
{
  CSimplePointsMap globalMap = load_demo_9pts_map<CSimplePointsMap>();

  auto localCloud = CSimplePointsMap::Create();
  localCloud->insertPoint(0.0f, 0.0f, 0.0f);
  localCloud->insertPoint(1.0f, 1.0f, 1.0f);

  mrpt::obs::CObservationPointCloud obs;
  obs.pointcloud = localCloud;
  obs.sensorPose = CPose3D::Identity();

  const double ll = globalMap.computeObservationLikelihood(obs, CPose3D::Identity());
  EXPECT_TRUE(std::isfinite(ll));
  EXPECT_NE(ll, -100.0);
}

TEST(CSimplePointsMapTests, computeObservationLikelihoodUnhandledObservationReturnsZero)
{
  CSimplePointsMap globalMap = load_demo_9pts_map<CSimplePointsMap>();

  mrpt::obs::CObservationComment obs;
  const double ll = globalMap.computeObservationLikelihood(obs, CPose3D::Identity());
  EXPECT_DOUBLE_EQ(ll, 0.0);
}

TEST(CSimplePointsMapTests, computeObservationLikelihoodEmptyGlobalMapReturnsSentinel)
{
  CSimplePointsMap emptyMap;

  mrpt::obs::CObservationVelodyneScan scan;
  scan.point_cloud.x = {0.0f};
  scan.point_cloud.y = {0.0f};
  scan.point_cloud.z = {0.0f};
  scan.point_cloud.intensity = {0};

  const double ll = emptyMap.computeObservationLikelihood(scan, CPose3D::Identity());
  EXPECT_DOUBLE_EQ(ll, -100.0);
}

TEST(CSimplePointsMapTests, insertObservationUnhandledTypeReturnsFalse)
{
  CSimplePointsMap pts;
  mrpt::obs::CObservationComment obs;
  EXPECT_FALSE(pts.insertObservation(obs));
  EXPECT_EQ(pts.size(), 0u);
}

// ----------------------------------------------------------------------
// Tests for insertAnotherMap() and fuseWith().
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, insertAnotherMapAppliesPoseTransform)
{
  const auto src = load_demo_9pts_map<CSimplePointsMap>();

  CSimplePointsMap dst;
  const CPose3D pose(1.0, 2.0, 0.0, 0.0, 0.0, 0.0);
  dst.insertAnotherMap(&src, pose);

  ASSERT_EQ(dst.size(), demo9_N);
  float x, y, z;
  dst.getPoint(0, x, y, z);
  EXPECT_NEAR(x, demo9_xs[0] + 1.0f, 1e-5f);
  EXPECT_NEAR(y, demo9_ys[0] + 2.0f, 1e-5f);
  EXPECT_NEAR(z, demo9_zs[0], 1e-5f);
}

namespace
{
/** Some points, with NaN coordinates and points at the origin in between, also at both ends.
 * Consecutive points are alike in groups of the given length. */
CGenericPointsMap mapWithHolesAndAllFieldTypes(size_t n, size_t groupLength = 1)
{
  CGenericPointsMap m;
  m.registerField_float("normal_x");
  m.registerField_float("normal_y");
  m.registerField_float("normal_z");
  m.registerField_float("intensity");
  m.registerField_double("stamp");
  m.registerField_uint16("ring");
  m.registerField_uint8("tag");
  m.registerField_uint32("color");

  for (size_t i = 0; i < n; i++)
  {
    const auto v = static_cast<float>(i);
    const size_t group = i / groupLength;
    if (i == 0 || group % 7 == 3 || group % 7 == 4)
    {
      m.insertPointFast(std::numeric_limits<float>::quiet_NaN(), v, v);
    }
    else if (i + 1 == n || group % 5 == 2)
    {
      m.insertPointFast(0, 0, 0);
    }
    else
    {
      m.insertPointFast(0.37f * v, -0.11f * v, 5.0f - v);
    }
    m.insertPointField_float("normal_x", std::cos(v));
    m.insertPointField_float("normal_y", std::sin(v));
    m.insertPointField_float("normal_z", 0.5f);
    m.insertPointField_float("intensity", 2.0f * v);
    m.insertPointField_double("stamp", 1e-3 * static_cast<double>(i));
    m.insertPointField_uint16("ring", static_cast<uint16_t>(i % 16));
    m.insertPointField_uint8("tag", static_cast<uint8_t>(i));
    m.insertPointField_uint32("color", static_cast<uint32_t>(1000000 + i));
  }
  return m;
}

/** insertAnotherMap(), point by point */
void insertOneByOne(
    CGenericPointsMap& dst, const CPointsMap& src, const CPose3D& pose, bool skipPointsAtZero)
{
  dst.registerPointFieldsFrom(src);
  const auto ctx = dst.prepareForInsertPointsFrom(src);
  const auto R = pose.getRotationMatrix();
  for (size_t i = 0; i < src.size(); i++)
  {
    mrpt::math::TPoint3Df pt;
    src.getPointFast(i, pt.x, pt.y, pt.z);
    if (std::isnan(pt.x) || (skipPointsAtZero && pt == mrpt::math::TPoint3Df(0, 0, 0)))
    {
      continue;
    }
    dst.insertPointFrom(i, ctx);
    const size_t k = dst.size() - 1;
    if (pose == CPose3D::Identity())
    {
      continue;
    }
    const auto g = pose.composePoint(mrpt::math::TPoint3D(pt)).cast<float>();
    dst.setPointFast(k, g.x, g.y, g.z);

    const double nx = dst.getPointField_float(k, "normal_x");
    const double ny = dst.getPointField_float(k, "normal_y");
    const double nz = dst.getPointField_float(k, "normal_z");
    int row = 0;
    for (const char* name : {"normal_x", "normal_y", "normal_z"})
    {
      dst.setPointField_float(
          k, name, static_cast<float>(R(row, 0) * nx + R(row, 1) * ny + R(row, 2) * nz));
      row++;
    }
  }
}

void expectSamePoints(const CGenericPointsMap& a, const CGenericPointsMap& b)
{
  ASSERT_EQ(a.size(), b.size());
  EXPECT_EQ(a.getPointsBufferRef_x(), b.getPointsBufferRef_x());
  EXPECT_EQ(a.getPointsBufferRef_y(), b.getPointsBufferRef_y());
  EXPECT_EQ(a.getPointsBufferRef_z(), b.getPointsBufferRef_z());

  const auto compare = [](const auto& names, const auto& bufferA, const auto& bufferB)
  {
    for (const auto& name : names)
    {
      const auto* fa = bufferA(name);
      const auto* fb = bufferB(name);
      ASSERT_TRUE(fa && fb) << name;
      EXPECT_EQ(*fa, *fb) << name;
    }
  };
  EXPECT_EQ(a.getPointFieldNames_float(), b.getPointFieldNames_float());
  compare(
      a.getPointFieldNames_float_except_xyz(),
      [&](const auto& n) { return a.getPointsBufferRef_float_field(n); },
      [&](const auto& n) { return b.getPointsBufferRef_float_field(n); });
  compare(
      a.getPointFieldNames_double(),
      [&](const auto& n) { return a.getPointsBufferRef_double_field(n); },
      [&](const auto& n) { return b.getPointsBufferRef_double_field(n); });
  compare(
      a.getPointFieldNames_uint16(),
      [&](const auto& n) { return a.getPointsBufferRef_uint16_field(n); },
      [&](const auto& n) { return b.getPointsBufferRef_uint16_field(n); });
  compare(
      a.getPointFieldNames_uint8(),
      [&](const auto& n) { return a.getPointsBufferRef_uint8_field(n); },
      [&](const auto& n) { return b.getPointsBufferRef_uint8_field(n); });
  compare(
      a.getPointFieldNames_uint32(),
      [&](const auto& n) { return a.getPointsBufferRef_uint32_field(n); },
      [&](const auto& n) { return b.getPointsBufferRef_uint32_field(n); });
}
}  // namespace

TEST(CGenericPointsMapTests, insertAnotherMapSameAsPointByPoint)
{
  // Runs of valid points of just a few points, and of many:
  const std::vector<std::pair<size_t, size_t>> sizeAndGroupLength = {
      {   0,    1},
      {   1,    1},
      {   2,    1},
      { 100,    1},
      { 100,   20},
      {5000,    1},
      {5000,   20},
      {5000, 1500}
  };
  for (const auto& [n, groupLength] : sizeAndGroupLength)
  {
    const auto src = mapWithHolesAndAllFieldTypes(n, groupLength);
    for (const auto& pose : {CPose3D(), CPose3D(1.0, -2.0, 0.5, 0.3, -0.2, 0.1)})
    {
      for (const bool skipPointsAtZero : {false, true})
      {
        // The first map has a field that the source lacks, and lacks others:
        CGenericPointsMap a;
        a.registerField_float("curvature");
        a.registerField_uint16("ring");
        a.insertPointFast(1, 2, 3);
        a.insertPointField_float("curvature", 4.0f);
        a.insertPointField_uint16("ring", 5);
        CGenericPointsMap b = a;

        a.insertAnotherMap(&src, pose, skipPointsAtZero);
        insertOneByOne(b, src, pose, skipPointsAtZero);
        expectSamePoints(a, b);
      }
    }
  }
}

// Only the points whose x is NaN are skipped:
TEST(CGenericPointsMapTests, insertAnotherMapWithOtherNonFiniteCoordinates)
{
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  constexpr float inf = std::numeric_limits<float>::infinity();
  constexpr size_t numPoints = 200;

  // Runs of a few valid points, and of many:
  for (const size_t skipOneOf : {2, 50})
  {
    CGenericPointsMap src;
    std::vector<size_t> expected;
    for (size_t i = 0; i < numPoints; i++)
    {
      const auto v = static_cast<float>(i);
      if (i % skipOneOf == 0)
      {
        src.insertPointFast(nan, v, v);
        continue;
      }
      expected.push_back(i);
      src.insertPointFast(i % 7 == 1 ? inf : v, i % 7 == 3 ? nan : v, i % 7 == 5 ? nan : v);
    }

    CGenericPointsMap dst;
    dst.insertAnotherMap(&src, CPose3D::Identity());
    ASSERT_EQ(dst.size(), expected.size());
    for (size_t k = 0; k < expected.size(); k++)
    {
      const size_t i = expected[k];
      const auto v = static_cast<float>(i);
      float x = 0;
      float y = 0;
      float z = 0;
      dst.getPointFast(k, x, y, z);
      EXPECT_EQ(x, i % 7 == 1 ? inf : v);
      EXPECT_EQ(std::isnan(y), i % 7 == 3);
      EXPECT_EQ(std::isnan(z), i % 7 == 5);
    }
  }
}

TEST(CGenericPointsMapTests, insertAnotherMapFromItself)
{
  const auto original = mapWithHolesAndAllFieldTypes(5000);

  CGenericPointsMap a;
  a.insertAnotherMap(&original, CPose3D::Identity(), true);
  const CGenericPointsMap valid = a;
  CGenericPointsMap b = a;

  const CPose3D pose(1.0, -2.0, 0.5, 0.3, -0.2, 0.1);
  a.insertAnotherMap(&a, pose);
  b.insertAnotherMap(&valid, pose);

  EXPECT_EQ(a.size(), 2 * valid.size());
  expectSamePoints(a, b);
}

TEST(CGenericPointsMapTests, insertAnotherMapFromItselfInShortRuns)
{
  // Every second point is skipped:
  constexpr size_t numPoints = 5000;
  CGenericPointsMap a;
  a.registerField_float("intensity");
  for (size_t i = 0; i < numPoints; i++)
  {
    const auto v = static_cast<float>(i);
    a.insertPointFast(i % 2 == 0 ? 0.0f : v, 0, 0);
    a.insertPointField_float("intensity", v);
  }
  const CGenericPointsMap original = a;
  CGenericPointsMap b = a;

  const CPose3D pose(1.0, -2.0, 0.5, 0.3, -0.2, 0.1);
  a.insertAnotherMap(&a, pose, true);
  b.insertAnotherMap(&original, pose, true);

  EXPECT_EQ(a.size(), numPoints + numPoints / 2);
  expectSamePoints(a, b);
}

TEST(CSimplePointsMapTests, fuseWithMergesCloseAndAddsNewPoints)
{
  CSimplePointsMap mapA;
  mapA.insertPoint(0.0f, 0.0f, 0.0f);
  mapA.insertPoint(5.0f, 5.0f, 5.0f);

  CSimplePointsMap mapB;
  mapB.insertPoint(0.01f, 0.0f, 0.0f);    // Close to mapA's first point: gets fused.
  mapB.insertPoint(10.0f, 10.0f, 10.0f);  // Far from any point: gets added.

  std::vector<bool> notFused;
  mapA.fuseWith(&mapB, 0.5f, &notFused);

  EXPECT_EQ(mapA.size(), 3u);
  ASSERT_EQ(notFused.size(), 3u);
  // The second original point (5,5,5) was never touched by fusion:
  EXPECT_TRUE(notFused[1]);
}

// ----------------------------------------------------------------------
// Tests for loadFromKittiVelodyneFile() / saveToKittiVelodyneFile().
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, loadFromKittiVelodyneFileNonexistentReturnsFalse)
{
  CSimplePointsMap pts;
  EXPECT_FALSE(pts.loadFromKittiVelodyneFile("/nonexistent_dir_xyz_abc/scan.bin"));
}

TEST(CGenericPointsMapTests, loadFromKittiVelodyneFileTruncatedRecordReturnsFalse)
{
  const std::string file = makeTempFilePath("_truncated.bin");
  {
    std::ofstream ofs(file, std::ios::binary);
    const char garbage[5] = {1, 2, 3, 4, 5};
    ofs.write(garbage, sizeof(garbage));
  }

  CGenericPointsMap pts;
  EXPECT_FALSE(pts.loadFromKittiVelodyneFile(file));

  std::filesystem::remove(file);
}

TEST(CGenericPointsMapTests, kittiVelodyneRoundTrip)
{
  CGenericPointsMap pts;
  pts.registerField_float(CPointsMap::POINT_FIELD_INTENSITY);
  pts.insertPointFast(1.0f, 2.0f, 3.0f);
  pts.insertPointField_float(CPointsMap::POINT_FIELD_INTENSITY, 0.5f);
  pts.insertPointFast(-1.0f, -2.0f, -3.0f);
  pts.insertPointField_float(CPointsMap::POINT_FIELD_INTENSITY, 0.75f);

  // The extension selects the compression:
  const std::vector<std::pair<std::string, mrpt::io::CompressionType>> cases = {
      {    ".bin", mrpt::io::CompressionType::None},
      { ".bin.gz", mrpt::io::CompressionType::Gzip},
      {".bin.zst", mrpt::io::CompressionType::Zstd}
  };

  for (const auto& [extension, compression] : cases)
  {
    const std::string file = makeTempFilePath(extension);
    ASSERT_TRUE(pts.saveToKittiVelodyneFile(file)) << file;
    EXPECT_EQ(mrpt::io::detect_compression(file), compression) << file;
    if (compression == mrpt::io::CompressionType::None)
    {
      // Plain KITTI format: 4 floats per point.
      EXPECT_EQ(std::filesystem::file_size(file), pts.size() * 4 * sizeof(float));
    }

    CGenericPointsMap pts2;
    ASSERT_TRUE(pts2.loadFromKittiVelodyneFile(file)) << file;

    ASSERT_EQ(pts2.size(), pts.size());
    const auto* intensities =
        pts2.getPointsBufferRef_float_field(CPointsMap::POINT_FIELD_INTENSITY);
    ASSERT_TRUE(intensities != nullptr);
    EXPECT_FLOAT_EQ(intensities->at(0), 0.5f);
    EXPECT_FLOAT_EQ(intensities->at(1), 0.75f);

    float x, y, z;
    pts2.getPoint(0, x, y, z);
    EXPECT_FLOAT_EQ(x, 1.0f);
    EXPECT_FLOAT_EQ(y, 2.0f);
    EXPECT_FLOAT_EQ(z, 3.0f);

    std::filesystem::remove(file);
  }
}

TEST(CGenericPointsMapTests, kittiVelodyneLoadsZstdWithPlainExtension)
{
  const std::string file = makeTempFilePath(".bin");
  {
    mrpt::io::CCompressedOutputStream f(
        file, mrpt::io::OpenMode::TRUNCATE,
        mrpt::io::CompressionOptions(mrpt::io::CompressionType::Zstd));
    const float xyzi[4] = {1.0f, 2.0f, 3.0f, 0.5f};
    ASSERT_EQ(f.Write(&xyzi, sizeof(xyzi)), sizeof(xyzi));
  }

  CGenericPointsMap pts;
  ASSERT_TRUE(pts.loadFromKittiVelodyneFile(file));
  ASSERT_EQ(pts.size(), 1U);
  float x, y, z;
  pts.getPoint(0, x, y, z);
  EXPECT_FLOAT_EQ(x, 1.0f);
  EXPECT_FLOAT_EQ(z, 3.0f);

  std::filesystem::remove(file);
}

// ----------------------------------------------------------------------
// Test for PLY import/export round trip through the generic
// PLY_Importer/PLY_Exporter machinery.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, plySaveLoadRoundTrip)
{
  const auto pts0 = load_demo_9pts_map<CSimplePointsMap>();
  const std::string file = makeTempFilePath(".ply");

  ASSERT_TRUE(pts0.saveToPlyFile(file));

  CSimplePointsMap pts1;
  ASSERT_TRUE(pts1.loadFromPlyFile(file));

  ASSERT_EQ(pts1.size(), pts0.size());
  for (size_t i = 0; i < pts1.size(); i++)
  {
    float x, y, z;
    pts1.getPoint(i, x, y, z);
    EXPECT_NEAR(x, demo9_xs[i], 1e-4f);
    EXPECT_NEAR(y, demo9_ys[i], 1e-4f);
    EXPECT_NEAR(z, demo9_zs[i], 1e-4f);
  }

  std::filesystem::remove(file);
}

// ----------------------------------------------------------------------
// Tests for miscellaneous small CPointsMap utility methods.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, getPointFieldNamesFloatExceptXyz)
{
  const CSimplePointsMap pts;
  const auto names = pts.getPointFieldNames_float_except_xyz();
  EXPECT_TRUE(names.empty());
}

TEST(CGenericPointsMapTests, getPointFieldNamesFloatExceptXyz)
{
  CGenericPointsMap pts;
  pts.registerField_float("intensity");
  const auto names = pts.getPointFieldNames_float_except_xyz();
  ASSERT_EQ(names.size(), 1u);
  EXPECT_EQ(names[0], "intensity");
}

TEST(CGenericPointsMapTests, hasColorU8AndF)
{
  CGenericPointsMap pts;
  EXPECT_FALSE(pts.hasColor_u8());
  EXPECT_FALSE(pts.hasColor_f());

  pts.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Ru8);
  pts.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Gu8);
  pts.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Bu8);
  EXPECT_TRUE(pts.hasColor_u8());
  EXPECT_FALSE(pts.hasColor_f());

  pts.registerField_float(CPointsMap::POINT_FIELD_COLOR_Rf);
  pts.registerField_float(CPointsMap::POINT_FIELD_COLOR_Gf);
  pts.registerField_float(CPointsMap::POINT_FIELD_COLOR_Bf);
  EXPECT_TRUE(pts.hasColor_f());
}

TEST(CSimplePointsMapTests, asStringContainsSizeAndFields)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();
  const std::string s = pts.asString();
  EXPECT_NE(s.find("x,y,z"), std::string::npos);
}

TEST(CSimplePointsMapTests, optionsByNameReturnsAllThree)
{
  CSimplePointsMap pts;
  const auto opts = pts.optionsByName();
  EXPECT_EQ(opts.size(), 3u);
  EXPECT_NE(opts.find("insertionOptions"), opts.end());
  EXPECT_NE(opts.find("likelihoodOptions"), opts.end());
  EXPECT_NE(opts.find("renderOptions"), opts.end());
}

TEST(CSimplePointsMapTests, nnPrepareForQueriesDoesNotThrow)
{
  const auto pts = load_demo_9pts_map<CSimplePointsMap>();
  EXPECT_NO_THROW(pts.nn_prepare_for_2d_queries());
  EXPECT_NO_THROW(pts.nn_prepare_for_3d_queries());
  EXPECT_TRUE(pts.nn_has_indices_or_ids());
  EXPECT_EQ(pts.nn_index_count(), demo9_N);
}

// ----------------------------------------------------------------------
// Tests for filter-by-height and also_interpolate insertion behavior,
// exercised through insertObservation() of a 2D range scan.
// ----------------------------------------------------------------------

TEST(CSimplePointsMapTests, heightFilterExcludesOutOfRangePoints)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CSimplePointsMap pnt;
  EXPECT_FALSE(pnt.isFilterByHeightEnabled());

  pnt.enableFilterByHeight(true);
  EXPECT_TRUE(pnt.isFilterByHeightEnabled());

  pnt.setHeightFilterLevels(5.0, 10.0);
  const auto levels = pnt.getHeightFilterLevels();
  EXPECT_DOUBLE_EQ(levels.first, 5.0);
  EXPECT_DOUBLE_EQ(levels.second, 10.0);

  pnt.insertObservation(scan1);

  // All points of this planar scan lie at z=0, outside the [5,10] range:
  EXPECT_EQ(pnt.size(), 0u);
}

TEST(CSimplePointsMapTests, insert2DScanWithInterpolation)
{
  mrpt::obs::CObservation2DRangeScan scan1;
  mrpt::obs::stock_observations::example2DRangeScan(scan1);

  CSimplePointsMap pnt;
  pnt.insertionOptions.also_interpolate = true;
  pnt.insertionOptions.minDistBetweenLaserPoints = 0.01f;
  pnt.insertionOptions.maxDistForInterpolatePoints = 5.0f;

  pnt.insertObservation(scan1);

  // Interpolation may add extra points between consecutive scan readings:
  EXPECT_GE(pnt.size(), 267u);
}

// ----------------------------------------------------------------------
// Tests for the CObservation3DRangeScan overload of loadFromRangeScan()
// (CPointsMap_crtp_common.h), which is not exercised by any 2D-scan test
// above.
// ----------------------------------------------------------------------

namespace
{
mrpt::obs::CObservation3DRangeScan make3DScanWithInvalidPoints()
{
  mrpt::obs::CObservation3DRangeScan obs;
  obs.hasPoints3D = true;
  obs.points3D_x = {1.0f, 0.0f, 2.0f};
  obs.points3D_y = {1.0f, 0.0f, 2.0f};
  obs.points3D_z = {1.0f, 0.0f, 2.0f};  // The 2nd point (0,0,0) is "invalid".
  return obs;
}
}  // namespace

TEST(CSimplePointsMapTests, load3DScanExcludesInvalidPointsByDefault)
{
  CSimplePointsMap pnt;
  pnt.insertionOptions.insertInvalidPoints = false;

  const auto obs = make3DScanWithInvalidPoints();
  pnt.loadFromRangeScan(obs, std::nullopt);

  EXPECT_EQ(pnt.size(), 2u);
}

TEST(CSimplePointsMapTests, load3DScanIncludesInvalidPointsWhenEnabled)
{
  CSimplePointsMap pnt;
  pnt.insertionOptions.insertInvalidPoints = true;

  const auto obs = make3DScanWithInvalidPoints();
  pnt.loadFromRangeScan(obs, std::nullopt);

  EXPECT_EQ(pnt.size(), 3u);
}

TEST(CSimplePointsMapTests, load3DScanWithNoPointsDoesNothing)
{
  CSimplePointsMap pnt;
  mrpt::obs::CObservation3DRangeScan obs;
  obs.hasPoints3D = false;

  pnt.loadFromRangeScan(obs, std::nullopt);
  EXPECT_EQ(pnt.size(), 0u);
}

TEST(CSimplePointsMapTests, reserveAppliesGrowthFactor)
{
  CSimplePointsMap pnt;
  pnt.reserve(100);
  const size_t cap1 = pnt.getPointsBufferRef_x().capacity();
  EXPECT_GE(cap1, 100u);

  pnt.reserve(cap1 + 1);
  const size_t cap2 = pnt.getPointsBufferRef_x().capacity();
  EXPECT_GE(cap2, cap1 * 2);
}

TEST(CSimplePointsMapTests, reserveDoesNotOverAllocateFreshMap)
{
  CSimplePointsMap pnt;
  // On a fresh map (capacity()==0) the requested size must pass through
  // unchanged, so one-shot pre-sizing is not penalized.
  pnt.reserve(1000);
  EXPECT_EQ(pnt.getPointsBufferRef_x().capacity(), 1000u);
}

TEST(CGenericPointsMapTests, reserveAppliesGrowthFactor)
{
  CGenericPointsMap pnt;
  pnt.reserve(100);
  const size_t cap1 = pnt.getPointsBufferRef_x().capacity();
  EXPECT_GE(cap1, 100u);

  pnt.reserve(cap1 + 1);
  const size_t cap2 = pnt.getPointsBufferRef_x().capacity();
  EXPECT_GE(cap2, cap1 * 2);
}

TEST(CGenericPointsMapTests, fieldsKeepTheCapacityOfTheCoordinates)
{
  const auto src = mapWithHolesAndAllFieldTypes(100);

  // Fields registered after reserving room for many points: none of the buffers may be
  // reallocated until there are that many.
  CGenericPointsMap pnt;
  pnt.reserve(10000);
  pnt.insertAnotherMap(&src, CPose3D::Identity());

  const auto* x = pnt.getPointsBufferRef_x().data();
  const auto* intensity = pnt.getPointsBufferRef_float_field("intensity")->data();
  const auto* stamp = pnt.getPointsBufferRef_double_field("stamp")->data();
  const auto* ring = pnt.getPointsBufferRef_uint16_field("ring")->data();
  const auto* tag = pnt.getPointsBufferRef_uint8_field("tag")->data();
  const auto* color = pnt.getPointsBufferRef_uint32_field("color")->data();

  while (pnt.size() + src.size() <= 10000)
  {
    pnt.insertAnotherMap(&src, CPose3D::Identity());
  }
  EXPECT_EQ(x, pnt.getPointsBufferRef_x().data());
  EXPECT_EQ(intensity, pnt.getPointsBufferRef_float_field("intensity")->data());
  EXPECT_EQ(stamp, pnt.getPointsBufferRef_double_field("stamp")->data());
  EXPECT_EQ(ring, pnt.getPointsBufferRef_uint16_field("ring")->data());
  EXPECT_EQ(tag, pnt.getPointsBufferRef_uint8_field("tag")->data());
  EXPECT_EQ(color, pnt.getPointsBufferRef_uint32_field("color")->data());
}

TEST(CGenericPointsMapTests, reserveGrowsEachFieldByItsOwnCapacity)
{
  CGenericPointsMap pnt;
  pnt.reserve(10000);
  pnt.registerField_float("intensity");
  pnt.getPointsBufferRef_float_field("intensity")->shrink_to_fit();

  pnt.reserveField_float("intensity", 100);
  const size_t cap1 = pnt.getPointsBufferRef_float_field("intensity")->capacity();

  // The coordinates have room already, but this field has not:
  pnt.reserve(cap1 + 1);
  EXPECT_GE(pnt.getPointsBufferRef_float_field("intensity")->capacity(), cap1 * 2);
}

TEST(CGenericPointsMapTests, resizeAppliesGrowthFactor)
{
  CGenericPointsMap pnt;
  pnt.resize(100);
  const size_t cap1 = pnt.getPointsBufferRef_x().capacity();
  EXPECT_GE(cap1, 100u);

  pnt.resize(cap1 + 1);
  const size_t cap2 = pnt.getPointsBufferRef_x().capacity();
  EXPECT_GE(cap2, cap1 * 2);
}

TEST(CGenericPointsMapTests, reserveFieldAppliesGrowthFactor)
{
  CGenericPointsMap pnt;
  pnt.registerField_float("intensity");

  pnt.reserveField_float("intensity", 100);
  const size_t cap1 = pnt.getPointsBufferRef_float_field("intensity")->capacity();
  EXPECT_GE(cap1, 100u);

  pnt.reserveField_float("intensity", cap1 + 1);
  const size_t cap2 = pnt.getPointsBufferRef_float_field("intensity")->capacity();
  EXPECT_GE(cap2, cap1 * 2);
}

TEST(CGenericPointsMapTests, resizeFieldAppliesGrowthFactor)
{
  CGenericPointsMap pnt;
  pnt.registerField_float("intensity");

  pnt.resizeField_float("intensity", 100);
  const size_t cap1 = pnt.getPointsBufferRef_float_field("intensity")->capacity();
  EXPECT_GE(cap1, 100u);

  pnt.resizeField_float("intensity", cap1 + 1);
  const size_t cap2 = pnt.getPointsBufferRef_float_field("intensity")->capacity();
  EXPECT_GE(cap2, cap1 * 2);
}
