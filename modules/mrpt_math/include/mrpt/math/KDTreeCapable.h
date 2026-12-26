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
#pragma once

// nanoflann library:
#include <mrpt/core/common.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/math/TPoint2D.h>
#include <mrpt/math/TPoint3D.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <istream>
#include <limits>
#include <memory>  // unique_ptr
#include <mutex>
#include <nanoflann.hpp>
#include <optional>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

// KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex, required to load an
// index without immediately rebuilding it, was added in nanoflann v1.4.3.
// NOTE: nanoflann's own NANOFLANN_VERSION macro was NOT bumped for that
// patch release (v1.4.2 and v1.4.3 both report 0x142), so a version check
// right at that boundary cannot reliably tell them apart. Gate on a higher,
// unambiguous threshold instead, at the cost of also disabling save/load on
// the (rare) exact v1.4.3 release.
#define MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD (NANOFLANN_VERSION >= 0x150)

/** Feature-detection macro for the `mrpt::math::KDTreeCapable` KD-tree index
 *  save/load API (`kdtree_save_index_2D()`/`kdtree_load_index_2D()` and their 3D
 *  counterparts). Downstream code that must build against both this and older
 *  MRPT versions can `#if defined(MRPT_HAS_KDTREE_SAVE_LOAD_INDEX)`.
 *  Only defined when the underlying nanoflann version actually supports it
 *  (see MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD); on older nanoflann versions the
 *  save/load methods still exist but throw `std::runtime_error` at runtime. */
#if MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD
#define MRPT_HAS_KDTREE_SAVE_LOAD_INDEX 1
#endif

/** Feature-detection macro for `mrpt::math::KDTreeCapable::kdtree_disable()`,
 *  the opt-out that lets a derived class declare this base class' cached
 *  index unsupported for it. Downstream code that must build against both this
 *  and older MRPT versions can `#if defined(MRPT_HAS_KDTREE_CAPABLE_DISABLE)`.
 */
#define MRPT_HAS_KDTREE_CAPABLE_DISABLE 1

// Smooth transition to nanoflann>=1.5.0 for older versions:
namespace nanoflann
{
#if NANOFLANN_VERSION < 0x150
template <typename T1, typename T2>
using ResultItem = std::pair<T1, T2>;
#endif
}  // namespace nanoflann

namespace mrpt::math
{
/** \addtogroup kdtree_grp KD-Trees
 *  \ingroup mrpt_math_grp
 *  @{ */

namespace internal
{
/** The points that a KDTreeCapable is building an index with, or nullptr. One for each thread,
 * since others may use the same cloud at once, also to make their own indexes with nanoflann. */
template <class BuildData>
BuildData*& currentKDTreeBuild()
{
  thread_local BuildData* current = nullptr;
  return current;
}
}  // namespace internal

/** Adaptor class providing Nearest Neighbor (NN) search via `nanoflann`,
 * making use of the CRTP design pattern.
 *
 * Derived classes must call `kdtree_mark_as_outdated()` when data points change
 * to mark the cached KD-tree (an "index") as invalid, and they must also
 * implement the following interface (note that these are *not* virtual
 * functions due to the usage of CRTP):
 *
 *  \code
 *   // Must return the number of data points
 *   size_t kdtree_get_point_count() const { ... }
 *
 *   // Returns the distance between the vector "p1[0:size-1]" and the data
 * point with index "idx_p2" stored in the class:
 *   float kdtree_distance(
 *     const float *p1, const size_t idx_p2,size_t size) const { ... }
 *
 *   // Returns the dim'th component of the idx'th point in the class:
 *   num_t kdtree_get_pt(const size_t idx, int dim) const { ... }
 *  \endcode
 *
 * Do not implement `kdtree_get_bbox()`, which was also part of the interface in
 * older versions. Classes that still have it work as they did then, i.e. their
 * points must have finite coordinates.
 *
 * The KD-tree index will be built on demand only upon call of any of the query
 * methods provided by this class.
 *
 * One 2D and one 3D KD-tree are cached independently, so queries of both
 * dimensionalities can be mixed. Both are discarded when the derived class
 * calls `kdtree_mark_as_outdated()`.
 *
 * \note Points with any coordinate that is NaN or infinite are left out of the
 * index, so searches never return them. The rest of points keep their indices.
 * Only the first two coordinates count for the 2D index. If there are points but
 * none is valid, the searches of N points and those within a radius find nothing,
 * and those of the closest one or two throw, as they do in an empty cloud.
 *
 * \note The k-NN query methods return squared distances as `float`, and
 * currently only compile for `num_t=float`.
 *
 * \sa See some of the derived classes for example implementations. See also
 * the documentation of nanoflann
 */
template <
    class Derived,
    typename num_t = float,
    typename metric_t = nanoflann::L2_Simple_Adaptor<num_t, Derived>>
class KDTreeCapable
{
 public:
  // Types ---------------
  using self_t = KDTreeCapable<Derived, num_t, metric_t>;
  // ---------------------

  /// Constructor
  KDTreeCapable() = default;
  /** Copy constructor: the cached index is NOT copied (it will be rebuilt on
   *  demand). A kdtree_disable() opt-out is inherited from the source, but
   *  never undone: see operator=(). */
  KDTreeCapable(const KDTreeCapable& o) : m_kdtree_disabled_reason(o.m_kdtree_disabled_reason) {}
  /** Copy assignment: as the copy constructor, and note that the
   *  kdtree_disable() opt-out is *sticky*. Assigning from an object whose
   *  index is enabled does NOT re-enable ours: an index a class declared
   *  unsupported for itself must never come back to life through an
   *  assignment. \sa kdtree_disable() */
  KDTreeCapable& operator=(const KDTreeCapable& o)
  {
    if (m_kdtree_disabled_reason.empty())
    {
      m_kdtree_disabled_reason = o.m_kdtree_disabled_reason;
    }
    kdtree_mark_as_outdated();
    return *this;
  }

  /// CRTP helper method
  const Derived& derived() const { return *static_cast<const Derived*>(this); }
  /// CRTP helper method
  Derived& derived() { return *static_cast<Derived*>(this); }
  struct TKDTreeSearchParams
  {
    TKDTreeSearchParams() = default;
    /** Max points per leaf */
    size_t leaf_max_size = 10;
  };

  /** Parameters to tune KD-tree searches. Refer to nanoflann docs.
   */
  TKDTreeSearchParams kdtree_search_params;

  /** @name Public utility methods to query the KD-tree
    @{ */

  /** KD Tree-based search for the closest point (only ONE) to some given 2D
   * coordinates.
   * This method automatically builds the KD-tree index when:
   *	- It is called for the first time
   *	- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param out_x The X coordinate of the found closest correspondence.
   * \param out_y The Y coordinate of the found closest correspondence.
   * \param out_dist_sqr The square distance between the query and the
   *returned point.
   *
   * \return The index of the closest point in the map array.
   *  \sa kdTreeClosestPoint3D, kdTreeTwoClosestPoint2D
   */
  size_t kdTreeClosestPoint2D(
      float x0, float y0, float& out_x, float& out_y, float& out_dist_sqr) const
  {
    MRPT_START
    rebuild_kdTree_2D();  // First: Create the 2D KD-Tree if required
    if (!m_kdtree2d_data.index)
    {
      THROW_EXCEPTION("There are no points in the KD-tree.");
    }

    const size_t knn = 1;  // Number of points to retrieve
    size_t ret_index;
    nanoflann::KNNResultSet<num_t> resultSet(knn);
    resultSet.init(&ret_index, &out_dist_sqr);

    const std::array<num_t, 2> query_point{
        {x0, y0}
    };
    m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});

    // Copy output to user vars:
    out_x = derived().kdtree_get_pt(ret_index, 0);
    out_y = derived().kdtree_get_pt(ret_index, 1);

    return ret_index;
    MRPT_END
  }

  /// \overload
  size_t kdTreeClosestPoint2D(float x0, float y0, float& out_dist_sqr) const
  {
    MRPT_START
    rebuild_kdTree_2D();  // First: Create the 2D KD-Tree if required
    if (!m_kdtree2d_data.index)
    {
      THROW_EXCEPTION("There are no points in the KD-tree.");
    }

    const size_t knn = 1;  // Number of points to retrieve
    size_t ret_index;
    nanoflann::KNNResultSet<num_t> resultSet(knn);
    resultSet.init(&ret_index, &out_dist_sqr);

    const std::array<num_t, 2> query_point{
        {x0, y0}
    };
    m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});

    return ret_index;
    MRPT_END
  }

  /// \overload
  size_t kdTreeClosestPoint2D(const TPoint2D& p0, TPoint2D& pOut, float& outDistSqr) const
  {
    float dmy1, dmy2;
    size_t res = kdTreeClosestPoint2D(d2f(p0.x), d2f(p0.y), dmy1, dmy2, outDistSqr);
    pOut.x = static_cast<double>(dmy1);
    pOut.y = static_cast<double>(dmy2);
    return res;
  }

  /** Like kdTreeClosestPoint2D, but just return the square error from some
   * point to its closest neighbor.
   */
  float kdTreeClosestPoint2DsqrError(float x0, float y0) const
  {
    float closerx, closery, closer_dist;
    kdTreeClosestPoint2D(x0, y0, closerx, closery, closer_dist);
    return closer_dist;
  }

  float kdTreeClosestPoint2DsqrError(const TPoint2D& p0) const
  {
    return kdTreeClosestPoint2DsqrError(d2f(p0.x), d2f(p0.y));
  }

  /** KD Tree-based search for the TWO closest point to some given 2D
   *coordinates.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param out_x1 The X coordinate of the first correspondence.
   * \param out_y1 The Y coordinate of the first correspondence.
   * \param out_x2 The X coordinate of the second correspondence.
   * \param out_y2 The Y coordinate of the second correspondence.
   * \param out_dist_sqr1 The square distance between the query and the first
   *returned point.
   * \param out_dist_sqr2 The square distance between the query and the
   *second returned point.
   *
   *  \sa kdTreeClosestPoint2D
   */
  void kdTreeTwoClosestPoint2D(
      float x0,
      float y0,
      float& out_x1,
      float& out_y1,
      float& out_x2,
      float& out_y2,
      float& out_dist_sqr1,
      float& out_dist_sqr2) const
  {
    MRPT_START
    rebuild_kdTree_2D();  // First: Create the 2D KD-Tree if required
    if (!m_kdtree2d_data.index)
    {
      THROW_EXCEPTION("There are no points in the KD-tree.");
    }

    const size_t knn = 2;  // Number of points to retrieve
    size_t ret_indexes[2];
    float ret_sqdist[2];
    nanoflann::KNNResultSet<num_t> resultSet(knn);
    resultSet.init(&ret_indexes[0], &ret_sqdist[0]);

    const std::array<num_t, 2> query_point{
        {x0, y0}
    };
    m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});
    if (resultSet.size() < knn)
    {
      THROW_EXCEPTION("kdTreeTwoClosestPoint2D() requires at least two points.");
    }

    // Copy output to user vars:
    out_x1 = derived().kdtree_get_pt(ret_indexes[0], 0);
    out_y1 = derived().kdtree_get_pt(ret_indexes[0], 1);
    out_dist_sqr1 = ret_sqdist[0];

    out_x2 = derived().kdtree_get_pt(ret_indexes[1], 0);
    out_y2 = derived().kdtree_get_pt(ret_indexes[1], 1);
    out_dist_sqr2 = ret_sqdist[1];

    MRPT_END
  }

  void kdTreeTwoClosestPoint2D(
      const TPoint2D& p0,
      TPoint2D& pOut1,
      TPoint2D& pOut2,
      float& outDistSqr1,
      float& outDistSqr2) const
  {
    float dmy1, dmy2, dmy3, dmy4;
    kdTreeTwoClosestPoint2D(
        static_cast<num_t>(p0.x), static_cast<num_t>(p0.y), dmy1, dmy2, dmy3, dmy4, outDistSqr1,
        outDistSqr2);
    pOut1.x = static_cast<double>(dmy1);
    pOut1.y = static_cast<double>(dmy2);
    pOut2.x = static_cast<double>(dmy3);
    pOut2.y = static_cast<double>(dmy4);
  }

  /** KD Tree-based search for the N closest point to some given 2D
   *coordinates.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param knn The number of closest points to search.
   * \param out_x The vector containing the X coordinates of the
   *correspondences.
   * \param out_y The vector containing the Y coordinates of the
   *correspondences.
   * \param out_dist_sqr The vector containing the square distance between
   *the query and the returned points.
   * \param maximumSearchDistanceSqr If provided, only NN up to that given
   *squared distance will be returned.
   *
   * \return The list of indices
   *  \sa kdTreeClosestPoint2D
   *  \sa kdTreeTwoClosestPoint2D
   */
  std::vector<size_t> kdTreeNClosestPoint2D(
      float x0,
      float y0,
      size_t knn,
      std::vector<float>& out_x,
      std::vector<float>& out_y,
      std::vector<float>& out_dist_sqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    MRPT_START
    rebuild_kdTree_2D();  // First: Create the 2D KD-Tree if required
    if (knn == 0 || !m_kdtree2d_data.index)
    {
      if (!m_kdtree2d_data.m_num_points)
      {
        THROW_EXCEPTION("There are no points in the KD-tree.");
      }
      out_x.clear();
      out_y.clear();
      out_dist_sqr.clear();
      return {};
    }
    std::vector<size_t> ret_indexes(knn);
    out_x.resize(knn);
    out_y.resize(knn);
    out_dist_sqr.resize(knn);

    const std::array<num_t, 2> query_point{
        {x0, y0}
    };

    if (!maximumSearchDistanceSqr.has_value())
    {
      nanoflann::KNNResultSet<num_t> resultSet(knn);
      resultSet.init(&ret_indexes[0], &out_dist_sqr[0]);

      m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});
      ret_indexes.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
    }
    else
    {
#if NANOFLANN_VERSION >= 0x151
      nanoflann::RKNNResultSet<num_t> resultSet(knn, *maximumSearchDistanceSqr);
      resultSet.init(&ret_indexes[0], &out_dist_sqr[0]);

      m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});
      ret_indexes.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
#else
      THROW_EXCEPTION("RKNN search requires nanoflann>=1.5.1");
#endif
    }

    // Fewer than knn points may be returned (a small cloud, or a
    // radius-limited search):
    out_x.resize(ret_indexes.size());
    out_y.resize(ret_indexes.size());

    for (size_t i = 0; i < ret_indexes.size(); i++)
    {
      out_x[i] = derived().kdtree_get_pt(ret_indexes[i], 0);
      out_y[i] = derived().kdtree_get_pt(ret_indexes[i], 1);
    }
    return ret_indexes;
    MRPT_END
  }

  std::vector<size_t> kdTreeNClosestPoint2D(
      const TPoint2D& p0,
      size_t N,
      std::vector<TPoint2D>& pOut,
      std::vector<float>& outDistSqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    std::vector<float> dmy1, dmy2;
    std::vector<size_t> res = kdTreeNClosestPoint2D(
        d2f(p0.x), d2f(p0.y), N, dmy1, dmy2, outDistSqr, maximumSearchDistanceSqr);
    pOut.resize(dmy1.size());
    for (size_t i = 0; i < dmy1.size(); i++)
    {
      pOut[i].x = static_cast<double>(dmy1[i]);
      pOut[i].y = static_cast<double>(dmy2[i]);
    }
    return res;
  }

  /** KD Tree-based search for the N closest point to some given 2D
   *coordinates and returns their indexes.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param knn The number of closest points to search.
   * \param out_idx The indexes of the found closest correspondence.
   * \param out_dist_sqr The square distance between the query and the
   *returned point.
   * \param maximumSearchDistanceSqr If provided, only NN up to that given
   *squared distance will be returned.
   *
   *  \sa kdTreeClosestPoint2D
   */
  void kdTreeNClosestPoint2DIdx(
      float x0,
      float y0,
      size_t knn,
      std::vector<size_t>& out_idx,
      std::vector<float>& out_dist_sqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    MRPT_START
    rebuild_kdTree_2D();  // First: Create the 2D KD-Tree if required
    if (knn == 0 || !m_kdtree2d_data.index)
    {
      if (!m_kdtree2d_data.m_num_points)
      {
        THROW_EXCEPTION("There are no points in the KD-tree.");
      }
      out_idx.clear();
      out_dist_sqr.clear();
      return;
    }
    out_idx.resize(knn);
    out_dist_sqr.resize(knn);
    const std::array<num_t, 2> query_point{
        {x0, y0}
    };

    if (!maximumSearchDistanceSqr.has_value())
    {
      nanoflann::KNNResultSet<num_t> resultSet(knn);
      resultSet.init(&out_idx[0], &out_dist_sqr[0]);

      m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});
      out_idx.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
    }
    else
    {
#if NANOFLANN_VERSION >= 0x151
      nanoflann::RKNNResultSet<num_t> resultSet(knn, *maximumSearchDistanceSqr);
      resultSet.init(&out_idx[0], &out_dist_sqr[0]);

      m_kdtree2d_data.index->findNeighbors(resultSet, &query_point[0], {});
      out_idx.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
#else
      THROW_EXCEPTION("RKNN search requires nanoflann>=1.5.1");
#endif
    }

    MRPT_END
  }

  void kdTreeNClosestPoint2DIdx(
      const TPoint2D& p0,
      size_t N,
      std::vector<size_t>& outIdx,
      std::vector<float>& outDistSqr) const
  {
    return kdTreeNClosestPoint2DIdx(d2f(p0.x), d2f(p0.y), N, outIdx, outDistSqr);
  }

  /** KD Tree-based search for the closest point (only ONE) to some given 3D
   *coordinates.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param z0  The Z coordinate of the query.
   * \param out_x The X coordinate of the found closest correspondence.
   * \param out_y The Y coordinate of the found closest correspondence.
   * \param out_z The Z coordinate of the found closest correspondence.
   * \param out_dist_sqr The square distance between the query and the
   *returned point.
   *
   * \return The index of the closest point in the map array.
   *  \sa kdTreeClosestPoint2D
   */
  size_t kdTreeClosestPoint3D(
      float x0, float y0, float z0, float& out_x, float& out_y, float& out_z, float& out_dist_sqr)
      const
  {
    MRPT_START
    rebuild_kdTree_3D();  // First: Create the 3D KD-Tree if required
    if (!m_kdtree3d_data.index)
    {
      THROW_EXCEPTION("There are no points in the KD-tree.");
    }

    const size_t knn = 1;  // Number of points to retrieve
    size_t ret_index;
    nanoflann::KNNResultSet<num_t> resultSet(knn);
    resultSet.init(&ret_index, &out_dist_sqr);

    const std::array<num_t, 3> query_point{
        {x0, y0, z0}
    };
    m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});

    // Copy output to user vars:
    out_x = derived().kdtree_get_pt(ret_index, 0);
    out_y = derived().kdtree_get_pt(ret_index, 1);
    out_z = derived().kdtree_get_pt(ret_index, 2);

    return ret_index;
    MRPT_END
  }

  /// \overload
  size_t kdTreeClosestPoint3D(float x0, float y0, float z0, float& out_dist_sqr) const
  {
    MRPT_START
    rebuild_kdTree_3D();  // First: Create the 3D KD-Tree if required
    if (!m_kdtree3d_data.index)
    {
      THROW_EXCEPTION("There are no points in the KD-tree.");
    }

    const size_t knn = 1;  // Number of points to retrieve
    size_t ret_index;
    nanoflann::KNNResultSet<num_t> resultSet(knn);
    resultSet.init(&ret_index, &out_dist_sqr);

    const std::array<num_t, 3> query_point{
        {x0, y0, z0}
    };
    m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});

    return ret_index;
    MRPT_END
  }

  /// \overload
  size_t kdTreeClosestPoint3D(const TPoint3D& p0, TPoint3D& pOut, float& outDistSqr) const
  {
    float dmy1, dmy2, dmy3;
    size_t res =
        kdTreeClosestPoint3D(d2f(p0.x), d2f(p0.y), d2f(p0.z), dmy1, dmy2, dmy3, outDistSqr);
    pOut.x = static_cast<double>(dmy1);
    pOut.y = static_cast<double>(dmy2);
    pOut.z = static_cast<double>(dmy3);
    return res;
  }

  /** KD Tree-based search for the N closest points to some given 3D
   *coordinates.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param z0  The Z coordinate of the query.
   * \param knn The number of closest points to search.
   * \param out_x The vector containing the X coordinates of the
   *correspondences.
   * \param out_y The vector containing the Y coordinates of the
   *correspondences.
   * \param out_z The vector containing the Z coordinates of the
   *correspondences.
   * \param out_dist_sqr The vector containing the square distance between
   *the query and the returned points.
   * \param maximumSearchDistanceSqr If provided, only NN up to that given
   *squared distance will be returned.
   *
   *  \sa kdTreeNClosestPoint2D
   */
  void kdTreeNClosestPoint3D(
      float x0,
      float y0,
      float z0,
      size_t knn,
      std::vector<float>& out_x,
      std::vector<float>& out_y,
      std::vector<float>& out_z,
      std::vector<float>& out_dist_sqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    MRPT_START
    rebuild_kdTree_3D();  // First: Create the 3D KD-Tree if required
    if (knn == 0 || !m_kdtree3d_data.index)
    {
      if (!m_kdtree3d_data.m_num_points)
      {
        THROW_EXCEPTION("There are no points in the KD-tree.");
      }
      out_x.clear();
      out_y.clear();
      out_z.clear();
      out_dist_sqr.clear();
      return;
    }
    std::vector<size_t> ret_indexes(knn);
    out_x.resize(knn);
    out_y.resize(knn);
    out_z.resize(knn);
    out_dist_sqr.resize(knn);
    const std::array<num_t, 3> query_point{
        {x0, y0, z0}
    };

    if (!maximumSearchDistanceSqr.has_value())
    {
      nanoflann::KNNResultSet<num_t> resultSet(knn);
      resultSet.init(&ret_indexes[0], &out_dist_sqr[0]);
      m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});
      ret_indexes.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
    }
    else
    {
#if NANOFLANN_VERSION >= 0x151
      nanoflann::RKNNResultSet<num_t> resultSet(knn, *maximumSearchDistanceSqr);
      resultSet.init(&ret_indexes[0], &out_dist_sqr[0]);
      m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});
      ret_indexes.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
#else
      THROW_EXCEPTION("RKNN search requires nanoflann>=1.5.1");
#endif
    }

    // Fewer than knn points may be returned (a small cloud, or a
    // radius-limited search):
    out_x.resize(ret_indexes.size());
    out_y.resize(ret_indexes.size());
    out_z.resize(ret_indexes.size());

    for (size_t i = 0; i < ret_indexes.size(); i++)
    {
      out_x[i] = derived().kdtree_get_pt(ret_indexes[i], 0);
      out_y[i] = derived().kdtree_get_pt(ret_indexes[i], 1);
      out_z[i] = derived().kdtree_get_pt(ret_indexes[i], 2);
    }
    MRPT_END
  }

  /** KD Tree-based search for the N closest points to some given 3D
   *coordinates.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param z0  The Z coordinate of the query.
   * \param knn The number of closest points to search.
   * \param out_x The vector containing the X coordinates of the
   *correspondences.
   * \param out_y The vector containing the Y coordinates of the
   *correspondences.
   * \param out_z The vector containing the Z coordinates of the
   *correspondences.
   * \param out_idx The vector containing the indexes of the correspondences.
   * \param out_dist_sqr The vector containing the square distance between
   *the query and the returned points.
   *
   *  \sa kdTreeNClosestPoint2D
   */
  void kdTreeNClosestPoint3DWithIdx(
      float x0,
      float y0,
      float z0,
      size_t knn,
      std::vector<float>& out_x,
      std::vector<float>& out_y,
      std::vector<float>& out_z,
      std::vector<size_t>& out_idx,
      std::vector<float>& out_dist_sqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    MRPT_START
    rebuild_kdTree_3D();  // First: Create the 3D KD-Tree if required
    if (knn == 0 || !m_kdtree3d_data.index)
    {
      if (!m_kdtree3d_data.m_num_points)
      {
        THROW_EXCEPTION("There are no points in the KD-tree.");
      }
      out_x.clear();
      out_y.clear();
      out_z.clear();
      out_idx.clear();
      out_dist_sqr.clear();
      return;
    }
    out_x.resize(knn);
    out_y.resize(knn);
    out_z.resize(knn);
    out_idx.resize(knn);
    out_dist_sqr.resize(knn);
    const std::array<num_t, 3> query_point{
        {x0, y0, z0}
    };

    if (!maximumSearchDistanceSqr.has_value())
    {
      nanoflann::KNNResultSet<num_t> resultSet(knn);
      resultSet.init(&out_idx[0], &out_dist_sqr[0]);

      m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});
      out_idx.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
    }
    else
    {
#if NANOFLANN_VERSION >= 0x151
      nanoflann::RKNNResultSet<num_t> resultSet(knn, *maximumSearchDistanceSqr);
      resultSet.init(&out_idx[0], &out_dist_sqr[0]);
      m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});
      out_idx.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
#else
      THROW_EXCEPTION("RKNN search requires nanoflann>=1.5.1");
#endif
    }

    // Fewer than knn points may be returned (a small cloud, or a
    // radius-limited search):
    out_x.resize(out_idx.size());
    out_y.resize(out_idx.size());
    out_z.resize(out_idx.size());

    for (size_t i = 0; i < out_idx.size(); i++)
    {
      out_x[i] = derived().kdtree_get_pt(out_idx[i], 0);
      out_y[i] = derived().kdtree_get_pt(out_idx[i], 1);
      out_z[i] = derived().kdtree_get_pt(out_idx[i], 2);
    }
    MRPT_END
  }

  void kdTreeNClosestPoint3D(
      const TPoint3D& p0,
      size_t N,
      std::vector<TPoint3D>& pOut,
      std::vector<float>& outDistSqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    std::vector<float> dmy1, dmy2, dmy3;
    kdTreeNClosestPoint3D(
        d2f(p0.x), d2f(p0.y), d2f(p0.z), N, dmy1, dmy2, dmy3, outDistSqr, maximumSearchDistanceSqr);
    pOut.resize(dmy1.size());
    for (size_t i = 0; i < dmy1.size(); i++)
    {
      pOut[i].x = static_cast<double>(dmy1[i]);
      pOut[i].y = static_cast<double>(dmy2[i]);
      pOut[i].z = static_cast<double>(dmy3[i]);
    }
  }

  /** KD Tree-based search for all the points within a given radius of some 3D
   *point.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param z0  The Z coordinate of the query.
   * \param maxRadiusSqr The square of the desired search radius.
   * \param out_indices_dist The output list, with pairs of indices/squared
   *distances for the found correspondences.
   * \return Number of found points.
   *
   *  \sa kdTreeRadiusSearch2D, kdTreeNClosestPoint3DIdx
   */
  size_t kdTreeRadiusSearch3D(
      const num_t x0,
      const num_t y0,
      const num_t z0,
      const num_t maxRadiusSqr,
      std::vector<nanoflann::ResultItem<size_t, num_t>>& out_indices_dist) const
  {
    MRPT_START
    rebuild_kdTree_3D();  // First: Create the 3D KD-Tree if required
    out_indices_dist.clear();
    if (m_kdtree3d_data.index)
    {
      const num_t xyz[3] = {x0, y0, z0};
      (void)m_kdtree3d_data.index->radiusSearch(&xyz[0], maxRadiusSqr, out_indices_dist, {});
    }
    return out_indices_dist.size();
    MRPT_END
  }

  /** KD Tree-based search for all the points within a given radius of some 2D
   *point.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param maxRadiusSqr The square of the desired search radius.
   * \param out_indices_dist The output list, with pairs of indices/squared
   *distances for the found correspondences.
   * \return Number of found points.
   *
   *  \sa kdTreeRadiusSearch3D, kdTreeNClosestPoint2DIdx
   */
  size_t kdTreeRadiusSearch2D(
      const num_t x0,
      const num_t y0,
      const num_t maxRadiusSqr,
      std::vector<nanoflann::ResultItem<size_t, num_t>>& out_indices_dist) const
  {
    MRPT_START
    rebuild_kdTree_2D();  // First: Create the 2D KD-Tree if required
    out_indices_dist.clear();
    if (m_kdtree2d_data.index)
    {
      const num_t xyz[2] = {x0, y0};
      (void)m_kdtree2d_data.index->radiusSearch(&xyz[0], maxRadiusSqr, out_indices_dist, {});
    }
    return out_indices_dist.size();
    MRPT_END
  }

  /** KD Tree-based search for the N closest point to some given 3D
   *coordinates and returns their indexes.
   *  This method automatically builds the KD-tree index when:
   *		- It is called for the first time
   *		- The map has changed
   *
   * \param x0  The X coordinate of the query.
   * \param y0  The Y coordinate of the query.
   * \param z0  The Z coordinate of the query.
   * \param knn The number of closest points to search.
   * \param out_idx The indexes of the found closest correspondence.
   * \param out_dist_sqr The square distance between the query and the
   *returned point.
   *
   *  \sa kdTreeClosestPoint2D,  kdTreeRadiusSearch3D
   */
  void kdTreeNClosestPoint3DIdx(
      float x0,
      float y0,
      float z0,
      size_t knn,
      std::vector<size_t>& out_idx,
      std::vector<float>& out_dist_sqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    MRPT_START
    rebuild_kdTree_3D();  // First: Create the 3D KD-Tree if required
    if (knn == 0 || !m_kdtree3d_data.index)
    {
      if (!m_kdtree3d_data.m_num_points)
      {
        THROW_EXCEPTION("There are no points in the KD-tree.");
      }
      out_idx.clear();
      out_dist_sqr.clear();
      return;
    }
    out_idx.resize(knn);
    out_dist_sqr.resize(knn);
    const std::array<num_t, 3> query_point{
        {x0, y0, z0}
    };

    if (!maximumSearchDistanceSqr.has_value())
    {
      nanoflann::KNNResultSet<num_t> resultSet(knn);
      resultSet.init(&out_idx[0], &out_dist_sqr[0]);
      m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});
      out_idx.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
    }
    else
    {
#if NANOFLANN_VERSION >= 0x151
      nanoflann::RKNNResultSet<num_t> resultSet(knn, *maximumSearchDistanceSqr);
      resultSet.init(&out_idx[0], &out_dist_sqr[0]);
      m_kdtree3d_data.index->findNeighbors(resultSet, &query_point[0], {});
      out_idx.resize(resultSet.size());
      out_dist_sqr.resize(resultSet.size());
#else
      THROW_EXCEPTION("RKNN search requires nanoflann>=1.5.1");
#endif
    }

    MRPT_END
  }

  void kdTreeNClosestPoint3DIdx(
      const TPoint3D& p0,
      size_t N,
      std::vector<size_t>& outIdx,
      std::vector<float>& outDistSqr,
      const std::optional<float>& maximumSearchDistanceSqr = std::nullopt) const
  {
    kdTreeNClosestPoint3DIdx(
        d2f(p0.x), d2f(p0.y), d2f(p0.z), N, outIdx, outDistSqr, maximumSearchDistanceSqr);
  }

  void kdTreeEnsureIndexBuilt3D() { rebuild_kdTree_3D(); }
  void kdTreeEnsureIndexBuilt2D() { rebuild_kdTree_2D(); }

  /** nanoflann calls this while it builds the index. It is what leaves out the points that are not
   *  valid, so derived classes should not have another method with this name. */
  template <class BBOX>
  bool kdtree_get_bbox(BBOX& bb) const
  {
    return bb.size() == 2 ? TKDTreeDataHolder<2>::useValidPoints(bb)
                          : TKDTreeDataHolder<3>::useValidPoints(bb);
  }

  /** @name KD-tree index (de)serialization
   *  @{ */

  /** Serializes the current 3D KD-tree index into the given binary stream,
   *  building it first if needed. Returns `false` (writing nothing) if the map
   *  has no points.
   *
   *  IMPORTANT: only the tree *topology* is written, NOT the point data. To
   *  restore it later, first load the points so that `kdtree_get_point_count()`
   *  and `kdtree_get_pt()` return the identical dataset, then call
   *  `kdtree_load_index_3D()`. A point-count header is written so that
   *  `kdtree_load_index_3D()` can detect a mismatched dataset.
   *
   *  The typical use case is caching the (costly to build) index alongside a
   *  serialized point cloud, so it does not have to be rebuilt on load.
   *
   *  Requires nanoflann >= v1.5.0; throws `std::runtime_error` otherwise.
   *  \sa kdtree_load_index_3D */
  bool kdtree_save_index_3D([[maybe_unused]] std::ostream& out) const
  {
#if MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD
    rebuild_kdTree_3D();  // ensure it is built (locks/unlocks internally)
    std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    if (!m_kdtree3d_data.index) return false;  // no points: nothing to save
    const uint64_t n = m_kdtree3d_data.m_num_points;
    out.write(reinterpret_cast<const char*>(&n), sizeof(n));
    ASSERTMSG_(
        static_cast<bool>(out), "kdtree_save_index_3D(): failed to write point-count header.");
    m_kdtree3d_data.index->saveIndex(out);
    ASSERTMSG_(static_cast<bool>(out), "kdtree_save_index_3D(): failed to write serialized index.");
    return true;
#else
    THROW_EXCEPTION("kdtree_save_index_3D() requires nanoflann >= v1.5.0.");
#endif
  }

  /** Restores a 3D KD-tree index previously written by `kdtree_save_index_3D()`,
   *  avoiding the (costly) rebuild that would otherwise happen on the next query.
   *
   *  The associated points MUST already be present and identical to those used
   *  when the index was saved; this is verified against the stored point-count
   *  header (throws `std::runtime_error` on mismatch). On success the index is
   *  marked up-to-date and will NOT be rebuilt on the next query, until the
   *  derived class calls `kdtree_mark_as_outdated()` (e.g. if points change).
   *
   *  Requires nanoflann >= v1.5.0; throws `std::runtime_error` otherwise.
   *  \sa kdtree_save_index_3D */
  void kdtree_load_index_3D([[maybe_unused]] std::istream& in) const
  {
    kdtree_assert_enabled();
#if MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD
    using tree3d_t = typename TKDTreeDataHolder<3>::kdtree_index_t;

    const size_t N = derived().kdtree_get_point_count();

    uint64_t savedN = 0;
    in.read(reinterpret_cast<char*>(&savedN), sizeof(savedN));
    ASSERTMSG_(static_cast<bool>(in), "kdtree_load_index_3D(): failed to read point-count header.");
    ASSERTMSG_(
        savedN == static_cast<uint64_t>(N),
        mrpt::format(
            "kdtree_load_index_3D(): saved index point count (%llu) does not "
            "match the currently loaded points (%zu). The points must be "
            "restored before loading the index.",
            static_cast<unsigned long long>(savedN), N));

    // Build the new index into a local variable first, so the object is only
    // mutated once the load is known to have succeeded (a failed read must
    // never leave the cached trees cleared but "up-to-date").
    std::unique_ptr<tree3d_t> newIndex;
    if (N)
    {
      // SkipInitialBuildIndex: construct the index WITHOUT building it, since
      // loadIndex() below installs the deserialized tree instead.
      newIndex = std::make_unique<tree3d_t>(
          derived(), nanoflann::KDTreeSingleIndexAdaptorParams(
                         kdtree_search_params.leaf_max_size,
                         nanoflann::KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
      newIndex->loadIndex(in);
      ASSERTMSG_(static_cast<bool>(in), "kdtree_load_index_3D(): failed to read serialized index.");
    }

    std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    m_kdtree2d_data.clear();
    m_kdtree3d_data.clear();
    m_kdtree3d_data.m_num_points = N;
    m_kdtree3d_data.index = std::move(newIndex);
    if (N != 0)
    {
      m_kdtree3d_data.isBuilt = true;
    }
    else
    {
      m_kdtree3d_data.sizeOfEmptyCloud = 0;
    }
    m_kdtree_is_uptodate = true;
#else
    THROW_EXCEPTION("kdtree_load_index_3D() requires nanoflann >= v1.5.0.");
#endif
  }

  /** 2D counterpart of kdtree_save_index_3D(). Requires nanoflann >= v1.5.0;
   *  throws `std::runtime_error` otherwise. \sa kdtree_load_index_2D */
  bool kdtree_save_index_2D([[maybe_unused]] std::ostream& out) const
  {
#if MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD
    rebuild_kdTree_2D();  // ensure it is built (locks/unlocks internally)
    std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    if (!m_kdtree2d_data.index) return false;  // no points: nothing to save
    const uint64_t n = m_kdtree2d_data.m_num_points;
    out.write(reinterpret_cast<const char*>(&n), sizeof(n));
    ASSERTMSG_(
        static_cast<bool>(out), "kdtree_save_index_2D(): failed to write point-count header.");
    m_kdtree2d_data.index->saveIndex(out);
    ASSERTMSG_(static_cast<bool>(out), "kdtree_save_index_2D(): failed to write serialized index.");
    return true;
#else
    THROW_EXCEPTION("kdtree_save_index_2D() requires nanoflann >= v1.5.0.");
#endif
  }

  /** 2D counterpart of kdtree_load_index_3D(). Requires nanoflann >= v1.5.0;
   *  throws `std::runtime_error` otherwise. \sa kdtree_save_index_2D */
  void kdtree_load_index_2D([[maybe_unused]] std::istream& in) const
  {
    kdtree_assert_enabled();
#if MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD
    using tree2d_t = typename TKDTreeDataHolder<2>::kdtree_index_t;

    const size_t N = derived().kdtree_get_point_count();

    uint64_t savedN = 0;
    in.read(reinterpret_cast<char*>(&savedN), sizeof(savedN));
    ASSERTMSG_(static_cast<bool>(in), "kdtree_load_index_2D(): failed to read point-count header.");
    ASSERTMSG_(
        savedN == static_cast<uint64_t>(N),
        mrpt::format(
            "kdtree_load_index_2D(): saved index point count (%llu) does not "
            "match the currently loaded points (%zu). The points must be "
            "restored before loading the index.",
            static_cast<unsigned long long>(savedN), N));

    // Build the new index into a local variable first, so the object is only
    // mutated once the load is known to have succeeded (a failed read must
    // never leave the cached trees cleared but "up-to-date").
    std::unique_ptr<tree2d_t> newIndex;
    if (N)
    {
      // SkipInitialBuildIndex: construct the index WITHOUT building it, since
      // loadIndex() below installs the deserialized tree instead.
      newIndex = std::make_unique<tree2d_t>(
          derived(), nanoflann::KDTreeSingleIndexAdaptorParams(
                         kdtree_search_params.leaf_max_size,
                         nanoflann::KDTreeSingleIndexAdaptorFlags::SkipInitialBuildIndex));
      newIndex->loadIndex(in);
      ASSERTMSG_(static_cast<bool>(in), "kdtree_load_index_2D(): failed to read serialized index.");
    }

    std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    m_kdtree2d_data.clear();
    m_kdtree3d_data.clear();
    m_kdtree2d_data.m_num_points = N;
    m_kdtree2d_data.index = std::move(newIndex);
    if (N != 0)
    {
      m_kdtree2d_data.isBuilt = true;
    }
    else
    {
      m_kdtree2d_data.sizeOfEmptyCloud = 0;
    }
    m_kdtree_is_uptodate = true;
#else
    THROW_EXCEPTION("kdtree_load_index_2D() requires nanoflann >= v1.5.0.");
#endif
  }

#undef MRPT_NANOFLANN_HAS_KDTREE_SAVE_LOAD

  /** @} */

  /* @} */

 protected:
  /** To be called by child classes when KD tree data changes. */
  void kdtree_mark_as_outdated() const
  {
    // Called once per modified point: skip the mutex if already outdated.
    // Changing points during a concurrent rebuild is a data race anyway.
    if (!m_kdtree_is_uptodate.load(std::memory_order_relaxed))
    {
      return;
    }
    const std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    m_kdtree_is_uptodate = false;
  }

  /** Declares the cached index of this base class unsupported for this object,
   *  so that every query method above throws `std::logic_error` carrying
   *  `why` instead of silently building and searching it.
   *
   *  This is meant for classes that inherit from a `KDTreeCapable` for its
   *  storage or its public interface, but that maintain their own index (e.g.
   *  an incremental one) and for which the cached index built here would be
   *  meaningless, unsafe, or both. Failing loudly is preferable to answering
   *  queries over data this class cannot interpret.
   *
   *  Intended to be called once from the derived class' constructor; it is
   *  then effectively immutable. There is no way back: a disabled index stays
   *  disabled for the lifetime of the object, and neither copy construction
   *  nor assignment can re-enable it (they can only propagate the opt-out).
   *  Note that a derived class whose copy constructor default-constructs this
   *  base has to call this again from it, as it would for any other
   *  constructor.
   *
   *  \note Only the *index* is disabled. kdtree_mark_as_outdated() stays a
   *        no-op-ish valid call, so that inherited mutators need no changes.
   */
  void kdtree_disable(const std::string& why)
  {
    ASSERTMSG_(!why.empty(), "kdtree_disable(): `why` cannot be empty.");
    kdtree_mark_as_outdated();
    m_kdtree_disabled_reason = why;
  }

  /** Whether this object's cached index is usable. \sa kdtree_disable() */
  [[nodiscard]] bool kdtree_is_enabled() const { return m_kdtree_disabled_reason.empty(); }

 private:
  /** Internal structure with the KD-tree representation (mainly used to avoid
   * copying pointers with the = operator) */
  template <int _DIM = -1>
  struct TKDTreeDataHolder
  {
    TKDTreeDataHolder() = default;
    /** Copy constructor: It actually does NOT copy the kd-tree, a new
     * object will be created if required!   */
    TKDTreeDataHolder(const TKDTreeDataHolder&) : TKDTreeDataHolder() {}
    /** Copy operator: It actually does NOT copy the kd-tree, a new object
     * will be created if required!  */
    TKDTreeDataHolder& operator=(const TKDTreeDataHolder& o) noexcept
    {
      if (&o != this) clear();
      return *this;
    }

    /** Free memory (if allocated)  */
    void clear() noexcept
    {
      isBuilt = false;
      sizeOfEmptyCloud = NOT_EMPTY;
      index.reset();
    }

    using nanoflann_index_t =
        nanoflann::KDTreeSingleIndexAdaptor<metric_t, Derived, _DIM, std::size_t /*index*/>;

    struct BuildData;

    /** The index, with access to some members of nanoflann, whose names depend on the version. */
    struct kdtree_index_t : public nanoflann_index_t
    {
      /** An index to be loaded. */
      kdtree_index_t(
          const Derived& points, const nanoflann::KDTreeSingleIndexAdaptorParams& params) :
          nanoflann_index_t(_DIM, points, params)
      {
      }

      /** Builds an index. The base class does it in its constructor, and calls useValidPoints()
       *  from there, so `data` needs to know the index before. */
      kdtree_index_t(
          BuildData& data,
          const Derived& points,
          const nanoflann::KDTreeSingleIndexAdaptorParams& params) :
          nanoflann_index_t((data.index = this, _DIM), points, params)
      {
#if NANOFLANN_VERSION < 0x140
        // Old versions do not build the index in the constructor
        this->buildIndex();
#endif
      }

#if NANOFLANN_VERSION < 0x140
      auto& pointList() { return this->vind; }
#elif NANOFLANN_VERSION < 0x150
      auto& pointList() { return this->vAcc; }
#else
      auto& pointList() { return this->vAcc_; }
#endif

#if NANOFLANN_VERSION < 0x150
      auto& pointCount() { return this->m_size; }
      auto& boundingBox() { return this->root_bbox; }
#else
      auto& pointCount() { return this->size_; }
      auto& boundingBox() { return this->root_bbox_; }
#endif
    };

    /** The points to build an index with. It exists only while the index is built. */
    struct BuildData
    {
      BuildData() : m_previous(internal::currentKDTreeBuild<BuildData>())
      {
        internal::currentKDTreeBuild<BuildData>() = this;
      }
      ~BuildData() { internal::currentKDTreeBuild<BuildData>() = m_previous; }
      BuildData(const BuildData&) = delete;
      BuildData& operator=(const BuildData&) = delete;

      struct Limits
      {
        num_t low = (std::numeric_limits<num_t>::max)();
        num_t high = std::numeric_limits<num_t>::lowest();

        void add(num_t value)
        {
          low = std::min(low, value);
          high = std::max(high, value);
        }
      };
      /** Limits of the valid points */
      std::array<Limits, static_cast<size_t>(_DIM)> limits;
      /** Indices of the valid points. Empty if all of them are. */
      std::vector<size_t> validPoints;
      kdtree_index_t* index = nullptr;

     private:
      /** Only if reading the points of a cloud needs to build the index of another one. */
      BuildData* const m_previous;
    };

    /** nanoflann calls this, via kdtree_get_bbox(), when it has just listed all the points and is
     *  about to sort them: leaves only the valid ones in the list, and gives their limits. */
    template <class BBOX>
    static bool useValidPoints(BBOX& bb)
    {
      const BuildData* build = internal::currentKDTreeBuild<BuildData>();
      if (!build)
      {
        // It is another index, made by the user with nanoflann
        return false;
      }
      if (!build->validPoints.empty())
      {
        build->index->pointList() = build->validPoints;
        build->index->pointCount() = build->validPoints.size();
      }
      for (size_t dim = 0; dim < build->limits.size(); dim++)
      {
        bb[dim].low = build->limits[dim].low;
        bb[dim].high = build->limits[dim].high;
      }
      return true;
    }

    /** nullptr or the up-to-date index */
    std::unique_ptr<kdtree_index_t> index;

    /** Set once `index` is complete: only then it can be used without locking the mutex. The
     * index for the other dimensionality may be in use already while this one is built. */
    std::atomic_bool isBuilt{false};

    /** Set instead of `isBuilt` if the cloud had no valid points, so there is no `index`: the
     * number of points of the cloud, to notice that others were added. */
    std::atomic<size_t> sizeOfEmptyCloud{NOT_EMPTY};
    static constexpr size_t NOT_EMPTY = (std::numeric_limits<size_t>::max)();

    /** Number of points of the cloud when the tree was built, also those that are not valid. */
    size_t m_num_points = 0;
  };

  mutable std::mutex m_kdtree_mtx;
  mutable TKDTreeDataHolder<2> m_kdtree2d_data;
  mutable TKDTreeDataHolder<3> m_kdtree3d_data;
  /** whether the KD tree needs to be rebuilt or not. */
  mutable std::atomic_bool m_kdtree_is_uptodate{false};

  /** Empty unless kdtree_disable() was called. \sa kdtree_disable() */
  std::string m_kdtree_disabled_reason;

  /// Throws unless this object's cached index is usable. \sa kdtree_disable()
  void kdtree_assert_enabled() const
  {
    if (m_kdtree_disabled_reason.empty())
    {
      return;
    }
    THROW_EXCEPTION_FMT(
        "The mrpt::math::KDTreeCapable index is disabled for this class: %s",
        m_kdtree_disabled_reason.c_str());
  }

  /** Whether a tree can be used as it is, also without locking the mutex. One made for a cloud
   *  without valid points cannot be used any more if points were added, even if nobody called
   *  kdtree_mark_as_outdated(). */
  template <int _DIM>
  [[nodiscard]] bool isTreeReady(const TKDTreeDataHolder<_DIM>& tree) const
  {
    return m_kdtree_is_uptodate &&
           (tree.isBuilt || tree.sizeOfEmptyCloud == derived().kdtree_get_point_count());
  }

  /** Finds the limits of the valid points. Returns true if all of them are, or lists them
   *  otherwise. */
  template <int _DIM>
  bool findValidPoints(
      typename TKDTreeDataHolder<_DIM>::BuildData& data, size_t numCloudPoints) const
  {
    constexpr size_t dims = _DIM;
    auto limits = data.limits;
    // Almost all the clouds have no invalid points, so look for them in the cheapest way: these
    // sums are not finite if any coordinate is not.
    std::array<num_t, dims> sums;
    sums.fill(0);
    const auto addCoordinate = [&](size_t i, size_t dim)
    {
      const num_t v = derived().kdtree_get_pt(i, static_cast<int>(dim));
      limits[dim].add(v);
      sums[dim] += v;
    };
    for (size_t i = 0; i < numCloudPoints; i++)
    {
      // Not in a loop, since compilers do not always unroll it:
      addCoordinate(i, 0);
      addCoordinate(i, 1);
      if constexpr (dims == 3)
      {
        addCoordinate(i, 2);
      }
    }
    const bool allValid =
        std::all_of(sums.begin(), sums.end(), [](num_t v) { return std::isfinite(v); });
    if (!allValid)
    {
      limits.fill({});
      for (size_t i = 0; i < numCloudPoints; i++)
      {
        std::array<num_t, dims> pt;
        for (size_t dim = 0; dim < dims; dim++)
        {
          pt[dim] = derived().kdtree_get_pt(i, static_cast<int>(dim));
        }
        if (!std::all_of(pt.begin(), pt.end(), [](num_t v) { return std::isfinite(v); }))
        {
          continue;
        }
        data.validPoints.push_back(i);
        for (size_t dim = 0; dim < dims; dim++)
        {
          limits[dim].add(pt[dim]);
        }
      }
    }
    data.limits = limits;
    return allValid;
  }

  /// Builds a tree, replacing the former one. To be called with the mutex locked.
  template <int _DIM>
  void buildTree(TKDTreeDataHolder<_DIM>& tree) const
  {
    using index_t = typename TKDTreeDataHolder<_DIM>::kdtree_index_t;

    tree.clear();
    const size_t N = derived().kdtree_get_point_count();
    typename TKDTreeDataHolder<_DIM>::BuildData data;
    const bool allValid = findValidPoints<_DIM>(data, N);
    tree.m_num_points = N;
    if (N == 0 || (!allValid && data.validPoints.empty()))
    {
      tree.sizeOfEmptyCloud = N;
      return;
    }
    tree.index = std::make_unique<index_t>(
        data, derived(),
        nanoflann::KDTreeSingleIndexAdaptorParams(kdtree_search_params.leaf_max_size));
    tree.isBuilt = true;
  }

  /// Rebuild, if needed the KD-tree for 2D (nDims=2), 3D (nDims=3), ...
  /// asking the child class for the data points.
  void rebuild_kdTree_2D() const
  {
    if (isTreeReady(m_kdtree2d_data))
    {
      return;
    }
    kdtree_assert_enabled();
    std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    if (!m_kdtree_is_uptodate)
    {
      m_kdtree2d_data.clear();
      m_kdtree3d_data.clear();
    }

    if (!isTreeReady(m_kdtree2d_data))
    {
      buildTree(m_kdtree2d_data);
      m_kdtree_is_uptodate = true;
    }
  }

  /// Rebuild, if needed the KD-tree for 2D (nDims=2), 3D (nDims=3), ...
  /// asking the child class for the data points.
  void rebuild_kdTree_3D() const
  {
    if (isTreeReady(m_kdtree3d_data))
    {
      return;
    }
    kdtree_assert_enabled();
    std::lock_guard<std::mutex> lck(m_kdtree_mtx);
    if (!m_kdtree_is_uptodate)
    {
      m_kdtree2d_data.clear();
      m_kdtree3d_data.clear();
    }

    if (!isTreeReady(m_kdtree3d_data))
    {
      buildTree(m_kdtree3d_data);
      m_kdtree_is_uptodate = true;
    }
  }

};  // end of KDTreeCapable

/**  @} */  // end of grouping

}  // namespace mrpt::math
