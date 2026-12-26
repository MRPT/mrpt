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

#include <mrpt/config/CConfigFile.h>
#include <mrpt/core/SSE_macros.h>
#include <mrpt/core/SSE_types.h>
#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/io/CFileInputStream.h>
#include <mrpt/io/detect_compression.h>
#include <mrpt/maps/CMultiMetricMap.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/math/TPose2D.h>
#include <mrpt/math/geometry.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRange.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationVelodyneScan.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/CTicTac.h>
#include <mrpt/system/CTimeLogger.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/os.h>
#include <mrpt/system/string_utils.h>  // unitsFormat()
#include <mrpt/viz/CPointCloud.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfObjects.h>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>

using namespace mrpt::poses;
using namespace mrpt::maps;
using namespace mrpt::math;
using namespace mrpt::tfest;
using namespace mrpt::obs;
using namespace mrpt::img;
using namespace mrpt::system;
using namespace std;

IMPLEMENTS_VIRTUAL_SERIALIZABLE(CPointsMap, CMetricMap, mrpt::maps)

CPointsMap::CPointsMap() = default;

bool CPointsMap::save2D_to_text_file(const string& file) const
{
  FILE* f = os::fopen(file.c_str(), "wt");
  if (!f)
  {
    return false;
  }
  for (size_t i = 0; i < m_x.size(); i++)
  {
    os::fprintf(f, "%f %f\n", m_x[i], m_y[i]);
  }
  os::fclose(f);
  return true;
}

bool CPointsMap::save3D_to_text_file(const string& file) const
{
  FILE* f = os::fopen(file.c_str(), "wt");
  if (!f)
  {
    return false;
  }

  for (size_t i = 0; i < m_x.size(); i++)
  {
    os::fprintf(f, "%f %f %f\n", m_x[i], m_y[i], m_z[i]);
  }

  os::fclose(f);
  return true;
}

bool CPointsMap::save2D_to_text_stream(std::ostream& out) const
{
  char lin[200];
  for (size_t i = 0; i < m_x.size(); i++)
  {
    os::sprintf(lin, sizeof(lin), "%f %f\n", m_x[i], m_y[i]);
    out << lin;
  }
  return true;
}
bool CPointsMap::save3D_to_text_stream(std::ostream& out) const
{
  char lin[220];
  for (size_t i = 0; i < m_x.size(); i++)
  {
    os::sprintf(lin, sizeof(lin), "%f %f %f\n", m_x[i], m_y[i], m_z[i]);
    out << lin;
  }
  return true;
}

bool CPointsMap::load2Dor3D_from_text_stream(
    std::istream& in, mrpt::optional_ref<std::string> outErrorMsg, const bool is_3D)
{
  MRPT_START

  // Clear current map:
  mark_as_modified();
  this->clear();

  size_t linIdx = 1;
  for (std::string line; std::getline(in, line); ++linIdx)
  {
    float coords[3] = {0, 0, 0};
    std::stringstream ss(line);
    for (int idxCoord = 0; idxCoord < (is_3D ? 3 : 2); idxCoord++)
    {
      if (!(ss >> coords[idxCoord]))
      {
        std::stringstream sErr;
        sErr << "[CPointsMap::load2Dor3D_from_text_stream] Unexpected "
                "format on line "
             << linIdx << " for coordinate #" << (idxCoord + 1) << "\n";

        if (outErrorMsg)
        {
          outErrorMsg.value().get() = sErr.str();
        }
        else
        {
          std::cerr << sErr.str();
        }

        return false;
      }
    }

    this->insertPoint(coords[0], coords[1], coords[2]);
  }
  return true;
  MRPT_END
}

bool CPointsMap::load2Dor3D_from_text_file(const std::string& file, const bool is_3D)
{
  MRPT_START

  // Clear current map:
  mark_as_modified();
  this->clear();

  std::ifstream fi(file);
  if (!fi.is_open())
  {
    return false;
  }

  return load2Dor3D_from_text_stream(fi, std::nullopt, is_3D);

  MRPT_END
}

/*---------------------------------------------------------------
          getPoint
      Access to stored points coordinates:
  ---------------------------------------------------------------*/
void CPointsMap::getPoint(size_t index, float& x, float& y) const
{
  ASSERT_LT_(index, m_x.size());
  x = m_x[index];
  y = m_y[index];
}
void CPointsMap::getPoint(size_t index, float& x, float& y, float& z) const
{
  ASSERT_LT_(index, m_x.size());
  x = m_x[index];
  y = m_y[index];
  z = m_z[index];
}
void CPointsMap::getPoint(size_t index, double& x, double& y) const
{
  ASSERT_LT_(index, m_x.size());
  x = m_x[index];
  y = m_y[index];
}
void CPointsMap::getPoint(size_t index, double& x, double& y, double& z) const
{
  ASSERT_LT_(index, m_x.size());
  x = m_x[index];
  y = m_y[index];
  z = m_z[index];
}

void CPointsMap::clipOutOfRangeInZ(float zMin, float zMax, mrpt::maps::CPointsMap& result) const
{
  const size_t n = size();
  result.clear();
  result.reserve(n);
  auto ctx = result.prepareForInsertPointsFrom(*this);

  // Compute it:
  for (size_t i = 0; i < n; i++)
  {
    if (m_z[i] >= zMin && m_z[i] <= zMax)
    {
      result.insertPointFrom(i, ctx);
    }
  }
}

void CPointsMap::clipOutOfRange(
    const TPoint2D& p, float maxRange, mrpt::maps::CPointsMap& result) const
{
  const size_t n = size();
  result.clear();
  result.reserve(n);
  auto ctx = result.prepareForInsertPointsFrom(*this);

  const auto max_sq = mrpt::square(maxRange);
  const auto pf = p.cast<float>();

  // Compute it:
  for (size_t i = 0; i < n; i++)
  {
    if ((pf - mrpt::math::TPoint2Df(m_x[i], m_y[i])).sqrNorm() <= max_sq)
    {
      result.insertPointFrom(i, ctx);
    }
  }
}

void CPointsMap::determineMatching2D(
    const mrpt::maps::CMetricMap* otherMap2,
    const CPose2D& otherMapPose_,
    TMatchingPairList& correspondences,
    const TMatchingParams& params,
    TMatchingExtraResults& extraResults) const
{
  MRPT_START

  extraResults = TMatchingExtraResults();  // Clear output

  ASSERT_GT_(params.decimation_other_map_points, 0);
  ASSERT_LT_(params.offset_other_map_points, params.decimation_other_map_points);
  ASSERT_(IS_DERIVED(*otherMap2, CPointsMap));
  const auto* otherMap = static_cast<const CPointsMap*>(otherMap2);

  const TPose2D otherMapPose(otherMapPose_.x(), otherMapPose_.y(), otherMapPose_.phi());

  const size_t nLocalPoints = otherMap->size();
  const size_t nGlobalPoints = this->size();
  float _sumSqrDist = 0;
  size_t _sumSqrCount = 0;
  size_t nOtherMapPointsWithCorrespondence = 0;  // Number of points with one corrs. at least

  auto bbLocal = mrpt::math::TBoundingBoxf::PlusMinusInfinity();

  double maxDistForCorrespondenceSquared;
  float x_local, y_local;
  unsigned int localIdx;

  const float *x_other_it, *y_other_it, *z_other_it;

  // Prepare output: no correspondences initially:
  correspondences.clear();
  correspondences.reserve(nLocalPoints);
  extraResults.correspondencesRatio = 0;

  TMatchingPairList tempCorrs;
  tempCorrs.reserve(nLocalPoints);

  // Nothing to do if we have an empty map!
  if (!nGlobalPoints || !nLocalPoints)
  {
    return;
  }
  const double sin_phi = sin(otherMapPose.phi);
  const double cos_phi = cos(otherMapPose.phi);

// Do matching only there is any chance of the two maps to overlap:
// -----------------------------------------------------------
// Translate and rotate all local points, while simultaneously
// estimating the bounding box:
#if MRPT_HAS_SSE2
  // Number of 4-floats:
  size_t nPackets = nLocalPoints / 4;

  Eigen::ArrayXf x_locals(nLocalPoints), y_locals(nLocalPoints);

  // load 4 copies of the same value
  const __m128 cos_4val = _mm_set1_ps(static_cast<float>(cos_phi));
  const __m128 sin_4val = _mm_set1_ps(static_cast<float>(sin_phi));
  const __m128 x0_4val = _mm_set1_ps(static_cast<float>(otherMapPose.x));
  const __m128 y0_4val = _mm_set1_ps(static_cast<float>(otherMapPose.y));

  // For the bounding box:
  __m128 x_mins = _mm_set1_ps(std::numeric_limits<float>::max());
  __m128 x_maxs = _mm_set1_ps(std::numeric_limits<float>::lowest());
  __m128 y_mins = x_mins;
  __m128 y_maxs = x_maxs;

  const float* ptr_in_x = &otherMap->m_x[0];
  const float* ptr_in_y = &otherMap->m_y[0];
  float* ptr_out_x = &x_locals[0];
  float* ptr_out_y = &y_locals[0];

  for (; nPackets; nPackets--, ptr_in_x += 4, ptr_in_y += 4, ptr_out_x += 4, ptr_out_y += 4)
  {
    const __m128 xs = _mm_loadu_ps(ptr_in_x);  // *Unaligned* load
    const __m128 ys = _mm_loadu_ps(ptr_in_y);

    const __m128 lxs =
        _mm_add_ps(x0_4val, _mm_sub_ps(_mm_mul_ps(xs, cos_4val), _mm_mul_ps(ys, sin_4val)));
    const __m128 lys =
        _mm_add_ps(y0_4val, _mm_add_ps(_mm_mul_ps(xs, sin_4val), _mm_mul_ps(ys, cos_4val)));
    _mm_store_ps(ptr_out_x, lxs);
    _mm_store_ps(ptr_out_y, lys);

    x_mins = _mm_min_ps(x_mins, lxs);
    x_maxs = _mm_max_ps(x_maxs, lxs);
    y_mins = _mm_min_ps(y_mins, lys);
    y_maxs = _mm_max_ps(y_maxs, lys);
  }

  // Recover the min/max:
  alignas(MRPT_MAX_STATIC_ALIGN_BYTES) float temp_nums[4];

  _mm_store_ps(temp_nums, x_mins);
  bbLocal.min.x = min(min(temp_nums[0], temp_nums[1]), min(temp_nums[2], temp_nums[3]));
  _mm_store_ps(temp_nums, y_mins);
  bbLocal.min.y = min(min(temp_nums[0], temp_nums[1]), min(temp_nums[2], temp_nums[3]));
  _mm_store_ps(temp_nums, x_maxs);
  bbLocal.max.x = max(max(temp_nums[0], temp_nums[1]), max(temp_nums[2], temp_nums[3]));
  _mm_store_ps(temp_nums, y_maxs);
  bbLocal.max.y = max(max(temp_nums[0], temp_nums[1]), max(temp_nums[2], temp_nums[3]));

  // transform extra pts & update BBox
  for (size_t k = 0; k < nLocalPoints % 4; k++)
  {
    float x = ptr_in_x[k];
    float y = ptr_in_y[k];
    float out_x = static_cast<float>(otherMapPose.x + cos_phi * x - sin_phi * y);
    float out_y = static_cast<float>(otherMapPose.y + sin_phi * x + cos_phi * y);

    bbLocal.min.x = std::min(bbLocal.min.x, out_x);
    bbLocal.max.x = std::max(bbLocal.max.x, out_x);

    bbLocal.min.y = std::min(bbLocal.min.y, out_y);
    bbLocal.max.y = std::max(bbLocal.max.y, out_y);

    ptr_out_x[k] = out_x;
    ptr_out_y[k] = out_y;
  }

#else
  // Non SSE2 version:
  const Eigen::Map<Eigen::Matrix<float, Eigen::Dynamic, 1>> x_org(
      const_cast<float*>(&otherMap->m_x[0]), otherMap->m_x.size(), 1);
  const Eigen::Map<Eigen::Matrix<float, Eigen::Dynamic, 1>> y_org(
      const_cast<float*>(&otherMap->m_y[0]), otherMap->m_y.size(), 1);

  Eigen::Array<float, Eigen::Dynamic, 1> x_locals =
      otherMapPose.x + cos_phi * x_org.array() - sin_phi * y_org.array();
  Eigen::Array<float, Eigen::Dynamic, 1> y_locals =
      otherMapPose.y + sin_phi * x_org.array() + cos_phi * y_org.array();

  bbLocal.min.x = x_locals.minCoeff();
  bbLocal.min.y = y_locals.minCoeff();
  bbLocal.max.x = x_locals.maxCoeff();
  bbLocal.max.y = y_locals.maxCoeff();
#endif

  // Find the bounding box:
  const auto bbGlobal = this->boundingBox();

  // Only try doing a matching if there exist any chance of both maps
  // touching/overlaping:
  if (bbLocal.min.x > bbGlobal.max.x || bbLocal.max.x < bbGlobal.min.x ||
      bbLocal.min.y > bbGlobal.max.y || bbLocal.max.y < bbGlobal.min.y)
    return;  // We know for sure there is no matching at all

  // Loop for each point in local map:
  // --------------------------------------------------
  for (localIdx = static_cast<unsigned int>(params.offset_other_map_points),
      x_other_it = &otherMap->m_x[params.offset_other_map_points],
      y_other_it = &otherMap->m_y[params.offset_other_map_points],
      z_other_it = &otherMap->m_z[params.offset_other_map_points];
       localIdx < nLocalPoints; x_other_it += params.decimation_other_map_points,
      y_other_it += params.decimation_other_map_points,
      z_other_it += params.decimation_other_map_points,
      localIdx += static_cast<unsigned int>(params.decimation_other_map_points))
  {
    // For speed-up:
    x_local = x_locals[localIdx];  // *x_locals_it;
    y_local = y_locals[localIdx];  // *y_locals_it;

    // Find all the matchings in the requested distance:

    // KD-TREE implementation =================================
    // Use a KD-tree to look for the nearnest neighbor of:
    //   (x_local, y_local, z_local)
    // In "this" (global/reference) points map.

    float tentativ_err_sq;
    unsigned int tentativ_this_idx = static_cast<unsigned int>(kdTreeClosestPoint2D(
        x_local, y_local,  // Look closest to this guy
        tentativ_err_sq    // save here the min. distance squared
        ));

    // Compute max. allowed distance:
    maxDistForCorrespondenceSquared = square(
        params.maxAngularDistForCorrespondence *
            std::sqrt(
                square(params.angularDistPivotPoint.x - x_local) +
                square(params.angularDistPivotPoint.y - y_local)) +
        params.maxDistForCorrespondence);

    // Distance below the threshold??
    if (tentativ_err_sq < maxDistForCorrespondenceSquared)
    {
      // Save all the correspondences:
      TMatchingPair& p = tempCorrs.emplace_back();

      p.globalIdx = tentativ_this_idx;
      p.global.x = m_x[tentativ_this_idx];
      p.global.y = m_y[tentativ_this_idx];
      p.global.z = m_z[tentativ_this_idx];

      p.localIdx = localIdx;
      p.local.x = *x_other_it;
      p.local.y = *y_other_it;
      p.local.z = *z_other_it;

      p.errorSquareAfterTransformation = tentativ_err_sq;

      // At least one:
      nOtherMapPointsWithCorrespondence++;

      // Accumulate the MSE:
      _sumSqrDist += p.errorSquareAfterTransformation;
      _sumSqrCount++;
    }

  }  // For each local point

  // Additional consistency filter: "onlyKeepTheClosest" up to now
  //  led to just one correspondence for each "local map" point, but
  //  many of them may have as corresponding pair the same "global point"!!
  // -------------------------------------------------------------------------
  if (params.onlyUniqueRobust)
  {
    ASSERTMSG_(
        params.onlyKeepTheClosest,
        "ERROR: onlyKeepTheClosest must be also set to true when "
        "onlyUniqueRobust=true.");
    tempCorrs.filterUniqueRobustPairs(static_cast<unsigned int>(nGlobalPoints), correspondences);
  }
  else
  {
    correspondences.swap(tempCorrs);
  }

  // If requested, copy sum of squared distances to output pointer:
  // -------------------------------------------------------------------
  if (_sumSqrCount)
    extraResults.sumSqrDist = _sumSqrDist / static_cast<float>(_sumSqrCount);
  else
    extraResults.sumSqrDist = 0;

  // The ratio of points in the other map with corrs:
  extraResults.correspondencesRatio =
      static_cast<float>(params.decimation_other_map_points * nOtherMapPointsWithCorrespondence) /
      static_cast<float>(nLocalPoints);

  MRPT_END
}

/*---------------------------------------------------------------
        changeCoordinatesReference
 ---------------------------------------------------------------*/
void CPointsMap::changeCoordinatesReference(const CPose2D& newBase)
{
  const size_t N = m_x.size();

  const CPose3D newBase3D(newBase);

  for (size_t i = 0; i < N; i++)
    newBase3D.composePoint(
        m_x[i], m_y[i], m_z[i],  // In
        m_x[i], m_y[i], m_z[i]   // Out
    );

  mark_as_modified();
}

/*---------------------------------------------------------------
        changeCoordinatesReference
 ---------------------------------------------------------------*/
void CPointsMap::changeCoordinatesReference(const CPose3D& newBase)
{
  const size_t N = m_x.size();

  for (size_t i = 0; i < N; i++)
    newBase.composePoint(
        m_x[i], m_y[i], m_z[i],  // In
        m_x[i], m_y[i], m_z[i]   // Out
    );

  mark_as_modified();
}

/*---------------------------------------------------------------
        changeCoordinatesReference
 ---------------------------------------------------------------*/
void CPointsMap::changeCoordinatesReference(const CPointsMap& other, const CPose3D& newBase)
{
  *this = other;
  changeCoordinatesReference(newBase);
}

/*---------------------------------------------------------------
        isEmpty
 ---------------------------------------------------------------*/
bool CPointsMap::isEmpty() const { return m_x.empty(); }
/*---------------------------------------------------------------
        TInsertionOptions
 ---------------------------------------------------------------*/
CPointsMap::TInsertionOptions::TInsertionOptions() :
    horizontalTolerance(static_cast<float>(0.05_deg))
{
}

// Binary dump to/read from stream - for usage in derived classes' serialization
void CPointsMap::TInsertionOptions::writeToStream(mrpt::serialization::CArchive& out) const
{
  const int8_t version = 1;
  out << version;

  out << minDistBetweenLaserPoints << addToExistingPointsMap << also_interpolate << fuseWithExisting
      << isPlanarMap << horizontalTolerance << maxDistForInterpolatePoints
      << insertInvalidPoints;  // v0
}

void CPointsMap::TInsertionOptions::readFromStream(mrpt::serialization::CArchive& in)
{
  int8_t version;
  in >> version;
  switch (version)
  {
    case 0:
    case 1:
    {
      in >> minDistBetweenLaserPoints >> addToExistingPointsMap >> also_interpolate;

      if (version < 1)
      {
        bool dummy_disableDeletion;
        in >> dummy_disableDeletion;
      }

      in >> fuseWithExisting >> isPlanarMap >> horizontalTolerance >> maxDistForInterpolatePoints >>
          insertInvalidPoints;  // v0
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}

CPointsMap::TLikelihoodOptions::TLikelihoodOptions() = default;

void CPointsMap::TLikelihoodOptions::writeToStream(mrpt::serialization::CArchive& out) const
{
  const int8_t version = 0;
  out << version;
  out << sigma_dist << max_corr_distance << decimation;
}

void CPointsMap::TLikelihoodOptions::readFromStream(mrpt::serialization::CArchive& in)
{
  int8_t version;
  in >> version;
  switch (version)
  {
    case 0:
    {
      in >> sigma_dist >> max_corr_distance >> decimation;
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}

void CPointsMap::TRenderOptions::writeToStream(mrpt::serialization::CArchive& out) const
{
  const int8_t version = 1;
  out << version;
  out << point_size << color << int8_t(colormap);
  out << hide_back_facing << back_facing_max_angle_normals_deg
      << back_facing_max_angle_view_deg;  // v1
}

void CPointsMap::TRenderOptions::readFromStream(mrpt::serialization::CArchive& in)
{
  int8_t version;
  in >> version;
  switch (version)
  {
    case 0:
    case 1:
    {
      in >> point_size >> this->color;
      in.ReadAsAndCastTo<int8_t>(this->colormap);
      if (version >= 1)
      {
        in >> hide_back_facing >> back_facing_max_angle_normals_deg >>
            back_facing_max_angle_view_deg;
      }
      else
      {
        hide_back_facing = false;
        back_facing_max_angle_normals_deg = 90.0f;
        back_facing_max_angle_view_deg = 120.0f;
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  }
}

void CPointsMap::TInsertionOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n----------- [CPointsMap::TInsertionOptions] ------------ \n\n";

  LOADABLEOPTS_DUMP_VAR(minDistBetweenLaserPoints, double);
  LOADABLEOPTS_DUMP_VAR(maxDistForInterpolatePoints, double);
  LOADABLEOPTS_DUMP_VAR_DEG(horizontalTolerance);

  LOADABLEOPTS_DUMP_VAR(addToExistingPointsMap, bool);
  LOADABLEOPTS_DUMP_VAR(also_interpolate, bool);
  LOADABLEOPTS_DUMP_VAR(fuseWithExisting, bool);
  LOADABLEOPTS_DUMP_VAR(isPlanarMap, bool);

  LOADABLEOPTS_DUMP_VAR(insertInvalidPoints, bool);

  out << "\n";
}

void CPointsMap::TLikelihoodOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n----------- [CPointsMap::TLikelihoodOptions] ------------ \n\n";

  LOADABLEOPTS_DUMP_VAR(sigma_dist, double);
  LOADABLEOPTS_DUMP_VAR(max_corr_distance, double);
  LOADABLEOPTS_DUMP_VAR(decimation, int);
}

void CPointsMap::TRenderOptions::dumpToTextStream(std::ostream& out) const
{
  out << "\n----------- [CPointsMap::TRenderOptions] ------------ \n\n";

  LOADABLEOPTS_DUMP_VAR(point_size, float);
  LOADABLEOPTS_DUMP_VAR(color.R, float);
  LOADABLEOPTS_DUMP_VAR(color.G, float);
  LOADABLEOPTS_DUMP_VAR(color.B, float);
  // LOADABLEOPTS_DUMP_VAR(colormap, int);
  LOADABLEOPTS_DUMP_VAR(hide_back_facing, bool);
  LOADABLEOPTS_DUMP_VAR(back_facing_max_angle_normals_deg, float);
  LOADABLEOPTS_DUMP_VAR(back_facing_max_angle_view_deg, float);
}
/*---------------------------------------------------------------
          loadFromConfigFile
  ---------------------------------------------------------------*/
void CPointsMap::TInsertionOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& iniFile, const string& section)
{
  MRPT_LOAD_CONFIG_VAR(minDistBetweenLaserPoints, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR_DEGREESf(horizontalTolerance, iniFile, section);

  MRPT_LOAD_CONFIG_VAR(addToExistingPointsMap, bool, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(also_interpolate, bool, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(fuseWithExisting, bool, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(isPlanarMap, bool, iniFile, section);

  MRPT_LOAD_CONFIG_VAR(maxDistForInterpolatePoints, float, iniFile, section);

  MRPT_LOAD_CONFIG_VAR(insertInvalidPoints, bool, iniFile, section);
}

void CPointsMap::TLikelihoodOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& iniFile, const string& section)
{
  MRPT_LOAD_CONFIG_VAR(sigma_dist, double, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(max_corr_distance, double, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(decimation, int, iniFile, section);
}

void CPointsMap::TRenderOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& iniFile, const string& section)
{
  MRPT_LOAD_CONFIG_VAR(point_size, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(color.R, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(color.G, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(color.B, float, iniFile, section);
  colormap = iniFile.read_enum(section, "colormap", this->colormap);
  MRPT_LOAD_CONFIG_VAR(hide_back_facing, bool, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(back_facing_max_angle_normals_deg, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(back_facing_max_angle_view_deg, float, iniFile, section);
}

void CPointsMap::getVisualizationInto(mrpt::viz::CSetOfObjects& o) const
{
  MRPT_START
  if (!genericMapParams.enableSaveAs3DObject)
  {
    return;
  }
  const auto setBackFacing = [this](viz::VisualObjectParams_Points& obj)
  {
    if (!renderOptions.hide_back_facing)
    {
      return;
    }
    auto d = getPointDirectionsForRendering();
    obj.setBackFacingMaxAngle(
        d.fromNormals ? renderOptions.back_facing_max_angle_normals_deg
                      : renderOptions.back_facing_max_angle_view_deg);
    obj.setPointDirections(std::move(d.directions));
    obj.enableHideBackFacingPoints(true);
  };

  if (renderOptions.colormap == mrpt::img::cmNONE && (hasColor_u8() || hasColor_f()))
  {
    // Per-point colors:
    auto obj = viz::CPointCloudColoured::Create();
    obj->loadFromPointsMap(this);
    obj->setPointSize(renderOptions.point_size);
    setBackFacing(*obj);
    o.insert(obj);
  }
  else if (renderOptions.colormap == mrpt::img::cmNONE)
  {
    // Single color:
    auto obj = viz::CPointCloud::Create();
    obj->loadFromPointsMap(this);
    obj->setColor(renderOptions.color);
    obj->setPointSize(renderOptions.point_size);
    obj->enableColorFromZ(false);
    setBackFacing(*obj);
    o.insert(obj);
  }
  else
  {
    auto obj = viz::CPointCloudColoured::Create();
    obj->loadFromPointsMap(this);
    obj->setPointSize(renderOptions.point_size);
    setBackFacing(*obj);

    const auto bb = this->boundingBox();

    obj->recolorizeByCoordinate(bb.min.z, bb.max.z, 2 /*z*/, renderOptions.colormap);
    o.insert(obj);
  }
  MRPT_END
}

CPointsMap::TPointDirections CPointsMap::getPointDirectionsForRendering() const
{
  TPointDirections ret;
  for (const char* prefix : {"normal_", "view_"})
  {
    const std::string p = prefix;
    const auto* xs = getPointsBufferRef_float_field(p + "x");
    const auto* ys = getPointsBufferRef_float_field(p + "y");
    const auto* zs = getPointsBufferRef_float_field(p + "z");
    if (!xs || !ys || !zs)
    {
      continue;
    }
    const size_t n = size();
    if (xs->size() != n || ys->size() != n || zs->size() != n)
    {
      continue;
    }
    ret.directions.resize(n);
    for (size_t i = 0; i < n; i++)
    {
      ret.directions[i] = {(*xs)[i], (*ys)[i], (*zs)[i]};
    }
    ret.fromNormals = (p == "normal_");
    break;
  }
  return ret;
}

const CPointsMap* mrpt::maps::asPointsMap(const mrpt::maps::CMetricMap& map)
{
  if (const auto* pts = dynamic_cast<const CPointsMap*>(&map); pts) return pts;

  if (const auto* mm = dynamic_cast<const CMultiMetricMap*>(&map); mm)
  {
    if (mm->countMapsByClass<CPointsMap>() == 1) return mm->mapByClass<CPointsMap>(0).get();
  }
  return map.asPointsMapView();
}

float CPointsMap::compute3DMatchingRatio(
    const mrpt::maps::CMetricMap* otherMap2,
    const mrpt::poses::CPose3D& otherMapPose,
    const TMatchingRatioParams& mrp) const
{
  TMatchingPairList correspondences;
  TMatchingParams params;
  TMatchingExtraResults extraResults;

  params.maxDistForCorrespondence = mrp.maxDistForCorr;

  const auto* otherPts = mrpt::maps::asPointsMap(*otherMap2);
  ASSERTMSG_(otherPts, "The other map does not contain a points map");

  this->determineMatching3D(otherPts, otherMapPose, correspondences, params, extraResults);

  return extraResults.correspondencesRatio;
}

/*---------------------------------------------------------------
            getAllPoints
---------------------------------------------------------------*/
void CPointsMap::getAllPoints(vector<float>& xs, vector<float>& ys, size_t decimation) const
{
  MRPT_START
  ASSERT_(decimation > 0);
  if (decimation == 1)
  {
    xs = vector<float>(m_x.begin(), m_x.end());
    ys = vector<float>(m_y.begin(), m_y.end());
  }
  else
  {
    size_t N = m_x.size() / decimation;

    xs.resize(N);
    ys.resize(N);

    auto X = m_x.begin();
    auto Y = m_y.begin();
    for (auto oX = xs.begin(), oY = ys.begin(); oX != xs.end();
         X += decimation, Y += decimation, ++oX, ++oY)
    {
      *oX = *X;
      *oY = *Y;
    }
  }
  MRPT_END
}

/*---------------------------------------------------------------
            squareDistanceToClosestCorrespondence
---------------------------------------------------------------*/
float CPointsMap::squareDistanceToClosestCorrespondence(float x0, float y0) const
{
  return kdTreeClosestPoint2DsqrError(x0, y0);
}

mrpt::math::TBoundingBoxf CPointsMap::boundingBox() const
{
  MRPT_START

  if (m_boundingBoxIsUpdated.load(std::memory_order_acquire))
  {
    return m_boundingBox;
  }

  // The first reader computes the box while the others wait for it:
  const std::lock_guard<std::mutex> lck(m_boundingBoxMtx);

  const size_t nPoints = m_x.size();

  if (!m_boundingBoxIsUpdated.load(std::memory_order_relaxed))
  {
    if (!nPoints)
    {
      m_boundingBox.min = {0, 0, 0};
      m_boundingBox.max = {0, 0, 0};
    }
    else
    {
#if MRPT_HAS_SSE2
      // Vectorized version: ~ 9x times faster

      // Number of 4-floats:
      size_t nPackets = nPoints / 4;

      // For the bounding box:
      __m128 x_mins = _mm_set1_ps(std::numeric_limits<float>::max());
      __m128 x_maxs = _mm_set1_ps(std::numeric_limits<float>::lowest());
      __m128 y_mins = x_mins, y_maxs = x_maxs;
      __m128 z_mins = x_mins, z_maxs = x_maxs;

      const float* ptr_in_x = &m_x[0];
      const float* ptr_in_y = &m_y[0];
      const float* ptr_in_z = &m_z[0];

      for (; nPackets; nPackets--, ptr_in_x += 4, ptr_in_y += 4, ptr_in_z += 4)
      {
        const __m128 xs = _mm_loadu_ps(ptr_in_x);  // *Unaligned* load
        x_mins = _mm_min_ps(x_mins, xs);
        x_maxs = _mm_max_ps(x_maxs, xs);

        const __m128 ys = _mm_loadu_ps(ptr_in_y);
        y_mins = _mm_min_ps(y_mins, ys);
        y_maxs = _mm_max_ps(y_maxs, ys);

        const __m128 zs = _mm_loadu_ps(ptr_in_z);
        z_mins = _mm_min_ps(z_mins, zs);
        z_maxs = _mm_max_ps(z_maxs, zs);
      }

      // Recover the min/max:
      alignas(MRPT_MAX_STATIC_ALIGN_BYTES) float temp_nums[4];

      _mm_store_ps(temp_nums, x_mins);
      m_boundingBox.min.x = min(min(temp_nums[0], temp_nums[1]), min(temp_nums[2], temp_nums[3]));
      _mm_store_ps(temp_nums, y_mins);
      m_boundingBox.min.y = min(min(temp_nums[0], temp_nums[1]), min(temp_nums[2], temp_nums[3]));
      _mm_store_ps(temp_nums, z_mins);
      m_boundingBox.min.z = min(min(temp_nums[0], temp_nums[1]), min(temp_nums[2], temp_nums[3]));
      _mm_store_ps(temp_nums, x_maxs);
      m_boundingBox.max.x = max(max(temp_nums[0], temp_nums[1]), max(temp_nums[2], temp_nums[3]));
      _mm_store_ps(temp_nums, y_maxs);
      m_boundingBox.max.y = max(max(temp_nums[0], temp_nums[1]), max(temp_nums[2], temp_nums[3]));
      _mm_store_ps(temp_nums, z_maxs);
      m_boundingBox.max.z = max(max(temp_nums[0], temp_nums[1]), max(temp_nums[2], temp_nums[3]));

      // extra
      for (size_t k = 0; k < nPoints % 4; k++)
        m_boundingBox.updateWithPoint({ptr_in_x[k], ptr_in_y[k], ptr_in_z[k]});
#else
      // Non vectorized version:
      m_boundingBox.min.x = m_boundingBox.min.y = m_boundingBox.min.z =
          (std::numeric_limits<float>::max)();

      m_boundingBox.max.x = m_boundingBox.max.y = m_boundingBox.max.z =
          -(std::numeric_limits<float>::max)();

      for (auto xi = m_x.begin(), yi = m_y.begin(), zi = m_z.begin(); xi != m_x.end();
           xi++, yi++, zi++)
      {
        m_boundingBox.min.x = min(m_boundingBox.min.x, *xi);
        m_boundingBox.max.x = max(m_boundingBox.max.x, *xi);
        m_boundingBox.min.y = min(m_boundingBox.min.y, *yi);
        m_boundingBox.max.y = max(m_boundingBox.max.y, *yi);
        m_boundingBox.min.z = min(m_boundingBox.min.z, *zi);
        m_boundingBox.max.z = max(m_boundingBox.max.z, *zi);
      }
#endif
    }
    m_boundingBoxIsUpdated.store(true, std::memory_order_release);
  }

  return m_boundingBox;
  MRPT_END
}

/*---------------------------------------------------------------
        computeMatchingWith3D
---------------------------------------------------------------*/
void CPointsMap::determineMatching3D(
    const mrpt::maps::CMetricMap* otherMap2,
    const CPose3D& otherMapPose,
    TMatchingPairList& correspondences,
    const TMatchingParams& params,
    TMatchingExtraResults& extraResults) const
{
  MRPT_START

  extraResults = TMatchingExtraResults();

  ASSERT_GT_(params.decimation_other_map_points, 0);
  ASSERT_LT_(params.offset_other_map_points, params.decimation_other_map_points);

  ASSERT_(otherMap2->GetRuntimeClass()->derivedFrom(CLASS_ID(CPointsMap)));
  const auto* otherMap = static_cast<const CPointsMap*>(otherMap2);

  const size_t nLocalPoints = otherMap->size();
  const size_t nGlobalPoints = this->size();
  float _sumSqrDist = 0;
  size_t _sumSqrCount = 0;
  size_t nOtherMapPointsWithCorrespondence = 0;  // Number of points with one corrs. at least

  auto bbLocal = mrpt::math::TBoundingBoxf::PlusMinusInfinity();

  double maxDistForCorrespondenceSquared;

  // Prepare output: no correspondences initially:
  correspondences.clear();
  correspondences.reserve(nLocalPoints);

  TMatchingPairList tempCorrs;
  tempCorrs.reserve(nLocalPoints);

  // Empty maps?  Nothing to do
  if (!nGlobalPoints || !nLocalPoints)
  {
    return;
  }
  // Try to do matching only if the bounding boxes have some overlap:
  // Transform all local points:
  vector<float> x_locals(nLocalPoints), y_locals(nLocalPoints), z_locals(nLocalPoints);

  for (unsigned int localIdx = static_cast<unsigned int>(params.offset_other_map_points);
       localIdx < nLocalPoints;
       localIdx += static_cast<unsigned int>(params.decimation_other_map_points))
  {
    float x_local, y_local, z_local;
    otherMapPose.composePoint(
        otherMap->m_x[localIdx], otherMap->m_y[localIdx], otherMap->m_z[localIdx], x_local, y_local,
        z_local);

    x_locals[localIdx] = x_local;
    y_locals[localIdx] = y_local;
    z_locals[localIdx] = z_local;

    // Find the bounding box:
    bbLocal.updateWithPoint({x_local, y_local, z_local});
  }

  // Find the bounding box:
  const auto bbGlobal = this->boundingBox();

  // Solo hacer matching si existe alguna posibilidad de que
  //  los dos mapas se toquen:
  if (!bbLocal.intersection(bbGlobal).has_value()) return;  // No need to compute: matching is ZERO.

  // Loop for each point in local map:
  // --------------------------------------------------
  for (unsigned int localIdx = static_cast<unsigned int>(params.offset_other_map_points);
       localIdx < nLocalPoints;
       localIdx += static_cast<unsigned int>(params.decimation_other_map_points))
  {
    // For speed-up:
    const float x_local = x_locals[localIdx];
    const float y_local = y_locals[localIdx];
    const float z_local = z_locals[localIdx];

    {
      // KD-TREE implementation
      // Use a KD-tree to look for the nearnest neighbor of:
      //   (x_local, y_local, z_local)
      // In "this" (global/reference) points map.

      float tentativ_err_sq;
      const unsigned int tentativ_this_idx = static_cast<unsigned int>(kdTreeClosestPoint3D(
          x_local, y_local, z_local,  // Look closest to this guy
          tentativ_err_sq             // save here the min. distance squared
          ));

      // Compute max. allowed distance:
      maxDistForCorrespondenceSquared = square(
          params.maxAngularDistForCorrespondence *
              params.angularDistPivotPoint.distanceTo(TPoint3D(x_local, y_local, z_local)) +
          params.maxDistForCorrespondence);

      // Distance below the threshold??
      if (tentativ_err_sq < maxDistForCorrespondenceSquared)
      {
        // Save all the correspondences:
        TMatchingPair& p = tempCorrs.emplace_back();

        p.globalIdx = tentativ_this_idx;
        p.global.x = m_x[tentativ_this_idx];
        p.global.y = m_y[tentativ_this_idx];
        p.global.z = m_z[tentativ_this_idx];

        p.localIdx = localIdx;
        p.local.x = otherMap->m_x[localIdx];
        p.local.y = otherMap->m_y[localIdx];
        p.local.z = otherMap->m_z[localIdx];

        p.errorSquareAfterTransformation = tentativ_err_sq;

        // At least one:
        nOtherMapPointsWithCorrespondence++;

        // Accumulate the MSE:
        _sumSqrDist += p.errorSquareAfterTransformation;
        _sumSqrCount++;
      }

    }  // End of test_match
  }    // For each local point

  // Additional consistency filter: "onlyKeepTheClosest" up to now
  //  led to just one correspondence for each "local map" point, but
  //  many of them may have as corresponding pair the same "global point"!!
  // -------------------------------------------------------------------------
  if (params.onlyUniqueRobust)
  {
    ASSERTMSG_(
        params.onlyKeepTheClosest,
        "ERROR: onlyKeepTheClosest must be also set to true when "
        "onlyUniqueRobust=true.");
    tempCorrs.filterUniqueRobustPairs(static_cast<unsigned int>(nGlobalPoints), correspondences);
  }
  else
  {
    correspondences = std::move(tempCorrs);
  }

  // If requested, copy sum of squared distances to output pointer:
  // -------------------------------------------------------------------
  extraResults.sumSqrDist = (_sumSqrCount) ? _sumSqrDist / static_cast<float>(_sumSqrCount) : 0;
  extraResults.correspondencesRatio =
      static_cast<float>(params.decimation_other_map_points * nOtherMapPointsWithCorrespondence) /
      static_cast<float>(nLocalPoints);

  MRPT_END
}

/*---------------------------------------------------------------
        extractCylinder
---------------------------------------------------------------*/
void CPointsMap::extractCylinder(
    const TPoint2D& center,
    const double radius,
    const double zmin,
    const double zmax,
    CPointsMap& outMap)
{
  outMap.clear();
  const auto ctx = outMap.prepareForInsertPointsFrom(*this);
  for (size_t k = 0; k < m_x.size(); k++)
  {
    if ((m_z[k] <= zmax && m_z[k] >= zmin) &&
        (sqrt(square(center.x - m_x[k]) + square(center.y - m_y[k])) < radius))
    {
      outMap.insertPointFrom(k, ctx);
    }
  }
}

/*---------------------------------------------------------------
        extractPoints
---------------------------------------------------------------*/
void CPointsMap::extractPoints(const TBoundingBoxf& bbox, CPointsMap& outMap)
{
  outMap.clear();
  const auto ctx = outMap.prepareForInsertPointsFrom(*this);
  for (size_t k = 0; k < m_x.size(); k++)
  {
    if (bbox.containsPoint({m_x[k], m_y[k], m_z[k]}))
    {
      outMap.insertPointFrom(k, ctx);
    }
  }
}

/*---------------------------------------------------------------
        compute3DDistanceToMesh
---------------------------------------------------------------*/
void CPointsMap::compute3DDistanceToMesh(
    const mrpt::maps::CMetricMap* otherMap2,
    [[maybe_unused]] const CPose3D& otherMapPose,
    float maxDistForCorrespondence,
    TMatchingPairList& correspondences,
    float& correspondencesRatio)
{
  MRPT_START

  const auto* otherMap = static_cast<const CPointsMap*>(otherMap2);

  const size_t nLocalPoints = otherMap->size();
  const size_t nGlobalPoints = this->size();
  size_t nOtherMapPointsWithCorrespondence = 0;  // Number of points with one corrs. at least

  // Prepare output: no correspondences initially:
  correspondences.clear();
  correspondences.reserve(nLocalPoints);
  correspondencesRatio = 0;

  // aux correspondence vector
  TMatchingPairList tempCorrs;
  tempCorrs.reserve(nLocalPoints);

  // Hay mapa global?
  if (!nGlobalPoints) return;  // No

  // Hay mapa local?
  if (!nLocalPoints) return;  // No

  // we'll assume by now both reference systems are the same
  const auto bbLocal = otherMap->boundingBox();

  // Find the bounding box:
  const auto bbGlobal = this->boundingBox();

  // Solo hacer matching si existe alguna posibilidad de que
  //  los dos mapas se toquen:
  if (!bbLocal.intersection(bbGlobal).has_value())
  {
    return;
  }
  std::vector<std::vector<size_t>> vIdx;

  // Loop for each point in local map:
  // --------------------------------------------------
  std::vector<float> outX, outY, outZ, tentativeErrSq;
  std::vector<size_t> outIdx;
  for (unsigned int localIdx = 0; localIdx < nLocalPoints; ++localIdx)
  {
    // For speed-up:
    const float x_local = otherMap->m_x[localIdx];
    const float y_local = otherMap->m_y[localIdx];
    const float z_local = otherMap->m_z[localIdx];

    {
      // KD-TREE implementation
      // Use a KD-tree to look for the nearnest neighbor of:
      //   (x_local, y_local, z_local)
      // In "this" (global/reference) points map.
      kdTreeNClosestPoint3DWithIdx(
          x_local, y_local, z_local,  // Look closest to this guy
          3,                          // get the three closest points
          outX, outY, outZ,           // output vectors
          outIdx,                     // output indexes
          tentativeErrSq              // save here the min. distance squared
      );

      // get the centroid
      const float mX = (outX[0] + outX[1] + outX[2]) / 3.0f;
      const float mY = (outY[0] + outY[1] + outY[2]) / 3.0f;
      const float mZ = (outZ[0] + outZ[1] + outZ[2]) / 3.0f;

      const float distanceForThisPoint = static_cast<float>(
          fabs(mrpt::math::distance(TPoint3D(x_local, y_local, z_local), TPoint3D(mX, mY, mZ))));

      // Distance below the threshold??
      if (distanceForThisPoint < maxDistForCorrespondence)
      {
        // Save all the correspondences:
        TMatchingPair& p = tempCorrs.emplace_back();

        p.globalIdx = static_cast<uint32_t>(nOtherMapPointsWithCorrespondence++);  // insert a
        // consecutive index
        // here
        p.global.x = mX;
        p.global.y = mY;
        p.global.z = mZ;

        p.localIdx = localIdx;
        p.local.x = otherMap->m_x[localIdx];
        p.local.y = otherMap->m_y[localIdx];
        p.local.z = otherMap->m_z[localIdx];

        p.errorSquareAfterTransformation = distanceForThisPoint;

        // save the indexes
        std::sort(outIdx.begin(), outIdx.end());
        vIdx.push_back(outIdx);
      }
    }  // End of test_match
  }    // For each local point

  // Additional consistency filter: "onlyKeepTheClosest" up to now
  //  led to just one correspondence for each "local map" point, but
  //  many of them may have as corresponding pair the same "global point"!!
  // -------------------------------------------------------------------------
  std::map<size_t, std::map<size_t, std::map<size_t, pair<size_t, float>>>>
      best;  // 3D associative map
  TMatchingPairList::iterator it;
  for (it = tempCorrs.begin(); it != tempCorrs.end(); ++it)
  {
    const size_t i0 = vIdx[it->globalIdx][0];
    const size_t i1 = vIdx[it->globalIdx][1];
    const size_t i2 = vIdx[it->globalIdx][2];

    if (best.find(i0) != best.end() && best[i0].find(i1) != best[i0].end() &&
        best[i0][i1].find(i2) != best[i0][i1].end())  // if there is a match, check if it is better
    {
      if (best[i0][i1][i2].second > it->errorSquareAfterTransformation)
      {
        best[i0][i1][i2].first = it->globalIdx;
        best[i0][i1][i2].second = it->errorSquareAfterTransformation;
      }
    }
    else  // if there is no match
    {
      best[i0][i1][i2].first = it->globalIdx;
      best[i0][i1][i2].second = it->errorSquareAfterTransformation;
    }
  }  // end it correspondences

  for (it = tempCorrs.begin(); it != tempCorrs.end(); ++it)
  {
    const size_t i0 = vIdx[it->globalIdx][0];
    const size_t i1 = vIdx[it->globalIdx][1];
    const size_t i2 = vIdx[it->globalIdx][2];

    if (best[i0][i1][i2].first == it->globalIdx) correspondences.push_back(*it);
  }

  // The ratio of points in the other map with corrs:
  correspondencesRatio =
      static_cast<float>(nOtherMapPointsWithCorrespondence) / static_cast<float>(nLocalPoints);

  MRPT_END
}

double CPointsMap::internal_computeObservationLikelihoodPointCloud3D(
    const mrpt::poses::CPose3D& pc_in_map,
    const float* xs,
    const float* ys,
    const float* zs,
    const std::size_t num_pts) const
{
  MRPT_TRY_START

  float closest_x, closest_y, closest_z;
  float closest_err;
  const float max_sqr_err = static_cast<float>(square(likelihoodOptions.max_corr_distance));
  double sumSqrDist = 0;

  std::size_t nPtsForAverage = 0;
  for (std::size_t i = 0; i < num_pts; i += likelihoodOptions.decimation, nPtsForAverage++)
  {
    // Transform the point from the scan reference to its global 3D
    // position:
    float xg, yg, zg;
    pc_in_map.composePoint(xs[i], ys[i], zs[i], xg, yg, zg);

    kdTreeClosestPoint3D(
        xg, yg, zg,  // Look for the closest to this guy
        closest_x, closest_y,
        closest_z,   // save here the closest match
        closest_err  // save here the min. distance squared
    );

    // Put a limit:
    mrpt::keep_min(closest_err, max_sqr_err);

    sumSqrDist += static_cast<double>(closest_err);
  }
  if (nPtsForAverage) sumSqrDist /= static_cast<double>(nPtsForAverage);

  // Log-likelihood:
  return -sumSqrDist / likelihoodOptions.sigma_dist;

  MRPT_TRY_END
}

double CPointsMap::internal_computeObservationLikelihood(
    const CObservation& obs, const CPose3D& takenFrom) const
{
  // This function depends on the observation type:
  // -----------------------------------------------------
  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    // Observation is a laser range scan:
    // -------------------------------------------
    const auto& o = static_cast<const CObservation2DRangeScan&>(obs);

    // Build (if not done before) the points map representation of this
    // observation:
    const auto* scanPoints = o.buildAuxPointsMap<CPointsMap>();

    const size_t N = scanPoints->m_x.size();
    if (!N || !this->size()) return -100;

    const float* xs = &scanPoints->m_x[0];
    const float* ys = &scanPoints->m_y[0];
    const float* zs = &scanPoints->m_z[0];

    if (takenFrom.isHorizontal())
    {
      double sumSqrDist = 0;
      float closest_x, closest_y;
      float closest_err;
      const float max_sqr_err = static_cast<float>(square(likelihoodOptions.max_corr_distance));

      // optimized 2D version ---------------------------
      TPose2D takenFrom2D = CPose2D(takenFrom).asTPose();

      const double ccos = cos(takenFrom2D.phi);
      const double csin = sin(takenFrom2D.phi);
      int nPtsForAverage = 0;

      for (size_t i = 0; i < N; i += likelihoodOptions.decimation, nPtsForAverage++)
      {
        // Transform the point from the scan reference to its global
        // 3D position:
        const float xg = static_cast<float>(takenFrom2D.x + ccos * xs[i] - csin * ys[i]);
        const float yg = static_cast<float>(takenFrom2D.y + csin * xs[i] + ccos * ys[i]);

        kdTreeClosestPoint2D(
            xg, yg,  // Look for the closest to this guy
            closest_x,
            closest_y,   // save here the closest match
            closest_err  // save here the min. distance squared
        );

        // Put a limit:
        mrpt::keep_min(closest_err, max_sqr_err);

        sumSqrDist += static_cast<double>(closest_err);
      }
      sumSqrDist /= nPtsForAverage;
      // Log-likelihood:
      return -sumSqrDist / likelihoodOptions.sigma_dist;
    }
    else
    {
      // Generic 3D version ---------------------------
      return internal_computeObservationLikelihoodPointCloud3D(takenFrom, xs, ys, zs, N);
    }
  }
  else if (IS_CLASS(obs, CObservationVelodyneScan))
  {
    const auto& o = dynamic_cast<const CObservationVelodyneScan&>(obs);

    // Automatically generate pointcloud if needed:
    if (!o.point_cloud.size()) const_cast<CObservationVelodyneScan&>(o).generatePointCloud();

    const size_t N = o.point_cloud.size();
    if (!N || !this->size()) return -100;

    const CPose3D sensorAbsPose = takenFrom + o.sensorPose;

    const float* xs = &o.point_cloud.x[0];
    const float* ys = &o.point_cloud.y[0];
    const float* zs = &o.point_cloud.z[0];

    return internal_computeObservationLikelihoodPointCloud3D(sensorAbsPose, xs, ys, zs, N);
  }
  else if (IS_CLASS(obs, CObservationRotatingScan))
  {
    const auto& o = dynamic_cast<const CObservationRotatingScan&>(obs);

    if (!o.rowCount || !this->size()) return -100;

    // Points in the robot frame (the sensor pose is applied here), then
    // transformed by takenFrom below:
    mrpt::maps::CSimplePointsMap auxPts;
    auxPts.insertObservation(o);

    const auto& xs = auxPts.getPointsBufferRef_x();
    const auto& ys = auxPts.getPointsBufferRef_y();
    const auto& zs = auxPts.getPointsBufferRef_z();

    return internal_computeObservationLikelihoodPointCloud3D(
        takenFrom, xs.data(), ys.data(), zs.data(), xs.size());
  }
  else if (IS_CLASS(obs, CObservationPointCloud))
  {
    const auto& o = dynamic_cast<const CObservationPointCloud&>(obs);

    const size_t N = o.pointcloud->size();
    if (!N || !this->size()) return -100;

    const CPose3D sensorAbsPose = takenFrom + o.sensorPose;

    auto xs = o.pointcloud->getPointsBufferRef_x();
    auto ys = o.pointcloud->getPointsBufferRef_y();
    auto zs = o.pointcloud->getPointsBufferRef_z();

    return internal_computeObservationLikelihoodPointCloud3D(
        sensorAbsPose, &xs[0], &ys[0], &zs[0], N);
  }

  return .0;
}

namespace mrpt::obs
{
// Tricky way to call to a library that depends on us, a sort of "run-time"
// linking: ptr_internal_build_points_map_from_scan2D is a functor in
// "mrpt-obs", set by "mrpt-maps" at its startup.
using scan2pts_functor = void (*)(
    const mrpt::obs::CObservation2DRangeScan& obs,
    mrpt::maps::CMetricMap::Ptr& out_map,
    const void* insertOps);

extern void internal_set_build_points_map_from_scan2D(scan2pts_functor fn);
}  // namespace mrpt::obs

void internal_build_points_map_from_scan2D(
    const mrpt::obs::CObservation2DRangeScan& obs,
    mrpt::maps::CMetricMap::Ptr& out_map,
    const void* insertOps)
{
  // Create on first call:
  if (out_map) return;  // Already done!

  out_map = std::make_shared<CSimplePointsMap>();

  if (insertOps)
    static_cast<CSimplePointsMap*>(out_map.get())->insertionOptions =
        *static_cast<const CPointsMap::TInsertionOptions*>(insertOps);

  out_map->insertObservation(obs);
}

struct TAuxLoadFunctor
{
  TAuxLoadFunctor()
  {
    mrpt::obs::internal_set_build_points_map_from_scan2D(&internal_build_points_map_from_scan2D);
  }
};

// used just to set "ptr_internal_build_points_map_from_scan2D"
static TAuxLoadFunctor dummy_loader;

// ================================ PLY files import & export virtual
// methods
// ================================

/** In a base class, will be called after PLY_import_set_vertex_count() once
 * for each loaded point. \param pt_color Will be nullptr if the loaded file
 * does not provide color info.
 */
void CPointsMap::PLY_import_set_vertex(
    size_t idx,
    const mrpt::math::TPoint3Df& pt,
    [[maybe_unused]] const mrpt::img::TColorf* pt_color)
{
  this->setPoint(idx, pt.x, pt.y, pt.z);
}

/** In a base class, return the number of vertices */
size_t CPointsMap::PLY_export_get_vertex_count() const { return this->size(); }
/** In a base class, will be called after PLY_export_get_vertex_count() once
 * for each exported point. \param pt_color Will be nullptr if the loaded
 * file does not provide color info.
 */
void CPointsMap::PLY_export_get_vertex(
    size_t idx,
    mrpt::math::TPoint3Df& pt,
    bool& pt_has_color,
    [[maybe_unused]] mrpt::img::TColorf& pt_color) const
{
  pt_has_color = false;

  pt.x = m_x[idx];
  pt.y = m_y[idx];
  pt.z = m_z[idx];
}

namespace
{
/** Appends the elements of `src` in the given runs [first, last) to `dst`, or zeros if there is no
 * `src`. Both may be the same buffer.
 * \param count The number of elements in all the runs */
template <typename VECTOR>
void appendRuns(
    VECTOR& dst,
    const VECTOR* src,
    const std::vector<std::pair<size_t, size_t>>& runs,
    size_t count)
{
  const size_t n = dst.size();
  dst.resize(n + count, 0);
  if (src)
  {
    const auto* in = src->data();
    auto* out = dst.data() + n;
    for (const auto& [first, last] : runs)
    {
      out = std::copy(in + first, in + last, out);
    }
  }
}

/** Appends the elements of `src` with the given indices to `dst`, or zeros if there is no `src`.
 * Both may be the same buffer. */
template <typename VECTOR>
void appendSelected(VECTOR& dst, const VECTOR* src, const std::vector<size_t>& indices)
{
  const size_t n = dst.size();
  dst.resize(n + indices.size(), 0);
  if (src)
  {
    const auto* in = src->data();
    auto* out = dst.data() + n;
    for (const size_t i : indices)
    {
      *out++ = in[i];
    }
  }
}
}  // namespace

/*---------------------------------------------------------------
          insertAnotherMap
 ---------------------------------------------------------------*/
void CPointsMap::insertAnotherMap(
    const CPointsMap* otherMap,
    const CPose3D& otherPose,
    const bool filterOutPointsAtZero,
    const bool autoRegisterAllSourceFields)
{
  ASSERT_(otherMap);
  const size_t N_this = size();
  const size_t N_other = otherMap->size();

  // Set the new size:
  if (autoRegisterAllSourceFields)
  {
    this->registerPointFieldsFrom(*otherMap);
  }
  this->reserve(N_this + N_other);

  // Optimization: detect the case of no transformation needed and avoid the
  // matrix multiplications:
  const bool identity_tf = (otherPose == CPose3D::Identity());

  const auto ctx = this->prepareForInsertPointsFrom(*otherMap);

  // Direction fields (normals, view vectors) must be rotated, but not translated:
  std::array<std::array<mrpt::aligned_std_vector<float>*, 3>, 2> dirFields = {};
  if (!identity_tf)
  {
    size_t k = 0;
    for (const char* prefix : {"normal_", "view_"})
    {
      const std::string p = prefix;
      auto* xs = getPointsBufferRef_float_field(p + "x");
      auto* ys = getPointsBufferRef_float_field(p + "y");
      auto* zs = getPointsBufferRef_float_field(p + "z");
      if (xs && ys && zs)
      {
        dirFields[k] = {xs, ys, zs};
      }
      k++;
    }
  }
  const auto R = otherPose.getRotationMatrix();

  // Points with NaN coordinates are skipped and, optionally, those at the origin:
  const auto& xs = *ctx.xs_src;
  const auto& ys = *ctx.ys_src;
  const auto& zs = *ctx.zs_src;
  const auto isSkipped = [&](size_t i) {
    return std::isnan(xs[i]) || (filterOutPointsAtZero && xs[i] == 0 && ys[i] == 0 && zs[i] == 0);
  };

  // Calls the given function for each buffer of this map and its source, null if there is none:
  const auto forEachBuffer = [&](const auto& func)
  {
    func(m_x, &xs);
    func(m_y, &ys);
    func(m_z, &zs);
    const auto forEachField = [&](const auto& fields)
    {
      for (const auto& f : fields)
      {
        func(*f.dst_buf, f.src_buf);
      }
    };
    forEachField(ctx.float_fields);
    forEachField(ctx.double_fields);
    forEachField(ctx.uint16_fields);
    forEachField(ctx.uint8_fields);
    forEachField(ctx.uint32_fields);
  };

  // In blocks that fit in the cache:
  constexpr size_t blockLength = 2048;
  std::vector<std::pair<size_t, size_t>> runs;
  std::vector<size_t> indices;
  for (size_t blockStart = 0; blockStart < N_other; blockStart += blockLength)
  {
    const size_t blockEnd = std::min(N_other, blockStart + blockLength);

    // The runs [first, last) of points that are not skipped:
    runs.clear();
    size_t numValid = 0;
    for (size_t i = blockStart; i < blockEnd; i++)
    {
      if (isSkipped(i))
      {
        continue;
      }
      const size_t first = i;
      while (i < blockEnd && !isSkipped(i))
      {
        i++;
      }
      runs.emplace_back(first, i);
      numValid += i - first;
    }

    // Copying each run at once only pays off if they are long enough. In any case, all the points
    // of the block are copied for one buffer before going to the next one:
    constexpr size_t minMeanRunLength = 8;
    if (numValid >= minMeanRunLength * runs.size())
    {
      forEachBuffer([&](auto& dst, const auto* src) { appendRuns(dst, src, runs, numValid); });
      continue;
    }
    indices.clear();
    for (const auto& run : runs)
    {
      for (size_t i = run.first; i < run.second; i++)
      {
        indices.push_back(i);
      }
    }
    forEachBuffer([&indices](auto& dst, const auto* src) { appendSelected(dst, src, indices); });
  }
  mark_as_modified();

  if (identity_tf)
  {
    return;
  }

  // Overwrite the coordinates of the new points:
  const auto N_now = size();
  const auto t = otherPose.translation();
  for (size_t i = N_this; i < N_now; i++)
  {
    const double lx = m_x[i];
    const double ly = m_y[i];
    const double lz = m_z[i];
    m_x[i] = static_cast<float>(R(0, 0) * lx + R(0, 1) * ly + R(0, 2) * lz + t.x);
    m_y[i] = static_cast<float>(R(1, 0) * lx + R(1, 1) * ly + R(1, 2) * lz + t.y);
    m_z[i] = static_cast<float>(R(2, 0) * lx + R(2, 1) * ly + R(2, 2) * lz + t.z);
  }
  // Rotation only:
  for (const auto& f : dirFields)
  {
    if (!f[0] || f[0]->size() != N_now || f[1]->size() != N_now || f[2]->size() != N_now)
    {
      continue;
    }
    for (size_t i = N_this; i < N_now; i++)
    {
      float& x = (*f[0])[i];
      float& y = (*f[1])[i];
      float& z = (*f[2])[i];
      const double dx = x;
      const double dy = y;
      const double dz = z;
      x = static_cast<float>(R(0, 0) * dx + R(0, 1) * dy + R(0, 2) * dz);
      y = static_cast<float>(R(1, 0) * dx + R(1, 1) * dy + R(1, 2) * dz);
      z = static_cast<float>(R(2, 0) * dx + R(2, 1) * dy + R(2, 2) * dz);
    }
  }
}

/*---------------------------------------------------------------
          internal_insertObservation

  Insert the observation information into this map.
 ---------------------------------------------------------------*/
bool CPointsMap::internal_insertObservation(
    const CObservation& obs, const std::optional<const CPose3D>& robotPose)
{
  MRPT_START

  CPose2D robotPose2D;
  CPose3D robotPose3D;

  if (robotPose)
  {
    robotPose2D = CPose2D(*robotPose);
    robotPose3D = (*robotPose);
  }
  else
  {
    // Default values are (0,0,0)
  }

  if (IS_CLASS(obs, CObservation2DRangeScan))
  {
    /********************************************************************
          OBSERVATION TYPE: CObservation2DRangeScan
     ********************************************************************/
    mark_as_modified();

    const auto& o = static_cast<const CObservation2DRangeScan&>(obs);
    // Insert only HORIZONTAL scans??
    bool reallyInsertIt;

    if (insertionOptions.isPlanarMap)
      reallyInsertIt = o.isPlanarScan(insertionOptions.horizontalTolerance);
    else
      reallyInsertIt = true;

    if (reallyInsertIt)
    {
      std::vector<bool> checkForDeletion;

      // 1) Fuse into the points map or add directly?
      // ----------------------------------------------
      if (insertionOptions.fuseWithExisting)
      {
        CSimplePointsMap auxMap;
        // Fuse:
        auxMap.insertionOptions = insertionOptions;
        auxMap.insertionOptions.addToExistingPointsMap = false;

        auxMap.loadFromRangeScan(
            o,           // The laser range scan observation
            robotPose3D  // The robot pose
        );

        fuseWith(
            &auxMap,                                     // Fuse with this map
            insertionOptions.minDistBetweenLaserPoints,  // Min dist.
            &checkForDeletion                            // Set to "false" if a point in "map"
                                                         // has
                                                         // been fused.
        );
      }
      else
      {
        // Don't fuse: Simply add
        insertionOptions.addToExistingPointsMap = true;
        loadFromRangeScan(
            o,           // The laser range scan observation
            robotPose3D  // The robot pose
        );
      }

      return true;
    }
    // A planar map and a non-horizontal scan.
    return false;
  }
  else if (IS_CLASS(obs, CObservation3DRangeScan))
  {
    /********************************************************************
          OBSERVATION TYPE: CObservation3DRangeScan
     ********************************************************************/
    mark_as_modified();

    const auto& o = static_cast<const CObservation3DRangeScan&>(obs);
    // Insert only HORIZONTAL scans??
    bool reallyInsertIt;

    if (insertionOptions.isPlanarMap)
      reallyInsertIt = false;  // Don't insert 3D range observation into planar map
    else
      reallyInsertIt = true;

    if (reallyInsertIt)
    {
      // 1) Fuse into the points map or add directly?
      // ----------------------------------------------
      if (insertionOptions.fuseWithExisting)
      {
        // Fuse:
        CSimplePointsMap auxMap;
        auxMap.insertionOptions = insertionOptions;
        auxMap.insertionOptions.addToExistingPointsMap = false;

        auxMap.loadFromRangeScan(
            o,           // The laser range scan observation
            robotPose3D  // The robot pose
        );

        fuseWith(
            &auxMap,                                     // Fuse with this map
            insertionOptions.minDistBetweenLaserPoints,  // Min dist.
            nullptr  // rather than &checkForDeletion which we don't
                     // need
                     // for 3D observations
        );
      }
      else
      {
        // Don't fuse: Simply add
        insertionOptions.addToExistingPointsMap = true;
        loadFromRangeScan(
            o,           // The laser range scan observation
            robotPose3D  // The robot pose
        );
      }

      return true;
    }
    // A planar map and a non-horizontal scan.
    return false;
  }
  else if (IS_CLASS(obs, CObservationRange))
  {
    /********************************************************************
          OBSERVATION TYPE: CObservationRange  (IRs, Sonars, etc.)
     ********************************************************************/
    mark_as_modified();

    const auto& o = static_cast<const CObservationRange&>(obs);

    const double aper_2 = 0.5 * o.sensorConeAperture;

    this->reserve(this->size() + o.sensedData.size() * 30);  // faster push_back's.

    for (auto it = o.begin(); it != o.end(); ++it)
    {
      const CPose3D sensorPose = robotPose3D + CPose3D(it->sensorPose);
      const double rang = it->sensedDistance;

      if (rang <= 0 || rang < o.minSensorDistance || rang > o.maxSensorDistance) continue;

      // Insert a few points with a given maximum separation between
      // them:
      const double arc_len = o.sensorConeAperture * rang;
      const unsigned int nSteps = round(1 + arc_len / 0.05);
      const double Aa = o.sensorConeAperture / double(nSteps);
      TPoint3D loc, glob;

      for (double a1 = -aper_2; a1 < aper_2; a1 += Aa)
      {
        for (double a2 = -aper_2; a2 < aper_2; a2 += Aa)
        {
          loc.x = cos(a1) * cos(a2) * rang;
          loc.y = cos(a1) * sin(a2) * rang;
          loc.z = sin(a1) * rang;
          sensorPose.composePoint(loc, glob);

          this->insertPointFast(
              static_cast<float>(glob.x), static_cast<float>(glob.y), static_cast<float>(glob.z));
        }
      }
    }
    // Only X,Y,Z are filled in: give default values to the other fields of the new points.
    resize(size());
    return true;
  }
  else if (IS_CLASS(obs, CObservationVelodyneScan))
  {
    /********************************************************************
          OBSERVATION TYPE: CObservationVelodyneScan
     ********************************************************************/
    mark_as_modified();

    const auto& o = static_cast<const CObservationVelodyneScan&>(obs);

    // Automatically generate pointcloud if needed:
    if (!o.point_cloud.size()) const_cast<CObservationVelodyneScan&>(o).generatePointCloud();

    if (insertionOptions.fuseWithExisting)
    {
      // Fuse:
      CSimplePointsMap auxMap;
      auxMap.insertionOptions = insertionOptions;
      auxMap.insertionOptions.addToExistingPointsMap = false;
      auxMap.loadFromVelodyneScan(o, robotPose3D);
      fuseWith(
          &auxMap, insertionOptions.minDistBetweenLaserPoints,
          nullptr /* rather than &checkForDeletion which we don't need for 3D observations */);
    }
    else
    {
      // Don't fuse: Simply add
      insertionOptions.addToExistingPointsMap = true;
      loadFromVelodyneScan(o, robotPose3D);
    }
    return true;
  }
  else if (IS_CLASS(obs, CObservationPointCloud))
  {
    mark_as_modified();

    const auto& o = static_cast<const CObservationPointCloud&>(obs);
    ASSERT_(o.pointcloud);

    if (insertionOptions.fuseWithExisting)
    {
      fuseWith(
          o.pointcloud.get(), insertionOptions.minDistBetweenLaserPoints,
          nullptr /* rather than &checkForDeletion which we don't need for 3D observations */);
    }
    else
    {
      // Don't fuse: Simply add
      insertionOptions.addToExistingPointsMap = true;
      this->insertAnotherMap(o.pointcloud.get(), robotPose3D + o.sensorPose);
    }
    return true;
  }
  else if (IS_CLASS(obs, CObservationRotatingScan))
  {
    mark_as_modified();

    const auto& o = static_cast<const CObservationRotatingScan&>(obs);
    ASSERT_(o.rowCount > 0);
    ASSERT_(o.columnCount > 0);

    if (insertionOptions.fuseWithExisting)
    {
      // Build a temporary map from the rotating scan, then fuse.
      CSimplePointsMap auxMap;
      auxMap.insertionOptions = insertionOptions;
      auxMap.insertionOptions.fuseWithExisting = false;
      auxMap.insertionOptions.addToExistingPointsMap = false;
      auxMap.internal_insertObservation(obs, robotPose);
      fuseWith(&auxMap, insertionOptions.minDistBetweenLaserPoints, nullptr);
    }
    else
    {
      // Don't fuse: Simply add

      const auto sensorGlobalPose = robotPose3D + o.sensorPose;

      const size_t N_this = size();
      const size_t N_otherMax = o.rowCount * o.columnCount;

      // Set the new size:
      this->reserve(N_this + N_otherMax);

      // Optimization: detect the case of no transformation needed and
      // avoid the matrix multiplications:
      const bool identity_tf = (sensorGlobalPose == CPose3D::Identity());

      for (size_t r = 0; r < o.rowCount; r++)
      {
        for (size_t c = 0; c < o.columnCount; c++)
        {
          if (!o.rangeImage(r, c)) continue;  // invalid range

          // Translation:
          const auto pt = o.organizedPoints(r, c);

          mrpt::math::TPoint3Df g;
          if (!identity_tf)
            sensorGlobalPose.composePoint(pt.x, pt.y, pt.z, g.x, g.y, g.z);
          else
            g = pt;

          // Add to this map:
          this->insertPointFast(g.x, g.y, g.z);
        }
      }
      // Only X,Y,Z are filled in: give default values to the other fields of the new points.
      resize(size());

      mark_as_modified();
    }
    return true;
  }
  else
  {
    /********************************************************************
          OBSERVATION TYPE: Unknown
    ********************************************************************/
    return false;
  }

  MRPT_END
}

/*---------------------------------------------------------------
Insert the contents of another map into this one, fusing the previous
content with the new one. This means that points very close to existing ones
will be "fused", rather than "added". This prevents the unbounded increase
in size of these class of maps.
 ---------------------------------------------------------------*/
void CPointsMap::fuseWith(
    CPointsMap* otherMap, float minDistForFuse, std::vector<bool>* notFusedPoints)
{
  TMatchingPairList correspondences;
  TPoint3D a, b;
  const CPose2D nullPose(0, 0, 0);

  mark_as_modified();

  // const size_t nThis  =     this->size();
  const size_t nOther = otherMap->size();

  // Find correspondences between this map and the other one:
  // ------------------------------------------------------------
  TMatchingParams params;
  TMatchingExtraResults extraResults;

  params.maxAngularDistForCorrespondence = 0;
  params.maxDistForCorrespondence = minDistForFuse;

  determineMatching2D(
      otherMap,  // The other map
      nullPose,  // The other map's pose
      correspondences, params, extraResults);

  // Initially, all set to "true" -> "not fused".
  if (notFusedPoints)
  {
    notFusedPoints->clear();
    notFusedPoints->reserve(m_x.size() + nOther);
    notFusedPoints->resize(m_x.size(), true);
  }

  // Speeds-up possible memory reallocations:
  reserve(m_x.size() + nOther);

  // Merge matched points from both maps:
  //  AND add new points which have been not matched:
  // -------------------------------------------------
  for (size_t i = 0; i < nOther; i++)
  {
    otherMap->getPoint(i, a);  // Get "local" point into "a"
    // filter NANs:
    if (a.x != a.x) continue;

    const unsigned long w_a = 1;  // Was: otherMap->getPointWeight(i);

    // Find closest correspondence of "a":
    int closestCorr = -1;
    float minDist = std::numeric_limits<float>::max();
    for (auto corrsIt = correspondences.begin(); corrsIt != correspondences.end(); ++corrsIt)
    {
      if (corrsIt->localIdx == i)
      {
        float dist = square(corrsIt->local.x - corrsIt->global.x) +
                     square(corrsIt->local.y - corrsIt->global.y) +
                     square(corrsIt->local.z - corrsIt->global.z);
        if (dist < minDist)
        {
          minDist = dist;
          closestCorr = corrsIt->globalIdx;
        }
      }
    }  // End of for each correspondence...

    if (closestCorr != -1)
    {  // Merge:		FUSION
      getPoint(closestCorr, b);
      unsigned long w_b = 1;  // Was: getPointWeight(closestCorr);

      ASSERT_((w_a + w_b) > 0);

      const float F = 1.0f / static_cast<float>(w_a + w_b);

      const double dwa = static_cast<double>(w_a);
      const double dwb = static_cast<double>(w_b);
      m_x[closestCorr] = static_cast<float>(F * (dwa * a.x + dwb * b.x));
      m_y[closestCorr] = static_cast<float>(F * (dwa * a.y + dwb * b.y));
      m_z[closestCorr] = static_cast<float>(F * (dwa * a.z + dwb * b.z));

      // Was: this->setPointWeight(closestCorr, w_a + w_b);

      // Append to fused points list
      if (notFusedPoints) (*notFusedPoints)[closestCorr] = false;
    }
    else
    {  // New point:	ADDITION
      this->insertPointFast(
          static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z));
      if (notFusedPoints) (*notFusedPoints).push_back(false);
    }
  }
  // Only X,Y,Z are filled in: give default values to the other fields of the new points.
  resize(size());
}

void CPointsMap::loadFromVelodyneScan(
    const mrpt::obs::CObservationVelodyneScan& scan,
    const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  ASSERT_EQUAL_(scan.point_cloud.x.size(), scan.point_cloud.y.size());
  ASSERT_EQUAL_(scan.point_cloud.x.size(), scan.point_cloud.z.size());
  ASSERT_EQUAL_(scan.point_cloud.x.size(), scan.point_cloud.intensity.size());

  if (scan.point_cloud.x.empty())
  {
    return;
  }

  this->mark_as_modified();

  // Insert vs. load and replace:
  if (!insertionOptions.addToExistingPointsMap)
    resize(0);  // Resize to 0 instead of clear() so the std::vector<>
  // memory is not actually deallocated and can be reused.

  // Alloc space:
  const size_t nOldPtsCount = this->size();
  const size_t nScanPts = scan.point_cloud.size();
  const size_t nNewPtsCount = nOldPtsCount + nScanPts;
  this->resize(nNewPtsCount);

  auto* Is = getPointsBufferRef_float_field(POINT_FIELD_INTENSITY);
  ASSERT_(!Is || Is->size() == this->size());

  const float K = 1.0f / 255;  // Intensity scale.

  // global 3D pose:
  CPose3D sensorGlobalPose;
  if (robotPose)
  {
    sensorGlobalPose = *robotPose + scan.sensorPose;
  }
  else
  {
    sensorGlobalPose = scan.sensorPose;
  }

  const mrpt::math::CMatrixDouble44 HM = sensorGlobalPose.getHomogeneousMatrix();

  const double m00 = HM(0, 0), m01 = HM(0, 1), m02 = HM(0, 2), m03 = HM(0, 3);
  const double m10 = HM(1, 0), m11 = HM(1, 1), m12 = HM(1, 2), m13 = HM(1, 3);
  const double m20 = HM(2, 0), m21 = HM(2, 1), m22 = HM(2, 2), m23 = HM(2, 3);

  // Copy points:
  for (size_t i = 0; i < nScanPts; i++)
  {
    const float inten = scan.point_cloud.intensity[i] * K;
    const double lx = scan.point_cloud.x[i];
    const double ly = scan.point_cloud.y[i];
    const double lz = scan.point_cloud.z[i];

    const double gx = m00 * lx + m01 * ly + m02 * lz + m03;
    const double gy = m10 * lx + m11 * ly + m12 * lz + m13;
    const double gz = m20 * lx + m21 * ly + m22 * lz + m23;

    this->setPointFast(
        nOldPtsCount + i, static_cast<float>(gx), static_cast<float>(gy), static_cast<float>(gz));
    if (Is)
    {
      (*Is)[nOldPtsCount + i] = inten;
    }
  }
}

std::vector<std::string> CPointsMap::getPointFieldNames_float_except_xyz() const
{
  const auto all = getPointFieldNames_float();
  std::vector<std::string> result;
  result.reserve(all.size());

  for (auto name : all)
  {
    if (name != "x" && name != "y" && name != "z") result.push_back(name);
  }

  return result;
}

CPointsMap::InsertCtx CPointsMap::prepareForInsertPointsFrom(const CPointsMap& source)
{
  InsertCtx ctx;

  // Mandatory XYZ
  ctx.xs_src = &source.getPointsBufferRef_x();
  ctx.ys_src = &source.getPointsBufferRef_y();
  ctx.zs_src = &source.getPointsBufferRef_z();

  // For each field registered in *this (destination):
  //   • if the source also has it → copy (src_buf points to source vector)
  //   • if the source lacks it   → pad with zero (src_buf = nullptr)
  // This guarantees every destination field vector stays in sync with m_x/y/z
  // even when successive point clouds carry different field sets.

  const auto src_float_names = source.getPointFieldNames_float_except_xyz();
  for (const auto& name : this->getPointFieldNames_float_except_xyz())
  {
    auto* dst_buf = this->getPointsBufferRef_float_field(name);
    if (!dst_buf) continue;

    const auto* src_buf = source.getPointsBufferRef_float_field(name);
    // src_buf == nullptr signals "pad with 0" to insertPointFrom()
    if (src_buf && src_buf->empty()) src_buf = nullptr;
    ctx.float_fields.push_back({src_buf, dst_buf});
  }

  const auto src_double_names = source.getPointFieldNames_double();
  for (const auto& name : this->getPointFieldNames_double())
  {
    auto* dst_buf = this->getPointsBufferRef_double_field(name);
    if (!dst_buf) continue;

    const auto* src_buf = source.getPointsBufferRef_double_field(name);
    if (src_buf && src_buf->empty()) src_buf = nullptr;
    ctx.double_fields.push_back({src_buf, dst_buf});
  }

  for (const auto& name : this->getPointFieldNames_uint16())
  {
    auto* dst_buf = this->getPointsBufferRef_uint16_field(name);
    if (!dst_buf) continue;

    const auto* src_buf = source.getPointsBufferRef_uint16_field(name);
    if (src_buf && src_buf->empty()) src_buf = nullptr;
    ctx.uint16_fields.push_back({src_buf, dst_buf});
  }

  for (const auto& name : this->getPointFieldNames_uint8())
  {
    auto* dst_buf = this->getPointsBufferRef_uint8_field(name);
    if (!dst_buf) continue;

    const auto* src_buf = source.getPointsBufferRef_uint8_field(name);
    if (src_buf && src_buf->empty()) src_buf = nullptr;
    ctx.uint8_fields.push_back({src_buf, dst_buf});
  }

  for (const auto& name : this->getPointFieldNames_uint32())
  {
    auto* dst_buf = this->getPointsBufferRef_uint32_field(name);
    if (!dst_buf) continue;

    const auto* src_buf = source.getPointsBufferRef_uint32_field(name);
    if (src_buf && src_buf->empty()) src_buf = nullptr;
    ctx.uint32_fields.push_back({src_buf, dst_buf});
  }

  return ctx;
}

// =========== API of the NearestNeighborsCapable virtual interface ======
// See docs in base class
void CPointsMap::nn_prepare_for_2d_queries() const
{
  const_cast<CPointsMap*>(this)->kdTreeEnsureIndexBuilt2D();
}
void CPointsMap::nn_prepare_for_3d_queries() const
{
  const_cast<CPointsMap*>(this)->kdTreeEnsureIndexBuilt3D();
}
bool CPointsMap::nn_single_search(
    const mrpt::math::TPoint3Df& query,
    mrpt::math::TPoint3Df& result,
    float& out_dist_sqr,
    uint64_t& resultIndexOrID) const
{
  try
  {
    resultIndexOrID =
        kdTreeClosestPoint3D(query.x, query.y, query.z, result.x, result.y, result.z, out_dist_sqr);
    return true;
  }
  catch (const std::exception&)
  {
    // kdTree*() methods throw on empty map
    return false;
  }
}
bool CPointsMap::nn_single_search(
    const mrpt::math::TPoint2Df& query,
    mrpt::math::TPoint2Df& result,
    float& out_dist_sqr,
    uint64_t& resultIndexOrID) const
{
  try
  {
    resultIndexOrID = kdTreeClosestPoint2D(query.x, query.y, result.x, result.y, out_dist_sqr);
    return true;
  }
  catch (const std::exception&)
  {
    // kdTree*() methods throw on empty map
    return false;
  }
}
void CPointsMap::nn_multiple_search(
    const mrpt::math::TPoint3Df& query,
    const size_t N,
    std::vector<mrpt::math::TPoint3Df>& results,
    std::vector<float>& out_dists_sqr,
    std::vector<uint64_t>& resultIndicesOrIDs) const
{
  std::vector<size_t> idxs;
  kdTreeNClosestPoint3DIdx(query.x, query.y, query.z, N, idxs, out_dists_sqr);
  results.resize(idxs.size());
  resultIndicesOrIDs.resize(idxs.size());
  for (size_t i = 0; i < idxs.size(); i++)
  {
    getPointFast(idxs[i], results[i].x, results[i].y, results[i].z);
    resultIndicesOrIDs[i] = idxs[i];
  }
}
void CPointsMap::nn_multiple_search(
    const mrpt::math::TPoint2Df& query,
    const size_t N,
    std::vector<mrpt::math::TPoint2Df>& results,
    std::vector<float>& out_dists_sqr,
    std::vector<uint64_t>& resultIndicesOrIDs) const
{
  std::vector<size_t> idxs;
  kdTreeNClosestPoint2DIdx(query.x, query.y, N, idxs, out_dists_sqr);
  results.resize(idxs.size());
  resultIndicesOrIDs.resize(idxs.size());
  float dummyZ = 0;
  for (size_t i = 0; i < idxs.size(); i++)
  {
    getPointFast(idxs[i], results[i].x, results[i].y, dummyZ);
    resultIndicesOrIDs[i] = idxs[i];
  }
}
void CPointsMap::nn_radius_search(
    const mrpt::math::TPoint3Df& query,
    const float search_radius_sqr,
    std::vector<mrpt::math::TPoint3Df>& results,
    std::vector<float>& out_dists_sqr,
    std::vector<uint64_t>& resultIndicesOrIDs,
    size_t maxPoints) const
{
  if (maxPoints)
  {
    std::vector<size_t> idxs;
    kdTreeNClosestPoint3DIdx(
        query.x, query.y, query.z, maxPoints, idxs, out_dists_sqr, search_radius_sqr);
    results.resize(idxs.size());
    resultIndicesOrIDs.resize(idxs.size());
    for (size_t i = 0; i < idxs.size(); i++)
    {
      getPointFast(idxs[i], results[i].x, results[i].y, results[i].z);
      resultIndicesOrIDs[i] = idxs[i];
    }
  }
  else
  {
    std::vector<nanoflann::ResultItem<size_t, float>> indices_dist;
    kdTreeRadiusSearch3D(query.x, query.y, query.z, search_radius_sqr, indices_dist);
    const size_t nResults = indices_dist.size();
    results.resize(nResults);
    out_dists_sqr.resize(nResults);
    resultIndicesOrIDs.resize(nResults);
    for (size_t i = 0; i < nResults; i++)
    {
      getPointFast(indices_dist[i].first, results[i].x, results[i].y, results[i].z);
      out_dists_sqr[i] = indices_dist[i].second;
      resultIndicesOrIDs[i] = indices_dist[i].first;
    }
  }
}
void CPointsMap::nn_radius_search(
    const mrpt::math::TPoint2Df& query,
    const float search_radius_sqr,
    std::vector<mrpt::math::TPoint2Df>& results,
    std::vector<float>& out_dists_sqr,
    std::vector<uint64_t>& resultIndicesOrIDs,
    size_t maxPoints) const
{
  if (maxPoints)
  {
    std::vector<size_t> idxs;
    kdTreeNClosestPoint2DIdx(query.x, query.y, maxPoints, idxs, out_dists_sqr, search_radius_sqr);
    results.resize(idxs.size());
    resultIndicesOrIDs.resize(idxs.size());
    float dummyZ = 0;
    for (size_t i = 0; i < idxs.size(); i++)
    {
      getPointFast(idxs[i], results[i].x, results[i].y, dummyZ);
      resultIndicesOrIDs[i] = idxs[i];
    }
  }
  else
  {
    std::vector<nanoflann::ResultItem<size_t, float>> indices_dist;
    kdTreeRadiusSearch2D(query.x, query.y, search_radius_sqr, indices_dist);
    const size_t nResults = indices_dist.size();
    results.resize(nResults);
    out_dists_sqr.resize(nResults);
    resultIndicesOrIDs.resize(nResults);
    float dummyZ = 0;
    for (size_t i = 0; i < nResults; i++)
    {
      getPointFast(indices_dist[i].first, results[i].x, results[i].y, dummyZ);
      out_dists_sqr[i] = indices_dist[i].second;
      resultIndicesOrIDs[i] = indices_dist[i].first;
    }
  }
}

namespace
{
// Returns e.g. "x,y,z,intensity"
std::string listAllFields(const mrpt::maps::CPointsMap& pcd)
{
  std::string ret;

  auto appendFields = [&ret](const std::vector<std::string>& fields)
  {
    for (const auto& f : fields)
    {
      if (!ret.empty())
      {
        ret += ",";
      }
      ret += f;
    }
  };

  appendFields(pcd.getPointFieldNames_float());
  appendFields(pcd.getPointFieldNames_double());
  appendFields(pcd.getPointFieldNames_uint16());
  appendFields(pcd.getPointFieldNames_uint8());
  appendFields(pcd.getPointFieldNames_uint32());

  return ret;
}
}  // namespace

std::string CPointsMap::asString() const
{
  return mrpt::format(
      "Pointcloud map '%s', %s points, fields {%s} bounding box:%s",
      this->GetRuntimeClass()->className,
      mrpt::system::unitsFormat(static_cast<double>(size())).c_str(), listAllFields(*this).c_str(),
      boundingBox().asString().c_str());
}
void CPointsMap::setAllPoints(
    const std::vector<float>& X, const std::vector<float>& Y, const std::vector<float>& Z)
{
  const size_t N = X.size();
  ASSERT_EQUAL_(X.size(), Y.size());
  ASSERT_EQUAL_(Z.size(), X.size());
  this->setSize(N);
  for (size_t i = 0; i < N; i++) this->setPointFast(i, X[i], Y[i], Z[i]);
  mark_as_modified();
}
void CPointsMap::setAllPoints(const std::vector<float>& X, const std::vector<float>& Y)
{
  const size_t N = X.size();
  ASSERT_EQUAL_(X.size(), Y.size());
  this->setSize(N);
  for (size_t i = 0; i < N; i++) this->setPointFast(i, X[i], Y[i], 0.0f);
  mark_as_modified();
}

bool CPointsMap::hasColor_u8() const
{
  return hasPointField(POINT_FIELD_COLOR_Ru8) && hasPointField(POINT_FIELD_COLOR_Gu8) &&
         hasPointField(POINT_FIELD_COLOR_Bu8);
}

bool CPointsMap::hasColor_f() const
{
  return hasPointField(POINT_FIELD_COLOR_Rf) && hasPointField(POINT_FIELD_COLOR_Gf) &&
         hasPointField(POINT_FIELD_COLOR_Bf);
}

bool CPointsMap::loadFromKittiVelodyneFile(const std::string& filename)
{
  try
  {
    mrpt::io::CCompressedInputStream f_gz;
    mrpt::io::CFileInputStream f_normal;
    mrpt::io::CStream* f = nullptr;

    // Compressed files are identified by their extension, or by the zstd
    // magic number, which is not a plausible first XYZI record:
    const auto ext = mrpt::system::extractFileExtension(filename);
    if (ext == "gz" || ext == "zst" ||
        mrpt::io::detect_compression(filename) == mrpt::io::CompressionType::Zstd)
    {
      if (f_gz.open(filename)) f = &f_gz;
    }
    else
    {
      if (f_normal.open(filename)) f = &f_normal;
    }
    if (!f)
    {
      THROW_EXCEPTION_FMT("Could not open thefile: `%s`", filename.c_str());
    }

    // Plain (non-gzipped) files know their total size upfront, so a
    // truncated file (not a multiple of one XYZI record) can be detected
    // here. gzip streams don't expose a reliable total size without fully
    // decompressing, so they rely on the record-read loop below instead
    // (see CFileInputStream::Read()'s all-or-nothing contract: a mid-record
    // EOF is reported as nRead==0, indistinguishable from a clean EOF).
    if (f == &f_normal && (f_normal.getTotalBytesCount() % (sizeof(float) * 4)) != 0)
    {
      THROW_EXCEPTION_FMT(
          "File size is not a multiple of one XYZI record (truncated or "
          "corrupted file?): `%s`",
          filename.c_str());
    }

    this->clear();
    this->registerField_float(POINT_FIELD_INTENSITY);
    this->reserve(100000);

    for (;;)
    {
      constexpr std::size_t nToRead = sizeof(float) * 4;
      float xyzi[4];
      std::size_t nRead = f->Read(&xyzi, nToRead);
      if (nRead == 0)
      {
        break;  // EOF
      }
      else if (nRead == nToRead)
      {
        m_x.push_back(xyzi[0]);
        m_y.push_back(xyzi[1]);
        m_z.push_back(xyzi[2]);
        this->insertPointField_float(POINT_FIELD_INTENSITY, xyzi[3]);
      }
      else
      {
        THROW_EXCEPTION(
            "Unexpected EOF at the middle of a XYZI record (truncated or corrupted file?)");
      }
    }
    this->mark_as_modified();
    return true;
  }
  catch (const std::exception& e)
  {
    std::cerr << "[loadFromKittiVelodyneFile] " << e.what() << "\n";
    return false;
  }
}

bool CPointsMap::saveToKittiVelodyneFile(const std::string& filename) const
{
  try
  {
    ASSERT_(this->hasPointField(POINT_FIELD_INTENSITY));

    auto* Is = this->getPointsBufferRef_float_field(POINT_FIELD_INTENSITY);
    ASSERT_(Is);
    ASSERT_EQUAL_(Is->size(), m_x.size());

    // Plain data (the KITTI format) unless the extension asks for compression:
    const auto ext = mrpt::system::extractFileExtension(filename);
    auto compression = mrpt::io::CompressionType::None;
    if (ext == "gz")
    {
      compression = mrpt::io::CompressionType::Gzip;
    }
    else if (ext == "zst")
    {
      compression = mrpt::io::CompressionType::Zstd;
    }
    mrpt::io::CCompressedOutputStream f(
        filename, mrpt::io::OpenMode::TRUNCATE, mrpt::io::CompressionOptions(compression));

    for (size_t i = 0; i < m_x.size(); i++)
    {
      const float xyzi[4] = {m_x[i], m_y[i], m_z[i], (*Is)[i]};
      const auto toWrite = sizeof(float) * 4;
      std::size_t nWr = f.Write(&xyzi, toWrite);
      ASSERT_EQUAL_(nWr, toWrite);
    }
    return true;
  }
  catch (const std::exception& e)
  {
    std::cerr << "[saveToKittiVelodyneFile] " << e.what() << "\n";
    return false;
  }
}

std::map<std::string, mrpt::config::CLoadableOptions*> CPointsMap::optionsByName()
{
  return {
      { "insertionOptions",  &insertionOptions},
      {"likelihoodOptions", &likelihoodOptions},
      {    "renderOptions",     &renderOptions},
  };
}
