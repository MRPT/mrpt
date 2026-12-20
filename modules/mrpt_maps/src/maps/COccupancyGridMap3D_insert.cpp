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

#include <mrpt/maps/COccupancyGridMap3D.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3D.h>

#include <cmath>
#include <cstdint>

using namespace mrpt::maps;

namespace
{
// Bits of the fractional part of the fixed-point voxel coordinates used in
// ray tracing:
constexpr int FRBITS = 24;
constexpr double FR_SCALE = static_cast<double>(int64_t(1) << FRBITS);

// A coordinate as a fixed-point number, in voxel units from the grid origin:
int64_t toFixedPoint(double coord, double coordMin, double resolution)
{
  return static_cast<int64_t>(std::llround((coord - coordMin) / resolution * FR_SCALE));
}
}  // namespace

bool COccupancyGridMap3D::internal_insertObservation(
    const mrpt::obs::CObservation& obs, const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  MRPT_START

  const mrpt::poses::CPose3D robotPose3D = (robotPose) ? *robotPose : mrpt::poses::CPose3D();

  if (auto* o = dynamic_cast<const mrpt::obs::CObservation2DRangeScan*>(&obs); o != nullptr)
  {
    this->internal_insertObservationScan2D(*o, robotPose3D);
    return true;
  }
  if (auto* o = dynamic_cast<const mrpt::obs::CObservation3DRangeScan*>(&obs); o != nullptr)
  {
    this->internal_insertObservationScan3D(*o, robotPose3D);
    return true;
  }
  if (auto* o = dynamic_cast<const mrpt::obs::CObservationPointCloud*>(&obs); o != nullptr)
  {
    this->internal_insertObservationPointCloud(*o, robotPose3D);
    return true;
  }

  return false;

  MRPT_END
}

void COccupancyGridMap3D::internal_insertObservationScan2D(
    const mrpt::obs::CObservation2DRangeScan& o, const mrpt::poses::CPose3D& robotPose)
{
  MRPT_START

  // Convert to point cloud:
  mrpt::maps::CSimplePointsMap pts;
  pts.insertionOptions.also_interpolate = false;
  pts.insertionOptions.addToExistingPointsMap = true;
  pts.insertionOptions.fuseWithExisting = false;
  pts.insertionOptions.insertInvalidPoints = false;
  pts.insertionOptions.minDistBetweenLaserPoints = .0;  // insert all

  pts.loadFromRangeScan(o, robotPose);

  const auto sensorPose3D = robotPose + o.sensorPose;
  const auto sensorPt = mrpt::math::TPoint3D(sensorPose3D.asTPose());
  insertPointCloud(sensorPt, pts);

  MRPT_END
}

void COccupancyGridMap3D::insertPointCloud(
    const mrpt::math::TPoint3D& sensorPt,
    const mrpt::maps::CPointsMap& pts,
    const float maxValidRange,
    const std::optional<poses::CPose3D>& robotPose)
{
  MRPT_START

  const auto& xs = pts.getPointsBufferRef_x();
  const auto& ys = pts.getPointsBufferRef_y();
  const auto& zs = pts.getPointsBufferRef_z();

  const double maxDistanceInsertion = insertionOptions.maxDistanceInsertion;
  ASSERT_GE_(insertionOptions.decimation, 1);

  // Process points one by one as rays:
  for (std::size_t idx = 0; idx < xs.size(); idx += insertionOptions.decimation)
  {
    auto pt = mrpt::math::TPoint3D(xs[idx], ys[idx], zs[idx]);
    if (robotPose)
    {
      pt = robotPose->composePoint(pt);
    }

    const mrpt::math::TVector3D ray = pt - sensorPt;
    const double range = ray.norm();

    // Points beyond maxValidRange are not echoes:
    bool endIsOccupied = range <= static_cast<double>(maxValidRange);

    // Rays longer than the limit are truncated, and their end is not an obstacle:
    if (range > maxDistanceInsertion)
    {
      pt = sensorPt + ray * (maxDistanceInsertion / range);
      endIsOccupied = false;
    }

    insertRay(sensorPt, pt, endIsOccupied);
  }

  MRPT_END
}

void COccupancyGridMap3D::internal_insertObservationScan3D(
    const mrpt::obs::CObservation3DRangeScan& o, const mrpt::poses::CPose3D& robotPose)
{
  MRPT_START

  // Depth -> 3D points:
  mrpt::maps::CSimplePointsMap pts;
  mrpt::obs::T3DPointsProjectionParams pp;
  pp.takeIntoAccountSensorPoseOnRobot = false;  // done below
  ASSERT_GE_(insertionOptions.decimation_3d_range, 1);
  ASSERT_LE_(insertionOptions.decimation_3d_range, 255);
  pp.decimation = static_cast<uint8_t>(insertionOptions.decimation_3d_range);

  const_cast<mrpt::obs::CObservation3DRangeScan&>(o).unprojectInto(pts, pp);

  const auto sensorPose3D = robotPose + o.sensorPose;
  // Shift everything to its proper pose in the global frame:
  pts.changeCoordinatesReference(sensorPose3D);

  // All unprojected points are valid ranges. Note that o.maxRange may be a
  // limit on depth, not on the distance to the sensor, so it is not used here.
  const auto sensorPt = mrpt::math::TPoint3D(sensorPose3D.asTPose());
  insertPointCloud(sensorPt, pts);

  MRPT_END
}

void COccupancyGridMap3D::insertRay(
    const mrpt::math::TPoint3D& sensor, const mrpt::math::TPoint3D& end, bool endIsOccupied)
{
  MRPT_START

  // the occupied and free probabilities:
  const float maxCertainty = insertionOptions.maxOccupancyUpdateCertainty;
  float maxFreeCertainty = insertionOptions.maxFreenessUpdateCertainty;
  if (maxFreeCertainty == .0f) maxFreeCertainty = maxCertainty;

  const voxelType logodd_observation_free = std::max<voxelType>(1, p2l(maxFreeCertainty));
  const voxelType logodd_observation_occupied = 3 * std::max<voxelType>(1, p2l(maxCertainty));

  // saturation limits:
  const voxelType logodd_thres_occupied =
      CLogOddsGridMap3D<voxelType>::CELLTYPE_MIN + logodd_observation_occupied;
  const voxelType logodd_thres_free =
      CLogOddsGridMap3D<voxelType>::CELLTYPE_MAX - logodd_observation_free;

  // Start and end points as fixed-point voxel coordinates, so rays are
  // traced from and to the actual points, not from voxel corners:
  const double resXY = m_grid.getResolutionXY();
  const double resZ = m_grid.getResolutionZ();

  int64_t frCX = toFixedPoint(sensor.x, m_grid.getXMin(), resXY);
  int64_t frCY = toFixedPoint(sensor.y, m_grid.getYMin(), resXY);
  int64_t frCZ = toFixedPoint(sensor.z, m_grid.getZMin(), resZ);

  const int64_t frEX = toFixedPoint(end.x, m_grid.getXMin(), resXY);
  const int64_t frEY = toFixedPoint(end.y, m_grid.getYMin(), resXY);
  const int64_t frEZ = toFixedPoint(end.z, m_grid.getZMin(), resZ);

  // Start: (in cell index units)
  int cx = static_cast<int>(frCX >> FRBITS);
  int cy = static_cast<int>(frCY >> FRBITS);
  int cz = static_cast<int>(frCZ >> FRBITS);

  // End: (in cell index units)
  const int trg_cx = static_cast<int>(frEX >> FRBITS);
  const int trg_cy = static_cast<int>(frEY >> FRBITS);
  const int trg_cz = static_cast<int>(frEZ >> FRBITS);

  // Skip if totally out of bounds:
  if (m_grid.isOutOfBounds(cx, cy, cz))
  {
    return;
  }
  // The occupied cell at the end:
  if (endIsOccupied)
  {
    updateCell_fast_occupied(
        trg_cx, trg_cy, trg_cz, logodd_observation_occupied, logodd_thres_occupied);
  }

  if (!insertionOptions.raytraceEmptyCells)
  {
    return;  // done!
  }

  const int nStepsRay =
      mrpt::max3(std::abs(trg_cx - cx), std::abs(trg_cy - cy), std::abs(trg_cz - cz));
  if (!nStepsRay)
  {
    return;  // May be...
  }

  // Increments at each raytracing step, which visits the next voxel along the
  // dominant axis:
  const int64_t frAcx = (frEX - frCX) / nStepsRay;
  const int64_t frAcy = (frEY - frCY) / nStepsRay;
  const int64_t frAcz = (frEZ - frCZ) / nStepsRay;

  for (int nStep = 0; nStep < nStepsRay; nStep++)
  {
    updateCell_fast_free(cx, cy, cz, logodd_observation_free, logodd_thres_free);

    frCX += frAcx;
    frCY += frAcy;
    frCZ += frAcz;

    cx = static_cast<int>(frCX >> FRBITS);
    cy = static_cast<int>(frCY >> FRBITS);
    cz = static_cast<int>(frCZ >> FRBITS);

    // Already out of bounds?
    if (m_grid.isOutOfBounds(cx, cy, cz))
    {
      break;
    }
  }

  MRPT_END
}

void COccupancyGridMap3D::internal_insertObservationPointCloud(
    const mrpt::obs::CObservationPointCloud& o, const mrpt::poses::CPose3D& robotPose)
{
  MRPT_START

  if (!o.pointcloud)
  {
    return;
  }
  const auto sensorPose3D = robotPose + o.sensorPose;

  const auto sensorPt = mrpt::math::TPoint3D(sensorPose3D.asTPose());
  insertPointCloud(sensorPt, *o.pointcloud, insertionOptions.maxDistanceInsertion, sensorPose3D);

  MRPT_END
}

void COccupancyGridMap3D::OnPostSuccesfulInsertObs(const mrpt::obs::CObservation&)
{
  m_is_empty = false;
}

void COccupancyGridMap3D::TLikelihoodOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& iniFile, const std::string& section)
{
  likelihoodMethod = iniFile.read_enum(section, "likelihoodMethod", likelihoodMethod);

  MRPT_LOAD_CONFIG_VAR(LF_stdHit, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(LF_zHit, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(LF_zRandom, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(LF_maxRange, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(LF_decimation, uint32_t, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(LF_maxCorrsDistance, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(LF_useSquareDist, bool, iniFile, section);

  MRPT_LOAD_CONFIG_VAR(rayTracing_stdHit, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(rayTracing_decimation, int, iniFile, section);
}

void COccupancyGridMap3D::TLikelihoodOptions::saveToConfigFile(
    mrpt::config::CConfigFileBase& c, const std::string& s) const
{
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_stdHit, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_zHit, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_zRandom, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_maxRange, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_decimation, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_maxCorrsDistance, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(LF_useSquareDist, "");

  MRPT_SAVE_CONFIG_VAR_COMMENT(rayTracing_stdHit, "");
  MRPT_SAVE_CONFIG_VAR_COMMENT(rayTracing_decimation, "");
}
