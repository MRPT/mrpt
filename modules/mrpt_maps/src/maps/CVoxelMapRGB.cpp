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

#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/maps/CVoxelMapRGB.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/serialization/CArchive.h>

#include <algorithm>
#include <cmath>
#include <mrpt/maps/bonxai/serialization.hpp>

using namespace mrpt::maps;
using namespace std::string_literals;  // "..."s

//  =========== Begin of Map definition ============
MAP_DEFINITION_REGISTER("mrpt::maps::CVoxelMapRGB,voxelMapRGB", mrpt::maps::CVoxelMapRGB)

CVoxelMapRGB::TMapDefinition::TMapDefinition() = default;
void CVoxelMapRGB::TMapDefinition::loadFromConfigFile_map_specific(
    const mrpt::config::CConfigFileBase& source, const std::string& sectionNamePrefix)
{
  // [<sectionNamePrefix>+"_creationOpts"]
  const std::string sSectCreation = sectionNamePrefix + "_creationOpts"s;
  MRPT_LOAD_CONFIG_VAR(resolution, double, source, sSectCreation);

  insertionOpts.loadFromConfigFile(source, sectionNamePrefix + "_insertOpts"s);
  likelihoodOpts.loadFromConfigFile(source, sectionNamePrefix + "_likelihoodOpts"s);
}

void CVoxelMapRGB::TMapDefinition::dumpToTextStream_map_specific(std::ostream& out) const
{
  LOADABLEOPTS_DUMP_VAR(resolution, double);

  this->insertionOpts.dumpToTextStream(out);
  this->likelihoodOpts.dumpToTextStream(out);
}

mrpt::maps::CMetricMap::Ptr CVoxelMapRGB::internal_CreateFromMapDefinition(
    const mrpt::maps::TMetricMapInitializer& _def)
{
  const CVoxelMapRGB::TMapDefinition& def =
      *dynamic_cast<const CVoxelMapRGB::TMapDefinition*>(&_def);
  auto obj = CVoxelMapRGB::Create(def.resolution);
  obj->insertionOptions = def.insertionOpts;
  obj->likelihoodOptions = def.likelihoodOpts;
  return obj;
}
//  =========== End of Map definition Block =========

IMPLEMENTS_SERIALIZABLE(CVoxelMapRGB, CMetricMap, mrpt::maps)

CVoxelMapRGB::CVoxelMapRGB(double resolution, uint8_t inner_bits, uint8_t leaf_bits) :
    CVoxelMapOccupancyBase(resolution, inner_bits, leaf_bits)
{
}

/*---------------------------------------------------------------
            Constructor
  ---------------------------------------------------------------*/
CVoxelMapRGB::~CVoxelMapRGB() = default;

uint8_t CVoxelMapRGB::serializeGetVersion() const { return 0; }
void CVoxelMapRGB::serializeTo(mrpt::serialization::CArchive& out) const
{
  insertionOptions.writeToStream(out);
  likelihoodOptions.writeToStream(out);
  renderingOptions.writeToStream(out);  // Added in v1
  out << genericMapParams;

  // grid data:
  std::stringstream ss;
  Bonxai::Serialize(ss, grid());
  out << ss.str();
}

void CVoxelMapRGB::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    {
      insertionOptions.readFromStream(in);
      likelihoodOptions.readFromStream(in);
      renderingOptions.readFromStream(in);
      in >> genericMapParams;

      this->clear();

      // grid data:
      std::string msg;
      in >> msg;
      std::istringstream ifile(msg, std::ios::binary);

      char header[256];
      ifile.getline(header, 256);
      Bonxai::HeaderInfo info = Bonxai::GetHeaderInfo(header);

      m_impl = std::make_unique<Impl>(Bonxai::Deserialize<voxel_node_t>(ifile, info));
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

namespace
{
// Running average of an 8-bit color channel, after `n` previous observations,
// with a new value in [0,1]. Rounded to the nearest level: truncating would
// drift down with float rounding errors.
uint8_t mergeColorChannel(uint8_t oldValue, uint32_t n, float newValue)
{
  const double avg = (static_cast<double>(oldValue) * n + 255.0 * static_cast<double>(newValue)) /
                     (static_cast<double>(n) + 1.0);
  return static_cast<uint8_t>(std::clamp(std::lround(avg), 0L, 255L));
}
}  // namespace

bool CVoxelMapRGB::internal_insertObservation_3DScan(
    const mrpt::obs::CObservation3DRangeScan& obs,
    const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  mrpt::maps::CGenericPointsMap colPts;

  // Colors are only available when unprojecting a range image with an
  // intensity image:
  bool hasColors = false;

  if (obs.hasRangeImage)
  {
    mrpt::obs::T3DPointsProjectionParams pp;
    pp.takeIntoAccountSensorPoseOnRobot = true;
    pp.robotPoseInTheWorld = robotPose;

    hasColors = obs.hasIntensityImage;
    if (hasColors)
    {
      // unprojectInto() only fills in colors if the map has these fields:
      colPts.registerField_float(CPointsMap::POINT_FIELD_COLOR_Rf);
      colPts.registerField_float(CPointsMap::POINT_FIELD_COLOR_Gf);
      colPts.registerField_float(CPointsMap::POINT_FIELD_COLOR_Bf);
    }

    // remove const (keep walking...)
    auto& oobs = const_cast<mrpt::obs::CObservation3DRangeScan&>(obs);
    oobs.unprojectInto(colPts, pp);
  }
  else if (obs.hasPoints3D)
  {
    // Use the existing points, given wrt the sensor:
    obs.load();  // in case they are externally stored
    const mrpt::poses::CPose3D sensorPose =
        robotPose ? (*robotPose + obs.sensorPose) : obs.sensorPose;
    const size_t n = obs.points3D_x.size();
    colPts.reserve(n);
    for (size_t i = 0; i < n; i++)
    {
      const float lx = obs.points3D_x[i];
      const float ly = obs.points3D_y[i];
      const float lz = obs.points3D_z[i];
      if (lx == 0 && ly == 0 && lz == 0)
      {
        continue;  // invalid point, by convention
      }
      float gx = 0;
      float gy = 0;
      float gz = 0;
      sensorPose.composePoint(lx, ly, lz, gx, gy, gz);
      colPts.insertPointFast(gx, gy, gz);
    }
  }

  if (colPts.empty())
  {
    return false;
  }

  mrpt::math::TPoint3D sensorPt;
  const mrpt::poses::CPose3D localSensorPose = obs.getSensorPose();
  if (robotPose)
  {
    // compose:
    sensorPt = (*robotPose + localSensorPose).translation();
  }
  else
  {
    sensorPt = localSensorPose.translation();
  }

  // Occupancy, as for any other observation:
  if (insertionOptions.ray_trace_free_space)
  {
    insertPointCloudAsRays(colPts, sensorPt);
  }
  else
  {
    insertPointCloudAsEndPoints(colPts, sensorPt);
  }

  if (!hasColors)
  {
    return true;
  }

  // RGB color of the voxels of the ray end points:
  const auto& xs = colPts.getPointsBufferRef_x();
  const auto& ys = colPts.getPointsBufferRef_y();
  const auto& zs = colPts.getPointsBufferRef_z();

  const auto maxSqrDist = mrpt::square(insertionOptions.max_range);

  for (size_t i = 0; i < xs.size(); i += insertionOptions.decimation)
  {
    if (insertionOptions.max_range > 0 &&
        (mrpt::math::TPoint3D(xs[i], ys[i], zs[i]) - sensorPt).sqrNorm() > maxSqrDist)
    {
      continue;  // skip
    }

    voxel_node_t* cell = base_t::m_impl->accessor.value(
        Bonxai::PosToCoord({xs[i], ys[i], zs[i]}, base_t::m_impl->grid.inv_resolution),
        false /*create*/);
    if (!cell)
    {
      continue;  // Not updated as a ray end point
    }

    // merge color:
    const uint32_t n = cell->numColObs;
    cell->color.R = mergeColorChannel(
        cell->color.R, n, colPts.getPointField_float(i, CPointsMap::POINT_FIELD_COLOR_Rf));
    cell->color.G = mergeColorChannel(
        cell->color.G, n, colPts.getPointField_float(i, CPointsMap::POINT_FIELD_COLOR_Gf));
    cell->color.B = mergeColorChannel(
        cell->color.B, n, colPts.getPointField_float(i, CPointsMap::POINT_FIELD_COLOR_Bf));
    cell->numColObs++;
  }

  return true;
}

bool CVoxelMapRGB::internal_insertObservation(
    const mrpt::obs::CObservation& obs, const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  // Remove distant voxel option?
  if (insertionOptions.remove_voxels_farther_than > 0)
  {
    // Even if the observation turns out to have no points:
    markAsChanged();

    mrpt::math::TPoint3D sensorPt;
    const mrpt::poses::CPose3D localSensorPose = obs.getSensorPose();
    if (robotPose)
    {
      // compose:
      sensorPt = (*robotPose + localSensorPose).translation();
    }
    else
    {
      sensorPt = localSensorPose.translation();
    }

    const int distInGrid = static_cast<int>(
        std::ceil(insertionOptions.remove_voxels_farther_than * m_impl->grid.inv_resolution));

    const auto idxCurObs = Bonxai::PosToCoord(
        {sensorPt.x, sensorPt.y, sensorPt.z}, base_t::m_impl->grid.inv_resolution);

    this->m_impl->grid.forEachCell(
        [&](voxel_node_t& v, const Bonxai::CoordT& c)
        {
          // manhattan distance:
          const int dist = mrpt::max3(
              std::abs(c.x - idxCurObs.x), std::abs(c.y - idxCurObs.y),
              std::abs(c.z - idxCurObs.z));
          if (dist < distInGrid)
          {
            return;
          }
          // delete:
          // Bonxai doesn't seem to have an erase()...
          v.occupancyRef() = {};  // reset to "unseen voxel"
        });
  }

  // Auxiliary 3D point cloud:
  if (auto obs3Dscan = dynamic_cast<const mrpt::obs::CObservation3DRangeScan*>(&obs); obs3Dscan)
  {
    return internal_insertObservation_3DScan(*obs3Dscan, robotPose);
  }
  else
  {
    return internal_insertObservation_default(obs, robotPose);
  }
}

bool CVoxelMapRGB::internal_insertObservation_default(
    const mrpt::obs::CObservation& obs, const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  // build aux 3D pointcloud:
  mrpt::maps::CSimplePointsMap pts;
  pts.insertObservation(obs, robotPose);

  if (pts.empty())
  {
    return false;
  }

  mrpt::math::TPoint3D sensorPt;
  const mrpt::poses::CPose3D localSensorPose = obs.getSensorPose();
  if (robotPose)
  {
    // compose:
    sensorPt = (*robotPose + localSensorPose).translation();
  }
  else
  {
    sensorPt = localSensorPose.translation();
  }

  // Insert rays:
  if (insertionOptions.ray_trace_free_space)
    insertPointCloudAsRays(pts, sensorPt);
  else
    insertPointCloudAsEndPoints(pts, sensorPt);
  return true;
}

double CVoxelMapRGB::internal_computeObservationLikelihood(
    const mrpt::obs::CObservation& obs, const mrpt::poses::CPose3D& takenFrom) const
{
  // build aux 3D pointcloud:
  mrpt::maps::CSimplePointsMap pts;
  pts.insertObservation(obs, takenFrom);

  if (pts.empty())
  {
    return 0;
  }

  double log_lik = .0;  // cummulative log likelihoo

  auto lambdaPointLikelihood = [&](float x, float y, float z)
  {
    double probOcc = 0;
    const bool voxelExists = getPointOccupancy(x, y, z, probOcc);
    if (!voxelExists)
    {
      return;
    }
    log_lik += probOcc;
  };

  const auto& xs = pts.getPointsBufferRef_x();
  const auto& ys = pts.getPointsBufferRef_y();
  const auto& zs = pts.getPointsBufferRef_z();

  if (pts.size() <= likelihoodOptions.decimate_up_to)
  {
    for (size_t i = 0; i < pts.size(); ++i) lambdaPointLikelihood(xs[i], ys[i], zs[i]);
  }
  else
  {
    const double delta = static_cast<double>(pts.size()) / likelihoodOptions.decimate_up_to;

    for (size_t i = 0; i < likelihoodOptions.decimate_up_to; ++i)
    {
      const auto idx = static_cast<size_t>(static_cast<double>(i) * delta);
      lambdaPointLikelihood(xs[idx], ys[idx], zs[idx]);
    }
  }

  return log_lik;
}
