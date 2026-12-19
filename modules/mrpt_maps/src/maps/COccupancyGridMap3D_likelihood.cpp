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
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>

using namespace mrpt::maps;

// Observation likelihoods are not implemented yet for this map: it reports
// that it cannot evaluate them, and returns a neutral log-likelihood, so it
// does not break the fusion of likelihoods in a CMultiMetricMap.
double COccupancyGridMap3D::internal_computeObservationLikelihood(
    [[maybe_unused]] const mrpt::obs::CObservation& obs,
    [[maybe_unused]] const mrpt::poses::CPose3D& takenFrom3D) const
{
  return .0;
}

bool COccupancyGridMap3D::internal_canComputeObservationLikelihood(
    [[maybe_unused]] const mrpt::obs::CObservation& obs) const
{
  return false;
}

void COccupancyGridMap3D::TInsertionOptions::loadFromConfigFile(
    const mrpt::config::CConfigFileBase& iniFile, const std::string& section)
{
  MRPT_LOAD_CONFIG_VAR(maxDistanceInsertion, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(maxOccupancyUpdateCertainty, float, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(maxFreenessUpdateCertainty, float, iniFile, section);
  {
    int _tmp = iniFile.read_int(section, "decimation", decimation);
    decimation = static_cast<uint16_t>(_tmp);
  }
  MRPT_LOAD_CONFIG_VAR_CAST(decimation_3d_range, int, uint16_t, iniFile, section);
  MRPT_LOAD_CONFIG_VAR(raytraceEmptyCells, bool, iniFile, section);
}

void COccupancyGridMap3D::TInsertionOptions::saveToConfigFile(
    mrpt::config::CConfigFileBase& c, const std::string& s) const
{
  MRPT_SAVE_CONFIG_VAR_COMMENT(
      maxDistanceInsertion, "Largest distance at which voxels are updated (Default: 15 meters)");
  MRPT_SAVE_CONFIG_VAR_COMMENT(
      maxOccupancyUpdateCertainty,
      "A value in the range [0.5,1] used for updating voxel with a Bayesian "
      "approach (default 0.65)");
  MRPT_SAVE_CONFIG_VAR_COMMENT(
      maxFreenessUpdateCertainty,
      "A value in the range [0.5,1] for updating a free voxel. (default=0 "
      "means use the same than maxOccupancyUpdateCertainty)");
  MRPT_SAVE_CONFIG_VAR_COMMENT(
      decimation, "Specify the decimation of the range scan (default=1: take all)");
  MRPT_SAVE_CONFIG_VAR_COMMENT(
      decimation_3d_range,
      "Decimation of 3D range scans: one point per block of NxN range pixels (default=8)");
  MRPT_SAVE_CONFIG_VAR_COMMENT(
      raytraceEmptyCells,
      "If true, mark the voxels along each ray as free; if false, only update the ray end points "
      "(default=true)");
}
