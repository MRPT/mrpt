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

#include <mrpt/poses/CPose3D.h>

#include <cstdint>
#include <string>

namespace mrpt::obs
{
/** Used in CObservation3DRangeScan::unprojectInto()
 * \ingroup mrpt_obs_grp
 */
struct T3DPointsProjectionParams
{
  T3DPointsProjectionParams() = default;

  /** (Default: false) If false, local (sensor-centric) coordinates of points
   * are generated. Otherwise, points are transformed with \a sensorPose.
   * Furthermore, if provided, those coordinates are transformed with \a
   * robotPoseInTheWorld */
  bool takeIntoAccountSensorPoseOnRobot = false;

  /** (Default: none) Read takeIntoAccountSensorPoseOnRobot */
  std::optional<mrpt::poses::CPose3D> robotPoseInTheWorld = std::nullopt;

  /** (Default:true) If possible, use SSE2 optimized code. */
  bool USE_SSE2 = true;

  /** (Default:false) set to true if you want an organized point cloud */
  bool MAKE_ORGANIZED = false;

  /** (Default:1) If !=1, split the range image in blocks of DxD
   * (D=decimation), and only generates one point per block, with the minimum
   * valid range. */
  uint8_t decimation = 1;

  /** If empty, the main rangeImage layer will be unprojected. Otherwise, put
   * here the name of the layer you want to unproject, from those available in
   * rangeImageOtherLayers. */
  std::string layer;

  /** (Default=false) If set to `true`, depth image points that do not project
   * into the intensity image (hence, without a color) are not included in the
   * output point cloud (in organized clouds, they are marked as invalid
   * points instead). Only used when the output cloud has colors and the
   * observation has an intensity image.
   * \note (New in MRPT 2.4.7)
   */
  bool onlyPointsWithIntensityColor = false;
};

}  // namespace mrpt::obs
