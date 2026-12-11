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

#include <mrpt/obs/CObservation.h>
#include <mrpt/poses/CPose3D.h>

namespace mrpt::obs
{
/** Declares a class derived from "CObservation" that encapsules a single
 * short-range reflectivity measurement.
 *    This can be used for example to store readings from IR sensors (Lego
 * Mindstorm NXT, etc...).
 *
 * **Serializable:** supports `mrpt::serialization::CArchive` and schema (e.g.
 * JSON) serialization.
 *
 * \sa mrpt::obs::CReflectivityGridMap2D, CObservation
 * \ingroup mrpt_obs_grp
 */
class CObservationReflectivity : public CObservation
{
  DEFINE_SERIALIZABLE(CObservationReflectivity, mrpt::obs)
  DEFINE_SCHEMA_SERIALIZABLE()

 public:
  /** The read reflectivity level, in the range [0,1] (0=black, 1=white).
   */
  float reflectivityLevel{0.5f};

  /** The channel for this observation. If channel=-1, it can be inserted into
   * any CReflectivityGridMap2D. Otherwise, it can only be inserted into
   * reflectivity maps with the same channel. (Default=-1)
   */
  int16_t channel{-1};

  /** The pose of this sensor in robot's local coordinates.
   */
  mrpt::poses::CPose3D sensorPose;

  /** 1-sigma of the sensor Gaussian noise (in the same normalized units than
   * \a reflectivityLevel)
   */
  float sensorStdNoise{0.2f};

  // See base class docs
  mrpt::poses::CPose3D getSensorPose() const override { return sensorPose; }
  void setSensorPose(const mrpt::poses::CPose3D& newSensorPose) override
  {
    sensorPose = newSensorPose;
  }
  void getDescriptionAsText(std::ostream& o) const override;

  // See base class docs:
  bool exportTxtSupported() const override { return true; }
  std::string exportTxtHeader() const override;
  std::string exportTxtDataRow() const override;

};  // End of class def.

}  // namespace mrpt::obs
