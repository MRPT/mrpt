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

#include <mrpt/img/CImage.h>
#include <mrpt/math/CMatrixF.h>
#include <mrpt/math/CPolygon.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CSerializable.h>
#include <mrpt/viz/pointcloud_adapters.h>

namespace mrpt
{
namespace obs
{
//	namespace detail {
//		// Implemented in CObservationRGBD360_project3D_impl.h
//		template <class POINTMAP>
//		void unprojectInto(CObservationRGBD360 &src_obs,
// POINTMAP &dest_pointcloud, const bool takeIntoAccountSensorPoseOnRobot, const
// mrpt::poses::CPose3D * robotPoseInTheWorld, const bool PROJ3D_USE_LUT);
//	}

/** An omnidirectional RGB+D observation from a set of NUM_SENSORS RGB+D
 * cameras, as grabbed by mrpt::hwdrivers::COpenNI2_RGBD360.
 *
 * For each sensor, it can carry:
 *    - A range image (`rangeImages[i]`, if `hasRangeImage`): each entry
 *      `rangeImages[i](ROW,COLUMN)` is a range, in units of `rangeUnits`
 *      meters.
 *    - An intensity (grayscale or RGB) image (`intensityImages[i]`, if
 *      `hasIntensityImage`).
 *
 * The 2D images and matrices are stored as common images, with an up->down
 * rows order and left->right, as usual.
 * The intensity images can be delayed-load images, for off-rawlog storage
 * (see mrpt::img::CImage::setExternalStorage()).
 *
 * This class does not provide a conversion into 3D point clouds (there is no
 * unprojectInto(), unlike in mrpt::obs::CObservation3DRangeScan): the range
 * images must be unprojected by the user code.
 *
 * \sa mrpt::hwdrivers::COpenNI2_RGBD360, mrpt::obs::CObservation3DRangeScan,
 * CObservation
 * \ingroup mrpt_obs_grp
 */
class CObservationRGBD360 : public CObservation
{
  DEFINE_SERIALIZABLE(CObservationRGBD360, mrpt::obs)

 protected:
  /** If set to true, m_points3D_external_file is valid. */
  bool m_points3D_external_stored{false};
  /** 3D points are in CImage::getImagesPathBase()+ this_file_name */
  std::string m_points3D_external_file;

  /** If set to true, m_rangeImage_external_file is valid. */
  bool m_rangeImage_external_stored{false};
  /** rangeImage is in CImage::getImagesPathBase()+ this_file_name */
  std::string m_rangeImage_external_file;

 public:
  /** Default constructor */
  CObservationRGBD360();
  /** Destructor */
  ~CObservationRGBD360() override;

  static const unsigned int NUM_SENSORS = 2;

  mrpt::system::TTimeStamp timestamps[NUM_SENSORS];

  /** true means the field rangeImage contains valid data */
  bool hasRangeImage{false};
  /** If hasRangeImage=true, the range images as captured by each camera, in
   * units of \a rangeUnits */
  mrpt::math::CMatrix_u16 rangeImages[NUM_SENSORS];

  /** Units for integer depth values in rangeImages */
  float rangeUnits = 0.001f;

  /** Similar to calling "rangeImage.setSize(H,W)" but this method provides
   * memory pooling to speed-up the memory allocation. */
  void rangeImage_setSize(const int HEIGHT, const int WIDTH, const unsigned sensor_id);

  /** true means the field intensityImage contains valid data */
  bool hasIntensityImage{false};
  /** If hasIntensityImage=true, a color or gray-level intensity image from
   * each camera */
  mrpt::img::CImage intensityImages[NUM_SENSORS];
  /** Projection parameters of each RGBD sensor. */
  mrpt::img::TCamera sensorParamss[NUM_SENSORS];

  /** The maximum range allowed by the device, in meters (e.g. 8.0m, 5.0m,...)
   */
  float maxRange{10.0f};
  /** The 6D pose of the sensor on the robot. */
  mrpt::poses::CPose3D sensorPose;
  /** The "sigma" error of the device in meters, used while inserting the scan
   * in an occupancy grid. */
  float stdError{0.01f};

  // See base class docs
  mrpt::poses::CPose3D getSensorPose() const override { return sensorPose; }
  void setSensorPose(const mrpt::poses::CPose3D& newSensorPose) override
  {
    sensorPose = newSensorPose;
  }
  void getDescriptionAsText(std::ostream& o) const override;

};  // End of class def.

}  // namespace obs

}  // namespace mrpt
