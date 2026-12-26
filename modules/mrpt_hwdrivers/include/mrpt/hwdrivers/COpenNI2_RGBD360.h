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

#include <mrpt/hwdrivers/CGenericSensor.h>
#include <mrpt/hwdrivers/COpenNI2Generic.h>
#include <mrpt/obs/CObservationRGBD360.h>
#include <mrpt/typemeta/TEnumType.h>

namespace mrpt::hwdrivers
{
/** A class for grabbing RGBD images from several OpenNI2 sensors. This is used
 *to obtain larger fields of view using a radial configuration of the sensors.
 * The same options (resolution, fps, etc.) are used for every sensor.
 *
 *  <h2>Configuration and usage:</h2> <hr>
 * Data is returned as observations of type mrpt::obs::CObservationRGBD360.
 *  See those classes for documentation on their fields.
 *
 * As with any other CGenericSensor class, the normal sequence of methods to be
 *called is:
 *   - CGenericSensor::loadConfig() - Or calls to the individual setXXX() to
 *configure the sensor parameters.
 *   - COpenNI2_RGBD360::initialize() - to start the communication with the
 *sensor.
 *   - call COpenNI2_RGBD360::getNextObservation() for getting the data.
 *
 * <h2>Calibration parameters</h2><hr>
 *   No calibration is loaded from the configuration file: the depth and RGB
 *images of each sensor are stored as grabbed by OpenNI2.
 *
 * <h2>Some general comments</h2><hr>
 *		- This sensor can be also used from within rawlog-grabber to grab
 *datasets within a robot with more sensors.
 *		- There is no built-in threading support, so if you use this class
 *manually (not with-in rawlog-grabber), the ideal would be to create a thread
 *and continuously request data from that thread.
 *
 * <h2>Converting to 3D point cloud </h2><hr>
 *   mrpt::obs::CObservationRGBD360 does not provide a conversion into a 3D
 *point cloud: its range and intensity images (one pair per sensor) must be
 *unprojected by the user code, with the camera parameters of each sensor.
 *
 * <h2>Format of parameters for loading from a .ini file</h2><hr>
 *
 *  \code
 *  PARAMETERS IN THE ".INI"-LIKE CONFIGURATION STRINGS:
 * -------------------------------------------------------
 *   [supplied_section_name]
 *    sensorLabel     = RGBD360       // A text description
 *
 *    width           = 640         // Image size and frame rate, for all the
 *    height          = 480         // sensors
 *    fps             = 30
 *
 *    grab_image      = true        // Grab the RGB image channel?
 *(Default=true)
 *    grab_depth      = true        // Grab the depth channel? (Default=true)
 *    grab_3D_points  = true        // Grab the depth channel too (there is no
 *point cloud in mrpt::obs::CObservationRGBD360). (Default=true)
 *
 *    pose_x=0	// Camera position in the robot (meters)
 *    pose_y=0
 *    pose_z=0
 *    pose_yaw=0	// Angles in degrees
 *    pose_pitch=0
 *    pose_roll=0
 *
 *  \endcode
 *
 * \ingroup mrpt_hwdrivers_grp
 */
class COpenNI2_RGBD360 :
    public mrpt::hwdrivers::CGenericSensor,
    public mrpt::hwdrivers::COpenNI2Generic
{
  DEFINE_GENERIC_SENSOR(COpenNI2_RGBD360)

 public:
  /** Default ctor
   */
  COpenNI2_RGBD360();
  /** Default ctor
   */
  ~COpenNI2_RGBD360() override;

  /** Initializes the 3D camera - should be invoked after calling loadConfig()
   * or setting the different parameters with the set*() methods.
   *  \exception This method must throw an exception with a descriptive
   * message if some critical error is found.
   */
  void initialize() override;

  /** To be called  at a high rate (>XX Hz), this method populates the
   * internal buffer of received observations.
   *  This method is mainly intended for usage within rawlog-grabber or
   * similar programs.
   *  For an alternative, see getNextObservation()
   *  \exception This method must throw an exception with a descriptive
   * message if some critical error is found.
   * \sa getNextObservation
   */
  void doProcess() override;

  /** The main data retrieving function, to be called after calling
   * loadConfig() and initialize().
   *  \param out_obs The output retrieved observation (only if
   * there_is_obs=true).
   *  \param there_is_obs If set to false, there was no new observation.
   *  \param hardware_error True on hardware/comms error.
   *
   * \sa doProcess
   */
  void getNextObservation(
      mrpt::obs::CObservationRGBD360& out_obs, bool& there_is_obs, bool& hardware_error);

  /**  Set the path where to save off-rawlog image files (this class DOES take
   * into account this path).
   *  An  empty string (the default value at construction) means to save
   * images embedded in the rawlog, instead of on separate files.
   * \exception std::exception If the directory doesn't exists and cannot be
   * created.
   */
  void setPathForExternalImages(const std::string& directory) override;

  /** @name Sensor parameters (alternative to \a loadConfig ) and manual
   control
    @{ */

  /** Get the maximum range (meters) that can be read in the observation field
   * "rangeImage" */
  double getMaxRange() const { return m_maxRange; }
  /** Enable/disable the grabbing of the RGB channel */
  void enableGrabRGB(bool enable = true) { m_grab_rgb = enable; }
  bool isGrabRGBEnabled() const { return m_grab_rgb; }
  /** Enable/disable the grabbing of the depth channel */
  void enableGrabDepth(bool enable = true) { m_grab_depth = enable; }
  bool isGrabDepthEnabled() const { return m_grab_depth; }
  /** Enable/disable the grabbing of the 3D point clouds */
  void enableGrab3DPoints(bool enable = true) { m_grab_3D_points = enable; }
  bool isGrab3DPointsEnabled() const { return m_grab_3D_points; }
  /** @} */

 protected:
  void loadConfig_sensorSpecific(
      const mrpt::config::CConfigFileBase& configSource, const std::string& section) override;

  mrpt::poses::CPose3D m_sensorPoseOnRobot;

  static const int NUM_SENSORS = 2;

  /** Sensor max range (meters)
   */
  double m_maxRange;

  /** Default: all true
   */
  bool m_grab_rgb{true}, m_grab_depth{true}, m_grab_3D_points{true};

};  // End of class
}  // namespace mrpt::hwdrivers
