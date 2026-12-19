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

#include <mrpt/core/Clock.h>
#include <mrpt/core/Clock_pybind11.h>
#include <mrpt/img/CImage.h>
#include <mrpt/img/TCamera.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/maps/TMetricMapInitializer.h>
#include <mrpt/maps/metric_map_types.h>
#include <mrpt/obs/CAction.h>
#include <mrpt/obs/CActionCollection.h>
#include <mrpt/obs/CActionRobotMovement2D.h>
#include <mrpt/obs/CActionRobotMovement3D.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationRobotPose.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationStereoImages.h>
#include <mrpt/obs/CObservationVelodyneScan.h>
#include <mrpt/obs/CRawlog.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/obs/T3DPointsProjectionParams.h>
#include <mrpt/obs/VelodyneCalibration.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSerializable.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;
using namespace pybind11::literals;

// Read/write property for a field of a packed struct. def_readwrite() would
// access it through a member pointer, which loses the packing information and
// crashes on architectures without unaligned loads (e.g. armhf).
#define MRPT_PACKED_READWRITE(CLASS, FIELD)           \
  def_property(                                       \
      #FIELD, [](const CLASS& c) { return c.FIELD; }, \
      [](CLASS& c, decltype(CLASS::FIELD) v) { c.FIELD = v; })

namespace
{
/** Checks a measurement index of CObservationIMU. */
mrpt::obs::TIMUDataIndex imuDataIndex(int idx)
{
  if (idx < 0 || idx >= static_cast<int>(mrpt::obs::COUNT_IMU_DATA_FIELDS))
  {
    throw py::index_error("Invalid IMU measurement index: " + std::to_string(idx));
  }
  return static_cast<mrpt::obs::TIMUDataIndex>(idx);
}

/** hasXXX(), getXXX() and setXXX() of CObservationGPS for one message type. */
template <class MSG, class PYCLASS>
void bindGnssMessageAccess(PYCLASS& cls, const std::string& name)
{
  using ObsGPS = mrpt::obs::CObservationGPS;
  cls.def(
      ("has" + name).c_str(), [](const ObsGPS& o) { return o.hasMsgClass<MSG>(); },
      ("True if the observation has an NMEA " + name + " message").c_str());
  cls.def(
      ("get" + name).c_str(),
      [](const ObsGPS& o) -> std::optional<MSG>
      {
        const auto* msg = o.getMsgByClassPtr<MSG>();
        if (!msg)
        {
          return std::nullopt;
        }
        return *msg;
      },
      ("Returns a copy of the NMEA " + name + " message, or None").c_str());
  cls.def(
      ("set" + name).c_str(), [](ObsGPS& o, const MSG& msg) { o.setMsg(msg); }, "msg"_a,
      ("Stores (or replaces) the NMEA " + name + " message").c_str());
}
}  // namespace

PYBIND11_MODULE(_bindings, m)
{
  m.doc() = "Python bindings for mrpt::obs — sensor observations and actions";

  // -------------------------------------------------------------------------
  // CObservation — abstract base class for all sensor observations
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CObservation, mrpt::serialization::CSerializable,
      std::shared_ptr<mrpt::obs::CObservation>>(
      m, "CObservation",
      "Base class of all sensor observations: a timestamp, a sensor label and data.")
      .def_readwrite(
          "timestamp", &mrpt::obs::CObservation::timestamp,
          "Time of the observation, as a UTC datetime (None if invalid). It can be set from a "
          "datetime or from seconds since the UNIX epoch.")
      .def_readwrite(
          "sensorLabel", &mrpt::obs::CObservation::sensorLabel,
          "Name of the sensor that took the observation.")
      .def_property(
          "sensorPose", [](const mrpt::obs::CObservation& o) { return o.getSensorPose(); },
          [](mrpt::obs::CObservation& o, const mrpt::poses::CPose3D& p) { o.setSensorPose(p); },
          "Pose of the sensor on the robot, a CPose3D (identity for sensors without one). A "
          "copy: assign a whole pose to change it.")
      .def(
          "load", [](const mrpt::obs::CObservation& o) { o.load(); },
          "Loads externally-stored data (e.g. images), if any")
      .def(
          "unload", [](const mrpt::obs::CObservation& o) { o.unload(); },
          "Frees externally-stored data from memory, if any")
      .def("__str__", &mrpt::obs::CObservation::asString)
      .def(
          "GetRuntimeClass", &mrpt::obs::CObservation::GetRuntimeClass,
          py::return_value_policy::reference,
          "Returns information about the class of an object in runtime.")
      .def(
          "__repr__", [](const mrpt::obs::CObservation& o)
          { return "CObservation(label='" + o.sensorLabel + "')"; });

  // -------------------------------------------------------------------------
  // CObservation2DRangeScan — 2D laser scan (most important observation type)
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CObservation2DRangeScan, mrpt::obs::CObservation,
      std::shared_ptr<mrpt::obs::CObservation2DRangeScan>>(
      m, "CObservation2DRangeScan",
      "A \"CObservation\"-derived class that represents a 2D range scan measurement (typically "
      "from a laser scanner).")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite(
          "aperture", &mrpt::obs::CObservation2DRangeScan::aperture, "Field-of-view in radians")
      .def_readwrite(
          "rightToLeft", &mrpt::obs::CObservation2DRangeScan::rightToLeft,
          "Scan direction: True=CCW, False=CW")
      .def_readwrite(
          "maxRange", &mrpt::obs::CObservation2DRangeScan::maxRange,
          "Maximum sensor range in meters")
      .def(
          "resizeScan", &mrpt::obs::CObservation2DRangeScan::resizeScan,
          "Resizes all data vectors to allocate a given number of scan rays.")
      .def(
          "getScanSize", &mrpt::obs::CObservation2DRangeScan::getScanSize,
          "Get number of scan rays.")
      .def(
          "getScanRange",
          [](const mrpt::obs::CObservation2DRangeScan& o, size_t i) { return o.getScanRange(i); },
          "Returns the range of the i-th ray, in meters.")
      .def(
          "setScanRange",
          [](mrpt::obs::CObservation2DRangeScan& o, size_t i, float val)
          { o.setScanRange(i, val); },
          "Sets the range of the i-th ray, in meters.")
      .def(
          "getScanRangeValidity", &mrpt::obs::CObservation2DRangeScan::getScanRangeValidity,
          "Returns whether the i-th ray has a valid range (false: no echo).")
      .def(
          "setScanRangeValidity", &mrpt::obs::CObservation2DRangeScan::setScanRangeValidity,
          "Sets whether the i-th ray has a valid range.")
      // NumPy helpers
      .def(
          "getScanRangesAsNumpy",
          [](const mrpt::obs::CObservation2DRangeScan& o)
          {
            const size_t n = o.getScanSize();
            std::vector<float> v(n);
            for (size_t i = 0; i < n; i++) v[i] = o.getScanRange(i);
            return py::array_t<float>(
                std::vector<py::ssize_t>{py::ssize_t(n)},
                std::vector<py::ssize_t>{py::ssize_t(sizeof(float))}, v.data());
          },
          "Returns all scan ranges as a 1D float32 numpy array")
      .def(
          "getValidRangesAsNumpy",
          [](const mrpt::obs::CObservation2DRangeScan& o)
          {
            const size_t n = o.getScanSize();
            std::vector<uint8_t> tmp(n);
            for (size_t i = 0; i < n; i++) tmp[i] = o.getScanRangeValidity(i) ? 1 : 0;
            return py::array_t<bool>(
                std::vector<py::ssize_t>{py::ssize_t(n)},
                std::vector<py::ssize_t>{py::ssize_t(sizeof(bool))},
                reinterpret_cast<const bool*>(tmp.data()));
          },
          "Returns validity flags as a 1D bool numpy array")
      .def(
          "loadFromVectors",
          [](mrpt::obs::CObservation2DRangeScan& o,
             const py::array_t<float, py::array::c_style | py::array::forcecast>& ranges,
             const py::array_t<bool, py::array::c_style | py::array::forcecast>& validity)
          {
            if (ranges.ndim() != 1 || validity.ndim() != 1 || ranges.shape(0) != validity.shape(0))
            {
              throw py::value_error("ranges and validity must be 1D arrays of the same length");
            }
            const auto n = static_cast<size_t>(ranges.shape(0));
            if (n == 0)
            {
              o.resizeScan(0);
              return;
            }
            const auto bufValid = validity.unchecked<1>();
            std::vector<char> valid(n);
            for (size_t i = 0; i < n; i++)
            {
              valid[i] = bufValid(static_cast<py::ssize_t>(i)) ? 1 : 0;
            }
            o.loadFromVectors(n, ranges.data(), valid.data());
          },
          "ranges"_a, "validity"_a,
          "Sets all the ranges (meters) and their validity from two 1D arrays (or lists) of the "
          "same length, resizing the scan to that length.")
      .def(
          "__repr__",
          [](const mrpt::obs::CObservation2DRangeScan& o)
          {
            return "CObservation2DRangeScan(label='" + o.sensorLabel +
                   "', nRays=" + std::to_string(o.getScanSize()) + ")";
          });

  // -------------------------------------------------------------------------
  // CObservationImage — single image from a camera
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CObservationImage, mrpt::obs::CObservation,
      std::shared_ptr<mrpt::obs::CObservationImage>>(
      m, "CObservationImage",
      "An image from a camera, along with its pose on the robot and intrinsic parameters.")
      .def(py::init<>(), "Constructor.")
      .def_readwrite("image", &mrpt::obs::CObservationImage::image)
      .def_readwrite("cameraParams", &mrpt::obs::CObservationImage::cameraParams)
      .def_readwrite("cameraPose", &mrpt::obs::CObservationImage::cameraPose)
      .def(
          "__repr__", [](const mrpt::obs::CObservationImage& o)
          { return "CObservationImage(label='" + o.sensorLabel + "')"; });

  // -------------------------------------------------------------------------
  // CObservationStereoImages: a pair of images from a stereo camera
  // -------------------------------------------------------------------------
  using mrpt::obs::CObservationStereoImages;
  py::class_<
      CObservationStereoImages, mrpt::obs::CObservation, std::shared_ptr<CObservationStereoImages>>(
      m, "CObservationStereoImages",
      "A pair of images from a stereo camera (left and, optionally, right and disparity), "
      "with the camera parameters and poses.")
      .def(py::init<>(), "Constructor.")
      .def_readwrite("imageLeft", &CObservationStereoImages::imageLeft, "Left camera image.")
      .def_readwrite(
          "imageRight", &CObservationStereoImages::imageRight,
          "Right camera image (only valid if hasImageRight).")
      .def_readwrite(
          "imageDisparity", &CObservationStereoImages::imageDisparity,
          "Disparity image (only valid if hasImageDisparity).")
      .def_readwrite(
          "hasImageRight", &CObservationStereoImages::hasImageRight,
          "Whether imageRight holds an image.")
      .def_readwrite(
          "hasImageDisparity", &CObservationStereoImages::hasImageDisparity,
          "Whether imageDisparity holds an image.")
      .def_readwrite(
          "leftCamera", &CObservationStereoImages::leftCamera, "Left camera intrinsic parameters.")
      .def_readwrite(
          "rightCamera", &CObservationStereoImages::rightCamera,
          "Right camera intrinsic parameters.")
      .def_readwrite(
          "cameraPose", &CObservationStereoImages::cameraPose,
          "Pose of the left camera on the robot.")
      .def_readwrite(
          "rightCameraPose", &CObservationStereoImages::rightCameraPose,
          "Pose of the right camera with respect to the left one.")
      .def(
          "getStereoCameraParams",
          py::overload_cast<>(&CObservationStereoImages::getStereoCameraParams, py::const_),
          "Returns both cameras parameters and their relative pose as a TStereoCamera.")
      .def(
          "setStereoCameraParams", &CObservationStereoImages::setStereoCameraParams,
          py::arg("params"), "Sets both cameras parameters and their relative pose.")
      .def(
          "areImagesRectified", &CObservationStereoImages::areImagesRectified,
          "Whether the images are rectified, by the MRPT convention: all the distortion "
          "parameters of leftCamera are zero.")
      .def(
          "__repr__",
          [](const CObservationStereoImages& o)
          {
            return "CObservationStereoImages(label='" + o.sensorLabel +
                   "', size=" + std::to_string(o.imageLeft.getWidth()) + "x" +
                   std::to_string(o.imageLeft.getHeight()) +
                   ", right=" + (o.hasImageRight ? "True" : "False") +
                   ", disparity=" + (o.hasImageDisparity ? "True" : "False") + ")";
          })
      .def(
          "__str__",
          [](const CObservationStereoImages& o)
          {
            std::stringstream ss;
            o.getDescriptionAsText(ss);
            return ss.str();
          });

  // -------------------------------------------------------------------------
  // CObservationIMU — inertial measurement unit data
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CObservationIMU, mrpt::obs::CObservation,
      std::shared_ptr<mrpt::obs::CObservationIMU>>(
      m, "CObservationIMU",
      "Measurements of an inertial measurement unit (IMU): orientation, angular velocity, "
      "accelerations, etc.")
      .def(py::init<>(), "Default constructor.")
      .def(
          "getRawMeasurementsAsNumpy",
          [](const mrpt::obs::CObservationIMU& o)
          {
            const size_t n = o.rawMeasurements.size();
            py::array_t<double> arr(std::vector<py::ssize_t>{static_cast<py::ssize_t>(n)});
            auto buf = arr.mutable_unchecked<1>();
            for (size_t i = 0; i < n; i++) buf(i) = o.rawMeasurements[i];
            return arr;
          },
          "Returns all the measurements as a 1D float64 array, indexed by TIMUDataIndex (0 for "
          "the ones not set, see has()).")
      .def(
          "get",
          [](const mrpt::obs::CObservationIMU& o, int idx) { return o.get(imuDataIndex(idx)); },
          py::arg("idx"), "Returns one measurement (a TIMUDataIndex), which must have been set.")
      .def(
          "set",
          [](mrpt::obs::CObservationIMU& o, int idx, double value)
          { o.set(imuDataIndex(idx), value); },
          py::arg("idx"), py::arg("value"),
          "Sets one measurement (a TIMUDataIndex) and marks it as valid.")
      .def(
          "has",
          [](const mrpt::obs::CObservationIMU& o, int idx) { return o.has(imuDataIndex(idx)); },
          py::arg("idx"), "Returns whether one measurement (a TIMUDataIndex) has been set.")
      .def(
          "__repr__", [](const mrpt::obs::CObservationIMU& o)
          { return "CObservationIMU(label='" + o.sensorLabel + "')"; });

  // TIMUDataIndex: a Python IntEnum, so its values index NumPy arrays (also
  // with lists of them, which a pybind11 enum does not allow).
  {
    py::list members;
    for (const auto& [name, value] : std::initializer_list<std::pair<const char*, int>>{
             {           "IMU_X_ACC",            mrpt::obs::IMU_X_ACC},
             {           "IMU_Y_ACC",            mrpt::obs::IMU_Y_ACC},
             {           "IMU_Z_ACC",            mrpt::obs::IMU_Z_ACC},
             {         "IMU_YAW_VEL",          mrpt::obs::IMU_YAW_VEL},
             {              "IMU_WZ",               mrpt::obs::IMU_WZ},
             {       "IMU_PITCH_VEL",        mrpt::obs::IMU_PITCH_VEL},
             {              "IMU_WY",               mrpt::obs::IMU_WY},
             {        "IMU_ROLL_VEL",         mrpt::obs::IMU_ROLL_VEL},
             {              "IMU_WX",               mrpt::obs::IMU_WX},
             {           "IMU_X_VEL",            mrpt::obs::IMU_X_VEL},
             {           "IMU_Y_VEL",            mrpt::obs::IMU_Y_VEL},
             {           "IMU_Z_VEL",            mrpt::obs::IMU_Z_VEL},
             {             "IMU_YAW",              mrpt::obs::IMU_YAW},
             {           "IMU_PITCH",            mrpt::obs::IMU_PITCH},
             {            "IMU_ROLL",             mrpt::obs::IMU_ROLL},
             {               "IMU_X",                mrpt::obs::IMU_X},
             {               "IMU_Y",                mrpt::obs::IMU_Y},
             {               "IMU_Z",                mrpt::obs::IMU_Z},
             {           "IMU_MAG_X",            mrpt::obs::IMU_MAG_X},
             {           "IMU_MAG_Y",            mrpt::obs::IMU_MAG_Y},
             {           "IMU_MAG_Z",            mrpt::obs::IMU_MAG_Z},
             {        "IMU_PRESSURE",         mrpt::obs::IMU_PRESSURE},
             {        "IMU_ALTITUDE",         mrpt::obs::IMU_ALTITUDE},
             {     "IMU_TEMPERATURE",      mrpt::obs::IMU_TEMPERATURE},
             {      "IMU_ORI_QUAT_X",       mrpt::obs::IMU_ORI_QUAT_X},
             {      "IMU_ORI_QUAT_Y",       mrpt::obs::IMU_ORI_QUAT_Y},
             {      "IMU_ORI_QUAT_Z",       mrpt::obs::IMU_ORI_QUAT_Z},
             {      "IMU_ORI_QUAT_W",       mrpt::obs::IMU_ORI_QUAT_W},
             {  "IMU_YAW_VEL_GLOBAL",   mrpt::obs::IMU_YAW_VEL_GLOBAL},
             {"IMU_PITCH_VEL_GLOBAL", mrpt::obs::IMU_PITCH_VEL_GLOBAL},
             { "IMU_ROLL_VEL_GLOBAL",  mrpt::obs::IMU_ROLL_VEL_GLOBAL},
             {    "IMU_X_ACC_GLOBAL",     mrpt::obs::IMU_X_ACC_GLOBAL},
             {    "IMU_Y_ACC_GLOBAL",     mrpt::obs::IMU_Y_ACC_GLOBAL},
             {    "IMU_Z_ACC_GLOBAL",     mrpt::obs::IMU_Z_ACC_GLOBAL},
    })
    {
      members.append(py::make_tuple(name, value));
    }
    py::object dataIndex = py::module_::import("enum").attr("IntEnum")(
        "TIMUDataIndex", members, "module"_a = m.attr("__name__"));
    dataIndex.attr("__doc__") =
        "Index of each measurement in CObservationIMU, an IntEnum: it can index the arrays of "
        "CObservationIMU.getRawMeasurementsAsNumpy() directly.";
    m.attr("TIMUDataIndex") = dataIndex;
  }

  // -------------------------------------------------------------------------
  // CObservationOdometry — raw odometry reading
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CObservationOdometry, mrpt::obs::CObservation,
      std::shared_ptr<mrpt::obs::CObservationOdometry>>(
      m, "CObservationOdometry",
      "An observation of the current (cumulative) odometry for a wheeled robot.")
      .def(py::init<>(), "Default ctor.")
      .def_readwrite("odometry", &mrpt::obs::CObservationOdometry::odometry)
      .def(
          "__repr__",
          [](const mrpt::obs::CObservationOdometry& o)
          {
            return "CObservationOdometry(label='" + o.sensorLabel +
                   "', pose=" + o.odometry.asString() + ")";
          });

  // -------------------------------------------------------------------------
  // CObservationRobotPose — external robot pose observation
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CObservationRobotPose, mrpt::obs::CObservation,
      std::shared_ptr<mrpt::obs::CObservationRobotPose>>(
      m, "CObservationRobotPose",
      "An observation providing an alternative robot pose from an external source.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("pose", &mrpt::obs::CObservationRobotPose::pose)
      .def(
          "__repr__", [](const mrpt::obs::CObservationRobotPose& o)
          { return "CObservationRobotPose(label='" + o.sensorLabel + "')"; });

  // -------------------------------------------------------------------------
  // CAction — abstract base for actions
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CAction, mrpt::serialization::CSerializable, std::shared_ptr<mrpt::obs::CAction>>(
      m, "CAction", "Base class of robot actions (e.g. odometry increments), stored in rawlogs.")
      .def_readwrite(
          "timestamp", &mrpt::obs::CAction::timestamp,
          "Time of the action, as a UTC datetime (None if invalid).")
      .def(
          "GetRuntimeClass", &mrpt::obs::CAction::GetRuntimeClass,
          py::return_value_policy::reference,
          "Returns information about the class of an object in runtime.");

  // -------------------------------------------------------------------------
  // CActionRobotMovement2D — 2D odometry action
  // -------------------------------------------------------------------------
  using ARM2D = mrpt::obs::CActionRobotMovement2D;
  py::class_<ARM2D, mrpt::obs::CAction, std::shared_ptr<ARM2D>> arm2d(
      m, "CActionRobotMovement2D",
      "Represents a probabilistic 2D movement of the robot mobile base.");

  py::enum_<ARM2D::TEstimationMethod>(arm2d, "TEstimationMethod")
      .value("emOdometry", ARM2D::emOdometry)
      .value("emScan2DMatching", ARM2D::emScan2DMatching)
      .export_values();
  py::enum_<ARM2D::TDrawSampleMotionModel>(arm2d, "TDrawSampleMotionModel")
      .value("mmGaussian", ARM2D::mmGaussian)
      .value("mmThrun", ARM2D::mmThrun)
      .export_values();

  using MMO2D = ARM2D::TMotionModelOptions;
  py::class_<MMO2D> mmo2d(
      arm2d, "TMotionModelOptions", "Options of the probabilistic 2D motion models.");
  py::class_<MMO2D::TOptions_GaussianModel>(
      mmo2d, "TOptions_GaussianModel", "Parameters of the Gaussian motion model.")
      .def(py::init<>(), "Default constructor.")
      .def(
          py::init<double, double, double, double, double, double>(), "a1"_a, "a2"_a, "a3"_a,
          "a4"_a, "minStdXY"_a, "minStdPHI"_a,
          "Builds the Gaussian motion model parameters from their values.")
      .def_readwrite("a1", &MMO2D::TOptions_GaussianModel::a1)
      .def_readwrite("a2", &MMO2D::TOptions_GaussianModel::a2)
      .def_readwrite("a3", &MMO2D::TOptions_GaussianModel::a3)
      .def_readwrite("a4", &MMO2D::TOptions_GaussianModel::a4)
      .def_readwrite("minStdXY", &MMO2D::TOptions_GaussianModel::minStdXY)
      .def_readwrite("minStdPHI", &MMO2D::TOptions_GaussianModel::minStdPHI);
  py::class_<MMO2D::TOptions_ThrunModel>(
      mmo2d, "TOptions_ThrunModel", "Parameters of the particle-based motion model (Thrun et al.).")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("nParticlesCount", &MMO2D::TOptions_ThrunModel::nParticlesCount)
      .def_readwrite("alfa1_rot_rot", &MMO2D::TOptions_ThrunModel::alfa1_rot_rot)
      .def_readwrite("alfa2_rot_trans", &MMO2D::TOptions_ThrunModel::alfa2_rot_trans)
      .def_readwrite("alfa3_trans_trans", &MMO2D::TOptions_ThrunModel::alfa3_trans_trans)
      .def_readwrite("alfa4_trans_rot", &MMO2D::TOptions_ThrunModel::alfa4_trans_rot)
      .def_readwrite("additional_std_XY", &MMO2D::TOptions_ThrunModel::additional_std_XY)
      .def_readwrite("additional_std_phi", &MMO2D::TOptions_ThrunModel::additional_std_phi);
  mmo2d.def(py::init<>(), "Default constructor.")
      .def_readwrite("modelSelection", &MMO2D::modelSelection)
      .def_readwrite("gaussianModel", &MMO2D::gaussianModel)
      .def_readwrite("thrunModel", &MMO2D::thrunModel);

  arm2d.def(py::init<>(), "Default constructor.")
      .def_readwrite(
          "rawOdometryIncrementReading", &ARM2D::rawOdometryIncrementReading,
          "Raw odometry reading (increment since last step)")
      .def_readwrite("estimationMethod", &ARM2D::estimationMethod)
      .def_readwrite("hasVelocities", &ARM2D::hasVelocities)
      .def_readwrite("velocityLocal", &ARM2D::velocityLocal)
      .def_readwrite("motionModelConfiguration", &ARM2D::motionModelConfiguration)
      .def_property(
          "poseChange", [](ARM2D& a) { return a.poseChange.get_ptr(); },
          [](ARM2D& a, const mrpt::poses::CPosePDF::Ptr& pdf) { a.poseChange = pdf; },
          "The 2D pose change probabilistic estimation (a CPosePDF)")
      .def(
          "computeFromOdometry", &ARM2D::computeFromOdometry, "odometryIncrement"_a, "options"_a,
          "Computes poseChange from an odometry increment and a motion model")
      .def(
          "drawSingleSample",
          [](const ARM2D& a)
          {
            mrpt::poses::CPose2D p;
            a.drawSingleSample(p);
            return p;
          },
          "Draws a sample from the motion model")
      .def(
          "GetRuntimeClass", &ARM2D::GetRuntimeClass, py::return_value_policy::reference,
          "Returns information about the class of an object in runtime.")
      .def(
          "__repr__",
          [](const ARM2D& a) {
            return "CActionRobotMovement2D(odometry=" + a.rawOdometryIncrementReading.asString() +
                   ")";
          });

  // -------------------------------------------------------------------------
  // CActionRobotMovement3D: 3D odometry action
  // -------------------------------------------------------------------------
  using ARM3D = mrpt::obs::CActionRobotMovement3D;
  using MMO3D = ARM3D::TMotionModelOptions;
  py::class_<ARM3D, mrpt::obs::CAction, std::shared_ptr<ARM3D>> arm3d(
      m, "CActionRobotMovement3D", "Represents a probabilistic motion increment in SE(3).");
  py::class_<MMO3D> mmo3d(
      arm3d, "TMotionModelOptions", "Options of the probabilistic 3D motion models.");
  py::class_<MMO3D::TOptions_6DOFModel>(
      mmo3d, "TOptions_6DOFModel", "Parameters of the particle-based 6DOF motion model.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("nParticlesCount", &MMO3D::TOptions_6DOFModel::nParticlesCount)
      .def_readwrite("a1", &MMO3D::TOptions_6DOFModel::a1)
      .def_readwrite("a2", &MMO3D::TOptions_6DOFModel::a2)
      .def_readwrite("a3", &MMO3D::TOptions_6DOFModel::a3)
      .def_readwrite("a4", &MMO3D::TOptions_6DOFModel::a4)
      .def_readwrite("a5", &MMO3D::TOptions_6DOFModel::a5)
      .def_readwrite("a6", &MMO3D::TOptions_6DOFModel::a6)
      .def_readwrite("a7", &MMO3D::TOptions_6DOFModel::a7)
      .def_readwrite("a8", &MMO3D::TOptions_6DOFModel::a8)
      .def_readwrite("a9", &MMO3D::TOptions_6DOFModel::a9)
      .def_readwrite("a10", &MMO3D::TOptions_6DOFModel::a10)
      .def_readwrite("additional_std_XYZ", &MMO3D::TOptions_6DOFModel::additional_std_XYZ)
      .def_readwrite("additional_std_angle", &MMO3D::TOptions_6DOFModel::additional_std_angle);
  mmo3d.def(py::init<>(), "Default constructor.").def_readwrite("mm6DOFModel", &MMO3D::mm6DOFModel);

  arm3d.def(py::init<>(), "Default constructor.")
      .def_readwrite("poseChange", &ARM3D::poseChange, "Pose change as a CPose3DPDFGaussian")
      .def_readwrite("rawOdometryIncrementReading", &ARM3D::rawOdometryIncrementReading)
      .def(
          "computeFromOdometry", &ARM3D::computeFromOdometry, "odometryIncrement"_a, "options"_a,
          "Computes poseChange from an odometry increment and a motion model")
      .def(
          "__repr__",
          [](const ARM3D& a) {
            return "CActionRobotMovement3D(odometry=" + a.rawOdometryIncrementReading.asString() +
                   ")";
          });

  // -------------------------------------------------------------------------
  // CActionCollection — container of actions
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CActionCollection, mrpt::serialization::CSerializable,
      std::shared_ptr<mrpt::obs::CActionCollection>>(
      m, "CActionCollection", "A collection of robot actions, stored in rawlogs.")
      .def(py::init<>(), "Ctor.")
      .def(
          "size", &mrpt::obs::CActionCollection::size,
          "Returns the actions count in the collection.")
      .def("__len__", [](const mrpt::obs::CActionCollection& a) { return a.size(); })
      .def(
          "get", [](const mrpt::obs::CActionCollection& a, size_t i) { return a.get(i); },
          "Returns the i-th action.")
      .def(
          "insert",
          [](mrpt::obs::CActionCollection& a, const mrpt::obs::CAction::Ptr& act)
          { a.insert(*act); },
          "Add a new object to the list, making a deep copy.")
      .def("clear", &mrpt::obs::CActionCollection::clear, "Erase all actions from the list.")
      .def(
          "getBestMovementEstimation",
          [](mrpt::obs::CActionCollection& a) { return a.getBestMovementEstimation(); },
          "Returns the CActionRobotMovement2D with the best estimation method, or None")
      .def(
          "__iter__",
          [](const mrpt::obs::CActionCollection& a)
          {
            std::vector<mrpt::obs::CAction::ConstPtr> v;
            v.reserve(a.size());
            for (size_t i = 0; i < a.size(); i++)
            {
              v.push_back(a.get(i));
            }
            return py::make_iterator(v.begin(), v.end());
          },
          py::keep_alive<0, 1>());

  // -------------------------------------------------------------------------
  // CSensoryFrame — collection of simultaneous observations
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::obs::CSensoryFrame, mrpt::serialization::CSerializable,
      std::shared_ptr<mrpt::obs::CSensoryFrame>>(
      m, "CSensoryFrame",
      "A \"sensory frame\" is a set of observations taken by the robot approximately at the same "
      "time, so they can be considered as a multi-sensor \"snapshot\" of the environment.")
      .def(py::init<>(), "Default ctor.")
      .def(
          "size", [](const mrpt::obs::CSensoryFrame& sf) { return sf.size(); },
          "Returns the number of observations in the list.")
      .def("__len__", [](const mrpt::obs::CSensoryFrame& sf) { return sf.size(); })
      .def(
          "insert",
          [](mrpt::obs::CSensoryFrame& sf, const mrpt::obs::CObservation::Ptr& obs)
          { sf.insert(obs); },
          "Appends an observation.")
      .def(
          "clear", [](mrpt::obs::CSensoryFrame& sf) { sf.clear(); },
          "Clear the container, so it holds no observations.")
      .def(
          "__getitem__",
          [](const mrpt::obs::CSensoryFrame& sf, size_t i) { return sf.getObservationByIndex(i); })
      .def(
          "__iter__",
          [](const mrpt::obs::CSensoryFrame& sf)
          { return py::make_iterator(sf.begin(), sf.end()); },
          py::keep_alive<0, 1>())
      .def(
          "__repr__", [](const mrpt::obs::CSensoryFrame& sf)
          { return "CSensoryFrame(" + std::to_string(sf.size()) + " observations)"; });

  // -------------------------------------------------------------------------
  // T3DPointsProjectionParams: options for 3D range image unprojection
  // -------------------------------------------------------------------------
  py::class_<mrpt::obs::T3DPointsProjectionParams>(
      m, "T3DPointsProjectionParams", "Options of CObservation3DRangeScan.unprojectInto().")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite(
          "takeIntoAccountSensorPoseOnRobot",
          &mrpt::obs::T3DPointsProjectionParams::takeIntoAccountSensorPoseOnRobot)
      .def_readwrite(
          "robotPoseInTheWorld", &mrpt::obs::T3DPointsProjectionParams::robotPoseInTheWorld)
      .def_readwrite("MAKE_ORGANIZED", &mrpt::obs::T3DPointsProjectionParams::MAKE_ORGANIZED)
      .def_readwrite("decimation", &mrpt::obs::T3DPointsProjectionParams::decimation)
      .def_readwrite("layer", &mrpt::obs::T3DPointsProjectionParams::layer);

  // -------------------------------------------------------------------------
  // CObservation3DRangeScan: depth / RGB-D / time-of-flight camera scans
  // -------------------------------------------------------------------------
  using Obs3D = mrpt::obs::CObservation3DRangeScan;
  py::class_<Obs3D, mrpt::obs::CObservation, std::shared_ptr<Obs3D>>(
      m, "CObservation3DRangeScan",
      "A depth or RGB+D image from a time-of-flight or structured-light sensor.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("hasRangeImage", &Obs3D::hasRangeImage)
      .def_readwrite("rangeUnits", &Obs3D::rangeUnits, "Meters per unit in the raw range image")
      .def_readwrite(
          "range_is_depth", &Obs3D::range_is_depth,
          "True: ranges are depth (Z); False: distances along each pixel ray")
      .def_readwrite("hasIntensityImage", &Obs3D::hasIntensityImage)
      .def_readwrite("intensityImage", &Obs3D::intensityImage)
      .def_readwrite("hasConfidenceImage", &Obs3D::hasConfidenceImage)
      .def_readwrite("confidenceImage", &Obs3D::confidenceImage)
      .def_readwrite("hasPoints3D", &Obs3D::hasPoints3D)
      .def_readwrite("cameraParams", &Obs3D::cameraParams, "Depth camera intrinsics")
      .def_readwrite(
          "cameraParamsIntensity", &Obs3D::cameraParamsIntensity, "Intensity camera intrinsics")
      .def_readwrite("relativePoseIntensityWRTDepth", &Obs3D::relativePoseIntensityWRTDepth)
      .def_readwrite("maxRange", &Obs3D::maxRange)
      .def_readwrite("stdError", &Obs3D::stdError)
      .def("getScanSize", &Obs3D::getScanSize, "Number of 3D points (if hasPoints3D)")
      .def(
          "getRangeImageAsNumpy",
          [](Obs3D& o)
          {
            o.load();
            const auto rows = static_cast<py::ssize_t>(o.rangeImage.rows());
            const auto cols = static_cast<py::ssize_t>(o.rangeImage.cols());
            py::array_t<float> arr(std::vector<py::ssize_t>{rows, cols});
            auto buf = arr.mutable_unchecked<2>();
            for (py::ssize_t r = 0; r < rows; r++)
            {
              for (py::ssize_t c = 0; c < cols; c++)
              {
                buf(r, c) = o.rangeUnits * o.rangeImage(r, c);
              }
            }
            return arr;
          },
          "Returns the range image as an HxW float32 array, in meters (0 = invalid)")
      .def(
          "getRangeImageRawAsNumpy",
          [](Obs3D& o)
          {
            o.load();
            const auto rows = static_cast<py::ssize_t>(o.rangeImage.rows());
            const auto cols = static_cast<py::ssize_t>(o.rangeImage.cols());
            py::array_t<uint16_t> arr(std::vector<py::ssize_t>{rows, cols});
            auto buf = arr.mutable_unchecked<2>();
            for (py::ssize_t r = 0; r < rows; r++)
            {
              for (py::ssize_t c = 0; c < cols; c++)
              {
                buf(r, c) = o.rangeImage(r, c);
              }
            }
            return arr;
          },
          "Returns the raw range image as an HxW uint16 array (multiply by rangeUnits for "
          "meters)")
      .def(
          "setRangeImageFromNumpy",
          [](Obs3D& o, const py::array_t<float, py::array::c_style | py::array::forcecast>& arr)
          {
            if (arr.ndim() != 2)
            {
              throw std::invalid_argument("Expected a 2D (HxW) array of ranges in meters");
            }
            if (!(o.rangeUnits > 0))
            {
              throw std::invalid_argument("rangeUnits must be positive");
            }
            const auto r = arr.unchecked<2>();
            o.rangeImage_setSize(static_cast<int>(r.shape(0)), static_cast<int>(r.shape(1)));
            const float maxRaw = std::numeric_limits<uint16_t>::max();
            for (py::ssize_t row = 0; row < r.shape(0); row++)
            {
              for (py::ssize_t col = 0; col < r.shape(1); col++)
              {
                const float raw = std::round(r(row, col) / o.rangeUnits);
                // NaN or infinite ranges (a common "invalid" mark) are stored as 0:
                o.rangeImage(row, col) =
                    std::isfinite(raw) ? static_cast<uint16_t>(std::clamp(raw, 0.0f, maxRaw)) : 0;
              }
            }
            o.hasRangeImage = true;
          },
          "ranges"_a,
          "Sets the range image from an HxW array of ranges in meters. NaN or infinite values "
          "are stored as 0 (invalid).")
      .def(
          "unprojectInto",
          [](Obs3D& o, const mrpt::obs::T3DPointsProjectionParams& params)
          {
            o.unprojectInto(o, params);
            o.hasPoints3D = true;
          },
          "params"_a = mrpt::obs::T3DPointsProjectionParams(),
          "Computes the 3D points (points3D_*) from the range image and camera intrinsics")
      .def(
          "getPoints3DAsNumpy",
          [](Obs3D& o)
          {
            o.load();
            const auto n = static_cast<py::ssize_t>(o.points3D_x.size());
            py::array_t<float> arr(std::vector<py::ssize_t>{n, 3});
            auto buf = arr.mutable_unchecked<2>();
            for (py::ssize_t i = 0; i < n; i++)
            {
              buf(i, 0) = o.points3D_x[i];
              buf(i, 1) = o.points3D_y[i];
              buf(i, 2) = o.points3D_z[i];
            }
            return arr;
          },
          "Returns the 3D points as an Nx3 float32 array (see unprojectInto())")
      .def(
          "__repr__",
          [](const Obs3D& o)
          {
            return "CObservation3DRangeScan(label='" + o.sensorLabel +
                   "', range=" + std::to_string(o.rangeImage.cols()) + "x" +
                   std::to_string(o.rangeImage.rows()) +
                   ", points=" + std::to_string(o.points3D_x.size()) + ")";
          });

  // -------------------------------------------------------------------------
  // CObservationGPS and the most common GNSS messages
  // -------------------------------------------------------------------------
  auto gnss = m.def_submodule("gnss", "GNSS message types stored in CObservationGPS");

  py::class_<mrpt::obs::gnss::UTC_time>(
      gnss, "UTC_time", "UTC (Coordinated Universal Time) time-stamp structure for GPS messages.")
      .def(py::init<>(), "Default constructor.")
      .MRPT_PACKED_READWRITE(mrpt::obs::gnss::UTC_time, hour)
      .MRPT_PACKED_READWRITE(mrpt::obs::gnss::UTC_time, minute)
      .MRPT_PACKED_READWRITE(mrpt::obs::gnss::UTC_time, sec);

  using GGA = mrpt::obs::gnss::Message_NMEA_GGA;
  py::class_<GGA> gga(gnss, "Message_NMEA_GGA", "NMEA datum: GGA.");
  py::class_<GGA::content_t>(gga, "content_t", "Fields of a GGA message.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("UTCTime", &GGA::content_t::UTCTime)
      .MRPT_PACKED_READWRITE(GGA::content_t, latitude_degrees)
      .MRPT_PACKED_READWRITE(GGA::content_t, longitude_degrees)
      .MRPT_PACKED_READWRITE(GGA::content_t, fix_quality)
      .MRPT_PACKED_READWRITE(GGA::content_t, altitude_meters)
      .MRPT_PACKED_READWRITE(GGA::content_t, geoidal_distance)
      .MRPT_PACKED_READWRITE(GGA::content_t, orthometric_altitude)
      .MRPT_PACKED_READWRITE(GGA::content_t, corrected_orthometric_altitude)
      .MRPT_PACKED_READWRITE(GGA::content_t, satellitesUsed)
      .MRPT_PACKED_READWRITE(GGA::content_t, thereis_HDOP)
      .MRPT_PACKED_READWRITE(GGA::content_t, HDOP);
  gga.def(py::init<>(), "Default constructor.").def_readwrite("fields", &GGA::fields);

  using RMC = mrpt::obs::gnss::Message_NMEA_RMC;
  py::class_<RMC> rmc(gnss, "Message_NMEA_RMC", "NMEA datum: RMC.");
  py::class_<RMC::content_t>(rmc, "content_t", "Fields of an RMC message.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("UTCTime", &RMC::content_t::UTCTime)
      .MRPT_PACKED_READWRITE(RMC::content_t, validity_char)
      .MRPT_PACKED_READWRITE(RMC::content_t, latitude_degrees)
      .MRPT_PACKED_READWRITE(RMC::content_t, longitude_degrees)
      .MRPT_PACKED_READWRITE(RMC::content_t, speed_knots)
      .MRPT_PACKED_READWRITE(RMC::content_t, direction_degrees)
      .MRPT_PACKED_READWRITE(RMC::content_t, date_day)
      .MRPT_PACKED_READWRITE(RMC::content_t, date_month)
      .MRPT_PACKED_READWRITE(RMC::content_t, date_year)
      .MRPT_PACKED_READWRITE(RMC::content_t, magnetic_dir)
      .MRPT_PACKED_READWRITE(RMC::content_t, positioning_mode);
  rmc.def(py::init<>(), "Default constructor.").def_readwrite("fields", &RMC::fields);

  using GLL = mrpt::obs::gnss::Message_NMEA_GLL;
  py::class_<GLL> gll(gnss, "Message_NMEA_GLL", "NMEA datum: GLL.");
  py::class_<GLL::content_t>(gll, "content_t", "Fields of a GLL message.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("UTCTime", &GLL::content_t::UTCTime)
      .MRPT_PACKED_READWRITE(GLL::content_t, latitude_degrees)
      .MRPT_PACKED_READWRITE(GLL::content_t, longitude_degrees)
      .MRPT_PACKED_READWRITE(GLL::content_t, validity_char);
  gll.def(py::init<>(), "Default constructor.").def_readwrite("fields", &GLL::fields);

  using VTG = mrpt::obs::gnss::Message_NMEA_VTG;
  py::class_<VTG> vtg(gnss, "Message_NMEA_VTG", "NMEA datum: VTG.");
  py::class_<VTG::content_t>(vtg, "content_t", "Fields of a VTG message.")
      .def(py::init<>(), "Default constructor.")
      .MRPT_PACKED_READWRITE(VTG::content_t, true_track)
      .MRPT_PACKED_READWRITE(VTG::content_t, magnetic_track)
      .MRPT_PACKED_READWRITE(VTG::content_t, ground_speed_knots)
      .MRPT_PACKED_READWRITE(VTG::content_t, ground_speed_kmh);
  vtg.def(py::init<>(), "Default constructor.").def_readwrite("fields", &VTG::fields);

  using GSA = mrpt::obs::gnss::Message_NMEA_GSA;
  py::class_<GSA> gsa(gnss, "Message_NMEA_GSA", "NMEA datum: GSA (DOP and active satellites).");
  py::class_<GSA::content_t>(gsa, "content_t", "Fields of a GSA message.")
      .def(py::init<>(), "Default constructor.")
      .MRPT_PACKED_READWRITE(GSA::content_t, auto_selection_fix)
      .MRPT_PACKED_READWRITE(GSA::content_t, fix_2D_3D)
      .MRPT_PACKED_READWRITE(GSA::content_t, PDOP)
      .MRPT_PACKED_READWRITE(GSA::content_t, HDOP)
      .MRPT_PACKED_READWRITE(GSA::content_t, VDOP)
      .def_property_readonly(
          "PRNs",
          [](const GSA::content_t& c)
          {
            std::vector<std::string> prns;
            for (const auto& prn : c.PRNs)
            {
              std::string id(prn, prn + 2);
              id.erase(id.find_last_not_of(std::string(" \0", 2)) + 1);
              if (!id.empty())
              {
                prns.push_back(id);
              }
            }
            return prns;
          },
          "IDs of the satellites used in the solution");
  gsa.def(py::init<>(), "Default constructor.").def_readwrite("fields", &GSA::fields);

  using ZDA = mrpt::obs::gnss::Message_NMEA_ZDA;
  py::class_<ZDA> zda(gnss, "Message_NMEA_ZDA", "NMEA datum: ZDA (UTC date and time).");
  py::class_<ZDA::content_t>(zda, "content_t", "Fields of a ZDA message.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("UTCTime", &ZDA::content_t::UTCTime)
      .MRPT_PACKED_READWRITE(ZDA::content_t, date_day)
      .MRPT_PACKED_READWRITE(ZDA::content_t, date_month)
      .MRPT_PACKED_READWRITE(ZDA::content_t, date_year);
  zda.def(py::init<>(), "Default constructor.")
      .def_readwrite("fields", &ZDA::fields)
      .def(
          "getDateTimeAsTimestamp", &ZDA::getDateTimeAsTimestamp,
          "The UTC date and time as a timestamp");

  py::enum_<mrpt::obs::GnssFixType>(m, "GnssFixType")
      .value("UNKNOWN", mrpt::obs::GnssFixType::UNKNOWN)
      .value("NO_FIX", mrpt::obs::GnssFixType::NO_FIX)
      .value("AUTONOMOUS", mrpt::obs::GnssFixType::AUTONOMOUS)
      .value("SBAS", mrpt::obs::GnssFixType::SBAS)
      .value("GBAS", mrpt::obs::GnssFixType::GBAS)
      .value("DGPS", mrpt::obs::GnssFixType::DGPS)
      .value("RTK_FLOAT", mrpt::obs::GnssFixType::RTK_FLOAT)
      .value("RTK_FIXED", mrpt::obs::GnssFixType::RTK_FIXED)
      .value("PPP", mrpt::obs::GnssFixType::PPP)
      .value("DEAD_RECKONING", mrpt::obs::GnssFixType::DEAD_RECKONING)
      .value("SIMULATION", mrpt::obs::GnssFixType::SIMULATION);

  using ObsGPS = mrpt::obs::CObservationGPS;
  py::class_<ObsGPS, mrpt::obs::CObservation, std::shared_ptr<ObsGPS>> obsGPS(
      m, "CObservationGPS",
      "This class stores messages from GNSS or GNSS+IMU devices, from consumer-grade inexpensive "
      "GPS receivers to Novatel/Topcon/... advanced RTK solutions.");
  obsGPS.def(py::init<>(), "Default constructor.")
      .def_readwrite("originalReceivedTimestamp", &ObsGPS::originalReceivedTimestamp)
      .def_readwrite("has_satellite_timestamp", &ObsGPS::has_satellite_timestamp)
      .def_readwrite(
          "covariance_enu", &ObsGPS::covariance_enu,
          "Optional 3x3 ENU position covariance (m^2), or None")
      .def_readwrite("fix_type", &ObsGPS::fix_type)
      .def("clear", &ObsGPS::clear, "Removes all GNSS messages")
      .def(
          "__repr__",
          [](const ObsGPS& o) { return "CObservationGPS(label='" + o.sensorLabel + "')"; })
      .def(
          "__str__",
          [](const ObsGPS& o)
          {
            std::stringstream ss;
            o.getDescriptionAsText(ss);
            return ss.str();
          })
      .def(
          "getMessageTypes",
          [](const ObsGPS& o)
          {
            std::vector<std::string> names;
            for (const auto& [type, msg] : o.messages)
            {
              if (msg)
              {
                names.push_back(msg->getMessageTypeAsString());
              }
            }
            return names;
          },
          "Names of the GNSS messages in this observation (e.g. NMEA_GGA, NV_OEM6_BESTPOS); "
          "str(obs) dumps all of them");
  bindGnssMessageAccess<GGA>(obsGPS, "GGA");
  bindGnssMessageAccess<RMC>(obsGPS, "RMC");
  bindGnssMessageAccess<GLL>(obsGPS, "GLL");
  bindGnssMessageAccess<VTG>(obsGPS, "VTG");
  bindGnssMessageAccess<GSA>(obsGPS, "GSA");
  bindGnssMessageAccess<ZDA>(obsGPS, "ZDA");

  // -------------------------------------------------------------------------
  // Rotating LiDARs: raw Velodyne packets and organized range images
  // -------------------------------------------------------------------------
  using mrpt::obs::VelodyneCalibration;
  py::class_<VelodyneCalibration>(
      m, "VelodyneCalibration", "Velodyne calibration data, for CObservationVelodyneScan.")
      .def(py::init<>(), "Empty calibration.")
      .def("empty", &VelodyneCalibration::empty, "True if no calibration is loaded.")
      .def(
          "loadFromXMLFile", &VelodyneCalibration::loadFromXMLFile, "filename"_a,
          "Loads a Velodyne XML calibration file. Returns False on error.")
      .def(
          "loadFromYAMLFile", &VelodyneCalibration::loadFromYAMLFile, "filename"_a,
          "Loads a ROS velodyne_pointcloud YAML calibration file. Returns False on error.")
      .def_static(
          "LoadDefaultCalibration",
          [](const std::string& model)
          { return VelodyneCalibration::LoadDefaultCalibration(model); },
          "lidar_model"_a,
          "Default calibration of a model (VLP16, HDL32, HDL64), or an empty one if unknown.");

  using Velo = mrpt::obs::CObservationVelodyneScan;
  py::class_<Velo::TGeneratePointCloudParameters>(
      m, "VelodyneGeneratePointCloudParameters",
      "Options of CObservationVelodyneScan.generatePointCloud().")
      .def(py::init<>(), "Default parameters.")
      .def_readwrite("minAzimuth_deg", &Velo::TGeneratePointCloudParameters::minAzimuth_deg)
      .def_readwrite("maxAzimuth_deg", &Velo::TGeneratePointCloudParameters::maxAzimuth_deg)
      .def_readwrite("minDistance", &Velo::TGeneratePointCloudParameters::minDistance)
      .def_readwrite("maxDistance", &Velo::TGeneratePointCloudParameters::maxDistance)
      .def_readwrite(
          "filterOutIsolatedPoints", &Velo::TGeneratePointCloudParameters::filterOutIsolatedPoints)
      .def_readwrite(
          "isolatedPointsFilterDistance",
          &Velo::TGeneratePointCloudParameters::isolatedPointsFilterDistance)
      .def_readwrite("dualKeepStrongest", &Velo::TGeneratePointCloudParameters::dualKeepStrongest)
      .def_readwrite("dualKeepLast", &Velo::TGeneratePointCloudParameters::dualKeepLast)
      .def_readwrite(
          "generatePerPointTimestamp",
          &Velo::TGeneratePointCloudParameters::generatePerPointTimestamp)
      .def_readwrite(
          "generatePerPointAzimuth", &Velo::TGeneratePointCloudParameters::generatePerPointAzimuth);

  py::class_<Velo, mrpt::obs::CObservation, std::shared_ptr<Velo>>(
      m, "CObservationVelodyneScan",
      "Raw packets of one Velodyne scan. generatePointCloud() decodes them into point_cloud, "
      "read with the pointCloud*() methods.")
      .def(py::init<>(), "Constructor.")
      .def_readwrite("minRange", &Velo::minRange, "Minimum valid range (m).")
      .def_readwrite("maxRange", &Velo::maxRange, "Maximum valid range (m).")
      .def_readwrite("calibration", &Velo::calibration, "Calibration used to decode the packets.")
      .def_readwrite("originalReceivedTimestamp", &Velo::originalReceivedTimestamp)
      .def_readwrite("has_satellite_timestamp", &Velo::has_satellite_timestamp)
      .def(
          "packetCount", [](const Velo& o) { return o.scan_packets.size(); },
          "Number of raw data packets.")
      .def(
          "generatePointCloud",
          [](Velo& o, const Velo::TGeneratePointCloudParameters& p) { o.generatePointCloud(p); },
          "params"_a = Velo::TGeneratePointCloudParameters(),
          "Decodes the packets into point_cloud (needs a calibration).")
      .def(
          "pointCount", [](const Velo& o) { return o.point_cloud.size(); },
          "Number of points generated by generatePointCloud().")
      .def(
          "pointCloudXYZ",
          [](const Velo& o)
          {
            const auto& pc = o.point_cloud;
            const auto n = static_cast<py::ssize_t>(pc.size());
            py::array_t<float> arr(std::vector<py::ssize_t>{n, 3});
            auto buf = arr.mutable_unchecked<2>();
            for (py::ssize_t i = 0; i < n; i++)
            {
              buf(i, 0) = pc.x[i];
              buf(i, 1) = pc.y[i];
              buf(i, 2) = pc.z[i];
            }
            return arr;
          },
          "Generated points as an Nx3 float32 array, in the sensor frame.")
      .def(
          "pointCloudIntensity",
          [](const Velo& o) {
            return py::array_t<uint8_t>(
                o.point_cloud.intensity.size(), o.point_cloud.intensity.data());
          },
          "Intensity of each generated point (uint8).")
      .def(
          "pointCloudLaserId",
          [](const Velo& o) {
            return py::array_t<int16_t>(
                o.point_cloud.laser_id.size(), o.point_cloud.laser_id.data());
          },
          "Laser (ring) of each generated point.")
      .def(
          "pointCloudAzimuth",
          [](const Velo& o) {
            return py::array_t<float>(o.point_cloud.azimuth.size(), o.point_cloud.azimuth.data());
          },
          "Azimuth of each point (rad); only with generatePerPointAzimuth.")
      .def(
          "pointCloudTimestamps",
          [](const Velo& o)
          {
            const auto& ts = o.point_cloud.timestamp;
            py::array_t<double> arr(std::vector<py::ssize_t>{static_cast<py::ssize_t>(ts.size())});
            auto buf = arr.mutable_unchecked<1>();
            for (size_t i = 0; i < ts.size(); i++)
            {
              buf(static_cast<py::ssize_t>(i)) = mrpt::Clock::toDouble(ts[i]);
            }
            return arr;
          },
          "Time of each point (UNIX seconds); only with generatePerPointTimestamp.")
      .def(
          "__repr__",
          [](const Velo& o)
          {
            return "CObservationVelodyneScan(label='" + o.sensorLabel +
                   "', packets=" + std::to_string(o.scan_packets.size()) +
                   ", points=" + std::to_string(o.point_cloud.size()) + ")";
          });

  using RotScan = mrpt::obs::CObservationRotatingScan;
  py::class_<RotScan, mrpt::obs::CObservation, std::shared_ptr<RotScan>>(
      m, "CObservationRotatingScan",
      "A scan of a rotating LiDAR (Velodyne, Ouster, ...) as organized range and intensity "
      "images: one row per laser, one column per firing.")
      .def(py::init<>(), "Constructor.")
      .def_readwrite("rowCount", &RotScan::rowCount, "Number of lasers (image rows).")
      .def_readwrite("columnCount", &RotScan::columnCount, "Number of firings (image columns).")
      .def_readwrite(
          "rangeResolution", &RotScan::rangeResolution, "Range (m) of one unit of rangeImage.")
      .def_readwrite("startAzimuth", &RotScan::startAzimuth, "Azimuth of the first column (rad).")
      .def_readwrite("azimuthSpan", &RotScan::azimuthSpan, "Azimuth span of the columns (rad).")
      .def_readwrite("sweepDuration", &RotScan::sweepDuration, "Duration of the scan (s).")
      .def_readwrite("lidarModel", &RotScan::lidarModel, "LiDAR model name.")
      .def_readwrite("minRange", &RotScan::minRange, "Minimum valid range (m).")
      .def_readwrite("maxRange", &RotScan::maxRange, "Maximum valid range (m).")
      .def_readwrite("originalReceivedTimestamp", &RotScan::originalReceivedTimestamp)
      .def_readwrite("has_satellite_timestamp", &RotScan::has_satellite_timestamp)
      .def_property(
          "rangeImage",
          [](const RotScan& o)
          {
            const auto rows = static_cast<py::ssize_t>(o.rangeImage.rows());
            const auto cols = static_cast<py::ssize_t>(o.rangeImage.cols());
            py::array_t<uint16_t> arr(std::vector<py::ssize_t>{rows, cols});
            auto buf = arr.mutable_unchecked<2>();
            for (py::ssize_t r = 0; r < rows; r++)
            {
              for (py::ssize_t c = 0; c < cols; c++)
              {
                buf(r, c) = o.rangeImage(r, c);
              }
            }
            return arr;
          },
          [](RotScan& o,
             const py::array_t<uint16_t, py::array::c_style | py::array::forcecast>& arr)
          {
            if (arr.ndim() != 2)
            {
              throw std::invalid_argument("rangeImage must be a 2D array");
            }
            const auto r = arr.unchecked<2>();
            constexpr py::ssize_t maxDim = std::numeric_limits<uint16_t>::max();
            if (r.shape(0) > maxDim || r.shape(1) > maxDim)
            {
              throw std::invalid_argument("rangeImage is too large");
            }
            // rowCount and columnCount must always match the matrix size:
            o.rowCount = static_cast<uint16_t>(r.shape(0));
            o.columnCount = static_cast<uint16_t>(r.shape(1));
            o.rangeImage.setSize(static_cast<int>(r.shape(0)), static_cast<int>(r.shape(1)));
            for (py::ssize_t row = 0; row < r.shape(0); row++)
            {
              for (py::ssize_t col = 0; col < r.shape(1); col++)
              {
                o.rangeImage(row, col) = r(row, col);
              }
            }
          },
          "Ranges (uint16, rows x columns; multiply by rangeResolution for meters, 0: invalid). "
          "A copy: assign a whole array to change it.")
      .def_property_readonly(
          "intensityImage",
          [](const RotScan& o)
          {
            const auto rows = static_cast<py::ssize_t>(o.intensityImage.rows());
            const auto cols = static_cast<py::ssize_t>(o.intensityImage.cols());
            py::array_t<uint8_t> arr(std::vector<py::ssize_t>{rows, cols});
            auto buf = arr.mutable_unchecked<2>();
            for (py::ssize_t r = 0; r < rows; r++)
            {
              for (py::ssize_t c = 0; c < cols; c++)
              {
                buf(r, c) = o.intensityImage(r, c);
              }
            }
            return arr;
          },
          "Intensities (uint8, rows x columns), a copy.")
      .def_property_readonly(
          "organizedPoints",
          [](const RotScan& o)
          {
            const auto rows = static_cast<py::ssize_t>(o.organizedPoints.rows());
            const auto cols = static_cast<py::ssize_t>(o.organizedPoints.cols());
            py::array_t<float> arr(std::vector<py::ssize_t>{rows, cols, 3});
            auto buf = arr.mutable_unchecked<3>();
            for (py::ssize_t r = 0; r < rows; r++)
            {
              for (py::ssize_t c = 0; c < cols; c++)
              {
                const auto& p = o.organizedPoints(r, c);
                buf(r, c, 0) = p.x;
                buf(r, c, 1) = p.y;
                buf(r, c, 2) = p.z;
              }
            }
            return arr;
          },
          "Points of each range image cell (float32, rows x columns x 3), in the sensor frame.")
      .def(
          "fromVelodyne", &RotScan::fromVelodyne, "obs"_a,
          "Fills this scan from a Velodyne one (with a calibration).")
      .def("fromScan2D", &RotScan::fromScan2D, "obs"_a, "Fills this scan from a 2D LiDAR scan.")
      .def(
          "fromGeneric", &RotScan::fromGeneric, "obs"_a,
          "Fills this scan from any supported observation. Returns False if not supported.")
      .def(
          "__repr__",
          [](const RotScan& o)
          {
            return "CObservationRotatingScan(label='" + o.sensorLabel + "', model='" +
                   o.lidarModel + "', " + std::to_string(o.rowCount) + "x" +
                   std::to_string(o.columnCount) + ")";
          })
      .def(
          "__str__",
          [](const RotScan& o)
          {
            std::stringstream ss;
            o.getDescriptionAsText(ss);
            return ss.str();
          });

  // -------------------------------------------------------------------------
  // Metric map definitions (map types are registered by mrpt.maps)
  // -------------------------------------------------------------------------
  py::class_<
      mrpt::maps::TMapGenericParams, mrpt::config::CLoadableOptions,
      mrpt::serialization::CSerializable, std::shared_ptr<mrpt::maps::TMapGenericParams>>(
      m, "TMapGenericParams", "Parameters common to all metric maps.")
      .def(py::init<>(), "Default constructor.")
      .def_readwrite("enableSaveAs3DObject", &mrpt::maps::TMapGenericParams::enableSaveAs3DObject)
      .def_readwrite(
          "enableObservationLikelihood",
          &mrpt::maps::TMapGenericParams::enableObservationLikelihood)
      .def_readwrite(
          "enableObservationInsertion", &mrpt::maps::TMapGenericParams::enableObservationInsertion);

  using MapInit = mrpt::maps::TMetricMapInitializer;
  py::class_<MapInit, mrpt::config::CLoadableOptions, std::shared_ptr<MapInit>>(
      m, "TMetricMapInitializer",
      "Base class of the definitions of one metric map (its type and parameters).")
      .def_static(
          "factory", &MapInit::factory, "mapClassName"_a,
          "Creates the definition of a map by its class name, e.g. 'COccupancyGridMap2D'.")
      .def_readwrite("genericMapParams", &MapInit::genericMapParams)
      .def(
          "getMetricMapClassName",
          [](const MapInit& i) { return std::string(i.getMetricMapClassType()->className); },
          "Returns the C++ class name of the map this definition creates");

  using MapInitSet = mrpt::maps::TSetOfMetricMapInitializers;
  py::class_<MapInitSet, mrpt::config::CLoadableOptions, std::shared_ptr<MapInitSet>>(
      m, "TSetOfMetricMapInitializers",
      "A set of map definitions, used to build a CMultiMetricMap.")
      .def(py::init<>(), "Default constructor.")
      .def("size", &MapInitSet::size, "Returns the number of map definitions.")
      .def("__len__", &MapInitSet::size)
      .def("clear", &MapInitSet::clear, "Removes all map definitions.")
      .def(
          "push_back", [](MapInitSet& s, const MapInit::Ptr& i) { s.push_back(i); },
          "mapDefinition"_a, "Appends a map definition.")
      .def(
          "__getitem__",
          [](MapInitSet& s, size_t i)
          {
            if (i >= s.size())
            {
              throw py::index_error();
            }
            return *(s.begin() + static_cast<std::ptrdiff_t>(i));
          })
      .def(
          "__iter__", [](MapInitSet& s) { return py::make_iterator(s.begin(), s.end()); },
          py::keep_alive<0, 1>())
      .def(
          "__repr__", [](const MapInitSet& s)
          { return "TSetOfMetricMapInitializers(" + std::to_string(s.size()) + " maps)"; });

  // -------------------------------------------------------------------------
  // CSimpleMap: a sequence of keyframes (pose PDF + sensory frame)
  // -------------------------------------------------------------------------
  using SMap = mrpt::maps::CSimpleMap;
  py::class_<SMap, mrpt::serialization::CSerializable, std::shared_ptr<SMap>> smap(
      m, "CSimpleMap", "A view-based map: a set of poses and what the robot saw from those poses.");
  py::class_<SMap::Keyframe>(
      smap, "Keyframe",
      "One keyframe of a CSimpleMap: a pose PDF, a sensory frame and an optional twist.")
      .def(py::init<>(), "Default constructor.")
      .def(
          py::init<
              const mrpt::poses::CPose3DPDF::Ptr&, const mrpt::obs::CSensoryFrame::Ptr&,
              const std::optional<mrpt::math::TTwist3D>&>(),
          "pose"_a, "sf"_a, "localTwist"_a = std::nullopt,
          "Builds a keyframe from a pose PDF, a sensory frame and an optional twist.")
      .def_readwrite("pose", &SMap::Keyframe::pose)
      .def_readwrite("sf", &SMap::Keyframe::sf)
      .def_readwrite("localTwist", &SMap::Keyframe::localTwist);
  smap.def(py::init<>(), "Default ctor: empty map.")
      .def("size", &SMap::size, "Returns the number of keyframes in the map.")
      .def("__len__", &SMap::size)
      .def("empty", &SMap::empty, "Returns true if the map has no keyframes.")
      .def("clear", &SMap::clear, "Remove all stored keyframes.")
      .def("remove", &SMap::remove, "index"_a, "Removes the i-th keyframe.")
      .def(
          "insert",
          [](SMap& s, const mrpt::poses::CPose3DPDF::Ptr& pose,
             const mrpt::obs::CSensoryFrame::Ptr& sf,
             const std::optional<mrpt::math::TTwist3D>& twist) { s.insert(pose, sf, twist); },
          "pose"_a, "sf"_a, "localTwist"_a = std::nullopt, "Appends a keyframe")
      .def(
          "insert", [](SMap& s, const SMap::Keyframe& kf) { s.insert(kf); }, "keyframe"_a,
          "Appends a keyframe (pose PDF and sensory frame).")
      .def(
          "get",
          [](SMap& s, size_t i) -> SMap::Keyframe&
          {
            if (i >= s.size())
            {
              throw py::index_error();
            }
            return s.get(i);
          },
          py::return_value_policy::reference_internal, "index"_a, "Returns the i-th keyframe.")
      .def(
          "__getitem__",
          [](SMap& s, size_t i) -> SMap::Keyframe&
          {
            if (i >= s.size())
            {
              throw py::index_error();
            }
            return s.get(i);
          },
          py::return_value_policy::reference_internal)
      .def(
          "__iter__", [](SMap& s) { return py::make_iterator(s.begin(), s.end()); },
          py::keep_alive<0, 1>())
      .def(
          "changeCoordinatesOrigin", &SMap::changeCoordinatesOrigin, "newOrigin"_a,
          "Transforms all keyframe poses so the old origin becomes newOrigin")
      .def(
          "loadFromFile", &SMap::loadFromFile, "fileName"_a,
          "Loads a .simplemap file (possibly compressed). Returns False on error.")
      .def(
          "saveToFile", [](const SMap& s, const std::string& f) { return s.saveToFile(f); },
          "fileName"_a, "Saves to a .simplemap file. Returns False on error.")
      .def(
          "__repr__",
          [](const SMap& s) { return "CSimpleMap(" + std::to_string(s.size()) + " keyframes)"; });

  // -------------------------------------------------------------------------
  // CRawlog: a dataset of actions and observations
  // -------------------------------------------------------------------------
  using Rawlog = mrpt::obs::CRawlog;
  py::class_<Rawlog, mrpt::serialization::CSerializable, std::shared_ptr<Rawlog>> rawlog(
      m, "CRawlog", "The main class for loading and processing robotics datasets, or \"rawlogs\".");
  py::enum_<Rawlog::TEntryType>(rawlog, "TEntryType")
      .value("etSensoryFrame", Rawlog::TEntryType::etSensoryFrame)
      .value("etActionCollection", Rawlog::TEntryType::etActionCollection)
      .value("etObservation", Rawlog::TEntryType::etObservation)
      .value("etOther", Rawlog::TEntryType::etOther)
      .export_values();

  rawlog.def(py::init<>(), "Default constructor.")
      .def(
          "size", &Rawlog::size,
          "Returns the number of actions / observations object in the sequence.")
      .def("__len__", &Rawlog::size)
      .def("empty", &Rawlog::empty, "Returns true if the rawlog is empty.")
      .def("clear", &Rawlog::clear, "Removes all entries.")
      .def(
          "loadFromRawLogFile", &Rawlog::loadFromRawLogFile, "fileName"_a,
          "non_obs_objects_are_legal"_a = false,
          "Loads a .rawlog file (possibly compressed). Returns False on error.")
      .def(
          "saveToRawLogFile",
          [](const Rawlog& r, const std::string& f) { return r.saveToRawLogFile(f); }, "fileName"_a,
          "Saves to a .rawlog file. Returns False on error.")
      .def(
          "insert",
          [](Rawlog& r, const mrpt::serialization::CSerializable::Ptr& obj) { r.insert(obj); },
          "obj"_a,
          "Appends an object (CSensoryFrame, CActionCollection, CObservation, ...). The object "
          "is stored by reference, not copied.")
      .def("getType", &Rawlog::getType, "index"_a, "Returns the type of a given element.")
      .def(
          "remove", [](Rawlog& r, size_t i) { r.remove(i); }, "index"_a,
          "Removes the entry at the given index.")
      .def(
          "getAsAction", [](Rawlog& r, size_t i) { return r.getAsAction(i); }, "index"_a,
          "Returns entry i as a CActionCollection. Raises if it has a different type.")
      .def(
          "getAsObservations", [](Rawlog& r, size_t i) { return r.getAsObservations(i); },
          "index"_a, "Returns entry i as a CSensoryFrame. Raises if it has a different type.")
      .def(
          "getAsObservation", [](Rawlog& r, size_t i) { return r.getAsObservation(i); }, "index"_a,
          "Returns entry i as a CObservation. Raises if it has a different type.")
      .def(
          "getAsGeneric", [](Rawlog& r, size_t i) { return r.getAsGeneric(i); }, "index"_a,
          "Returns entry i, whatever its type")
      .def(
          "__getitem__",
          [](Rawlog& r, size_t i)
          {
            if (i >= r.size())
            {
              throw py::index_error();
            }
            return r.getAsGeneric(i);
          })
      .def(
          "__iter__",
          [](Rawlog& r)
          {
            std::vector<mrpt::serialization::CSerializable::Ptr> v;
            v.reserve(r.size());
            for (size_t i = 0; i < r.size(); i++)
            {
              v.push_back(r.getAsGeneric(i));
            }
            return py::iter(py::cast(v));
          },
          "Iterates over all entries")
      .def(
          "getCommentText", [](const Rawlog& r) { return r.getCommentText(); },
          "Returns the embedded comment text, if any")
      .def(
          "setCommentText", &Rawlog::setCommentText, "text"_a,
          "Changes the block of comment text for the rawlog.")
      .def_static(
          "detectImagesDirectory", &Rawlog::detectImagesDirectory, "rawlogFilename"_a,
          "Returns the directory of externally-stored images for a given rawlog file")
      .def(
          "__repr__",
          [](const Rawlog& r) { return "CRawlog(" + std::to_string(r.size()) + " entries)"; });
}
