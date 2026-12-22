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

#include <mrpt/img/CImage.h>
#include <mrpt/math/CMatrixF.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/viz/CCamera.h>
#include <mrpt/viz/Scene.h>
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <vector>

namespace py = pybind11;
using namespace mrpt::opengl;
using namespace pybind11::literals;

namespace
{
using DepthMatrix = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

DepthMatrix toNumpyDepth(const mrpt::math::CMatrixFloat& depth) { return depth.asEigen(); }
}  // namespace

PYBIND11_MODULE(_bindings, m)
{
  // CFBORender::Parameters
  py::class_<CFBORender::Parameters>(
      m, "CFBORenderParameters", "Parameters for CFBORender constructor.")
      .def(
          py::init<unsigned int, unsigned int>(), py::arg("width") = 800, py::arg("height") = 600,
          "Builds the parameters for the given image size.")
      .def_readwrite("width", &CFBORender::Parameters::width)
      .def_readwrite("height", &CFBORender::Parameters::height)
      .def_readwrite("raw_depth", &CFBORender::Parameters::raw_depth)
      .def_readwrite("create_EGL_context", &CFBORender::Parameters::create_EGL_context)
      .def_readwrite("deviceIndexToUse", &CFBORender::Parameters::deviceIndexToUse)
      .def_readwrite(
          "samples", &CFBORender::Parameters::samples,
          "Antialiasing of RGB images: samples per pixel (1: none)")
      .def_readwrite("contextMajorVersion", &CFBORender::Parameters::contextMajorVersion)
      .def_readwrite("contextMinorVersion", &CFBORender::Parameters::contextMinorVersion)
      .def_readwrite("contextDebug", &CFBORender::Parameters::contextDebug);

  // CFBORender::HDRParameters
  using HDR = CFBORender::HDRParameters;
  py::class_<HDR> hdr(
      m, "CFBORenderHDRParameters",
      "How the light of the scene becomes an image, see CFBORender.setHDR().");

  py::enum_<HDR::ExposureMode>(hdr, "ExposureMode")
      .value("Manual", HDR::ExposureMode::Manual, "Fixed: exposureEV")
      .value("Automatic", HDR::ExposureMode::Automatic, "Measured in each image, see autoKey");

  py::enum_<HDR::ToneCurve>(hdr, "ToneCurve")
      .value("Clip", HDR::ToneCurve::Clip, "Proportional to the light, clipped at white")
      .value("Filmic", HDR::ToneCurve::Filmic, "A soft shoulder towards white, as in real cameras");

  hdr.def(py::init<>(), "Default parameters, with HDR disabled.")
      .def_readwrite(
          "enabled", &HDR::enabled,
          "If false (default), light above 1 is clipped, and all the other parameters are ignored.")
      .def_readwrite("exposureMode", &HDR::exposureMode, "Fixed or automatic (default) exposure.")
      .def_readwrite(
          "exposureEV", &HDR::exposureEV,
          "Manual exposure, in stops: the light is multiplied by 2^exposureEV.")
      .def_readwrite(
          "autoKey", &HDR::autoKey,
          "Automatic exposure: the log-average luminance of the image is mapped to this value.")
      .def_readwrite(
          "autoMinEV", &HDR::autoMinEV,
          "Automatic exposure: minimum value, in the units of exposureEV.")
      .def_readwrite(
          "autoMaxEV", &HDR::autoMaxEV,
          "Automatic exposure: maximum value, in the units of exposureEV.")
      .def_readwrite(
          "autoAdaptation", &HDR::autoAdaptation,
          "How much the automatic exposure and white balance change in each image, from 0 (locked) "
          "to 1 (at once).")
      .def_readwrite(
          "whiteBalance", &HDR::whiteBalance,
          "Automatic white balance, from 0 (disabled, default) to 1 (the average color becomes "
          "gray).")
      .def_readwrite(
          "glow", &HDR::glow,
          "Fraction of the light, in [0,1], that the lens spreads around its actual position.")
      .def_readwrite(
          "toneCurve", &HDR::toneCurve, "How the light is converted into image intensities.");

  // CFBORender
  py::class_<CFBORender>(
      m, "CFBORender", "Render 3D scenes off-screen directly to RGB and/or RGB+D images.")
      .def(
          py::init<unsigned int, unsigned int>(), py::arg("width") = 800, py::arg("height") = 600,
          "Convenience constructor with just dimensions.")
      .def(
          py::init<const CFBORender::Parameters&>(), py::arg("parameters"),
          "Constructor with all the parameters, e.g. to enable antialiasing.")
      .def(
          "setCamera", &CFBORender::setCamera, py::arg("camera"),
          "Set the camera to use for rendering, overriding the scene's viewport camera.")
      .def(
          "clearCameraOverride", &CFBORender::clearCameraOverride,
          "Clear any camera override, reverting to using the scene's viewport camera.")
      .def(
          "hasCameraOverride", &CFBORender::hasCameraOverride,
          "Returns true if a camera override is set.")
      .def("width", &CFBORender::width, "Returns the current render width in pixels.")
      .def("height", &CFBORender::height, "Returns the current render height in pixels.")
      .def(
          "invalidateCompiledScene", &CFBORender::invalidateCompiledScene,
          "Force recompilation of the scene on next render.")
      .def(
          "render_RGB",
          [](CFBORender& self, const mrpt::viz::Scene& scene) -> mrpt::img::CImage
          {
            mrpt::img::CImage img;
            self.render_RGB(scene, img);
            return img;
          },
          py::arg("scene"), "Render scene to an RGB CImage")
      .def(
          "setHDR", &CFBORender::setHDR, py::arg("params"),
          "Enables rendering without clipping the light at 1, and sets how that light is "
          "converted into images: exposure, white balance, lens glow, and tone curve.")
      .def(
          "getHDR", &CFBORender::getHDR, "Returns a copy of the parameters set in setHDR().",
          py::return_value_policy::copy)
      .def(
          "lastExposureEV", &CFBORender::lastExposureEV,
          "The exposure, in stops, of the last RGB image rendered with HDR enabled.")
      .def(
          "render_RGB_linear",
          [](CFBORender& self, const mrpt::viz::Scene& scene)
          {
            std::vector<float> light;
            self.render_RGB_linear(scene, light);
            return py::array_t<float>(
                {static_cast<py::ssize_t>(self.height()), static_cast<py::ssize_t>(self.width()),
                 static_cast<py::ssize_t>(3)},
                light.data());
          },
          py::arg("scene"),
          "Render the light that reaches each pixel, as linear values not clipped at 1: a "
          "float32 NumPy array (rows, cols, 3)")
      .def(
          "render_depth",
          [](CFBORender& self, const mrpt::viz::Scene& scene)
          {
            mrpt::math::CMatrixFloat depth;
            self.render_depth(scene, depth);
            return toNumpyDepth(depth);
          },
          py::arg("scene"), "Render scene to a depth map: a float32 NumPy array (rows, cols)")
      .def(
          "render_RGBD",
          [](CFBORender& self, const mrpt::viz::Scene& scene)
          {
            mrpt::img::CImage rgb;
            mrpt::math::CMatrixFloat depth;
            self.render_RGBD(scene, rgb, depth);
            return std::make_tuple(rgb, toNumpyDepth(depth));
          },
          py::arg("scene"), "Render scene to a tuple (RGB CImage, depth float32 NumPy array)");
}
