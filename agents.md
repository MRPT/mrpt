# MRPT 3.x AI Agent Instructions

Architecture context, conventions and known pitfalls for the Mobile Robot
Programming Toolkit (MRPT) 3.x. Follow these rules when generating, refactoring
or reviewing code in this repository.

> **Keeping this file short (read before editing it):**
> * Record only durable facts: conventions, commands, non-obvious assumptions,
>   recurring pitfalls. One or two lines per item.
> * Do NOT add change logs, dated entries, "pass history", before/after
>   numbers, lists of fixed bugs, or the story of why something changed. That
>   belongs in git commit messages.
> * Do NOT list APIs or classes: the headers and doxygen docs are the reference.
> * When updating, replace or delete stale text instead of appending.

## 1. Architecture and build

* Highly modular: each `modules/mrpt_*` directory is an independent CMake
  project, built with **colcon** (like ROS 2 packages). Cross-platform (Linux,
  Windows, macOS, WebAssembly/Emscripten).
* Build: `colcon build --packages-up-to mrpt_XXX`, then `. install/setup.bash`
  to run executables or tests. `colcon_defaults.yaml` at the repo root already
  sets symlink install, RelWithDebInfo and `CMAKE_EXPORT_COMPILE_COMMANDS`.
  Installed headers are still copies: after editing a header, rebuild its own
  module before building or testing the modules that include it.
* CMake: `cmake_minimum_required(VERSION 3.16)`, always
  `find_package(mrpt_common REQUIRED)`, and define libraries with
  `mrpt_add_library` (handles C++ standard, exports, install, .so versioning):

```cmake
mrpt_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES ${LIB_SOURCES} ${LIB_PUBLIC_HEADERS}
  PUBLIC_LINK_LIBRARIES mrpt::another_module
  CMAKE_DEPENDENCIES another_module
)
```

* Find other modules with `find_package(mrpt_<module> REQUIRED)`; link to
  namespaced targets (`mrpt::mrpt_poses`, `Eigen3::Eigen`).
* Do not hardcode compiler flags (`-std=c++17`, `-fPIC`), set .so versions or
  write manual `install()` blocks for standard headers/libraries.
* On the ROS build farm (both `ROS_DISTRO` and `JENKINS_URL` set),
  `mrpt_cmake_functions.cmake` forces `BUILD_TESTING=OFF`, since the tests
  already run in GitHub Actions CI. Override with
  `-DMRPT_FORCE_TESTS_ON_ROS_BUILDFARM=ON`.
* Every rosdep key in a `package.xml` must resolve on all build farm
  platforms (Ubuntu, Debian, Fedora, RHEL); otherwise that package fails to
  build there. Leave out optional deps with an embedded fallback if missing.
* A system library linked into an installed binary must be a `<depend>`, not
  just `<build_depend>`: RPMs get no automatic shared-library requirements, so
  downstream packages then fail to link on RHEL.
* Examples feed the docs galleries and `examples.json`
  (`scripts/generate_rst_docs_examples.py`, see its docstring): the summary is
  the first paragraph of `mrpt_examples_cpp/<name>/README.md` or the first
  docstring line of `mrpt_examples_py/<name>.py`; the optional thumbnail is
  `doc/source/images/<name>_screenshot.webp`; an optional `mrpt-example:` line
  declares `requires=gui,hardware,dataset`, tags or a video. READMEs are also
  read on GitHub: link docs pages with absolute
  `https://docs.mrpt.org/reference/latest/...` URLs.

## 2. C++ guidelines

* Modern C++ (C++17/20). All code inside `mrpt::` or its sub-namespaces.
* Formatting per `.clang-format` / `.clang-tidy`: braces always
  (`if (x) {\n y;\n }`, never `if (x) y;`); use `[[nodiscard]]` where applicable.
* No raw owning pointers: `std::shared_ptr` / `std::unique_ptr` and MRPT's
  smart pointer macros.
* Do not expose Eigen headers in public API headers unless the user allows it;
  keep Eigen `#include`s in `src/`. Eigen is linked PRIVATE, so user code may
  not even have it in the include path: public templates must also avoid
  Eigen-based helpers (`mat2eig()`, `multiply_HCHt_scalar()`, `asEigen()`...).
* Avoid huge inline members: large stack objects broke exception backtraces
  on aarch64 (Ubuntu GCC 13, stack-clash protection).
* Prefer `std::optional` return values over bool + output-parameter APIs
  (keep the old signature as a `[[deprecated]]` inline shim when replacing one).
* Every new `.cpp`, `.h` and `CMakeLists.txt` starts with the MRPT header:

```cpp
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
```

## 3. Unit tests

* Test files live in each module's `tests/` and end in `_unittest.cpp`. Many
  modules (`mrpt_maps`, `mrpt_nav`, `mrpt_math`, `mrpt_img`, ...) list them
  explicitly in `LIB_UNIT_TEST_SOURCES`: a new file never runs until registered
  in the module's `CMakeLists.txt`.
* Locate test data only via `mrpt::mrpt_data_dir()`, and use `GTEST_SKIP()`
  when it is missing (never print-and-return: that reports OK while testing
  nothing).
* Tests of number parsing under a decimal-comma C locale must try several
  names (`de_DE.UTF-8`, `es_ES.UTF-8`, `en_DK.UTF-8`...) and skip if none is
  installed; `en_DK` is often the only one on Ubuntu desktops.
* GUI window tests must use `SKIP_IF_NO_GUI()` (`tests/gui_test_common.h`) and
  run under `xvfb-run`; `MRPT_SKIP_GUI_TESTS=1` forces the skip. Never
  pixel-compare window screenshots (readback is black without a compositor);
  just assert a frame of plausible size was grabbed.
* Render reference images (`mrpt_opengl` offscreen EGL/FBO tests) are
  regenerated with `MRPT_UPDATE_RENDER_REFERENCES=1
  build/mrpt_opengl/bin/test_mrpt_opengl` under `xvfb-run`. Their whole-frame
  tolerance is loose and a reference captured with a bug keeps passing: prefer
  asserting invariants on pixels (see `CFBORender_ScreenSpace_unittest.cpp`) or
  on CPU-side vertex buffers (`mrpt_viz/tests/RenderBuffers_unittest.cpp`).
  Offscreen tests that enable shadows must skip them under
  `MRPT_IS_BIG_ENDIAN`: the software renderer on s390x hangs in shadow passes.
* Useful test helpers:
  * `tests/legacy_serialization.h` (in `mrpt_math`, `mrpt_obs`, `mrpt_viz`,
    `mrpt_img`; duplicated because modules are independent) writes an object
    frame with an arbitrary serialization version, to reach the
    backwards-compatible branches of `serializeFrom()` without fixture files.
    The viz copy adds `writeLegacyRenderHeader()`.
  * `mrpt_hwdrivers/tests/mock_stream.h`: a scripted `CStream` for any driver
    using `bindIO()` / `bindStream()`. `mrpt_comms` tests use a local
    `CServerTCPSocket` (`comms_test_server.{h,cpp}`) and a pseudo-terminal for
    `CSerialPort`.
  * `mrpt_hwdrivers/tests/fake_tcp_device.h` (loopback TCP "device") and
    `pty_device.h` (pseudo-terminal "serial device", Linux only): drive drivers
    that own their socket or serial port. Drivers that open the port inside
    `doProcess()` purge it first, so the fake must keep transmitting.
  * `mrpt_opengl/tests/render_pixel_utils.h`: pixel helpers for offscreen render
    tests. Assert on pixels; the frame may be RGB or BGR, use `pixelRGB()`.
  * `mrpt::cpu::overrideDetectedFeature()` disables a SIMD feature so the
    vectorized and portable paths can be compared in one test.

## 4. Module-specific pitfalls

* **mrpt_containers**: `yaml` maps and sequences are vectors, so references to
  their nodes are invalidated when siblings are added (the JSON schema archive
  of `mrpt_serialization` keeps paths from the root instead). Map keys, quoted
  and block scalars always parse as strings; typed `as<T>()` getters still
  convert them, and throw for integers out of the range of `T`.
* **mrpt_math**: fixed-size matrices are explicitly instantiated only for some
  sizes (square `CMatrixFixed`: 2,3,4,6,7,12; `CVectorFixed`: 2,3,4,5,6,7,12;
  see `src/MatrixVectorBase_instantiate_*.cpp`). Other sizes compile but fail
  to link. Never `#pragma pack(1)` a struct holding a class like `TPoint3D`
  (SIGBUS on armhf). `wrapToPi()` returns values in [-pi, pi).
  `inverse_LLt()` throws for matrices that are not positive-definite (`chol()`
  returns false). 7x7 quaternion covariances are rank 6: their information
  form (`CPose3DQuatPDFGaussianInf`) uses a symmetric pseudo-inverse.
* **mrpt_poses**: `CQuaternion::crossProduct()`/`normalize()` force qr >= 0, so
  Jacobians of quaternion products must flip the quaternion rows when the raw
  product has qr < 0. `Lie::SE<3>::exp/log` are the pseudo-exponential maps.
  Verify new Jacobians against finite differences with total rotations above
  180 deg and near pitch = +-90 deg. GTSAM Pose3 covariances are body-frame
  (rx,ry,rz,tx,ty,tz): convert with `gtsam_wrappers::to_mrpt_se3_pdf()` /
  `to_gtsam_se3_cov6()`; `to_mrpt_se3_cov6()` only reorders (exact at identity).
  `FrameTransformer::lookupTransform(target, source)` returns the pose of target
  wrt source (the inverse of ROS tf2).
* **mrpt_graphs**: edge PDFs hold the uncertainty of the (x,y,phi) or
  (x,y,z,yaw,pitch,roll) parameters, translation in the edge origin frame.
  Optimizers and g2o files use the local residual `pseudoLog(Z^-1 X)`; convert
  with `graphs::detail::infoParamsToLocal()` / `infoLocalToParams()`. Honor
  `edges_store_inverse_poses` in any new edge consumer.
* **mrpt_serialization**: in schema (JSON) archives, write lists with
  `resize(n)` and then `[i]`, and read their length with `size()`; never
  store a separate count field. Missing entries read as 0, `false` or `""`.
  Large per-element arrays in `mrpt_obs` use the base64 blobs of
  `src/schema_base64_array.h` (`{"dtype": "<f4", "base64": ...}`) instead.
  `CArchive::read()` overrides must return 0 at the end of the data, not
  throw: only that is a `CExceptionEOF` where an object starts. Exceptions of
  the stream (e.g. `CCompressedInputStream` on truncated or corrupted data)
  pass through. `CArchive::ReadBuffer()` throws if it cannot read all the bytes.
  The header-only `zmq_serialization.h` is tested in `mrpt_poses`, only if
  libzmq (`libzmq3-dev`) is found.
* **mrpt_img**: `CImage::at<T>()` is a raw `reinterpret_cast`; for 3-channel
  images use `at<uint8_t>(x, y, channel)`, not `at<TColor>()`.
  `scaleHalf()`/`grayscale()` dispatch to SSE2/SSSE3 kernels and return whether
  a fast path ran; the gray kernel needs `width % 16 == 0`, and no kernel runs
  in place. `scaleHalf()` with `IMG_INTERP_NN` point-samples.
  `BayerPattern` names the top-left 2x2 block (ROS convention); OpenCV's
  `COLOR_Bayer*` names are shifted (ROS `RGGB` == `COLOR_BayerBG2RGB`).
  `loadFromFile()`/`loadFromEncodedBuffer()` keep 16-bit files (PNG...) as
  `PixelDepth::D16U`; drawing and filters are 8-bit only (convert with
  `toPixelDepth()`), and `saveToFile()` writes 8 bits per channel.
  JPEG is decoded with libjpeg-turbo if found at build time, else stb_image:
  pixels differ by a few levels between builds, so tests must not compare
  decoded JPEG pixels exactly (`CImage::setUseLibJpegTurbo(false)` or
  `MRPT_IMG_LIBJPEG_TURBO=0` forces stb_image).
* **mrpt_viz** has no OpenGL dependency (scene-graph description consumed by
  `mrpt_opengl`), so it is testable with plain unit tests. The orbit camera
  model lives only in `CCamera::ComputeOrbitEyeAndUp()`, shared by the
  renderer (`CompiledViewport`) and picking (`get3DRayForPixelCoord()`);
  `CFBORender_CameraPicking_unittest` checks that both agree. Likewise for
  `CCamera::PinholeForViewport()` (pinhole intrinsics vs. viewport size).
* **mrpt_opengl**: `Texture` shares one GL texture among users of the same
  image buffer and options only within one `Options::shareScope`
  (`CompiledScene` uses the EGL context it was compiled in; all non-EGL
  contexts share one scope; `nullptr` never shares). Release a texture before
  re-uploading changed pixels that live in the same buffer. `CompiledScene`
  re-walks the scene graph only when `mrpt::viz::sceneChangeCount()` changes.
  Pose/scale/visibility setters bump `transformVersion()` only (no buffer
  rebuild); geometry changes must call `notifyChange()`. An object at several
  places of the scene graph has one set of GPU proxies per `CompiledScene`,
  and copies of one geometry are drawn instanced: every triangle shader must
  apply the `instanceMatrix` attribute (`INSTANCE_MATRIX_ATTRIB_LOCATION`,
  identity outside instanced draws).
  Texture units are fixed in `DefaultShaders.h`; every sampler a shader
  declares must be set to a unit even when unused, never one used by a sampler
  of another type (a GL error); disabled `sampler2D`s may point to unit 0.
  `irradiance-volume.f.glsl` and `mrpt::viz::CIrradianceVolume::lightAt()` do
  the same math: change both. The cube face convention of point light
  shadow maps is duplicated in `CompiledViewport.cpp` and
  `shadow-calculation.f.glsl`: change both. So is the choice of the light with
  cascaded shadows (the first directional one), in
  `TLightParameters::primaryDirectionalDirection()` and the
  `*triangles-shadow-2nd.f.glsl` shaders. Each cube face is cached by a
  hash of the `m_changeCount` of the proxies in its frustum, so
  `CompiledScene` must bump it only on actual changes.
  `glLineWidth()` > 1 does not work in core profile/ES/WebGL: lines wider
  than 1 px use the `WIREFRAME_THICK` shader (instanced quads, tutorial 2.13).
  Orthogonal orbit cameras clip at [-far, far] around the eye (it is just a
  consequence of the zoom), and lighting shaders take the view direction from
  `cam_ortho_view_dir` for them, not from `cam_position`.
  Pinhole cameras (`setProjectiveFromPinhole()`) place image coordinate
  (u,v) at the corner of pixel (u,v), not its center: rendered objects appear
  0.5 px up-left of `camera_geometry` projections. `CFBORender` lens
  distortion follows the same convention.
  `CFBORender::setHDR()` renders the scene into a `GL_RGBA16F` image: fragment
  shaders must not clamp lit colors, nor output them as `lowp` (up to 2.0 in ES).
  `glGenerateMipmap()` is only an exact average for power-of-two sizes; in others,
  each driver shifts or drops texels.
* **mrpt_imgui**: the shared framework of the ImGui apps (app shell with
  docking, background scene, timeline, image/plot/log panels, file dialogs,
  `AsyncTask`). It links Dear ImGui + ImPlot PUBLIC from `mrpt_imgui_vendor`
  (static library; without GLFW, configuring the vendor package fails unless
  `-DMRPT_IMGUI_VENDOR_ENABLE=OFF`, and then both packages are skipped). Keep it
  free of `mrpt_obs`/`mrpt_maps`: per-observation panels belong to the
  registry in `apps/mrpt_apps_gui/imgui-common/` (internal, not installed).
  `renderAsBackground()` draws from an ImGui draw callback straight into the
  bound framebuffer. Headless runs of apps: `MRPT_IMGUI_MAX_FRAMES=N` and
  `MRPT_IMGUI_SCREENSHOT=file.png` under `xvfb-run`; never pixel-compare.
* **mrpt_gui**: `mrpt/gui/WxUtils.h` pulls in wxWidgets headers but the library
  links wxWidgets privately; test targets need
  `target_link_libraries(... PRIVATE imp_wxwidgets)`. macOS/Windows CI builds
  with `-DDISABLE_WXWIDGETS=ON`.
  The wx thread is not stopped with the last window but at program exit, while
  static objects are destroyed: never destroy global data that it uses.
  wx windows can only be modified from the wx thread: other threads must send
  requests (`PushPendingWxRequest()`), and lock `CBaseGUIWindow::m_mtx` to read
  from the window. Never hold it while publishing events.
* **mrpt_hwdrivers**: several `MRPT_HAS_*` macros (`MRPT_HAS_OPENCV`,
  `MRPT_HAS_ROBOPEAK_LIDAR`, `MRPT_HAS_NIDAQMX*`, `MRPT_HAS_PGR_FLYCAPTURE2`,
  `MRPT_HAS_KINECT_CL_NUI`) are never defined in 3.x, so those paths are
  compiled out; defining one alone does not make it build. Some sources never
  include `mrpt/hwdrivers/config.h`, so even defined macros read 0 there.
  libdc1394 grabbers can only be tested without a camera through
  `CImageGrabber_dc1394::decodeStereoFrame()`.
* **mrpt_nav**: tests must advance the *navigation* time
  (`getNavigationTime()`), not just the clock, due to a 20 ms throttle in
  `updateCurrentPoseAndSpeeds()`. `CPTG_DiffDrive_*` need a polygonal
  `shape_x0`/`shape_y0`/... config; `CPTG_Holo_Blend` takes `robot_radius`
  (rejects polygons), and a waypoint with default `speed_ratio = 1.0` yields no
  viable movement.
* **mrpt_obs**: `CObservationVelodyneScan` per-ray timestamps derive from
  `CObservation::timestamp`, not `getOriginalReceivedTimeStamp()`.
  `CObservationRotatingScan::organizedPoints` are in the sensor frame
  (consumers apply `sensorPose`).
  `CObservation3DRangeScan::unprojectInto()` colors points straight from the
  intensity pixel of each depth pixel only if both cameras coincide and their
  images have the same size; otherwise it projects them, with the intensity lens
  distortion (feature macro `MRPT_HAS_3DSCAN_INTENSITY_PROJECTION`). Into
  another container, it stores each output pixel in `points3D_idxs_{x,y}` only
  if `hasPoints3D` is false: the observation's own points are never altered.
  GNSS message fields are `#pragma pack(1)`: copy them before binding them to a
  reference (e.g. in `EXPECT_EQ`), or they crash on armhf (Bus error).
* **mrpt_maps**: `CVoxelMapRGB` / `CColouredOctoMap` color 3D scans via
  `hasRangeImage` + camera intrinsics, not `hasPoints3D` (a hand-built
  `CObservation3DRangeScan` needs `setIntrinsicParamsFromValues()` and a filled
  `rangeImage`); without a range image, `CVoxelMapRGB` inserts the uncolored
  `points3D_*`. `CGasConcentrationGridMap2D::build_Gaussian_Wind_Grid()`
  caches a LUT file in the current working directory.
  `COccupancyGridMap3D`'s `determineMatching2D()` and `compute3DMatchingRatio()`
  are unimplemented and throw; it has no observation likelihood
  (`canComputeObservationLikelihood()` is false, the likelihood is 0).
  Constructors of concrete `CMetricMap` classes must stay out-of-line: user
  code inlining one (base ctor call + merged vptr stores) is miscompiled by
  GCC with LTO (calls devirtualized to `__builtin_unreachable`).
  `CSimplePointsMap`/`CGenericPointsMap` serialize clouds of >= 250k points
  with Cloudini (`CPointsMap::serializationOptions()`, `MRPT_POINTS_CLOUDINI*`
  env vars), in 64k-point chunks coded in parallel; smaller ones keep the
  previous (raw) serialization version. Cloudini is the system `cloudini_lib`
  or the `3rdparty/cloudini` submodule (shipped by `make_release.sh`); only
  `src/maps/cloudini_codec.cpp` is built as C++20 (the `cxx_std_20` usage
  requirement of the cloudini target is stripped on purpose).
  Pending: once Cloudini PRs #166 (no PCL in `cloudini_lib`) and #167
  (faster single-field codec) are released, bump the submodule and declare
  `<depend>cloudini_lib</depend>` in `package.xml` to use the system package.
* **mrpt_slam**: only the auxiliary particle filters go through
  `PF_SLAM_implementation_gatherActionsCheckBothActObs()`; `pfStandardProposal`
  reads the action directly. An empty sensory frame counts as valid: pass a
  null `sf` to keep a movement accumulated. Data association of bearings needs
  the `data_association_full_covariance()` overload with `angular_components`.
* **mrpt_topography**: every ENU helper uses the ellipsoid normal as "Up".
  The inverse of `geodeticToENU_WGS84()` is `ENUToGeodetic_WGS84()` (returns
  lon/lat/height); `ENUToGeocentric()` returns geocentric (ECEF) coordinates
  and inverts `geocentricToENU_WGS84()`. In MRPT 2.x and 3.0.x,
  `ENUToGeocentric()` used a geocentric-radial "Up" instead. UTM uses the
  Krueger n^6 series (sub-mm) and plain 6-degree zones (no Norway/Svalbard
  exceptions; longitude 180 is zone 1).
* Known-unreachable code kept on purpose: `mrpt_rtti`'s deferred
  class-registration queue, the `shared_ptr<yaml>` alternative in
  `mrpt_containers`' `scalar_t` (ABI-affecting), `mrpt_viz`'s
  `CTextMessageCapable::regenerateGLobjects()`, and `mrpt_io`'s
  `internal::free_fn_for_zmq()` (ABI).

## 5. Recurring defect shapes worth grepping for

* `if (version >= N)` with no `else` in `serializeFrom()`: fields missing from
  an old stream keep the reused object's previous values.
* `serializeFrom()` resizing a container to a count read from the stream
  without checking it against sizes read earlier (e.g. grid dimensions):
  accessors trusting those sizes then index past the buffer.
* `for (size_t i = 0; i < n - 1; i++)` underflows when `n == 0`; write
  `i + 1 < n`.
* Grid indices from `x2idx()`/`y2idx()` are negative for points outside the
  map: stored in unsigned variables (or compared to unsigned loop counters)
  they wrap into huge ranges.
* A method taking a non-recursive lock and calling another one that locks the
  same mutex.
* Output parameters read instead of written, output containers taken by value
  or not resized, a callee that overwrites (rather than appends to) an output
  the caller had already filled, and "in-place" operations that free the
  source buffer before reading it.
* Multi-byte data read/written with raw `ReadBuffer()`/`WriteBuffer()` or
  `memcpy` instead of `*FixEndianness()`: breaks on big-endian (s390x).
  Streams and sensor packets are little-endian.
* `CArchive::ReadBuffer()` throws only if *no* byte is read: fixed-size reads
  must check the returned count, or truncated streams are silently accepted.
* `#if MRPT_IS_BIG_ENDIAN` or `#if MRPT_HAS_*` in a file that does not
  include the module's `config.h` (directly or indirectly) silently reads 0.
  In `config.h.in`, prefer `#cmakedefine01 VAR` to `${VAR}`: an unset
  variable gives an empty `#define`, which breaks `#if` in user code.
* Text formats parsed or printed with locale-dependent calls (`strtod()`,
  `printf("%g")`, `std::stod()`, `std::to_string(double)`, streams not
  imbued with `std::locale::classic()`): GUI toolkits set the C locale from
  the environment, which may use a decimal comma.
* Plain `char` used as a signed byte: it is unsigned on ARM and s390x. Use
  `int8_t` / `signed char`.
* Public headers using a macro or type (`MRPT_WARNING`, `size_t`, `std::deque`)
  without including its header: they only compile after other includes. Check
  with `echo '#include <mrpt/x/y.h>' | g++ -fsyntax-only -x c++ -I... -`
  (`*_impl.h` files and headers documented to need Eigen first are exempt).
* Members read but never written; declared-but-never-defined functions.
* Documented defaults set only in `loadFromConfigFile()`, with the member
  itself left uninitialized.
* A getter/setter pair sharing a name where the setter's only argument has a
  default: the no-argument call on a non-const object resolves to the setter.
* Doxygen that references functions that no longer exist in 3.x.

## 6. Python bindings (pybind11)

* Each module `mrpt_foo` has its own Python module, made of:
  1. `modules/mrpt_foo/python_bindings/mrpt_foo_py.cpp` defining
     `PYBIND11_MODULE(_bindings, m)` (the library is always `_bindings.so`).
  2. `modules/mrpt_foo/python/mrpt/foo/__init__.py`: `from . import _bindings
     as _b`, `ClassName = _b.ClassName` per wrapped name, and `__all__`.
     Pythonic extras (`__array__`, operators, constants) may be monkey-patched
     here.
  3. `mrpt_add_python_module(foo python_bindings/${PROJECT_NAME}_py.cpp)` in
     the module's `CMakeLists.txt` (uncomment it if commented out).
* `mrpt` is a PEP 420 namespace package: never add an `mrpt/__init__.py`.
* `package.xml` must `build_depend` on `pybind11-dev` and `python3-dev`:
  `mrpt_add_python_module()` silently skips the bindings if pybind11 is not
  found (e.g. on the ROS build farm).
* A new Python module also needs its own `python3-mrpt-<mod>` Debian package
  (`debian/control`, the `python3-mrpt` metapackage, a `.install` file and the
  import list in `debian/tests/control`); see "Releases" below.
* The pip wheel (`packaging/pip`, see its `README-dev.md`) builds the modules
  in `MRPT_WHEEL_MODULES` of its `CMakeLists.txt` and ships them with a C++
  SDK (`mrpt.sdk`). Module code must not assume a fixed install prefix: the
  wheel is relocatable (RPATH `$ORIGIN`), with no `share/mrpt_data`. Its
  public C++ dependencies (Eigen, oneTBB, nanoflann, GLFW inside nanogui) are
  in the SDK too; its windows are nanogui ones (no wxWidgets), so Python
  examples use `CDisplayWindowGUI.spinOnce()`, not `CDisplayWindow3D`.
* Wheels support Python 3.10 (cp310) only for Ubuntu 22.04 / ROS 2 Humble
  users: from June 2027, set `requires-python = ">=3.11"`. The wheels are
  built for every CPython version allowed by it that the pinned cibuildwheel
  supports (bumped by Dependabot): there is no list of versions to maintain.
* Examples live in `mrpt_examples_py`; extend them when wrapping new classes.
* The `.pyi` stubs next to each `__init__.py` are generated and committed: run
  `scripts/generate_python_stubs.py` after changing bindings (CI fails if they
  are stale and uploads the right ones as the `python-stubs` artifact, since
  output depends on the pybind11 version; hence the pinned `ubuntu-24.04` runner
  in `build-linux.yml`). They are the source of the Python
  API docs; `scripts/check_python_docstrings.py` lists missing docstrings.
* Conventions:
  * Include `<pybind11/pybind11.h>` and `<pybind11/stl.h>`; add `eigen.h`,
    `numpy.h`, `operators.h`, `chrono.h`, `functional.h` as needed.
  * `py::class_<Derived, Base..., std::shared_ptr<Derived>>`, including
    `CSerializable` in the bases of serializable classes.
  * MRPT `x()` / `x(double)` accessor pairs become `def_property` with
    lambdas; public members use `def_readwrite` / `def_readonly`.
  * Resolve overloads with `py::overload_cast<...>`; turn output-argument
    methods into lambdas returning a value or `py::make_tuple(...)`.
  * Always define `__str__` and `__repr__`, and give every class and `.def`
    a docstring.
  * Register a class before any binding that takes or returns it (declare
    the `py::class_` object first, add `.def`s later), and import the
    modules of other types used in signatures in `__init__.py`; otherwise
    signatures and stubs show unnamed C++ types.
  * `__init__.py` must also import the Python modules of every MRPT library
    its C++ library links: objects of classes whose Python module is not
    imported come back typed as their nearest bound base class. Classes of
    libraries not loaded at all are registered on demand: `mrpt.rtti` sets a
    `setClassNotFoundHandler()` that imports the missing modules.
  * Timestamps: include `<mrpt/core/Clock_pybind11.h>` in every binding
    source taking or returning `mrpt::Clock::time_point` (UTC `datetime`,
    `None` if invalid; UNIX seconds accepted as input). With only
    `pybind11/chrono.h` they become `timedelta`s since 1601.
  * NumPy: Eigen types convert automatically (zero-copy via
    `Eigen::Map<const RowMajorMatrix>`); `CImage` exposes a
    `py::array_t<uint8_t>` with the Python object as buffer base.
  * Iterators: `py::make_iterator(...)` with `py::keep_alive<0, 1>()`.
    Enums: `py::enum_` + `export_values()`, `py::arithmetic()` for bitmasks.
  * Acquire the GIL (`py::gil_scoped_acquire`) in C++ callbacks invoked from
    other threads.
  * `reference_internal` for getters returning internal references,
    `reference` for singletons.
  * Pass `py::multiple_inheritance()` when the registered base is not the
    first C++ base or is a virtual base (all `mrpt.viz` renderables, drivers
    deriving `COutputLogger` first). Otherwise pybind11 casts to the base
    without adjusting the pointer: crashes or silent memory corruption.
  * A base and its derived classes must use the same holder type
    (`CLoadableOptions` uses `std::shared_ptr`, so every options struct too).
  * Bind C++ in-place operators returning `void` (`+=` of the pose PDFs) as
    `__iadd__` lambdas returning `T&`: `py::self += x` makes `a += b` set
    `a` to None in Python.
  * Fields of `#pragma pack(1)` structs (GNSS messages) must be bound with
    `MRPT_PACKED_READWRITE`, not `def_readwrite`: member pointers to unaligned
    fields crash on armhf (Bus error).
  * Build NumPy arrays with an explicit shape vector
    (`py::array_t<T>(std::vector<py::ssize_t>{n})`): with pybind11 2.9,
    `py::array_t<T>(n)` creates a zero-stride array whose elements alias.
  * Bindings built with pybind11 < 2.12 crash on NumPy >= 2 arrays (`mrpt.rtti`
    warns at import). A pip NumPy 2 in `~/.local` shadows the system one: run
    tests with `python3 -s` in that case.

## 7. Code coverage

Goal: 90% line coverage per module. Branch coverage lags lines by 15-30 points
nearly everywhere: prioritize failure-path tests.

```bash
find build -iname '*.gcda' -delete   # stale profiles corrupt the numbers
colcon build --base-paths modules apps --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DENABLE_COVERAGE=ON -DBUILD_TESTING=ON
xvfb-run -a --server-args="-screen 0 1280x1024x24" colcon test --base-paths modules apps
gcovr --root . -j$(nproc) --gcov-executable gcov-$(gcc -dumpversion | cut -d. -f1) \
  --gcov-ignore-parse-errors=all --merge-mode-functions=merge-use-line-min \
  --exclude-unreachable-branches --exclude-throw-branches \
  --exclude '.*/3rdparty/.*' --exclude '.*/stb/.*' --exclude '.*/tests/.*' \
  --exclude '.*_unittest\.cpp' --exclude '.*/python_bindings/.*' --exclude '.*/samples/.*' \
  --json-pretty -o coverage.json build
scripts/coverage_module_report.py coverage.json mrpt_math   # per-file + aggregate
```

* `xvfb-run`: otherwise GUI tests skip. `apps` in `--base-paths`: otherwise
  `rawlog-edit` CLI tests skip.
* `gcov` major version must match the compiler (use `llvm-cov gcov` for
  clang). The two `gcovr` flags after it avoid aborts on large files and on
  header templates reported at different lines.
* Build the coverage tree as `RelWithDebInfo`, not Debug: GCC 13 at `-O0` may
  place a return-slot temporary of an `alignas(32)` `CMatrixFixed` at 16-byte
  alignment, and Eigen's aligned-map assertion then aborts the whole test
  binary, so it writes no coverage data.
* The Codecov uploader runs its own gcov pass unless `plugins: noop` and
  `disable_search: true` are set, which re-adds apps, tests and system headers.
* Always use `scripts/coverage_module_report.py`: with symlink install every
  header is reported twice (`modules/` and `install/`), and raw gcovr totals
  are wrong without merging.
* Measure after rebuilding and testing *all* modules: template-heavy headers
  get most of their coverage from other modules' tests.
* Main remaining gaps: `mrpt_hwdrivers` drivers that own their transport
  (need `bindIO()`/`bindStream()` first), non-wx parts of `mrpt_gui`,
  `mrpt_imgui` (63% lines; file dialogs and widgets are the gap), and
  `mrpt_libapps_cli` (better covered by subprocess tests).

## 8. Porting ROS 2 nodes

See "Porting ROS 2 nodes" in `doc/source/doxygen-docs/port_mrpt3.md`:
`package.xml` renames (`mrpt_lib*` to `mrpt_<module>`), CMake target renames
(`mrpt::<X>` to `mrpt::mrpt_<X>`), and replacing `mrpt_libtclap` with CLI11.

## 9. Releases

* Full procedure: `doc/source/make_a_mrpt_release.rst`. Each module/app has its
  own `package.xml` version and `CHANGELOG.rst`, bumped with
  `catkin_prepare_release` on `develop`; then merge into `master`, tag, and
  package with `packaging/make_release.sh`.
* `packaging/release.py` automates the whole flow, including generating,
  consolidating and committing the changelogs and asking for the bump kind
  (use `--dry-run` first; `--skip-changelogs` if the changelogs commit was
  already pushed by hand).
* ABI: the SOVERSION is `MAJOR.MINOR`, so a patch release must keep the ABI.
  Changing the layout of a public type (data members added, removed or
  reordered, virtual functions) or an exported signature needs a minor bump:
  otherwise packages built against the previous patch release load the new
  library and silently corrupt memory (e.g. a struct grown by the library
  overruns the caller's stack copy).
* Never run `release.py` or any step that pushes, tags or publishes unless the
  user explicitly asks for a release.
* Debian/Ubuntu packaging lives outside this repo, in two trees that must be
  kept consistent: the official Debian one (salsa.debian.org
  `robotics-team/mrpt`, `master`) and the Ubuntu PPA one
  (github.com/MRPT/mrpt-ubuntu-ppa-packages, one `debian/`-only branch per
  distro: `noble`, `resolute`). Whenever a module, library or Python package
  is added, removed or renamed, or the `MAJOR.MINOR` SOVERSION changes, update
  `debian/` in both trees and all PPA distro branches.

## 10. Docs and maintenance scripts

* 3D rendering pipeline (`mrpt_viz` scene graph, `mrpt_opengl` proxies,
  shaders, lights, shadows, SSAO, texture units):
  `doc/source/doxygen-docs/tutorial-3D-scenes.md`. Keep it in sync with
  rendering changes.
* Docs build: `doc/Makefile` (Doxygen + Sphinx; `scripts/build_docs.sh` just
  calls it). It also runs `doc/inline_group_members.py` (grouped members back
  into their namespaces' XML for doxyrest), `scripts/generate_llms_txt.py`
  (`llms.txt` for AI agents) and `doc/remote-static-files.sh`.
* Examples gallery and `examples.json`: `scripts/generate_rst_docs_examples.py`
  (section 1). No script makes the screenshots: capture them by hand into
  `doc/source/images/<name>_screenshot.webp`.
* Interactive Python tutorials (marimo) live in the separate repo
  `MRPT/mrpt-notebooks`, linked from the Python examples page.
* Python stubs: `scripts/generate_python_stubs.py` (section 6), not the older
  `scripts/generate-python-stubs.sh` (mypy stubs for IDEs, out of the tree);
  docstrings: `scripts/check_python_docstrings.py`.
* Formatting: `scripts/clang_format_codebase.sh [--check]` (as run by CI).
* Coverage: `scripts/coverage_module_report.py` (section 7). Releases:
  `packaging/README.md`, `packaging/release.py`, `packaging/make_release.sh`
  and `doc/source/make_a_mrpt_release.rst` (section 9).
* Docs images: keep the repo small. Only small thumbnails go in
  `doc/source/images/`; larger or animated media go in the `docs-assets/`
  folder of the `MRPT/mrpt.github.io` repo, referenced by absolute URL
  (`https://mrpt.github.io/docs-assets/...`), never renamed once published.
* App pages: `doc/source/doxygen-docs/app_<name>.md` (or `app_<name>.rst`),
  listed in the gallery of `doc/source/applications.rst`. Add or remove both
  when an app is added or dropped from `apps/*/CMakeLists.txt`.
* Modules graph (`doc/source/images/graph_mrpt_libs.svg`): regenerate with
  `doc/source/images/graph_mrpt_libs_build.sh` (reads `package.xml` files).
* ROS build farm badges of every package: `packaging/ROS_BUILD_STATUS.md`,
  generated by `scripts/generate_ros_build_status.py` (edit its `DISTROS` list
  when ROS distributions or platforms change; packages come from `package.xml`).

## 11. Agent tool usage

* Use `git -C foo ...` instead of `cd foo && git ...`.
