^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_common
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* Python modules can be imported in Debug builds with pybind11 older than 2.12 (`#1555 <https://github.com/MRPT/mrpt/issues/1555>`_)
* Fix build of SIMD sources with clang and precompiled headers (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* package.xml of all packages: SPDX license identifier, and links to the new website (`#1543 <https://github.com/MRPT/mrpt/issues/1543>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* Fix GCC and CMake warnings (CMP0177: PYTHON_INSTALL_DIR without a trailing slash)
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------
* Python wheel (pip install mrpt3), with a C++ SDK (`#1489 <https://github.com/MRPT/mrpt/issues/1489>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------
* mrpt_add_test(): build the test target from the top of the build tree (fixes Ninja subdirectory tests)
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------
* fix cmake warning
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------

3.5.0 (2026-10-07)
------------------
* CMake config: add EXTRA_PRE_DEPS_CONFIG_CMDS hook; mrpt_imgui_vendor uses it to prefer GLVND (fixes CMP0072 warning in consumers)
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* Merge pull request `#1419 <https://github.com/MRPT/mrpt/issues/1419>`_ from MRPT/fix/windows-imgui-glew-link
* fix(mrpt_common): include additional export targets in build-tree export()
* changelogs
* mrpt_common: propagate --coverage to mrpt_add_executable
* Contributors: Jose Luis Blanco-Claraco


3.2.0 (2026-09-16)
------------------
* Merge branch 'develop' into fix/stereo-rectify-map-axis-swap
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------
* cmake: skip building tests on the ROS build farm's dev jobs to prevent timeouts. Use -DMRPT_FORCE_TESTS_ON_ROS_BUILDFARM=ON to override.
* Contributors: Jose Luis Blanco-Claraco

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------

3.1.0 (2026-07-03)
------------------

3.0.4 (2026-06-17)
------------------

3.0.3 (2026-06-15)
------------------

3.0.2 (2026-06-11)
------------------
* fix: BUILD_TESTING=OFF default was ignored due to include(CTest) ordering
  CTest's own option(BUILD_TESTING ... ON) ran first and created the cache
  variable, making our subsequent option(BUILD_TESTING ... OFF) a no-op.
  This left BUILD_TESTING=ON on the ROS build farm (which doesn't pass
  -DBUILD_TESTING=OFF), causing find_package(GTest REQUIRED) to fail and
  break the mrpt_core binary build.
  Also fix CI workflows to pass the correct -DBUILD_TESTING=ON flag
  (macOS/Windows previously used the non-existent MRPT_BUILD_TESTING,
  and Linux relied on the buggy default).
* Contributors: Jose Luis Blanco-Claraco

3.0.1 (2026-06-11)
------------------
* Merge pull request `#1363 <https://github.com/MRPT/mrpt/issues/1363>`_ from MRPT/fix/dont-export-eigen3-dep
  refactor: limit visibility of eigen3 as build dep
* refactor: limit visibility of eigen3 as build dep
* cmake: default BUILD_TESTING to OFF to fix FTBFS on Humble build farm
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
--------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

0.4.0 (2024-08-20)
------------------
* Reorganize cmake scripts to make them compatible with both ROS1 catkin and ROS2 ament
* Contributors: Jose Luis Blanco-Claraco

0.3.3 (2024-08-14)
------------------
* make the package to build on ROS 1 too
* Contributors: Jose Luis Blanco-Claraco

0.3.2 (2024-08-09)
------------------
* Fix ament_xmllint warnings
* Contributors: Jose Luis Blanco-Claraco

0.3.1 (2024-04-30)
------------------
* Bump cmake_minimum_required to 3.5
* Fix clang warning
* Contributors: Jose Luis Blanco-Claraco

0.3.0 (2024-01-07)
------------------
* Fix usage of mola:: cmake prefix
* add package file attribute
* Contributors: Jose Luis Blanco-Claraco

0.2.2 (2023-09-08)
------------------
* Fix package name in docs
* Generate ament-correct package for ROS2 builds
* fix lib name in cmake warning message
* Contributors: Jose Luis Blanco-Claraco

0.2.1 (2023-09-02)
------------------

0.2.0 (2023-08-24)
------------------
* First public release as ROS 2 package.
