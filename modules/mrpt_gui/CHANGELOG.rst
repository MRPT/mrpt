^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_gui
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* Fix usage of wx windows from several threads, and their safe destruction (`#1558 <https://github.com/MRPT/mrpt/issues/1558>`_)
* CDisplayWindowPlots::image() updates the image with the same name instead of adding layers (`#1558 <https://github.com/MRPT/mrpt/issues/1558>`_)
* Fix crashes at program exit after closing the last window (`#1556 <https://github.com/MRPT/mrpt/issues/1556>`_)
* Windows and icons accept 16-bit images (`#1538 <https://github.com/MRPT/mrpt/issues/1538>`_)
* mrpt_nanogui: the installed CMake config finds Eigen3 (`#1541 <https://github.com/MRPT/mrpt/issues/1541>`_)
* Fix build with MRPT_OPENGL_PROFILER=ON (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------
* Python wheel: nanogui 3D windows from Python, complete C++ SDK, NumPy arrays as MRPT matrices (`#1496 <https://github.com/MRPT/mrpt/issues/1496>`_)
* Fix builds using the embedded assimp, octomap and GLFW (`#1488 <https://github.com/MRPT/mrpt/issues/1488>`_)
* mrpt_gui: remove unused GLU includes
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------

3.6.0 (2026-10-28)
------------------
* Declare linked system libraries as package.xml <depend> to fix RHEL downstream link failures (`#1473 <https://github.com/MRPT/mrpt/issues/1473>`_)
* Update nanogui submodule
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------
* Support Eigen 5.0 version and include dir detection (`#1467 <https://github.com/MRPT/mrpt/issues/1467>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------

3.5.0 (2026-10-07)
------------------
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* wx dialogs: drop alignment flags combined with wxEXPAND
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------
* mathplot: fix wx assert on first plot of a bitmap layer.
* Update nanogui submodule: include <cassert> where assert() is used.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* fix: improve headless GUI testing under Xvfb and address the real failures uncovered by the coverage pass.
* fix: correct GUI timing, mouse, modifier, and color-handling bugs that were causing crashes or wrong behavior.
* fix: document accurate GUI skip reasons and keep CI permissions minimal and read-only.
* feat: expand coverage for graph-slam and GUI code paths, raising the tested surface substantially.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------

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

3.0.1 (2026-06-11)
------------------
* fix: enable isolated/Debian-package builds of apps_gui
  Two issues surface when building packages in isolation (as the ROS build farm
  and .deb packaging do), where sibling modules are only available as installed
  packages, not as source:
  - mrpt-performance/perf-graphslam.cpp reached into another module's test
  sources via a relative path (../../../modules/mrpt_graphslam/tests/...).
  Vendor a local copy of the small test helper header instead.
  - mrpt_gui installs the public header nanogui/opengl.h which includes
  <GLFW/glfw3.h>, but only declared libglfw3-dev as a build dependency. Make it
  a public <depend> so downstream consumers get the GLFW headers.
* Merge pull request `#1363 <https://github.com/MRPT/mrpt/issues/1363>`_ from MRPT/fix/dont-export-eigen3-dep
  refactor: limit visibility of eigen3 as build dep
* refactor: limit visibility of eigen3 as build dep
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

