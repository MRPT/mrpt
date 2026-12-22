.. _compiling:

######################
Building from sources
######################

MRPT 3 is a set of independent CMake packages, built together with
`colcon <https://colcon.readthedocs.io/>`_:

- ``modules/mrpt_*``: the :ref:`libraries <modules>`, with their Python bindings and unit tests,
- ``apps/mrpt_apps_cli`` and ``apps/mrpt_apps_gui``: the :ref:`applications`,
- ``mrpt_examples_cpp``: the C++ examples.

There is no top-level ``CMakeLists.txt``. If you only want to use MRPT, installing the binary
packages is faster: see :ref:`downloadmrpt`.

.. contents:: :local:


1. Requirements and sources
===========================

- A C++17 compiler, CMake 3.16 or newer, git, and colcon. One source file of ``mrpt_maps`` is
  built as C++20, unless ``-DMRPT_WITH_CLOUDINI=OFF``; code using MRPT only needs C++17.
- Continuous integration builds and tests every package on Ubuntu 24.04 (GCC), macOS 15
  (Apple Clang, Xcode 16) and Windows Server 2025 (MSVC, 64-bit). The ROS 2 build farm also
  builds them for Ubuntu 22.04 to 26.04 (amd64, arm64), RHEL and Fedora
  (`build status <https://github.com/MRPT/mrpt/blob/develop/packaging/ROS_BUILD_STATUS.md>`_).

Get the sources, with their git submodules:

.. code-block:: bash

   git clone --recursive https://github.com/MRPT/mrpt.git
   cd mrpt
   # For a clone made without --recursive, or after pulling submodule changes:
   git submodule update --init --recursive

Some libraries are downloaded during the CMake configuration: Assimp (except with MSVC) and
OctoMap, if they are not installed, and, on Windows, Eigen and tinyxml2 (see the
:ref:`CMake options <compiling_cmake_options>`). That needs Internet access.


2. Ubuntu and Debian
====================

Dependencies
------------

The simplest way is ``rosdep``, which installs the dependencies listed in the ``package.xml``
file of every package, with the right names for each distribution. It works without ROS:

.. code-block:: bash

   sudo apt install python3-rosdep
   sudo rosdep init   # only once per machine
   rosdep update
   rosdep install --from-paths . --ignore-src -r -y

.. dropdown:: Or install them with apt

    Ubuntu 24.04 package names, from the CI workflow:

    .. code-block:: bash

       # Required to build all packages:
       sudo apt install build-essential cmake git python3-pip \
         libeigen3-dev zlib1g-dev libzstd-dev libcli11-dev \
         libglfw3-dev libglu1-mesa-dev

       # Python bindings:
       sudo apt install pybind11-dev python3-dev python3-numpy

       # GUIs: wxWidgets windows and apps, Qt (robot-map-gui), nanogui windows:
       sudo apt install libwxgtk3.2-dev qtbase5-dev libqt5opengl5-dev \
         libxrandr-dev libxxf86vm-dev

       # Parallel particle filters, 3D models, OctoMap, Velodyne calibration files,
       # faster JPEG decoding, and the system SimpleIni:
       sudo apt install libtbb-dev libassimp-dev liboctomap-dev libtinyxml2-dev \
         libturbojpeg0-dev libsimpleini-dev libicu-dev

       # Sensors and hardware drivers:
       sudo apt install libftdi1-dev libusb-1.0-0-dev libfreenect-dev libdc1394-dev \
         libavformat-dev libswscale-dev libpcap-dev libopenni2-dev

       # Unit tests (libzmq3-dev only adds the ZeroMQ serialization tests):
       sudo apt install libgtest-dev libzmq3-dev xvfb libgl1-mesa-dri

Missing optional libraries just disable the features that need them. GLFW can be left out too:
without ``libglfw3-dev``, the configuration of ``mrpt_imgui_vendor`` stops with an error, unless
it is given ``-DMRPT_IMGUI_VENDOR_ENABLE=OFF``; then ``mrpt_imgui`` and the ImGui apps (such as
RawLogViewer or SceneViewer3D) are skipped.

Build
-----

Install colcon, if you do not have it already (it comes with ROS 2):

.. code-block:: bash

   # In Ubuntu 24.04 and newer, add --break-system-packages (as CI does), or use a virtual environment:
   pip3 install colcon-common-extensions

Then, from the root of the MRPT sources:

.. code-block:: bash

   colcon build
   source install/setup.bash

``install/setup.bash`` (to be sourced in every new terminal) makes the apps, libraries and Python
modules available, and lets CMake find MRPT from your own projects (see :ref:`mrpt_from_cmake`).

From the root of the sources, colcon also reads ``colcon_defaults.yaml``, which enables
``--symlink-install``, ``CMAKE_BUILD_TYPE=RelWithDebInfo`` and ``CMAKE_EXPORT_COMPILE_COMMANDS``
(a ``compile_commands.json`` in each ``build/<package>/``, for clangd and IDEs). Arguments
passed with ``--cmake-args`` replace those of ``colcon_defaults.yaml``, so repeat the build
type:

.. code-block:: bash

   colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON

To build with clang, use separate build and install directories:

.. code-block:: bash

   CC=clang CXX=clang++ colcon build --build-base build-clang --install-base install-clang


3. macOS
========

As in CI (Apple Clang, Homebrew):

.. code-block:: bash

   brew install cmake ninja eigen assimp tinyxml2 zstd glfw googletest cli11

   python3 -m venv ~/colcon-venv
   source ~/colcon-venv/bin/activate
   pip install colcon-common-extensions numpy

   colcon build --cmake-args -G Ninja -DCMAKE_BUILD_TYPE=Release \
     -DDISABLE_WXWIDGETS=ON -DMRPT_WITH_QT=OFF
   source install/setup.bash

CI builds without wxWidgets and Qt; nanogui is disabled by default on macOS
(``MRPT_WITH_NANOGUI``). The ImGui apps are built. The Python bindings are neither built nor
tested on macOS in CI (pybind11 is not installed there).


4. Windows
==========

As in CI: 64-bit MSVC, dependencies from `vcpkg <https://vcpkg.io/>`_, and Ninja. From an
"x64 Native Tools Command Prompt" of Visual Studio, with git, Python and vcpkg installed (adjust
the path to your vcpkg):

.. code-block:: bat

   vcpkg install eigen3 zlib zstd tinyxml2 gtest cli11 pybind11 glfw3 --triplet x64-windows
   pip install colcon-common-extensions numpy

   colcon build --cmake-args -G Ninja -DCMAKE_BUILD_TYPE=Release ^
     -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake ^
     -DVCPKG_TARGET_TRIPLET=x64-windows ^
     -DDISABLE_WXWIDGETS=ON -DMRPT_WITH_QT=OFF -DDISABLE_ASSIMP=ON -DMRPT_WITH_NANOGUI=OFF ^
     -DCMAKE_JOB_POOLS=link_pool=1 -DCMAKE_JOB_POOL_LINK=link_pool
   call install\setup.bat

- The last two arguments run one link step at a time: each one copies the vcpkg DLLs next to
  its executable, and parallel link steps fail when they write the same DLLs at once.
- wxWidgets, Qt, Assimp and nanogui are disabled, as in CI. The ImGui apps are built.
- The Python bindings are built for the Python interpreter that vcpkg installs along with
  pybind11, so NumPy must be installed for it too
  (``<vcpkg>\installed\x64-windows\tools\python3\python.exe -m pip install numpy``). To run their
  tests, see the ``PYTHONPATH`` set in
  `build-windows.yml <https://github.com/MRPT/mrpt/blob/develop/.github/workflows/build-windows.yml>`_.


5. Building a subset of the packages
====================================

Each module is a package named like its directory (``mrpt_poses``, ``mrpt_maps``...); the apps
are in ``mrpt_apps_cli`` and ``mrpt_apps_gui``:

.. code-block:: bash

   # A package and all its dependencies:
   colcon build --packages-up-to mrpt_maps
   # Only these packages (their dependencies must be built already):
   colcon build --packages-select mrpt_maps mrpt_slam
   # Libraries and apps, but not the C++ examples:
   colcon build --base-paths modules apps

Some tips:

- Headers are installed as copies, even with ``--symlink-install``: after editing a header,
  rebuild its package before building or testing the packages that include it
  (``--packages-up-to`` does it).
- If the build runs out of memory, build fewer packages at once (``--parallel-workers 1``) and
  limit the jobs of each one (e.g. ``MAKEFLAGS=-j4``).
- ccache is used automatically if installed (``MRPT_BUILD_WITH_CCACHE``).
- Without colcon, build and install each package with CMake in dependency order, into a prefix
  listed in ``CMAKE_PREFIX_PATH``; this is what the pip wheel build in ``packaging/pip`` does.


.. _compiling_cmake_options:

6. CMake options
================

Pass them with ``--cmake-args -D<OPTION>=<VALUE>``. They are kept in the CMake cache of each
package (``build/<package>/CMakeCache.txt``) until changed, or until ``--cmake-clean-cache``.
CMake warns about options passed to packages that do not use them: that is harmless.

General
-------

.. list-table::
   :header-rows: 1
   :widths: 34 16 50

   * - Option
     - Default
     - Effect
   * - ``CMAKE_BUILD_TYPE``
     - ``RelWithDebInfo``
       (``colcon_defaults.yaml``)
     - ``Release``, ``RelWithDebInfo`` or ``Debug``; with GCC, also ``SanitizeAddress`` and
       ``SanitizeThread``. ``Debug`` adds a ``-dbg`` suffix to the names of the C++
       libraries, but not to the Python modules: if several build types are installed to the
       same prefix, only the Python modules of the last one are kept.
   * - ``BUILD_TESTING``
     - ``OFF``
     - Build the unit tests (see :ref:`unit_testing`). On the ROS build farm it is forced to
       ``OFF``, unless ``MRPT_FORCE_TESTS_ON_ROS_BUILDFARM=ON``.
   * - ``BUILD_SHARED_LIBS``
     - ``ON``
     - ``OFF`` builds static libraries.
   * - ``DISABLE_MRPT_AUTO_CLASS_REGISTRATION``
     - ``OFF``
     - Smaller statically linked programs; every class to be deserialized must then be
       registered by hand.
   * - ``MRPT_BUILD_MARCH_NATIVE``
     - ``OFF``
     - GCC and Clang: build with ``-march=native``. The flag is public, so code using MRPT is
       built with it too. SIMD code does not need it: on x86, the SSE2 to AVX2 kernels are always
       built and selected at run time (see :ref:`mrpt::cpu <doxid-namespacemrpt_1_1cpu>`).
   * - ``MRPT_BUILD_WITH_CCACHE``
     - ``ON``
     - Use ccache, if installed (not with MSVC or the Xcode generator).
   * - ``MRPT_EXCEPTIONS_WITH_CALL_STACK``
     - ``ON``
     - MRPT exceptions report the call stack, up to ``MRPT_EXCEPTIONS_CALL_STACK_MAX_DEPTH``
       (``50``) levels.
   * - ``ENABLE_COVERAGE``
     - ``OFF``
     - GCC and Clang: instrument the code for coverage reports (``--coverage``).
   * - ``MRPT_PYTHON_INSTALL_DIR``
     - ``lib/pythonX.Y/site-packages``
     - Install directory of the Python modules, relative to the install prefix.
   * - ``MRPT_NO_SOVERSION``
     - ``OFF``
     - Shared libraries without version numbers in their file names (used by the pip wheel).

Optional libraries
------------------

.. list-table::
   :header-rows: 1
   :widths: 34 16 50

   * - Option
     - Default
     - Effect
   * - ``DISABLE_<LIB>``
     - ``OFF``
     - Do not use an optional library, even if installed. ``<LIB>`` is one of ``ASSIMP``,
       ``FFMPEG``, ``FTDI``, ``LIBDC1394``, ``LIBUSB``, ``OPENGL``, ``OPENNI2``, ``PCAP``,
       ``TBB``, ``TINYXML2`` (and ``WXWIDGETS``, below).
   * - ``MRPT_EIGEN_USE_EMBEDDED_VERSION``
     - ``OFF`` (``ON`` on Windows)
     - Download Eigen 3.3.7 instead of using the installed Eigen.
   * - ``TINYXML2_USE_EMBEDDED_VERSION``
     - ``OFF`` (``ON`` on Windows)
     - Download tinyxml2 instead of using the installed one.
   * - ``MRPT_BUILD_ASSIMP``
     - ``ON``
     - If Assimp (3D model loading) is not installed, download and build it into ``mrpt_viz``.
       Not with MSVC.
   * - ``MRPT_BUILD_OCTOMAP``
     - ``ON``
     - If OctoMap is not installed, download and build it.
   * - ``MRPT_WITH_CLOUDINI``
     - ``ON``
     - Compress large point clouds with Cloudini when serializing them (the installed
       ``cloudini_lib``, or the git submodule). Not in static builds.
   * - ``MRPT_WITH_LIBJPEG_TURBO``
     - ``ON``
     - Decode JPEG images with libjpeg-turbo if installed, instead of stb_image.
   * - ``MRPT_HAS_ASIAN_FONTS``
     - ``ON``
     - Asian fonts in ``mrpt::img::CCanvas`` (a larger library).
   * - ``MRPT_WITH_KINECT``
     - ``ON`` if libusb-1.0 is found (not on Windows)
     - Support for Kinect sensors, through libfreenect (the installed one, or an embedded copy).
   * - ``MRPT_HAS_FFMPEG_WIN32``
     - ``OFF``
     - MSVC: use the FFmpeg binaries in ``FFMPEG_WIN32_ROOT_DIR`` (with ``include/libavcodec``,
       ...). Not tested in CI.

GUIs
----

.. list-table::
   :header-rows: 1
   :widths: 34 16 50

   * - Option
     - Default
     - Effect
   * - ``DISABLE_WXWIDGETS``
     - ``OFF``
     - Build without wxWidgets: no wxWidgets windows (such as ``CDisplayWindow3D``), and the
       apps ptg-configurator, ReactiveNavigationDemo and robotic-arm-kinematics are skipped.
   * - ``MRPT_WITH_QT``
     - ``ON``
     - Use Qt 5 in ``mrpt_gui``, if installed.
   * - ``MRPT_WITH_NANOGUI``
     - ``ON`` (``OFF`` on macOS)
     - Build the embedded nanogui, for the GLFW windows (``CDisplayWindowGUI``).
   * - ``MRPT_IMGUI_VENDOR_ENABLE``
     - ``ON``
     - Build the Dear ImGui stack (needs GLFW 3.3 or newer). With ``OFF``, ``mrpt_imgui`` and
       the ImGui apps are skipped.
   * - ``MRPT_IMGUI_VENDOR_WITH_DEMO``
     - ``OFF``
     - Include the ImGui and ImPlot demo windows (``ImGui::ShowDemoWindow()``), handy as a
       widget reference while writing GUIs.


7. Python bindings
==================

The bindings of each module are built automatically when pybind11 and the Python development
files are found (``pybind11-dev`` and ``python3-dev`` in Ubuntu), and skipped silently
otherwise. After ``source install/setup.bash``:

.. code-block:: bash

   python3 -c "from mrpt.poses import CPose3D; print(CPose3D(1.0, 2.0, 0.0, 0.5, 0.0, 0.0))"

- Bindings built with pybind11 older than 2.12 crash with NumPy 2 arrays (``mrpt.rtti`` warns
  at import): use them with NumPy 1.x, such as the system ``python3-numpy``. A NumPy 2 installed
  with pip in ``~/.local`` takes precedence over it; ``python3 -s`` ignores it.
- Do not mix these bindings with the pip wheel (``mrpt3``) in the same Python environment.
- After changing bindings, regenerate the committed ``.pyi`` stubs with
  ``scripts/generate_python_stubs.py`` (CI checks them).
- To build the pip wheel locally, in a virtual environment: ``pip install build``, then
  ``python -m build --wheel packaging/pip``. See
  `packaging/pip/README-dev.md <https://github.com/MRPT/mrpt/blob/develop/packaging/pip/README-dev.md>`_,
  also for portable (manylinux) wheels.


8. Unit tests
=============

Tests are not built by default. See :ref:`unit_testing` for how to build and run them.


9. Documentation
================

These pages and the API reference are built by ``doc/Makefile``, with Doxygen, doxyrest and
Sphinx. Build `doxyrest_b <https://github.com/vovkos/doxyrest_b>`_ first (it needs
``liblua5.2-dev libexpat-dev ragel``), then:

.. code-block:: bash

   sudo apt install doxygen graphviz virtualenv
   make -C doc DOXYREST_DIR=$HOME/code/doxyrest_b   # that is the default DOXYREST_DIR

The first run creates a Python virtual environment in ``doc/venv`` with the packages of
``doc/requirements.txt``. The output goes to ``doc/html/``. To check changes to these pages
quickly, add ``MRPT_DOCS_FAST_TEST=1``: it only processes the API of ``mrpt_gui``.
