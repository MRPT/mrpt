.. _tutorial_lib_layout:

############################
MRPT source tree layout
############################

.. note::
    This page describes how the MRPT sources are organized, for MRPT
    contributors. To use MRPT from your own programs, see :ref:`mrpt_from_cmake`.

.. contents:: :local:


1. Top-level directories
-------------------------

- ``modules/``: the C++ libraries, one directory per module, named ``mrpt_<name>``
  (for example, ``mrpt_poses``). Each one is an independent CMake project and
  ROS 2 package (with its own ``package.xml``), built with
  `colcon <https://colcon.readthedocs.io/>`_. Two of them are special:

  - ``mrpt_common``: the CMake functions shared by all modules
    (``mrpt_add_library()``, ``mrpt_add_executable()``, ``mrpt_add_test()``...),
    and the common sources of the unit tests.
  - ``mrpt_data``: configuration files, small datasets and test data.

- ``apps/``: the applications, in two packages: ``mrpt_apps_cli`` (command-line
  tools) and ``mrpt_apps_gui``, with one subdirectory per application.
- ``mrpt_examples_cpp/`` and ``mrpt_examples_py/``: the C++ and Python examples.
  They also generate the docs galleries (:ref:`examples`, :ref:`python_examples`).
- ``doc/``: this documentation (Sphinx, with the C++ API extracted by Doxygen).
- ``3rdparty/``: embedded third-party code (googletest, libfreenect, RPLidar SDK...).
- ``packaging/``: release and Python wheel scripts. ``share/``: desktop
  integration files (application launchers, MIME types, icons).
- ``scripts/``: maintenance scripts.

To build only some modules and their dependencies, from the repository root:

.. code-block:: bash

  colcon build --packages-up-to mrpt_<name>
  source install/setup.bash


2. Layout of a module
----------------------

All modules follow the same structure; ``mrpt_topography`` is one of the simplest:

.. code-block:: text

  modules/mrpt_<name>/
  ├── CMakeLists.txt
  ├── package.xml                  # ROS 2 / colcon package manifest
  ├── CHANGELOG.rst                # generated from git commits at release time
  ├── LICENSE
  ├── include/mrpt/
  │   ├── <name>.h                 # convenience header including the main public headers
  │   └── <name>/                  # public headers: #include <mrpt/<name>/Foo.h>
  │       └── registerAllClasses.h
  ├── src/                         # implementation
  │   └── registerAllClasses.cpp
  ├── tests/                       # unit tests: *_unittest.cpp (C++), *_test.py (Python)
  ├── python_bindings/             # pybind11 bindings, if the module has them
  │   └── mrpt_<name>_py.cpp
  └── python/mrpt/<name>/          # the Python package: __init__.py, type stubs (.pyi)

Conventions:

- The contents of a module live in the ``mrpt::<name>`` namespace.
- ``registerAllClasses.cpp`` registers the module's serializable classes when the library is
  loaded, so that objects can be read from a file without knowing their type in advance
  (see :ref:`mrpt::serialization <doxid-group__mrpt__serialization__grp>`).
- Source files named ``*_LIN.cpp`` are only built on Linux and macOS, and ``*_WIN.cpp``
  ones only on Windows.


3. The module ``CMakeLists.txt``
---------------------------------

Modules are declared with ``mrpt_add_library()``, which sets the C++ standard,
compiler flags, exports, installation and the shared library version, and
creates the unit test target. A typical file, simplified from ``mrpt_topography``:

.. code-block:: cmake

  cmake_minimum_required(VERSION 3.16)
  project(mrpt_topography LANGUAGES C CXX)

  find_package(mrpt_common REQUIRED)
  find_package(mrpt_math REQUIRED)

  mrpt_add_library(
    TARGET ${PROJECT_NAME}
    SOURCES
      src/conversions.cpp
      src/registerAllClasses.cpp
      include/mrpt/topography/conversions.h
      # ... the rest of the sources and public headers
    UNIT_TEST_SOURCES
      tests/conversions_unittest.cpp
    PUBLIC_LINK_LIBRARIES
      mrpt::mrpt_math
    CMAKE_DEPENDENCIES
      mrpt_math
  )

  # Python bindings and their test (only in modules with bindings):
  mrpt_add_python_module(topography python_bindings/${PROJECT_NAME}_py.cpp)
  mrpt_add_python_binding_test(topography
    SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/tests/python_topography_test.py
  )

- ``PUBLIC_LINK_LIBRARIES`` lists the MRPT modules (or other targets) used in the public headers;
  ``PRIVATE_LINK_LIBRARIES``, those used only in ``src/``.
- ``CMAKE_DEPENDENCIES`` lists the packages that the module's exported CMake config file finds
  for its users (usually, those of ``PUBLIC_LINK_LIBRARIES``), so that a single
  ``find_package(mrpt_<name>)`` is enough in user code.
- Do not hardcode compiler flags (such as ``-std=c++17`` or ``-fPIC``), shared library versions,
  or ``install()`` rules for headers and libraries: ``mrpt_add_library()`` handles them.

For more options, see ``modules/mrpt_common/cmake/mrpt_cmake_functions.cmake`` or the
``CMakeLists.txt`` of other modules.


4. Unit tests
--------------

The files listed in ``UNIT_TEST_SOURCES`` are compiled into a separate executable,
``test_mrpt_<name>``, using GoogleTest. See :ref:`unit_testing` for how to build and run them.
