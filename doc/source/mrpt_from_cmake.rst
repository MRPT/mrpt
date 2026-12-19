.. _mrpt_from_cmake:

####################################
Using MRPT in your CMake project
####################################

.. contents:: :local:

Finding MRPT from CMake
-------------------------

Each MRPT library (:ref:`module <modules>`) is an independent CMake package named
``mrpt_<module>``, which exports the imported target ``mrpt::mrpt_<module>``. Find the
libraries your code uses directly: their own dependencies are found and linked transitively.

.. code-block:: cmake

  cmake_minimum_required(VERSION 3.16)
  project(myapp LANGUAGES CXX)

  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)

  find_package(mrpt_poses REQUIRED)
  find_package(mrpt_gui REQUIRED)

  add_executable(myapp main.cpp)

  # This also adds the include directories, compile definitions, etc.
  target_link_libraries(myapp
    mrpt::mrpt_poses
    mrpt::mrpt_gui
  )

Library headers are included as ``#include <mrpt/<module>/<Class>.h>``, and their contents live
in the ``mrpt::<module>`` namespace. MRPT requires C++17 or newer.

A complete minimal project (a ``CMakeLists.txt`` and a ``.cpp`` file) is in
`doc/mrpt_example1 <https://github.com/MRPT/mrpt/tree/develop/doc/mrpt_example1>`_, and a
step-by-step tutorial in :ref:`tutorial-first-program`.

Optionally, ``find_package(mrpt_common REQUIRED)`` provides the helpers
``mrpt_add_executable()`` and ``mrpt_add_library()`` used by MRPT itself, which also set the C++
standard and compiler flags (see :ref:`tutorial_lib_layout`).


Where CMake finds MRPT
-------------------------

- **ROS 2 packages, or MRPT built from source with colcon:** source the corresponding
  ``setup.bash`` (``/opt/ros/$ROS_DISTRO/setup.bash`` or ``install/setup.bash``) before running
  CMake.
- **Ubuntu PPA:** installed in system paths, found without further steps.
- **Python wheel** (``pip install mrpt3``): the wheel also ships the C++ headers, libraries and
  CMake files. Pass its location to CMake:

  .. code-block:: bash

    cmake -S . -B build \
      -DCMAKE_PREFIX_PATH="$(python3 -c 'import mrpt.sdk; print(mrpt.sdk.get_cmake_prefix_path())')"

See :ref:`downloadmrpt` for all the installation options.


In a ROS 2 package
-------------------------

The ``CMakeLists.txt`` is the same; in addition, add one ``<depend>`` per MRPT module used
directly to ``package.xml``, for example ``<depend>mrpt_poses</depend>``. See
:ref:`tutorial-mrpt-ros2`.


Porting from MRPT 2.x
-------------------------

In MRPT 2.x, packages were named ``mrpt-<module>`` and targets ``mrpt::<module>``:

.. code-block:: cmake

  find_package(mrpt-poses)
  find_package(mrpt-gui)

  add_executable(myapp  main.cpp)
  target_link_libraries(myapp mrpt::poses mrpt::gui)

See :doc:`page_porting_mrpt3` for all the changes between MRPT 2.x and 3.x.
