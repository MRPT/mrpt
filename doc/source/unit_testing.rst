.. _unit_testing:

======================
Unit testing in MRPT
======================

Each MRPT module has its own `unit tests <https://en.wikipedia.org/wiki/Unit_testing>`_, written
with GoogleTest: from elementary matrix operations up to complete SLAM algorithms run on small
datasets. They run in GitHub Actions on every push and pull request, on Linux, Windows and
macOS. Modules with Python bindings also have Python tests.

.. contents:: :local:


Building and running the tests
------------------------------

Tests are not built by default (``BUILD_TESTING`` is ``OFF``). Enable them when building with
colcon, then run them with ``colcon test``. Note that ``--cmake-args`` on the command line replaces
the arguments in ``colcon_defaults.yaml``, so repeat the build type there:

.. code-block:: bash

  colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
  colcon test --event-handlers console_direct+
  colcon test-result --verbose   # summary of the failed tests, if any

To build and test a single module (and build its dependencies):

.. code-block:: bash

  colcon build --packages-up-to mrpt_poses \
    --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
  colcon test --packages-select mrpt_poses --event-handlers console_direct+

The tests of ``mrpt_gui`` need a display: on a headless machine, run ``colcon test`` inside
``xvfb-run -a``, as the CI does.


Running a test executable directly
-----------------------------------

Each module ``mrpt_<name>`` builds one executable, ``test_mrpt_<name>``, in
``build/mrpt_<name>/bin/``. Running it directly is handy while developing, since it accepts all
the `GoogleTest options <https://google.github.io/googletest/advanced.html#running-test-programs-advanced-options>`_:

.. code-block:: bash

  source install/setup.bash
  build/mrpt_poses/bin/test_mrpt_poses --gtest_list_tests
  build/mrpt_poses/bin/test_mrpt_poses --gtest_filter='SE3*'

This is also the way to run a test under a debugger or a memory checker:

.. code-block:: bash

  gdb --args build/mrpt_poses/bin/test_mrpt_poses --gtest_filter='SE3*'
  valgrind build/mrpt_poses/bin/test_mrpt_poses
  valgrind --tool=helgrind build/mrpt_poses/bin/test_mrpt_poses   # threading errors

For CTest, each module registers ``test_mrpt_<name>_build`` (which builds the executable),
``run_test_mrpt_<name>`` and, in modules with bindings, ``python_<name>``. They can also be run
from the module build directory with ``ctest --output-on-failure``.


Writing tests
-------------

Tests live in ``modules/mrpt_<name>/tests/``, in files named ``*_unittest.cpp``, which must be
listed in the ``UNIT_TEST_SOURCES`` of the module ``CMakeLists.txt`` (see
:ref:`tutorial_lib_layout`). For example:

.. code-block:: cpp

  #include <gtest/gtest.h>
  #include <mrpt/poses/CPose2D.h>

  TEST(CPose2D, ComposeWithInverseIsIdentity)
  {
    const mrpt::poses::CPose2D p(1.0, 2.0, 0.3);
    const mrpt::poses::CPose2D id = p + (-p);
    EXPECT_NEAR(id.x(), 0.0, 1e-9);
    EXPECT_NEAR(id.y(), 0.0, 1e-9);
    EXPECT_NEAR(id.phi(), 0.0, 1e-9);
  }

Tests that need data files (configuration files, small datasets) find the ``mrpt_data``
module with ``mrpt::mrpt_data_dir()``, declared in ``<test_mrpt_common.h>``, which returns the path
in the ``MRPT_DATA_DIR`` macro that the build defines for every test executable when it finds
``mrpt_data``. See existing tests for examples, such as
`modules/mrpt_maps/tests/COccupancyGridMap2D_serialization_unittest.cpp <https://github.com/MRPT/mrpt/blob/develop/modules/mrpt_maps/tests/COccupancyGridMap2D_serialization_unittest.cpp>`_.
