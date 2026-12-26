.. _downloadmrpt:

###############
Installing MRPT
###############

MRPT 3 can be installed in several ways. Pick the one that fits your project:

.. list-table::
  :header-rows: 1
  :widths: 18 38 44

  * - Route
    - Platforms
    - Contents
  * - `Python (pip)`_
    - Linux (x86_64, aarch64), Python 3.10 or newer
    - Python bindings, plus the C++ headers and libraries. No apps.
  * - `ROS 2`_
    - ROS 2 Humble, Jazzy, Kilted, Lyrical and Rolling
    - One package per module (C++ library and Python bindings), plus the apps
  * - `Ubuntu PPA`_
    - Ubuntu 24.04 and 26.04
    - C++ libraries, apps and Python bindings, without ROS
  * - `Sources`_
    - Linux, macOS, Windows
    - Everything

There are no binary packages of MRPT 3 for Windows or macOS yet: build it from the sources.


Python (pip)
============

.. code-block:: bash

   pip install mrpt3

.. code-block:: python

   from mrpt.poses import CPose3D
   print(CPose3D(1.0, 2.0, 0.0, 0.5, 0.0, 0.0) + CPose3D(0.5, 0.0, 0.0, 0.0, 0.0, 0.0))

- Linux only (x86_64 or aarch64, glibc 2.28 or newer), Python 3.10 or newer.
- It has the Python bindings of every module except the hardware drivers (``mrpt.hwdrivers``).
  Its 3D windows are the GLFW ones (``mrpt.gui.CDisplayWindowGUI``), not the wxWidgets ones
  (``CDisplayWindow3D``), and it has no apps.
- It also ships the C++ SDK (``mrpt.sdk``): headers, shared libraries and CMake files, to build
  C++ programs and other wheels against it (see :ref:`mrpt_from_cmake`).
- ``mrpt.opengl`` and ``mrpt.gui`` need the system OpenGL and X11 libraries, present in any
  desktop. For minimal systems and containers, see the list on the
  `PyPI page <https://pypi.org/project/mrpt3/>`_.
- Do not mix it with the Python bindings of the ROS 2 or PPA packages in the same Python
  environment.

See the :ref:`python_api`, the :ref:`python_examples`, and the interactive
`MRPT notebooks <https://github.com/MRPT/mrpt-notebooks>`_.


ROS 2
=====

.. code-block:: bash

   # All libraries and apps:
   sudo apt install ros-$ROS_DISTRO-mrpt-apps-cli ros-$ROS_DISTRO-mrpt-apps-gui
   # Or only the modules you need, e.g.:
   sudo apt install ros-$ROS_DISTRO-mrpt-maps

The package of each module ``mrpt_<module>`` is ``ros-$ROS_DISTRO-mrpt-<module>``, with its C++
library and Python bindings; it depends on the packages of the modules it needs. The apps are in
``ros-$ROS_DISTRO-mrpt-apps-cli`` and ``ros-$ROS_DISTRO-mrpt-apps-gui``. These are plain CMake
packages, with no ROS dependencies. Run ``source /opt/ros/$ROS_DISTRO/setup.bash`` before using
them.

Every package is built by the ROS build farm for Ubuntu (amd64, arm64), RHEL and Fedora:
`build status <https://github.com/MRPT/mrpt/blob/develop/packaging/ROS_BUILD_STATUS.md>`_.
To use MRPT from your own ROS 2 packages, and for the ROS 2 nodes and message conversions built
on it, read :ref:`tutorial-mrpt-ros2`.


Ubuntu PPA
==========

For Ubuntu 24.04 and 26.04:

.. code-block:: bash

   sudo add-apt-repository ppa:joseluisblancoc/mrpt3-stable   # or mrpt3-develop, for nightly builds
   sudo apt install libmrpt-dev mrpt-apps python3-mrpt

- ``libmrpt-dev``: headers, libraries and CMake files of all modules (each one is also available
  as ``libmrpt-<module>-dev``).
- ``mrpt-apps``: the applications. ``mrpt-common``: example datasets and configuration files.
- ``python3-mrpt``: the Python bindings of all modules (each one is also available as
  ``python3-mrpt-<module>``).

The PPAs are `mrpt3-stable <https://launchpad.net/~joseluisblancoc/+archive/ubuntu/mrpt3-stable>`_
(releases, from the ``master`` branch) and
`mrpt3-develop <https://launchpad.net/~joseluisblancoc/+archive/ubuntu/mrpt3-develop>`_
(nightly builds, from the ``develop`` branch).

.. note::
   The ``mrpt`` packages in the official Debian and Ubuntu repositories may be older than the
   PPA. See `which distributions package MRPT <https://repology.org/project/mrpt/versions>`_.


Sources
=======

.. code-block:: bash

   git clone --recursive https://github.com/MRPT/mrpt.git

Then follow :ref:`compiling`, for Linux, macOS or Windows. The default branch, ``develop``, has
the latest changes; ``master`` points to the latest release (see :ref:`mrptGitBranches`).
Each `release <https://github.com/MRPT/mrpt/releases>`_ also has source tarballs, with a GPG
signature; they are meant for distribution packages and leave out the git submodules that
those replace with system libraries (such as nanoflann), so git is the easier way to build from
sources.


Using MRPT from your CMake project
==================================

Whatever the install route, C++ projects find MRPT modules with ``find_package()``.
See :ref:`mrpt_from_cmake`.

Coming from MRPT 2.x? Packages were renamed from ``mrpt-<name>`` to ``mrpt_<name>``, and CMake
targets from ``mrpt::<name>`` to ``mrpt::mrpt_<name>``: see :ref:`doxid-porting_mrpt3`.
