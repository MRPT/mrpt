^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_hwdrivers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* COpenNI2_RGBD360: getNextObservation() returns the grabbed images, and the sensor label and pose (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------
* CCameraSensor::getNextFrame() returns nullptr when no frame is grabbed
* Contributors: Jose Luis Blanco-Claraco

3.7.0 (2026-11-28)
------------------
* gps2rawlog: parse the whole input file
* Fix GCC warnings
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------

3.6.1 (2026-11-01)
------------------
* Re-enable libdc1394 (FireWire) cameras, ported to the 3.x CImage API (`#1480 <https://github.com/MRPT/mrpt/issues/1480>`_)
* dc1394 stereo: optional raw Bayer capture (bayer_decoding), Bayer pattern read from the camera, per-image demosaicing
* dc1394: frames stamped at capture time, no buffer leaks on errors, Format7 frame rates, no red/blue swap for monocular frames
* CCameraSensor::initialize() throws if a Bumblebee can not be opened, so callers can retry
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------
* Declare linked system libraries as package.xml <depend> to fix RHEL downstream link failures (`#1473 <https://github.com/MRPT/mrpt/issues/1473>`_)
* CGPSInterface: report each serial port open error once (`#1471 <https://github.com/MRPT/mrpt/issues/1471>`_)
* Fix decoding of Novatel logs without a dedicated parser; serialize generic frame headers as little-endian (`#1470 <https://github.com/MRPT/mrpt/issues/1470>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------

3.5.0 (2026-10-07)
------------------
* docs: fix nearly all Sphinx warnings
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* Fix test failures on ARM and s390x Ubuntu PPA builds
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------
* hwdrivers, comms: harden the network and serial drivers; add fake-device tests.
* Increase test coverage and fix the bugs found.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* fix formatting
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* fix(system): locate mrpt_data in 3.x layouts; stop tests passing silently
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* fix: clean up ROS buildfarm warnings and correct the real issues they exposed across MRPT.
* feat: expand hardware-driver coverage with mocked I/O streams, reviving dead pcap support and improving test depth.
* fix: fix GPS, laser, and sensor-factory defects uncovered by the new mocked-stream tests.
* fix: ensure the scanner and driver implementations behave correctly when streams are external, missing, or failing.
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

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

