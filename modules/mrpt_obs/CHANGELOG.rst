^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_obs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Schema (JSON) serialization for CObservationStereoImagesFeatures (`#1514 <https://github.com/MRPT/mrpt/issues/1514>`_)

3.9.0 (2026-12-26)
------------------
* Python: CRawlog.iterateFile() streams rawlog files (replaces CRawlog.ReadFromArchive()), sensorPose is a property of all observations (replaces getSensorPose() and getTimeStamp()), and TIMUDataIndex is an IntEnum (`#1544 <https://github.com/MRPT/mrpt/issues/1544>`_)
* CObservation3DRangeScan: fix external range image layers (overwritten files, sizes, truncated files) (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* CObservation3DRangeScan: fix unprojectInto() corrupting the points of the observation, the SSE2 range filter, and points without a color (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Fix public headers that did not compile when included on their own (`#1541 <https://github.com/MRPT/mrpt/issues/1541>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------
* Schema (JSON) serialization for CObservationGPS (`#1536 <https://github.com/MRPT/mrpt/issues/1536>`_) and 7 more observation classes (`#1532 <https://github.com/MRPT/mrpt/issues/1532>`_)
* GNSS messages: reject truncated binary streams and truncated Novatel RANGECMP/VERSION element counts
* CObservationRotatingScan: check image shapes against rowCount x columnCount on schema reads; range-check narrowing reads
* Contributors: Jose Luis Blanco-Claraco, Vishwa GW

3.8.0 (2026-12-01)
------------------
* Schema (JSON) serialization for CObservation2DRangeScan, with per-beam arrays stored as base64 (`#1530 <https://github.com/MRPT/mrpt/issues/1530>`_)
* Contributors: Jose Luis Blanco-Claraco, Vishwa GW

3.7.0 (2026-11-28)
------------------
* Schema (JSON) serialization for CObservationIMU and CObservationOdometry (`#1510 <https://github.com/MRPT/mrpt/issues/1510>`_), 7 more observation classes (`#1518 <https://github.com/MRPT/mrpt/issues/1518>`_), CObservationRobotPose and CObservationBearingRange (`#1526 <https://github.com/MRPT/mrpt/issues/1526>`_)
* Schema lists are written without separate count fields, so empty lists are written as []
* CObservation3DRangeScan: color points through the intensity lens distortion, also from intensity images of another size; new MRPT_HAS_3DSCAN_INTENSITY_PROJECTION macro (`#1512 <https://github.com/MRPT/mrpt/issues/1512>`_)
* Novatel frames holding a std::vector are no longer packed, avoiding misaligned vectors
* CARMEN log timestamps are seconds, not microseconds
* CObservation2DRangeScan: fix filterByExclusionAngles() for left-to-right scans and an out-of-bounds write at the last ray
* CObservationRange: the JSON reader rejects sensor IDs that do not fit in 16 bits
* CObservationGasSensors: default-initialize TObservationENose::isActive
* Contributors: Jose Luis Blanco-Claraco, Vishwa GW

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------
* CObservation2DRangeScan: fix ray angles in truncateByDistanceAndAngle() (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* Python bindings: set the ranges of a 2D scan from NumPy arrays; fix double free in GetRuntimeClass() (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.2 (2026-11-07)
------------------
* CObservationImage: read 4-parameter distortion from legacy files (`#1501 <https://github.com/MRPT/mrpt/issues/1501>`_)
* Math review: fixes and tests for transformations, probability distributions and their users (`#1492 <https://github.com/MRPT/mrpt/issues/1492>`_)
* Fix builds using the embedded assimp, octomap and GLFW (`#1488 <https://github.com/MRPT/mrpt/issues/1488>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------
* Python: stereo images, rotating and Velodyne scans as NumPy arrays, all NMEA GPS messages (`#1481 <https://github.com/MRPT/mrpt/issues/1481>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------
* Declare linked system libraries as package.xml <depend> to fix RHEL downstream link failures (`#1473 <https://github.com/MRPT/mrpt/issues/1473>`_)
* Fix decoding of Novatel logs without a dedicated parser; serialize generic frame headers as little-endian (`#1470 <https://github.com/MRPT/mrpt/issues/1470>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------
* Add CMetricMap::asPointsMapView() hook used by asPointsMap() (`#1468 <https://github.com/MRPT/mrpt/issues/1468>`_)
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
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------
* Fix Windows CI: close streams in python_obs test.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* fix: big-endian and armhf test failures (`#1431 <https://github.com/MRPT/mrpt/issues/1431>`_)
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* feat: improve API consistency and const-correctness across smart-pointer containers and points-map access.
* fix: resolve ROS warning cleanup issues and fix the correctness problems they exposed.
* feat: raise coverage in math, maps, obs, and slam with new serialization and regression tests.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* Merge pull request `#1395 <https://github.com/MRPT/mrpt/issues/1395>`_ from MRPT/test/coverage-2026-08-31
  test(slam): raise mrpt_slam coverage to 90% and fix the bugs it uncovered
* fix(slam): report stds_Q_no_odo's heading in degrees, as it is read
  Addresses review feedback on the new TOptions dumps: CRangeBearingKFSLAM2D
  loads the third component of stds_Q_no_odo in degrees, so the dump must not
  print it in radians. Also documents that TMetricMapInitializer::saveToConfigFile()
  only round-trips the generic map params, since there is no saving counterpart
  to loadFromConfigFile_map_specific().
* test(slam): raise mrpt_slam coverage to 90% and fix the bugs it uncovered
  Adds unit tests for the parts of mrpt_slam that had none, all driven by
  synthetic data (a simulated closed room for 2D scans, a small landmark map
  for range-bearing readings) so no dataset files are needed:
  * observations_overlap and CLandmarksMap, both previously at 0%
  * CIncrementalMapPartitioner beyond the dataset test: options I/O, the three
  similarity methods, node removal, origin changes, 3D scene, serialization
  * CMetricMapBuilderICP and its CMetricMapBuilder base
  * CMetricMapBuilderRBPF / CMultiMetricMapPDF, including range-only SLAM
  * CRangeBearingKFSLAM and CRangeBearingKFSLAM2D
  * CMonteCarloLocalization2D/3D over the four particle filter algorithms
  * TSetOfMetricMapInitializers config-file round trip (in mrpt_maps)
  mrpt_slam goes from 67.9%/45.4% to 90.2%/62.3% lines/branches; the repo-wide
  figure goes from 72.5%/53.2% to 73.6%/54.4%.
  Bugs found and fixed along the way:
  * observationsOverlap()'s CSensoryFrame overload ignored its relative-pose
  argument, so the observation-overlap similarity compared keyframes as if
  co-located.
  * CIncrementalMapPartitioner::addMapFrame() passed the same relative pose for
  both directions of its symmetrized similarity; the swapped evaluation needs
  the inverse. This moves one keyframe between partitions in the existing
  dataset test, whose expectations are updated.
  * removeSetOfNodes(..., changeCoordsRef=true) composed +p instead of -p,
  doubling the first node's coordinates instead of moving it to the origin.
  * Two options were loaded with a quoted name passed to
  MRPT_LOAD_HERE_CONFIG_VAR, which stringifies it again, so they could never
  be read from a config file.
  * CLandmarksMap was never registered for RTTI and could not be deserialized.
  * TSetOfMetricMapInitializers::saveToConfigFile() wrote a format that
  loadFromConfigFile() cannot read back.
  * CMultiMetricMapPDF::getLastPose() left its is_valid_pose output untouched
  on the success path.
  * CMetricMapBuilderICP::saveCurrentEstimationToImage() dereferenced a null
  gridmap pointer right after null-checking it.
  * The range-only branch of the RBPF optimal proposal never initialized
  firstEstimateRobotHeading when odometry was present, so it always tripped
  the assert guarding it; it also printed to std::cout per particle.
  Both KF-SLAM TOptions::dumpToTextStream() now report the noise parameters
  they load instead of silently omitting them.
* Contributors: Jose Luis Blanco-Claraco

3.1.3 (2026-08-12)
------------------
* fix: TOPCON doc sign convention, test state leak.
* fix(mrpt_obs): add missing explicit template instantiations for TPixelLabelInfo stream I/O.
* mrpt_obs: increase code coverage and fix bugs across multiple observation classes.
  Fix bugs in CSensoryFrame erase, Velodyne YAML loading, GNSS message types, 3D range scan loading, and 2D scan conversion.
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
* Fix rawlog-edit CLI unittest failure on Windows CI (`#1370 <https://github.com/MRPT/mrpt/issues/1370>`_)
* Contributors: Jose Luis Blanco-Claraco

3.0.2 (2026-06-11)
------------------

3.0.1 (2026-06-11)
------------------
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

