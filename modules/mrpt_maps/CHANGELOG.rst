^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_maps
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* COccupancyGridMap2D, COccupancyGridMap3D: nearest-neighbor searches return the actual closest cells, including those right above or below the query point, without repetitions, and never more than ``maxPoints``

3.9.0 (2026-12-26)
------------------
* CPointsMap::insertAnotherMap() is much faster (copies whole runs of points), and CGenericPointsMap fields keep the capacity of the coordinates (`#1559 <https://github.com/MRPT/mrpt/issues/1559>`_, `#1560 <https://github.com/MRPT/mrpt/issues/1560>`_, `#1564 <https://github.com/MRPT/mrpt/issues/1564>`_)
* CPointsMap::boundingBox() can be called from several threads at once, and the box of an empty map is not cached (ABI change) (`#1561 <https://github.com/MRPT/mrpt/issues/1561>`_, `#1565 <https://github.com/MRPT/mrpt/issues/1565>`_)
* Point maps: points with NaN or infinite coordinates are left out of the k-d trees, so searches never return them (`#1565 <https://github.com/MRPT/mrpt/issues/1565>`_, `#1566 <https://github.com/MRPT/mrpt/issues/1566>`_)
* CPointCloudFilterByDistance: former clouds without valid points are accepted (`#1566 <https://github.com/MRPT/mrpt/issues/1566>`_)
* CVoxelMap, CVoxelMapRGB: safe to read from several threads; fix updates lost after a query, a crash after clear(), and an outdated point cloud after removing far voxels (ABI change) (`#1562 <https://github.com/MRPT/mrpt/issues/1562>`_, `#1564 <https://github.com/MRPT/mrpt/issues/1564>`_)
* COccupancyGridMap3D: maxDistanceInsertion (default: 15 m), maxValidRange and endIsOccupied are now honored, more options are read from config files; new serialization version, which older MRPT versions cannot read (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* COccupancyGridMap2D: fix insertion of sonar readings and the likelihood cache after updateCell(); observations that cannot be used have a neutral likelihood (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* CGenericPointsMap: fix the size of fields after inserting observations, and the colors in PLY files (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* CVoxelMap, CVoxelMapRGB: fix missing colors and ray tracing for 3D scans (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Fix CPointsMap::loadPCDFile(), which loaded nothing, and build errors of the PCL adapters (`#1541 <https://github.com/MRPT/mrpt/issues/1541>`_, `#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Fix build error with clang >= 21 in the embedded Bonxai header
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------
* Grid maps: reject streams whose cell count disagrees with the dimensions (`#1534 <https://github.com/MRPT/mrpt/issues/1534>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* COccupancyGridMap2D: continuous likelihood field, bilinearly interpolated between cells (`#1524 <https://github.com/MRPT/mrpt/issues/1524>`_)
* COccupancyGridMap2D: setCell() and setRawCell() invalidate the likelihood cache (`#1524 <https://github.com/MRPT/mrpt/issues/1524>`_)
* COccupancyGridMap2D: loadFromBitmap() applies the resolution and origin also when the cell count matches
* COccupancyGridMap2D: grow to contain the sensor when inserting rays from outside the grid, and fix a subSample() heap over-read
* CMultiMetricMap likelihood skips layers without a likelihood model (height, gas, wifi grids) instead of throwing
* CPointsMap::boundingBox(): fix the maximum of clouds with all coordinates negative
* CObservationPointCloud::getDescriptionAsText(): fix heap over-read for fields with only NaN values
* CObservation3DRangeScan: color points through the intensity lens distortion, also from intensity images of another size (`#1512 <https://github.com/MRPT/mrpt/issues/1512>`_)
* Docs: CPointsMap likelihood sigma_dist versus a per-point variance (`#1523 <https://github.com/MRPT/mrpt/issues/1523>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------
* recolorize3Dpc: precise outlier percentiles with far outliers; honor pinned colormap limits (`#1509 <https://github.com/MRPT/mrpt/issues/1509>`_)
  - The histogram that finds the outlier percentiles spans the raw data range,
  so a few far points made its bins wider than the rest of the data: both
  limits could fall in the same bin and the cloud got a single color. The
  search is now repeated within the bins where the limits fell, and the upper
  limit is the upper edge of its bin.
  - colorMapMinCoord / colorMapMaxCoord were documented but ignored (they only
  disabled the outlier rejection). They now set the colormap limits, and
  pinning one of them keeps the outlier rejection for the other.
* Contributors: Jose Luis Blanco-Claraco

3.6.3 (2026-11-13)
------------------
* COccupancyGridMap2D: fix ray angles when inserting 2D scans (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* COctoMap and CColouredOctoMap: use the observation sensorPose for 3D point clouds (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* CPointsMap: draw per-point colors in getVisualizationInto() (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* CPointsMap: consistent compression when saving and loading KITTI Velodyne files (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* Python bindings: KD-tree queries, map options, occupied voxels, scan simulator, point fields as NumPy, PLY and KITTI files (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Python bindings: fix double free in GetRuntimeClass() of maps (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.2 (2026-11-07)
------------------
* Math review: fixes and tests for transformations, probability distributions and their users (`#1492 <https://github.com/MRPT/mrpt/issues/1492>`_)
* Fix builds using the embedded assimp, octomap and GLFW (`#1488 <https://github.com/MRPT/mrpt/issues/1488>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------
* obs_to_viz(): clouds without RGB fields are no longer drawn black; rotating scans colored by height
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------
* Point clouds: optionally hide back-facing points (`#1476 <https://github.com/MRPT/mrpt/issues/1476>`_)
* KDTreeCapable: do not lock to mark an already outdated index (`#1475 <https://github.com/MRPT/mrpt/issues/1475>`_)
* Faster and smaller point map serialization with optional Cloudini (`#1474 <https://github.com/MRPT/mrpt/issues/1474>`_)
* Declare linked system libraries as package.xml <depend> to fix RHEL downstream link failures (`#1473 <https://github.com/MRPT/mrpt/issues/1473>`_)
* CVoxelMap: fix the strength of misses (prob_miss convention) and saturate at clamp_min/clamp_max (`#1472 <https://github.com/MRPT/mrpt/issues/1472>`_)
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
* COccupancyGridMap3D: fix voxel colors in getAsOctoMapVoxels()
* mrpt_maps, mrpt_slam: define CMetricMap-derived constructors out-of-line
* COccupancyGridMap2D: exact ray tracing in laserScanSimulator() and sonarSimulator()
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------
* Increase test coverage and fix the bugs found (CGenericPointsMap field API tests).
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* fix formatting
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* test(maps): run the KD-tree index save/load tests (`#1424 <https://github.com/MRPT/mrpt/issues/1424>`_)
* perf(viz): bulk-load CPointCloudColoured from point maps (`#1423 <https://github.com/MRPT/mrpt/issues/1423>`_)
* fix(mrpt_maps): apply growth factor in CPointsMap reserve()/resize()
* changelogs
* Merge pull request `#1417 <https://github.com/MRPT/mrpt/issues/1417>`_ from MRPT/fix/kdtree-capable-lock-order-and-optout
* mrpt_math, mrpt_maps: fix KDTreeCapable lock-order inversion, add index opt-out
* Contributors: Jose Luis Blanco-Claraco


3.2.0 (2026-09-16)
------------------
* feat: complete API cleanups for const-correctness, archive behavior, and point-map accessors.
* fix: resolve ROS buildfarm warnings and the real correctness issues they exposed.
* feat: expand coverage in map and geometry code with targeted regression tests and legacy serialization checks.
* fix: correct PLY export/import, point-map behavior, and numerical edge cases uncovered by the coverage pass.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* Merge pull request `#1402 <https://github.com/MRPT/mrpt/issues/1402>`_ from MRPT/fix/restore-cpointsmapxyzirt-serialization-compat
  Restore CPointsMapXYZIRT as a deserialization-only compat shim
* tests: cover the CPointsMapXYZIRT deserialization compat stub
  Also silence the expected deprecation warning at the class registration
  site.
* Restore CPointsMapXYZIRT as a deserialization-only compat shim
  Removing the class from the RTTI registry (during the mrpt_maps module
  port) broke loading of any pre-existing .simplemap/.rawlog file that
  has a CPointsMapXYZIRT point layer: CArchive::ReadObject() throws
  "Stored object has class 'mrpt::maps::CPointsMapXYZIRT' which is not
  registered!" for any such file, since the class name is still what was
  written to disk regardless of the deprecation.
  This class carries no functionality beyond decoding the old binary
  layout (X,Y,Z + optional intensity/ring/time buffers, unchanged from
  the original implementation) into a CGenericPointsMap, so anything
  downstream that reads points via the generic field interface keeps
  working transparently. New code should use CGenericPointsMap directly;
  this class is not meant to be constructed for anything but loading old
  data.
  Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_015w31kEa1kRfKA3rcqDRXyZ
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
* test(mrpt_maps): raise unit test coverage for occupancy grids and fix minor bugs.
* fix(mrpt_maps): make CPointsMap/CGenericPointsMap tests build on MSVC.
* test(mrpt_maps): extend coverage to octomap, voxelmap, occ3d, and multimap.
* test(mrpt_maps): raise unit-test coverage for random field grids, gas grids, and fix Voronoi clearance pointer issues.
* fix: COccupancyGridMap2D::TLikelihoodOptions::dumpToTextStream bug.
* Contributors: Jose Luis Blanco-Claraco

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------
* test(mrpt_maps): skip kdtree save/load-index tests on old nanoflann
  These tests require nanoflann >= v1.5.0's index save/load API; on
  older versions they threw and failed the suite instead of skipping.
* Contributors: Jose Luis Blanco-Claraco

3.1.0 (2026-07-03)
------------------
* Merge pull request `#1377 <https://github.com/MRPT/mrpt/issues/1377>`_ from MRPT/feat/options-capable-in-config
  feat(mrpt_config): add OptionsCapable mixin, implement in map classes
* feat(mrpt_config): add OptionsCapable mixin, implement in map classes
  Backports mola::OptionsCapable (MOLAorg/mola) into mrpt_config, next to
  CLoadableOptions: a virtual interface exposing a class' CLoadableOptions
  members generically by name, plus a safe creation-options setter. This lets
  generic tooling (de)serialize a map's insertion/likelihood/render options
  without knowing the concrete class.
  Implement it in every mrpt_maps class that holds CLoadableOptions-derived
  members: COccupancyGridMap2D, COccupancyGridMap3D, CPointsMap,
  CHeightGridMap2D, CHeightGridMap2D_MRF, CWirelessPowerGridMap2D,
  CGasConcentrationGridMap2D, CRandomFieldGridMap3D, CReflectivityGridMap2D,
  CBeaconMap, COctoMapBase and CVoxelMapOccupancyBase.
* Merge pull request `#1376 <https://github.com/MRPT/mrpt/issues/1376>`_ from MRPT/port/2x-fixes-jul2026
  Port 2.x fixes: COutputLogger thread-safety, octomap build flag
* Merge pull request `#1374 <https://github.com/MRPT/mrpt/issues/1374>`_ from MRPT/feat/kdtree-save-load-index
  feat(math): KDTreeCapable save/load of the KD-tree index (2D and 3D)
* Contributors: Jose Luis Blanco-Claraco

3.0.4 (2026-06-17)
------------------

3.0.3 (2026-06-15)
------------------
* Fix rawlog-edit CLI unittest failure on Windows CI (`#1370 <https://github.com/MRPT/mrpt/issues/1370>`_)
* Update nanoflann to 1.10.1 and add KD-tree query tests for CPointsMap
* Merge pull request `#1366 <https://github.com/MRPT/mrpt/issues/1366>`_ from MRPT/feature/occgrid2d-test-coverage-completion
  test(mrpt_maps): complete COccupancyGridMap2D unit test coverage
* test(mrpt_maps): add COccupancyGridMap2D coverage for subSample, simulate, likelihood, matching
  Adds a subSampleHalvesResolution unit test and three new test files covering
  laser/sonar scan simulation, all TLikelihoodMethod likelihood computations,
  and determineMatching2D.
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

