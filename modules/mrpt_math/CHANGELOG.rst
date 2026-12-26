^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_math
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* KDTreeCapable: points with NaN or infinite coordinates are left out of the trees. Derived classes should no longer define kdtree_get_bbox() (`#1566 <https://github.com/MRPT/mrpt/issues/1566>`_)
* KDTreeCapable: each tree is built once instead of twice, so the first search takes about half the time (`#1563 <https://github.com/MRPT/mrpt/issues/1563>`_)
* KDTreeCapable: simultaneous first queries are safe if the tree of the other dimensionality (2D or 3D) was already built (ABI change) (`#1562 <https://github.com/MRPT/mrpt/issues/1562>`_)
* TPose2D: new unary minus operator (inverse pose); fixed-size integer matrices can be serialized (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* Matrix text (also used in schema archives), loadFromTextFile() and loadVector() are independent of the C locale
* ModelSearch::ransacSingleModel() returns false when no model had any inlier
* distance(TLine2D, TLine2D): the parallelism test no longer depends on the scale of the coefficients
* TOrientedBox: new set() for pose and size with a single cache reset
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------
* Python wheel: nanogui 3D windows from Python, complete C++ SDK, NumPy arrays as MRPT matrices (`#1496 <https://github.com/MRPT/mrpt/issues/1496>`_)
* inverse_LLt() throws for matrices that are not positive-definite; pseudo-inverse for quaternion information PDFs (`#1494 <https://github.com/MRPT/mrpt/issues/1494>`_)
* Math review: fixes and tests for transformations, probability distributions and their users (`#1492 <https://github.com/MRPT/mrpt/issues/1492>`_)
* Fix to_gtsam_se3_cov6() covariance conversion; add its exact inverse to_mrpt_se3_pdf() (`#1490 <https://github.com/MRPT/mrpt/issues/1490>`_)
* Text matrix and TUM loaders: indented comments, blank lines, non-finite rows (`#1486 <https://github.com/MRPT/mrpt/issues/1486>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------

3.6.0 (2026-10-28)
------------------
* KDTreeCapable: do not lock to mark an already outdated index (`#1475 <https://github.com/MRPT/mrpt/issues/1475>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------
* Support Eigen 5.0 version and include dir detection (`#1467 <https://github.com/MRPT/mrpt/issues/1467>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------
* Fix wrong CQuaternion::jacobian_rodrigues_from_quat() (`#1460 <https://github.com/MRPT/mrpt/issues/1460>`_)
* Contributors: Jose Luis Blanco-Claraco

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
* fresnel: fix large-x results when long double has a tiny LDBL_EPSILON.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* fix: test crashes on arm64 and armhf (`#1428 <https://github.com/MRPT/mrpt/issues/1428>`_)
* fix(math): TPolygon2D::isConvex() sign flag must not be a plain char
* changelogs
* Merge pull request `#1417 <https://github.com/MRPT/mrpt/issues/1417>`_ from MRPT/fix/kdtree-capable-lock-order-and-optout
* mrpt_math, mrpt_maps: fix KDTreeCapable lock-order inversion, add index opt-out
* Contributors: Jose Luis Blanco-Claraco


3.2.0 (2026-09-16)
------------------
* fix: resolve ROS buildfarm warnings and fix the real correctness issues they revealed.
* feat: reconnect SIMD paths and remove dead math headers while expanding regression coverage.
* fix: correct geometry, serialization, and matrix edge cases uncovered by the new tests.
* feat: raise math/map/obs/slam test coverage with legacy-serialization and kNN regression checks.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------
* mrpt_math: depend on nanoflann_vendor instead of nanoflann
  The nanoflann rosdep key resolves to the distro's own libnanoflann-dev,
  so it can never select a newer vendored version. Switch to the new
  nanoflann_vendor ROS package name.
* Contributors: Jose Luis Blanco-Claraco

3.1.2 (2026-07-07)
------------------
* Fix ``nanoflann`` declared as a build-only dependency in ``package.xml``,
  which prevented it from being found by downstream packages' CMake
  configuration on ROS build farms.
* Increase unit test coverage.
* Contributors: Jose Luis Blanco-Claraco

3.1.1 (2026-07-04)
------------------
* math: add nanoflann as rosdep dependency (more up-to-date than system libnanoflann-dev)
* Contributors: Jose Luis Blanco-Claraco

3.1.0 (2026-07-03)
------------------
* Merge pull request `#1376 <https://github.com/MRPT/mrpt/issues/1376>`_ from MRPT/port/2x-fixes-jul2026
  Port 2.x fixes: COutputLogger thread-safety, octomap build flag
* Merge pull request `#1374 <https://github.com/MRPT/mrpt/issues/1374>`_ from MRPT/feat/kdtree-save-load-index
  feat(math): KDTreeCapable save/load of the KD-tree index (2D and 3D)
* Contributors: Jose Luis Blanco-Claraco

3.0.4 (2026-06-17)
------------------

3.0.3 (2026-06-15)
------------------
* Increase unit test coverage for mrpt_math, mrpt_io, mrpt_system (`#1365 <https://github.com/MRPT/mrpt/issues/1365>`_)
* Merge pull request `#1364 <https://github.com/MRPT/mrpt/issues/1364>`_ from MRPT/fix/rdev-test-failures-3.0.3
  Fix/rdev test failures 3.0.3
* fix: alignment crash
* Contributors: Jose Luis Blanco-Claraco

3.0.2 (2026-06-11)
------------------

3.0.1 (2026-06-11)
------------------
* Merge pull request `#1363 <https://github.com/MRPT/mrpt/issues/1363>`_ from MRPT/fix/dont-export-eigen3-dep
  refactor: limit visibility of eigen3 as build dep
* fix: KF math errors
* refactor: limit visibility of eigen3 as build dep
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

