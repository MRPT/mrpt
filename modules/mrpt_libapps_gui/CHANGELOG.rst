^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_libapps_gui
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* pf-localization: fix a crash with 3DSceneFrequency=0 (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* icp-slam(-live): show the 3D view, honor CAMERA_3DSCENE_FOLLOWS_ROBOT and SAVE_RAWLOG, keep the sensor thread alive
* kf-slam, pf-localization, simul-landmarks: live 3D views are shown again
* SLAM apps: handle --help/-h and wrong arguments without throwing or waiting for a key
* Remove stale duplicated and empty headers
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

3.6.0 (2026-10-28)
------------------
* Declare linked system libraries as package.xml <depend> to fix RHEL downstream link failures (`#1473 <https://github.com/MRPT/mrpt/issues/1473>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------

3.5.0 (2026-10-07)
------------------

3.4.0 (2026-10-04)
------------------
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* fix formatting
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* feat: complete API cleanups for const-correctness, archive behavior, and point-map accessors.
* fix: strengthen deep const semantics in smart-pointer containers and related map/view APIs.
* fix: replace the brittle points-map accessor with a safer generic conversion helper.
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
* Fix: add missing build deps on wxWidgets
* Contributors: Jose Luis Blanco-Claraco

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

