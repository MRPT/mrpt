^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_apps_cli
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* gps2rawlog: parse the whole input file, and check the output before opening the input
* simul-beacons: load max_z, report errors, and write (action, observations) pairs in the right order
* simul-gridmap: honor --span and the noisy odometry, and write one (action, observations) pair per pose
* mrpt-ini2yaml, mrpt-yaml2ini: handle --help, single-key sections and trailing whitespace
* rawlog-grabber: exit after --help/--version, and rawlog_GZ_compress_level=0 really disables compression
* ros-map-yaml2mrpt: write the output file (it was opened for reading)
* observations2map: do not wait for a key on errors
* image2gridmap, carmen2rawlog, carmen2simplemap: fix help texts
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
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* feat: API cleanup pass for archive handling, const-correctness, and points-map accessors before the next minor bump.
* feat(mrpt_obs,mrpt_viz,mrpt_maps): enforce deep const-correctness in smart-pointer containers and return ConstPtr from const iteration paths.
* feat: add const-aware accessors and update container APIs to avoid exposing mutable pointees through const containers.
* feat: keep renderer and overlap helpers const-safe, and document the migration notes in the MRPT 3 porting guide.
* Merge branch 'develop' into fix/stereo-rectify-map-axis-swap
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* fix(mrpt_apps_cli): add missing <iostream> include in carmen2rawlog, gps2rawlog and carmen2simplemap, fixing the MSVC build.
* Contributors: Jose Luis Blanco-Claraco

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

