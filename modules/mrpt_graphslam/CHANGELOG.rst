^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_graphslam
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* Fix CEmptyGSO being mapped to CLevMarqGSO, and the options checker header, which did not compile (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* CRangeScanOps.h compiles when included on its own (`#1541 <https://github.com/MRPT/mrpt/issues/1541>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------
* New Python module mrpt.graphslam (pose-graph optimization), also in the pip wheel (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.2 (2026-11-07)
------------------
* Math review: fixes and tests for transformations, probability distributions and their users (`#1492 <https://github.com/MRPT/mrpt/issues/1492>`_)
* Contributors: Jose Luis Blanco-Claraco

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
* mrpt_graphslam: include what is used instead of relying on CNetworkOfPoses headers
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
* fix: resolve ROS/GCC buildfarm warnings across the affected MRPT modules and fix the real correctness issues they exposed.
* fix: remove dangling iterator, hidden serialization overload, enum-safety, and timestamp-printing problems uncovered during the warning pass.
* fix: replace the Clock::time_point stream overload with a gtest PrintTo hook to avoid ambiguous overload resolution.
* feat: improve graph-slam coverage under headless Xvfb and fix the real bugs uncovered by the new tests.
* fix: correct graph registration bugs, missing defaults, alignment issues, and GUI mouse/color regressions found during the coverage pass.
* Contributors: Jose Luis Blanco-Claraco
  Ctrl+C was missed if any other modifier was held.
  * CNodeRegistrationDecider_impl.h had `using namespace std;` at global scope
  in a public header.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* test(mrpt_graphslam): raise unit test coverage of TSlidingWindow and CEdgeCounter, previously untested (41%->72% lines) (`#1389 <https://github.com/MRPT/mrpt/issues/1389>`_).
* fix(mrpt_graphslam): TSlidingWindow::getMean()/getStdDev() gave NaN/wrong results on a partially-filled window; resizeWindow() left the std-dev cache stale.
* fix(mrpt_graphslam): CEdgeCounter::clearAllEdges() left m_unique_edges stale.
* Contributors: Jose Luis Blanco-Claraco

3.1.3 (2026-08-12)
------------------
* fix(mrpt_graphslam): match fully-qualified class names for constraint-type whitelist. Skip RGBD-TUM info parsing when rawlog is empty.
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

