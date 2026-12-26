^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_apps_gui
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* RawLogViewer: 3D scans show their RGB colors; graph-slam viewer: fix keys that threw exceptions (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* ReactiveNavigationDemo: fix the config template, "Allow skip waypoints" and the preprogrammed sequences; ptg-configurator: fix the empty "VelCmds" tab and stale robot shapes (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* ro-localization: fix uninitialized bias state, and a crash with 3DSceneFrequency=0 (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* robot-map-gui: save configs in the section it loads, remove the unconnected graph-slam action and Update button
* simul-landmarks: show the 3D window, honor loadLandmarksFromFile and write the landmarks ground truth file again
* kf-slam, pf-localization: live 3D views are shown again
* mrpt-performance: document where --tables reads and writes, fail the icp-slam tests if their dataset is missing
* graph-slam: help no longer mentions unsupported .graphbin files
* SLAM apps: handle --help/-h and wrong arguments without throwing or waiting for a key
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------
* Merge pull request `#1505 <https://github.com/MRPT/mrpt/issues/1505>`_ from MRPT/feat/turbo-colormap
  mrpt_img: add the Turbo colormap
* mrpt_img: Turbo colormap (cmTURBO, turbo2rgb())
  Google's Turbo colormap, as a degree-5 polynomial fit, available through
  mrpt::img::colormap() and in Python, and as a choice in the imgui apps
  point cloud coloring.
* Contributors: Jose Luis Blanco-Claraco

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------

3.6.1 (2026-11-01)
------------------
* RawLogViewer: redesigned on Dear ImGui: dockable panels, timeline, per-sensor panels, background cancellable operations (`#1479 <https://github.com/MRPT/mrpt/issues/1479>`_)
* RawLogViewer: 3D view shows all sensors near the current time; robot drawn as an XYZ corner
* SceneViewer3D, navlog-viewer, 2d-slam-demo, holonomic-navigator-demo, GridmapNavSimul: ported to Dear ImGui (no wxWidgets/nanogui)
* New observation panel registry shared by the ImGui apps
* 2d-slam-demo: GUI-free simulator for batch runs without a display; ImPlot charts
* GridmapNavSimul: fixed simulation steps, joystick via GLFW, labeled odometry error model
* Thread safety, cancellation and clang-tidy fixes in the ImGui apps
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------

3.5.3 (2026-10-16)
------------------
* Support Eigen 5.0 version and include dir detection (`#1467 <https://github.com/MRPT/mrpt/issues/1467>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------

3.5.0 (2026-10-07)
------------------

3.4.0 (2026-10-04)
------------------
* wx dialogs: drop alignment flags combined with wxEXPAND
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* fix formatting
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* fix(system): locate mrpt_data in 3.x layouts; stop tests passing silently
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* feat: API cleanup pass for archives, const-correctness, and points-map accessors before the next minor bump.
* fix: address review feedback on the API cleanup by fixing archive forwarding, preserving const config access, and removing a duplicate porting-guide anchor.
* feat(mrpt_obs,mrpt_viz,mrpt_maps): enforce deep const-correctness in smart-pointer containers and return ConstPtr from const iteration paths.
* feat: modernize the PTG/reactive API with std::optional-based signatures and clearer configuration semantics.
* fix(mrpt_nav): correct seven TP-Space logic bugs, including clearance mode mismatches, distance normalization issues, zero-speed regressions, and the arc collision-distance NaN case.
* feat(mrpt_nav): improve PTG math accuracy and documentation, and add the headless nav_ptg_tpspace example.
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
* fix: clang-format include order in perf-graphslam.cpp
* fix: enable isolated/Debian-package builds of apps_gui
  Two issues surface when building packages in isolation (as the ROS build farm
  and .deb packaging do), where sibling modules are only available as installed
  packages, not as source:
  - mrpt-performance/perf-graphslam.cpp reached into another module's test
  sources via a relative path (../../../modules/mrpt_graphslam/tests/...).
  Vendor a local copy of the small test helper header instead.
  - mrpt_gui installs the public header nanogui/opengl.h which includes
  <GLFW/glfw3.h>, but only declared libglfw3-dev as a build dependency. Make it
  a public <depend> so downstream consumers get the GLFW headers.
* Merge pull request `#1363 <https://github.com/MRPT/mrpt/issues/1363>`_ from MRPT/fix/dont-export-eigen3-dep
  refactor: limit visibility of eigen3 as build dep
* fix: missing include
* fix: KF math errors
* fix: build errors from limiting Eigen3 visibility + KF Joseph form
  Fix CI build failures introduced by making Eigen3 a private build
  dependency:
  - 2d-slam-demo: drop unnecessary Eigen::aligned_allocator from
  m_historicData; a plain std::vector suffices and no longer needs
  Eigen headers transitively.
  - topography_gps_coords_example: this example genuinely uses MRPT
  matrix methods that require <Eigen/Dense> in the calling TU, so
  link Eigen3::Eigen explicitly instead of relying on transitive
  exposure.
  Also fix a correctness bug in the new dense Joseph-form covariance
  update: it added K*S*K^T (S = H*P*H^T + R), double-counting the
  H*P*H^T*K^T term already present in (I-K*H)*P*(I-K*H)^T. Use the
  measurement noise K*R*K^T instead, matching the algebraically
  correct sparse update path.
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

