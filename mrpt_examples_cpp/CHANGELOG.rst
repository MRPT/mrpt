^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_examples_cpp
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* Fix opengl_custom_shaders_demo, gui_fbo_render_example and rgbd_dataset2rawlog (`#1547 <https://github.com/MRPT/mrpt/issues/1547>`_, `#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------
* opengl_normal_maps example: terrain with detail maps (D key), fix texture download URLs and failed-download handling (`#1527 <https://github.com/MRPT/mrpt/issues/1527>`_)
* Contributors: Jose Luis Blanco-Claraco

3.7.0 (2026-11-28)
------------------
* Examples use JSON schema archives without jsoncpp (`#1511 <https://github.com/MRPT/mrpt/issues/1511>`_)
* Fix GCC warning in core_exceptions_example
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------

3.6.1 (2026-11-01)
------------------
* Fix ambiguous format() call vs std::format in examples
* Contributors: Jose Luis Blanco-Claraco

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
* opengl: point/spot light shadows, light range, and emissive maps
* docs: fix nearly all Sphinx warnings
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* docs: Python API reference, examples gallery, llms.txt and MRPT 3.x updates
* C++ examples: fix default dataset of obs_motion_model_demo
* mrpt_examples_cpp: one-line summary in each example README
* docs: add example screenshots and shrink existing ones
* opengl_normal_maps example: show both walls side by side
* docs: fix building docs for MRPT 3.x
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* mrpt_imgui_vendor: new package with a single vendored Dear ImGui copy
* changelogs
* Merge pull request `#1418 <https://github.com/MRPT/mrpt/issues/1418>`_ from MRPT/feat/imgui-vendor-package
* mrpt_imgui_vendor: require GLFW, and provide it on Windows via vcpkg
* mrpt_imgui_vendor: new package with a single vendored Dear ImGui copy
* Contributors: Jose Luis Blanco-Claraco


3.2.0 (2026-09-16)
------------------
* refactor: modernize the PTG/reactive API and align navigation code with the broader 3.x cleanup.
* fix: correct TP-Space logic and regression issues in path clearance, speed handling, and obstacle distance calculations.
* docs: add the headless TP-Space example and refresh the PTG documentation around the current API.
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
* Merge pull request `#1363 <https://github.com/MRPT/mrpt/issues/1363>`_ from MRPT/fix/dont-export-eigen3-dep
  refactor: limit visibility of eigen3 as build dep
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
* refactor: limit visibility of eigen3 as build dep
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

