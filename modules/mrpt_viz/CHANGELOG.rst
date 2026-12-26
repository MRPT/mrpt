^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_viz
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* New CIrradianceVolume: precomputed indirect light for static scenes, see TLightParameters (`#1551 <https://github.com/MRPT/mrpt/issues/1551>`_)
* COrbitCameraController: the camera roll only depends on the vertical motion of the mouse (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Detection of the texture alpha mode works with 16-bit images (`#1538 <https://github.com/MRPT/mrpt/issues/1538>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------
* Detail maps for textured triangles (CSetOfTexturedTriangles, CMesh, CTexturedPlane, CAssimpModel): tiled detail color and normal maps via assignDetailMap(), assignDetailNormalMap(), setDetailMapUVScale() and clearDetailMaps(); serialization version 7, older files are still read (`#1527 <https://github.com/MRPT/mrpt/issues/1527>`_)
* TAlphaMode::Auto: textures without transparent pixels now render as opaque objects; new effectiveAlphaMode() (`#1528 <https://github.com/MRPT/mrpt/issues/1528>`_)
* Contributors: Jose Luis Blanco-Claraco

3.7.0 (2026-11-28)
------------------
* CPointCloud: schema serialization v2 without a point count (v1 is still read), and restore colorFromDepth
* Schema (JSON) deserialization notifies changes, and CPointCloud locks its points
* Fix heap over-reads importing PLY files with truncated data lines or bad list sizes
* Docs: fix preview images of stock objects and CPlanarLaserScan
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------
* PLY export: fail cleanly if the output file cannot be created (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* Python bindings: complete CCamera API, line width, ellipsoid drawing mode (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.2 (2026-11-07)
------------------
* Fix builds using the embedded assimp, octomap and GLFW (`#1488 <https://github.com/MRPT/mrpt/issues/1488>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------
* New CCamera::PinholeForViewport() and clearPinholeModel(); Viewport::get3DRayForPixelCoord() uses the pinhole model (`#1485 <https://github.com/MRPT/mrpt/issues/1485>`_)
* Orbit camera model shared by rendering and picking (CCamera::ComputeOrbitEyeAndUp()), roll is applied (`#1484 <https://github.com/MRPT/mrpt/issues/1484>`_)
* COrbitCameraController: exponential zoom, validated zoom limits
* Fix exception computing the bounding box of scenes with empty line sets or polyhedrons (`#1483 <https://github.com/MRPT/mrpt/issues/1483>`_)
* CornerXYZSimple()/CornerXYSimple() made of lines again
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------
* Point clouds: optionally hide back-facing points (`#1476 <https://github.com/MRPT/mrpt/issues/1476>`_)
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
* viz: CAssimpModel drops degenerate triangles instead of drawing them as lines
* viz: Ctrl+left drag in COrbitCameraController looks around from a fixed eye
* viz: CLight, lights in the scene graph
* opengl: point/spot light shadows, light range, and emissive maps
* docs: fix nearly all Sphinx warnings
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* docs: Python API reference, examples gallery, llms.txt and MRPT 3.x updates
* Python: commit generated .pyi type stubs for all modules
* Render pipeline: fix scene sync and rendering bugs, add frustum culling
* Shadows: casters far towards the light are no longer clipped; honor the viewport shadow map size
* mrpt_viz: deprecate CAssimpModel::setSplitTrianglesRenderingBBox(), now a no-op
* Group Assimp textured meshes by alpha mode; validate deserialized alpha mode
* mrpt_viz, mrpt_opengl: alpha cutout for textures (TAlphaMode)
* mrpt_opengl: normal maps on mirrored UV mappings
* stock_objects::CornerXYZ(): fix arrow head proportions
* PLY import: sign-extend binary char items without a signed char alias
* mrpt_viz: fix get3DRayForPixelCoord() scale for orthogonal cameras
* Fix test failures on ARM and s390x Ubuntu PPA builds
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------
* viz, opengl: fix PLY import, bounding boxes, sky boxes, viewport modes and SSAO; add tests.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* fix: big-endian and armhf test failures (`#1431 <https://github.com/MRPT/mrpt/issues/1431>`_)
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* fix(viz): CAssimpModel: load line primitives (`#1425 <https://github.com/MRPT/mrpt/issues/1425>`_)
* perf(viz): bulk-load CPointCloudColoured from point maps (`#1423 <https://github.com/MRPT/mrpt/issues/1423>`_)
* fix(viz): use TPose3D::x as a field, not a method, in the new assignment test
* fix(viz): stale pose of containers updated by assignment
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* fix: restore 2D overlay rendering and keep scene-camera/CText labels aligned with the expected screen-space behavior.
* refactor: modernize const-correctness and API cleanup across visualization and related containers.
* fix: resolve ROS buildfarm warnings and the correctness issues they exposed across the visualization stack.
* test: expand legacy serialization and render-buffer coverage, fixing several stale-state and rendering regressions.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------
* test(mrpt_viz): add extensive unit test coverage for mrpt::viz classes.
  Fix bugs in CPolyhedron init, PLY importer, and CMesh3D triangle face-normal computation.
* Contributors: Jose Luis Blanco-Claraco

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------

3.1.0 (2026-07-03)
------------------
* chore: clean warnings
* Contributors: Jose Luis Blanco-Claraco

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

