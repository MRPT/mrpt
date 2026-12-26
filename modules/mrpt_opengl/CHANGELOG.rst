^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_opengl
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* CFBORender: high dynamic range images with exposure, white balance, glow and tone curve (setHDR(), render_RGB_linear()); off by default (`#1549 <https://github.com/MRPT/mrpt/issues/1549>`_)
* CFBORender: antialiasing (`#1550 <https://github.com/MRPT/mrpt/issues/1550>`_)
* Precomputed indirect light in static scenes (CIrradianceVolume); off by default (`#1551 <https://github.com/MRPT/mrpt/issues/1551>`_)
* CFBORender: fix upside down overlays, garbage images right after creating a context in a new thread, and interference with other renderers (`#1549 <https://github.com/MRPT/mrpt/issues/1549>`_, `#1550 <https://github.com/MRPT/mrpt/issues/1550>`_, `#1557 <https://github.com/MRPT/mrpt/issues/1557>`_)
* Fix SSAO after the first frame and in viewports out of the origin (`#1549 <https://github.com/MRPT/mrpt/issues/1549>`_)
* Cascaded shadows also work if the first light is not the directional one (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Textures accept 16-bit images (`#1538 <https://github.com/MRPT/mrpt/issues/1538>`_)
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------
* No line smoothing in the shadow map passes (`#1531 <https://github.com/MRPT/mrpt/issues/1531>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.0 (2026-12-01)
------------------
* Render detail color and normal maps of textured triangles (`#1527 <https://github.com/MRPT/mrpt/issues/1527>`_)
* Draw textures detected as opaque in the opaque layer (instanced, no wrong ordering against translucent objects), and upload textures once per update (`#1528 <https://github.com/MRPT/mrpt/issues/1528>`_)
* Fix mirrored normal-map relief on triangles wound against their vertex normals and on objects with mirrored model matrices (`#1529 <https://github.com/MRPT/mrpt/issues/1529>`_)
* Contributors: Jose Luis Blanco-Claraco

3.7.0 (2026-11-28)
------------------

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------

3.6.1 (2026-11-01)
------------------
* Render lines wider than 1 pixel again, with a new WIREFRAME_THICK shader
* Pinhole cameras work with any viewport size; orthogonal views no longer clip objects above the eye (`#1485 <https://github.com/MRPT/mrpt/issues/1485>`_)
* Orbit camera roll is now applied; exponential zoom (`#1484 <https://github.com/MRPT/mrpt/issues/1484>`_)
* Lighting of orthogonal cameras uses the constant view direction
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------
* Point clouds: optionally hide back-facing points (`#1476 <https://github.com/MRPT/mrpt/issues/1476>`_)
* OpenGL: trilinear and anisotropic filtering for mipmapped textures (`#1469 <https://github.com/MRPT/mrpt/issues/1469>`_)
* Contributors: Jose Luis Blanco-Claraco

3.5.3 (2026-10-16)
------------------

3.5.2 (2026-10-11)
------------------
* opengl: share GPU buffers of repeated objects and draw them instanced
  (`#1466 <https://github.com/MRPT/mrpt/issues/1466>`_)
* CFBORender: GPU lens distortion and pixel noise for RGB images
  (`#1465 <https://github.com/MRPT/mrpt/issues/1465>`_)
* CFBORender: read back RGB images with 1-byte row alignment
  (`#1463 <https://github.com/MRPT/mrpt/issues/1463>`_)
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco

3.5.1 (2026-10-09)
------------------

3.5.0 (2026-10-07)
------------------
* viz: CLight, lights in the scene graph
* opengl: point/spot light shadows, light range, and emissive maps
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* Render pipeline: fix scene sync and rendering bugs, add frustum culling
* Shadows: casters far towards the light are no longer clipped; honor the viewport shadow map size
* Group Assimp textured meshes by alpha mode; validate deserialized alpha mode
* mrpt_viz, mrpt_opengl: alpha cutout for textures (TAlphaMode)
* mrpt_opengl: keep vertex colors on textured triangles with shadows
* mrpt_opengl: always restore the previous cull face mode
* mrpt_opengl: culled faces still cast shadows
* mrpt_opengl: normal maps on mirrored UV mappings
* mrpt_opengl: fix normal maps on lit textured triangles
* mrpt_opengl: bound the loops that clear pending GL errors
* Fix test failures on ARM and s390x Ubuntu PPA builds
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------
* viz, opengl: fix PLY import, bounding boxes, sky boxes, viewport modes and SSAO; add tests.
* mrpt_opengl: reference count textures shared by several users (#1433).
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* fix(viz): stale pose of containers updated by assignment
* changelogs
* mrpt_opengl: use renamed libgles-dev rosdep key
* mrpt_opengl: depend on new opengl-es rosdep key
* Contributors: Jose Luis Blanco-Claraco


3.2.0 (2026-09-16)
------------------
* fix: restore 2D overlay rendering for scene cameras and text labels.
* refactor: tighten pointer const-correctness and API consistency across the render stack.
* fix: restore missing render buffers and fix rendering regressions uncovered by the new tests.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------
* test(mrpt_viz): add extensive unit test coverage for mrpt::viz classes.
  Fix bugs in CPolyhedron init, PLY importer, and CMesh3D triangle face-normal computation.
* test(mrpt_viz, mrpt_opengl): add framebuffer regression tests for all drawing primitives.
* Contributors: Jose Luis Blanco-Claraco

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------

3.1.0 (2026-07-03)
------------------

3.0.4 (2026-06-17)
------------------
* fix: conservative use depend to ensure opengl binary libs are added downstream of mrpt_opengl
* Merge pull request `#1371 <https://github.com/MRPT/mrpt/issues/1371>`_ from wentasah/export-opengl
  mrpt_opengl: Add opengl build_depend back
* mrpt_opengl: Add opengl build_depend back
  In a recent commit, build_depend was replaced with
  build_export_depend. But it seems that both build_depend and
  build_export_depend need to be specified. Without build_depend, ROS
  build farm complains about OpenGL not being available:
  Could NOT find OpenGL (missing: OPENGL_opengl_LIBRARY OPENGL_glx_LIBRARY OPENGL_INCLUDE_DIR)
* Contributors: Jose Luis Blanco-Claraco, Michal Sojka

3.0.3 (2026-06-15)
------------------
* Merge pull request `#1368 <https://github.com/MRPT/mrpt/issues/1368>`_ from wentasah/export-opengl
  mrpt_opengl: Export opengl dependency
* Contributors: Jose Luis Blanco-Claraco, Michal Sojka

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

