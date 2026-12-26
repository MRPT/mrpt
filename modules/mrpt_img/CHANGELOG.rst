^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_img
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* CImage::loadFromFile() keeps 16-bit PNG images as D16U; new CImage::toPixelDepth(); conversions, float outputs and saving support 16-bit images (`#1538 <https://github.com/MRPT/mrpt/issues/1538>`_)
* CMappedImage: fix reading of 16-bit images (`#1538 <https://github.com/MRPT/mrpt/issues/1538>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------
* remove_plumb_bob() iterates until converged (up to 100 iterations) instead of a fixed 5, for strong distortion near the image corners (`#1533 <https://github.com/MRPT/mrpt/issues/1533>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* Optional libjpeg-turbo path for faster JPEG decoding (`#1513 <https://github.com/MRPT/mrpt/issues/1513>`_)
* Fix MRPT_HAS_ASIAN_FONTS, so the 18x18ja font is actually built; fonts are uncompressed on first use, one at a time (`#1515 <https://github.com/MRPT/mrpt/issues/1515>`_)
* Serialize color images with alpha or 16-bit pixels without corrupting the stream
* Fix heap over-reads deserializing v0 and v1 image blobs
* Avoid misaligned float references when streaming a packed TColorf
* Contributors: Jose Luis Blanco-Claraco, Vishwa GW

3.6.4 (2026-11-20)
------------------
* Merge pull request `#1505 <https://github.com/MRPT/mrpt/issues/1505>`_ from MRPT/feat/turbo-colormap
  mrpt_img: add the Turbo colormap
* mrpt_img: Turbo colormap: Python stubs, Apache-2.0 notice of the polynomial fit, lightness note
* mrpt_img: Turbo colormap (cmTURBO, turbo2rgb())
  Google's Turbo colormap, as a degree-5 polynomial fit, available through
  mrpt::img::colormap() and in Python, and as a choice in the imgui apps
  point cloud coloring.
* Contributors: Jose Luis Blanco-Claraco

3.6.3 (2026-11-13)
------------------
* Python bindings: fix out-of-bounds write in the TCamera.dist setter (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Contributors: Jose Luis Blanco-Claraco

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
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* fix: big-endian and armhf test failures (`#1431 <https://github.com/MRPT/mrpt/issues/1431>`_)
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* feat(img): decode images from memory and demosaic Bayer data in CImage (`#1427 <https://github.com/MRPT/mrpt/issues/1427>`_)
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* fix: resolve ROS buildfarm warnings and the real code issues they exposed across the project.
* feat: reconnect SIMD paths and close image coverage gaps with new legacy-format and camera tests.
* fix: correct stereo rectification forward-axis bugs and preserve the expected image geometry.
* fix: clean up deprecated or misleading image behavior and maintain compatibility with legacy serialization paths.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* fix(mrpt_img): fix CImage grayscale deserialization of legacy rawlogs storing PixelDepth as 0 (`#1399 <https://github.com/MRPT/mrpt/issues/1399>`_).
* Contributors: Jose Luis Blanco-Claraco

3.1.3 (2026-08-12)
------------------
* fix(mrpt_img): add missing <algorithm> include for std::min/max initializer-list overloads.
* mrpt_img: increase code coverage and fix bugs.
  Add tests across CImage, drawing primitives, and camera classes. Fix bugs in CMappedImage interpolation, RGB-to-HSV conversion, undistort_points, FFT cross-correlation, KLT bounds, and JPEG stream saving.
* Contributors: Jose Luis Blanco-Claraco

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------

3.1.0 (2026-07-03)
------------------
* chore: remove undesired bin file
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

