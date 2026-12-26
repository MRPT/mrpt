^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_containers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------

3.8.1 (2026-12-11)
------------------
* CDynamicGrid3D: reject streams whose cell count disagrees with the dimensions; fix an off-by-one bound in cell index checks (`#1534 <https://github.com/MRPT/mrpt/issues/1534>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* yaml: new printAsJSON(), used by JSON schema archives instead of jsoncpp; quoted and block scalars are parsed as strings (`#1511 <https://github.com/MRPT/mrpt/issues/1511>`_)
* yaml: YAML/JSON numbers are independent of the C locale and the stream state
* yaml: resolve aliases instead of dropping them, and quote strings that would read back as a different structure
* yaml: map keys like 1, on or ~ are parsed as strings, so lookups no longer throw
* yaml as<T>() for integers throws on out-of-range values and on trailing garbage like "12abc", and no longer wraps values below the int64 range
* bimap::insert() rejects a key and a value from different pairs
* circular_buffer::push_ref() no longer empties a full buffer
* Fix ts_hash_map iterator copies losing their parent map, and swapped pre/post increment of small-size vector iterators
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------
* yaml: throw on YAML/JSON parse errors, without printing to stderr (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* Python bindings: YAML syntax errors raise ValueError with their line and column (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.2 (2026-11-07)
------------------
* yaml::printAsYAML(): emit empty sequences and maps as [] and {} (`#1499 <https://github.com/MRPT/mrpt/issues/1499>`_)
* Contributors: Jose Luis Blanco-Claraco

3.6.1 (2026-11-01)
------------------

3.6.0 (2026-10-28)
------------------

3.5.3 (2026-10-16)
------------------

3.5.2 (2026-10-11)
------------------
* yaml: emit a key's right comment after the value, not before its ':'
  (`#1462 <https://github.com/MRPT/mrpt/issues/1462>`_)
* Contributors: Jose Luis Blanco-Claraco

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
* Fix ROS build farm builds on Fedora and RHEL: drop build deps without a rosdep rule.
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-26)
------------------
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* fix: test crashes on arm64 and armhf (`#1428 <https://github.com/MRPT/mrpt/issues/1428>`_)
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* feat: API cleanup pass for archive handling, const-correctness, and points-map accessors before the next minor bump.
* feat(mrpt_obs,mrpt_viz,mrpt_maps): enforce deep const-correctness in smart-pointer containers and return ConstPtr from const iteration paths.
* fix: resolve ROS/GCC buildfarm warnings across the affected packages and fix the real correctness issues they exposed.
* fix: replace the Clock::time_point stream overload with a gtest PrintTo hook to avoid ambiguous overload resolution.
* fix: tighten enum underlying types and other warning-driven fixes for safer, more portable builds.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* fix(mrpt_containers): yaml double round-trip precision loss, %.16g -> %.17g (`#1396 <https://github.com/MRPT/mrpt/issues/1396>`_).
* fix(mrpt_containers): yaml_ref/yaml_cref: add missing asSequenceRange() and yaml_cref::getOrDefault() (`#1397 <https://github.com/MRPT/mrpt/issues/1397>`_, `#1398 <https://github.com/MRPT/mrpt/issues/1398>`_).
* fix(mrpt_containers): yaml: fix a TOP comment corrupting the document on serialize+reparse (`#1400 <https://github.com/MRPT/mrpt/issues/1400>`_).
* fix(mrpt_containers): yaml: keep an unquoted leading-zero digit run (e.g. "00") as a string instead of parsing it as a number (`#1401 <https://github.com/MRPT/mrpt/issues/1401>`_).
* Contributors: Jose Luis Blanco-Claraco

3.1.3 (2026-08-12)
------------------
* test(mrpt_maps): raise unit test coverage for occupancy grids and maps. Fix out-of-bounds reads in CDynamicGrid3D and invert check in computeObservationLikelihood_ConsensusOWA().
* fix(mrpt_containers): guard ts_hash_map self-assignment; extend tests.
* perf(mrpt_system): minimize CTimeLogger enter()/leave() overhead.
* fix(mrpt_system): make CTimeLogger reporting thread-safe vs. concurrent logging.
* test(mrpt_containers): raise unit-test coverage for dynamic grids, circular buffers, ts_hash_map, and YAML.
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
* fix: restore lean libfyaml-core.h include; disable libfyaml tests
  Revert yaml.cpp back to including <libfyaml/libfyaml-core.h> (as in develop)
  instead of the monolithic <libfyaml.h>, which pulls in <stdatomic.h> and
  breaks the C++ build on macOS (<atomic> incompatible with <stdatomic.h>) and
  gcc. The submodule is back on the fork commit that ships libfyaml-core.h.
  Also pass -DBUILD_TESTING=OFF to the embedded libfyaml so it does not
  FetchContent the 'check' test framework (needs network; breaks isolated and
  Debian-package builds).
* submodule: revert libfyaml to fork commit with Windows/macOS fixes
  The previous bump to upstream 9a4d9b2 lost the fork's portability fixes
  (MSVC ssize_t / C++17 atomic fallback) and used cmake_minimum_required(3.0),
  breaking the Windows and macOS CI. Revert to 1ed7581, which builds on all
  platforms (matches develop).
* fix: allow libfyaml to configure with recent CMake (>=4.0)
  The bundled libfyaml uses cmake_minimum_required(VERSION 3.0), which is
  rejected by CMake >=4.0 (macOS/Windows CI runners). Pass
  CMAKE_POLICY_VERSION_MINIMUM=3.5 to its ExternalProject configure step.
* submodule: update libfyaml
* fix: KF math errors
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

