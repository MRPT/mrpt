^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_core
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* New Clock_pybind11.h: mrpt::Clock timestamps are UTC datetime objects in Python (None if invalid); UNIX seconds are also accepted, and out of range values raise ValueError (`#1544 <https://github.com/MRPT/mrpt/issues/1544>`_)
* CMake: remove the unused options MRPT_HAS_ASSERT and MRPT_HAS_STACKED_EXCEPTIONS (`#1548 <https://github.com/MRPT/mrpt/issues/1548>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------
* Fix a unit test failing on big-endian hosts
* Contributors: Jose Luis Blanco-Claraco

3.7.0 (2026-11-28)
------------------
* aligned_malloc() returns nullptr instead of wrapping around for huge sizes; aligned_allocator_cpp11 throws std::bad_alloc
* toNativeEndianness() takes its argument by value, fixing misaligned reads of packed fields
* Fix empty minor version number in the MRPT_getVersion() string
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------
* ASSERT\_*_ macros: keep operands that refer into a temporary alive during the check (`#1497 <https://github.com/MRPT/mrpt/issues/1497>`_)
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
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Clock test: check the best of the epoch sync samples
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* fix(core): add reverseBytesInPlace(long double&) for big-endian builds (`#1430 <https://github.com/MRPT/mrpt/issues/1430>`_)
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* fix: resolve ROS/GCC buildfarm warnings across the affected MRPT modules and fix the real correctness issues they exposed.
* fix: eliminate dangling iterator, hidden serialization overload, enum-safety, and timestamp-printing problems uncovered during the warning pass.
* fix: replace the Clock::time_point stream overload with a gtest PrintTo hook to avoid ambiguous overload resolution.
* fix: tighten enum underlying types and other warning-driven fixes for safer, more portable builds.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* fix(mrpt_core): fix precision loss in Clock::toDouble() (up to ~1 us) by doing the epoch shift in the integer domain instead of floating point.
* test(mrpt_core): add regression test for Clock::toDouble unsigned wraparound on pre-epoch timestamps (`#1386 <https://github.com/MRPT/mrpt/issues/1386>`_).
* Contributors: Jose Luis Blanco-Claraco

3.1.3 (2026-08-12)
------------------

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------

3.1.0 (2026-07-03)
------------------
* chore: ASSERT\_ macros better logging
* Contributors: Jose Luis Blanco-Claraco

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

