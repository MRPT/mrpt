^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_serialization
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* CArchive::ReadObject() no longer reports read errors as the end of the file (`#1544 <https://github.com/MRPT/mrpt/issues/1544>`_)
* zmq_serialization.h: ported to the MRPT 3.x API (`#1541 <https://github.com/MRPT/mrpt/issues/1541>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* JSON schema archives on top of mrpt::containers::yaml: jsoncpp is no longer needed and JSON is always available (`#1511 <https://github.com/MRPT/mrpt/issues/1511>`_)
* CSchemeArchiveBase: new size() and resize() for lists (ABI change) (`#1518 <https://github.com/MRPT/mrpt/issues/1518>`_)
* Fix CSchemeArchiveBase move constructor, which left the implementation pointing to the moved-from object (`#1511 <https://github.com/MRPT/mrpt/issues/1511>`_)
* Schema archives: non-finite doubles round-trip as NaN/Infinity, and out-of-range indices are rejected
* CArchive: read any non-zero byte as a valid bool true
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
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* refactor: improve archive API ergonomics and finalize the 3.x API cleanup pass for serialization and container access.
* fix: resolve buildfarm warning issues and the correctness bugs they exposed across the shared serialization stack.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------
* test(mrpt_serialization): add a unit test suite (module had none) covering CArchive, CMessage, and STL/std::optional serialization (`#1390 <https://github.com/MRPT/mrpt/issues/1390>`_).
* fix(mrpt_serialization): CMessage::sendMessage()/receiveMessage() used mismatched byte order for the payload length (no message >= 256 bytes could be received) and misread an empty payload as a framing error; sendMessage() now also rejects payloads too large for the 16-bit length field instead of overflowing the frame buffer.
* fix(mrpt_serialization): operator<<(std::monostate) writes no version byte, but the reader only skipped it for "nullptr", so an empty std::variant failed to deserialize.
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

