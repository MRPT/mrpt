^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_graphs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* Python: importing the module also imports the MRPT Python modules it depends on (`#1544 <https://github.com/MRPT/mrpt/issues/1544>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------
* SpectralBisection() rejects graphs with fewer than two nodes instead of reading out of bounds
* Contributors: Jose Luis Blanco-Claraco

3.6.4 (2026-11-20)
------------------
* Merge pull request `#1506 <https://github.com/MRPT/mrpt/issues/1506>`_ from MRPT/feat/graphs-dijkstra-edge-weight
  mrpt_graphs Python: Dijkstra with custom edge costs, dijkstra_tree(); link the Python notebooks in the docs
* CDijkstra: fix build on macOS, where TNodeID and the neighbor IDs differ in type
* CDijkstra: with custom edge costs, use the cheapest of several edges between two nodes
  Only the first edge stored as u->i was costed, ignoring a cheaper reverse
  (i->u) or parallel edge. Python docs: e.mean.norm() for Gaussian edges, and
  notebook local-run instructions.
* mrpt_graphs Python: custom edge costs in Dijkstra, and dijkstra_tree()
  dijkstra_path() and getNodeDistances() accept an optional
  edge_weight(from_id, to_id, edge) -> float function (default: one per edge),
  e.g. edge.norm() for metric distances. The new dijkstra_tree() returns the
  shortest-path spanning tree as {node: parent}.
* Contributors: Jose Luis Blanco-Claraco

3.6.3 (2026-11-13)
------------------
* NotConnectedGraph: what() now overrides std::exception::what() (`#1503 <https://github.com/MRPT/mrpt/issues/1503>`_)
* Python bindings: read back edges, pose graphs with Gaussian edges (`#1502 <https://github.com/MRPT/mrpt/issues/1502>`_)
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
* Python bindings: docstrings for all members, regenerated .pyi stubs
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* Python: commit generated .pyi type stubs for all modules
* mrpt_graphs: do not require Eigen in CNetworkOfPoses public headers
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* fix formatting
* fix: qualify mrpt::format() calls to avoid ambiguity with std::format
* Python bindings: datasets, maps, localization, sensors (+ fixes) (`#1429 <https://github.com/MRPT/mrpt/issues/1429>`_)
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* fix: resolve ROS/GCC buildfarm warnings across the affected MRPT modules and fix the real correctness issues they exposed.
* fix: remove dangling iterator, hidden serialization overload, and enum-safety problems uncovered by the warning cleanup.
* fix: replace the Clock::time_point stream overload with a gtest PrintTo hook to avoid ambiguous overload resolution.
* fix: tighten enum underlying types and other warning-driven fixes for safer, more portable builds.
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------

3.1.2 (2026-07-07)
------------------
* Fix undefined behavior in ``connectGraphPartitions()``'s overlap check
  (dereferenced a past-the-end iterator), which could cause spurious
  assertion failures on some C++ standard library implementations.
* Fix ``CDijkstra`` not throwing ``NotConnectedGraph`` for disconnected
  graphs.
* Fix an off-by-one bug in ``CNetworkOfPoses::extractSubGraph()`` that
  excluded the highest node ID in the range.
* Increase unit test coverage.
* Contributors: Jose Luis Blanco-Claraco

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

