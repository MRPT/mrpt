\defgroup mrpt_graphs_grp [mrpt-graphs]

Graph data structures (directed graphs, trees, graphs of pose constraints) and
graph algorithms (Dijkstra, A*, spectral partitioning).

[TOC]

# Library mrpt-graphs

This C++ library is part of MRPT and can be installed in Debian-based systems
with:

		sudo apt install libmrpt-graphs-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

All the classes are in the namespace mrpt::graphs. Nodes are identified by
numeric IDs of type mrpt::graphs::TNodeID.

## Generic graphs and search algorithms

- mrpt::graphs::CDirectedGraph: a directed graph stored as its list of edges
  (a `std::multimap` from pairs of node IDs to the edge data, so several edges
  may join the same pair of nodes). It can be exported to Graphviz with
  `saveAsDot()`.
- mrpt::graphs::CDirectedTree: a directed tree, with depth-first and
  breadth-first traversal (`visitDepthFirst()`, `visitBreadthFirst()`).
- mrpt::graphs::CDijkstra: shortest paths from a root node to all the other
  nodes of a CDirectedGraph, with a user-defined edge weight (unit weights by
  default). Edges are traversed in both directions. It also returns the
  spanning tree as a CDirectedTree. Example: \ref graphs_dijkstra_example.
- mrpt::graphs::CAStarAlgorithm: generic A* search over user-defined partial
  solutions (not tied to any graph container). Example:
  \ref graphs_astar_example.
- mrpt::graphs::CGraphPartitioner: spectral partition of a weighted graph,
  given as an adjacency matrix, by minimizing the normalized cut (Shi and
  Malik).
- mrpt::graphs::ScalarFactorGraph: sparse least-squares solver for Gaussian
  Markov random fields with linear, scalar factors (used by the random field
  grid maps of \ref mrpt_maps_grp).

## Graphs of poses

mrpt::graphs::CNetworkOfPoses is a CDirectedGraph whose edge `i -> j` holds
the pose of node `j` relative to node `i`, \f$ p_j \ominus p_i \f$, optionally
with its uncertainty. Besides the edges, it stores:

- `nodes`: the estimated global pose of each node;
- `root`: the node that defines the origin of coordinates (kept fixed by the
  optimizers).

These are the predefined types, depending on the type of the edges:

| Type | Edge | Edge uncertainty |
|------|------|------------------|
| mrpt::graphs::CNetworkOfPoses2D | mrpt::poses::CPose2D (x, y, phi) | none |
| mrpt::graphs::CNetworkOfPoses3D | mrpt::poses::CPose3D (x, y, z, yaw, pitch, roll) | none |
| mrpt::graphs::CNetworkOfPoses2DInf | mrpt::poses::CPosePDFGaussianInf | information matrix |
| mrpt::graphs::CNetworkOfPoses3DInf | mrpt::poses::CPose3DPDFGaussianInf | information matrix |
| mrpt::graphs::CNetworkOfPoses2DCov | mrpt::poses::CPosePDFGaussian | covariance matrix |
| mrpt::graphs::CNetworkOfPoses3DCov | mrpt::poses::CPose3DPDFGaussian | covariance matrix |

The uncertainty of an edge refers to the parameters of the relative pose, with
its translation in the frame of node `i`. Prefer the information matrix
versions: the pose-graph optimizer of \ref mrpt_graphslam_grp
(mrpt::graphslam::optimize_graph_spa_levmarq()) accepts the plain and the
`Inf` types, but not the `Cov` ones.

Main methods:

- `dijkstra_nodes_estimate()`: initial guess of all the global poses, by
  composing the edges along a Dijkstra spanning tree from the root, which is
  placed at the origin.
- `getGlobalSquareError()`, `chi2()`: total error of the edges, given the
  current node poses.
- `collapseDuplicatedEdges()`: keeps only one edge between each pair of nodes.
- `extractSubGraph()`: copies the nodes of a given set, and the edges between
  them, into another graph.
- `loadFromTextFile()`, `saveToTextFile()`: text `.graph` files (see below).
  Graphs can also be serialized in binary form with mrpt::serialization::CArchive.
- For 3D display, mrpt::viz::graph_tools::graph_visualize() builds a set of
  3D objects with the nodes, their frames and the edges.

### The `.graph` text format

This [text format](robotics_file_formats.html), used by TORO, HOG-Man and
g2o, has one entry per line. `loadFromTextFile()` recognizes:

- Nodes: `VERTEX2` (also `VERTEX`, `VERTEX_SE2`) `id x y phi`;
  `VERTEX3 id x y z roll pitch yaw`; `VERTEX_SE3:QUAT id x y z qx qy qz qw`.
- Edges: `EDGE2` (also `EDGE`, `ODOMETRY`), `EDGE_SE2`, `EDGE3` and
  `EDGE_SE3:QUAT`, with the IDs of both nodes, the relative pose and the
  entries of the upper triangle of its information matrix (in the order of each
  format). Information matrices are converted from the convention of each
  format into the one above.
- `EQUIV id1 id2` (both IDs are the same node) and `FIX id` (the root node).

Unknown entries are skipped with a warning, and loading a 3D graph into a 2D
class raises an exception. By default (its `collapse_dup_edges` argument),
`loadFromTextFile()` keeps only one edge between each pair of nodes `a < b`:
the first `a -> b` edge in the file, or the first `b -> a` edge if there is no
`a -> b` one, where `a` and `b` are the node IDs after applying the `EQUIV`
entries. Pass `false` to keep duplicate edges. Edges whose two ends become the
same node after `EQUIV` are always skipped. Each endpoint is mapped only once,
so chains of equivalences (e.g. `EQUIV 2 1` and `EQUIV 1 0`) are not resolved:
normalize them before loading. The `FIX` node ID is not remapped either, so
write it with the final (representative) ID.
`saveToTextFile()` writes `VERTEX_SE2` and `EDGE_SE2` lines (2D) or `VERTEX3`
and `EDGE3` lines (3D), plus `FIX` for the root. Edges without uncertainty are
written with an identity information matrix.

## Example

```cpp
#include <mrpt/core/bits_math.h>
#include <mrpt/graphs/CNetworkOfPoses.h>
#include <mrpt/poses/CPose2D.h>

#include <iostream>

using mrpt::poses::CPose2D;
using namespace mrpt::literals;  // _deg

// A square loop: each edge i->j holds the pose of node j relative to node i.
mrpt::graphs::CNetworkOfPoses2D graph;
graph.insertEdge(0, 1, CPose2D(1.0, 0.0, 90.0_deg));
graph.insertEdge(1, 2, CPose2D(1.0, 0.0, 90.0_deg));
graph.insertEdge(2, 3, CPose2D(1.0, 0.0, 90.0_deg));
graph.insertEdge(3, 0, CPose2D(1.0, 0.0, 90.0_deg));  // closes the loop

// Initial guess of the global poses: compose the edges along a spanning
// tree (Dijkstra) from the root node, which is placed at the origin:
graph.root = 0;
graph.dijkstra_nodes_estimate();

for (const auto& [id, pose] : graph.nodes)
{
  std::cout << id << ": " << pose.asString() << "\n";
}
graph.saveToTextFile("square.graph");
```

To optimize a graph with noisy edges, see \ref mrpt_graphslam_grp.

## Examples

- \ref graphs_dijkstra_example, \ref graphs_astar_example
- Python: [mrpt_graphs_example.py](pymrpt_example_mrpt_graphs_example.html).
- Application: \ref app_graph-slam (inspects, optimizes and displays `.graph`
  files).

# Library contents
