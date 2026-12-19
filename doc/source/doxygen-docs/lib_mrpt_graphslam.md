\defgroup mrpt_graphslam_grp [mrpt-graphslam]

Graph-SLAM algorithms: pose-graph optimization and a configurable graph-SLAM
engine.

[TOC]

# Library mrpt-graphslam

This C++ library is part of MRPT and can be installed in Debian-based systems
with:

		sudo apt install libmrpt-graphslam-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

All the classes and functions are in the namespace mrpt::graphslam.

## Overview

In graph-SLAM, the robot trajectory is a graph whose nodes are robot poses
(keyframes) and whose edges are relative-pose measurements between them
(odometry, scan matching, loop closures). This module provides:

- A **pose-graph optimizer**: Levenberg-Marquardt on the Sparse Pose
  Adjustment (SPA) formulation, for 2D and 3D graphs. Use it when you already
  have the graph, built by your own front-end.
- A configurable **graph-SLAM engine**, which builds the graph from a rawlog
  dataset by means of pluggable node and edge registration deciders, and
  optimizes it. Its command-line front-end, \ref app_graphslam-engine, is not
  built in MRPT 3.x yet.

The pose graph containers (mrpt::graphs::CNetworkOfPoses) and the `.graph`
file format are described in \ref mrpt_graphs_grp.

## Pose-graph optimization

mrpt::graphslam::optimize_graph_spa_levmarq() optimizes the global poses
\f$ P_k \f$ (as SE(2) or SE(3) transformations) stored in `graph.nodes`, given
the relative poses \f$ Z_{ij} \f$ of the edges and their information matrices
\f$ \Omega_{ij} \f$:

\f[
\min_{\{P_k\}} \sum_{(i,j)} \mathbf{e}_{ij}^\top \Omega_{ij} \mathbf{e}_{ij},
~~~~
\mathbf{e}_{ij} = \log \left( Z_{ij}^{-1} P_i^{-1} P_j \right)
\f]

where \f$ \log(\cdot) \f$ is the logarithm map of SE(2) or SE(3), which gives
a residual vector of 3 or 6 components (see mrpt::poses::Lie::SE). The
information matrices of the edges are converted, to first order, into the
space of these residuals; edges without uncertainty have identity
information. Each Levenberg-Marquardt iteration solves the sparse system
\f$ (\mathbf{H} + \lambda \mathbf{I}) \boldsymbol{\delta} = -\mathbf{g} \f$
with a sparse Cholesky factorization, and updates the poses on the manifold,
\f$ P_k \leftarrow P_k \exp(\boldsymbol{\delta}_k) \f$.

- All the nodes are optimized, but the `graph.root` one, which stays fixed.
  An optional list of node IDs restricts the optimization to a subset.
- The initial guess is the current content of `graph.nodes`: if there is none,
  obtain it from the edges with
  mrpt::graphs::CNetworkOfPoses::dijkstra_nodes_estimate().
- Supported graph types: mrpt::graphs::CNetworkOfPoses2D,
  mrpt::graphs::CNetworkOfPoses3D, mrpt::graphs::CNetworkOfPoses2DInf and
  mrpt::graphs::CNetworkOfPoses3DInf.
- Optional parameters, as an mrpt::containers::yaml map: `max_iterations`
  (default: 100), `initial_lambda` (default: 0, automatic), `tau` (1e-3), the
  stopping thresholds `e1` (gradient norm, 1e-6) and `e2` (relative step,
  1e-6), `verbose` and `profiler`. An optional callback is called at each
  iteration.
- The number of iterations and the final squared error are returned in
  mrpt::graphslam::TResultInfoSpaLevMarq.

The method is based on: K. Konolige et al., "Efficient Sparse Pose Adjustment
for 2D Mapping", IROS 2010, generalized here to 3D poses.

## Example: optimizing a pose graph

```cpp
#include <mrpt/graphs/CNetworkOfPoses.h>
#include <mrpt/graphslam/levmarq.h>

using mrpt::poses::CPose2D;

// Pose graph: edges are relative poses with an information matrix.
mrpt::graphs::CNetworkOfPoses2DInf graph;
graph.root = 0;  // this node stays fixed

// Initial guesses of the global poses (e.g. from odometry):
graph.nodes[0] = CPose2D(0.0, 0.0, 0.0);
graph.nodes[1] = CPose2D(1.1, 0.1, 0.0);
graph.nodes[2] = CPose2D(2.2, -0.1, 0.05);

mrpt::math::CMatrixDouble33 info;
info.setDiagonal(100.0);  // inverse covariance of each edge
graph.insertEdge(0, 1, mrpt::poses::CPosePDFGaussianInf(CPose2D(1.0, 0.0, 0.0), info));
graph.insertEdge(1, 2, mrpt::poses::CPosePDFGaussianInf(CPose2D(1.0, 0.0, 0.0), info));
graph.insertEdge(0, 2, mrpt::poses::CPosePDFGaussianInf(CPose2D(2.0, 0.0, 0.0), info));

mrpt::graphslam::TResultInfoSpaLevMarq result;
mrpt::graphslam::optimize_graph_spa_levmarq(
    graph, result, nullptr, mrpt::containers::yaml::Map({{"max_iterations", 100}}));
// graph.nodes now holds the optimized poses.
```

## The graph-SLAM engine

mrpt::graphslam::CGraphSlamEngine processes the entries of a rawlog dataset
one by one, and combines three components, all configured from an INI file:

- a node registration decider (NRD), which decides when to add a new pose
  node: mrpt::graphslam::deciders::CFixedIntervalsNRD (after a given distance
  or rotation according to odometry) or
  mrpt::graphslam::deciders::CICPCriteriaNRD (the same, but measured by ICP
  between consecutive range scans);
- an edge registration decider (ERD), which adds constraints between nodes:
  mrpt::graphslam::deciders::CICPCriteriaERD (ICP between the last node and
  the nodes near it) or mrpt::graphslam::deciders::CLoopCloserERD (also
  detects loop closures, accepting only pairwise-consistent sets of ICP edges
  between partitions of the graph);
- a graph-SLAM optimizer (GSO): mrpt::graphslam::optimizers::CLevMarqGSO,
  which runs optimize_graph_spa_levmarq() on the nodes near the last one, and
  on the whole graph after loop closures.

The `CEmpty*` classes (mrpt::graphslam::deciders::CEmptyNRD,
mrpt::graphslam::deciders::CEmptyERD, mrpt::graphslam::optimizers::CEmptyGSO)
do nothing, to disable a component. The ICP-based deciders work on 2D graphs
only (mrpt::graphs::CNetworkOfPoses2DInf), from 2D laser scans (and depth
camera observations, except CLoopCloserERD). New deciders can be implemented
from the interfaces
mrpt::graphslam::deciders::CNodeRegistrationDecider,
mrpt::graphslam::deciders::CEdgeRegistrationDecider and
mrpt::graphslam::optimizers::CGraphSlamOptimizer.

## Examples

- \ref graphslam_example (optimization of noisy 2D and 3D pose graphs).
- Python: [mrpt_graphslam_example.py](pymrpt_example_mrpt_graphslam_example.html).
- Applications: \ref app_graph-slam (optimizes `.graph` files) and
  \ref app_graphslam-engine.

# Library contents
