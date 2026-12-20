#!/usr/bin/env python3
"""
Builds, saves and searches 2D and 3D pose graphs with mrpt.graphs.

Demonstrates:
  - CNetworkOfPoses2D: build, insert nodes/edges, query
  - CNetworkOfPoses3D: same in 3D
  - save/load to text file
  - Dijkstra shortest paths and spanning tree, with custom edge costs
"""

import math
import tempfile, os
from mrpt.graphs import CNetworkOfPoses2D, CNetworkOfPoses3D
from mrpt.poses import CPose2D, CPose3D

# ---------------------------------------------------------------------------
# 2D pose graph
# ---------------------------------------------------------------------------
g2 = CNetworkOfPoses2D()

# Add node poses (estimated positions)
g2.setNodePose(0, CPose2D(0.0, 0.0, 0.0))
g2.setNodePose(1, CPose2D(1.0, 0.0, 0.0))
g2.setNodePose(2, CPose2D(1.0, 1.0, 1.5708))  # ~90 deg

# Add odometry edges (relative transforms)
g2.insertEdge(0, 1, CPose2D(1.0,  0.0, 0.0))
g2.insertEdge(1, 2, CPose2D(0.0,  1.0, 1.5708))
g2.insertEdge(2, 0, CPose2D(-1.0, 1.0, -1.5708))  # loop closure: node 0 seen from node 2

print(f"2D graph: {g2.nodeCount()} nodes, {g2.edgeCount()} edges")
print(f"  node 1 pose: {g2.getNodePose(1)}")
print(f"  node IDs: {g2.getNodeIDs()}")
assert g2.hasNode(0) and g2.hasNode(2)
assert not g2.hasNode(99)

# ---------------------------------------------------------------------------
# Save / load round-trip
# ---------------------------------------------------------------------------
with tempfile.NamedTemporaryFile(suffix=".graph", delete=False) as f:
    fname = f.name
try:
    g2.saveToTextFile(fname)
    g2b = CNetworkOfPoses2D()
    g2b.loadFromTextFile(fname)
    print(f"  After save/load: {g2b.nodeCount()} nodes, {g2b.edgeCount()} edges  ✓")
    assert g2b.nodeCount() == 3
finally:
    os.unlink(fname)

# ---------------------------------------------------------------------------
# 3D pose graph
# ---------------------------------------------------------------------------
g3 = CNetworkOfPoses3D()
g3.setNodePose(0, CPose3D(0, 0, 0, 0, 0, 0))
g3.setNodePose(1, CPose3D(1, 0, 0, 0, 0, 0))
g3.insertEdge(0, 1, CPose3D(1, 0, 0, 0, 0, 0))

print(f"\n3D graph: {g3.nodeCount()} nodes, {g3.edgeCount()} edges")
print(f"  {g3}")

# ---------------------------------------------------------------------------
# Shortest paths and global poses from the graph edges
# ---------------------------------------------------------------------------
ring = CNetworkOfPoses2D()
for i in range(6):
    ring.insertEdge(i, (i + 1) % 6, CPose2D(1.0, 0.0, math.radians(60)))
print(f"\nRing graph: path 0 -> 4 = {ring.dijkstra_path(0, 4)}")
print(f"  hops from node 0: {ring.getNodeDistances(0)}")
print(f"  shortest-path tree, as {{node: parent}}: {ring.dijkstra_tree(0)}")
# Custom edge costs, here metric lengths, instead of one per edge:
metric = lambda from_id, to_id, edge: edge.norm()
print(f"  meters from node 0: {ring.getNodeDistances(0, edge_weight=metric)}")
ring.root = 0
ring.dijkstra_nodes_estimate()
print(f"  node 3 global pose: {ring.getNodePose(3)}")
