"""
mrpt.graphs — Pose graph types and graph algorithms.

Provides:
  - CNetworkOfPoses2D : 2D pose graph (CPose2D edges)
  - CNetworkOfPoses3D : 3D pose graph (CPose3D edges)
  - CNetworkOfPoses2DCov, CNetworkOfPoses3DCov : pose graphs with Gaussian edges
  - CNetworkOfPoses2DInf, CNetworkOfPoses3DInf : pose graphs with edges in
    information form

Example::

    import mrpt.graphs as graphs
    import mrpt.poses as poses

    g = graphs.CNetworkOfPoses2D()
    g.setNodePose(0, poses.CPose2D(0, 0, 0))
    g.setNodePose(1, poses.CPose2D(1, 0, 0))
    g.insertEdge(0, 1, poses.CPose2D(1, 0, 0))
    print(g)
"""

import mrpt.rtti          # noqa: F401
import mrpt.serialization  # noqa: F401
import mrpt.poses          # noqa: F401  (CPose2D/CPose3D used as edge types)
import mrpt.viz            # noqa: F401  (its C++ library is loaded with this one)

from mrpt.graphs._bindings import (
    CNetworkOfPoses2D,
    CNetworkOfPoses3D,
    CNetworkOfPoses2DCov,
    CNetworkOfPoses3DCov,
    CNetworkOfPoses2DInf,
    CNetworkOfPoses3DInf,
)

__all__ = [
    "CNetworkOfPoses2D",
    "CNetworkOfPoses3D",
    "CNetworkOfPoses2DCov",
    "CNetworkOfPoses3DCov",
    "CNetworkOfPoses2DInf",
    "CNetworkOfPoses3DInf",
]
