Finds the shortest paths from one node to all the others in a random, weighted graph with mrpt::graphs::CDijkstra, and plots each of them.

The graph is an mrpt::graphs::CNetworkOfPoses2D with 20 random poses, linked
by an edge when they are closer than 10 m; the weight of each edge is its
length (a user-supplied function). The example prints the spanning tree from
the source node (CDijkstra::getTreeGraph()) and visits it depth-first and
breadth-first. Then, for each node, it prints the number of steps and the
distance of its shortest path (getShortestPathTo(), getNodeDistanceToRoot())
and draws it in an mrpt::gui::CDisplayWindowPlots window: press any key to
show the next one.
