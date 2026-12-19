Optimizes a noisy 2D or 3D graph of poses with Levenberg-Marquardt graph-SLAM (mrpt::graphslam::optimize_graph_spa_levmarq()).

At startup, choose the graph type (mrpt::graphs::CNetworkOfPoses2D,
CNetworkOfPoses2DInf, CNetworkOfPoses3D or CNetworkOfPoses3DInf) and whether
to add an extra edge, inconsistent with the rest, that deforms the solution.
The example builds a ground-truth graph of 50 nodes on a ring, with edges
between the nodes closer than 7 m, adds noise to the edges and to the initial
node poses, and optimizes it (up to 500 iterations). It prints the RMS edge error
before and after the optimization, and shows the ground truth, initial and
optimized graphs in a 3D window (mrpt::viz::graph_tools::graph_visualize()),
and the evolution of the error in a plot window.

See also: [mrpt_graphslam](https://docs.mrpt.org/reference/latest/group_mrpt_graphslam_grp.html)
