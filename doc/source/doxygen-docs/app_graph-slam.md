\page app_graph-slam graph-slam


Command-line tool to inspect, optimize and visualize pose graphs (2D or 3D)
stored as `.graph` text files (the TORO / g2o format, see
mrpt::graphs::CNetworkOfPoses::loadFromTextFile() for the supported entries).
Graphs are loaded into mrpt::graphs::CNetworkOfPoses2D or
mrpt::graphs::CNetworkOfPoses3D, and optimized with the sparse
Levenberg-Marquardt method of mrpt::graphslam::optimize_graph_spa_levmarq().

\note These graph types have no edge uncertainty: the information matrices in
the input file are ignored, so all the edges have the same weight, and the
output file is written with identity information matrices. Also, only one
edge between each pair of nodes `a < b` is kept when loading: the first
`a -> b` edge in the file, or the first `b -> a` edge if there is no `a -> b`
one.

# Usage

    graph-slam -i <input.graph> (--2d | --3d) <operation> [options]

Exactly one of `--2d` or `--3d` must be given, and one operation:

| Option | Description |
|---|---|
| `--info` | Load the graph and print the number of edges and nodes. |
| `--dijkstra` | Estimate the global pose of all nodes by composing the edges along a Dijkstra spanning tree (CNetworkOfPoses::dijkstra_nodes_estimate()). |
| `--levmarq` | Optimize the graph with sparse Levenberg-Marquardt. |
| `--view` | Show the graph in a 3D window. Alone, it shows the input graph; together with `--dijkstra` or `--levmarq`, it shows the resulting graph. |

`--dijkstra` and `--levmarq` take the node with the lowest ID as the root
(any `FIX` entry in the file is ignored), which the Dijkstra spanning tree
places at the origin of coordinates. Their result is saved with `-o`, or shown
with `--view`: without either one, it is lost (a warning is printed).

Other options:

| Option | Description |
|---|---|
| `-i`, `--input FILE` | Input graph file (required). |
| `-o`, `--output FILE` | Save the resulting graph to this file. |
| `--max-iters N` | Maximum number of iterations (`--levmarq`, default: 100). |
| `--initial-lambda X` | Initial lambda parameter (`--levmarq`, default: 0, automatic). |
| `--no-span` | Start the optimization from the node poses in the file, instead of a Dijkstra spanning tree (`--levmarq`). |
| `-q`, `--quiet` | Terse output (otherwise, the optimizer is also verbose and prints its timing profile). |
| `-h`, `--help`, `--version` | Show help or version. |

# Examples

    graph-slam --2d --info -i modules/mrpt_data/datasets/graph_2d_circle_50nodes.graph
    graph-slam --2d --levmarq -i modules/mrpt_data/datasets/graph_2d_circle_50nodes.graph -o out.graph
    graph-slam --2d --levmarq --view -i modules/mrpt_data/datasets/graph_2d_circle_50nodes.graph

The ground truth of this sample graph is in
`modules/mrpt_data/datasets/graph_2d_circle_50nodes_groundtruth.graph`.

# 3D viewer

The `--view` window shows the nodes, their coordinate frames and the edges.
Keys: `h` prints this list to the console; `i`, `e`, `c`, `v` toggle node IDs,
edges, node frames and edge relative poses; `+` (or `=`) / `-` change the size
of node points, `o`/`p` and `k`/`l` the size of node and edge frames; `s` saves
the 3D scene to `dump_graph_NNNNN.3Dscene` (open it with
[SceneViewer3D](page_app_SceneViewer3D.html)); Alt+Enter toggles full screen;
`q` quits.

# See also

- \ref mrpt_graphs_grp (pose graphs and the `.graph` format) and
  \ref mrpt_graphslam_grp (the optimizer).
- [Graph SLAM example](page_graphslam_example.html)
- mrpt::graphs::CNetworkOfPoses, mrpt::graphslam::optimize_graph_spa_levmarq()
