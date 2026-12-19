\page app_graphslam-engine graphslam-engine


\note This application is **not built in MRPT 3.x yet**: it still needs
further porting, so it is not included in the MRPT 3 binaries. The underlying
library class (mrpt::graphslam::CGraphSlamEngine) is still part of
\ref mrpt_graphslam_grp.

`graphslam-engine` runs graph-based SLAM on a rawlog dataset, using
mrpt::graphslam::CGraphSlamEngine. The building blocks are selected on the
command line, by class name:

- a node registration decider (`-n`, default: `CFixedIntervalsNRD`), which
  decides when to add a new pose node to the graph, after a given distance or
  rotation measured by odometry
  (mrpt::graphslam::deciders::CFixedIntervalsNRD) or by ICP between range
  scans (mrpt::graphslam::deciders::CICPCriteriaNRD);
- an edge registration decider (`-e`, default: `CICPCriteriaERD`), which adds
  constraints between nodes by ICP scan matching
  (mrpt::graphslam::deciders::CICPCriteriaERD), also with loop closure
  detection (mrpt::graphslam::deciders::CLoopCloserERD);
- a graph optimizer (`-o`, default: `CLevMarqGSO`,
  mrpt::graphslam::optimizers::CLevMarqGSO).

`CEmptyNRD` and `CEmptyERD` disable a component (`CEmptyGSO` currently
selects `CLevMarqGSO` instead, so it does not disable the optimizer), and
`--list-node-regs`, `--list-edge-regs`, `--list-regs` and `--list-optimizers`
list the available classes.

# Usage

    graphslam-engine -i <config.ini> -r <dataset.rawlog> (--2d | --3d) [options]

| Option | Description |
|---|---|
| `-i`, `--ini-file FILE` | INI file with the options of the engine and of each component (required). |
| `-r`, `--rawlog FILE` | Input dataset (required). |
| `-g`, `--ground-truth FILE` | Text file with the ground-truth trajectory, to compare against. |
| `-n`, `-e`, `-o` | Node and edge registration deciders, and optimizer (see above). |
| `--2d`, `--3d` | Build a graph of 2D (mrpt::graphs::CNetworkOfPoses2DInf) or 3D (mrpt::graphs::CNetworkOfPoses3DInf) poses. Exactly one is required. |
| `--disable-visuals` | Disable the visualization, overriding the `visualize*` options of the INI file. |

The ICP-based deciders only work with `--2d`, from 2D laser scans (and depth
camera observations, except `CLoopCloserERD`); 3D graphs can only be built
from odometry (`CFixedIntervalsNRD` with `CEmptyERD`).

Sample INI files are in `modules/mrpt_data/config_files/graphslam-engine/`,
and sample datasets, with their ground truth files (`*.GT.txt`), in
`modules/mrpt_data/datasets/graphslam-engine-demos/`.

A detailed guide of the design and usage of the application is in the MRPT
source tree, under `doc/graphslam-engine-guide/` (LaTeX sources; run `make`
there to build the PDF).

# See also

- [graph-slam](page_app_graph-slam.html): optimization and visualization of
  existing pose graphs.
- \ref mrpt_graphslam_grp, mrpt::graphslam::CGraphSlamEngine
