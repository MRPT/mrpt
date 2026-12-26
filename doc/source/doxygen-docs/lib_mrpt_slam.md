\defgroup mrpt_slam_grp [mrpt_slam]

SLAM and PF-localization algorithms

[TOC]

# Library mrpt_slam

This library is part of MRPT and can be installed in Debian-based systems with:

		sudo apt install libmrpt-slam-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

`mrpt_slam` provides SLAM and probabilistic localization algorithms. For an
overview of which algorithm suits each sensor and map type, see
[SLAM algorithms in MRPT](tutorial-slam-algorithms.html).

## Localization

- mrpt::slam::CMonteCarloLocalization2D: particle filter (Monte Carlo)
  localization of a robot with SE(2) poses, in any metric map.
- mrpt::slam::CMonteCarloLocalization3D: the same, for SE(3) poses.
- mrpt::slam::CRejectionSamplingRangeOnlyLocalization: draws 2D robot poses
  from range-only (beacon) measurements by rejection sampling.

See the application \ref app_pf-localization and
[range-only localization and mapping](range_only_localization_mapping.html).

## Metric-map-based SLAM

- mrpt::slam::CMetricMapBuilder: virtual base for ICP and RBPF-based SLAM.
- mrpt::slam::CMetricMapBuilderICP: incremental ICP-based mapping (without
  loop closure), used by \ref app_icp-slam and \ref app_icp-slam-live.
- mrpt::slam::CMetricMapBuilderRBPF: Rao-Blackwellized particle filter SLAM,
  with any combination of metric maps (occupancy grids, point clouds, beacon
  maps for range-only SLAM, ...). Its particles, each with a robot path and
  its own map, are stored in mrpt::maps::CMultiMetricMapPDF. See
  [RBPF-SLAM algorithms](tutorial-rbpf-slam.html) and \ref app_rbpf-slam.
- mrpt::slam::CICP: Iterative Closest Point (ICP) alignment of two metric
  maps, in 2D or 3D.
- mrpt::slam::CIncrementalMapPartitioner: partitions a sequence of keyframes
  into submaps, with spectral graph partitioning.

## Landmark-based (EKF) SLAM

- mrpt::slam::CRangeBearingKFSLAM2D: range-bearing EKF SLAM with SE(2) robot
  poses and 2D landmarks.
- mrpt::slam::CRangeBearingKFSLAM: range-bearing EKF SLAM with SE(3) robot
  poses and 3D landmarks.
- mrpt::maps::CLandmarksMap: a map of landmarks with known IDs, which
  evaluates the likelihood of range-only (beacon) observations.

See the application \ref app_kf-slam and [the EKF tutorial](tutorial-ekf.html).

## Data association

The header `<mrpt/slam/data_association.h>` provides nearest-neighbor (NN)
and joint compatibility branch and bound (JCBB) data association, with the
Mahalanobis distance or the matching likelihood as metric, for any kind of
measurements and landmarks. See \ref data_assoc_grp.

See also: for graph-SLAM (pose-graph optimization), see \ref mrpt_graphslam_grp.

## Examples

- \ref slam_icp_simple_example and \ref slam_icp3d_simple_example "slam_icp3d_simple_example": ICP
  alignment of 2D scans and 3D point clouds.
- \ref slam_range_only_localization_rej_sampling_example "slam_range_only_localization_rej_sampling_example": robot poses from
  beacon ranges, by rejection sampling.
- Python: [mrpt_slam_example.py](pymrpt_example_mrpt_slam_example.html),
  [global_localization.py](pymrpt_example_global_localization.html),
  [rbpf_slam.py](pymrpt_example_rbpf_slam.html).

# Library contents
