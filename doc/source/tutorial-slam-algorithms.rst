.. _tutorial-slam-algorithms:

===========================================================================
SLAM algorithms in MRPT
===========================================================================

Not every SLAM algorithm works with any kind of observation (sensor data), nor
produces any map type. The following summarizes the SLAM and localization
algorithms implemented in MRPT, with their associated map and observation
types, grouped by input sensors. For an introduction to SLAM, see
:ref:`tutorial-slam-for-beginners-the-basics`; for the map types, see
:ref:`tutorial-mrpt-maps-model`.

- 2D laser scanners (`mrpt::obs::CObservation2DRangeScan <class_mrpt_obs_CObservation2DRangeScan.html>`_):

  - To build 2D occupancy grids (`mrpt::maps::COccupancyGridMap2D <class_mrpt_maps_COccupancyGridMap2D.html>`_)
    or point clouds (`mrpt::maps::CPointsMap <class_mrpt_maps_CPointsMap.html>`_):

    - `rbpf-slam <page_app_rbpf-slam.html>`_: Rao-Blackwellized particle
      filter SLAM, which can close loops. Its algorithms are described in
      :ref:`tutorial-rbpf-slam`.
    - `icp-slam <page_app_icp-slam.html>`_ (offline) and
      `icp-slam-live <page_app_icp-slam-live.html>`_ (live sensor):
      incremental ICP-based mapping. Faster, but without loop closure.

  - To localize in a known map: `pf-localization <page_app_pf-localization.html>`_
    (Monte Carlo localization).

- 3D LiDARs: use `MOLA <https://github.com/MOLAorg/mola>`_, built on top of
  MRPT, for LiDAR odometry, SLAM and localization (see :ref:`tutorial-mrpt-mola`).

- Sonar sensors (`mrpt::obs::CObservationRange <class_mrpt_obs_CObservationRange.html>`_):

  - To build 2D occupancy grids: `rbpf-slam <page_app_rbpf-slam.html>`_.

- Range-bearing landmarks (`mrpt::obs::CObservationBearingRange <class_mrpt_obs_CObservationBearingRange.html>`_):

  - EKF-based SLAM, in 2D or 3D: `kf-slam <page_app_kf-slam.html>`_, with
    simulated datasets from `simul-landmarks <page_app_simul-landmarks.html>`_
    (see also :ref:`tutorial-ekf`), and the interactive :ref:`app_2d-slam-demo`.

- Range-only sensors (`mrpt::obs::CObservationBeaconRanges <class_mrpt_obs_CObservationBeaconRanges.html>`_):

  - Range-only SLAM with `rbpf-slam <page_app_rbpf-slam.html>`_ and beacon
    maps, and localization with known beacons with
    `pf-localization <page_app_pf-localization.html>`_ or
    `ro-localization <page_app_ro-localization.html>`_ (which also estimates
    the bias of each beacon). See :ref:`ro_slam_solutions`.

- Relative poses (pose-graph or graph-SLAM):

  - `graph-slam <page_app_graph-slam.html>`_ optimizes pose graphs stored in
    ``.graph`` files (see :ref:`robotics_file_formats`).
  - The library `mrpt-graphslam <group_mrpt_graphslam_grp.html>`_ provides the
    pose-graph optimizer, and
    `mrpt::graphslam::CGraphSlamEngine <class_mrpt_graphslam_CGraphSlamEngine.html>`_,
    which builds the graph from 2D laser scans and odometry. See the example
    `graphslam_example <page_graphslam_example.html>`_.
