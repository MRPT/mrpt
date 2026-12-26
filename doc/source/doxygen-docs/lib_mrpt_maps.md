\defgroup mrpt_maps_grp [mrpt-maps]

Map representations for localization and SLAM.

[TOC]

# Library mrpt-maps

This library is part of MRPT and can be installed in Debian-based systems with:

		sudo apt install libmrpt-maps-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

This library includes almost all the maps usable for localization or mapping
in the rest of MRPT: point clouds, 2D and 3D occupancy grids, voxel maps,
octomaps, elevation maps, beacon maps and gas, Wi-Fi and reflectivity grids.
The base class mrpt::maps::CMetricMap is defined in [mrpt-obs](group_mrpt_obs_grp.html),
and mrpt::maps::CLandmarksMap in [mrpt-slam](group_mrpt_slam_grp.html).

Interesting starting points:

- [MRPT design of map classes](tutorial-mrpt-maps-model.html): the common
  interface of all maps and the multi-metric map.
- [Maps and observations compatibility matrices](page_maps_observations.html):
  which observations can be inserted into, or evaluated by, each map.
- [Occupancy grid maps](tutorial-occupancy-grids.html): theory and use of
  mrpt::maps::COccupancyGridMap2D and mrpt::maps::COccupancyGridMap3D.
- To see the list of existing metric maps, see the classes inheriting from
  the base virtual mrpt::maps::CMetricMap.

mrpt::maps::CMultiMetricMap provides a versatile container for multiple metric
maps, that behaves as if they were a single metric map. This includes updating
the map contents from observations, fusing the information from all maps while
evaluating an observation likelihood, etc.

This library also defines some classes outside of the `mrpt::maps` namespace
that depend on its maps: the observation mrpt::obs::CObservationPointCloud
(a point cloud stored as a mrpt::maps::CPointsMap), and the visualization
class mrpt::viz::CPlanarLaserScan.

# Library contents
