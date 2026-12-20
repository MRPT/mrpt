\page maps_observations Maps and observations compatibility matrices

There are many kinds of metric maps and observations in MRPT, but operations
involving a map and an observation, like "inserting" an observation to update
a map, or evaluating the likelihood of an observation given a map, only make
sense for some map-observation combinations.

See:

- All observations: the classes derived from mrpt::obs::CObservation.
- All metric maps: the classes derived from mrpt::maps::CMetricMap. Their
  common design is explained in [MRPT design of map classes](tutorial-mrpt-maps-model.html).

The following lists summarize the combinations implemented so far.
Observations not listed (images, IMU, odometry, GPS, bearing-range, etc.)
are neither inserted into nor evaluated by any metric map: they are used
directly by other algorithms, e.g. odometry by SLAM methods, or bearing-range
observations by EKF-SLAM.

An mrpt::maps::CMultiMetricMap forwards insertions to all its maps, and its
likelihood is the sum of the log-likelihoods of the maps for which
mrpt::maps::CMetricMap::canComputeObservationLikelihood() is true.

# Valid implementations of insertObservation()

Observations and the metric maps whose mrpt::maps::CMetricMap::insertObservation()
uses them:

- mrpt::obs::CObservation2DRangeScan
  - mrpt::maps::COccupancyGridMap2D (horizontal scans only, see
    [Occupancy grid maps](tutorial-occupancy-grids.html))
  - mrpt::maps::COccupancyGridMap3D
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::COctoMap, mrpt::maps::CColouredOctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
  - mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF
- mrpt::obs::CObservation3DRangeScan
  - mrpt::maps::COccupancyGridMap3D
  - mrpt::maps::CPointsMap (any derived map; the observation must contain its
    3D points)
  - mrpt::maps::COctoMap (the observation must contain its 3D points)
  - mrpt::maps::CColouredOctoMap
  - mrpt::maps::CVoxelMap (the observation must contain its 3D points),
    mrpt::maps::CVoxelMapRGB (its depth image is unprojected, and the voxels
    take their colors from the intensity image, if any; without a depth image,
    its 3D points are inserted, without colors)
  - mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF (the
    observation must contain its 3D points)
- mrpt::obs::CObservationPointCloud
  - mrpt::maps::COccupancyGridMap3D
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::COctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
  - mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF
- mrpt::obs::CObservationVelodyneScan
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::COctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
  - mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF
- mrpt::obs::CObservationRotatingScan
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
  - mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF
- mrpt::obs::CObservationRange
  - mrpt::maps::COccupancyGridMap2D
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
  - mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF
- mrpt::obs::CObservationBeaconRanges
  - mrpt::maps::CBeaconMap (used in range-only SLAM)
- mrpt::obs::CObservationGasSensors
  - mrpt::maps::CGasConcentrationGridMap2D
- mrpt::obs::CObservationWirelessPower
  - mrpt::maps::CWirelessPowerGridMap2D
- mrpt::obs::CObservationReflectivity
  - mrpt::maps::CReflectivityGridMap2D

The voxel and height maps accept any observation that
mrpt::maps::CSimplePointsMap can convert into points, hence the long lists
above.

"The observation must contain its 3D points" means that these maps use the
point cloud of a mrpt::obs::CObservation3DRangeScan (`hasPoints3D`), and do
not unproject its depth image: if `hasPoints3D` is false and the observation
has a depth image, call `obs.unprojectInto(obs)` first (it replaces any
existing points; see [RGB-D point clouds](tutorial-rgbd-point-clouds.html)).

# Valid implementations of computeObservationLikelihood()

Observations and the metric maps whose mrpt::maps::CMetricMap::computeObservationLikelihood()
evaluates them. These are the combinations that, for example, particle filters
can use to localize a robot, fusing the information of several maps if more
than one is available.

- mrpt::obs::CObservation2DRangeScan
  - mrpt::maps::COccupancyGridMap2D (several likelihood models, see
    [Occupancy grid maps](tutorial-occupancy-grids.html))
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::COctoMap, mrpt::maps::CColouredOctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
- mrpt::obs::CObservation3DRangeScan (the observation must contain its 3D
  points)
  - mrpt::maps::COctoMap, mrpt::maps::CColouredOctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
- mrpt::obs::CObservationPointCloud
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::COctoMap, mrpt::maps::CColouredOctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
- mrpt::obs::CObservationVelodyneScan
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::COctoMap, mrpt::maps::CColouredOctoMap
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
- mrpt::obs::CObservationRotatingScan
  - mrpt::maps::CPointsMap (any derived map)
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
- mrpt::obs::CObservationRange
  - mrpt::maps::CVoxelMap, mrpt::maps::CVoxelMapRGB
- mrpt::obs::CObservationBeaconRanges
  - mrpt::maps::CBeaconMap (used in range-only SLAM)
  - mrpt::maps::CLandmarksMap (beacons at known positions, for localization)
- mrpt::obs::CObservationReflectivity
  - mrpt::maps::CReflectivityGridMap2D

mrpt::maps::COccupancyGridMap3D, the height maps
(mrpt::maps::CHeightGridMap2D, mrpt::maps::CHeightGridMap2D_MRF) and the
random field maps (mrpt::maps::CGasConcentrationGridMap2D,
mrpt::maps::CWirelessPowerGridMap2D) do not implement observation
likelihoods.
