Converts a TUM RGB-D dataset sequence into an MRPT rawlog file.

Usage: `rgbd_dataset2rawlog <PATH_TO_RGBD_DATASET> <OUTPUT_NAME>`, where the dataset directory
contains `rgb.txt`, `depth.txt`, the `rgb/` and `depth/` images, and optionally `accelerometer.txt`.
It writes `OUTPUT_NAME.rawlog`, with mrpt::obs::CObservation3DRangeScan observations (plus
mrpt::obs::CObservationIMU ones, if there are accelerometer data), and the images to the directory
`OUTPUT_NAME_Images`. Depth values are kept as in the dataset (`rangeUnits` = 1/5000 m),
and the depth images of these datasets are
registered to the RGB images, so both cameras share the same intrinsics and pose
(see [3D point clouds from RGB-D observations](https://docs.mrpt.org/reference/latest/tutorial-rgbd-point-clouds.html)).

<!-- mrpt-example: requires=dataset -->
