Interactive tool (mrpt::gui::CDisplayWindowGUI) to see how the intrinsic,
distortion and extrinsic parameters of a depth camera change the 3D point
cloud unprojected from its depth image (mrpt::obs::CObservation3DRangeScan).

Load a rawlog whose first observation is a `CObservation3DRangeScan` with the
"Load depth image from rawlog..." button, then edit the camera focal lengths
and principal point, the distortion model (`none`, `plumb_bob` or
`kannala_brandt`) and its coefficients, and the sensor pose on the robot. The
point cloud is updated at once. It requires MRPT built with nanogui.

<!-- mrpt-example: requires=dataset,gui -->
