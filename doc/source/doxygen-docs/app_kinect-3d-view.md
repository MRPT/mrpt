\page app_kinect-3d-view kinect-3d-view


Live viewer for Microsoft Kinect (v1, Xbox 360) sensors, built on
mrpt::hwdrivers::CKinect. It grabs RGB+D observations
(mrpt::obs::CObservation3DRangeScan) and accelerometer data in a separate
thread, and shows the colored 3D point cloud, the range and intensity images
and the grabbing rate in a 3D window. Its source code is also an example of
multi-threaded grabbing with live 3D rendering.

MRPT must be built with libfreenect support: otherwise, mrpt::hwdrivers::CKinect
reports an error when the program starts.

# Usage

    kinect-3d-view

There are no command-line options. If a file named `kinect_calib.cfg` exists in
the current directory, parameters are loaded from it; otherwise, default values
are used. The file has these sections (see mrpt::hwdrivers::CKinect):

- `[KINECT]`: sensor parameters, such as `device_number`, `grab_image`,
  `grab_depth` and the sensor pose (`pose_x`, ..., `pose_roll`).
- `[KINECT_LEFT]`: calibration of the depth camera.
- `[KINECT_RIGHT]`: calibration of the RGB camera.
- `[KINECT_LEFT2RIGHT_POSE]`: pose of the RGB camera relative to the depth
  camera, as `pose_quaternion = [x y z qr qx qy qz]`, with the optical axes
  convention for both cameras (+Z forward, +X right, +Y down).

If the file exists, `[KINECT_LEFT]` and `[KINECT_RIGHT]` are required, each with
at least `resolution`, `fx`, `fy`, `cx`, `cy` and `dist`. If a section is
missing or incomplete, that camera's parameters may be incomplete (or reset to
zero), and the rest of the calibration is not read. `dist` must be present even without distortion; its
format depends on the optional `distortion_model` key:

| `distortion_model` | `dist` |
|---|---|
| `none` (default) | Any vector, ignored (for example, `[0 0 0 0 0]`) |
| `plumb_bob` | 5 or 8 values: `[k1 k2 p1 p2 k3]` or `[k1 k2 p1 p2 k3 k4 k5 k6]` |
| `kannala_brandt` | 4 values: `[k1 k2 k3 k4]` |

`[KINECT_LEFT2RIGHT_POSE]` is optional: without it, the default relative pose is
kept and a warning is printed.

# User interface

Mouse: orbit, pan and zoom as in any MRPT 3D window. Keys:

| Key | Action |
|---|---|
| `o` / `i` | Zoom out / in |
| `w` / `s` | Tilt the sensor up / down (from -31 to 31 degrees) |
| `c` | Switch the video channel between RGB and IR |
| `9` | Save the latest intensity (RGB or IR) image to `kinect_image_NNNN.png` |
| `p` | Show the 3D data as a point cloud or as octomap voxels |
| `ESC` | Quit |

A video of an older version of the program:
[YouTube](https://www.youtube.com/watch?v=GLaPwKbrbIM).

# See also

- [Supported sensors](supported-sensors.html)
- [Grabbing your own RGB-D datasets](tutorial-grabbing-3dcamera-dataset.html)
- [3D point clouds from RGB-D observations](tutorial-rgbd-point-clouds.html):
  the meaning of the calibration parameters, and how point clouds are built.
- [rawlog-grabber](page_app_rawlog-grabber.html), to record Kinect data
  together with other sensors.
- mrpt::hwdrivers::CKinect, mrpt::obs::CObservation3DRangeScan
