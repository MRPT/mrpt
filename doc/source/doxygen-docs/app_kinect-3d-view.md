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
the current directory, the camera calibration and sensor parameters are loaded
from its `[KINECT]` section (see mrpt::hwdrivers::CKinect); otherwise, default
parameters are used.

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
- [rawlog-grabber](page_app_rawlog-grabber.html), to record Kinect data
  together with other sensors.
- mrpt::hwdrivers::CKinect, mrpt::obs::CObservation3DRangeScan
