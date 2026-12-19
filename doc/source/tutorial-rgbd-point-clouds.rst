.. _tutorial-rgbd-point-clouds:

===========================================================================
3D point clouds from RGB-D observations
===========================================================================

Depth and RGB-D cameras (Kinect, OpenNI2-compatible cameras, MYNT EYE, the
TUM RGB-D datasets, simulators...) are represented in MRPT by
`mrpt::obs::CObservation3DRangeScan <class_mrpt_obs_CObservation3DRangeScan.html>`_
observations. This page explains the data stored in these observations, their
calibration parameters, the exact (un)projection equations implemented in
MRPT, and the APIs to turn a depth image into a 3D point cloud: in the
observation itself, in a points map (with or without colors), in a 3D
visualization object, or in a PCL cloud.

.. contents:: :local:

1. Data in a ``CObservation3DRangeScan``
==========================================

An observation may contain any combination of these data. The ``has*`` flags
tell which ones hold valid data:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Fields
     - Contents
   * - ``hasRangeImage``, ``rangeImage``
     - The depth image, as a matrix of ``uint16_t`` (``mrpt::math::CMatrix_u16``)
       indexed as ``rangeImage(row, col)``. A value of ``0`` means "no
       measurement" for that pixel.
   * - ``rangeUnits``
     - Meters per unit of ``rangeImage`` (default: ``0.001``, i.e.
       millimeters).
   * - ``range_is_depth``
     - ``true`` (default): values are depths, that is, distances along the
       camera optical axis. ``false``: values are ranges, that is, Euclidean
       distances along each pixel ray. See the figure below.
   * - ``rangeImageOtherLayers``
     - Additional depth images, by name, for sensors with several returns
       per pixel.
   * - ``hasIntensityImage``, ``intensityImage``, ``intensityImageChannel``
     - The intensity image (`mrpt::img::CImage <class_mrpt_img_CImage.html>`_),
       either color or grayscale, and whether it comes from the visible
       (``CH_VISIBLE``) or the infrared (``CH_IR``) channel. Its resolution
       may differ from that of the depth image.
   * - ``hasConfidenceImage``, ``confidenceImage``
     - Optional per-pixel confidence (0 to 255), not used to build point
       clouds.
   * - ``hasPoints3D``, ``points3D_x``, ``points3D_y``, ``points3D_z``
     - A 3D point cloud, in meters, in the depth camera frame (section 2.1).
       A point at ``(0,0,0)`` is considered invalid.
   * - ``points3D_idxs_x``, ``points3D_idxs_y``
     - The column and row of the depth pixel of each 3D point.
   * - ``cameraParams``, ``cameraParamsIntensity``, ``relativePoseIntensityWRTDepth``
     - The calibration of the depth and intensity cameras (section 2).
   * - ``sensorPose``
     - The 6D pose of the depth camera on the robot.
   * - ``maxRange``
     - The nominal maximum range of the sensor, used by ``convertTo2DScan()``,
       3D occupancy grids, and range image visualization. Point clouds are not
       clipped with it: use the range filters of section 4 instead.

.. image:: images/rgbd_depth_vs_range.png
   :alt: Depth versus range of a pixel, in a top view of the camera

Drivers such as ``CKinect`` and ``COpenNI2Sensor`` can compute the point cloud
while grabbing (option ``grab_3D_points``, enabled by default). Disabling it
saves CPU time and storage, since point clouds can be generated at any later
time from the depth image. Datasets often store the images of these
observations in external files: they are loaded on demand
(``unprojectInto()`` does it automatically), and ``unload()`` frees that
memory once an observation has been processed.

2. Frames of reference and calibration
========================================

2.1. Frames of reference
--------------------------

.. image:: images/CObservation3DRangeScan_figRefSystem.png
   :alt: Frames of reference of CObservation3DRangeScan

Three frames are involved:

- **Depth camera** (:math:`x', y', z'` in the figure): the frame of all 3D
  points of the observation, with its origin at the optical center of the
  depth camera and **+X forward** (along the optical axis), **+Y to the left**,
  and **+Z up**. This is the usual convention for robot and sensor frames in
  MRPT, but not the one of computer vision.
- **Intensity camera** (:math:`x'', y'', z''`): the frame of the RGB (or IR)
  camera, with the usual optical axes of computer vision: **+Z forward**,
  **+X right**, and **+Y down**. ``relativePoseIntensityWRTDepth`` is the pose
  of this frame with respect to the depth camera frame.
- **Robot**: ``sensorPose`` is the pose of the depth camera frame with respect
  to the robot (or vehicle) frame.

Even if both cameras are at the same place, ``relativePoseIntensityWRTDepth``
is not the identity, due to the different axes conventions. Its default value,
:math:`(x,y,z,\textrm{yaw},\textrm{pitch},\textrm{roll})=(0,0,0,-90^\circ,0,-90^\circ)`,
is exactly that rotation, and means "both cameras coincide", which can be
tested with ``doDepthAndIntensityCamerasCoincide()``. That rotation maps the
optical axes into the depth camera ones:
:math:`z_{opt} \rightarrow +X`, :math:`x_{opt} \rightarrow -Y`, and
:math:`y_{opt} \rightarrow -Z`.

2.2. Calibration parameters
-----------------------------

Accurate point clouds require **three pieces of calibration**:

1. ``cameraParams``: the intrinsic parameters of the depth camera.
2. ``cameraParamsIntensity``: the intrinsic parameters of the intensity camera
   (only used to assign colors to points).
3. ``relativePoseIntensityWRTDepth``: the relative pose between both cameras
   (only used to assign colors to points).

Both intrinsic parameter sets are `mrpt::img::TCamera <class_mrpt_img_TCamera.html>`_
objects, which hold:

- The image resolution: ``ncols`` and ``nrows``. ``cameraParams`` must match
  the size of ``rangeImage``, or ``unprojectInto()`` throws an exception. If
  you downscale the images, update the parameters with
  ``TCamera::scaleToResolution()``.
- The focal lengths and principal point, in pixels: ``fx()``, ``fy()``,
  ``cx()``, ``cy()``, set at once with ``setIntrinsicParamsFromValues()``.
- The lens distortion model, ``distortion``: ``none`` (default),
  ``plumb_bob`` (the radial-tangential model of OpenCV, with coefficients
  :math:`k_1, k_2, p_1, p_2, k_3` and optionally :math:`k_4, k_5, k_6`), or
  ``kannala_brandt`` (fisheye, with coefficients :math:`k_1, \dots, k_4`),
  and the coefficients in ``dist``. Use ``setDistortionPlumbBob()`` or
  ``setDistortionKannalaBrandt()`` to set both at once.

Drivers fill in all these fields in each observation from their configuration
files (for example, see `mrpt::hwdrivers::CKinect <class_mrpt_hwdrivers_CKinect.html>`_
and `mrpt::hwdrivers::COpenNI2Sensor <class_mrpt_hwdrivers_COpenNI2Sensor.html>`_),
so you only need to calibrate your sensor once with any standard tool (for
example, the OpenCV calibration functions or the ROS ``camera_calibration``
package) and write the results in those files. ``TCamera`` can be loaded from
an INI-like section with ``loadFromConfigFile()``, or from a camera
calibration YAML file as written by ROS ``camera_calibration`` with
``TCamera::FromYAML()``.

.. note::

   In INI-like sections, the ``dist`` coefficients are only used if the
   section also has a line ``distortion_model = plumb_bob`` (or
   ``kannala_brandt``). Calibration files written for older MRPT versions
   lack that line, so their lens distortion is silently ignored.

This snippet fills the calibration of an observation by hand, for example to
import a dataset from another format:

.. code-block:: cpp

   #include <mrpt/config/CConfigFileMemory.h>
   #include <mrpt/obs/CObservation3DRangeScan.h>

   void setCalibration(mrpt::obs::CObservation3DRangeScan& obs)
   {
     using namespace mrpt;  // for the _deg literal

     // Depth camera: resolution, (fx, fy, cx, cy), and distortion [k1 k2 p1 p2 k3]
     obs.cameraParams.ncols = 640;
     obs.cameraParams.nrows = 480;
     obs.cameraParams.setIntrinsicParamsFromValues(575.0, 575.0, 319.5, 239.5);
     obs.cameraParams.setDistortionPlumbBob(-0.05, 0.02, 0.0, 0.0, 0.0);

     // Intensity (RGB) camera, here loaded from an INI-like configuration block:
     const mrpt::config::CConfigFileMemory cfg(R"(
   [RGB_CAMERA]
   resolution = [640 480]
   fx = 525.0
   fy = 525.0
   cx = 319.5
   cy = 239.5
   distortion_model = plumb_bob
   dist = [0.06 -0.12 0 0 0]
   )");
     obs.cameraParamsIntensity.loadFromConfigFile("RGB_CAMERA", cfg);

     // RGB camera 2.5 cm to the right (-Y) of the depth camera. The angles
     // rotate the depth camera axes into the optical axes of the RGB camera.
     obs.relativePoseIntensityWRTDepth =
         mrpt::poses::CPose3D(0.0, -0.025, 0.0, -90.0_deg, 0.0_deg, -90.0_deg);

     // Pose of the depth camera on the robot: 0.2 m ahead, 0.5 m high.
     obs.sensorPose = mrpt::poses::CPose3D(0.2, 0.0, 0.5, 0.0_deg, 0.0_deg, 0.0_deg);
   }

Stereo calibration tools give the pose :math:`T_{LR}` of the RGB camera with
respect to the depth (IR) camera with optical axes for both cameras. Compose
it with the axes change to obtain ``relativePoseIntensityWRTDepth``
(``CKinect`` and ``COpenNI2Sensor`` do exactly this with the
``pose_quaternion`` of their ``[<SECTION>_LEFT2RIGHT_POSE]`` configuration
section):

.. code-block:: cpp

   // T_LR: pose of the RGB camera wrt the depth (IR) camera, both with optical
   // axes (+Z forward, +X right, +Y down), as given by stereo calibration tools.
   mrpt::poses::CPose3D stereoToRelativePose(const mrpt::poses::CPose3D& T_LR)
   {
     using namespace mrpt;  // for the _deg literal
     return mrpt::poses::CPose3D(0, 0, 0, -90.0_deg, 0.0_deg, -90.0_deg) + T_LR;
   }

.. _rgbd-unprojection-equations:

3. Unprojection equations
==========================

This section describes what
``CObservation3DRangeScan::unprojectInto()`` computes for each pixel.

3.1. From depth pixels to 3D points
-------------------------------------

Let :math:`D(r,c)` be the value of the depth image at row :math:`r` and column
:math:`c`, with :math:`D(r,c)=0` for pixels without measurement, and
:math:`d = s \, D(r,c)` its metric value, with :math:`s` = ``rangeUnits``.
Let :math:`f_x, f_y, c_x, c_y` be the intrinsic parameters in ``cameraParams``
(pixel centers have integer coordinates).

First, the pixel is converted into **normalized image coordinates**, that is,
the intersection of its ray with the plane at unit distance in front of the
camera:

.. math::

   x_d = \frac{c - c_x}{f_x}, \qquad y_d = \frac{r - c_y}{f_y}

Next, **lens distortion** is removed: the undistorted coordinates
:math:`(x, y)` are the solution of :math:`(x_d, y_d) = \mathbf{g}(x, y)`, with
:math:`\mathbf{g}` the distortion function of ``cameraParams.distortion``.
For ``none``, :math:`\mathbf{g}` is the identity and :math:`(x,y)=(x_d,y_d)`.
For ``plumb_bob``, with :math:`\rho^2 = x^2+y^2`:

.. math::

   \mathbf{g}(x,y) = \frac{1 + k_1 \rho^2 + k_2 \rho^4 + k_3 \rho^6}{1 + k_4 \rho^2 + k_5 \rho^4 + k_6 \rho^6}
   \begin{pmatrix} x \\ y \end{pmatrix} +
   \begin{pmatrix} 2 p_1 x y + p_2 (\rho^2 + 2 x^2) \\ p_1 (\rho^2 + 2 y^2) + 2 p_2 x y \end{pmatrix}

For ``kannala_brandt``,
:math:`\mathbf{g}(x,y) = \frac{\theta_d}{\rho} (x, y)`, with
:math:`\theta = \arctan \rho` and
:math:`\theta_d = \theta (1 + k_1 \theta^2 + k_2 \theta^4 + k_3 \theta^6 + k_4 \theta^8)`.
These functions have no closed-form inverse, so it is computed numerically
(fixed-point iterations for ``plumb_bob``, Newton-Raphson for
``kannala_brandt``).

The ray of the pixel is :math:`(x, y, 1)` in the optical frame of the depth
camera, that is, :math:`(1, -x, -y)` in the depth camera frame (+X forward,
+Y left, +Z up). The 3D point lies on this ray. If ``range_is_depth`` is
``true``, :math:`d` is its depth (its :math:`X` coordinate):

.. math::

   \begin{pmatrix} X \\ Y \\ Z \end{pmatrix} = d \begin{pmatrix} 1 \\ -x \\ -y \end{pmatrix}

If ``range_is_depth`` is ``false``, :math:`d` is its distance to the camera
center:

.. math::

   \begin{pmatrix} X \\ Y \\ Z \end{pmatrix} = \frac{d}{\sqrt{1 + x^2 + y^2}} \begin{pmatrix} 1 \\ -x \\ -y \end{pmatrix}

In the common case of depth images without distortion, these reduce to:

.. math::

   X = d, \qquad Y = d \, \frac{c_x - c}{f_x}, \qquad Z = d \, \frac{c_y - r}{f_y}

In practice, the vector :math:`(1, -x, -y)` of each pixel (normalized if
``range_is_depth`` is ``false``) is computed only once for each combination of
``cameraParams``, ``sensorPose`` and ``range_is_depth``, and cached. Each point
is then just the product of a cached vector and :math:`d`, so taking the lens
distortion of the depth camera into account has no cost per observation.

3.2. Color of each point
--------------------------

If the target point cloud supports colors and the observation has an intensity
image, each 3D point :math:`\mathbf{p}` is projected into the intensity camera.
Let the rotation :math:`R` and translation :math:`\mathbf{t}` be those of
``relativePoseIntensityWRTDepth``, and :math:`f'_x, f'_y, c'_x, c'_y,
\mathbf{g}'` the intrinsics and distortion of ``cameraParamsIntensity``. The
point in the intensity camera frame is:

.. math::

   \mathbf{p}' = (x', y', z')^\top = R^\top \left( \mathbf{p} - \mathbf{t} \right)

and, if :math:`z' > 0`, its pixel coordinates are:

.. math::

   \begin{pmatrix} x'_d \\ y'_d \end{pmatrix} = \mathbf{g}'\left( \frac{x'}{z'}, \frac{y'}{z'} \right),
   \qquad u' = f'_x x'_d + c'_x, \qquad v' = f'_y y'_d + c'_y

The point takes the color of the pixel nearest to :math:`(u', v')` (the gray
level for grayscale images). Points behind the intensity camera or outside its
image are colored white, or marked as invalid if
``onlyPointsWithIntensityColor`` is set (section 4).

**Registered depth images.** Many drivers and datasets (for example, OpenNI2
cameras with depth-to-color registration, or the TUM RGB-D datasets) provide
depth images already warped into the intensity camera, so both cameras
coincide and share the same intrinsics. In that case,
``relativePoseIntensityWRTDepth`` must keep its default value (see section
2.1). If both images also have the same size, the color of each point is read
directly from the same pixel :math:`(r, c)` of the intensity image, without
any projection; otherwise, ``cameraParamsIntensity`` must hold the depth camera
intrinsics scaled to the intensity image resolution.

3.3. Robot and world frames
-----------------------------

Points are computed in the depth camera frame. Optionally, they are
transformed into the robot frame, :math:`\mathbf{p}_R = \mathbf{s} \oplus
\mathbf{p}`, with :math:`\mathbf{s}` = ``sensorPose``, and into the world
frame, :math:`\mathbf{p}_W = \mathbf{q} \oplus \mathbf{s} \oplus
\mathbf{p}`, with :math:`\mathbf{q}` the robot pose in the world. Section 4
explains how to request each frame.

4. Projection options
======================

``unprojectInto()`` takes two optional arguments. The first one,
`mrpt::obs::T3DPointsProjectionParams <struct_mrpt_obs_T3DPointsProjectionParams.html>`_,
controls the output:

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Field
     - Default
     - Meaning
   * - ``takeIntoAccountSensorPoseOnRobot``
     - ``false``
     - If ``true``, points are given in the robot frame (they are transformed
       with ``sensorPose``). Otherwise, in the depth camera frame.
   * - ``robotPoseInTheWorld``
     - none
     - If set, points are further transformed with this robot pose. Set
       ``takeIntoAccountSensorPoseOnRobot=true`` too to obtain world
       coordinates: otherwise, ``sensorPose`` is not applied.
   * - ``decimation``
     - ``1``
     - If :math:`N > 1`, the depth image is split into blocks of
       :math:`N \times N` pixels, and only one point is generated per block,
       from the minimum valid value of :math:`d` in the block, along the ray of
       its central pixel. The image width and height must be multiples of
       :math:`N`.
   * - ``MAKE_ORGANIZED``
     - ``false``
     - If ``true``, one point is generated for each pixel (or block), in row
       order, and invalid ones are set to :math:`(0,0,0)` (NaN for PCL clouds).
       Otherwise, invalid pixels are skipped.
   * - ``onlyPointsWithIntensityColor``
     - ``false``
     - If ``true``, points that do not project into the intensity image are
       marked as invalid (set to :math:`(0,0,0)`, not removed) instead of being
       colored white. Only applies to point clouds with colors.
   * - ``layer``
     - empty
     - The name of an entry in ``rangeImageOtherLayers`` to unproject instead
       of ``rangeImage``.
   * - ``USE_SSE2``
     - ``true``
     - Use the SSE2-optimized code, if the CPU supports it, the image width
       is a multiple of 8, and there is no decimation.

The second optional argument,
`mrpt::obs::TRangeImageFilterParams <struct_mrpt_obs_TRangeImageFilterParams.html>`_,
discards pixels by their range. Pixels with :math:`D(r,c)=0` are always
discarded.

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Field
     - Default
     - Meaning
   * - ``rangeMask_min``, ``rangeMask_max``
     - ``nullptr``
     - Pointers to matrices (``mrpt::math::CMatrixF``) of the size of the
       depth image, with the minimum and maximum valid range of each pixel,
       in meters. A ``0`` entry disables the check for that pixel.
   * - ``rangeCheckBetween``
     - ``true``
     - If both masks are given: ``true`` keeps points whose range is between
       both limits; ``false`` keeps those outside. A range equal to a limit
       counts as within the limits, except in the SSE2 code (``USE_SSE2``).
   * - ``mark_invalid_ranges``
     - ``false``
     - If ``true``, the pixels that do not pass the filter are set to ``0``
       in the observation ``rangeImage``.

For example, to keep only the points between two ranges, both included:

.. code-block:: cpp

   #include <mrpt/maps/CSimplePointsMap.h>
   #include <mrpt/math/CMatrixF.h>
   #include <mrpt/obs/CObservation3DRangeScan.h>

   void unprojectBetween(
       mrpt::obs::CObservation3DRangeScan& obs, float minRange, float maxRange,
       mrpt::maps::CSimplePointsMap& out)
   {
     obs.load();  // in case the range image is stored externally
     const auto H = obs.rangeImage.rows();
     const auto W = obs.rangeImage.cols();
     mrpt::math::CMatrixF minMask(H, W);
     mrpt::math::CMatrixF maxMask(H, W);
     minMask.fill(minRange);  // meters; 0 would disable the check for a pixel
     maxMask.fill(maxRange);

     mrpt::obs::TRangeImageFilterParams fp;
     fp.rangeMask_min = &minMask;
     fp.rangeMask_max = &maxMask;

     mrpt::obs::T3DPointsProjectionParams pp;
     pp.USE_SSE2 = false;  // the SSE2 code excludes ranges equal to a limit

     obs.unprojectInto(out, pp, fp);
   }

5. Generating point clouds
===========================

``CObservation3DRangeScan::unprojectInto()`` is a template that writes the
point cloud into any container supported by
`mrpt::viz::PointCloudAdapter <group_mrpt_adapters_grp.html>`_: the observation
itself, any points map, the point cloud classes of ``mrpt::viz``, and some
PCL clouds. The output container is resized, so its previous contents are
lost. Colors are only computed if the container can store them.

After each call, ``points3D_idxs_x[i]`` and ``points3D_idxs_y[i]`` of the
observation hold the column and row of the depth pixel of the ``i``-th output
point (if ``MAKE_ORGANIZED`` is not set), which is handy to map points back to
image pixels.

.. note::

   When the target is another container, ``points3D_x``, ``points3D_y`` and
   ``points3D_z`` of the observation are resized to the number of pixels (or
   blocks, with ``decimation``), while the index arrays above are resized to
   the number of output points.
   If the observation already holds a point cloud (``hasPoints3D``), this
   leaves it inconsistent (e.g. serializing it fails): unproject a copy of the
   observation instead.

5.1. Into the observation itself
----------------------------------

Unprojecting an observation into itself fills ``points3D_x``,
``points3D_y`` and ``points3D_z``, and sets ``hasPoints3D``. This complete
program builds a synthetic depth image of a wall 2 m away and unprojects it:

.. code-block:: cpp

   #include <mrpt/obs/CObservation3DRangeScan.h>

   #include <iostream>

   int main()
   {
     mrpt::obs::CObservation3DRangeScan obs;

     // Depth camera intrinsics (an ideal pinhole, without lens distortion):
     obs.cameraParams.ncols = 640;
     obs.cameraParams.nrows = 480;
     obs.cameraParams.setIntrinsicParamsFromValues(525.0, 525.0, 319.5, 239.5);

     // A synthetic depth image: a wall 2 m in front of the camera.
     obs.hasRangeImage = true;
     obs.range_is_depth = true;
     obs.rangeUnits = 0.001f;  // each unit in rangeImage is 1 mm
     obs.rangeImage_setSize(480, 640);
     obs.rangeImage.fill(2000);
     obs.rangeImage(0, 0) = 0;  // 0 means "no measurement" for this pixel

     // Unproject into the observation itself (fills points3D_*):
     obs.unprojectInto(obs);

     std::cout << "hasPoints3D: " << obs.hasPoints3D << ", points: " << obs.points3D_x.size()
               << "\n";
     for (size_t i : {size_t(0), obs.points3D_x.size() - 1})
     {
       std::cout << "pixel (row=" << obs.points3D_idxs_y[i] << ", col=" << obs.points3D_idxs_x[i]
                 << ") -> (" << obs.points3D_x[i] << ", " << obs.points3D_y[i] << ", "
                 << obs.points3D_z[i] << ")\n";
     }
   }

Its output (link it against ``mrpt::mrpt_obs``) is below. The invalid pixel
:math:`(0,0)` is skipped, and the coordinates follow the equations of
section 3.1, for example :math:`Y = 2 \cdot (319.5 - 1) / 525 = 1.21333`:

.. code-block:: text

   hasPoints3D: 1, points: 307199
   pixel (row=0, col=1) -> (2, 1.21333, 0.912381)
   pixel (row=479, col=639) -> (2, -1.21714, -0.912381)

5.2. Into points maps
-----------------------

Any `mrpt::maps::CPointsMap <class_mrpt_maps_CPointsMap.html>`_ can be the
target. Use `mrpt::maps::CSimplePointsMap <class_mrpt_maps_CSimplePointsMap.html>`_
for XYZ points, and a
`mrpt::maps::CGenericPointsMap <class_mrpt_maps_CGenericPointsMap.html>`_
with the RGB color fields registered (``color_r``, ``color_g``, ``color_b``
as ``uint8_t``, or ``color_rf``, ``color_gf``, ``color_bf`` as ``float``) for
colored points:

.. code-block:: cpp

   #include <mrpt/maps/CGenericPointsMap.h>
   #include <mrpt/maps/CSimplePointsMap.h>
   #include <mrpt/obs/CObservation3DRangeScan.h>

   #include <iostream>

   using mrpt::maps::CGenericPointsMap;
   using mrpt::maps::CPointsMap;
   using mrpt::maps::CSimplePointsMap;
   using mrpt::obs::CObservation3DRangeScan;
   using mrpt::obs::T3DPointsProjectionParams;

   // A points map whose points also have an RGB color:
   CGenericPointsMap makeColoredPointsMap()
   {
     CGenericPointsMap m;
     m.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Ru8);  // "color_r"
     m.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Gu8);  // "color_g"
     m.registerField_uint8(CPointsMap::POINT_FIELD_COLOR_Bu8);  // "color_b"
     return m;
   }

   void toPointsMaps(const CObservation3DRangeScan& obsIn)
   {
     // Unprojecting into another container may modify the observation's own
     // point arrays (see the note above), so work on a copy:
     CObservation3DRangeScan obs = obsIn;

     T3DPointsProjectionParams pp;
     pp.takeIntoAccountSensorPoseOnRobot = true;  // in the robot frame

     // XYZ only:
     CSimplePointsMap xyz;
     obs.unprojectInto(xyz, pp);

     // XYZ and RGB, taken from the intensity image:
     CGenericPointsMap xyzrgb = makeColoredPointsMap();
     obs.unprojectInto(xyzrgb, pp);

     if (xyzrgb.empty())
     {
       return;  // e.g. the observation had no range image
     }
     const auto i = xyzrgb.size() / 2;
     std::cout << "XYZ: " << xyz.size() << " points. XYZRGB: " << xyzrgb.size()
               << " points, the middle one has color_r="
               << int(xyzrgb.getPointField_uint8(i, CPointsMap::POINT_FIELD_COLOR_Ru8)) << "\n";
   }

5.3. Building a map from many observations
--------------------------------------------

Since ``unprojectInto()`` replaces the contents of its target, accumulate
observations by unprojecting each one directly in world coordinates into a
temporary map, then appending it to the global map. ``operator+=`` (or
``insertAnotherMap()``) also copies all per-point fields, such as colors:

.. code-block:: cpp

   void addToGlobalMap(
       CObservation3DRangeScan& obs, const mrpt::poses::CPose3D& robotPose,
       CGenericPointsMap& globalMap)
   {
     T3DPointsProjectionParams pp;
     pp.takeIntoAccountSensorPoseOnRobot = true;
     pp.robotPoseInTheWorld = robotPose;

     CGenericPointsMap scan = makeColoredPointsMap();
     obs.unprojectInto(scan, pp);  // replaces the contents of "scan"
     globalMap += scan;            // appends the points, and their colors
   }

Alternatively, the generic ``CMetricMap::insertObservation()`` method inserts
an observation at a given robot pose, but it only takes XYZ coordinates (use it
with ``CSimplePointsMap``), and it reads them from ``points3D_*``: if the
observation has no 3D points yet, nothing is inserted. Also note that, by
default, ``insertionOptions.minDistBetweenLaserPoints`` (0.02 m) skips each
point closer than that to the previously inserted one, which may drop most of
the points of a dense cloud (set it to 0 to keep all of them):

.. code-block:: cpp

   void insertIntoMap(
       CObservation3DRangeScan& obs, const mrpt::poses::CPose3D& robotPose,
       CSimplePointsMap& globalMap)
   {
     if (!obs.hasPoints3D)
     {
       obs.unprojectInto(obs);  // insertObservation() uses obs.points3D_*
     }
     globalMap.insertObservation(obs, robotPose);
   }

See :ref:`tutorial-mrpt-maps-model` and `Maps and observations compatibility
matrices <page_maps_observations.html>`_ for the general design of maps and
observations.

5.4. For visualization
------------------------

`mrpt::viz::CPointCloud <class_mrpt_viz_CPointCloud.html>`_ (XYZ) and
`mrpt::viz::CPointCloudColoured <class_mrpt_viz_CPointCloudColoured.html>`_
(XYZ and RGB) can also be filled directly. For 3D views, it is cheaper to keep
the points in the sensor frame and set the pose of the visual object instead:

.. code-block:: cpp

   #include <mrpt/obs/CObservation3DRangeScan.h>
   #include <mrpt/viz/CPointCloud.h>
   #include <mrpt/viz/CPointCloudColoured.h>

   mrpt::viz::CPointCloudColoured::Ptr makeColoredCloud(
       mrpt::obs::CObservation3DRangeScan& obs, const mrpt::poses::CPose3D& robotPose)
   {
     auto glPts = mrpt::viz::CPointCloudColoured::Create();
     obs.unprojectInto(*glPts);  // local coordinates, colors from the RGB image
     glPts->setPose(robotPose + obs.sensorPose);
     glPts->setPointSize(2.0f);
     return glPts;
   }

   mrpt::viz::CPointCloud::Ptr makeCloud(mrpt::obs::CObservation3DRangeScan& obs)
   {
     auto glPts = mrpt::viz::CPointCloud::Create();
     mrpt::obs::T3DPointsProjectionParams pp;
     pp.takeIntoAccountSensorPoseOnRobot = true;
     pp.decimation = 4;  // one point per 4x4 pixel block
     obs.unprojectInto(*glPts, pp);
     return glPts;
   }

Insert these objects into a ``mrpt::viz::Scene`` to display them (see the
`3D scenes tutorial <page_tutorial_3D_scenes.html>`_). Alternatively,
``mrpt::obs::obs_to_viz()`` (declared in ``<mrpt/obs/customizable_obs_viz.h>``,
in the mrpt-maps library) builds a complete visualization of any observation,
including the sensor pose, with points colored by a configurable field (by
default, their height). It is what :ref:`app_RawLogViewer` uses.

5.5. PCL point clouds
-----------------------

The header ``<mrpt/maps/PCL_adapters.h>``, which requires the PCL headers in
the include path, lets ``unprojectInto()`` write ``pcl::PointCloud<pcl::PointXYZRGBA>``
clouds. For XYZ clouds, go through a points map and
``CPointsMap::getPCLPointCloud()``. If PCL headers are included before MRPT
ones, ``CPointsMap::savePCDFile()`` is available too:

.. code-block:: cpp

   #include <pcl/io/pcd_io.h>  // before MRPT headers, to enable savePCDFile()
   //
   #include <mrpt/maps/CSimplePointsMap.h>
   #include <mrpt/maps/PCL_adapters.h>  // needs PCL headers in the include path
   #include <mrpt/obs/CObservation3DRangeScan.h>

   #include <iostream>

   void toPCL(mrpt::obs::CObservation3DRangeScan& obs)
   {
     // Organized XYZ+RGBA cloud: one point per depth pixel, NaN if invalid.
     pcl::PointCloud<pcl::PointXYZRGBA> cloudRGBA;
     mrpt::obs::T3DPointsProjectionParams pp;
     pp.MAKE_ORGANIZED = true;
     obs.unprojectInto(cloudRGBA, pp);

     // XYZ cloud, through a points map:
     mrpt::maps::CSimplePointsMap pts;
     obs.unprojectInto(pts);
     pcl::PointCloud<pcl::PointXYZ> cloudXYZ;
     pts.getPCLPointCloud(cloudXYZ);
     // ...or save it as a PCD file:
     if (!pts.savePCDFile("cloud.pcd"))
     {
       std::cerr << "Error saving cloud.pcd\n";
     }
   }

Two caveats: the coordinates follow the MRPT depth camera frame (+X forward),
not the optical frame (+Z forward) used by many PCL and ROS tools; and
unorganized clouds written by ``unprojectInto()`` keep their ``width`` and
``height`` unchanged, so set ``cloud.width = cloud.size()`` and
``cloud.height = 1`` before using them with PCL algorithms.

5.6. Other conversions
------------------------

- ``CObservation3DRangeScan::convertTo2DScan()`` converts the depth image into
  a 2D laser-like scan (`mrpt::obs::CObservation2DRangeScan <class_mrpt_obs_CObservation2DRangeScan.html>`_),
  keeping the closest obstacle within a vertical field of view, as set in
  `mrpt::obs::T3DPointsTo2DScanParams <struct_mrpt_obs_T3DPointsTo2DScanParams.html>`_.
  See the example `hwdrivers_kinect_to_2d_scan_example <page_hwdrivers_kinect_to_2d_scan_example.html>`_.
- The constructor of `mrpt::obs::CObservationPointCloud <class_mrpt_obs_CObservationPointCloud.html>`_
  from a ``CObservation3DRangeScan`` copies its ``points3D_*`` (unproject the
  observation into itself first) into a ``CSimplePointsMap``, in the robot
  frame, with the same ``minDistBetweenLaserPoints`` filtering as
  ``insertObservation()``.

6. Tools and examples
======================

- ``rawlog-edit --generate-3d-pointclouds -i in.rawlog -o out.rawlog``
  unprojects all the 3D observations of a dataset into themselves. See
  `rawlog-edit <page_app_rawlog-edit.html>`_.
- :ref:`app_RawLogViewer` shows the depth and intensity images and the point
  cloud of each observation.
- `kinect-3d-view <page_app_kinect-3d-view.html>`_: live colored point clouds
  from a Kinect v1.
- :ref:`tutorial-grabbing-3dcamera-dataset` explains how to record your own
  datasets with `rawlog-grabber <page_app_rawlog-grabber.html>`_.
- Examples:

  - `hwdrivers_kinect_online_offline_example <page_hwdrivers_kinect_online_offline_example.html>`_:
    colored point clouds from a live Kinect or from a dataset.
  - `hwdrivers_openni2_driver_demo <page_hwdrivers_openni2_driver_demo.html>`_:
    the same, for OpenNI2 cameras.
  - `gui_depth_camera_distortion <page_gui_depth_camera_distortion.html>`_:
    an interactive GUI to explore the effect of the intrinsic and distortion
    parameters of the depth camera on the point cloud.
  - `rgbd_dataset2rawlog <page_rgbd_dataset2rawlog.html>`_: imports a TUM
    RGB-D dataset sequence, with registered depth images, into a rawlog.
  - `hwdrivers_mynteye_icp <page_hwdrivers_mynteye_icp.html>`_: ICP alignment
    of the point clouds of a MYNT EYE depth camera.

- :ref:`supported-sensors` lists the depth cameras with MRPT drivers.
