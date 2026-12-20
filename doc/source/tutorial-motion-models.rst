.. _tutorial-motion-models:

===========================================================================
Probabilistic motion models
===========================================================================

Localization, SLAM and other data fusion methods need to model the
uncertainty of the robot pose increments in SE(2) or SE(3), typically measured
by odometry. Particle filters (e.g. Monte Carlo localization, like the
well-known ``amcl``) propagate each pose sample with a sample of the motion
model, used as proposal distribution. Kalman filters and factor graphs need
instead a parametric distribution of the increment, typically a multivariate
Gaussian, defined by a mean pose and a covariance matrix.

MRPT implements two motion models for SE(2) increments, in
`mrpt::obs::CActionRobotMovement2D <class_mrpt_obs_CActionRobotMovement2D.html>`_,
and one for SE(3) increments, in
`mrpt::obs::CActionRobotMovement3D <class_mrpt_obs_CActionRobotMovement3D.html>`_.

This video compares pose samples propagated with the **Gaussian** (left) and
**Thrun's sample-based** (right) motion models:

.. raw:: html

    <center>
    <video controls autoplay muted loop src="https://mrpt.github.io/imgs/motion_model_mmGauss.mp4" type="video/mp4" style="width: 49%;"></video>
    <video controls autoplay muted loop src="https://mrpt.github.io/imgs/motion_model_mmThrun.mp4" type="video/mp4" style="width: 49%;"></video>
    </center>

.. contents:: :local:

1. C++ API
============

The model and its parameters are selected in a
`TMotionModelOptions <struct_mrpt_obs_CActionRobotMovement2D_TMotionModelOptions.html>`_
structure, then ``computeFromOdometry()`` builds the probability density
function (PDF) of the increment, stored in the field ``poseChange``:

.. code-block:: cpp

    #include <mrpt/obs/CActionRobotMovement2D.h>

    using namespace mrpt::literals;  // _deg

    // Select the motion model and its parameters:
    mrpt::obs::CActionRobotMovement2D::TMotionModelOptions opts;
    opts.modelSelection = mrpt::obs::CActionRobotMovement2D::mmThrun;
    opts.thrunModel.alfa3_trans_trans = 0.10f;

    // The odometry pose increment, in the frame of the previous pose:
    const mrpt::poses::CPose2D odoIncrement(0.20, 0.05, 1.2_deg);

    // Build the probability distribution (PDF) of the pose increment:
    mrpt::obs::CActionRobotMovement2D act;
    act.computeFromOdometry(odoIncrement, opts);

    // e.g. draw one sample of the increment, and compose it with a particle:
    mrpt::poses::CPose2D sample;
    act.drawSingleSample(sample);
    const mrpt::poses::CPose2D particle(1.0, 2.0, 0.0);
    const mrpt::poses::CPose2D newParticle = particle + sample;

- With ``mmGaussian`` (the default), ``poseChange`` is a
  ``CPosePDFGaussian``. With ``mmThrun``, it is a ``CPosePDFParticles`` with
  ``thrunModel.nParticlesCount`` samples (300 by default), while
  ``drawSingleSample()`` draws new samples from the model each time.
  ``prepareFastDrawSingleSamples()`` and ``fastDrawSingleSample()`` are faster
  alternatives to draw many samples.
- ``computeFromEncoders()`` computes the odometry increment of a
  differential-drive robot from the ticks of its two wheel encoders (if
  ``hasEncodersInfo`` is true), then calls ``computeFromOdometry()`` with the
  last used options.
- `CActionRobotMovement3D <class_mrpt_obs_CActionRobotMovement3D.html>`_ has
  the same ``computeFromOdometry()`` method for ``CPose3D`` increments, and
  always stores a ``CPose3DPDFGaussian``.

The example `obs_motion_model_demo <page_obs_motion_model_demo.html>`_ shows
the uncertainty of both SE(2) models along the odometry of a dataset, and the
"Motion model" panel of :ref:`app_RawLogViewer` previews samples of the models
and changes them for the odometry increments of a dataset.

2. Gaussian model for planar motion
=====================================

.. note::

    This model is used for SE(2) pose increments when
    ``opts.modelSelection = CActionRobotMovement2D::mmGaussian``.

The odometry reading is the incremental change in the 2D robot pose, in the
frame of the previous pose:

.. math::

   \mathbf{u} = \left( \Delta^{odo}_x ~ \Delta^{odo}_y ~ \Delta^{odo}_\phi \right)^\top

.. image:: images/motion_model_gauss.png
  :alt: Gaussian motion model (variables)

The model of :cite:`eliazar2004learning` relates the prior robot pose
:math:`\left( x ~ y ~ \phi \right)` and the new pose
:math:`\left( x' ~ y' ~ \phi' \right)` through the heading at the middle of the
motion:

.. math::

   \left(
    \begin{array}{c}
    x' \\ y' \\ \phi'
    \end{array}
    \right)
    =
    \left(
    \begin{array}{c}
    x \\ y \\ \phi
    \end{array}
    \right)
    +
    \left(
    \begin{array}{ccc}
    \cos(\phi+\frac{\Delta^{odo}_\phi}{2}) & -\sin(\phi+\frac{\Delta^{odo}_\phi}{2}) & 0  \\
    \sin(\phi+\frac{\Delta^{odo}_\phi}{2}) & \cos(\phi+\frac{\Delta^{odo}_\phi}{2}) &  0  \\
    0 & 0 & 1
    \end{array}
    \right)
    \mathbf{u}

The PDF of the increment is obtained for a prior pose at the origin, so it can
be later composed with any prior pose (e.g. each particle in a particle
filter). In that case, the transformation above becomes
:math:`\mathbf{H} \mathbf{u}`, with:

.. math::

   \mathbf{H} =
    \left(
    \begin{array}{ccc}
    c & -s & 0 \\
    s & c & 0  \\
    0 &  0 & 1
    \end{array}
    \right),
    \quad
    c = \cos \frac{\Delta^{odo}_\phi}{2},
    \quad
    s = \sin \frac{\Delta^{odo}_\phi}{2}

The errors in the three components of the odometry reading are modeled as
independent and zero-mean Gaussian, with a covariance
:math:`\mathbf{\Sigma} = \operatorname{diag}(\sigma^2_{\Delta^{odo}_x}, \sigma^2_{\Delta^{odo}_y}, \sigma^2_{\Delta^{odo}_\phi})`
whose standard deviations grow with the traveled distance
:math:`d = \sqrt{ (\Delta^{odo}_x)^2 + (\Delta^{odo}_y)^2 }` and rotation:

.. math::

   \begin{array}{l}
    \sigma_{\Delta^{odo}_x} = \sigma_{\Delta^{odo}_y} = \sigma^{min}_{xy} + \alpha_1 d + \alpha_2 | \Delta^{odo}_\phi | \\
    \sigma_{\Delta^{odo}_\phi} = \sigma^{min}_{\phi} + \alpha_3 d + \alpha_4 | \Delta^{odo}_\phi |
    \end{array}

The mean of the resulting Gaussian is the odometry increment :math:`\mathbf{u}`
itself, and its covariance is obtained by linearizing
:math:`\mathbf{H} \mathbf{u}` with respect to :math:`\mathbf{u}`
(see :cite:`arras1998introduction` for this error propagation formula):

.. math::

   \mathbf{C} = \mathbf{J} \mathbf{\Sigma} \mathbf{J}^\top,
   \quad
   \mathbf{J} = \frac{\partial (\mathbf{H} \mathbf{u})}{\partial \mathbf{u}} =
    \left(
    \begin{array}{ccc}
    c & -s & -\frac{1}{2} (s \Delta^{odo}_x + c \Delta^{odo}_y) \\
    s & c & \frac{1}{2} (c \Delta^{odo}_x - s \Delta^{odo}_y) \\
    0 &  0 & 1
    \end{array}
    \right)

The parameters are in ``opts.gaussianModel``, in SI units (meters, radians):

.. list-table::
   :header-rows: 1
   :widths: 15 25 60

   * - Parameter
     - C++ field
     - Default
   * - :math:`\alpha_1`
     - ``a1``
     - 0.01 m/m
   * - :math:`\alpha_2`
     - ``a2``
     - 0.001 m/deg (stored in m/rad)
   * - :math:`\alpha_3`
     - ``a3``
     - 1 deg/m (stored in rad/m)
   * - :math:`\alpha_4`
     - ``a4``
     - 0.05 rad/rad
   * - :math:`\sigma^{min}_{xy}`
     - ``minStdXY``
     - 0.01 m
   * - :math:`\sigma^{min}_{\phi}`
     - ``minStdPHI``
     - 0.2 deg (stored in rad)

3. Sampling-based model for planar motion
===========================================

.. note::

    This model is used for SE(2) pose increments when
    ``opts.modelSelection = CActionRobotMovement2D::mmThrun``.

This model, from :cite:`thrun2005probabilistic`, decomposes the odometry
increment into a rotation towards the direction of motion, a translation, and a
final rotation:

.. math::

   \delta_{rot1} = \operatorname{atan2}(\Delta^{odo}_y, \Delta^{odo}_x),
   \quad
   \delta_{trans} = \sqrt{ (\Delta^{odo}_x)^2 + (\Delta^{odo}_y)^2 },
   \quad
   \delta_{rot2} = \Delta^{odo}_\phi - \delta_{rot1}

.. image:: images/motion_model_thrun.png
  :alt: Thrun's sampling-based motion model (variables)

Each sample perturbs these three variables with zero-mean Gaussian noise:

.. math::

   \begin{array}{l}
    \hat\delta_{rot1} =  \delta_{rot1} + \epsilon_{rot1}, ~~~~ \epsilon_{rot1} \sim \mathcal{N}(0, \sigma^2_{rot1}) \\
    \hat\delta_{trans} =  \delta_{trans} + \epsilon_{trans}, ~~~~ \epsilon_{trans} \sim \mathcal{N}(0, \sigma^2_{trans}) \\
    \hat\delta_{rot2} =  \delta_{rot2} + \epsilon_{rot2}, ~~~~ \epsilon_{rot2} \sim \mathcal{N}(0, \sigma^2_{rot2})
    \end{array}

The model in :cite:`thrun2005probabilistic` gives the variances of these noise
terms as weighted sums of squared motion components. MRPT uses instead these
linear models for the standard deviations:

.. math::

   \begin{array}{rcl}
    \sigma_{rot1} &=&  \alpha_1 |\delta_{rot1}| + \alpha_2 \delta_{trans} \\
    \sigma_{trans} &=&  \alpha_3 \delta_{trans} + \alpha_4 ( |\delta_{rot1}| + |\delta_{rot2}| ) \\
    \sigma_{rot2} &=&  \alpha_1 |\delta_{rot2}| + \alpha_2 \delta_{trans}
    \end{array}

The sample of the pose increment is then:

.. math::

   x' = \hat\delta_{trans} \cos \hat\delta_{rot1} + \epsilon_x,
   \quad
   y' = \hat\delta_{trans} \sin \hat\delta_{rot1} + \epsilon_y,
   \quad
   \phi' = \hat\delta_{rot1} + \hat\delta_{rot2} + \epsilon_\phi

where :math:`\epsilon_x, \epsilon_y \sim \mathcal{N}(0, \sigma^2_{xy})` and
:math:`\epsilon_\phi \sim \mathcal{N}(0, \sigma^2_{\phi})` are an additional
white noise, not in the original model, which prevents a null odometry
increment from leaving a set of particles exactly in place, which may lead to
particle filter degeneracy.

The parameters are in ``opts.thrunModel``:

.. list-table::
   :header-rows: 1
   :widths: 15 25 60

   * - Parameter
     - C++ field
     - Default
   * - :math:`\alpha_1`
     - ``alfa1_rot_rot``
     - 0.05 rad/rad
   * - :math:`\alpha_2`
     - ``alfa2_rot_trans``
     - 4 deg/m (stored in rad/m)
   * - :math:`\alpha_3`
     - ``alfa3_trans_trans``
     - 0.01 m/m
   * - :math:`\alpha_4`
     - ``alfa4_trans_rot``
     - 0.0001 m/deg (stored in m/rad)
   * - :math:`\sigma_{xy}`
     - ``additional_std_XY``
     - 0.001 m
   * - :math:`\sigma_{\phi}`
     - ``additional_std_phi``
     - 0.05 deg (stored in rad)
   * -
     - ``nParticlesCount``
     - 300 (samples stored in ``poseChange``)

Large values of :math:`\alpha_2` (a very large "slippage") lead to the typical
"banana-shaped" distribution of this model, here generated with
:ref:`app_RawLogViewer`:

.. image:: images/motion_model_rawlogviewer_example.png
  :alt: RawLogViewer screenshot showing a sampling-based motion model

4. Sampling-based model for 3D motion
=======================================

.. note::

    This model is used for SE(3) pose increments when
    ``opts.modelSelection = CActionRobotMovement3D::mm6DOF`` (the default).

This model, from :cite:`ballardini2012effective`, extends the previous one to
SE(3). The odometry increment :math:`(\Delta_x, \Delta_y, \Delta_z, \Delta_{yaw}, \Delta_{pitch}, \Delta_{roll})`
is decomposed into the direction of the translation (:math:`yaw_1`,
:math:`pitch_1`), its length, and the remaining rotations:

.. math::

   \begin{array}{l}
   yaw_1 = \operatorname{atan2}(\Delta_y, \Delta_x),
   \quad
   pitch_1 = \operatorname{atan2} \left( -\Delta_z, \sqrt{\Delta_x^2 + \Delta_y^2} \right),
   \quad
   trans = \sqrt{\Delta_x^2 + \Delta_y^2 + \Delta_z^2} \\
   yaw_2 = \Delta_{yaw} - yaw_1,
   \quad
   pitch_2 = \Delta_{pitch} - pitch_1,
   \quad
   roll = \Delta_{roll}
   \end{array}

(the minus sign in :math:`pitch_1` follows the MRPT convention, where a
positive pitch makes the local +X axis point downwards). Each of them is
perturbed with zero-mean Gaussian noise, with these standard deviations:

.. math::

   \begin{array}{rcl}
   \sigma_{yaw_1} &=& a_1 |yaw_1| + a_2 \, trans \\
   \sigma_{pitch_1} &=& a_3 |\Delta_z| \\
   \sigma_{trans} &=& a_4 \, trans + a_5 |yaw_2| + a_6 ( |roll| + |pitch_2| ) \\
   \sigma_{roll} &=& a_7 |roll| \\
   \sigma_{pitch_2} &=& a_8 |pitch_2| \\
   \sigma_{yaw_2} &=& a_9 |yaw_2| + a_{10} \, trans
   \end{array}

and each sample is:

.. math::

   \begin{array}{l}
   x' = \widehat{trans} \cos \widehat{pitch}_1 \cos \widehat{yaw}_1,
   \quad
   y' = \widehat{trans} \cos \widehat{pitch}_1 \sin \widehat{yaw}_1,
   \quad
   z' = -\widehat{trans} \sin \widehat{pitch}_1 \\
   yaw' = \widehat{yaw}_1 + \widehat{yaw}_2,
   \quad
   pitch' = \widehat{pitch}_1 + \widehat{pitch}_2,
   \quad
   roll' = \widehat{roll}
   \end{array}

plus an additional white noise of standard deviation ``additional_std_XYZ``
(default: 0.001 m) on each coordinate and ``additional_std_angle`` (default:
0.05 deg) on each angle. ``mm6DOFModel.nParticlesCount`` samples (300 by
default) are drawn, and ``poseChange`` stores their mean and covariance as a
``CPose3DPDFGaussian``.

.. note::

    The parameters :math:`a_1, \dots, a_{10}` (``opts.mm6DOFModel.a1`` to
    ``a10``) are 0 by default, so only the additional noise is applied unless
    they are set. Alternatively, ``mmGaussian`` builds a Gaussian whose mean is
    the odometry increment and whose covariance is diagonal, from
    ``additional_std_XYZ`` and ``additional_std_angle`` only.
