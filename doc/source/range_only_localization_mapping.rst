.. _ro_slam_solutions:

===========================================================================
Range-only localization and mapping
===========================================================================

Range-only (RO) sensors measure the distance to a set of identifiable beacons,
for example ultra-wide-band (UWB) or other radio transceivers, or acoustic
beacons. This page describes the MRPT solutions for:

- **Range-only SLAM**: the beacon positions are unknown and are estimated
  together with the robot path, with a Rao-Blackwellized particle filter (RBPF)
  and a beacon map whose elements are sums of Gaussians or sets of samples
  (sections 1 to 3).
- **Range-only localization**: the beacon positions are known, and only the
  robot pose is estimated, with a particle filter that can also estimate a
  time-varying bias for each beacon (section 4).

In all cases, each range comes with the ID of the beacon it was measured to,
so data association is assumed to be solved by the sensor.

.. contents:: :local:

1. The range-only problem
==========================

Each range :math:`z` is modeled as the Euclidean distance between the beacon
position :math:`\mathbf{b}` and the sensor position :math:`\mathbf{s}_t`, plus
Gaussian noise:

.. math::

   z_t = \lVert \mathbf{b} - \mathbf{s}_t \rVert + \epsilon, \quad
   \epsilon \sim \mathcal{N}(0, \sigma^2), \quad
   \mathbf{s}_t = \mathbf{x}_t \oplus \mathbf{d}

where :math:`\mathbf{x}_t` is the robot pose and :math:`\mathbf{d}` the
position of the sensor on the robot.

Ranges are stored in `mrpt::obs::CObservationBeaconRanges <class_mrpt_obs_CObservationBeaconRanges.html>`_
observations: ``sensedData`` holds one
`TMeasurement <struct_mrpt_obs_CObservationBeaconRanges_TMeasurement.html>`_
per range, with the fields ``beaconID``, ``sensedDistance`` and
``sensorLocationOnRobot`` (:math:`\mathbf{d}`), and the observation also has
the sensor limits ``minSensorDistance`` and ``maxSensorDistance``.

Range-only estimation is harder than estimation from range and bearing, or
from dense sensors:

- **Ring-shaped likelihoods.** A single range constrains the beacon to a ring
  (in 2D) or a sphere (in 3D) around the sensor, which cannot be approximated
  by a single Gaussian. A Kalman filter therefore needs delayed initialization,
  that is, waiting for several ranges from different positions before adding
  the beacon to the map. The beacon maps in MRPT instead represent this
  multimodal density from the very first range (see section 2).
- **Symmetric solutions.** While the robot moves along a straight line, a
  beacon and its mirror image with respect to that line produce exactly the
  same ranges, so the beacon density keeps two symmetric modes until the robot
  turns (see the figure in section 2.2). Likewise, if the robot moves on a plane
  and the beacons are estimated in 3D, the mirror image with respect to that
  plane is never disambiguated by the ranges alone.
- **Unobservable heading.** Ranges measured by a single sensor at the robot
  origin (``sensorLocationOnRobot`` = 0) do not depend on the robot heading.
  The heading only becomes observable as the robot moves, through the motion
  model. With a sensor offset from the origin, ranges also depend on the
  heading.

2. Beacon maps: ``CBeaconMap``
================================

The class `mrpt::maps::CBeaconMap <class_mrpt_maps_CBeaconMap.html>`_ is a
metric map (see :ref:`tutorial-mrpt-maps-model`) that stores the position of
each beacon as a `mrpt::maps::CBeacon <class_mrpt_maps_CBeacon.html>`_ object,
identified by its ``m_ID`` (the ``beaconID`` of the measurements). Each beacon
holds one of three representations, according to its ``m_typePDF``:

- ``pdfSOG``: a sum of Gaussians (SOG), in ``m_locationSOG``
  (`CPointPDFSOG <class_mrpt_poses_CPointPDFSOG.html>`_).
- ``pdfMonteCarlo``: a set of weighted samples, in ``m_locationMC``
  (`CPointPDFParticles <class_mrpt_poses_CPointPDFParticles.html>`_).
- ``pdfGauss``: a single Gaussian, in ``m_locationGauss``
  (`CPointPDFGaussian <class_mrpt_poses_CPointPDFGaussian.html>`_).

When a ``CObservationBeaconRanges`` is inserted with ``insertObservation()``,
each range to an unknown beacon ID creates a new beacon, as a SOG or as samples
depending on the insertion option ``insertAsMonteCarlo``, and ranges to known
beacons are fused into their current density. Once the uncertainty of a beacon
is small enough, its SOG or samples are replaced by a single Gaussian. In the
equations below, :math:`\sigma` is the likelihood option ``rangeStd``, which
the beacon map uses both to create and to update beacons (the ``stdError``
field of the observation is not used).

2.1. Initialization from the first range
-----------------------------------------

**Sum of Gaussians** (``insertAsMonteCarlo=false``). The ring of radius
:math:`z` centered at the sensor position :math:`\mathbf{s}` is approximated
by :math:`N` Gaussian modes:

.. math::

   p(\mathbf{b} | z) \approx \sum_{k=1}^{N} w_k \, \mathcal{N}(\mathbf{b}; \boldsymbol{\mu}_k, \boldsymbol{\Sigma}_k), \quad
   \boldsymbol{\mu}_k = \mathbf{s} + z \begin{bmatrix} \cos\theta_k \cos\phi_k \\ \sin\theta_k \cos\phi_k \\ \sin\phi_k \end{bmatrix}

with :math:`B` modes per full turn, at angular increments of :math:`2\pi/B`:

.. math::

   B = \max\left(30, \left\lfloor \frac{2 \pi z}{\Delta} \right\rfloor + 1\right) \quad \text{(rounded up to an even number)}

where :math:`\Delta` is ``SOG_maxDistBetweenGaussians``, the maximum distance
between consecutive modes. Each covariance :math:`\boldsymbol{\Sigma}_k` has a
standard deviation :math:`\sigma` in the radial direction and
:math:`\sigma_\perp` in the tangent directions:

.. math::

   \sigma_\perp = \frac{2 \pi z / B}{c}

with :math:`c` the ``SOG_separationConstant``: the larger :math:`c`, the
narrower the modes relative to their spacing. With the default elevation
limits ``minElevation_deg=maxElevation_deg=0``, the map is 2D: there is a
single ring of :math:`B` modes with equal weights (:math:`\phi_k=0`), and the
:math:`z` coordinate has no uncertainty. Otherwise, rings are created for
elevations :math:`\phi_k` between both limits, at the same angular increments,
with weights proportional to :math:`\cos\phi_k` so the density is uniform over
the sphere band. A whole sphere needs about :math:`B^2/2` modes.

**Monte Carlo** (``insertAsMonteCarlo=true``, the default value in C++).
:math:`N = \mathrm{round}(n \, z)` samples are drawn, with :math:`n` the option
``MC_numSamplesPerMeter``:

.. math::

   \mathbf{b}^{(j)} = \mathbf{s} + r_j \begin{bmatrix} \cos\theta_j \cos\phi_j \\ \sin\theta_j \cos\phi_j \\ \sin\phi_j \end{bmatrix}, \quad
   \theta_j \sim \mathcal{U}(-\pi, \pi), \quad
   \sin\phi_j \sim \mathcal{U}(\sin\phi_{min}, \sin\phi_{max}), \quad
   r_j \sim \mathcal{N}(z, \sigma^2)

2.2. Fusion of new ranges
--------------------------

**Sum of Gaussians.** Each mode is updated with an extended Kalman filter
(EKF), and its weight is multiplied by the predictive density of the range for
that mode:

.. math::

   \hat{z}_k = \lVert \boldsymbol{\mu}_k - \mathbf{s}_t \rVert, \quad
   \mathbf{H}_k = \frac{(\boldsymbol{\mu}_k - \mathbf{s}_t)^\top}{\hat{z}_k}, \quad
   S_k = \mathbf{H}_k \boldsymbol{\Sigma}_k \mathbf{H}_k^\top + \sigma^2, \quad
   \mathbf{K}_k = \frac{\boldsymbol{\Sigma}_k \mathbf{H}_k^\top}{S_k}

.. math::

   \boldsymbol{\mu}_k \leftarrow \boldsymbol{\mu}_k + \mathbf{K}_k (z_t - \hat{z}_k), \quad
   \boldsymbol{\Sigma}_k \leftarrow (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k) \boldsymbol{\Sigma}_k, \quad
   w_k \leftarrow w_k \, \mathcal{N}(z_t; \hat{z}_k, S_k)

Then, the modes whose log-weight is more than ``SOG_thresholdNegligible``
below the largest one are removed, and the weights are normalized. When the
standard deviation of the whole mixture along each axis is below 0.10 m (a
fixed threshold), the SOG is replaced by a Gaussian with the same mean and
covariance.

**Monte Carlo.** The log-weight of each sample is increased by
:math:`-(z_t - \lVert \mathbf{b}^{(j)} - \mathbf{s}_t \rVert)^2 / (2\sigma^2)`.
By default, the samples are never moved: those whose log-weight is more than
``MC_thresholdNegligible`` below the largest one are deleted. With
``MC_performResampling=true``, the samples are resampled instead when the
effective sample size drops below 50%, and Gaussian noise with standard
deviation ``MC_afterResamplingNoise`` is added to them to avoid sample
depletion. When the standard deviation of the samples along each axis is below
``MC_maxStdToGauss``, they are replaced by a Gaussian.

**Gaussian.** Once collapsed, a beacon is updated with the EKF equations above,
for a single mode.

The next figure shows the density of one beacon, from noisy ranges taken
along a known path. After the first range, it is a ring; while the robot moves
in a straight line, it shrinks to two modes, symmetric with respect to the
path; after the turn, the wrong mode vanishes and the beacon becomes a single
Gaussian:

.. figure:: images/ro_slam_beacon_pdf_evolution.png
   :alt: Evolution of the position density of one beacon, as a SOG and as samples

   Density of one beacon of a 2D ``CBeaconMap`` (star: true position), as a SOG
   (top, 2-sigma ellipses) and as Monte Carlo samples (bottom), with the
   default insertion options and :math:`\sigma=0.05` m. Darker marks have
   larger weights.

2.3. Observation likelihood
----------------------------

``computeObservationLikelihood()`` evaluates the density of the ranges for a
given robot pose, integrating over the uncertainty of each beacon. For each
range, according to the representation of its beacon:

.. math::

   p(z_t | \mathbf{x}_t, \mathbf{b} \sim \text{SOG}) = \sum_k w_k \, \mathcal{N}(z_t; \hat{z}_k, S_k), \qquad
   p(z_t | \mathbf{x}_t, \mathbf{b} \sim \text{samples}) = \sum_j w_j \, \mathcal{N}(z_t; \lVert \mathbf{b}^{(j)} - \mathbf{s}_t \rVert, \sigma^2)

with normalized weights, and with a single term for a Gaussian beacon. These
mixtures are evaluated in log space, with the numerically stable averaging of
:ref:`pf-averaging-log-likelihoods`. Ranges to beacons not yet in the map have
a uniform density between ``minSensorDistance`` and ``maxSensorDistance``.
Finally, the log-likelihoods of all the ranges are added.

2.4. Configuration options
---------------------------

The options are in the structures
`TInsertionOptions <struct_mrpt_maps_CBeaconMap_TInsertionOptions.html>`_
(``insertionOptions``) and
`TLikelihoodOptions <struct_mrpt_maps_CBeaconMap_TLikelihoodOptions.html>`_
(``likelihoodOptions``). In a configuration file, a beacon map is created with
``beaconMap_count=1`` in the section of the metric map (``[MappingApplication]``
for ``rbpf-slam``; see
`TSetOfMetricMapInitializers <class_mrpt_maps_TSetOfMetricMapInitializers.html>`_),
and its options go into the sections ``[<section>_beaconMap_00_insertOpts]``
and ``[<section>_beaconMap_00_likelihoodOpts]``:

.. list-table::
   :header-rows: 1
   :widths: 30 10 60

   * - Key
     - Default
     - Description
   * - ``insertAsMonteCarlo``
     - true
     - Create new beacons as samples (true) or as a SOG (false).
   * - ``minElevation_deg``, ``maxElevation_deg``
     - 0, 0
     - Elevation limits (degrees, in [-90,90]) of new beacons with respect to
       the sensor. Equal values give a 2D map.
   * - ``SOG_maxDistBetweenGaussians``
     - 1.0
     - Maximum distance (m) between consecutive modes of a new SOG.
   * - ``SOG_separationConstant``
     - 3.0
     - Ratio between the mode spacing and their tangent standard deviation.
   * - ``SOG_thresholdNegligible``
     - 20
     - Log-weight difference to the best mode for removing a SOG mode.
   * - ``MC_numSamplesPerMeter``
     - 1000
     - Number of samples of a new beacon per meter of range.
   * - ``MC_thresholdNegligible``
     - 5
     - Log-weight difference to the best sample for removing a sample.
   * - ``MC_maxStdToGauss``
     - 0.4
     - Standard deviation (m) below which samples become a Gaussian.
   * - ``MC_performResampling``
     - false
     - Resample beacon samples instead of only removing the unlikely ones.
   * - ``MC_afterResamplingNoise``
     - 0.01
     - Standard deviation (m) of the noise added after resampling.
   * - ``rangeStd`` (likelihood options)
     - 0.08
     - Standard deviation :math:`\sigma` (m) of the range noise.

2.5. Sum of Gaussians or samples?
----------------------------------

The SOG representation [1]_ was introduced as an improvement over the Monte
Carlo one [2]_, with better accuracy, lower computation time and more
robustness against outliers. It also needs far fewer elements: in the example
dataset of section 3.3, the first ranges to its 14 beacons create about 500
Gaussians in total, against about 44,000 samples with the Monte Carlo
representation, in each particle of the RBPF. Prefer the SOG
(``insertAsMonteCarlo=false``), and note that it is not the default value.

3. Range-only SLAM with a RBPF
===============================

3.1. Factorization
-------------------

Range-only SLAM in MRPT is a particular case of RBPF-SLAM (see
:ref:`tutorial-rbpf-slam`), where the map is a single ``CBeaconMap``. Given the
robot path :math:`\mathbf{x}_{1:t}`, the beacon positions are conditionally
independent, so the posterior factorizes as:

.. math::

   p(\mathbf{x}_{1:t}, \mathbf{b}_1, \dots, \mathbf{b}_L | z_{1:t}, u_{1:t}) =
   p(\mathbf{x}_{1:t} | z_{1:t}, u_{1:t}) \prod_{l=1}^{L} p(\mathbf{b}_l | \mathbf{x}_{1:t}, z_{1:t})

with :math:`u_{1:t}` the odometry. The path is estimated with particles, and
each particle keeps its own ``CBeaconMap`` with the densities
:math:`p(\mathbf{b}_l | \mathbf{x}^{(i)}_{1:t}, z_{1:t})`, one per beacon, as
described in section 2. Since each map is conditioned on the path of its
particle, the robot pose uncertainty does not enter the beacon densities: it is
represented by the spread of the particles. The particle weights are updated
with the observation likelihood of section 2.3, evaluated in the map of each
particle.

3.2. Particle filter algorithm
-------------------------------

The robot path is propagated with the odometry, so each step must include a
`CActionRobotMovement2D <class_mrpt_obs_CActionRobotMovement2D.html>`_ or
`CActionRobotMovement3D <class_mrpt_obs_CActionRobotMovement3D.html>`_
action, for 2D or 3D robot poses, respectively. Of the
:ref:`particle filter algorithms <pf-algorithms>` (``PF_algorithm``):

- ``pfStandardProposal`` (0) is used by the example configuration files, with
  10 particles and systematic resampling. Their simulated odometry is very
  accurate, so the motion model alone keeps the particles near the true path.
- ``pfAuxiliaryPFOptimal`` (3) only needs the observation likelihood, so it
  also works with beacon maps. It is the better choice with noisy odometry, at
  a higher cost per particle.
- ``pfOptimalProposal`` (2) with ``pfOptimalProposal_mapSelection=2`` (the
  beacon map) is an experimental and incomplete implementation (for example,
  it does not update the particle weights): do not use it.

3.3. Running the examples
--------------------------

The example configuration files ``RO-SLAM_simulatedData_SOG.ini`` and
``RO-SLAM_simulatedData_MC.ini`` use the SOG and the Monte Carlo beacon
representations, respectively. They are in
``modules/mrpt_data/config_files/rbpf-slam/`` in the MRPT sources (also
installed with the ``mrpt_data`` package) and process the dataset
``datasets/RO-SLAM_demo.rawlog``: a robot following a circle among 14
beacons, with simulated odometry and ranges. Both recover the beacon positions
within a few centimeters. Run them with the
`rbpf-slam <page_app_rbpf-slam.html>`_ application, from their directory,
since the dataset path is relative:

.. code-block:: bash

   cd modules/mrpt_data/config_files/rbpf-slam
   rbpf-slam RO-SLAM_simulatedData_SOG.ini
   rbpf-slam RO-SLAM_simulatedData_MC.ini

Results are saved to ``LOG_RO_SLAM_SOG/`` and ``LOG_RO_SLAM_MC/``, which
include ``finalMap_mrpt__maps__CBeaconMap_00_covs.txt``, with one row per
beacon (its ID, mean and covariance), and the 3D scene
``finalMap_mrpt__maps__CBeaconMap_00_3D.3Dscene``, which can be opened with
`SceneViewer3D <page_app_SceneViewer3D.html>`_. The ground truth beacon map
is ``datasets/RO-SLAM_demo_ground_truth.txt``, with the same row format.

To generate other datasets, use `simul-beacons <page_app_simul-beacons.html>`_:
it places random beacons, moves a robot along a circle or a square, and
simulates noisy odometry and ranges, optionally with outliers:

.. code-block:: bash

   simul-beacons ../simul-beacons/example_simul-beacons.ini
   rbpf-slam RO-SLAM_simulatedData_SOG.ini OUT/simBeaconPath.rawlog

The simulated dataset is ``OUT/simBeaconPath.rawlog`` and its ground truth
beacon map is ``OUT/outSimMap.txt``. Each run uses a different random seed.

The ``[MappingApplication_beaconMap_00_insertOpts]`` section of the example
files sets the options of section 2.4. For 3D beacon positions, set
``minElevation_deg`` and ``maxElevation_deg``. With a robot moving on a plane,
restricting the elevations to one side of that plane (for example, ``0`` and
``90`` for beacons above the sensor) removes the mirror solutions with respect
to the plane.

3.4. Range-only SLAM from C++
------------------------------

The ``rbpf-slam`` application is a front-end to
`mrpt::slam::CMetricMapBuilderRBPF <class_mrpt_slam_CMetricMapBuilderRBPF.html>`_,
which can also be used directly, configured with a single beacon map:

.. code-block:: cpp

   #include <mrpt/maps/CBeaconMap.h>
   #include <mrpt/obs/CActionCollection.h>
   #include <mrpt/obs/CActionRobotMovement2D.h>
   #include <mrpt/obs/CObservationBeaconRanges.h>
   #include <mrpt/obs/CSensoryFrame.h>
   #include <mrpt/slam/CMetricMapBuilderRBPF.h>

   mrpt::slam::CMetricMapBuilderRBPF createRangeOnlySLAM()
   {
     mrpt::slam::CMetricMapBuilderRBPF::TConstructionOptions opts;
     opts.PF_options.PF_algorithm = mrpt::bayes::CParticleFilter::pfStandardProposal;
     opts.PF_options.resamplingMethod = mrpt::bayes::CParticleFilter::prSystematic;
     opts.PF_options.sampleSize = 10;
     opts.insertionLinDistance = 0;  // insert every observation
     opts.insertionAngDistance = 0;

     // One beacon map, with beacons initialized as sums of Gaussians:
     mrpt::maps::CBeaconMap::TMapDefinition beaconMapDef;
     beaconMapDef.insertionOpts.insertAsMonteCarlo = false;
     beaconMapDef.likelihoodOpts.rangeStd = 0.02;  // sensor noise (m)
     opts.mapsInitializers.push_back(beaconMapDef);

     return mrpt::slam::CMetricMapBuilderRBPF(opts);
   }

   // Call once per time step, with the odometry increment and the ranges:
   void processStep(
       mrpt::slam::CMetricMapBuilderRBPF& rbpf,
       const mrpt::poses::CPose2D& odometryIncrement,
       const mrpt::obs::CObservationBeaconRanges::Ptr& ranges)
   {
     mrpt::obs::CActionRobotMovement2D odo;
     odo.computeFromOdometry(odometryIncrement, mrpt::obs::CActionRobotMovement2D::TMotionModelOptions());
     mrpt::obs::CActionCollection actions;
     actions.insert(odo);

     mrpt::obs::CSensoryFrame sf;
     sf.insert(ranges);

     rbpf.processActionObservation(actions, sf);
   }

The odometry uncertainty is set in the ``TMotionModelOptions`` (see
:ref:`tutorial-motion-models`). After each step, the map of the most likely
particle is returned by ``getCurrentlyBuiltMetricMap()`` (use
``mapByClass<mrpt::maps::CBeaconMap>()`` on it) and the pose estimate by
``getCurrentPoseEstimation()``.

4. Range-only localization with known beacons
==============================================

4.1. The beacon map
--------------------

For localization, the known beacons are stored in a
`mrpt::maps::CLandmarksMap <class_mrpt_maps_CLandmarksMap.html>`_, which
evaluates the likelihood of ``CObservationBeaconRanges`` observations:

.. math::

   p(z_t | \mathbf{x}_t) \propto \prod_k \exp\left( -\frac{(z_{k,t} - \lVert \mathbf{b}_k - \mathbf{s}_t \rVert)^2}{2 \sigma^2} \right)

where :math:`\mathbf{b}_k` is the position of the beacon with the ID of the
:math:`k`-th range. As in section 2.3, ranges to unknown IDs get a uniform
density. In a configuration file, the map and its likelihood options are
defined as follows (keys are case-insensitive):

.. code-block:: ini

   [MetricMap]
   landmarksMap_count=1

   [MetricMap_landmarksMap_00_creationOpts]
   nBeacons=2
   beacon_001_ID=0
   beacon_001_x=-3.15
   beacon_001_y=-0.32
   beacon_001_z=0.0
   beacon_002_ID=1
   beacon_002_x=2.70
   beacon_002_y=-1.16
   beacon_002_z=0.0

   [MetricMap_landmarksMap_00_likelihoodOpts]
   # Range noise sigma (m):
   beaconRangesStd=0.20
   # If true, use the stdError of each observation instead:
   beaconRangesUseObservationStd=false

4.2. ``pf-localization``: Monte Carlo localization
---------------------------------------------------

The `pf-localization <page_app_pf-localization.html>`_ application performs
Monte Carlo localization with any metric map, including the beacon map above.
Robot poses can be 2D (the default) or 3D (``use_3D_poses=true``), propagated
with the odometry in the dataset. In rawlogs in the observations-only format
without odometry, a zero motion with the uncertainty given in the
``[DummyOdometryParams]`` section (``minStdXY``, ``minStdPHI``) is used
instead: make it large enough to cover the robot motion between observations.
The example configuration file
``modules/mrpt_data/config_files/pf-localization/ro-localization-demo.ini``
performs global localization in ``RO-SLAM_demo.rawlog``, with the 14 beacons of
its ground truth:

.. code-block:: bash

   cd modules/mrpt_data/config_files/pf-localization
   pf-localization ro-localization-demo.ini

While the robot does not move, ranges carry no information about its heading
(see section 1), yet each resampling step discards heading hypotheses at
random, and an odometry with little heading noise cannot recover them later.
Global localization may thus converge to a wrong heading, which then shows up
as a rotated path. To make it unlikely, the example above, whose simulated
odometry is very accurate, uses many particles (``particles_count=100000``)
with a fixed sample size (``adaptiveSampleSize=0``), initially spread over the
area of the beacons only. A prior on the heading avoids it.

The application processes datasets offline. For online localization, use its
underlying class `mrpt::apps::MonteCarloLocalization_Base <class_mrpt_apps_MonteCarloLocalization_Base.html>`_
or, at a lower level, the particle filter classes
`mrpt::slam::CMonteCarloLocalization2D <class_mrpt_slam_CMonteCarloLocalization2D.html>`_
(SE(2) poses: :math:`x, y, \phi`) and
`mrpt::slam::CMonteCarloLocalization3D <class_mrpt_slam_CMonteCarloLocalization3D.html>`_
(SE(3) poses: :math:`x, y, z, \text{yaw}, \text{pitch}, \text{roll}`), run by a
`mrpt::bayes::CParticleFilter <class_mrpt_bayes_CParticleFilter.html>`_
(see :ref:`tutorial-particle-filters`).

4.3. ``ro-localization``: estimating beacon biases
---------------------------------------------------

Radio ranges often have biases that change abruptly, for example when the line
of sight to a beacon is blocked and the signal arrives through a longer path.
The `ro-localization <page_app_ro-localization.html>`_ application implements
the particle filter of [3]_, whose state, in each particle, is the 2D robot
pose plus one bias :math:`\beta_k` for each beacon of the map. The likelihood
of section 4.1 is evaluated with the corrected ranges
:math:`z_{k,t} - \beta_{k,t}`, and the biases follow a jump model: at each
step, with probability :math:`P_c` (``probabilityChangingBias``), each bias is
replaced by a new random value from a uniform distribution whose width is set
by ``changingBiasUnifRange``; otherwise it is kept. Both parameters are in the
``[RO_MODEL]`` section of the configuration file.

Compared to ``pf-localization``, this application:

- only supports 2D poses, a fixed number of particles (``sampleSize``), and
  the algorithms ``pfStandardProposal`` and ``pfAuxiliaryPFOptimal``.
- starts from a uniform distribution in a 1 m square around the initial
  position given in ``[OdometryEstimation]``, with any heading, and all biases
  set to zero. It does not perform global localization.
- applies the :math:`k`-th bias to the :math:`k`-th range of each
  observation, so every observation must contain one range for each beacon of
  the map, always in the same order.
- shows its progress in a 3D window.

The example configuration file uses real UWB data from three beacons:

.. code-block:: bash

   cd modules/mrpt_data/config_files/ro-localization
   ro-localization UWB_localization_demo.ini

If the sensor biases do not change often and abruptly, prefer
``pf-localization``: it is simpler and faster, since the state has fewer
dimensions.

4.4. Sampling poses from ranges
--------------------------------

`mrpt::slam::CRejectionSamplingRangeOnlyLocalization <class_mrpt_slam_CRejectionSamplingRangeOnlyLocalization.html>`_
draws samples of the 2D robot pose given one ``CObservationBeaconRanges`` and
a ``CLandmarksMap``, by rejection sampling: candidates are drawn around the
ring of one of the observed beacons, at the height of the robot, and accepted
according to the likelihood of the other ranges. The heading is drawn around
the heading of a given previous pose, since ranges do not observe it. This can
be used, for example, to initialize the particles of a filter. See the example
`slam_range_only_localization_rej_sampling_example <page_slam_range_only_localization_rej_sampling_example.html>`_.

5. References
==============

.. [1] J.L. Blanco, J.A. Fernández-Madrigal and J. González, "Efficient
   probabilistic range-only SLAM", IEEE/RSJ International Conference on
   Intelligent Robots and Systems (IROS), pp. 1017-1022, 2008.
   (`Paper page <https://www.mrpt.org/paper-ro-slam-with-sog/>`__)

.. [2] J.L. Blanco, J. González and J.A. Fernández-Madrigal, "A pure
   probabilistic approach to range-only SLAM", IEEE International Conference
   on Robotics and Automation (ICRA), pp. 1436-1441, 2008.

.. [3] J. González, J.L. Blanco, C. Galindo, A. Ortiz-de-Galisteo, J.A.
   Fernández-Madrigal, F.A. Moreno and J.L. Martínez, "Mobile robot
   localization based on ultra-wide-band ranging: a particle filter approach",
   Robotics and Autonomous Systems, vol. 57, no. 5, pp. 496-507, 2009.
   (`Paper page <https://www.mrpt.org/paperuwb-particle-filter-localization/>`__)
