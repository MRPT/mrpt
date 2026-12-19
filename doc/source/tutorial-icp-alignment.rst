.. _tutorial-icp-alignment:

===================================================================
Iterative Closest Point (ICP) and other registration algorithms
===================================================================

Originally introduced in :cite:`besl1992method`, the Iterative Closest Point
(ICP) algorithm finds the **rigid transformation between a point cloud and a
reference surface** (or another point cloud) that minimizes the **squared
errors** between corresponding entities. It is "iterative" because the
correspondences are recomputed as the estimate approaches the local minimum of
the error. Like any local optimizer, ICP needs **a good enough initial guess**:
otherwise, it gets trapped in a wrong local minimum. In mobile robotics, ICP
is widely used to match 2D and 3D laser scans ("scan matching"). See also
:cite:`censi2008icp,segal2009generalized`.

This page describes the ICP implementation of the `mrpt-slam <group_mrpt_slam_grp.html>`_
library, `mrpt::slam::CICP <class_mrpt_slam_CICP.html>`_, and the closed-form
solvers it relies on, in `mrpt-tfest <group_mrpt_tfest_grp.html>`_.

.. note::
   ``CICP`` implements point-to-point ICP, mainly intended for 2D scan
   matching. For 3D LiDAR registration, with point-to-plane and
   point-to-line metrics, robust kernels, and multi-layer maps, use the
   `mp2p_icp <https://github.com/MOLAorg/mp2p_icp>`_ library.

.. contents:: :local:

1. Supported maps
===================

``CICP`` estimates the pose of a map ``m2`` (the map "to be aligned") with
respect to a reference map ``m1``, so that the points of ``m2`` transformed
with that pose overlap those of ``m1``. Supported combinations:

- **2D (SE(2)), classic ICP**: ``m2`` must be a point map
  (`mrpt::maps::CPointsMap <class_mrpt_maps_CPointsMap.html>`_), and ``m1``
  either a point map, or an occupancy grid
  (`mrpt::maps::COccupancyGridMap2D <class_mrpt_maps_COccupancyGridMap2D.html>`_),
  in which case points are matched to the closest occupied cells.
- **2D (SE(2)), Levenberg-Marquardt ICP**: both maps must be point maps.
- **3D (SE(3))**: both maps must be point maps, and only the classic
  algorithm is available.

For point maps, the nearest neighbors are searched with a KD-tree. This video
shows the two kinds of 2D reference maps, a point map and an occupancy grid:

.. raw:: html

    <div style="position: relative; padding-bottom: 56.25%; height: 0; overflow: hidden; max-width: 100%; height: auto;">
        <iframe src="https://www.youtube.com/embed/WbM8ri7Jk_w" frameborder="0" allowfullscreen style="position: absolute; top: 0; left: 0; width: 100%; height: 100%;"></iframe>
    </div>

2. C++ API
=============

The entry points are ``Align()`` and ``AlignPDF()`` for SE(2) (with a pose or a
Gaussian pose PDF as initial guess), and ``Align3D()`` and ``Align3DPDF()`` for
SE(3). The result is a probability density function (PDF) of the relative pose,
that is, the optimal registration plus an estimate of its uncertainty:

.. code-block:: cpp

    #include <mrpt/maps/CSimplePointsMap.h>
    #include <mrpt/obs/CObservation2DRangeScan.h>
    #include <mrpt/obs/stock_observations.h>
    #include <mrpt/poses/CPosePDFGaussian.h>
    #include <mrpt/slam/CICP.h>

    #include <iostream>

    // The reference map (m1) and the map to align (m2), here from two scans:
    mrpt::obs::CObservation2DRangeScan scan1;
    mrpt::obs::CObservation2DRangeScan scan2;
    mrpt::obs::stock_observations::example2DRangeScan(scan1, 0);
    mrpt::obs::stock_observations::example2DRangeScan(scan2, 1);

    mrpt::maps::CSimplePointsMap m1;
    mrpt::maps::CSimplePointsMap m2;
    m1.insertObservation(scan1);
    m2.insertObservation(scan2);

    mrpt::slam::CICP icp;
    icp.options.ICP_algorithm = mrpt::slam::icpClassic;
    icp.options.maxIterations = 100;
    icp.options.thresholdDist = 0.75;  // [m]
    icp.options.thresholdAng = mrpt::DEG2RAD(10.0);
    icp.options.ALFA = 0.5;
    icp.options.smallestThresholdDist = 0.05;  // [m]

    // Initial guess of the pose of m2 relative to m1:
    const mrpt::poses::CPose2D initialGuess(0.8, 0.0, 0.0);

    mrpt::slam::CICP::TReturnInfo info;
    const mrpt::poses::CPosePDF::Ptr pdf = icp.Align(&m1, &m2, initialGuess, info);

    // A CPosePDFGaussian, or a CPosePDFSOG if options.doRANSAC is true:
    mrpt::poses::CPosePDFGaussian result;
    result.copyFrom(*pdf);

    std::cout << "Pose: " << result.mean << "\nCovariance:\n"
              << result.cov << "\nIterations: " << info.nIterations
              << ", goodness: " << info.goodness << "\n";

For 3D, use 3D point maps and ``icp.Align3D(&m1, &m2, mrpt::poses::CPose3D(...), info)``,
which returns a ``mrpt::poses::CPose3DPDF::Ptr`` (a Gaussian with a 6x6 covariance).

The options can also be loaded from a configuration file section with
``icp.options.loadFromConfigFile(cfg, "ICP")``. The keys are the names of the
fields of `CICP::TConfigParams <class_mrpt_slam_CICP_TConfigParams.html>`_
(see :ref:`icp-params`), except for angles, which are given in degrees in keys
with the suffix ``_DEG`` (``thresholdAng_DEG``, ``ransac_fuseMaxDiffPhi_DEG``).

`CICP::TReturnInfo <struct_mrpt_slam_CICP_TReturnInfo.html>`_ returns:

- ``nIterations``: the number of ICP iterations.
- ``goodness``: the ratio (in [0,1]) of points of ``m2`` that have a
  correspondence at the end.
- ``quality``: a measure of how well defined the minimum is (larger is better;
  low in ill-conditioned scenes, like corridors). It is only computed by the
  2D classic method with ``skip_quality_calculation=false``, by displacing the
  solution in :math:`x` and :math:`y` and measuring the drop of ``goodness``;
  otherwise it equals ``goodness`` (0 in 3D).
- ``executionTime``: in seconds.

Complete examples:

- 2D alignment: `slam_icp_simple_example <page_slam_icp_simple_example.html>`_.
- 3D alignment: `slam_icp3d_simple_example <page_slam_icp3d_simple_example.html>`_.
- The `icp-slam <page_app_icp-slam.html>`_ application, which builds maps with
  ICP from a dataset.

3. The classic ICP algorithm
==============================

Selected with ``ICP_algorithm = icpClassic`` (the default). Let
:math:`\mathbf{q}` be the current estimate of the pose of ``m2`` with respect to
``m1``, :math:`\mathbf{l}_j` the points of ``m2`` ("local") and
:math:`\mathbf{g}_i` those of ``m1`` ("global").

3.1. Correspondences
----------------------

Each point :math:`\mathbf{l}_j` is transformed into the frame of ``m1``,
:math:`\mathbf{p}_j = \mathbf{q} \oplus \mathbf{l}_j`, and paired with its
nearest neighbor :math:`\mathbf{g}_i` in ``m1`` only if:

.. math::

   \| \mathbf{g}_i - \mathbf{p}_j \| < d_{max} + \theta_{max} \, \| \mathbf{p}_j - \mathbf{t} \|

where :math:`\mathbf{t}` is the translation of :math:`\mathbf{q}` (the origin
of ``m2``, e.g. the sensor), and :math:`d_{max}` and :math:`\theta_{max}` are
the current distance and angular thresholds (initially, ``thresholdDist`` and
``thresholdAng``, in radians). The second term models the uncertainty in the
orientation of :math:`\mathbf{q}`, which displaces distant points more.
With ``onlyUniqueRobust=true``, each point of ``m1`` keeps only its closest
pairing. To save time, only one out of ``corresponding_points_decimation``
points of ``m2`` is matched in each iteration, and the first matched index
shifts every time the thresholds are reduced (see below), so all points end up
being used.

3.2. Optimal transformation from correspondences
--------------------------------------------------

Given the pairings :math:`\{ (\mathbf{g}_k, \mathbf{l}_k) \}_{k=1}^{N}`, the
optimal pose minimizes the sum of squared errors:

.. math::

   \mathbf{q}^\star = \arg \min_{\mathbf{q}} \sum_{k=1}^{N} \| \mathbf{g}_k - \mathbf{q} \oplus \mathbf{l}_k \|^2

which has a closed-form solution. In 2D
(`mrpt::tfest::se2_l2() <group_mrpt_tfest_grp.html>`_), with the centroids
:math:`\bar{\mathbf{g}}, \bar{\mathbf{l}}` and the centered points
:math:`\mathbf{g}'_k = \mathbf{g}_k - \bar{\mathbf{g}}`,
:math:`\mathbf{l}'_k = \mathbf{l}_k - \bar{\mathbf{l}}`:

.. math::

   \phi^\star = \operatorname{atan2} \left( \sum_k (l'_{k,x} g'_{k,y} - l'_{k,y} g'_{k,x}),
   \sum_k (l'_{k,x} g'_{k,x} + l'_{k,y} g'_{k,y}) \right),
   \quad
   \begin{pmatrix} x^\star \\ y^\star \end{pmatrix} = \bar{\mathbf{g}} - \mathbf{R}(\phi^\star) \, \bar{\mathbf{l}}

In 3D, `mrpt::tfest::se3_l2() <group_mrpt_tfest_grp.html>`_ uses Horn's
closed-form solution with unit quaternions :cite:`horn1987closed`.

3.3. Iterations and threshold reduction
-----------------------------------------

The two steps above are repeated, and the thresholds are progressively reduced
as the solution converges:

.. code-block:: text

    q = initial guess
    d = thresholdDist;  a = thresholdAng
    loop:
        C = correspondences(m1, m2 at pose q, d, a)
        if C is empty: stop
        q_new = closed-form solution for C
        if |q_new - q| < (minAbsStep_trans, minAbsStep_rot) in all components:
            d = ALFA * d;  a = ALFA * a
            if d < smallestThresholdDist: stop   (converged)
        q = q_new
        if maxIterations reached:
            if d > smallestThresholdDist: d = ALFA * d
            if d <= smallestThresholdDist: stop

Hence, large initial thresholds let ICP recover from larger initial errors,
while the reduction stages (``ALFA``, between 0 and 1) refine the solution with
stricter correspondences, less affected by outliers. Once ``maxIterations`` is
reached, each extra iteration reduces the distance threshold, until it reaches
``smallestThresholdDist``. In the 2D classic method, ``ALFA=0`` disables the
refinement stages (it stops at the first convergence); the other methods
require ``ALFA > 0``.

This animation shows how the threshold distance for establishing
correspondences determines whether ICP converges or not:

.. raw:: html

    <div style="position: relative; padding-bottom: 56.25%; height: 0; overflow: hidden; max-width: 100%; height: auto;">
        <iframe src="https://www.youtube.com/embed/B_OAlxjDhEM" frameborder="0" allowfullscreen style="position: absolute; top: 0; left: 0; width: 100%; height: 100%;"></iframe>
    </div>

4. The Levenberg-Marquardt ICP algorithm
==========================================

Selected with ``ICP_algorithm = icpLevenbergMarquardt`` (2D only, and ``m1``
must be a point map). The correspondences and the threshold reduction are the
same as above, but the closed-form solution of each iteration is replaced by
an inner `Levenberg-Marquardt <page_tutorial_math_levenberg_marquardt.html>`_
minimization of the squared errors of the current correspondences, with these
particularities:

- The derivatives of the squared distance of each transformed point to its
  closest point in ``m1`` are estimated numerically, by fitting a parabola to
  that distance at offsets of :math:`\pm` ``Axy_aprox_derivatives`` in
  :math:`x` and :math:`y` (the derivative with respect to :math:`\phi` follows
  from the chain rule). With ``use_kernel=true``, these squared distances
  :math:`d^2` are smoothed with the robust kernel :math:`d^2 / (d^2 + \rho^2)`,
  with :math:`\rho` = ``kernel_rho``.
- The damping scales the diagonal of the Hessian (Marquardt's variant),
  :math:`(\mathbf{H} + \lambda \operatorname{diag}(\mathbf{H})) \, \mathbf{h} = -\mathbf{g}`,
  starting with :math:`\lambda` = ``LM_initial_lambda``, which is divided by
  10 after each step that reduces the error, and multiplied by 10 otherwise.

5. Uncertainty of the solution
================================

Unless ``skip_cov_calculation=true``, the covariance of the solution is
computed with one of these methods (``ICP_covariance_method``):

- ``icpCovFiniteDifferences`` (default, despite its name): the inverse of the
  Gauss-Newton approximation of the Hessian of the cost at the solution, for
  the final correspondences:

  .. math::

     \mathbf{\Sigma} = \sigma_p^2 \left( \sum_k w_k \mathbf{J}_k^\top \mathbf{J}_k \right)^{-1},
     \quad
     \mathbf{J}_k = \frac{\partial (\mathbf{q} \oplus \mathbf{l}_k)}{\partial \mathbf{q}},
     \quad
     w_k = \left( \frac{\rho^2}{d_k^2 + \rho^2} \right)^2

  where :math:`\sigma_p^2` is ``covariance_varPoints`` (the variance of each
  coordinate of the point residuals, by default :math:`0.02^2~\mathrm{m}^2`),
  :math:`d_k` the residual of each pairing, and :math:`w_k = 1` if
  ``use_kernel=false``. It is always used in 3D (6x6, in the
  :math:`(x,y,z,\mathrm{yaw},\mathrm{pitch},\mathrm{roll})` parameterization)
  and by the Levenberg-Marquardt method.
- ``icpCovLinealMSE`` (2D classic method only): the closed-form covariance of
  the least-squares solution of ``se2_l2()`` :cite:`blanco2013robust`, scaled
  by :math:`\sigma_p^2`.

Neither of them accounts for the uncertainty in the data association. In the
2D classic method, ``doRANSAC=true`` runs
`mrpt::tfest::se2_l2_robust() <group_mrpt_tfest_grp.html>`_ on the final
correspondences, and the output is then a Sum of Gaussians
(`mrpt::poses::CPosePDFSOG <class_mrpt_poses_CPosePDFSOG.html>`_) with the
different hypotheses, instead of a
`mrpt::poses::CPosePDFGaussian <class_mrpt_poses_CPosePDFGaussian.html>`_.

.. _icp-params:

6. Parameters
===============

All the fields of ``CICP::options``
(`CICP::TConfigParams <class_mrpt_slam_CICP_TConfigParams.html>`_), with their
default values:

.. list-table::
   :header-rows: 1
   :widths: 30 15 55

   * - Parameter
     - Default
     - Description
   * - ``ICP_algorithm``
     - ``icpClassic``
     - ``icpClassic`` or ``icpLevenbergMarquardt`` (2D only).
   * - ``ICP_covariance_method``
     - ``icpCovFiniteDifferences``
     - See section 5.
   * - ``onlyUniqueRobust``
     - ``false``
     - Keep at most one pairing (the closest) for each point of ``m1``.
   * - ``maxIterations``
     - 40
     - Number of iterations before forcing the reduction of the thresholds.
   * - ``minAbsStep_trans``, ``minAbsStep_rot``
     - 1e-6, 1e-6
     - Convergence criteria: changes of all the translation (m) and rotation
       (rad) components below these values.
   * - ``thresholdDist``
     - 0.75
     - Initial distance threshold :math:`d_{max}` (m).
   * - ``thresholdAng``
     - 0.15 deg
     - Initial angular threshold :math:`\theta_{max}` (stored in radians; key
       ``thresholdAng_DEG`` in config files).
   * - ``ALFA``
     - 0.5
     - Reduction factor of the thresholds after each convergence.
   * - ``smallestThresholdDist``
     - 0.1
     - Final distance threshold (m): ICP ends when :math:`d_{max}` goes below it.
   * - ``corresponding_points_decimation``
     - 5
     - Only one out of this number of points of ``m2`` is matched in each
       iteration (see 3.1). Use 1 to match all of them.
   * - ``covariance_varPoints``
     - :math:`0.02^2`
     - Variance :math:`\sigma_p^2` of the point coordinates (m\ :sup:`2`),
       which scales the covariance.
   * - ``kernel_rho``, ``use_kernel``
     - 0.07, ``true``
     - Robust kernel :math:`\rho` (m), used by the LM method and by the
       weights of the default covariance method.
   * - ``Axy_aprox_derivatives``
     - 0.05
     - LM method: offset (m) to estimate the derivatives numerically.
   * - ``LM_initial_lambda``
     - 1e-4
     - LM method: initial damping :math:`\lambda`.
   * - ``skip_cov_calculation``
     - ``false``
     - Do not compute the covariance.
   * - ``skip_quality_calculation``
     - ``true``
     - Do not compute ``TReturnInfo::quality`` (2D classic method).
   * - ``doRANSAC``
     - ``false``
     - 2D classic method: run ``se2_l2_robust()`` at the end, returning a SOG.
   * - ``ransac_minSetSize``, ``ransac_maxSetSize``, ``ransac_nSimulations``
     - 3, 20, 100
     - RANSAC: minimum and maximum consensus set sizes, and number of
       iterations (see ``mrpt::tfest::TSE2RobustParams``).
   * - ``ransac_mahalanobisDistanceThreshold``
     - 3.0
     - RANSAC: Mahalanobis distance threshold to accept a pairing in a
       consensus set.
   * - ``normalizationStd``
     - 0.02
     - RANSAC: standard deviation (m) of the point coordinates, to compute the
       covariances of the SOG modes.
   * - ``ransac_fuseByCorrsMatch``
     - ``true``
     - RANSAC: fuse hypotheses with the same consensus set (otherwise, those
       closer than the next two thresholds).
   * - ``ransac_fuseMaxDiffXY``, ``ransac_fuseMaxDiffPhi``
     - 0.01, 0.1 deg
     - RANSAC: thresholds to fuse hypotheses (m, rad; key
       ``ransac_fuseMaxDiffPhi_DEG`` in config files).

7. Optimal transformations from known correspondences
=======================================================

When the correspondences are known (e.g. from feature matching), the
transformation is estimated directly with the functions of
`mrpt-tfest <group_mrpt_tfest_grp.html>`_, without iterating:

- ``mrpt::tfest::se2_l2()``: least-squares SE(2) (section 3.2), optionally with
  the covariance of the estimate.
- ``mrpt::tfest::se3_l2()``: least-squares SE(3) with Horn's method, which also
  estimates a scale factor unless ``forceScaleToUnity=true``.
- ``mrpt::tfest::se2_l2_robust()``: RANSAC-based SE(2) estimation for sets with
  outliers, returning a Sum of Gaussians with all the hypotheses
  :cite:`blanco2013robust`.
- ``mrpt::tfest::se3_l2_robust()``: RANSAC-based SE(3) estimation, returning
  the best transformation and the indices of the inliers.

See `mrpt-tfest <group_mrpt_tfest_grp.html>`_ for an example.
