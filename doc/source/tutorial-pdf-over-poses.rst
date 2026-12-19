.. _tutorial-pdf-over-poses:

===================================================================
Probability Density Functions (PDFs) over spatial transformations
===================================================================

The classes in this page represent probability distributions over points and
poses, the uncertain counterparts of the classes described in
:ref:`tutorial-2d-3d-geometry`. They are used to represent the robot
positioning belief and the map uncertainty in many localization and SLAM
algorithms.

They include unimodal Gaussians (in covariance or information form), sums of
Gaussians, sets of particles, and grid representations, together with methods
to convert between them and to draw an arbitrary number of samples from any
kind of distribution.

The abstract base classes, and their implementations, are:

- 2D points:

  - `mrpt::poses::CPoint2DPDF <class_mrpt_poses_CPoint2DPDF.html>`_:
    `CPoint2DPDFGaussian <class_mrpt_poses_CPoint2DPDFGaussian.html>`_.

- 3D points:

  - `mrpt::poses::CPointPDF <class_mrpt_poses_CPointPDF.html>`_:
    `CPointPDFGaussian <class_mrpt_poses_CPointPDFGaussian.html>`_,
    `CPointPDFSOG <class_mrpt_poses_CPointPDFSOG.html>`_,
    `CPointPDFParticles <class_mrpt_poses_CPointPDFParticles.html>`_.

- SE(2) poses:

  - `mrpt::poses::CPosePDF <class_mrpt_poses_CPosePDF.html>`_:
    `CPosePDFGaussian <class_mrpt_poses_CPosePDFGaussian.html>`_,
    `CPosePDFGaussianInf <class_mrpt_poses_CPosePDFGaussianInf.html>`_,
    `CPosePDFSOG <class_mrpt_poses_CPosePDFSOG.html>`_,
    `CPosePDFParticles <class_mrpt_poses_CPosePDFParticles.html>`_,
    `CPosePDFGrid <class_mrpt_poses_CPosePDFGrid.html>`_.

- SE(3) poses, with the rotation as yaw/pitch/roll angles:

  - `mrpt::poses::CPose3DPDF <class_mrpt_poses_CPose3DPDF.html>`_:
    `CPose3DPDFGaussian <class_mrpt_poses_CPose3DPDFGaussian.html>`_,
    `CPose3DPDFGaussianInf <class_mrpt_poses_CPose3DPDFGaussianInf.html>`_,
    `CPose3DPDFSOG <class_mrpt_poses_CPose3DPDFSOG.html>`_,
    `CPose3DPDFParticles <class_mrpt_poses_CPose3DPDFParticles.html>`_,
    `CPose3DPDFGrid <class_mrpt_poses_CPose3DPDFGrid.html>`_.

- SE(3) poses, with the rotation as a quaternion:

  - `mrpt::poses::CPose3DQuatPDF <class_mrpt_poses_CPose3DQuatPDF.html>`_:
    `CPose3DQuatPDFGaussian <class_mrpt_poses_CPose3DQuatPDFGaussian.html>`_,
    `CPose3DQuatPDFGaussianInf <class_mrpt_poses_CPose3DQuatPDFGaussianInf.html>`_.

Common operations
=================

All these classes share the interface of
`mrpt::math::CProbabilityDensityFunction <class_mrpt_math_CProbabilityDensityFunction.html>`_
and of their base classes above:

- ``getMean()``, ``getMeanVal()``, ``getCovariance()`` and
  ``getCovarianceAndMean()``.
- ``drawSingleSample()`` and ``drawManySamples()``: random samples.
- ``copyFrom()``: conversion between representations, for example, from a
  Gaussian into a set of particles by drawing samples. Some classes accept
  any source (e.g. ``CPosePDFGaussian`` takes the mean and covariance of any
  pose PDF), while others restrict it and throw an exception otherwise (e.g.
  ``CPointPDFParticles`` from ``CPointPDFSOG``).
- ``changeCoordinatesReference(p)``: transforms the distribution from local
  coordinates (relative to the known pose :math:`\mathbf{p}`) into global
  ones, that is, :math:`\mathbf{p} \oplus \mathbf{x}`.
- ``bayesianFusion()``: the fusion of two distributions (not available for
  ``CPose3DQuatPDF``). Some classes restrict their inputs and throw an
  exception otherwise. For example, in ``CPose3DPDFGrid`` the second input
  must be a grid with the same bounds and resolutions as the destination grid
  (cells are multiplied by index). The first input can be any pose PDF: a grid
  is copied (replacing the destination bounds and resolutions, which the
  second grid must then match), while other PDFs are sampled into the
  destination grid (samples outside its bounds are discarded, so size the grid
  to cover that PDF).
- ``inverse()``: the distribution of the inverse pose (pose PDFs only).
- ``saveToTextFile()``.

The Gaussian classes also implement the pose composition operators
:math:`\oplus` and :math:`\ominus` (``+``, ``-``, ``+=`` and ``-=``),
propagating the uncertainty to first order:

.. code-block:: cpp

   #include <mrpt/poses/CPose3DPDFGaussian.h>
   #include <mrpt/poses/CPose3DPDFParticles.h>

   using namespace mrpt::literals;  // _deg
   using namespace mrpt::poses;

   // Uncertain robot pose: mean and 6x6 covariance of (x,y,z,yaw,pitch,roll)
   mrpt::math::CMatrixDouble66 cov;
   cov.setDiagonal(6, 0.01);
   const CPose3DPDFGaussian robot(CPose3D(1.0, 2.0, 0.0, 30.0_deg, 0.0, 0.0), cov);

   // A sensor at a known pose on the robot. Composition with (+) also
   // propagates the uncertainty (to first order):
   const CPose3D sensorOnRobot(0.5, 0.0, 1.0, 0.0, 0.0, 0.0);
   CPose3DPDFGaussian sensor = robot;
   sensor += sensorOnRobot;

   const auto [C, mean] = sensor.getCovarianceAndMean();

   // Conversion to another representation (here, drawing 1000 samples):
   CPose3DPDFParticles particles(1000);
   particles.copyFrom(sensor);

   // Single random samples:
   CPose3D s;
   sensor.drawSingleSample(s);

More operations are shown in the examples
`poses_pdfs_example <page_poses_pdfs_example.html>`_ and
`poses_unscented_transform_example <page_poses_unscented_transform_example.html>`_,
which compares linearization, the unscented transform and Monte Carlo sampling
to propagate uncertainty through nonlinear functions.

The technical report :cite:`blanco_se3_tutorial` contains most
of the derivations of the implemented Jacobians.
