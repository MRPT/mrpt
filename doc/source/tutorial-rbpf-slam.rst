.. _tutorial-rbpf-slam:

===========================================================================
RBPF-SLAM algorithms
===========================================================================

A Rao-Blackwellized particle filter (RBPF) estimates the robot path with
particles, and keeps one map per particle, conditioned on that path. This page
describes the RBPF-SLAM algorithms implemented in the
`mrpt-slam <group_mrpt_slam_grp.html>`_ library, which can be run with the
`rbpf-slam <page_app_rbpf-slam.html>`_ application or from C++ with
`mrpt::slam::CMetricMapBuilderRBPF <class_mrpt_slam_CMetricMapBuilderRBPF.html>`_.

.. contents:: :local:

1. Mathematical background
===========================

- A. Doucet, N. de Freitas, K. Murphy and S. Russell, "Rao-Blackwellised
  particle filtering for dynamic Bayesian networks", Conference on Uncertainty
  in Artificial Intelligence (UAI), 2000.
- The generic particle filter framework of MRPT is described in
  :ref:`tutorial-particle-filters`.

2. RBPF-SLAM solutions in MRPT
===============================

A RBPF is a particular case of a particle filter, so in principle any of the
four :ref:`generic particle filter algorithms <pf-algorithms>` can estimate the
robot path. They are selected with ``PF_algorithm`` in the configuration file
(by name, or by number):

- **Sequential Importance Resampling**, SIR, with the "standard" proposal
  distribution: ``pfStandardProposal`` (0).
- **Auxiliary Particle Filter**, APF, with the "standard" proposal
  distribution: ``pfAuxiliaryPFStandard`` (1).
- **Optimal proposal distribution**: ``pfOptimalProposal`` (2).
- **Approximate optimal sampling**, a rejection sampling-based approximation
  of the optimal proposal when no closed-form expression is available:
  ``pfAuxiliaryPFOptimal`` (3).

The example configuration files mentioned below are in
``modules/mrpt_data/config_files/rbpf-slam/`` in the MRPT sources, and are
installed with the ``mrpt_data`` package.

2.1. ``pfStandardProposal``: SIR with the standard proposal, any metric map
------------------------------------------------------------------------------

It works with :ref:`any metric map <tutorial-mrpt-maps-model>`, or a
combination of several of them, as long as an observation likelihood function
is implemented for the sensor observations in each map. It is usually not
recommended: the "standard" proposal distribution is the motion model (the
`actions <class_mrpt_obs_CActionCollection.html>`_), so most particles end up
in areas incompatible with the observations and resampling happens very often.
Only use it when the motion model is known to be very precise, as in the
range-only SLAM examples ``RO-SLAM_simulatedData_SOG.ini`` and
``RO-SLAM_simulatedData_MC.ini`` (see :ref:`ro_slam_solutions`).

2.2. ``pfAuxiliaryPFOptimal``: approximate optimal proposal, any metric map
------------------------------------------------------------------------------

This algorithm [1]_ [2]_ also works with any metric map or combination of
them, as long as an observation likelihood function exists for each map. It
approximates the optimal proposal distribution regardless of the quality of
the motion model, but the worse the motion model, the longer each iteration
takes. Example configuration files:

- ``gridmapping_optimal_sampling.ini``: grid mapping with one laser scanner
  and a mid-sized loop closure (about 100 m long).
- ``example_3_gridmaps.ini``: three grid maps, for three horizontal laser
  scanners at different heights.

.. figure:: images/rbpf_slam_gridmap_screenshot.png
   :alt: Grid mapping with the rbpf-slam application

   Grid mapping with a RBPF, with the ``rbpf-slam`` application.

2.3. ``pfOptimalProposal``: optimal proposal for grid maps
------------------------------------------------------------

This corresponds to the approximation of the optimal proposal introduced by
Grisetti et al. [3]_, also implemented outside MRPT in the popular
`GMapping <https://openslam-org.github.io/gmapping.html>`_. The MRPT
implementation relies on a version of ICP for grid maps. It requires
``pfOptimalProposal_mapSelection=0`` (see the comments in the example files).
Example configuration file:

- ``gridmapping_RBPF_grid_ICPbased_malaga.ini``: grid mapping with a mid-sized
  loop closure.

2.4. ``pfOptimalProposal``: optimal proposal for point maps
-------------------------------------------------------------

A variation of the method by Grisetti et al., applied to point clouds, which
are faster to update than grid maps. It requires
``pfOptimalProposal_mapSelection=3``. Example configuration files:

- ``gridmapping_RBPF_ICPbased_malaga.ini`` and
  ``gridmapping_RBPF_ICPbased_intel.ini``: point cloud mapping with a mid-sized
  loop closure.

``pfOptimalProposal_mapSelection=2`` selects a beacon map instead, but that
implementation is experimental and incomplete (for example, it does not update
the particle weights). For range-only SLAM, use ``pfStandardProposal`` or
``pfAuxiliaryPFOptimal`` instead: see :ref:`ro_slam_solutions`.

3. References
==============

.. [1] J.L. Blanco, J. González and J.A. Fernández-Madrigal, "An optimal
   filtering algorithm for non-parametric observation models in robot
   localization", IEEE International Conference on Robotics and Automation
   (ICRA), pp. 461-466, 2008.

.. [2] J.L. Blanco, J. González and J.A. Fernández-Madrigal, "Optimal
   filtering for non-parametric observation models: applications to
   localization and SLAM", The International Journal of Robotics Research,
   vol. 29, no. 14, pp. 1726-1742, 2010.

.. [3] G. Grisetti, C. Stachniss and W. Burgard, "Improved techniques for
   grid mapping with Rao-Blackwellized particle filters", IEEE Transactions on
   Robotics, vol. 23, no. 1, pp. 34-46, 2007.
