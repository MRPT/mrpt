\defgroup mrpt_bayes_grp [mrpt-bayes]

Bayesian filtering algorithms

[TOC]

# Library mrpt-bayes

This C++ library is part of MRPT and can be installed in Debian-based systems with:

		sudo apt install libmrpt-bayes-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

All the classes are in the namespace mrpt::bayes.

## Kalman filters

A generic, templatized Kalman filter implementation (EKF and iterated EKF),
which only requires from the programmer to provide the system models and,
optionally, their Jacobians (otherwise, they are approximated numerically).

See mrpt::bayes::CKalmanFilterCapable and [the EKF tutorial](tutorial-ekf.html).

## Particle filters

A set of helper classes and functions to perform particle filtering. In this
case the algorithms are not as generic as in Kalman filtering, but the classes
serve to organize and unify the interface of different PF algorithms in MRPT:

- mrpt::bayes::CParticleFilterCapable: the interface of any particle-based
  PDF class, with the resampling algorithms.
- mrpt::bayes::CParticleFilter: runs the iterations of a particle filter on a
  CParticleFilterCapable object, with the algorithm and resampling method
  given in its options.
- mrpt::bayes::CParticleFilterData: a container of weighted samples of any
  type.
- mrpt::bayes::CRejectionSamplingCapable: a base class for drawing samples by
  rejection sampling.

See [particle filters in MRPT](tutorial-particle-filters.html) for the theory
of the algorithms and resampling schemes.

## Examples

- \ref bayes_tracking_example "bayes_tracking_example": EKF and particle filter tracking of a 2D
  target.
- \ref bayes_resampling_example "bayes_resampling_example": comparison of the resampling algorithms.
- \ref bayes_rejection_sampling_example "bayes_rejection_sampling_example": rejection sampling of a robot pose.
- Python: [mrpt_bayes_example.py](pymrpt_example_mrpt_bayes_example.html).

# Library contents
