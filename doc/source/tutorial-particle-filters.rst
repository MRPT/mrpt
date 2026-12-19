.. _tutorial-particle-filters:

===========================================================================
Particle filters in MRPT
===========================================================================

This page describes the generic particle filter (PF) framework of the
`mrpt-bayes <group_mrpt_bayes_grp.html>`_ library, the theory behind its
filtering algorithms and resampling schemes, and how to average likelihoods
safely in log space. Particle filters are used all across MRPT, for example in
Monte Carlo localization (`pf-localization <page_app_pf-localization.html>`_)
and in RBPF-SLAM (see :ref:`tutorial-rbpf-slam`).

.. contents:: :local:

1. C++ classes
===============

- `mrpt::bayes::CParticleFilterCapable <class_mrpt_bayes_CParticleFilterCapable.html>`_:
  the interface that any particle-based PDF class must implement to be run by
  a ``CParticleFilter``.
- `mrpt::bayes::CParticleFilter <class_mrpt_bayes_CParticleFilter.html>`_:
  executes the iterations of the filter on a ``CParticleFilterCapable`` object.
- `mrpt::bayes::CParticleFilterData <class_mrpt_bayes_CParticleFilterData.html>`_:
  a container template for sets of weighted samples of any type, with the
  common memory-handling tasks. It is also used by classes that are not
  processed by a particle filter.

Both the filtering algorithm and the resampling scheme are selected
independently in the options structure
`mrpt::bayes::CParticleFilter::TParticleFilterOptions <struct_mrpt_bayes_CParticleFilter_TParticleFilterOptions.html>`_,
or in a configuration file with the keys ``PF_algorithm`` and
``resamplingMethod`` (by name, or by their numeric value):

- **PF algorithms** (``PF_algorithm``), described in :ref:`pf-algorithms`:

  - ``pfStandardProposal`` (0, default): standard proposal distribution, with
    weights given by the likelihood function.
  - ``pfAuxiliaryPFStandard`` (1): an auxiliary particle filter with the
    standard proposal distribution.
  - ``pfOptimalProposal`` (2): the exact optimal proposal distribution, where
    available (implementations usually approximate it).
  - ``pfAuxiliaryPFOptimal`` (3): the optimal proposal approximated with an
    auxiliary particle filter.

  In addition, ``adaptiveSampleSize`` selects whether the number of samples is
  dynamic. Not every combination of options is implemented for every problem.

- **Resampling schemes** (``resamplingMethod``), described in :ref:`pf-resampling`:

  - ``prMultinomial`` (0, default): standard selection with replacement
    (draws :math:`N` uniform random numbers).
  - ``prResidual`` (1): the residual or "remainder" method.
  - ``prStratified`` (2): one uniform sample is drawn in each of the :math:`N`
    subdivisions of the range :math:`(0,1]`.
  - ``prSystematic`` (3): a single uniform sample is drawn in the range
    :math:`[0,1/N)`.

An illustrative implementation of 2D tracking, which also demonstrates Kalman
filtering, is in the example `bayes_tracking_example <page_bayes_tracking_example.html>`_.

.. _pf-algorithms:

2. Particle filter algorithms
==============================

Let the filtered posterior be described by the following :math:`M` weighted
samples:

.. math::

   p(x_t|z_{1:t}) \approx \sum_{i=1}^M \omega^{(i)}_t \delta \left( x_t - x^{(i)}_t \right)

2.1. Sequential Importance Resampling, SIR (``pfStandardProposal``)
---------------------------------------------------------------------

Each particle is propagated with the motion model (the "standard" proposal
distribution), and its weight is then multiplied by the likelihood of the new
observation. It is simple, but if the motion model is much less precise than
the sensor, most particles end up in regions incompatible with the
observations and resampling happens often.

2.2. Auxiliary Particle Filter, APF (``pfAuxiliaryPFStandard``)
-----------------------------------------------------------------

This method was introduced by Pitt and Shephard [1]_. Let the posterior at
the previous step be given by the particles :math:`x^{(k)}_{t-1}` with weights
:math:`\omega^{(k)}_{t-1}`, for :math:`k=1,\dots,M`. Each step of the
algorithm first draws, for each new particle :math:`i`, the index
:math:`k^{(i)}` of the particle to be propagated from :math:`t-1` into the new
step :math:`t`. These indices are auxiliary variables, only used as an
intermediary step, hence the name of the algorithm. They are drawn according to
the previous weights and the likelihood of some reference point
:math:`\mu^{(k)}_t` predicted from :math:`x^{(k)}_{t-1}` with the transition
model :math:`x_t|x_{t-1}` (for example, its mean, or a sample from it):

.. math::

   P(k^{(i)}=k | z_t) \propto \omega^{(k)}_{t-1} \, p( z_t | \mu^{(k)}_t )

This is repeated for :math:`i=1,2,\dots,M`, and these indices are then used to
draw the conditional samples:

.. math::

   x_t^{(i)} \sim p( x_t | x^{(k^{(i)})}_{t-1})

Finally, the weights are updated to account for the mismatch between the
likelihood at the actual sample and at the predicted point
:math:`\mu_t^{(k^{(i)})}`:

.. math::

   \omega_t^{(i)} \propto \frac{p( z_t | x^{(i)}_t) } { p( z_t | \mu^{(k^{(i)})}_t) }

2.3. Optimal proposal (``pfOptimalProposal``)
------------------------------------------------

Samples are drawn from the exact optimal proposal distribution
:math:`p(x_t | x_{t-1}^{(i)}, z_t)`, where it is available. Usually only
approximations are possible: in RBPF-SLAM with grid maps, for example, this
method follows Grisetti et al. [2]_.

2.4. Approximate optimal sampling (``pfAuxiliaryPFOptimal``)
--------------------------------------------------------------

The optimal proposal is approximated by means of an auxiliary particle filter
and rejection sampling, which works with any observation model, even when no
closed-form expression is available [3]_. The worse the motion model, the
longer each iteration takes. The parameters
``pfAuxFilterOptimal_MaximumSearchSamples`` and ``max_loglikelihood_dyn_range``
in ``TParticleFilterOptions`` control this approximation.

.. _pf-resampling:

3. Resampling schemes
======================

This section reviews four strategies for resampling a set of particles whose
normalized weights are :math:`\omega^{[i]}`, for :math:`i=1,\dots,N`.

The methods are explained with a "wheel" whose perimeter is divided among the
particles, so that the length assigned to the :math:`i`-th particle is
proportional to its weight :math:`\omega^{[i]}`. Picking a random direction
in the wheel therefore picks a particle with a probability proportional to its
weight. For a formal description of the methods, see Douc, Cappé and
Moulines [4]_.

3.1. Multinomial (``prMultinomial``, default)
-----------------------------------------------

The most straightforward method: :math:`N` independent random numbers are
generated to pick particles from the old set. In the wheel analogy, this means
picking :math:`N` independent random directions. The name comes from the fact
that the duplication counts :math:`N_i` follow a multinomial distribution with
the weights as parameters.

.. image:: images/pf_resampling_multinomial.png
   :alt: Multinomial resampling

3.2. Residual (``prResidual``)
--------------------------------

This method has two stages. First, particles are sampled deterministically, by
taking :math:`N_i=\lfloor N \omega^{[i]} \rfloor` copies of the :math:`i`-th
particle. Then, multinomial sampling is performed with the residual weights:

.. math::

   \tilde{\omega}^{[i]}=\omega^{[i]} - N_i/N

.. image:: images/pf_resampling_residual.png
   :alt: Residual resampling

3.3. Stratified (``prStratified``)
------------------------------------

The wheel is divided into :math:`N` equally-sized segments. :math:`N` uniform
random numbers are drawn independently, as in multinomial sampling, but each
one is mapped into its own segment instead of the whole circumference.

.. image:: images/pf_resampling_stratified.png
   :alt: Stratified resampling

3.4. Systematic (``prSystematic``)
------------------------------------

Also called "universal sampling". This popular technique draws a single random
number, that is, one direction in the wheel, and the other :math:`N-1`
directions are fixed at :math:`1/N` increments from it.

.. image:: images/pf_resampling_systematic.png
   :alt: Systematic resampling

.. _pf-averaging-log-likelihoods:

4. Averaging log-likelihood values
===================================

4.1. Weighted log-likelihood values
-------------------------------------

The problem is to compute the weighted average of likelihood values
:math:`l_i`:

.. math::

   \bar{l} = \frac{1}{\sum_i \omega_i} \sum_i \omega_i \cdot l_i

Using **log-likelihoods** and **log-weights** extends the dynamic range and
avoids weights becoming zero. With log-weights :math:`l\omega_i` and
log-likelihoods :math:`ll_i` as inputs, the problem becomes:

.. math::

   \log \bar{l} = \log \left( \frac{1}{\sum_i e^{l\omega_i}} \sum_i  e^{l\omega_i} \cdot e^{ll_i} \right)
   = - \log \sum_i e^{l\omega_i} + \log \sum_i e^{l\omega_i+ll_i}

However, the exponential of very large or very small numbers overflows or
underflows. The solution is to shift the exponents of each sum by their own
maximum, and to correct for the shifts outside the sums:

.. math::

   l\omega_{max} = \max_i l\omega_i, \quad c = \max_i \left( l\omega_i + ll_i \right)

.. math::

   \log \bar{l} = - \log \sum_i e^{l\omega_i-l\omega_{max}} + \log \sum_i e^{l\omega_i+ll_i-c} + c - l\omega_{max}

Shifting the second sum by :math:`c`, rather than by
:math:`l\omega_{max} + ll_{max}`, matters when the largest weights and the
largest likelihoods belong to different samples: otherwise, all its terms could
underflow to zero.

This is implemented in ``mrpt::math::averageLogLikelihood()``, in ``<mrpt/math/data_utils.h>``
(the version with two arguments).

4.2. Unweighted log-likelihood values (arithmetic mean)
---------------------------------------------------------

If all samples have the same weight, the expression simplifies to:

.. math::

   \log \bar{l} = - \log N + \log \sum_{i=1}^N e^{ll_i-ll_{max}} + ll_{max}

This is the one-argument version of ``mrpt::math::averageLogLikelihood()``.

5. References
==============

.. [1] M.K. Pitt and N. Shephard, "Filtering via simulation: auxiliary
   particle filters", Journal of the American Statistical Association,
   vol. 94, pp. 590-599, 1999.

.. [2] G. Grisetti, C. Stachniss and W. Burgard, "Improved techniques for
   grid mapping with Rao-Blackwellized particle filters", IEEE Transactions on
   Robotics, vol. 23, no. 1, pp. 34-46, 2007.

.. [3] J.L. Blanco, J. González and J.A. Fernández-Madrigal, "An optimal
   filtering algorithm for non-parametric observation models in robot
   localization", IEEE International Conference on Robotics and Automation
   (ICRA), pp. 461-466, 2008.

.. [4] R. Douc, O. Cappé and E. Moulines, "Comparison of resampling schemes
   for particle filtering", International Symposium on Image and Signal
   Processing and Analysis (ISPA), 2005.
