.. _tutorial-ransac:

===================================================================
RANSAC: robust model fitting
===================================================================

Random sample consensus (RANSAC) was introduced in :cite:`fischler1981random`
and is still widely used to fit models to data with outliers, e.g. in the
front-end of visual SLAM or visual odometry systems. MRPT provides a generic,
template-based C++ implementation, strongly based on the
`MATLAB functions by Peter Kovesi <https://www.peterkovesi.com/matlabfns/>`_,
plus ready-to-use detectors of planes and lines.

.. image:: images/math_ransac_examples_screenshot.webp
  :alt: RANSAC C++ examples

.. contents:: :local:

1. The RANSAC algorithm
=========================

Given :math:`N` data points and a model that can be fitted to a minimal
sample of :math:`s` points (e.g. :math:`s=2` for a 2D line, :math:`s=3` for a
plane), each RANSAC iteration:

1. draws a random minimal sample of :math:`s` distinct points, discarding
   degenerate ones (e.g. coincident points),
2. fits the model (or several candidate models) to that sample, and
3. counts the inliers: the points whose distance to the model is below a
   threshold.

The model with the largest set of inliers is kept. The number of iterations is
not fixed: after each new best model, with an inlier ratio :math:`w`, it is
updated to the number of iterations needed to draw at least one sample free of
outliers with a given probability :math:`p` (by default, 0.999):

.. math::

   N_{iters} = \left\lceil \frac{\log(1-p)}{\log(1-w^s)} \right\rceil

so RANSAC ends quickly when there are few outliers, up to a maximum number of
iterations (by default, 2000).

2. C++ API
============

The generic implementation is
`mrpt::math::RANSAC_Template <class_mrpt_math_RANSAC_Template.html>`_ (with
``mrpt::math::RANSAC`` as a shortcut for ``double`` precision). Its method
``execute()`` takes the dataset (by default, a matrix with one point per
column; other types are possible by providing ``ransacDatasetSize()`` for them)
and three user functions:

- ``fit_func``: fits one or more candidate models to a minimal sample, given
  the indices of its points.
- ``dist_func``: for a list of candidate models, selects the best one and
  returns the indices of its inliers for the given distance threshold.
- ``degen_func``: returns true if a minimal sample is degenerate.

It returns the best model and the indices of its inliers. See the
`plane fitting example <page_math_ransac_plane3d_example2.html>`_, which
defines a custom model and these functions.

`mrpt::math::ModelSearch <class_mrpt_math_ModelSearch.html>`_ is an alternative
implementation, where the model and data are defined by a single user class,
with both a RANSAC search (``ransacSingleModel()``) and a genetic-like
algorithm (``geneticSingleModel()``), which combines and mutates the minimal
samples of the best models found so far. See the
`model search example <page_math_model_search_example.html>`_.

All these are documented in the API group
`RANSAC and other model fitting algorithms <group_ransac_grp.html>`_.

3. Particular applications
============================

3.1. Fit a plane to 3D points
--------------------------------

The `plane fitting example <page_math_ransac_plane3d_example2.html>`_ uses
the generic ``RANSAC_Template`` directly, showing how to define custom models
and test functions.

.. image:: images/math_ransac_plane3d_example_screenshot.webp
  :alt: RANSAC C++ detect 3D plane from point cloud

3.2. Detect several planes or lines
--------------------------------------

These functions in ``<mrpt/math/ransac_applications.h>`` look for several planes
(or lines) in the data: RANSAC is run repeatedly, removing the inliers of each
detected model, until a run finds no model with at least the given number of
inliers. Since each run has a limited number of iterations, some models may be
missed:

- ``mrpt::math::ransac_detect_3D_planes()``: from three vectors with the
  :math:`x,y,z` coordinates of the points, or from a point map
  (e.g. ``mrpt::maps::CSimplePointsMap``).
- ``mrpt::math::ransac_detect_2D_lines()``: from two vectors with the
  :math:`x,y` coordinates of the points.

Both return a list of pairs: number of inliers, and the detected
``mrpt::math::TPlane`` or ``mrpt::math::TLine2D``:

.. code-block:: cpp

    #include <mrpt/math/CVectorDynamic.h>
    #include <mrpt/math/TLine2D.h>
    #include <mrpt/math/ransac_applications.h>

    mrpt::math::CVectorDouble xs, ys;
    // ... fill in the point coordinates ...

    std::vector<std::pair<size_t, mrpt::math::TLine2D>> lines;
    mrpt::math::ransac_detect_2D_lines(xs, ys, lines, 0.05 /*threshold*/, 10 /*min inliers*/);

    for (const auto& [nInliers, line] : lines)
    {
      std::cout << nInliers << " inliers: " << line.asString() << "\n";
    }

See the `complete example <page_math_ransac_examples.html>`_.

3.3. Data association with RANSAC
-----------------------------------

`This example <page_maps_ransac_data_association.html>`_ illustrates how
RANSAC can establish the pairings (the "data association" problem) between a
set of noisy 2D observations and another set of 2D predictions from a map,
estimating their relative pose at the same time. For example, it can be used
to match planar range-bearing landmarks against a 2D map, or a subset of image
keypoints against a larger image mosaic. It runs
``mrpt::tfest::se2_l2_robust()`` on all the potential pairings, a method
discussed in :cite:`blanco2013robust` (see also
:ref:`tutorial-icp-alignment`).

.. image:: images/maps_ransac_data_association_screenshot.webp
  :alt: MRPT RANSAC data association screenshot
