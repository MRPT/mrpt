.. _tutorial-occupancy-grids:

===========================================================================
Occupancy grid maps
===========================================================================

An occupancy grid divides the space into a regular grid of cells, and keeps
for each cell the probability of it being occupied by an obstacle. Grids are
built from range sensors (laser scanners, sonars, depth cameras) and are used
for localization, SLAM, path planning and sensor simulation. This page
describes the theory behind them and their implementation in the
`mrpt-maps <group_mrpt_maps_grp.html>`_ library: cell representation,
insertion of observations, observation likelihood models, conversions and
related apps.

Occupancy grids are metric maps: they implement the generic interface
described in :ref:`tutorial-mrpt-maps-model`, so they can be used alone or as
part of a multi-metric map. Which observations can be inserted in, or
evaluated against, each kind of map is summarized in
`Maps and observations compatibility matrices <page_maps_observations.html>`_.

.. contents:: :local:

1. C++ classes
===============

- `mrpt::maps::COccupancyGridMap2D <class_mrpt_maps_COccupancyGridMap2D.html>`_:
  a planar grid, normally built from horizontal 2D laser scans. It grows
  automatically as new observations fall outside of its limits. This is the
  class described in most of this page.
- `mrpt::maps::COccupancyGridMap3D <class_mrpt_maps_COccupancyGridMap3D.html>`_:
  a dense 3D grid of voxels, with fixed limits. See :ref:`occgrid-3d`.
- `mrpt::maps::CLogOddsGridMap2D <struct_mrpt_maps_CLogOddsGridMap2D.html>`_,
  `mrpt::maps::CLogOddsGridMap3D <struct_mrpt_maps_CLogOddsGridMap3D.html>`_
  and `mrpt::maps::CLogOddsGridMapLUT <struct_mrpt_maps_CLogOddsGridMapLUT.html>`_:
  the log-odds update functions and look-up tables shared by both classes.

For large 3D environments, the sparse
`mrpt::maps::CVoxelMap <class_mrpt_maps_CVoxelMap.html>`_ and
`mrpt::maps::COctoMap <class_mrpt_maps_COctoMap.html>`_ are usually a better
choice than a dense voxel grid.

.. _occgrid-theory:

2. Theory: Bayesian update in log-odds form
============================================

Occupancy grids were introduced by Moravec and Elfes [1]_. Each cell
:math:`m_i` is a binary random variable, either *free* or *occupied*. Two
assumptions make the problem tractable: cells are independent
of each other, and the world is static. MRPT stores, for each cell, the
probability of it being **free**:

.. math::

   p_{i,t} = P(m_i = \text{free} | z_{1:t}, x_{1:t})

given all observations :math:`z_{1:t}` taken from the known robot poses
:math:`x_{1:t}`. This is the complement of the occupancy probability used in
most textbooks: both conventions lead to the same equations, with the sign of
the log-odds flipped. A value of 1 means certainly free, 0 certainly occupied,
and 0.5 unknown, which maps directly to an image where white is free space and
black are obstacles.

Applying Bayes rule to the latest observation, and the Markov assumption to
the previous ones:

.. math::

   P(m_i | z_{1:t}) = \frac{ p(z_t | m_i) \, P(m_i | z_{1:t-1}) }{ p(z_t | z_{1:t-1}) }

The measurement model :math:`p(z_t|m_i)` is hard to define for a single cell,
so it is rewritten with Bayes rule again,
:math:`p(z_t|m_i) = P(m_i|z_t) p(z_t) / P(m_i)`, in terms of an *inverse
sensor model* :math:`P(m_i|z_t)`: what one observation alone says about the
cell. Writing the same expression for the complementary event
:math:`\bar{m}_i` and dividing both, all the terms that do not depend on the
cell state cancel out:

.. math::

   \frac{P(m_i | z_{1:t})}{P(\bar{m}_i | z_{1:t})} =
   \frac{P(m_i | z_t)}{P(\bar{m}_i | z_t)} \cdot
   \frac{P(m_i | z_{1:t-1})}{P(\bar{m}_i | z_{1:t-1})} \cdot
   \frac{P(\bar{m}_i)}{P(m_i)}

Taking logarithms, with the log-odds function :math:`l(p) = \ln \frac{p}{1-p}`,
the update becomes a sum:

.. math::

   l_{i,t} = l_{i,t-1} + l\left( P(m_i | z_t) \right) - l_{i,0}

where :math:`l_{i,0}` is the log-odds of the prior. With the usual prior
:math:`P(m_i)=0.5`, :math:`l_{i,0}=0` and each observation just adds the
log-odds of the inverse sensor model to the cell. The probability is
recovered with:

.. math::

   p_{i,t} = \frac{1}{1 + e^{-l_{i,t}}}

Compared to updating probabilities directly, the log-odds form is cheaper (one
addition per cell), it is numerically stable near 0 and 1, and it can be
stored with small integers, as explained next.

.. _occgrid-storage:

3. Cell representation in MRPT
===============================

Cells are stored as 8-bit signed integers (the type
`mrpt::maps::OccGridCellTraits <struct_mrpt_maps_OccGridCellTraits.html>`_\ ``::cellType``,
that is, ``int8_t``), holding the log-odds of the cell being free, scaled by
16 and rounded:

.. math::

   c_i = \mathrm{round}\left( 16 \, l_i \right), \quad c_i \in [-127, 127]

so the log-odds have a resolution of 1/16. The cell size is fixed at 8 bits:
the 16-bit build option of older MRPT versions no longer exists, although
grid files saved with 16-bit cells can still be loaded.

Since :math:`|c_i| \le 127`, probabilities saturate at
:math:`1/(1+e^{-127/16}) \approx 0.9996` and :math:`0.0004`. Saturation is
not only a storage limit: it bounds the confidence of every cell, so the map
can still change if the environment does.

.. image:: images/occupancy_grid_logodds_lut.png
   :alt: Stored cell value as a function of the probability of the cell being free

Conversions between probabilities and cell values use static look-up tables,
built once by
`CLogOddsGridMapLUT <struct_mrpt_maps_CLogOddsGridMapLUT.html>`_ and exposed
as static methods:

- ``COccupancyGridMap2D::l2p(c)``: cell value to probability (a table with
  one ``float`` per possible cell value).
- ``COccupancyGridMap2D::l2p_255(c)``: cell value to a gray level in
  [0,255], used for fast conversions to images.
- ``COccupancyGridMap2D::p2l(p)``: probability to cell value. This table
  quantizes the input probability in 1/127 steps before computing the
  log-odds, so for example ``p2l(0.65)`` is 10, but ``p2l(0.95)`` is 45,
  which corresponds to 0.943.

Cells are modified with:

- ``getCell(cx,cy)``, ``setCell(cx,cy,p)``: read or overwrite a cell by its
  indices. ``getPos(x,y)`` and ``setPos(x,y,p)`` do the same from metric
  coordinates, and ``x2idx()``, ``y2idx()``, ``idx2x()``, ``idx2y()`` convert
  between both. Reading outside of the grid returns 0.5.
- ``updateCell(cx,cy,p)``: Bayesian fusion of an observation that says that the
  cell is free with probability ``p`` (``p<0.5`` is evidence of occupancy).
  It adds ``p2l(p)`` to the cell, with saturation.
- ``updateCell_fast_free()`` and ``updateCell_fast_occupied()``
  (from `CLogOddsGridMap2D <struct_mrpt_maps_CLogOddsGridMap2D.html>`_): the
  same update, with the log-odds increment and the saturation threshold
  precomputed, and without bounds checks. Use them in loops that update
  many cells with the same value.
- ``getRawMap()``: read-only access to the vector of raw cell values, stored
  row by row.

The grid is created with its limits and cell size (by default,
:math:`[-20,20] \times [-20,20]` m with 5 cm cells), which can be changed later
with ``setSize()`` (erases the contents) or ``resizeGrid()`` (keeps them, and
can only grow). One byte per cell means that, for example, a
:math:`100 \times 100` m grid with 5 cm cells takes 4 MB.

The following program shows the representation in action:

.. code-block:: cpp

   #include <mrpt/maps/COccupancyGridMap2D.h>

   #include <iostream>

   int main()
   {
     using mrpt::maps::COccupancyGridMap2D;

     // A 10x10 m grid with 5 cm cells, all cells initialized to 0.5 (unknown):
     COccupancyGridMap2D grid(-5.0f, 5.0f, -5.0f, 5.0f, 0.05f);
     std::cout << "Size: " << grid.getSizeX() << "x" << grid.getSizeY() << " cells\n";

     // Cell values are the probability of being *free*:
     grid.setPos(1.0f, 2.0f, 0.9f);  // by metric coordinates
     const int cx = grid.x2idx(1.0);
     const int cy = grid.y2idx(2.0);
     std::cout << "Cell (" << cx << "," << cy << "): p(free)=" << grid.getCell(cx, cy) << "\n";

     // Two Bayesian updates, each saying "occupied with probability 0.7":
     grid.updateCell(cx, cy, 0.3f);
     grid.updateCell(cx, cy, 0.3f);
     std::cout << "After 2 updates: p(free)=" << grid.getCell(cx, cy) << "\n";

     // Raw cell contents (int8_t log-odds) and the conversion functions:
     const COccupancyGridMap2D::cellType raw = grid.getRawMap().at(cx + cy * grid.getSizeX());
     std::cout << "Raw cell value: " << static_cast<int>(raw) << "\n";
     std::cout << "p2l(0.9)=" << static_cast<int>(COccupancyGridMap2D::p2l(0.9f))
               << " l2p(127)=" << COccupancyGridMap2D::l2p(127)
               << " l2p(-127)=" << COccupancyGridMap2D::l2p(-127) << "\n";
     return 0;
   }

Its output is:

.. code-block:: none

   Size: 200x200 cells
   Cell (119,139): p(free)=0.899121
   After 2 updates: p(free)=0.607663
   Raw cell value: 7
   p2l(0.9)=35 l2p(127)=0.999643 l2p(-127)=0.000356971

The cell starts at :math:`35 \approx 16 \ln 9`, and each update subtracts
``p2l(0.3)`` = 14, giving 7. The exact Bayesian result would be 0.623 instead
of 0.608: this is the price of quantization, irrelevant in practice since
cells are updated many times.

All the C++ examples in this page only need to be linked against the
``mrpt::mrpt_maps`` CMake target:

.. code-block:: cmake

   find_package(mrpt_maps REQUIRED)
   target_link_libraries(my_program mrpt::mrpt_maps)

.. _occgrid-insertion:

4. Inserting observations
==========================

Observations are inserted with the generic method
``CMetricMap::insertObservation(obs, robotPose)``, or indirectly, for example
with ``CMetricMap::loadFromSimpleMap()`` or by inserting into a
`CMultiMetricMap <class_mrpt_maps_CMultiMetricMap.html>`_ that contains the
grid. ``COccupancyGridMap2D`` accepts:

- `mrpt::obs::CObservation2DRangeScan <class_mrpt_obs_CObservation2DRangeScan.html>`_:
  2D laser scans. A scan is only inserted if it is horizontal, that is, if
  the pitch and roll of the sensor pose on the robot are within
  ``insertionOptions.horizontalTolerance``, and, if
  ``insertionOptions.useMapAltitude`` is true, only if the sensor height
  matches ``insertionOptions.mapAltitude``. This allows several grids at
  different heights in the same multi-metric map.
- `mrpt::obs::CObservationRange <class_mrpt_obs_CObservationRange.html>`_:
  range sensors with a wide beam, like sonars or IR rangers. Each reading is
  inserted as a cone with the sensor aperture (``sensorConeAperture``), from
  the pose of its own sensor and centered on its heading. With
  ``useMapAltitude``, only the readings of sensors at ``mapAltitude`` are
  inserted.

Other observation types are ignored, and ``insertObservation()`` returns
``false``. The grid grows automatically to make room for the new
observation, with an extra margin.

4.1. The inverse sensor model
-------------------------------

For each range in a scan, the cells traversed by the beam receive evidence of
being free, and the cell at the measured range receives evidence of being
occupied. Beams are traced with integer fixed-point arithmetic. With the
cell values of :ref:`occgrid-storage`, the updates are:

.. math::

   c_i \leftarrow \min \left( c_i + \Delta_{\text{free}}, \; 127 \right)
   \quad \text{(cells along the beam)}

.. math::

   c_i \leftarrow \max \left( c_i - 3 \Delta_{\text{occ}}, \; -127 \right)
   \quad \text{(cell at the end of the beam)}

with :math:`\Delta_{\text{occ}}` = ``p2l(maxOccupancyUpdateCertainty)`` and
:math:`\Delta_{\text{free}}` = ``p2l(maxFreenessUpdateCertainty)``, or
:math:`\Delta_{\text{occ}}` if the latter is 0 (the default). Evidence of
occupancy is three times stronger than evidence of free space: one hit
cancels three beams passing through the same cell. With the default
certainty of 0.65 (:math:`\Delta = 10`), a cell becomes 0.65 free after being
crossed once, and 0.13 free (that is, 0.87 occupied) after being hit once.

Some details of the model:

- Ranges beyond ``maxDistanceInsertion`` are truncated: the beam marks free
  cells up to that distance, but no occupied cell.
- Invalid ranges (no echo) are ignored, unless
  ``considerInvalidRangesAsFreeSpace`` is true (the default): then, free
  space is marked up to half of the last valid range (with certainty
  ``maxFreenessInvalidRanges``, if beam widening is disabled).
- With ``decimation`` = N, only one out of every N ranges is inserted.

4.2. Beam widening
-------------------

By default, each range is inserted as a single line of cells. Far from the
sensor, consecutive beams are separated by more than one cell, so some cells
between them are never updated. If ``wideningBeamsWithDistance`` is true, each
beam is instead inserted as a triangle that covers its angular width, which
fills those gaps at a higher cost. Below, the same scan inserted with both
methods:

.. image:: images/occupancy_grid_beam_widening.png
   :alt: A laser scan inserted with and without beam widening

4.3. Insertion options
-----------------------

The options are in the member ``insertionOptions``, of type
`COccupancyGridMap2D::TInsertionOptions <class_mrpt_maps_COccupancyGridMap2D_TInsertionOptions.html>`_.
In configuration files, they are read with the same names (see
:ref:`occgrid-config`):

.. list-table::
   :header-rows: 1
   :widths: 30 12 58

   * - Key
     - Default
     - Description
   * - ``maxOccupancyUpdateCertainty``
     - 0.65
     - Certainty in [0.5,1] of each occupied evidence. See above.
   * - ``maxFreenessUpdateCertainty``
     - 0
     - Certainty in [0.5,1] of each free evidence (0: same as above).
   * - ``maxFreenessInvalidRanges``
     - 0
     - Like the previous one, for rays without echo, if beam widening is
       disabled (0: same as ``maxOccupancyUpdateCertainty``).
   * - ``maxDistanceInsertion``
     - 15
     - Ranges are truncated to this distance (meters).
   * - ``considerInvalidRangesAsFreeSpace``
     - true
     - Insert free space along rays without echo.
   * - ``decimation``
     - 1
     - Insert one out of every N ranges.
   * - ``wideningBeamsWithDistance``
     - false
     - Insert beams as triangles instead of lines (see above).
   * - ``horizontalTolerance``
     - 0.05 deg
     - Maximum pitch and roll of a 2D scan to be inserted. In degrees in
       configuration files, in radians in C++.
   * - ``useMapAltitude``, ``mapAltitude``
     - false, 0
     - Only insert scans taken at this height (with a tolerance of 1 mm).
   * - ``CFD_features_gaussian_size``, ``CFD_features_median_size``
     - 1, 3
     - Sizes of the Gaussian and median filters used by
       ``getAsImageFiltered()``.

.. _occgrid-likelihood:

5. Observation likelihood models
=================================

Particle filters for localization and SLAM need the likelihood
:math:`p(z|x,m)` of an observation :math:`z` taken from a robot pose
:math:`x` in the map :math:`m`. Grids provide it through
``CMetricMap::computeObservationLikelihood(obs, pose)``, which returns a
**log-likelihood**. Likelihoods are implemented for
``CObservation2DRangeScan`` (except for non-horizontal scans, and scans at a
different height if ``useMapAltitude`` is set). Observations that a method
cannot evaluate get a neutral log-likelihood of 0, but ``lmConsensusOWA`` throws
an exception for horizontal scans with fewer points than its weights (see
below). The model is selected with ``likelihoodOptions.likelihoodMethod``, of
type `COccupancyGridMap2D::TLikelihoodMethod <enum_mrpt_maps_COccupancyGridMap2D_TLikelihoodMethod.html>`_:

.. list-table::
   :header-rows: 1
   :widths: 32 8 60

   * - Method
     - Value
     - Summary
   * - ``lmMeanInformation``
     - 0
     - Information gain of inserting the scan.
   * - ``lmRayTracing``
     - 1
     - Beam model: compares measured and simulated ranges.
   * - ``lmConsensus``
     - 2
     - Range-scan likelihood consensus.
   * - ``lmCellsDifference``
     - 3
     - Agreement between the map and a local grid built from the scan.
   * - ``lmLikelihoodField_Thrun``
     - 4
     - Likelihood field (**default**).
   * - ``lmLikelihoodField_II``
     - 5
     - A variation of the likelihood field.
   * - ``lmConsensusOWA``
     - 6
     - Consensus with an ordered weighted average.

In configuration files, ``likelihoodMethod`` accepts either the name or the
value. In the following, :math:`\mathbf{p}_k` are the scan points in map
coordinates for the evaluated pose, and :math:`\sigma`, :math:`z_{hit}`,
:math:`z_{rand}` and :math:`z_{max}` are the options ``LF_stdHit``,
``LF_zHit``, ``LF_zRandom`` and ``LF_maxRange``.

5.1. Likelihood field (``lmLikelihoodField_Thrun``)
-----------------------------------------------------

The likelihood field model [2]_ ignores the beam geometry, and evaluates each
scan point by its distance :math:`d_k` to the closest occupied cell
(:math:`p(\text{free}) < 0.5`):

.. math::

   \ln p(z|x,m) = \sum_k \ln \left( z_{hit} \, e^{-\frac{d_k^2}{2\sigma^2}} + \frac{z_{rand}}{z_{max}} \right)

The search for the closest occupied cell is limited to ``LF_maxCorrsDistance``
meters, which is also the value of :math:`d_k` when there is none.
Each term of the sum is computed at the centers of the four cells around the
point, and bilinearly interpolated, so the likelihood varies smoothly with
the pose. The values at cell centers are also cached (if ``enableLikelihoodCache`` is true, the default), so evaluating many
particles in the same map is fast. The cache uses 8 bytes per cell, and it is
invalidated whenever the map changes (also through ``updateCell()``), except
through ``updateCell_fast_*()``: disable the cache if the map is modified with
them between evaluations. Other options:

- ``LF_decimation``: use one out of every N scan points (default: 5; all
  points are used for scans with fewer than 10 points).
- ``LF_useSquareDist``: use :math:`d_k^4` instead of :math:`d_k^2`, for a
  sharper kernel.
- ``LF_alternateAverageMethod``: return the logarithm of the mean
  per-point likelihood instead of the sum of logarithms. The sum assumes
  that all points are independent, which makes the likelihood function
  overconfident (very peaked) for scans with many points; averaging gives a
  much flatter function [3]_.

This model is smooth, fast and robust to small map errors, which is why it
is the default one. The same computation is available for any point cloud
with ``computeLikelihoodField_Thrun(points, relativePose)``.

5.2. Likelihood field II (``lmLikelihoodField_II``)
-----------------------------------------------------

For each point, it averages over the square window of cells within
``LF_maxCorrsDistance`` a mixture of a uniform term for free cells and a
Gaussian on the distance :math:`d_{kj}` to each cell :math:`j`, weighted by
its occupancy:

.. math::

   \ell_k = \frac{1}{|W_k|} \sum_{j \in W_k} \left( \frac{p_j}{z_{max}} +
   (1-p_j) \, e^{-\frac{d_{kj}^2}{2\sigma^2}} \right)

where :math:`p_j` is the probability of cell :math:`j` being free. The
result is the **mean** of :math:`\ln \ell_k` over the points (the logarithm of
the mean :math:`\ell_k` if ``LF_alternateAverageMethod`` is set). It has no
cache, and it is much slower than the previous method.

5.3. Beam model (``lmRayTracing``)
------------------------------------

The scan expected from the pose is simulated by ray tracing in the grid
(cells with :math:`p(\text{occupied}) \ge 0.45`, including unknown cells,
stop the simulated beams), and each measured range :math:`r_k` is compared
with its simulated counterpart :math:`\hat{r}_k`:

.. math::

   \ln p(z|x,m) = \sum_k \ln \left( \frac{0.1}{r_{max}} + 0.9 \, e^{-\frac{\min(|r_k - \hat{r}_k|, 2)^2}{2\sigma_r^2}} \right)

where :math:`r_{max}` is the maximum range of the sensor and
:math:`\sigma_r` = ``rayTracing_stdHit``. Only one out of every
``rayTracing_decimation`` rays is evaluated (default: 10). This is the classic
beam model [2]_: physically meaningful, but slower and much less smooth than
the likelihood field, since a small change in the pose can make a beam hit a
different obstacle.

5.4. Consensus (``lmConsensus``)
---------------------------------

The range-scan likelihood consensus [3]_ evaluates how many scan points fall
on occupied cells:

.. math::

   \ln p(z|x,m) = \gamma \ln \left( \frac{1}{N} \sum_{k=1}^{N} \left( 1 - p(\mathbf{p}_k) \right) \right)

where :math:`p(\mathbf{p}_k)` is the probability of being free of the cell
containing the point, and :math:`\gamma` = ``consensus_pow`` (default: 5)
sharpens the result. Use ``consensus_takeEachRange`` to decimate the points.
It is intended for precise sensors, where most points of a correctly
localized scan fall exactly on occupied cells.

5.5. Consensus with OWA (``lmConsensusOWA``)
----------------------------------------------

Each point gets the mean occupancy of the :math:`3 \times 3` cells around it.
These values are sorted in descending order, and the log-likelihood is the
logarithm of their weighted sum with the weights ``OWA_weights`` (an ordered
weighted average). The
number of weights (default: 100 weights of 0.01) is the number of points
fused, so the scan must have at least that many points.

5.6. Cells difference (``lmCellsDifference``)
-----------------------------------------------

The scan is inserted in a temporary :math:`20 \times 20` m grid centered at the
pose, and the likelihood is the fraction of the cells observed in it whose
state (free or occupied) agrees with the map. It is much slower than the
other methods.

5.7. Mean information (``lmMeanInformation``)
-----------------------------------------------

The scan is inserted virtually, without modifying the map, and the
likelihood is the mean information :math:`1 - h_i / \ln 2` of the cells it
would update (where :math:`h_i` is the entropy of the updated cell), raised to
the power ``MI_exponent``. Only one out of every ``MI_skip_rays`` rays is
used, and the insertion distance is scaled by ``MI_ratio_max_distance``. Since it reuses the
insertion code, it temporarily modifies the internal state of the map, so it
must not be called from several threads at once.

5.8. Likelihood options
-------------------------

The options are in the member ``likelihoodOptions``, of type
`COccupancyGridMap2D::TLikelihoodOptions <class_mrpt_maps_COccupancyGridMap2D_TLikelihoodOptions.html>`_:

.. list-table::
   :header-rows: 1
   :widths: 30 14 56

   * - Key
     - Default
     - Used by
   * - ``likelihoodMethod``
     - ``lmLikelihoodField_Thrun``
     - All (selects the method).
   * - ``LF_stdHit``, ``LF_zHit``, ``LF_zRandom``
     - 0.35, 0.95, 0.05
     - Likelihood fields (:math:`\sigma`, :math:`z_{hit}`, :math:`z_{rand}`).
   * - ``LF_maxRange``
     - 81
     - Likelihood fields (:math:`z_{max}`).
   * - ``LF_maxCorrsDistance``
     - 0.3
     - Likelihood fields (search radius, meters).
   * - ``LF_decimation``
     - 5
     - Likelihood fields.
   * - ``LF_useSquareDist``, ``LF_alternateAverageMethod``
     - false, false
     - Likelihood fields (see above).
   * - ``enableLikelihoodCache``
     - true
     - ``lmLikelihoodField_Thrun``.
   * - ``rayTracing_stdHit``
     - 1.0
     - ``lmRayTracing`` (:math:`\sigma_r`).
   * - ``consensus_pow``, ``consensus_takeEachRange``
     - 5, 1
     - ``lmConsensus``.
   * - ``OWA_weights``
     - 100 x 0.01
     - ``lmConsensusOWA``.
   * - ``MI_exponent``, ``MI_skip_rays``, ``MI_ratio_max_distance``
     - 2.5, 10, 1.5
     - ``lmMeanInformation``.

5.9. Example
-------------

This program builds a grid from a sample scan, and evaluates the
log-likelihood of the same scan from the true pose and from poses shifted
along :math:`x`, with three methods:

.. code-block:: cpp

   #include <mrpt/maps/COccupancyGridMap2D.h>
   #include <mrpt/obs/CObservation2DRangeScan.h>
   #include <mrpt/obs/stock_observations.h>
   #include <mrpt/poses/CPose3D.h>

   #include <cstdio>

   int main()
   {
     using mrpt::maps::COccupancyGridMap2D;
     using mrpt::poses::CPose3D;

     // A sample 2D laser scan shipped with MRPT:
     mrpt::obs::CObservation2DRangeScan scan;
     mrpt::obs::stock_observations::example2DRangeScan(scan);

     // Build a map by inserting the scan at the origin. The grid grows as needed.
     COccupancyGridMap2D grid(-10.0f, 10.0f, -10.0f, 10.0f, 0.05f);
     grid.insertionOptions.maxDistanceInsertion = 30.0f;
     grid.insertObservation(scan, CPose3D(0, 0, 0, 0, 0, 0));
     grid.saveAsBitmapFile("grid.png");

     // Log-likelihood of the same scan from the true pose and from shifted poses:
     for (const auto method : {COccupancyGridMap2D::lmLikelihoodField_Thrun,
                               COccupancyGridMap2D::lmRayTracing, COccupancyGridMap2D::lmConsensus})
     {
       grid.likelihoodOptions.likelihoodMethod = method;
       std::printf(
           "%-24s", mrpt::typemeta::TEnumType<COccupancyGridMap2D::TLikelihoodMethod>::value2name(
                        method)
                        .c_str());
       for (const double dx : {0.0, 0.1, 0.5})
       {
         const double logLik = grid.computeObservationLikelihood(scan, CPose3D(dx, 0, 0, 0, 0, 0));
         std::printf(" dx=%.1f: %8.2f", dx, logLik);
       }
       std::printf("\n");
     }
     return 0;
   }

Output:

.. code-block:: none

   lmLikelihoodField_Thrun  dx=0.0:    -2.49 dx=0.1:    -3.13 dx=0.5:    -8.86
   lmRayTracing             dx=0.0:   -20.80 dx=0.1:   -23.37 dx=0.5:   -29.24
   lmConsensus              dx=0.0:    -0.70 dx=0.1:    -2.94 dx=0.5:    -4.11

The absolute values of different methods are not comparable, only the
differences between poses for the same method matter. To see the shape of
each likelihood function over a grid of poses, run the example
`maps_gridmap_likelihood_characterization <page_maps_gridmap_likelihood_characterization.html>`_.

6. Other operations
====================

- **Sensor simulation**: ``laserScanSimulator()`` simulates a 2D laser scan
  from a given pose, with optional range and bearing noise, and
  ``sonarSimulator()`` does the same for a ``CObservationRange``.
  ``laserScanSimulatorWithUncertainty()`` also propagates the uncertainty of
  the robot pose to the simulated ranges. They are used by the apps
  `simul-gridmap <page_app_simul-gridmap.html>`_ and
  :ref:`app_GridmapNavSimul`.
- **Matching**: ``determineMatching2D()`` pairs the points of a points map
  with the closest occupied cells, as used by ICP (see
  :ref:`tutorial-icp-alignment`). The grid also implements the
  `NearestNeighborsCapable <class_mrpt_maps_NearestNeighborsCapable.html>`_
  interface, whose searches return the closest occupied cells.
- **Entropy and information**: ``computeEntropy()`` fills a
  `TEntropyInfo <struct_mrpt_maps_COccupancyGridMap2D_TEntropyInfo.html>`_
  structure, a measure of the uncertainty of the whole map [3]_:

  .. math::

     H = \sum_i -p_i \ln p_i - (1-p_i) \ln (1-p_i), \quad
     I = \sum_{i \in \mathcal{M}} \left( 1 - \frac{h_i}{\ln 2} \right)

  where :math:`h_i` is the entropy of cell :math:`i` and :math:`\mathcal{M}`
  is the set of cells that are not unknown (:math:`p_i \ne 0.5`). It also
  returns their count and area (``effectiveMappedCells``,
  ``effectiveMappedArea``), and the averages per mapped cell.
- **Voronoi diagram**: ``buildVoronoiDiagram()`` computes the Voronoi diagram
  of the free space and the clearance of its cells, ``findCriticalPoints()``
  its critical points, and ``computeClearance()`` the distance from a cell to
  the closest obstacles. See the example
  `maps_gridmap_voronoi_example <page_maps_gridmap_voronoi_example.html>`_.
- **Other**: ``computePathCost()`` averages the probabilities of the cells
  along a segment, and ``subSample()`` reduces the resolution by an integer
  factor, averaging cells.

.. _occgrid-conversions:

7. Conversions, saving and loading
===================================

7.1. Images
------------

``getAsImage(img, params)`` returns an
`mrpt::img::CImage <class_mrpt_img_CImage.html>`_ with one pixel per cell, whose
gray level is :math:`255 \, p(\text{free})`: white is free, black occupied and
gray unknown. The first image row is the largest :math:`y` of the grid, so
the image shows the map with :math:`y` pointing up. The parameters
(`TGetAsImageParams <struct_mrpt_maps_COccupancyGridMap2D_TGetAsImageParams.html>`_)
allow flipping the image vertically (``verticalFlip``), creating an RGB image
(``forceRGB``), or using only three gray levels for free, occupied and unknown
cells (``tricolor``). ``saveAsBitmapFile(file)`` saves the image to a file,
whose format is given by its extension, and ``getAsImageFiltered()`` applies a
Gaussian and a median filter to the image.

The opposite conversion, ``loadFromBitmapFile(file, resolution, origin)`` or
``loadFromBitmap(img, resolution, origin)``, creates a grid from an image
(for example, a floor plan), taking the gray level of each pixel as the
probability of being free, clamped to [0.01, 0.99]. ``resolution`` is the
size of one pixel in meters, and ``origin`` the pixel coordinates of the
origin of the map, with :math:`x` counting columns from the left, and
:math:`y` rows from the **bottom** of the image upwards. By default, the
origin is at the image center. The app
`image2gridmap <page_app_image2gridmap.html>`_ does this conversion from the
command line.

7.2. ROS map_server maps
--------------------------

``loadFromROSMapServerYAML(yamlFile)``, or the static
``FromROSMapServerYAML(yamlFile)``, read a map in the ROS ``map_server``
format: a YAML file with the image file name, the resolution, the origin, the
``occupied_thresh`` and ``free_thresh`` thresholds, ``negate``, and the
optional ``mode`` (``trinary``, the default, or ``scale``). The orientation of
the origin is ignored. The app
`ros-map-yaml2mrpt <page_app_ros-map-yaml2mrpt.html>`_ converts these files to
MRPT grid files.

7.3. Other representations
----------------------------

- ``saveMetricMapRepresentationToFile(prefix)`` writes ``<prefix>.png`` (as
  ``saveAsBitmapFile()``) and ``<prefix>_limits.txt``, a text file with the
  metric limits of the grid, ``[x_min x_max y_min y_max]``, so other
  programs can convert image pixels into metric coordinates.
- ``getAsPointCloud(points, threshold)`` returns a 2D
  `CSimplePointsMap <class_mrpt_maps_CSimplePointsMap.html>`_ with the
  centers of the occupied cells (:math:`p(\text{free})` below ``threshold``)
  that border on free space.
- ``getVisualization()`` returns a 3D object for
  `mrpt-viz <group_mrpt_viz_grp.html>`_ scenes: a textured plane at height
  ``mapAltitude``, with unknown cells transparent.

7.4. Binary files
------------------

Grids are `CSerializable <class_mrpt_serialization_CSerializable.html>`_
objects. Their binary serialization keeps the cells, the limits, the
resolution and most of the options. By convention, these files have the
extension ``.gridmap`` or ``.gridmap.gz``, and they are written compressed with
`CCompressedOutputStream <class_mrpt_io_CCompressedOutputStream.html>`_
(zstd compression by default, despite the ``.gz`` extension) and read with
`CCompressedInputStream <class_mrpt_io_CCompressedInputStream.html>`_, which
detects the compression format automatically.

The following program loads a grid from an image, and saves it in all these
formats:

.. code-block:: cpp

   #include <mrpt/img/CImage.h>
   #include <mrpt/io/CCompressedInputStream.h>
   #include <mrpt/io/CCompressedOutputStream.h>
   #include <mrpt/maps/COccupancyGridMap2D.h>
   #include <mrpt/maps/CSimplePointsMap.h>
   #include <mrpt/serialization/CArchive.h>

   #include <iostream>

   int main(int argc, char** argv)
   {
     using mrpt::maps::COccupancyGridMap2D;
     if (argc != 2)
     {
       std::cerr << "Usage: " << argv[0] << " <map_image.png>\n";
       return 1;
     }

     // Image -> grid: 5 cm per pixel, map origin at the image center (default):
     COccupancyGridMap2D grid;
     if (!grid.loadFromBitmapFile(argv[1], 0.05f))
     {
       return 1;
     }
     std::cout << grid.asString() << "\n";

     // Grid -> image (one pixel per cell; white=free, black=occupied):
     COccupancyGridMap2D::TGetAsImageParams imgParams;
     imgParams.tricolor = true;  // only free, occupied and unknown
     mrpt::img::CImage img;
     grid.getAsImage(img, imgParams);
     if (!img.saveToFile("map_tricolor.png"))
     {
       return 1;
     }

     // Writes "map.png" and "map_limits.txt":
     grid.saveMetricMapRepresentationToFile("map");

     // Occupied cells bordering free space, as a 2D point cloud:
     mrpt::maps::CSimplePointsMap pts;
     grid.getAsPointCloud(pts);
     std::cout << "Obstacle points: " << pts.size() << "\n";

     // Binary serialization (zstd compression by default):
     {
       mrpt::io::CCompressedOutputStream f("map.gridmap.gz");
       mrpt::serialization::archiveFrom(f) << grid;
     }
     COccupancyGridMap2D grid2;
     {
       mrpt::io::CCompressedInputStream f("map.gridmap.gz");  // format auto-detected
       mrpt::serialization::archiveFrom(f) >> grid2;
     }
     std::cout << "Reloaded: " << grid2.getSizeX() << "x" << grid2.getSizeY() << " cells\n";
     return 0;
   }

With the sample image ``datasets/graphslam-engine-demos/basic_map.png`` of
the ``mrpt_data`` package (640x400 pixels) as argument, it prints:

.. code-block:: none

   2D gridmap, extending from (-16.000000,-10.000000) to (16.000000,10.000000), cell size=0.050000
   Obstacle points: 4838
   Reloaded: 640x400 cells

.. _occgrid-config:

8. Configuration files
=======================

Apps such as `pf-localization <page_app_pf-localization.html>`_,
`rbpf-slam <page_app_rbpf-slam.html>`_, `icp-slam <page_app_icp-slam.html>`_
or `observations2map <page_app_observations2map.html>`_ define their maps in
INI files, read by
`TSetOfMetricMapInitializers::loadFromConfigFile() <class_mrpt_maps_TSetOfMetricMapInitializers.html>`_.
A main section gives the number of maps of each type (``occupancyGrid_count``
for 2D grids; ``COccupancyGridMap2D_count`` is also accepted), and each map
has up to three sections, named after the main section, the map type as
written in the ``_count`` key, and the map index:

- ``<section>_occupancyGrid_NN_creationOpts``: ``min_x``, ``max_x``,
  ``min_y``, ``max_y`` and ``resolution`` (default: :math:`[-10,10] \times [-10,10]`
  m, with 10 cm cells), plus the generic options of
  `TMapGenericParams <class_mrpt_maps_TMapGenericParams.html>`_
  (``enableSaveAs3DObject``, ``enableObservationLikelihood``,
  ``enableObservationInsertion``).
- ``<section>_occupancyGrid_NN_insertOpts``: the insertion options.
- ``<section>_occupancyGrid_NN_likelihoodOpts``: the likelihood options.

Missing keys keep their default values. For example, this file (``maps.ini``):

.. code-block:: ini

   [MAPS]
   occupancyGrid_count = 1

   [MAPS_occupancyGrid_00_creationOpts]
   min_x = -10
   max_x = 10
   min_y = -10
   max_y = 10
   resolution = 0.05

   [MAPS_occupancyGrid_00_insertOpts]
   maxDistanceInsertion = 20
   maxOccupancyUpdateCertainty = 0.65
   considerInvalidRangesAsFreeSpace = true
   wideningBeamsWithDistance = false

   [MAPS_occupancyGrid_00_likelihoodOpts]
   likelihoodMethod = lmLikelihoodField_Thrun
   LF_decimation = 5
   LF_stdHit = 0.20
   LF_maxCorrsDistance = 0.50
   LF_zHit = 0.95
   LF_zRandom = 0.05
   LF_maxRange = 30

is loaded into a multi-metric map with:

.. code-block:: cpp

   #include <mrpt/config/CConfigFile.h>
   #include <mrpt/maps/CMultiMetricMap.h>
   #include <mrpt/maps/COccupancyGridMap2D.h>

   #include <iostream>

   int main()
   {
     mrpt::maps::TSetOfMetricMapInitializers mapInits;
     mapInits.loadFromConfigFile(mrpt::config::CConfigFile("maps.ini"), "MAPS");

     mrpt::maps::CMultiMetricMap theMap;
     theMap.setListOfMaps(mapInits);

     auto grid = theMap.mapByClass<mrpt::maps::COccupancyGridMap2D>();
     std::cout << grid->asString() << "\n";
     std::cout << "LF_stdHit=" << grid->likelihoodOptions.LF_stdHit << "\n";
     return 0;
   }

Complete, real-world examples are the configuration files of the
``mrpt_data`` package, under ``config_files/pf-localization/`` and
``config_files/rbpf-slam/``.

.. _occgrid-3d:

9. 3D occupancy grids
======================

`COccupancyGridMap3D <class_mrpt_maps_COccupancyGridMap3D.html>`_ applies the
same model to a dense 3D grid of voxels: one ``int8_t`` per voxel, with the
log-odds of being free, the same look-up tables, and the same update rule
(free voxels along each ray, and an occupied voxel, with 3 times the weight,
at its end). The differences with the 2D grid are:

- Its limits are fixed: set them in the constructor, ``setSize()`` or
  ``resizeGrid()``. Rays starting outside of the grid are ignored, and rays
  are clipped at its borders. Memory grows with the volume (1 byte per voxel),
  so keep the extension and resolution reasonable, or use
  `CVoxelMap <class_mrpt_maps_CVoxelMap.html>`_ for large areas.
- It accepts ``CObservation2DRangeScan``,
  `CObservation3DRangeScan <class_mrpt_obs_CObservation3DRangeScan.html>`_
  (depth images, decimated by ``insertionOptions.decimation_3d_range``) and
  `CObservationPointCloud <class_mrpt_obs_CObservationPointCloud.html>`_.
  Rays can also be inserted directly with ``insertRay(sensor, end)`` and
  ``insertPointCloud(sensorCenter, points)``.
- Voxels are read and written with ``getCellFreeness()``,
  ``setCellFreeness()``, ``getFreenessByPos()`` and ``setFreenessByPos()``.
- Observation likelihoods are not implemented:
  ``canComputeObservationLikelihood()`` returns false.
- ``getAsOctoMapVoxels()`` and ``getVisualization()`` create a 3D view of the
  voxels, controlled by
  `renderingOptions <struct_mrpt_maps_COccupancyGridMap3D_TRenderingOptions.html>`_.

Its insertion options
(`TInsertionOptions <class_mrpt_maps_COccupancyGridMap3D_TInsertionOptions.html>`_)
are ``maxDistanceInsertion``, ``maxOccupancyUpdateCertainty``,
``maxFreenessUpdateCertainty`` and ``decimation``, with the same meaning as in
2D, plus ``decimation_3d_range`` (1 to 255) and ``raytraceEmptyCells`` (if
false, only the end voxel of each ray is updated). When inserting observations
or with ``insertPointCloud()``, rays longer than ``maxDistanceInsertion``
(default: 15 m) are truncated, without an occupied voxel at their end: raise it
to insert long-range LiDAR scans. ``insertPointCloud()`` also takes a
``maxValidRange``: points farther than it from the sensor are not echoes, and
leave no occupied voxel either. ``insertRay()`` inserts the given ray as is,
without these limits. In
configuration files, its map type name is ``COccupancyGridMap3D``, and its
``creationOpts`` section also has ``min_z`` and ``max_z``.

.. code-block:: cpp

   #include <mrpt/maps/COccupancyGridMap3D.h>
   #include <mrpt/obs/CObservation2DRangeScan.h>
   #include <mrpt/obs/stock_observations.h>
   #include <mrpt/poses/CPose3D.h>

   #include <iostream>

   int main()
   {
     // Fixed-size voxel grid: 30x20x3 m, 10 cm voxels (1.8 M voxels, 1 byte each).
     mrpt::maps::COccupancyGridMap3D grid({-10.0, -10.0, -1.0}, {20.0, 10.0, 2.0}, 0.10f);

     // A 2D scan, taken by a sensor 0.5 m above the ground:
     mrpt::obs::CObservation2DRangeScan scan;
     mrpt::obs::stock_observations::example2DRangeScan(scan);
     grid.insertObservation(scan, mrpt::poses::CPose3D(0, 0, 0.5, 0, 0, 0));

     // A single ray, from a sensor to an obstacle 2 m away:
     grid.insertRay({0.05, -5.05, 1.05}, {2.05, -5.05, 1.05});

     std::cout << "p(free) half way: " << grid.getFreenessByPos(1.05f, -5.05f, 1.05f) << "\n";
     std::cout << "p(free) at end:   " << grid.getFreenessByPos(2.05f, -5.05f, 1.05f) << "\n";
     std::cout << "p(free) elsewhere: " << grid.getFreenessByPos(-9.0f, 9.0f, 1.5f) << "\n";
     return 0;
   }

Output:

.. code-block:: none

   p(free) half way: 0.651355
   p(free) at end:   0.132964
   p(free) elsewhere: 0.5

See also the example
`maps_gridmap3D_simple <page_maps_gridmap3D_simple.html>`_.

10. Performance
================

The example
`maps_gridmap_benchmark <page_maps_gridmap_benchmark.html>`_ measures the
most common operations on a grid with 4 cm cells, with the sample 361-range
scan. On an AMD Ryzen 7 2700X (MRPT 3.8.1, GCC 13, ``RelWithDebInfo`` build,
one thread), it gives:

.. list-table::
   :header-rows: 1
   :widths: 60 40

   * - Operation
     - Time
   * - ``getCell()``, ``setCell()``, ``updateCell()``
     - 2 to 5 ns
   * - ``updateCell_fast_occupied()``
     - 0.8 ns
   * - Scan insertion, without beam widening
     - 0.06 ms (16000 scans/s)
   * - Scan insertion, with beam widening
     - 0.18 ms (5500 scans/s)
   * - Likelihood, ``lmLikelihoodField_Thrun``, all points, no cache
     - 0.22 ms

For a cell size :math:`r`, the cost of inserting a scan grows with the
number of cells its beams cross, as :math:`1/r` (or :math:`1/r^2` with beam
widening), and that of the likelihood field without cache with the size of
the search windows, as :math:`1/r^2`. Run the example on your own machine for
numbers that apply to it.

11. Applications and examples
==============================

Applications:

- `image2gridmap <page_app_image2gridmap.html>`_ and
  `ros-map-yaml2mrpt <page_app_ros-map-yaml2mrpt.html>`_: create grid files
  from images or ROS maps.
- `simul-gridmap <page_app_simul-gridmap.html>`_: simulates laser scans in a
  grid, to create synthetic datasets.
- `observations2map <page_app_observations2map.html>`_: builds grids (and
  other maps) from a simple map with different parameters.
- `pf-localization <page_app_pf-localization.html>`_: particle filter
  localization in a grid.
- `rbpf-slam <page_app_rbpf-slam.html>`_ and
  `icp-slam <page_app_icp-slam.html>`_: SLAM with grid maps. See also
  :ref:`tutorial-rbpf-slam`.
- :ref:`app_GridmapNavSimul`: a robot simulator in a grid map.

C++ examples:

- `maps_gridmap_benchmark <page_maps_gridmap_benchmark.html>`_: timing of
  the most common operations.
- `maps_gridmap_likelihood_characterization <page_maps_gridmap_likelihood_characterization.html>`_:
  evaluates likelihood functions over a grid of poses.
- `maps_gridmap_voronoi_example <page_maps_gridmap_voronoi_example.html>`_:
  Voronoi diagram of the free space.
- `maps_gridmap3D_simple <page_maps_gridmap3D_simple.html>`_: a 3D occupancy
  grid built from a scan.

12. References
===============

.. [1] H. Moravec and A. Elfes, "High resolution maps from wide angle sonar",
   IEEE International Conference on Robotics and Automation (ICRA), 1985.

.. [2] S. Thrun, W. Burgard and D. Fox, "Probabilistic Robotics", MIT Press,
   2005. Chapter 6 (beam and likelihood field models) and chapter 9
   (occupancy grid mapping).

.. [3] J.L. Blanco-Claraco, "Contributions to Localization, Mapping and
   Navigation in Mobile Robotics", PhD thesis, University of Málaga, 2009.
   Chapter 5 (consensus-based likelihood) and chapter 10 (uncertainty
   measures for grid maps).
