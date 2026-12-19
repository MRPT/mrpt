Benchmarks the most common operations on 2D occupancy grid maps (mrpt::maps::COccupancyGridMap2D): cell access and update, laser scan insertion, resizing and likelihood evaluation.

The grid is defined in `benchmark-options.ini`, or in the INI file given as the
first command line argument. The program also saves a sample scan inserted
with and without beam widening, as `gridmap_without_widening.png` and
`gridmap_with_widening.png`. Typical results are discussed in
[Occupancy grid maps](https://docs.mrpt.org/reference/latest/tutorial-occupancy-grids.html).
