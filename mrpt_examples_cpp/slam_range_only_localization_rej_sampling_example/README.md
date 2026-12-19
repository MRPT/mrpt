Range-only localization from beacon ranges with rejection sampling (mrpt::slam::CRejectionSamplingRangeOnlyLocalization).

Draws 1000 samples of the 2D robot pose compatible with two simulated ranges
to the beacons of the map defined in `_demo_map.ini` (run the program from
the example directory), and saves them to `_out_samples.txt` (one
`x y phi log_w` row per sample). See
[range-only localization and mapping](https://docs.mrpt.org/reference/latest/range_only_localization_mapping.html).
