Rejection sampling of 2D robot poses from two range measurements, with mrpt::bayes::CRejectionSamplingCapable.

The robot is known to be 1 m away from two beacons, at (0,0) and (1,0).
Candidate positions are drawn from the ring of the second range, with random
headings, and accepted with the likelihood of the first one. The 1000
resulting samples are saved to `_out_samples.txt` (one `x y phi log_w` row
per sample).
