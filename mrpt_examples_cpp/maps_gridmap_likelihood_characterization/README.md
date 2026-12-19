Evaluates the observation likelihood of a laser scan in a 2D occupancy grid map over a grid of poses.

The grid map is loaded from an image, and the likelihood options and the
area to evaluate from `config_likelihood.ini`. With `type_experiment=0`, a
scan is simulated from the origin and evaluated from each pose; with
`type_experiment=1`, a single point is evaluated instead, which shows the
shape of the likelihood field itself. The log-likelihood values are written
to `out_lik.txt`, one row per `y` coordinate. The available likelihood models
are described in [Occupancy grid maps](https://docs.mrpt.org/reference/latest/tutorial-occupancy-grids.html).
