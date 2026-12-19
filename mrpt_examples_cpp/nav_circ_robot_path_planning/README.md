Plans a path for a circular robot in an occupancy grid map with
[PlannerSimple2D](https://docs.mrpt.org/reference/latest/class_mrpt_nav_PlannerSimple2D.html), which grows the
obstacles by the robot radius and finds the path with a wavefront search.

It loads a grid map of a campus from the `mrpt_data` package, plans a path
between two points for a robot of 0.30 m radius, draws it on the map image,
saves it to `path_planning.png`, and shows it in a window.

See also the [motion planning tutorial](https://docs.mrpt.org/reference/latest/tutorial-motion-planning.html).
