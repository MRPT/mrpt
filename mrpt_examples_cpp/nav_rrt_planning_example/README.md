Path planning with the TP-Space RRT planner
[PlannerRRT_SE2_TPS](https://docs.mrpt.org/reference/latest/class_mrpt_nav_PlannerRRT_SE2_TPS.html), for a robot with
an arbitrary shape and kinematic constraints, among obstacle points.

The obstacles are the points of a map of a building (a `.simplemap` from the
`mrpt_data` package), and the robot shape and PTGs (circular arcs and the
"alpha" PTG of a differential-drive robot) are loaded from
`config_files/navigation-ptgs/ptrrt_config_example1.ini`. The tree and the
best path found are shown in a 3D window; press a key to plan again from
scratch.

See also the [motion planning tutorial](https://docs.mrpt.org/reference/latest/tutorial-motion-planning.html).
