This console example shows the TP-Space transformation implemented by
[CParameterizedTrajectoryGenerator](https://docs.mrpt.org/reference/latest/class_mrpt_nav_CParameterizedTrajectoryGenerator.html):
building a PTG (`CPTG_Holo_Blend`) by class name from config parameters,
mapping Workspace obstacles into collision-free distances per path, querying
the clearance diagram, turning a chosen path index back into a robot velocity
command, and finding which path passes through a given point.

See also the [motion planning tutorial](https://docs.mrpt.org/reference/latest/tutorial-motion-planning.html) and
the [mrpt-nav library page](https://docs.mrpt.org/reference/latest/group_mrpt_nav_grp.html).
