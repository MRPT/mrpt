.. _tutorial_motion_planning:

############################
Motion planning
############################

This page reviews the path planning and reactive navigation (obstacle
avoidance) algorithms of the `mrpt-nav <group_mrpt_nav_grp.html>`_ library,
from the simplest to the most general.

.. note::
    More advanced planners built on the same ideas (e.g. TPS-A*) are in the
    `mrpt_path_planning <https://github.com/MRPT/mrpt_path_planning>`_ project,
    and ROS 2 nodes for path planning, reactive navigation and trajectory
    following in `mrpt_navigation <https://github.com/mrpt-ros-pkg/mrpt_navigation>`_.

.. contents:: :local:

1. Path planning for circular robots on 2D grid maps
======================================================

.. image:: images/nav_circ_robot_path_planning_screenshot.webp
   :align: right
   :width: 300px

`mrpt::nav::PlannerSimple2D <class_mrpt_nav_PlannerSimple2D.html>`_ finds
collision-free paths for circular robots in occupancy grid maps
(`mrpt::maps::COccupancyGridMap2D <class_mrpt_maps_COccupancyGridMap2D.html>`_),
in two steps:

- **Obstacle growing**: cells whose free-space probability is not above
  ``occupancyThreshold`` (default: 0.5) are obstacles, and they are enlarged by
  the robot radius (``robotRadius``). From then on, the robot can be treated as
  a point, so any sequence of free cells is a valid path.
- **Wavefront search**: two fronts grow from the origin and the target cells
  over the 8-connected grid, with costs 2 and 3 for orthogonal and diagonal
  steps (approximately proportional to 1 and :math:`\sqrt{2}`), until they
  meet. The path is then traced back from the meeting cell to both ends, and
  returned as 2D points at least ``minStepInReturnedPath`` (default: 0.4 m)
  apart.

The origin and target cells themselves are not checked for obstacles, not even
after obstacles are enlarged by the robot radius. That enlargement covers
squares of cells, not circles: with 0.1 m cells and a 0.25 m radius, an
obstacle two cells away along both axes (0.28 m) still counts. If both ends are
in the same cell, the target is returned right away, unless an obstacle is
within that square around it: then there is no path. Make sure that the robot
fits at both ends, with its whole footprint clear of obstacles, and validate
the returned path before executing it.

It is fast, but it ignores the robot orientation and kinematics, so it only
suits robots that are approximately circular and can turn in place. Its paths
can also provide waypoints to a reactive navigator (section 3).

.. code-block:: cpp

    #include <mrpt/maps/COccupancyGridMap2D.h>
    #include <mrpt/nav/planners/PlannerSimple2D.h>
    #include <mrpt/poses/CPose2D.h>

    #include <iostream>

    int main()
    {
      // A 20x20 m map with 5 cm cells: all free (1.0), but for a wall (0.0) at
      // x=0 with a gap at its top end:
      mrpt::maps::COccupancyGridMap2D grid(-10.0f, 10.0f, -10.0f, 10.0f, 0.05f);
      grid.fill(1.0f);
      for (float y = -10.0f; y < 5.0f; y += 0.05f)
      {
        grid.setPos(0.0f, y, 0.0f);
      }

      mrpt::nav::PlannerSimple2D planner;
      planner.robotRadius = 0.30f;  // [m]

      const auto path = planner.computePath(
          grid, mrpt::poses::CPose2D(-5.0, 0.0, 0.0), mrpt::poses::CPose2D(5.0, 0.0, 0.0));
      if (!path)
      {
        std::cout << "No path found\n";
        return 1;
      }
      for (const auto& pt : *path)
      {
        std::cout << pt << "\n";  // 2D points, at least minStepInReturnedPath apart
      }
      return 0;
    }

See also the example `nav_circ_robot_path_planning <page_nav_circ_robot_path_planning.html>`_,
which plans in the map of a campus.

2. RRT path planning for any robot shape and kinematics
==========================================================

.. image:: images/nav_rrt_planning_example_screenshot.webp
   :align: right
   :width: 300px

`mrpt::nav::PlannerRRT_SE2_TPS <class_mrpt_nav_PlannerRRT_SE2_TPS.html>`_
implements TP-Space RRT [1]_: a Rapidly-exploring Random Tree (RRT) whose edges
are trajectories of PTGs (section 3), so the paths it finds are kinematically
feasible and collision-free for the actual robot shape, a polygon or a circle.
The obstacles are given as a point cloud. In each iteration, the planner:

- draws a random pose within the bounding box ``world_bbox_min`` /
  ``world_bbox_max`` or, with probability ``goalBias``, takes the goal pose;
- for each PTG, finds the tree node closest to that pose, measuring distances
  along the PTG trajectories, and the trajectory from that node towards the
  random pose, up to ``maxLength`` meters. If an obstacle lies before its end,
  this candidate edge is discarded (it is not shortened); and
- adds to the tree the lowest-cost of these candidate edges. A new node is
  rejected if an existing one is closer than ``minDistanceBetweenNewNodes``
  with a heading difference below ``minAngBetweenNewNodes``.

The search ends after ``maxComputationTime``, or once a node is within
``acceptedDistToTarget`` and ``acceptedAngToTarget`` of the goal and at least
``minComputationTime`` has elapsed. Calling ``solve()`` again with the same
result object keeps refining the tree, as long as ``minComputationTime`` is
positive: with its default (``0``), a call after a solution was found returns
right away. The robot shape and the PTGs are read
from the ``[PTG_CONFIG]`` section of an INI file, e.g.
``config_files/navigation-ptgs/ptrrt_config_example1.ini`` in the ``mrpt_data``
package (``modules/mrpt_data`` in the MRPT sources; run this program from the
root of the sources, or change the path):

.. code-block:: cpp

    #include <mrpt/config/CConfigFile.h>
    #include <mrpt/core/bits_math.h>
    #include <mrpt/nav/planners/PlannerRRT_SE2_TPS.h>
    #include <mrpt/system/filesystem.h>

    #include <iostream>
    #include <string>

    int main()
    {
      using mrpt::nav::PlannerRRT_SE2_TPS;

      // Robot shape and PTGs, from the [PTG_CONFIG] section of an INI file:
      const std::string cfgFile =
          "modules/mrpt_data/config_files/navigation-ptgs/ptrrt_config_example1.ini";
      if (!mrpt::system::fileExists(cfgFile))
      {
        std::cerr << "Cannot find " << cfgFile << "\n";
        return 1;
      }

      PlannerRRT_SE2_TPS planner;
      planner.loadConfig(mrpt::config::CConfigFile(cfgFile));
      planner.params.maxLength = 2.0;  // [m] of each tree edge
      planner.end_criteria.acceptedDistToTarget = 0.25;  // [m]
      planner.end_criteria.acceptedAngToTarget = mrpt::DEG2RAD(180.0);  // any heading
      planner.end_criteria.maxComputationTime = 10.0;  // [s]
      planner.initialize();  // builds the PTGs (or loads them from cache files)

      PlannerRRT_SE2_TPS::TPlannerInput in;
      in.start_pose = {0.0, 0.0, 0.0};
      in.goal_pose = {8.0, 2.0, 0.0};
      in.world_bbox_min = {-2.0, -5.0, -M_PI};  // region to sample random poses
      in.world_bbox_max = {10.0, 5.0, M_PI};
      for (double y = -5.0; y < 1.0; y += 0.05)
      {
        in.obstacles_points.insertPoint(4.0f, static_cast<float>(y), 0.0f);  // a wall
      }

      PlannerRRT_SE2_TPS::TPlannerResult result;
      planner.solve(in, result);
      if (!result.success)
      {
        std::cout << "No path found\n";
        return 1;
      }
      // Sequence of tree nodes (poses), from the start to the goal:
      mrpt::nav::TMoveTreeSE2_TP::path_t path;
      result.move_tree.backtrackPath(result.best_goal_node_id, path);
      for (const auto& node : path)
      {
        std::cout << node.state << "\n";
      }
      return 0;
    }

``PlannerRRT_SE2_TPS::renderMoveTree()`` draws the tree and the path into a 3D
scene, as done in the example
`nav_rrt_planning_example <page_nav_rrt_planning_example.html>`_.

3. Reactive navigation (obstacle avoidance)
==============================================

Path planners need a map of the environment beforehand. A reactive navigator,
instead, chooses a motion command at each time step from the latest sensor
readings, so it also avoids obstacles that are unknown or moving. In MRPT, it
can drive towards a single target or along a sequence of waypoints, e.g. those
of a planned path.

3.1. PTGs and TP-Space
-------------------------

.. image:: images/PTG1_paths.png
   :align: right
   :width: 300px

Classic obstacle avoidance methods (Virtual Force Fields, Nearness Diagram,
...) assume a holonomic, point-like robot. MRPT extends them to robots of any
shape and kinematics with Trajectory Parameter Spaces (TP-Space) [2]_.

A Parameterized Trajectory Generator (PTG) is a family of kinematically
feasible paths, all starting at the current robot pose, indexed by a
parameter :math:`\alpha \in (-\pi, \pi]`. Each pair of :math:`\alpha` and
a distance :math:`d` traveled along its path gives a robot pose:

.. math::

   \mathrm{PTG}: (\alpha, d) \mapsto (x, y, \phi)

The figure shows the paths of a PTG of circular arcs, for a
differential-drive robot. For each path, the obstacle points around the robot
define the distance :math:`d_{free}(\alpha)` that the robot shape can travel
along it before colliding (the "TP-Obstacles"), up to a maximum distance
:math:`D_{max}` (``refDistance``). In the TP-Space of coordinates
:math:`(\alpha, d)`, the robot is then a point that moves freely along
straight lines from the origin, so a holonomic method can choose the best
:math:`\alpha`, which the PTG turns into a velocity command. With several PTGs
(e.g. arcs forward, arcs backward, and the "alpha" PTG), each one yields a
candidate motion, and a multi-objective optimizer chooses the best one from
their scores: collision-free distance, clearance, approach to the target, etc.

3.2. Classes and tools
-------------------------

- Navigators: `mrpt::nav::CReactiveNavigationSystem <class_mrpt_nav_CReactiveNavigationSystem.html>`_,
  for robots whose shape is a 2D polygon or a circle, and
  `mrpt::nav::CReactiveNavigationSystem3D <class_mrpt_nav_CReactiveNavigationSystem3D.html>`_,
  for robots modeled as a stack of prisms (one polygon per height level).
  Both talk to the robot through a user class derived from
  `mrpt::nav::CRobot2NavInterface <class_mrpt_nav_CRobot2NavInterface.html>`_.
  See the `mrpt-nav <group_mrpt_nav_grp.html>`_ library page for a code
  example, the navigator states and waypoint sequences.
- PTGs: classes derived from
  `mrpt::nav::CParameterizedTrajectoryGenerator <class_mrpt_nav_CParameterizedTrajectoryGenerator.html>`_.
  The example `nav_ptg_tpspace <page_nav_ptg_tpspace.html>`_ shows the
  TP-Space transformation step by step.
- Holonomic methods: `mrpt::nav::CHolonomicVFF <class_mrpt_nav_CHolonomicVFF.html>`_,
  `mrpt::nav::CHolonomicND <class_mrpt_nav_CHolonomicND.html>`_ and
  `mrpt::nav::CHolonomicFullEval <class_mrpt_nav_CHolonomicFullEval.html>`_.
- Applications:

  - `ptg-configurator <page_app_ptg-configurator.html>`_: design PTGs and
    visualize their paths and TP-Obstacles.
  - `ReactiveNavigationDemo <page_app_ReactiveNavigationDemo.html>`_ and
    `ReactiveNav3D-Demo <page_app_ReactiveNav3D-Demo.html>`_: simulators of
    the 2D and 3D navigators.
  - `holonomic-navigator-demo <page_app_holonomic-navigator-demo.html>`_:
    simulator of the holonomic methods alone.
  - `navlog-viewer <page_app_navlog-viewer.html>`_: inspect the navigation
    logs recorded by the navigators, step by step.

- ROS 2: the ``mrpt_reactivenav2d`` node of
  `mrpt_navigation <https://github.com/mrpt-ros-pkg/mrpt_navigation>`_.

References
=============

.. [1] M. Bellone, J.L. Blanco, A. Gimenez, "TP-Space RRT: Kinematic path
   planning of non-holonomic any-shape vehicles", International Journal of
   Advanced Robotic Systems, 2015.

.. [2] J.L. Blanco, J. Gonzalez-Jimenez, J.A. Fernandez-Madrigal, "Extending
   obstacle avoidance methods through multiple parameter-space
   transformations", Autonomous Robots, vol. 24, no. 1, 2008.
