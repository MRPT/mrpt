\defgroup mrpt_nav_grp [mrpt-nav]

Autonomous navigation: reactive obstacle avoidance and path planning

[TOC]

# Library mrpt-nav

This library is part of MRPT and can be installed in Debian-based systems with:

		sudo apt install libmrpt-nav-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

---

## Overview

`mrpt-nav` provides reactive navigation (obstacle avoidance) and path planning
for planar mobile robots of arbitrary shape and kinematics. Its classes are
grouped in:

- \ref nav_reactive "Reactive navigation classes": the navigators, and the interface to the (real or
  simulated) robot.
- \ref nav_tpspace "TP-Space and PTG classes": Parameterized Trajectory Generators (PTGs), the families
  of kinematically feasible paths used by the reactive navigators and planners.
- \ref nav_holo "Holonomic navigation methods": obstacle avoidance methods for holonomic (point) robots.
- \ref nav_planners "Path planning": path planners.

The theory and a guided tour of the planners are in the
[motion planning tutorial](tutorial-motion-planning.html).

---

## Reactive navigation

### Navigator classes

```
CAbstractNavigator                   state machine, single-target navigation
 ├── CNavigatorManualSequence        pre-programmed velocity commands (for tests)
 └── CWaypointsNavigator             sequences of waypoints
      └── CAbstractPTGBasedReactive  TP-Space reactive navigation
           ├── CReactiveNavigationSystem    robot shape: a 2D polygon or a circle
           └── CReactiveNavigationSystem3D  robot shape: stacked prisms ("height levels")
```

A navigator talks to the robot only through a user class derived from
mrpt::nav::CRobot2NavInterface, whose pure virtual methods are:

- `getCurrentPoseAndSpeeds()`: pose (from localization), odometry and velocity.
- `changeSpeeds()`, `stop()`, `getStopCmd()`, `getEmergencyStopCmd()`: velocity
  commands, whose type (mrpt::kinematics::CVehicleVelCmd) depends on the PTGs.
- `senseObstacles()`: the current obstacle points, in robot coordinates.

Other virtual methods, optional, receive navigation events
(`sendNavigationStartEvent()`, `sendNavigationEndEvent()`,
`sendWaypointReachedEvent()`, `sendWaySeemsBlockedEvent()`, ...) or manage a
watchdog. For simulators, mrpt::nav::CRobot2NavInterfaceForSimulator_DiffDriven
and mrpt::nav::CRobot2NavInterfaceForSimulator_Holo implement all the pure
virtual methods but `senseObstacles()`, on top of the mrpt::kinematics vehicle
simulators, and return the simulation time as navigation time.

Usage: load the parameters with `loadConfigFile()`, call `initialize()`, send
a target with `navigate()`, and then call `navigationStep()` periodically:

```cpp
#include <mrpt/config/CConfigFile.h>
#include <mrpt/kinematics/CVehicleSimul_DiffDriven.h>
#include <mrpt/nav/reactive/CReactiveNavigationSystem.h>
#include <mrpt/nav/reactive/CRobot2NavInterfaceForSimulator.h>

// A simulated robot: the base class implements pose queries and velocity
// commands, so only obstacle sensing is left.
class MyRobot : public mrpt::nav::CRobot2NavInterfaceForSimulator_DiffDriven
{
 public:
  using CRobot2NavInterfaceForSimulator_DiffDriven::CRobot2NavInterfaceForSimulator_DiffDriven;

  bool senseObstacles(
      mrpt::maps::CSimplePointsMap& obstacles, mrpt::system::TTimeStamp& timestamp) override
  {
    // Obstacle points, in robot-centric coordinates (e.g. from a 2D LiDAR):
    obstacles.clear();
    obstacles.insertPoint(3.0f, 3.0f, 0.0f);
    timestamp = mrpt::Clock::now();
    return true;
  }
};

void run()
{
  mrpt::kinematics::CVehicleSimul_DiffDriven simul;
  MyRobot robot(simul);

  mrpt::nav::CReactiveNavigationSystem nav(robot);
  // e.g. config_files/navigation-ptgs/reactive2d_config.ini in mrpt_data:
  nav.loadConfigFile(mrpt::config::CConfigFile("reactive2d_config.ini"));
  nav.initialize();

  mrpt::nav::CAbstractNavigator::TNavigationParams cmd;
  cmd.target.target_coords = mrpt::math::TPose2D(5.0, 2.0, 0.0);
  cmd.target.targetAllowedDistance = 0.3f;
  nav.navigate(&cmd);

  using TState = mrpt::nav::CAbstractNavigator::TState;
  while (nav.getCurrentState() == TState::NAVIGATING)
  {
    nav.navigationStep();  // on a real robot: call it at a fixed rate (10-20 Hz)
    simul.simulateOneTimeStep(0.05);  // [s]
  }
}
```

The configuration file sections are named after the classes that read them
(`[CAbstractNavigator]`, `[CWaypointsNavigator]`,
`[CAbstractPTGBasedReactive]`, `[CReactiveNavigationSystem]`, one per holonomic
method, ...). Commented examples are in `config_files/navigation-ptgs/` of the
`mrpt_data` package, and `saveConfigFile()` writes all the parameters with
their current values.

### Navigator state machine

mrpt::nav::CAbstractNavigator has four states
(mrpt::nav::CAbstractNavigator::TState):

| State | Meaning |
|-------|---------|
| `TState::IDLE` | No active navigation. `navigate()` switches to `NAVIGATING`. |
| `TState::NAVIGATING` | Navigating towards the target. Back to `IDLE` when it is reached, or with `cancel()`. |
| `TState::SUSPENDED` | The robot stopped after `suspend()`; `resume()` continues navigating. |
| `TState::NAV_ERROR` | Navigation was aborted: `getErrorReason()` tells why, and `resetNavError()` returns to `IDLE`. |

Error codes (mrpt::nav::CAbstractNavigator::TErrorCode), in the
`TErrorReason` struct returned by `getErrorReason()`:

| Code | Meaning |
|------|---------|
| `TErrorCode::NONE` | No error. |
| `TErrorCode::EMERGENCY_STOP` | Emergency stop: a call to the robot interface failed (pose, obstacles or velocity command), or the navigation step threw an exception. |
| `TErrorCode::CANNOT_REACH_TARGET` | The robot did not get closer to the target for `alarm_seems_not_approaching_target_timeout` seconds. |
| `TErrorCode::OTHER` | Any other exception. |

### Waypoint navigation

mrpt::nav::CWaypointsNavigator::navigateWaypoints() takes a sequence of
waypoints (mrpt::nav::TWaypointSequence of mrpt::nav::TWaypoint), each one with
its coordinates, an allowed distance, and optionally a heading and a speed at
arrival. Waypoints with `allow_skip=true` (the default) may be skipped if the
robot can directly head to a later one. Navigation starts in the next
`navigationStep()`, and its progress is returned by `getWaypointNavStatus()`.
The waypoints can be modified while navigating, from any thread, through the
RAII guard of `getWaypointsAccessGuard()`:

```cpp
mrpt::nav::TWaypointSequence wps;
// x, y, allowed_distance, [allow_skip], [heading], [speed_ratio]:
wps.waypoints.emplace_back(2.0, 0.0, 0.3);
wps.waypoints.emplace_back(4.0, 1.0, 0.3, false /*allow_skip*/);
wps.waypoints.emplace_back(6.0, 0.0, 0.3, false, mrpt::DEG2RAD(90.0), 0.0 /*stop there*/);
nav.navigateWaypoints(wps);

// Later, from any thread (waypoints are locked while the guard exists):
{
  auto guard = nav.getWaypointsAccessGuard();
  guard.waypoints().waypoints[1].allow_skip = true;
}
```

### TP-Space reactive navigation

mrpt::nav::CAbstractPTGBasedReactive implements obstacle avoidance in the
Trajectory Parameter Space (TP-Space). In each `navigationStep()`, for each
PTG:

1. The obstacle points are transformed into TP-Space: for each path of the
   PTG, the distance the robot can travel along it before colliding
   (`CParameterizedTrajectoryGenerator::updateTPObstacle()`). In TP-Space, the
   robot is a point that can move freely in any direction.
2. A holonomic method (`holonomic_method` in the config file) picks the best
   direction (path) in that space.

A multi-objective motion optimizer (`motion_decider_method`, e.g.
mrpt::nav::CMultiObjMotionOpt_Scalarization, which evaluates a user-given
formula of the scores of each candidate) then selects the best candidate
motion among all PTGs, which
`CParameterizedTrajectoryGenerator::directionToMotionCommand()` turns into a
velocity command.

Navigation logs (one mrpt::nav::CLogFileRecord per step) are saved to
`./reactivenav.logs/log_NNN.reactivenavlog` after `enableLogFile(true)`, and
can be inspected with [navlog-viewer](page_app_navlog-viewer.html).

---

## Parameterized Trajectory Generators (PTGs)

PTGs are families of trajectories, all starting at the robot pose, indexed by
a parameter \f$ \alpha \in (-\pi, \pi] \f$ discretized into `num_paths` paths.
They map obstacles from the workspace into TP-Space, and directions in TP-Space
back into velocity commands. All derive from
mrpt::nav::CParameterizedTrajectoryGenerator, and are created by class name
with `CParameterizedTrajectoryGenerator::CreatePTG()`:

| Class | Kinematics | Robot shape | Paths |
|-------|------------|-------------|-------|
| mrpt::nav::CPTG_DiffDrive_C | Differential drive or Ackermann | Polygon | Circular arcs |
| mrpt::nav::CPTG_DiffDrive_CS | Differential drive or Ackermann | Polygon | An arc, then a straight line |
| mrpt::nav::CPTG_DiffDrive_CC | Differential drive or Ackermann | Polygon | Two arcs, reversing the motion direction in between |
| mrpt::nav::CPTG_DiffDrive_CCS | Differential drive or Ackermann | Polygon | Like CC, then a straight line |
| mrpt::nav::CPTG_DiffDrive_alpha | Differential drive or Ackermann | Polygon | Heading asymptotically approaching \f$ \alpha \f$ |
| mrpt::nav::CPTG_Holo_Blend | Holonomic | Circle | A linear ramp ("blending") from the current velocity to a constant velocity in each direction |

The `CPTG_DiffDrive_*` PTGs integrate their paths numerically and precompute a
collision look-up table for the robot shape in `initialize()`, which may take
some seconds; navigators cache them in `ReacNavGrid_*.dat.gz` files. The
parameters of any PTG can be tuned interactively with
[ptg-configurator](page_app_ptg-configurator.html).

When an obstacle is already inside the robot shape, PTGs either allow the
motions that back away from it or forbid any motion
(mrpt::nav::PTGCollisionBehavior), as set for all PTGs with
`CParameterizedTrajectoryGenerator::setCollisionBehavior()` (default:
`PTGCollisionBehavior::BACK_AWAY`).

---

## Holonomic navigation methods

All derive from mrpt::nav::CAbstractHolonomicReactiveMethod and implement
`NavOutput navigate(const NavInput&)`: given the free distance in each
direction and the relative targets, they return a desired direction and speed.

| Class | Algorithm |
|-------|-----------|
| mrpt::nav::CHolonomicVFF | Virtual Force Field: the sum of a repulsive force from each obstacle and an attractive force towards the target. |
| mrpt::nav::CHolonomicND | Nearness Diagram: selects a gap between obstacles depending on the "situation" (Minguez and Montano, 2004). |
| mrpt::nav::CHolonomicFullEval | Scores every direction with a weighted combination of factors (collision-free distance, approach to the target, clearance, hysteresis, ...), evaluated in successive phases. Used in the example config files. |

The situation chosen by `CHolonomicND` is recorded in
`CLogFileRecord_ND::situation` (mrpt::nav::CHolonomicND::TSituations):

| Value | Meaning |
|-------|---------|
| `TSituations::TARGET_DIRECTLY` | Straight free path to the target |
| `TSituations::SMALL_GAP` | Narrow gap selected |
| `TSituations::WIDE_GAP` | Wide gap selected |
| `TSituations::NO_WAY_FOUND` | No traversable gap; the robot stops |

---

## Path planning

| Class | Algorithm |
|-------|-----------|
| mrpt::nav::PlannerSimple2D | Circular robots on an occupancy grid: obstacles are grown by the robot radius, then a wavefront search finds the path. Ignores the robot kinematics. |
| mrpt::nav::PlannerRRT_SE2_TPS | TP-Space RRT: kinematically feasible paths made of PTG trajectories, for robots of any shape, among obstacle points. |

For more advanced PTG-based planners (e.g. TPS-A*), see the
[mrpt_path_planning](https://github.com/MRPT/mrpt_path_planning) project.

---

## Applications and examples

- [ReactiveNavigationDemo](page_app_ReactiveNavigationDemo.html) and
  [ReactiveNav3D-Demo](page_app_ReactiveNav3D-Demo.html): simulators of the
  2D and 3D reactive navigators.
- [holonomic-navigator-demo](page_app_holonomic-navigator-demo.html):
  simulator of the holonomic methods.
- [ptg-configurator](page_app_ptg-configurator.html): design and visualize
  PTGs.
- [navlog-viewer](page_app_navlog-viewer.html): viewer of navigation logs.
- Examples: \ref nav_ptg_tpspace, \ref nav_circ_robot_path_planning,
  \ref nav_rrt_planning_example.
- ROS 2: the `mrpt_reactivenav2d` node of
  [mrpt_navigation](https://github.com/mrpt-ros-pkg/mrpt_navigation).

# Library contents
