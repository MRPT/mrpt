\page app_ReactiveNavigationDemo ReactiveNavigationDemo


Interactive simulator to test the MRPT 2D reactive navigation system
(mrpt::nav::CReactiveNavigationSystem, based on PTGs) on a simulated robot,
either differential-driven (mrpt::kinematics::CVehicleSimul_DiffDriven) or
holonomic (mrpt::kinematics::CVehicleSimul_Holo), moving in an occupancy grid
map and sensing it with a simulated 2D laser scanner. Use it to try navigator
parameters, PTGs and holonomic methods before running them on a real robot.
It uses wxWidgets.

# Usage

    ReactiveNavigationDemo

There are no command line arguments. At startup, the navigator parameters
are loaded from `config_files/navigation-ptgs/reactivenav-app-config.ini` in
the MRPT shared directory (`mrpt_data` package), and a built-in map is shown.

# User interface

The main view shows the map, the robot with its laser scan, the target and,
optionally, the path predicted by the PTG chosen by the navigator in each
step. The **Local view** shows the TP-Space of the PTG selected in **Show for
PTG**: its TP-Obstacles, the relative target, the direction chosen by the
holonomic method and, for the Nearness Diagram method, the gaps (also listed
in the text box below). Typical workflow: select the robot kinematics type and
the navigator, press **RUN**, then **Set target...** and click on the map.

- **Robot kinematics type**: "Differential (Ackermann) drive", simulated with
  mrpt::kinematics::CVehicleSimul_DiffDriven, or "Holonomic", simulated with
  mrpt::kinematics::CVehicleSimul_Holo. The navigator parameters are read from
  the sections with the prefix `DIFF_` or `HOLO_`, respectively (e.g.
  `[DIFF_CReactiveNavigationSystem]`).
- **Navigator**: "Autonavigation (reactive)", or "Preprogrammed sequences"
  of velocity commands (mrpt::nav::CNavigatorManualSequence), for debugging.
- **RUN** / **STOP**: initialize (reloading all parameters) and start, or
  stop, the simulation.
- **Set target...**: click on the map to navigate to that point.
- **Waypoint list...**: left-click to add waypoints (Shift+click: the
  waypoint cannot be skipped; Ctrl+click: with the heading given in "Waypt yaw
  (deg)"), right-click to finish and start navigating them
  (mrpt::nav::CWaypointsNavigator). With **Allow skip waypoints** unchecked,
  no waypoint can be skipped.
- **Replace robot...**: click to move the robot to a new position.
- **Draw occupied...** / **Draw empty...**: edit the map by dragging the
  mouse over it with the left button pressed.
- **Load map...**: an image (its cell size and central pixel are asked for),
  or a `.gridmap` / `.gridmap.gz` file. **New map...**: an empty map of a
  given size and resolution. **Save map...**: to a `.gridmap(.gz)` file.
- **Show selected PTG prediction** (and **draw robot shape**): draw the
  predicted path in the main view.
- **Record .navlog files** (applied on **RUN**): save the navigation logs, to
  be analyzed with [navlog-viewer](page_app_navlog-viewer.html).
- **Log trajectory**: save the robot trajectory to `traj_log.txt`.
- Tabs **Params: Simulation**, **Params: Reactive navigator** and
  **Params: Preprogrammed seq.**: editable INI texts with the parameters of
  the simulator (`[SIMULATOR]`: sensor range, field of view, number of rays
  and noise, and the sensor and navigation rates), the navigator, and the
  manual sequences (`[DIFF_CNavigatorManualSequence]`,
  `[HOLO_CNavigatorManualSequence]`).
  **Generate template config file...** replaces the navigator parameters with
  all the options and their default values, in sections with both the `DIFF_`
  and `HOLO_` prefixes. The template has empty class names
  (`holonomic_method`, `motion_decider_method`), `PTG_COUNT=0`, and neither PTG
  definitions nor robot shape: fill them in, or copy them (`PTG_COUNT`,
  `PTG<n>_*`, `RobotModel_*`) from the original parameters.
- **View** menu: show or hide the sensor range and the robot path, and clear
  the path.

# Output

Navigation logs (`log_NNN.reactivenavlog`) are written to
`./reactivenav.logs/` when enabled. The `CPTG_DiffDrive_*` PTGs cache their
precomputed collision grids as `ReacNavGrid_NNN.dat.gz` files in the current
directory.

# See also

- [ptg-configurator](page_app_ptg-configurator.html), [navlog-viewer](page_app_navlog-viewer.html)
- [ReactiveNav3D-Demo](page_app_ReactiveNav3D-Demo.html): 3D robot shape version.
- [holonomic-navigator-demo](page_app_holonomic-navigator-demo.html)
- mrpt::nav::CReactiveNavigationSystem, mrpt::nav::CAbstractPTGBasedReactive
