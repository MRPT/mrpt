\page app_ptg-configurator ptg-configurator


GUI tool to design, tune and visualize Parameterized Trajectory Generators
(PTGs, mrpt::nav::CParameterizedTrajectoryGenerator), the families of
kinematically feasible paths used by the MRPT reactive navigators
(mrpt::nav::CReactiveNavigationSystem and others). For a selected PTG class
and set of parameters it shows the paths in the workspace, the TP-Space
(Trajectory Parameter Space) with the obstacles transformed into it
(TP-Obstacles), clearance diagrams, and the pose and velocity profiles of
any path.
Use it to choose the PTG parameters for a robot before writing a navigator
config file. It uses wxWidgets.

# Usage

    ptg-configurator [-i <file.ini>] [-s <section>] [-l <library>]

| Option | Description |
|---|---|
| `-i`, `--ini FILE` | Load this INI file into the parameters text box. |
| `-s`, `--ini-section NAME` | INI section with the PTG parameters (default: `PTG_PARAMS`). |
| `-l`, `--load LIB` | Load a plugin library with additional PTG classes (Linux only). |

# Example

    ptg-configurator -i modules/mrpt_data/config_files/navigation-ptgs/reactivenav-app-config.ini -s DIFF_CReactiveNavigationSystem

Then select `CPTG_DiffDrive_C` in "Pick a PTG", set "PTG index for cfg file"
to 0 and press "Initialize PTG".

# User interface

The top panel has the controls and the PTG parameters (an editable INI text,
and a log box). Below them, the workspace view (left) shows the family of
paths, and the tabs (right) the TP-Space and the plots of the selected path.

- **Pick a PTG**: the list of all registered PTG classes. Selecting one fills
  the parameters text box with its default parameters (unless an INI file
  was loaded with `-i`).
- **PTG index for cfg file**: parameters are read from and written to keys
  prefixed with `PTG<index>_` (e.g. `PTG0_num_paths`), in the section given
  with `-s`, as in the navigator config files. The robot shape is read from
  the PTG keys too: `shape_x0`, `shape_y0`, `shape_x1`, ... (polygonal robots)
  or `robot_radius` (`CPTG_Holo_Blend`).
- **Initialize PTG**: (re)builds the PTG from the parameters in the text box,
  starting from the PTG defaults: missing parameters (e.g. the robot shape)
  take their default values.
- **Load Plugin**: load a library with additional PTG classes.
- **Draw robot shape**, **Dist. btw. robot shapes**: draw the robot shape
  along the paths in the workspace view.
- **Highlight one trajectory** (with a slider to pick it) and **Show only
  selected traj.**: the velocity command of the selected path is shown next
  to them.
- **Obstacle point**: an obstacle at the given (x,y), or placed by clicking on
  the workspace view (**Click to place obstacle...**). **Rebuild TP-Obs now**
  recomputes its TP-Obstacles.
- **Target (x,y,phi_deg)** and **RelSpeed**: a navigation target, typed or
  placed by clicking (**Click to place target...**).
- Tabs:
  - **TP-Space**: the TP-Obstacles and the clearance diagram (optionally
    interpolated) of the obstacle, and the target in TP-Space.
  - **Head angle**: the angle between the motion direction and the robot
    heading, along the selected path and its maximum for each path.
  - **Robot path** and **Robot velocity components**: x, y, heading and
    traversed distance, and the velocities, of the selected path over time.
  - **VelCmds@t=0**: each component of the velocity command issued at t=0,
    for all the paths (versus the path index).
- **File** menu: export the selected path (and the PTG parameters) to a
  MATLAB/Octave `.m` file.

# See also

- [ReactiveNavigationDemo](page_app_ReactiveNavigationDemo.html): test PTGs in a
  simulated reactive navigation.
- [navlog-viewer](page_app_navlog-viewer.html)
- mrpt::nav::CParameterizedTrajectoryGenerator, mrpt::nav::CPTG_DiffDrive_C,
  mrpt::nav::CPTG_Holo_Blend
