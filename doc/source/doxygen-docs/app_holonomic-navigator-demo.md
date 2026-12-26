\page app_holonomic-navigator-demo holonomic-navigator-demo


![holonomic-navigator-demo screenshot](app_holonomic-navigator-demo_imgui.webp)


An interactive simulator of the holonomic reactive navigation methods of
mrpt-nav (mrpt::nav::CHolonomicVFF and mrpt::nav::CHolonomicND) for a
circular, holonomic robot with a 360-degree range sensor, in a 2D occupancy
grid map. The methods work directly on the sensor readings, without PTGs, so
this is the simplest way to see how they behave.

# Usage

    holonomic-navigator-demo [-s | --start]

`-s`, `--start` starts navigating at once, with the default settings.

# User interface

The world (map, robot, its sensor range and path, and the target) is the
background of the main window. Dockable panels:

- **Local view**: the sensor readings around the robot, normalized by the
  maximum range, the relative target, the direction and speed chosen by the
  method, and the gaps detected by ND.
- **Configuration**: the holonomic method, and the parameters of the
  simulator (`[SIMULATOR]`: maximum robot speed, sensor range, number of rays
  and noise) and of both methods, as INI text, editable while stopped.
  **Defaults** restores the default values.
- **Stats**: robot and target positions, distance to the target, chosen
  speed and direction, ND situation and number of gaps, and the cursor
  position.

Toolbar: **Place robot** (R) and **Set target** (T), then left-click on the
map (Esc cancels); **START / STOP** (Space). The "File" menu loads another map,
either a binary `.gridmap(.gz)` file or an image (its cell size and central
pixel are asked for). The "View" menu shows or hides the sensor range, the
robot path and the panels, and clears the path. F1 shows the "About" dialog.

# See also

- [ReactiveNavigationDemo](page_app_ReactiveNavigationDemo.html): the same
  methods within the full PTG-based navigator, for robots of any shape.
- mrpt::nav::CAbstractHolonomicReactiveMethod
