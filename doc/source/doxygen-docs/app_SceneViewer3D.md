\page app_SceneViewer3D SceneViewer3D


![SceneViewer3D screenshot](app_SceneViewer3D_imgui.webp)


A viewer of MRPT 3D scenes (`.3Dscene` or `.3Dscene.gz` files, as saved by
mrpt::viz::Scene::saveToFile()), 3D models in any format supported by Assimp,
PLY point clouds, and images. It can also play sequences of scene files, move
the camera automatically, and save the rendered frames to images (e.g. to make
videos).

    SceneViewer3D [file] [-l,--load plugin1,plugin2] [-d,--imgdir DIR]

- `file`: a `.3Dscene` (or `.3Dscene.gz`) file. Any other file is imported as
  a 3D model (mrpt::viz::CAssimpModel).
- `-l`, `--load`: comma-separated list of plugin libraries to load before
  reading the file (e.g. with custom visual object classes).
- `-d`, `--imgdir`: base directory of externally-stored (lazy-load) images.

# User interface

The 3D scene is the background of the main window, with a toolbar on top and
a status bar (camera parameters, frame rate and number of viewports) at the
bottom. The **View** panel (rendering options, camera, behavior with file
sequences), the **Travelling** panel (automatic camera motions) and the
**Console** panel (log messages, hidden by default) can be docked anywhere,
tabbed, floated or closed: reopen them from the "View" menu. Use the mouse to
move the camera as in all MRPT 3D views (see the
[mouse cheatsheet](tutorial-3d-navigation-cheatsheet.html)).

- **File** menu: new scene, open, reload, save; import a 3D model, a PLY point
  cloud or an image; export all the point clouds to PLY files; previous and
  next file; take a snapshot of the 3D view; render the view off-screen to an
  image of any size (high-resolution render); show scene statistics (number
  of viewports, objects and points, and objects per class); print the scene as
  YAML text to the console panel and the standard output.
  - Importing a PLY file creates a new scene with the point cloud, as a
    mrpt::viz::CPointCloud (optionally colored by its X, Y or Z coordinate) or
    a mrpt::viz::CPointCloudColoured, with a given point size and rotation
    (yaw, pitch, roll), plus an optional ground grid and XYZ corner.
  - Importing an image creates a new scene that shows it as a 2D image.
- **Edit** menu: select the objects of some classes, then re-scale or delete
  them.
- **Tools** menu: delete all objects; insert stock objects (a simple robot
  model, an XYZ corner).
- **Toolbar**: new, open, previous/next file in the same directory, reload;
  orthographic projection, shadows and SSAO toggles; **Autoplay** (load the
  next file in the directory periodically, to play sequences of scenes);
  **Capture** (save every frame of the 3D view to `screenshot_NNNNNNN.png`
  files in a directory, e.g. to make videos); snapshot; about.
- **View** panel: orthographic projection, shadows, SSAO, background color;
  camera look-at point, distance, azimuth, elevation and field of view;
  automatic reload of the file when it changes on disk (enabled by default),
  delay between files in Autoplay mode, and whether to keep the current camera
  when moving through a sequence of files (instead of using the camera saved
  in each file).

Files can also be opened by dropping them onto the window. Large files are
loaded in the background, so the window stays responsive.

Settings and the panel layout are saved across sessions, in the directory
`SceneViewer3D` under `~/.config` (or `$XDG_CONFIG_HOME`, if defined), or under
`APPDATA` on Windows.

# Camera travelling

- **Circular**: the camera orbits around a center point, at a given distance
  and elevation, from (azimuth - start offset) to (azimuth + end offset), at
  a given speed (degrees per second). "Grab current camera" takes the center,
  distance and angles from the current view.
- **Camera path**: keyframes of the camera (look-at point, distance, azimuth
  and elevation) with their times, interpolated during playback, optionally in
  a loop. Add the current camera as a keyframe, edit the values in the table,
  and optionally re-time the path so the look-at point moves at a constant
  speed (m/s). Paths are saved and loaded as text files with one keyframe per
  line: `t x y z distance azimuth_deg elevation_deg` (lines starting with `%`
  or `#` are comments).

Combined with **Capture**, these motions render videos of a scene or of a
sequence of scenes.

# Keyboard

| Key | Action |
|---|---|
| Left / Right, F7 / F8 | Previous / next `.3Dscene` file in the directory |
| F5 | Reload |
| F2 | Snapshot of the 3D view |
| Ctrl+N / Ctrl+O / Ctrl+S | New / open / save |
| F1 | About (it also lists the keys and mouse bindings) |
