\defgroup mrpt_gui_grp [mrpt-gui]

GUI windows: image viewers, MATLAB-like 2D plots, 3D scene viewers and
nanogui-based UIs.

[TOC]

# Library mrpt-gui

This C++ library is part of MRPT and can be installed in Debian-based systems
with:

		sudo apt install libmrpt-gui-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

All the classes of this library are in the namespace mrpt::gui.

## Window classes

There are two families of windows.

**wxWidgets windows.** They run in a GUI thread created and managed by MRPT,
so they can be opened and updated from any program, even a console one
without an event loop of its own:

 - mrpt::gui::CDisplayWindow: displays 2D images (mrpt::img::CImage),
optionally with sets of points over them.
   ![mrpt::gui::CDisplayWindow screenshot](preview_CDisplayWindow.jpg)

 - mrpt::gui::CDisplayWindow3D: renders a 3D scene (mrpt::viz::Scene) in real
time, with mouse camera control (see the
[mouse and keyboard cheatsheet](tutorial-3d-navigation-cheatsheet.html)),
multiple viewports, text messages over the scene, grabbing of the rendered
frames to images, and Alt+Enter to toggle full screen. It can also display 2D
images using the graphics card (`setImageView()`). See \ref tutorial_3D_scenes.
   ![mrpt::gui::CDisplayWindow3D screenshot](preview_CDisplayWindow3D.png)

 - mrpt::gui::CDisplayWindowPlots: 2D plots of vectors, ellipses and images,
with commands similar to the MATLAB/Octave `plot()`.
   ![mrpt::gui::CDisplayWindowPlots screenshot](preview_CDisplayWindowPlots.png)

They all derive from mrpt::gui::CBaseGUIWindow, which provides the common
methods to move and resize the window, check whether it is still open, and
wait for or poll key strokes (`waitForKey()`, `keyHit()`, `getPushedKey()`).
Programs can also react to events with the observer pattern
(mrpt::system::CObserver): these windows emit mrpt::gui::mrptEventWindowChar,
mrpt::gui::mrptEventWindowResize, mrpt::gui::mrptEventMouseDown,
mrpt::gui::mrptEventMouseMove and mrpt::gui::mrptEventWindowClosed, and 3D
windows also mrpt::gui::mrptEvent3DWindowGrabImageFile. Observers receive
these events from the GUI thread, so their code must be thread safe. The
exception is mrpt::system::mrptEventOnDestroy, emitted on the thread that
destroys the window object. See
\ref gui_windows_events.

**nanogui windows.** mrpt::gui::CDisplayWindowGUI is an OpenGL window with
an optional 3D scene as background (`background_scene`) and any number of
nanogui controls on top: buttons, sliders, text boxes, subwindows that can be
minimized and restored (`createManagedSubWindow()`), etc.
mrpt::gui::MRPT2NanoguiGLCanvas is a 3D view to embed into a nanogui window.
Here, the application runs the event loop: `nanogui::mainloop()`, or
`CDisplayWindowGUI::spinOnce()` called from its own loop.
 ![mrpt::gui::CDisplayWindowGUI screenshot](preview_CDisplayWindowGUI.png)

All the 3D views share the same mouse camera controls
(mrpt::viz::COrbitCameraController).

## Build options

 - The wxWidgets windows need MRPT built with wxWidgets (found by CMake, and
`DISABLE_WXWIDGETS=OFF`, the default). Otherwise, their constructors throw an
exception. Check `MRPT_HAS_WXWIDGETS` from `<mrpt/gui/config.h>`.
 - mrpt::gui::CDisplayWindowGUI needs the nanogui library embedded in MRPT,
which is built if GLFW is found (`libglfw3-dev`) and `MRPT_WITH_NANOGUI=ON`
(the default on all platforms but macOS). Check `MRPT_HAS_NANOGUI` from
`<mrpt/gui/config.h>`.
 - The Python wheels (`pip install mrpt3`) are built without wxWidgets: use
`mrpt.gui.CDisplayWindowGUI` and its `spinOnce()` method there.

## Examples

A 3D window, updated from the main thread:

```cpp
#include <mrpt/gui/CDisplayWindow3D.h>
#include <mrpt/viz/CGridPlaneXY.h>
#include <mrpt/viz/CSphere.h>

mrpt::gui::CDisplayWindow3D win("My 3D window", 800, 600);
{
  // The window renders in its own thread: lock the scene while modifying it.
  mrpt::viz::Scene::Ptr scene;
  mrpt::gui::CDisplayWindow3DLocker lock(win, scene);
  scene->insert(mrpt::viz::CGridPlaneXY::Create());
  auto sphere = mrpt::viz::CSphere::Create(0.5f /*radius*/);
  sphere->setLocation(0, 0, 1);
  scene->insert(sphere);
}  // unlocked here
win.repaint();
win.waitForKey();
```

A nanogui window with a 3D background and one subwindow with a button:

```cpp
#include <mrpt/gui/CDisplayWindowGUI.h>
#include <mrpt/viz/CGridPlaneXY.h>

nanogui::init();
{
  mrpt::gui::CDisplayWindowGUI win("My GUI", 800, 600);
  {
    auto scene = mrpt::viz::Scene::Create();
    scene->insert(mrpt::viz::CGridPlaneXY::Create());
    std::lock_guard<std::mutex> lck(win.background_scene_mtx);
    win.background_scene = scene;
  }
  auto* w = win.createManagedSubWindow("Controls");
  w->setLayout(new nanogui::GroupLayout());
  w->add<nanogui::Button>("Quit")->setCallback([&win]() { win.setVisible(false); });

  win.performLayout();
  win.drawAll();
  win.setVisible(true);
  nanogui::mainloop();  // or call win.spinOnce() from your own loop
}
nanogui::shutdown();
```

More examples:

 - \ref gui_display3D_example, \ref gui_display_plots, \ref gui_windows_events,
\ref gui_nanogui_demo, \ref gui_depth_camera_distortion.
 - Python: [mrpt_gui_example.py](pymrpt_example_mrpt_gui_example.html).

## Other classes

 - mrpt::gui::CWxGLCanvasBase and mrpt::gui::CQtGlCanvasBase: base classes to
embed an MRPT 3D view into your own wxWidgets or Qt5 applications.
 - `<mrpt/gui/WxUtils.h>`: conversions between mrpt::img::CImage and wxWidgets
images, and other wxWidgets helpers.

The MRPT GUI applications based on Dear ImGui use the separate library
\ref mrpt_imgui_grp.

# Library contents
