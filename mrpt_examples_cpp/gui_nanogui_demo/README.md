A window with nanogui controls (mrpt::gui::CDisplayWindowGUI) over a 3D
scene, and a subwindow with an embedded 3D view.

The 3D scene is the window background. One subwindow, built with
`nanogui::FormHelper`, has a checkbox to show or hide the other subwindow,
which holds an mrpt::gui::MRPT2NanoguiGLCanvas 3D view, and a button to quit.
It requires MRPT built with nanogui.

See: \ref tutorial_3D_scenes
