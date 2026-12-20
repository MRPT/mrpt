Renders a 3D scene off-screen with mrpt::opengl::CFBORender (no 3D window is
needed), from a camera with an arbitrary 6D pose, and shows the resulting RGB
and depth images in two mrpt::gui::CDisplayWindow windows.

The camera is set with `setCamera()`, which overrides the scene viewport
camera, and `render_RGBD()` returns
both the color image and the depth of each pixel (0 where nothing was
rendered), which the example scales by the far clip distance to display it.

See: \ref tutorial_3D_scenes
