Renders a 3D scene loaded from a `.3Dscene` file into an image file, offscreen (no window or display needed), with mrpt::opengl::CFBORender and a top-down orthographic camera.

Usage:

    opengl_offscreen_render_example <FILE.3Dscene> <WIDTH> <HEIGHT> <OUTPUT_IMAGE>

The format of the output image is given by its extension (`.png`, `.jpg`, ...).
