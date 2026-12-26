Replaces one of the built-in shaders of a 3D window (`TRIANGLES_NO_LIGHT`) with a custom GLSL program that colors the triangles of three unlit boxes by their depth from the camera, from blue (10 m or nearer) to red (20 m or farther).

The program is compiled with mrpt::opengl::ShaderProgramManager::loadCustomProgram()
and installed with overrideBuiltinProgram(), on the OpenGL thread of the
window via mrpt::gui::CDisplayWindow3D::sendFunctionWithShaderManager().

See: \ref tutorial_3D_scenes (section "Custom shaders").
