Replaces one of the built-in shaders of a 3D window (`TRIANGLES_NO_LIGHT`) with a custom GLSL program that colors triangles by their depth from the camera, from blue (near) to red (30 m or farther).

The program is compiled with mrpt::opengl::ShaderProgramManager::loadCustomProgram()
and installed with overrideBuiltinProgram(), on the OpenGL thread of the
window via mrpt::gui::CDisplayWindow3D::sendFunctionWithShaderManager().

See: \ref tutorial_3D_scenes (section "Custom shaders").
