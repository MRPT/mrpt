/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/
#pragma once

#include <mrpt/opengl/Shader.h>

namespace mrpt::opengl
{
// Note: do not use a enum-class to allow easy conversion from names to values:
// It's preferred to left the entities that are more likely to be transparent
// (triangles) at the end (higher IDs), so they get rendered last and
// transparency works better. Within each shader, objects are also sorted by
// inverse eye-distance for this reason.
struct DefaultShaderID
{
  // Regular geometric elements:
  static constexpr shader_id_t POINTS = 0;
  static constexpr shader_id_t WIREFRAME = 1;
  /// Not used by the renderer: text is drawn with the triangle and line shaders
  static constexpr shader_id_t TEXT = 2;
  static constexpr shader_id_t POINTS_HIDE_BACK_FACING = 3;
  /// Lines wider than 1 pixel, drawn as instanced screen-space quads
  static constexpr shader_id_t WIREFRAME_THICK = 4;
  static constexpr shader_id_t TRIANGLES_LIGHT = 10;
  static constexpr shader_id_t TEXTURED_TRIANGLES_LIGHT = 11;
  static constexpr shader_id_t TRIANGLES_NO_LIGHT = 12;
  static constexpr shader_id_t TEXTURED_TRIANGLES_NO_LIGHT = 13;

  // Shadow generation 1st/2nd pass shaders:
  static constexpr shader_id_t TRIANGLES_SHADOW_1ST = 20;
  static constexpr shader_id_t TRIANGLES_SHADOW_2ND = 21;
  static constexpr shader_id_t TEXTURED_TRIANGLES_SHADOW_1ST = 22;
  static constexpr shader_id_t TEXTURED_TRIANGLES_SHADOW_2ND = 23;

  // Special effects:
  static constexpr shader_id_t SKYBOX = 5;  // render *before* potentially transparent triangles
  static constexpr shader_id_t DEBUG_TEXTURE_TO_SCREEN = 30;
  static constexpr shader_id_t NONE = 31;  //!< Skip rendering

  // SSAO post-processing passes:
  static constexpr shader_id_t SSAO_GEOMETRY = 40;  //!< G-buffer: view-space pos+normal
  static constexpr shader_id_t SSAO_COMPUTE = 41;   //!< Hemisphere AO computation
  static constexpr shader_id_t SSAO_BLUR = 42;      //!< Box blur on raw AO result

  /// CFBORender lens distortion, high dynamic range, and pixel noise of RGB images
  static constexpr shader_id_t FBO_RGB_POSTPROCESS = 50;
  /// CFBORender image shrunk by 4, for the exposure and glow of high dynamic range images
  static constexpr shader_id_t FBO_RGB_REDUCE = 51;
  /// CFBORender average of the samples of antialiased high dynamic range images
  static constexpr shader_id_t FBO_RGB_RESOLVE = 52;
};

/** Loads a set of OpenGL Vertex+Fragment shaders from the default library
 * available in mrpt::opengl.
 *
 * \sa CRenderizable
 * \ingroup mrpt_opengl_grp
 */
Program::Ptr LoadDefaultShader(shader_id_t id);

// Use GL_TEXTURE0 for diffuse map material textures:
static constexpr int MATERIAL_DIFFUSE_TEXTURE_UNIT = 0;

// Use GL_TEXTURE1 for shadow map:
static constexpr int SHADOW_MAP_TEXTURE_UNIT = 1;

// Use GL_TEXTURE2 for normal map:
static constexpr int NORMAL_MAP_TEXTURE_UNIT = 2;

// Use GL_TEXTURE3 for SSAO random noise texture (4x4 rotation vectors):
static constexpr int SSAO_NOISE_TEXTURE_UNIT = 3;

// Use GL_TEXTURE4 for the blurred SSAO result (sampled by lit shaders):
static constexpr int SSAO_TEXTURE_UNIT = 4;

// Use GL_TEXTURE5 for emissive map material textures:
static constexpr int EMISSIVE_MAP_TEXTURE_UNIT = 5;

// Use GL_TEXTURE6 for the cube shadow maps of point/spot lights:
static constexpr int POINT_SHADOW_MAP_TEXTURE_UNIT = 6;

// Use GL_TEXTURE7 for detail (tiled) color maps of textured triangles:
static constexpr int DETAIL_MAP_TEXTURE_UNIT = 7;

// Use GL_TEXTURE8 for detail (tiled) normal maps of textured triangles:
static constexpr int DETAIL_NORMAL_MAP_TEXTURE_UNIT = 8;

// Use GL_TEXTURE9 to GL_TEXTURE11 for the light of the red, green and blue
// channels in irradiance volumes, and GL_TEXTURE12 for the data of its probes:
static constexpr int IRRADIANCE_TEXTURE_UNIT = 9;
static constexpr int IRRADIANCE_PROBES_TEXTURE_UNIT = 12;

/** First of the 4 consecutive vertex attribute locations of the per-instance
 * model matrix (a mat4, one column per location) of the triangle shaders.
 * Outside instanced draws, its arrays are disabled and their constant value is
 * the identity matrix (see setIdentityInstanceMatrix()). */
static constexpr int INSTANCE_MATRIX_ATTRIB_LOCATION = 5;

/** Sets the constant value of the per-instance model matrix attribute
 * (INSTANCE_MATRIX_ATTRIB_LOCATION) to the identity, as needed by triangle
 * shaders in non-instanced draws. */
void setIdentityInstanceMatrix();

}  // namespace mrpt::opengl
