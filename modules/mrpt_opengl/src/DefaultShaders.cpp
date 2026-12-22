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

#include <mrpt/opengl/DefaultShaders.h>
#include <mrpt/opengl/opengl_api.h>

#if defined(__EMSCRIPTEN__)
#include <regex>
#endif

#include <iostream>

using namespace mrpt::opengl;

Program::Ptr mrpt::opengl::LoadDefaultShader(const shader_id_t id)
{
#if MRPT_HAS_OPENGL || MRPT_HAS_EGL

  // Clear any pending OpenGL errors from previous operations
  clearOpenGLErrors();

  // Vertex shader:
  const char* vertex_shader = nullptr;
  const char* fragment_shader = nullptr;
  /// Code before fragment_shader. If there is any, the first one has its #version line
  std::vector<std::string> fragShaderIncludes;
  std::vector<std::string> attribs;
  std::vector<std::string> uniforms;

  switch (id)
  {
    // ==============================
    // Regular geometric elements
    // ==============================
    case DefaultShaderID::POINTS:
      vertex_shader =
#include "../shaders/points.v.glsl"
          ;
      fragment_shader =
#include "../shaders/points.f.glsl"
          ;
      uniforms = {
          "p_matrix",
          "mv_matrix",
          "vertexPointSize",
          "enableVariablePointSize",
          "variablePointSize_K",
          "variablePointSize_DepthScale"};
      attribs = {"position", "vertexColor"};
      break;

    case DefaultShaderID::POINTS_HIDE_BACK_FACING:
      vertex_shader =
#include "../shaders/points-hide-back-facing.v.glsl"
          ;
      fragment_shader =
#include "../shaders/points.f.glsl"
          ;
      uniforms = {
          "p_matrix",
          "mv_matrix",
          "vertexPointSize",
          "enableVariablePointSize",
          "variablePointSize_K",
          "variablePointSize_DepthScale",
          "backFacingMinCos"};
      attribs = {"position", "vertexColor", "direction"};
      break;

    case DefaultShaderID::WIREFRAME:
      vertex_shader =
#include "../shaders/wireframe.v.glsl"
          ;
      fragment_shader =
#include "../shaders/wireframe.f.glsl"
          ;
      uniforms = {"p_matrix", "mv_matrix"};
      attribs = {"position", "vertexColor"};
      break;

    case DefaultShaderID::WIREFRAME_THICK:
      vertex_shader =
#include "../shaders/wireframe-thick.v.glsl"
          ;
      fragment_shader =
#include "../shaders/wireframe-thick.f.glsl"
          ;
      uniforms = {"p_matrix", "mv_matrix", "viewport_size", "line_width", "line_aa_margin"};
      attribs = {"position0", "vertexColor0", "position1", "vertexColor1"};
      break;

    case DefaultShaderID::TRIANGLES_LIGHT:
      vertex_shader =
#include "../shaders/triangles-light.v.glsl"
          ;
      fragment_shader =
#include "../shaders/triangles-light.f.glsl"
          ;
      fragShaderIncludes = {
          "#version 300 es\n",
#include "../shaders/irradiance-volume.f.glsl"
      };
      uniforms = {
          "p_matrix",
          "v_matrix",
          "m_matrix",
          "normal_matrix",
          "num_lights",
          "light_type",
          "light_color",
          "light_diffuse",
          "light_specular",
          "light_direction",
          "light_position",
          "light_attenuation",
          "light_range",
          "light_spot_cutoff",
          "light_ambient",
          "ambient_sky_color",
          "ambient_ground_color",
          "cam_position",
          "cam_ortho_view_dir",
          "materialSpecular",
          "materialSpecularExponent",
          "materialEmissive",
          "fog_enabled",
          "fog_color",
          "fog_near",
          "fog_far",
          "fog_mode",
          "fog_density",
          "ssao_enabled",
          "ssaoTexture",
          "ssao_viewport_origin",
          "ssao_power",
          "ssao_ambient_floor",
          "irradiance_enabled",
          "irradianceR",
          "irradianceG",
          "irradianceB",
          "irradianceProbes",
          "irradiance_origin",
          "irradiance_step",
          "irradiance_lookup_offset"};
      attribs = {"position", "vertexColor", "vertexNormal"};
      break;

    case DefaultShaderID::TRIANGLES_NO_LIGHT:
      vertex_shader =
#include "../shaders/triangles-no-light.v.glsl"
          ;
      fragment_shader =
#include "../shaders/triangles-no-light.f.glsl"
          ;
      uniforms = {"pmv_matrix"};
      attribs = {"position", "vertexColor"};
      break;

    case DefaultShaderID::TEXTURED_TRIANGLES_LIGHT:
      vertex_shader =
#include "../shaders/textured-triangles-light.v.glsl"
          ;
      fragment_shader =
#include "../shaders/textured-triangles-light.f.glsl"
          ;
      fragShaderIncludes = {
          "#version 300 es\n",
#include "../shaders/irradiance-volume.f.glsl"
      };
      uniforms = {
          "p_matrix",
          "v_matrix",
          "m_matrix",
          "normal_matrix",
          "num_lights",
          "light_type",
          "light_color",
          "light_diffuse",
          "light_specular",
          "light_direction",
          "light_position",
          "light_attenuation",
          "light_range",
          "light_spot_cutoff",
          "light_ambient",
          "ambient_sky_color",
          "ambient_ground_color",
          "cam_position",
          "cam_ortho_view_dir",
          "textureSampler",
          "alphaCutoff",
          "normalMapSampler",
          "emissiveMapSampler",
          "detailMapEnabled",
          "detailMapSampler",
          "detailNormalMapEnabled",
          "detailNormalMapSampler",
          "detailUVScale",
          "materialSpecular",
          "materialSpecularExponent",
          "materialEmissive",
          "fog_enabled",
          "fog_color",
          "fog_near",
          "fog_far",
          "fog_mode",
          "fog_density",
          "ssao_enabled",
          "ssaoTexture",
          "ssao_viewport_origin",
          "ssao_power",
          "ssao_ambient_floor",
          "irradiance_enabled",
          "irradianceR",
          "irradianceG",
          "irradianceB",
          "irradianceProbes",
          "irradiance_origin",
          "irradiance_step",
          "irradiance_lookup_offset"};
      attribs = {"position", "vertexColor", "vertexUV", "vertexNormal", "vertexTangent"};
      break;

    case DefaultShaderID::TEXTURED_TRIANGLES_NO_LIGHT:
      vertex_shader =
#include "../shaders/textured-triangles-no-light.v.glsl"
          ;
      fragment_shader =
#include "../shaders/textured-triangles-no-light.f.glsl"
          ;
      uniforms = {"pmv_matrix",       "textureSampler",   "alphaCutoff",
                  "detailMapEnabled", "detailMapSampler", "detailUVScale"};
      attribs = {"position", "vertexColor", "vertexUV"};
      break;

    case DefaultShaderID::TEXT:
      vertex_shader =
#include "../shaders/text.v.glsl"
          ;
      fragment_shader =
#include "../shaders/text.f.glsl"
          ;
      uniforms = {"p_matrix", "mv_matrix"};
      attribs = {"position", "vertexColor"};
      break;

    // ===========================================
    // Shadow generation 1st/2nd pass shaders
    // ===========================================
    case DefaultShaderID::TRIANGLES_SHADOW_1ST:
      vertex_shader =
#include "../shaders/triangles-shadow-1st.v.glsl"
          ;
      fragment_shader =
#include "../shaders/triangles-shadow-1st.f.glsl"
          ;
      uniforms = {"m_matrix", "light_pv_matrix"};
      attribs = {"position"};
      break;

    case DefaultShaderID::TRIANGLES_SHADOW_2ND:
      vertex_shader =
#include "../shaders/triangles-shadow-2nd.v.glsl"
          ;
      fragment_shader =
#include "../shaders/triangles-shadow-2nd.f.glsl"
          ;
      fragShaderIncludes = {
#include "../shaders/shadow-calculation.f.glsl"
          ,
#include "../shaders/irradiance-volume.f.glsl"
      };
      uniforms = {
          "p_matrix",
          "v_matrix",
          "m_matrix",
          "normal_matrix",
          "shadowMapArray",
          "num_shadow_cascades",
          "cascade_light_pv",
          "pointShadowMapArray",
          "light_shadow_index",
          "point_shadow_near_far",
          "cascade_light_pv[0]",
          "cascade_light_pv[1]",
          "cascade_light_pv[2]",
          "cascade_light_pv[3]",
          "cascade_far_planes",
          "num_lights",
          "light_type",
          "light_color",
          "light_diffuse",
          "light_specular",
          "light_direction",
          "light_position",
          "light_attenuation",
          "light_range",
          "light_spot_cutoff",
          "light_ambient",
          "ambient_sky_color",
          "ambient_ground_color",
          "shadow_bias",
          "shadow_bias_cam2frag",
          "shadow_bias_normal",
          "cam_position",
          "cam_ortho_view_dir",
          "materialSpecular",
          "materialSpecularExponent",
          "materialEmissive",
          "fog_enabled",
          "fog_color",
          "fog_near",
          "fog_far",
          "fog_mode",
          "fog_density",
          "ssao_enabled",
          "ssaoTexture",
          "ssao_viewport_origin",
          "ssao_power",
          "ssao_ambient_floor",
          "irradiance_enabled",
          "irradianceR",
          "irradianceG",
          "irradianceB",
          "irradianceProbes",
          "irradiance_origin",
          "irradiance_step",
          "irradiance_lookup_offset"};
      attribs = {"position", "vertexColor", "vertexNormal"};
      break;

      // 1st stage is the same for textured and non-textured triangles:
    case DefaultShaderID::TEXTURED_TRIANGLES_SHADOW_1ST:
      vertex_shader =
#include "../shaders/textured-triangles-shadow-1st.v.glsl"
          ;
      fragment_shader =
#include "../shaders/textured-triangles-shadow-1st.f.glsl"
          ;
      uniforms = {"m_matrix", "light_pv_matrix", "textureSampler", "alphaCutoff"};
      attribs = {"position", "vertexUV"};
      break;

    case DefaultShaderID::TEXTURED_TRIANGLES_SHADOW_2ND:
      vertex_shader =
#include "../shaders/textured-triangles-shadow-2nd.v.glsl"
          ;
      fragment_shader =
#include "../shaders/textured-triangles-shadow-2nd.f.glsl"
          ;
      fragShaderIncludes = {
#include "../shaders/shadow-calculation.f.glsl"
          ,
#include "../shaders/irradiance-volume.f.glsl"
      };
      uniforms = {
          "p_matrix",
          "v_matrix",
          "m_matrix",
          "normal_matrix",
          "shadowMapArray",
          "num_shadow_cascades",
          "cascade_light_pv",
          "pointShadowMapArray",
          "light_shadow_index",
          "point_shadow_near_far",
          "cascade_light_pv[0]",
          "cascade_light_pv[1]",
          "cascade_light_pv[2]",
          "cascade_light_pv[3]",
          "cascade_far_planes",
          "num_lights",
          "light_type",
          "light_color",
          "light_diffuse",
          "light_specular",
          "light_direction",
          "light_position",
          "light_attenuation",
          "light_range",
          "light_spot_cutoff",
          "light_ambient",
          "ambient_sky_color",
          "ambient_ground_color",
          "shadow_bias",
          "shadow_bias_cam2frag",
          "shadow_bias_normal",
          "cam_position",
          "cam_ortho_view_dir",
          "materialSpecular",
          "materialSpecularExponent",
          "materialEmissive",
          "textureSampler",
          "alphaCutoff",
          "normalMapSampler",
          "emissiveMapSampler",
          "detailMapEnabled",
          "detailMapSampler",
          "detailNormalMapEnabled",
          "detailNormalMapSampler",
          "detailUVScale",
          "fog_enabled",
          "fog_color",
          "fog_near",
          "fog_far",
          "fog_mode",
          "fog_density",
          "ssao_enabled",
          "ssaoTexture",
          "ssao_viewport_origin",
          "ssao_power",
          "ssao_ambient_floor",
          "irradiance_enabled",
          "irradianceR",
          "irradianceG",
          "irradianceB",
          "irradianceProbes",
          "irradiance_origin",
          "irradiance_step",
          "irradiance_lookup_offset"};
      attribs = {"position", "vertexColor", "vertexNormal", "vertexUV", "vertexTangent"};
      break;

    // ===========================================
    // Special effects
    // ===========================================
    case DefaultShaderID::SKYBOX:
      vertex_shader =
#include "../shaders/skybox.v.glsl"
          ;
      fragment_shader =
#include "../shaders/skybox.f.glsl"
          ;
      uniforms = {"p_matrix", "v_matrix_no_translation", "skybox"};
      attribs = {"position"};
      break;

    case DefaultShaderID::DEBUG_TEXTURE_TO_SCREEN:
      vertex_shader =
#include "../shaders/debug_show_texture.v.glsl"
          ;
      fragment_shader =
#include "../shaders/debug_show_texture.f.glsl"
          ;
      uniforms = {"textureId"};
      attribs = {"position", "vertexUV"};
      break;

    // ===========================================
    // SSAO passes
    // ===========================================
    case DefaultShaderID::SSAO_GEOMETRY:
      vertex_shader =
#include "../shaders/ssao-geometry.v.glsl"
          ;
      fragment_shader =
#include "../shaders/ssao-geometry.f.glsl"
          ;
      uniforms = {"p_matrix", "v_matrix", "m_matrix", "normal_matrix"};
      attribs = {"position", "vertexNormal"};
      break;

    case DefaultShaderID::SSAO_COMPUTE:
      vertex_shader =
#include "../shaders/ssao-compute.v.glsl"
          ;
      fragment_shader =
#include "../shaders/ssao-compute.f.glsl"
          ;
      uniforms = {"gPosition",   "gNormal",   "noiseTexture", "ssao_samples", "ssao_kernel_size",
                  "ssao_radius", "ssao_bias", "proj_fx",      "proj_fy",      "noiseScale"};
      attribs = {};
      break;

    case DefaultShaderID::SSAO_BLUR:
      vertex_shader =
#include "../shaders/ssao-blur.v.glsl"
          ;
      fragment_shader =
#include "../shaders/ssao-blur.f.glsl"
          ;
      uniforms = {"ssaoInput"};
      attribs = {};
      break;

    case DefaultShaderID::FBO_RGB_POSTPROCESS:
      vertex_shader =
#include "../shaders/fbo-rgb-postprocess.v.glsl"
          ;
      fragment_shader =
#include "../shaders/fbo-rgb-postprocess.f.glsl"
          ;
      uniforms = {"sceneTex",       "lutTex",       "useLUT",    "hdr",
                  "linearOutput",   "gains",        "toneCurve", "glow",
                  "glowFirstLevel", "reducedTex",   "noiseStd",  "noiseSeed",
                  "frameIndex",     "measuredLevel"};
      attribs = {};
      break;

    case DefaultShaderID::FBO_RGB_REDUCE:
      vertex_shader =
#include "../shaders/fbo-rgb-postprocess.v.glsl"
          ;
      fragment_shader =
#include "../shaders/fbo-rgb-reduce.f.glsl"
          ;
      uniforms = {"sceneTex", "lutTex", "useLUT", "outputSize"};
      attribs = {};
      break;

    case DefaultShaderID::FBO_RGB_RESOLVE:
      vertex_shader =
#include "../shaders/fbo-rgb-resolve.v.glsl"
          ;
      fragment_shader =
#include "../shaders/fbo-rgb-resolve.f.glsl"
          ;
      uniforms = {"samplesTex", "sampleCount", "gains", "toneCurve"};
      attribs = {};
      break;

    default:
      THROW_EXCEPTION_FMT("Unknown shader_id_t=%u", static_cast<unsigned>(id));
  };

      // Init GLEW if not already done:
#ifdef _WIN32
  glewInit();
#endif

  std::vector<std::string> vertexSources = {vertex_shader};
  std::vector<std::string> fragmentSources = fragShaderIncludes;
  fragmentSources.push_back(fragment_shader);

#if defined(__EMSCRIPTEN__)
  // in emscripten + GLES3 we need to insert this line after version:
  for (auto* sources : {&vertexSources, &fragmentSources})
  {
    auto& first = sources->front();
    first = std::regex_replace(
        first, std::regex("#version 300 es"), "#version 300 es\r\nprecision mediump float;\r\n");
  }
#endif

  auto shader = std::make_shared<Program>();

  std::string errMsgs;
  std::vector<Shader> lstShaders;
  lstShaders.resize(2);
  if (!lstShaders[0].compile(GL_VERTEX_SHADER, vertexSources, errMsgs))
  {
    THROW_EXCEPTION_FMT(
        "Error compiling GL_VERTEX_SHADER (%s):\n%s", vertex_shader, errMsgs.c_str());
  }
  if (!lstShaders[1].compile(GL_FRAGMENT_SHADER, fragmentSources, errMsgs))
  {
    THROW_EXCEPTION_FMT(
        "Error compiling GL_FRAGMENT_SHADER (%s):\n%s", fragment_shader, errMsgs.c_str());
  }
  if (!shader->linkProgram(lstShaders, errMsgs))
  {
    THROW_EXCEPTION_FMT(
        "Error linking Opengl Shader programs (%s, %s):\n%s", vertex_shader, fragment_shader,
        errMsgs.c_str());
  }

#if 0
	// Debug:
	std::cout << "Built Shader program #" << int(id) << "\n";
	shader->dumpProgramDescription(std::cout);
	std::cout << "\n";
#endif

  // Uniforms:
  for (const auto& name : uniforms)
  {
    try
    {
      shader->declareUniform(name);
    }
    catch (const std::exception& e)
    {
      std::cerr << "Exception while declaring Uniform of shader ID #" << static_cast<int>(id)
                << "\n";
      throw;
    }
  }

  // Attributes:
  for (const auto& name : attribs) shader->declareAttribute(name);

  return shader;
#else
  THROW_EXCEPTION("MRPT built without OpenGL support.");
#endif
}

void mrpt::opengl::setIdentityInstanceMatrix()
{
#if MRPT_HAS_OPENGL || MRPT_HAS_EGL
  for (int col = 0; col < 4; col++)
  {
    glVertexAttrib4f(
        static_cast<GLuint>(INSTANCE_MATRIX_ATTRIB_LOCATION + col), col == 0 ? 1.0f : 0.0f,
        col == 1 ? 1.0f : 0.0f, col == 2 ? 1.0f : 0.0f, col == 3 ? 1.0f : 0.0f);
  }
#endif
}
