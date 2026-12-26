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

#include <mrpt/img/TColor.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/serialization/serialization_frwds.h>
#include <mrpt/typemeta/TTypeName.h>
#include <mrpt/viz/CIrradianceVolume.h>

#include <vector>

/** Defined if the mrpt::viz::CLight class exists (lights in the scene graph),
 * and viewports with more than MAX_LIGHTS lights keep those closest to the
 * camera. Meant for user code that must also build with older versions. */
#define MRPT_VIZ_HAS_CLIGHT 1

/** Defined if TLightParameters::irradiance_volume exists. Meant for user code
 * that must also build with older versions. */
#define MRPT_VIZ_HAS_IRRADIANCE_VOLUME 1

namespace mrpt::viz
{
/** Maximum number of simultaneous lights supported by the shader pipeline. */
static constexpr int MAX_LIGHTS = 8;

/** Maximum number of cascaded shadow map splits. */
static constexpr int MAX_SHADOW_CASCADES = 4;

/** Maximum number of point/spot lights casting shadows at once (all of them). */
static constexpr int MAX_SHADOW_POINT_LIGHTS = MAX_LIGHTS;

/** Light source type.
 * \ingroup mrpt_viz_grp
 */
enum class TLightType : uint8_t
{
  Directional = 0,  ///< Infinitely far away, parallel rays (e.g. the sun)
  Point = 1,        ///< Emits in all directions from a position
  Spot = 2          ///< Emits in a cone from a position along a direction
};

/** A single light source (directional, point, or spot).
 * \ingroup mrpt_viz_grp
 */
struct TLight
{
  TLightType type = TLightType::Directional;

  /** Light color */
  mrpt::img::TColorf color = {1.0f, 1.0f, 1.0f};

  /** Diffuse intensity [0,1] */
  float diffuse = 0.8f;

  /** Specular intensity [0,1] */
  float specular = 0.95f;

  /** Direction vector (must be normalized). Used by Directional and Spot. */
  mrpt::math::TVector3Df direction = {-0.40825f, -0.40825f, -0.81650f};

  /** Position in world coordinates. Used by Point and Spot. */
  mrpt::math::TPoint3Df position = {0, 0, 0};

  /** Attenuation factors for Point/Spot: intensity = 1 / (constant +
   *  linear*d + quadratic*d²). Ignored for Directional. */
  float attenuation_constant = 1.0f;
  float attenuation_linear = 0.09f;
  float attenuation_quadratic = 0.032f;

  /** Maximum reach of Point/Spot lights [meters]: the attenuation is
   *  multiplied by a smooth window that reaches exactly zero at this
   *  distance, so the light does not affect anything farther away.
   *  0 (default) means unlimited reach. Ignored for Directional. */
  float range = 0;

  /** Whether this Point/Spot light casts shadows (default: false). Each one
   *  renders the scene into a cube shadow map (six depth passes, each one
   *  cached while nothing within its view changes), so enable it only for the
   *  lights that matter. Only the first MAX_SHADOW_POINT_LIGHTS such lights
   *  cast shadows, and only in viewports with shadow casting enabled. Set a
   *  `range` too, which limits the shadow passes to nearby objects.
   *  Directional lights ignore this flag: the first one always casts
   *  shadows. \sa TLightParameters::point_shadow_map_size */
  bool cast_shadows = false;

  /** Spot light inner cutoff angle in degrees (full intensity cone). */
  float spot_inner_cutoff_deg = 12.5f;
  /** Spot light outer cutoff angle in degrees (light fades to zero). */
  float spot_outer_cutoff_deg = 17.5f;

  /** Factory: creates a directional light. */
  static TLight Directional(
      const mrpt::math::TVector3Df& dir,
      const mrpt::img::TColorf& color = {1.0f, 1.0f, 1.0f},
      float diffuse = 0.8f,
      float specular = 0.95f)
  {
    TLight l;
    l.type = TLightType::Directional;
    l.direction = dir;
    l.color = color;
    l.diffuse = diffuse;
    l.specular = specular;
    return l;
  }

  /** Factory: creates a point light. */
  static TLight PointLight(
      const mrpt::math::TPoint3Df& pos,
      const mrpt::img::TColorf& color = {1.0f, 1.0f, 1.0f},
      float diffuse = 0.8f,
      float specular = 0.95f,
      float att_constant = 1.0f,
      float att_linear = 0.09f,
      float att_quadratic = 0.032f,
      float range = 0)
  {
    TLight l;
    l.type = TLightType::Point;
    l.position = pos;
    l.color = color;
    l.diffuse = diffuse;
    l.specular = specular;
    l.attenuation_constant = att_constant;
    l.attenuation_linear = att_linear;
    l.attenuation_quadratic = att_quadratic;
    l.range = range;
    return l;
  }

  /** Factory: creates a spot light. */
  static TLight SpotLight(
      const mrpt::math::TPoint3Df& pos,
      const mrpt::math::TVector3Df& dir,
      float innerCutoffDeg = 12.5f,
      float outerCutoffDeg = 17.5f,
      const mrpt::img::TColorf& color = {1.0f, 1.0f, 1.0f},
      float diffuse = 0.8f,
      float specular = 0.95f,
      float att_constant = 1.0f,
      float att_linear = 0.09f,
      float att_quadratic = 0.032f,
      float range = 0)
  {
    TLight l;
    l.type = TLightType::Spot;
    l.position = pos;
    l.direction = dir;
    l.color = color;
    l.diffuse = diffuse;
    l.specular = specular;
    l.attenuation_constant = att_constant;
    l.attenuation_linear = att_linear;
    l.attenuation_quadratic = att_quadratic;
    l.spot_inner_cutoff_deg = innerCutoffDeg;
    l.spot_outer_cutoff_deg = outerCutoffDeg;
    l.range = range;
    return l;
  }

  void writeToStream(mrpt::serialization::CArchive& out) const;
  void readFromStream(mrpt::serialization::CArchive& in);
};

/** Lighting model parameters for a viewport.
 *
 * Contains an array of light sources (up to MAX_LIGHTS) plus global
 * settings (ambient, shadow tuning, gamma correction).
 *
 * Shadow mapping is only performed for the first directional light in the
 * array (the "primary" directional light).
 *
 * \sa TLight, Viewport
 * \ingroup mrpt_viz_grp
 */
struct TLightParameters
{
  TLightParameters()
  {
    // Default: one directional light matching the legacy default
    lights.push_back(TLight::Directional({-0.40825f, -0.40825f, -0.81650f}));
  }

  /** The individual light sources (up to MAX_LIGHTS). */
  std::vector<TLight> lights;

  /** Global ambient intensity [0,1]. Used as a fallback when hemisphere
   *  ambient is not enabled (i.e. sky==ground==white). */
  float ambient = 0.2f;

  /** Hemisphere ambient: sky (up-facing) color. Default white, which
   *  together with ambientGroundColor=white falls back to flat ambient. */
  mrpt::img::TColorf ambientSkyColor{1.0f, 1.0f, 1.0f};

  /** Hemisphere ambient: ground (down-facing) color. */
  mrpt::img::TColorf ambientGroundColor{1.0f, 1.0f, 1.0f};

  /** Precomputed indirect light of the scene, which replaces the ambient light
   *  above inside its volume. Values are in the same linear units than those of
   *  the lights, and normally need images with high dynamic range (see
   *  mrpt::opengl::CFBORender::setHDR()). Default: none.
   *  Do not modify the object once it has been rendered: set a new one instead.
   */
  CIrradianceVolume::ConstPtr irradiance_volume;

  /** Shadow tuning parameters ("anti shadow acne").
   *  Applied to the primary directional light only. */
  float shadow_bias = 1e-5f;
  float shadow_bias_cam2frag = 1e-5f;
  float shadow_bias_normal = 1e-4f;

  /** Multiplier from eye distance to the length size of the squared area in
   * which to evaluate shadow casting by the primary directional light.
   * Unitless (meter/meter).
   * \note Currently unused by the renderer: the cascaded shadow maps are
   * sized from the camera view frustum (see shadow_max_distance).
   */
  double eyeDistance2lightShadowExtension = 2.0;

  /** Minimum extension (in [0,1] ratio of the light distance) of the shadow
   * map square ortho frustum.
   * \note Currently unused by the renderer, like
   * eyeDistance2lightShadowExtension. */
  float minimum_shadow_map_extension_ratio = 0.03f;

  /** Number of cascaded shadow map splits (1-4). Default 4.
   *  More cascades concentrate shadow-map resolution near the camera,
   *  dramatically improving quality for close-up scenes (1–10 m).
   *  1 = single shadow map (legacy behavior). */
  uint8_t shadow_cascades = 4;

  /** PSSM split scheme blend factor [0,1]. 0 = uniform splits,
   *  1 = logarithmic splits. Default 0.75.
   *  Higher values (toward 1) push more resolution toward the near
   *  camera range; 0.75 is a good balance for robot-scale scenes. */
  float shadow_cascade_lambda = 0.75f;

  /** Maximum distance from the camera at which shadows are drawn [meters].
   *  The shadow cascades cover this range, so shorter ranges give sharper
   *  shadows. 0 (default) means automatic: 4 times the orbit distance for
   *  orbit cameras, or 40 m for cameras with a free pose (6DOF mode, e.g.
   *  simulated sensor cameras), which have no orbit distance. */
  float shadow_max_distance = 0;

  /** Size in pixels of each of the six faces of the cube shadow maps of
   *  point/spot lights with TLight::cast_shadows (default: 512). */
  uint16_t point_shadow_map_size = 512;

  /** @name Screen-Space Ambient Occlusion (SSAO)
   *  SSAO approximates ambient occlusion from the depth and normal G-buffer
   *  without ray-tracing. Disabled by default.
   *  @{ */

  /** Enable SSAO (default: false). */
  bool ssao_enabled = false;

  /** Hemisphere sampling radius in world units (default: 0.5). */
  float ssao_radius = 0.5f;

  /** Depth comparison bias to avoid self-occlusion (default: 0.025). */
  float ssao_bias = 0.025f;

  /** Exponent applied to the AO factor; >1 darkens, <1 lightens (default: 1.0). */
  float ssao_power = 1.0f;

  /** Minimum AO ambient multiplier [0,1] (default: 0.3).
   *  SSAO remaps the AO factor from [0,1] to [ssao_ambient_floor, 1] before
   *  multiplying the ambient term.  Without a floor, fully-occluded surfaces
   *  that face away from all lights become pitch-black (ambient × 0 = 0).
   *  A value of 0.3 means even the most occluded surfaces retain 30% of their
   *  ambient contribution, keeping them dark but visible. */
  float ssao_ambient_floor = 0.3f;

  /** Number of hemisphere samples: 16, 32, or 64 (default: 32). */
  uint8_t ssao_kernel_size = 32;

  /** @} */

  /** If true (default), enables physically-correct gamma correction via the
   * GPU sRGB pipeline. */
  bool gamma_correction = true;

  /** @name Distance fog
   *  Simple linear or exponential fog based on camera-to-fragment distance.
   *  @{ */

  /** Enable distance fog (default: disabled). */
  bool fog_enabled = false;

  /** Fog blend color (typically matches background). */
  mrpt::img::TColorf fog_color{0.7f, 0.7f, 0.7f};

  /** Distance at which fog begins (linear mode). */
  float fog_near = 20.0f;

  /** Distance at which fog fully obscures geometry (linear mode). */
  float fog_far = 100.0f;

  /** Fog mode: 0=linear, 1=exponential, 2=exponential-squared. */
  uint8_t fog_mode = 0;

  /** Density for exponential fog modes. */
  float fog_density = 0.015f;

  /** @} */

  /** Returns the direction of the first directional light, or a fallback
   *  if none exists. Used for shadow mapping. */
  [[nodiscard]] mrpt::math::TVector3Df primaryDirectionalDirection() const
  {
    for (const auto& l : lights)
    {
      if (l.type == TLightType::Directional)
      {
        return l.direction;
      }
    }
    return {-0.40825f, -0.40825f, -0.81650f};
  }

  void writeToStream(mrpt::serialization::CArchive& out) const;
  void readFromStream(mrpt::serialization::CArchive& in);

  DECLARE_TTYPENAME_CLASSNAME(mrpt::viz::TLightParameters)
};

mrpt::serialization::CArchive& operator>>(
    mrpt::serialization::CArchive& in, mrpt::viz::TLightParameters& o);
mrpt::serialization::CArchive& operator<<(
    mrpt::serialization::CArchive& out, const mrpt::viz::TLightParameters& o);

}  // namespace mrpt::viz
