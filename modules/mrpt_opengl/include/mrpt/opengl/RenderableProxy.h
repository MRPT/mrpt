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
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/TBoundingBox.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/opengl/Buffer.h>
#include <mrpt/opengl/DefaultShaders.h>
#include <mrpt/opengl/TRenderMatrices.h>
#include <mrpt/opengl/VertexArrayObject.h>
#include <mrpt/viz/CVisualObject.h>
#include <mrpt/viz/TLightParameters.h>
#include <mrpt/viz/TTriangle.h>

#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

namespace mrpt::opengl
{
// Forward declarations
class Program;

/** Rendering context passed to RenderableProxy::render().
 * Contains all state needed for rendering an object.
 * \ingroup mrpt_opengl_grp
 */
struct RenderContext
{
  /** The shader program to use for rendering */
  Program* shader = nullptr;

  /** ID of the shader being used */
  shader_id_t shader_id = DefaultShaderID::NONE;

  /** Projection/view/model matrices and camera state */
  const TRenderMatrices* state = nullptr;

  /** Lighting parameters */
  const mrpt::viz::TLightParameters* lights = nullptr;

  /** Is this a shadow map generation pass? */
  bool isShadowMapPass = false;

  /** Instanced draw (only for proxies with supportsInstancing()): the number
   * of instances to draw (0 means a regular draw), and the buffer and byte
   * offset of their model matrices (column-major 4x4 floats, one per
   * instance). The model matrix uniforms are the identity in such draws. */
  int instanceCount = 0;
  Buffer* instanceBuffer = nullptr;
  size_t instanceBufferOffset = 0;
};

/** Base class for GPU-side representations of mrpt::viz::CVisualObject instances.
 *
 * This is the core abstraction that bridges the abstract scene graph
 * (mrpt::viz) with the actual OpenGL rendering (mrpt::opengl).
 *
 * Key responsibilities:
 * - **GPU Resource Management**: Owns OpenGL buffers (VBOs, VAOs, textures)
 * - **Compilation**: Translates abstract object data into GPU buffers
 * - **Incremental Updates**: Efficiently updates only changed data
 * - **Rendering**: Issues OpenGL draw calls using bound shaders
 *
 * Design pattern:
 * Each concrete CVisualObject type has a corresponding RenderableProxy:
 * - viz::VisualObjectParams_Points      → opengl::PointsProxy
 * - viz::VisualObjectParams_Lines       → opengl::LinesProxy
 * - viz::VisualObjectParams_Triangles   → opengl::TrianglesProxy
 * - viz::VisualObjectParams_TexturedTriangles → opengl::TexturedTrianglesProxy
 *
 * Lifecycle:
 * 1. Created by CompiledScene during compilation
 * 2. compile() called once to upload initial data to GPU
 * 3. updateBuffers() called when the source object data changes (dataVersion())
 * 4. render() called every frame to draw
 * 5. Destroyed when source object deleted or scene recompiled
 *
 * Thread safety:
 * - All methods must be called from the OpenGL context thread
 * - Source object access is read-only (via const pointers)
 * - Source objects are tracked via weak_ptr in CompiledScene
 *
 * \sa CompiledScene, CompiledViewport, mrpt::viz::CVisualObject
 * \ingroup mrpt_opengl_grp
 */
class RenderableProxy
{
 public:
  using Ptr = std::shared_ptr<RenderableProxy>;

  RenderableProxy();
  virtual ~RenderableProxy() = default;

  /** @name Core Rendering Interface
   * @{ */

  /** Initial compilation: uploads object data to GPU.
   *
   * This is called once when the proxy is first created. It should:
   * - Create OpenGL buffers (VBOs, VAOs, textures)
   * - Upload initial vertex/color/normal/texture data
   * - Cache any frequently-used values
   *
   * \param sourceObj The abstract viz object (read-only access)
   *
   * \note Must be called from OpenGL context thread
   * \note After this call, the proxy should be ready to render
   */
  virtual void compile(const mrpt::viz::CVisualObject* sourceObj) = 0;

  /** Incremental update: refreshes GPU buffers with changed data.
   *
   * This is called when the data version of the source object changes
   * (mrpt::viz::CVisualObject::dataVersion()). It should:
   * - Re-upload only the changed data (vertices, colors, etc.)
   * - Be as efficient as possible (don't recompile everything)
   *
   * \param sourceObj The abstract viz object (read-only access)
   *
   * \note Must be called from OpenGL context thread
   * \note Default implementation calls compile() - override for efficiency
   */
  virtual void updateBuffers(const mrpt::viz::CVisualObject* sourceObj) { compile(sourceObj); }

  /** Renders this object using the provided context.
   *
   * This is called every frame for visible objects. It should:
   * - Bind appropriate buffers (VAO, VBO, textures)
   * - Set shader uniforms (model matrix, material properties, etc.)
   * - Issue draw calls (glDrawArrays, glDrawElements, etc.)
   *
   * \param rc Rendering context (shader, matrices, lights)
   *
   * \note Must be called from OpenGL context thread
   * \note The shader program is already bound when this is called
   * \note Common matrices (P, V, M) are already uploaded by CompiledViewport
   */
  virtual void render(const RenderContext& rc) const = 0;

  /** @} */

  /** @name Shader and Rendering Properties
   * @{ */

  /** Returns the list of shader programs this object needs.
   *
   * Most objects use a single shader, but some may use multiple
   * (e.g., different shaders for shadow map pass vs. normal rendering).
   *
   * \return Vector of shader IDs, typically with 1 element
   */
  [[nodiscard]] virtual std::vector<shader_id_t> requiredShaders() const = 0;

  /** Does this object cast shadows?
   *
   * Used to determine if the object should be rendered during the
   * shadow map generation pass (1st pass of shadow rendering).
   *
   * \return m_castShadows by default, which follows
   * mrpt::viz::CVisualObject::castShadows() of the object and its parents.
   */
  [[nodiscard]] virtual bool castsShadows() const { return m_castShadows; }

  /** Whether the object is (partly) translucent, so it must be blended
   * over whatever is behind it: such objects are drawn after all the opaque
   * ones, from back to front. */
  [[nodiscard]] virtual bool isTransparent() const { return m_transparent; }

  /** Background objects (e.g. sky boxes) are drawn after all opaque objects,
   * so only the uncovered pixels are shaded, and before transparent ones. */
  [[nodiscard]] virtual bool isBackground() const { return false; }

  /** The shader for the shadow map generation pass (depth only).
   * \return TRIANGLES_SHADOW_1ST by default
   */
  [[nodiscard]] virtual shader_id_t shadowMapShader() const
  {
    return DefaultShaderID::TRIANGLES_SHADOW_1ST;
  }

  /** Should this object be checked for frustum culling?
   *
   * Some objects (like skyboxes) should never be culled even if
   * their bounding box is outside the view frustum.
   *
   * \return true if eligible for culling (default: true)
   */
  [[nodiscard]] virtual bool cullEligible() const { return true; }

  /** Whether render() can draw several copies of this object in a single
   * instanced draw call (see RenderContext::instanceCount). */
  [[nodiscard]] virtual bool supportsInstancing() const { return false; }

  /** The proxy owning the GPU buffers drawn by this one: itself, unless it
   * is one of the occurrences of an object that appears several times in the
   * scene graph, which share the buffers of a single proxy. Proxies with the
   * same geometry() can be drawn together in one instanced draw call. */
  [[nodiscard]] virtual const RenderableProxy* geometry() const { return this; }

  /** A number unique to each proxy, increasing in order of creation, to order
   * the batches of instanced draws deterministically. */
  [[nodiscard]] uint64_t id() const { return m_id; }

  /** @} */

  /** @name Bounding Box (for Culling and Spatial Queries)
   * @{ */

  /** Returns the bounding box of the uploaded geometry, in the object local
   * frame (before applying its model matrix), or nullopt if unknown or empty,
   * in which case the object is never culled.
   */
  [[nodiscard]] const std::optional<mrpt::math::TBoundingBoxf>& localBoundingBox() const
  {
    return m_localBBox;
  }

  /** @} */

  /** @name Type Information
   * @{ */

  /** Returns a human-readable type name for this proxy.
   * Used for debugging and logging.
   */
  [[nodiscard]] virtual const char* typeName() const { return "RenderableProxy"; }

  /** @} */

 protected:
  /** Weak reference to the source viz object.
   * Used to:
   * - Check if source still exists (weak_ptr::expired())
   * - Access source data during updateBuffers() if needed
   * - Query dirty flags
   * Set by CompiledScene during proxy creation.
   */
  std::weak_ptr<const mrpt::viz::CVisualObject> m_sourceObject;

  /** Bounding box of the uploaded geometry, set by compile(). \sa localBoundingBox() */
  std::optional<mrpt::math::TBoundingBoxf> m_localBBox;

  /** Set by compile(). \sa isTransparent() */
  bool m_transparent = false;

  /** \sa id() */
  uint64_t m_id = 0;

  /** Identifies the set of proxies (one per CompiledScene, hence per OpenGL
   * context) that may share GPU resources such as textures. nullptr: share
   * nothing. \sa setResourceScope() */
  const void* m_resourceScope = nullptr;

 public:
  /** Sets the source object reference. Called by CompiledScene during compilation. */
  void setSourceObject(std::weak_ptr<const mrpt::viz::CVisualObject> obj)
  {
    m_sourceObject = std::move(obj);
  }

  /** Model matrix: object local frame -> world frame.
   * Composed from the object's pose (and parent container poses).
   * Set during compilation by CompiledScene. */
  mrpt::math::CMatrixFloat44 m_modelMatrix = mrpt::math::CMatrixFloat44::Identity();

  /** Effective visibility (accounts for parent container visibility).
   * Updated by CompiledScene during dirty-object updates. */
  bool m_visible = true;

  /** Effective shadow casting: mrpt::viz::CVisualObject::castShadows() of
   * the object and all its parents. Updated by CompiledScene. */
  bool m_castShadows = true;

  /** Incremented by CompiledScene whenever the buffers, model matrix,
   * visibility or shadow casting of this proxy may have changed. Used to
   * detect when cached shadow maps must be regenerated. */
  uint64_t m_changeCount = 0;

  /** Point (in the object local frame) whose eye-space depth is used to sort
   * transparent objects. Set by CompiledScene. */
  mrpt::math::TPoint3Df m_sortPointLocal{0, 0, 0};

  /** Sets the scope in which GPU resources (e.g. textures uploaded from the
   * same image) can be shared with other proxies. All proxies of a
   * CompiledScene use the same scope, which must not be shared by proxies
   * rendered with different OpenGL contexts. Must be called before compile().
   */
  void setResourceScope(const void* scope) { m_resourceScope = scope; }

  /** Returns the source object, or nullptr if it has been deleted. */
  [[nodiscard]] std::shared_ptr<const mrpt::viz::CVisualObject> getSourceObject() const
  {
    return m_sourceObject.lock();
  }

  /** Check if source object still exists */
  [[nodiscard]] bool isSourceValid() const { return !m_sourceObject.expired(); }

  /** Check if source object has pending changes (dirty flag) */
  [[nodiscard]] bool sourceNeedsUpdate() const
  {
    auto src = m_sourceObject.lock();
    return src && src->hasToUpdateBuffers();
  }

 protected:
  /** @name Helper Methods for Derived Classes
   * @{ */

  /** Helper: uploads a 4x4 matrix as a uniform to the current shader.
   *
   * \param rc Render context with bound shader
   * \param uniformName Name of the uniform variable in the shader
   * \param matrix The 4x4 matrix to upload
   */
  static void uploadMatrix(
      const RenderContext& rc, const char* uniformName, const mrpt::math::CMatrixFloat44& matrix);

  /** Helper: uploads a 3-component vector as a uniform.
   *
   * \param rc Render context with bound shader
   * \param uniformName Name of the uniform variable
   * \param v The 3D vector
   */
  static void uploadVector3(
      const RenderContext& rc, const char* uniformName, const mrpt::math::TVector3Df& v);

  /** Helper: uploads a color (4 floats) as a uniform.
   *
   * \param rc Render context with bound shader
   * \param uniformName Name of the uniform variable
   * \param color The color (RGBA in [0,1])
   */
  static void uploadColor(
      const RenderContext& rc, const char* uniformName, const mrpt::img::TColorf& color);

  /** Helper: uploads a float scalar as a uniform.
   *
   * \param rc Render context with bound shader
   * \param uniformName Name of the uniform variable
   * \param value The float value
   */
  static void uploadFloat(const RenderContext& rc, const char* uniformName, float value);

  /** Helper: uploads an integer as a uniform.
   *
   * \param rc Render context with bound shader
   * \param uniformName Name of the uniform variable
   * \param value The integer value
   */
  static void uploadInt(const RenderContext& rc, const char* uniformName, int value);

  /** Helper: uploads the light sources and ambient terms in rc.lights to the
   * light uniforms (num_lights, light_*[], ambient...) of the bound shader.
   */
  static void uploadLights(const RenderContext& rc);

  /** @} */

 public:
  // Prevent copying (these own GPU resources)
  RenderableProxy(const RenderableProxy&) = delete;
  RenderableProxy& operator=(const RenderableProxy&) = delete;

  // Allow moving
  RenderableProxy(RenderableProxy&&) = default;
  RenderableProxy& operator=(RenderableProxy&&) = default;
};

/** Specialization for proxies that render points.
 *
 * This provides common functionality for all point-based rendering,
 * including vertex and color buffer management.
 *
 * \sa mrpt::viz::VisualObjectParams_Points
 * \ingroup mrpt_opengl_grp
 */
class PointsProxyBase : public RenderableProxy
{
 public:
  PointsProxyBase() = default;

  void compile(const mrpt::viz::CVisualObject* sourceObj) override;
  void updateBuffers(const mrpt::viz::CVisualObject* sourceObj) override;
  void render(const RenderContext& rc) const override;

  std::vector<shader_id_t> requiredShaders() const override { return {DefaultShaderID::POINTS}; }
  [[nodiscard]] bool castsShadows() const override { return false; }

  const char* typeName() const override { return "PointsProxyBase"; }

 protected:
  /** Vertex buffer (positions) */
  Buffer m_vertexBuffer{Buffer::Type::Vertex};

  /** Color buffer (per-vertex colors) */
  Buffer m_colorBuffer{Buffer::Type::Vertex};

  /** Vertex Array Object (caches attribute bindings) */
  VertexArrayObject m_vao;

  /** Number of points to render */
  size_t m_pointCount = 0;

  /** If false, all points have m_baseColor */
  bool m_hasColorBuffer = false;

  /** If true, back-facing points are hidden using m_directionBuffer */
  bool m_hasDirectionBuffer = false;
  Buffer m_directionBuffer{Buffer::Type::Vertex};
  mrpt::img::TColor m_baseColor{0xff, 0xff, 0xff, 0xff};
};

/** Specialization for proxies that render lines/wireframes.
 *
 * This provides common functionality for all line-based rendering,
 * including vertex, color, and line parameter management.
 *
 * Lines of (effective) width 1 pixel are drawn as `GL_LINES` with the
 * DefaultShaderID::WIREFRAME shader. Wider lines are drawn with
 * DefaultShaderID::WIREFRAME_THICK: one screen-aligned quad per segment, made
 * in the vertex shader by an instanced draw that reads both endpoints from the
 * same vertex buffers (`glLineWidth()` > 1 is not available in OpenGL core
 * profile, OpenGL ES, or WebGL).
 *
 * \sa mrpt::viz::VisualObjectParams_Lines
 * \ingroup mrpt_opengl_grp
 */
class LinesProxyBase : public RenderableProxy
{
 public:
  LinesProxyBase() = default;

  void compile(const mrpt::viz::CVisualObject* sourceObj) override;
  void updateBuffers(const mrpt::viz::CVisualObject* sourceObj) override;
  void render(const RenderContext& rc) const override;

  std::vector<shader_id_t> requiredShaders() const override
  {
    if (drawsThickLines())
    {
      return {DefaultShaderID::WIREFRAME_THICK};
    }
    return {DefaultShaderID::WIREFRAME};
  }
  [[nodiscard]] bool castsShadows() const override { return false; }

  const char* typeName() const override { return "LinesProxyBase"; }

  /** The width in pixels the lines are drawn with: like `glLineWidth()`,
   * widths of aliased lines are rounded to whole pixels, and anti-aliased
   * lines keep fractional widths. Never less than 1. */
  [[nodiscard]] float effectiveLineWidth() const;

  /** Whether lines are drawn as quads (WIREFRAME_THICK): when their width
   * rounds to 2 pixels or more. Thinner anti-aliased lines (e.g. the default
   * 1.3 of grid planes) keep the GL_LINES path. */
  [[nodiscard]] bool drawsThickLines() const { return std::round(m_lineWidth) > 1.0f; }

 protected:
  /** Vertex buffer (line endpoints) */
  Buffer m_vertexBuffer{Buffer::Type::Vertex};

  /** Color buffer (per-vertex colors) */
  Buffer m_colorBuffer{Buffer::Type::Vertex};

  /** Vertex Array Object for GL_LINES (thin lines) */
  VertexArrayObject m_vao;

  /** Vertex Array Object for instanced quads (thick lines): the same buffers,
   * with both endpoints of each segment as per-instance attributes. */
  VertexArrayObject m_vaoThick;

  /** Number of vertices (lines have 2 vertices each) */
  size_t m_vertexCount = 0;

  /** Line width, in pixels, as set in the source object */
  float m_lineWidth = 1.0f;

  /** Anti-aliasing enabled */
  bool m_antiAliasing = false;

  /** If false, all vertices have m_baseColor */
  bool m_hasColorBuffer = false;
  mrpt::img::TColor m_baseColor{0xff, 0xff, 0xff, 0xff};

 private:
  void renderThick(const RenderContext& rc) const;
};

/** Specialization for proxies that render triangles (with or without lighting).
 *
 * This provides common functionality for triangle mesh rendering.
 *
 * \sa mrpt::viz::VisualObjectParams_Triangles
 * \ingroup mrpt_opengl_grp
 */
class TrianglesProxyBase : public RenderableProxy
{
 public:
  TrianglesProxyBase() = default;

  void compile(const mrpt::viz::CVisualObject* sourceObj) override;
  void updateBuffers(const mrpt::viz::CVisualObject* sourceObj) override;
  void render(const RenderContext& rc) const override;

  std::vector<shader_id_t> requiredShaders() const override;

  const char* typeName() const override { return "TrianglesProxyBase"; }

 protected:
  /** Vertex buffer (triangle vertices) */
  Buffer m_vertexBuffer{Buffer::Type::Vertex};

  /** Normal buffer (per-vertex normals) */
  Buffer m_normalBuffer{Buffer::Type::Vertex};

  /** Color buffer (per-vertex colors) */
  Buffer m_colorBuffer{Buffer::Type::Vertex};

  /** Vertex Array Object */
  VertexArrayObject m_vao;

  /** Number of triangles */
  size_t m_triangleCount = 0;

  /** Lighting enabled */
  bool m_lightEnabled = true;

  /** Face culling mode */
  mrpt::viz::TCullFace m_cullFace = mrpt::viz::TCullFace::NONE;

  /** Determines which shader to use based on lighting and shadow settings */
  shader_id_t selectShader(bool isShadowMapPass) const;
};

/** Tangent of the texture mapping of a triangle (direction of increasing u)
 * as (x,y,z), and its handedness (+1 or -1) as w, for normal mapping.
 *
 * The textured triangle shaders build the bitangent as cross(N, T) * w, with N
 * the interpolated vertex normal, so the handedness is computed with the
 * vertex normals, not with the triangle winding. If the vertex normals sum to
 * zero, the winding decides; if they lie on both sides of the face, their sum
 * (the normal at the centroid) decides. A degenerate mapping gives (1,0,0,1).
 *
 * \ingroup mrpt_opengl_grp
 */
[[nodiscard]] std::array<float, 4> triangleTangent(const mrpt::viz::TTriangle& t);

/** Specialization for proxies that render textured triangles.
 *
 * Extends TrianglesProxyBase with texture coordinate and texture management.
 *
 * \sa mrpt::viz::VisualObjectParams_TexturedTriangles
 * \ingroup mrpt_opengl_grp
 */
class TexturedTrianglesProxyBase : public TrianglesProxyBase
{
 public:
  TexturedTrianglesProxyBase() = default;

  void compile(const mrpt::viz::CVisualObject* sourceObj) override;
  void updateBuffers(const mrpt::viz::CVisualObject* sourceObj) override;
  void render(const RenderContext& rc) const override;

  std::vector<shader_id_t> requiredShaders() const override;

  const char* typeName() const override { return "TexturedTrianglesProxyBase"; }

 protected:
  /** Texture coordinate buffer (UV coordinates) */
  Buffer m_texCoordBuffer{Buffer::Type::Vertex};

  /** Tangent vector buffer (for normal mapping TBN matrix) */
  Buffer m_tangentBuffer{Buffer::Type::Vertex};

  /** Texture object (owned externally, managed by TextureCache) */
  class Texture* m_texture = nullptr;

  /** Texture interpolation (linear vs nearest) */
  bool m_textureInterpolate = false;

  /** Use mipmaps */
  bool m_textureMipMaps = true;
};

}  // namespace mrpt::opengl