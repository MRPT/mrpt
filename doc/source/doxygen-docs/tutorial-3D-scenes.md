\page tutorial_3D_scenes Tutorial: 3D scenes

# 1. Examples

If you prefer directly jumping to example code, see:

- \ref opengl_objects_demo
- \ref gui_display3D_example
- \ref opengl_ssao_demo
- \ref opengl_normal_maps
- \ref opengl_skybox_example
- \ref opengl_custom_shaders_demo
- \ref opengl_offscreen_render_example
- \ref gui_nanogui_demo

# 2. MRPT Rendering Architecture

## 2.1 Two-module design: `mrpt_viz` and `mrpt_opengl`

In MRPT 3, the 3D scene graph and the OpenGL rendering code live in two
separate modules:

- **mrpt_viz** (namespace `mrpt::viz`): abstract scene graph. No OpenGL/GPU dependencies.
- **mrpt_opengl** (namespace `mrpt::opengl`): GPU rendering, shaders, textures, OpenGL calls.

**mrpt_viz** defines all the visual primitives (CBox, CSphere, CGridPlaneXY,
CPointCloud, etc.), the scene container (Scene), viewports (Viewport), and
camera (CCamera). It only depends on other MRPT libraries, so scenes can be
built, saved and loaded on systems without a GPU or OpenGL.

**mrpt_opengl** takes a `mrpt::viz::Scene` and renders it using OpenGL.
It uses a "compiled scene" approach where abstract viz objects are translated
into GPU-side proxies that own the actual OpenGL buffers (VBOs, VAOs, textures).

## 2.2 Key class hierarchy (mrpt_viz)

```
mrpt::viz::CVisualObject  (base: pose, color, name, visibility, change counters)
 ├── VisualObjectParams_Triangles          (mixin: triangle buffer, lighting, cull face)
 ├── VisualObjectParams_TexturedTriangles  (mixin: textured triangle buffer, texture image,
 │                                          normal, emissive and detail maps)
 ├── VisualObjectParams_Lines              (mixin: line buffer, line width, anti-aliasing)
 └── VisualObjectParams_Points             (mixin: point buffer, point size)
```

Concrete primitives inherit from CVisualObject and one or more of the
`VisualObjectParams_*` mixins to declare which kind of geometry they produce.
For example:
- `CGridPlaneXY` inherits `CVisualObject` + `VisualObjectParams_Lines` (lines only).
- `CArrow` and `CCylinder` inherit `CVisualObject` + `VisualObjectParams_Triangles` (triangles only).
- `CBox` and `CSphere` inherit `CVisualObject` + `VisualObjectParams_Triangles` +
  `VisualObjectParams_Lines` (solid faces or wireframe).
- `CMesh` and `CSetOfTexturedTriangles` inherit `VisualObjectParams_TexturedTriangles`.

The scene graph is:
```
Scene
 └── Viewport[]              ("main" always exists)
      ├── CCamera            (the viewport camera)
      ├── TLightParameters   (lights, shadows, SSAO, fog)
      └── CVisualObject[]    (the objects to render)
           └── CSetOfObjects (recursive container)
```

## 2.3 Key class hierarchy (mrpt_opengl) and the Proxy pattern

```
mrpt::opengl::RenderableProxy  (base: compile, updateBuffers, render, requiredShaders)
 ├── PointsProxyBase      → PointsProxy: renders VisualObjectParams_Points data
 ├── LinesProxyBase       → LinesProxy: renders VisualObjectParams_Lines data
 ├── TrianglesProxyBase   → TrianglesProxy: renders VisualObjectParams_Triangles data
 │    ├── TexturedTrianglesProxyBase → TexturedTrianglesProxy: adds texture support
 │    └── (Text3DProxy, Text2DLabelProxy): internal, triangle geometry of CText3D / CText
 └── SkyBoxProxy          renders CSkyBox
```

Each `RenderableProxy` owns the GPU resources (buffers, VAO) for one rendering
pass of one viz object. The proxies are created and managed by `CompiledScene`.

The overall rendering pipeline classes are:

```
CompiledScene              manages all proxies, performs incremental updates
 ├── ShaderProgramManager   owns the shader programs (shared by all viewports)
 └── CompiledViewport[]     one per viz::Viewport
      ├── RenderableProxy[] the proxies of the viewport objects
      ├── TRenderMatrices   projection/view/model matrix state
      └── shadow maps       (optional) cascaded depth array of the sun, and
                            cube depth maps of point/spot lights
```

## 2.4 Rendering data flow

### Compilation and incremental updates

`CompiledScene::compile(scene)` keeps a reference to the scene and calls
`CompiledScene::updateIfNeeded()`, which is also called before each frame by
`CompiledScene::render()` (unless disabled with `setAutoUpdate(false)`):

1. The compiled viewports are synchronized with those of the scene (added or
   removed viewports, camera, lights, clone and image-view modes). This is
   always done, since it is cheap.
2. If no viewport changed and `mrpt::viz::sceneChangeCount()` (a global
   counter of changes to any object of any scene) is the same as in the last
   update, nothing else is done: the scene graph is not traversed.
3. Otherwise, the scene graph of each viewport is traversed. Each position of
   an object in the graph has a node, which holds a `weak_ptr` to the object,
   so objects removed from the scene are not kept alive by the renderer:
   - Nodes of objects no longer in the scene release their proxies, and new
     objects get new nodes.
   - If the `transformVersion()` of the object (or the transform of a
     parent) changed, the world (model) matrix, visibility and shadow casting
     of the node are recomputed. No buffer is regenerated.
   - Containers (`CSetOfObjects`) recurse into their children. Visible
     `CLight` objects are collected as lights, in world coordinates.
   - Other objects are compiled the first time they are visible:
     `createProxiesByType()` creates one proxy per `VisualObjectParams_*`
     mixin (see section 2.8), `obj->updateBuffersIfNeeded()` fills the
     viz-side CPU buffers (triangles, lines, points) from the geometric
     parameters, and `proxy->compile(obj)` uploads them to the GPU.
   - If the `dataVersion()` of an object changed, its CPU buffers are
     regenerated (`obj->updateBuffersIfNeeded()`) and uploaded again
     (`proxy->updateBuffers(obj)`).

   Compiling and updating buffers is done once per object, however many times
   it appears in the scene graph (see "Shared objects and instancing" in
   section 2.8).

### Change tracking

- Setters of the geometry or appearance of an object (e.g.
  `box.setBoxCorners(...)`, `setColor()`) call `notifyChange()`, which
  increments its `dataVersion()`.
- Setters of the pose, scale, visibility or shadow casting call
  `notifyTransformChange()`, which only increments its `transformVersion()`,
  so renderers update where and whether the object is drawn without
  regenerating its buffers.
- Both increment `mrpt::viz::sceneChangeCount()`. Inserting or removing
  objects also increments `mrpt::viz::sceneStructureChangeCount()`.
- Each `CompiledScene` remembers the versions it uploaded, so several
  renderers (e.g. a GUI window and off-screen sensor cameras) can render the
  same scene. `updateBuffersIfNeeded()` makes sure the CPU buffers of an object
  are regenerated only once per change, whatever the number of renderers.

### Rendering (`CompiledViewport::render()`)

For each viewport:
1. Compute the pixel viewport from its normalized coordinates, and clear it
   (unless it is transparent).
2. Update the projection/view matrices from the camera. If shadows are
   enabled, also compute the projection-view matrix of each shadow cascade of
   the primary directional light (`cascade_light_pv[]`, see section 2.7).
3. If shadows are enabled, render the shadow maps (1st pass, depth only): one
   pass per cascade, and one per cube face of each point/spot light casting
   shadows (section 2.7). Each triangle proxy is drawn with its
   `shadowMapShader()` (`TRIANGLES_SHADOW_1ST`, or
   `TEXTURED_TRIANGLES_SHADOW_1ST` for textures with alpha cutout).
4. If SSAO is enabled, run its geometry, AO and blur passes (section 2.10).
5. Build a `RenderQueue` for the normal scene pass, skipping proxies outside
   the view frustum, in three layers drawn in this order: opaque objects
   (grouped by shader, then by geometry to draw copies of an object
   together, see section 2.8, then front to back), background objects (sky
   boxes), and transparent objects (back to front). When shadows are enabled,
   lit shaders are replaced with their shadow 2nd-pass variants
   (`TRIANGLES_LIGHT` → `TRIANGLES_SHADOW_2ND`, `TEXTURED_TRIANGLES_LIGHT` →
   `TEXTURED_TRIANGLES_SHADOW_2ND`).
6. Process the queue: for each shader, bind it once, upload the per-shader
   uniforms (`p_matrix`, `v_matrix`, lights, shadow cascades, SSAO) and bind
   the shadow depth textures (`SHADOW_MAP_TEXTURE_UNIT`,
   `POINT_SHADOW_MAP_TEXTURE_UNIT`) for 2nd-pass shadow shaders, then render
   all objects using that shader (uploading per-object model matrix uniforms
   and material parameters). Consecutive opaque copies of the same geometry
   are drawn with a single instanced draw call.
7. Draw the 2D text messages and the viewport border on top.

## 2.5 Off-screen rendering with CFBORender

`mrpt::opengl::CFBORender` provides off-screen rendering without a GUI window:
- Creates its own EGL context by default (headless rendering, works without a
  display, and from any thread: each instance has its own context).
- Maintains a `CompiledScene` internally (created on the first render, and
  recreated if a different scene is rendered).
- Renders RGB images (`render_RGB()`), RGB and depth (`render_RGBD()`), or
  depth only (`render_depth()`).
- The camera is that of the `"main"` viewport, or can be overridden with
  `setCamera()`.
- RGB images can simulate a real camera with lens distortion
  (`setLensDistortion()`) and pixel noise (`setRGBNoise()`), applied on the
  GPU in a second pass (`FBO_RGB_POSTPROCESS` shader).
- They can also simulate its exposure, in scenes with very bright and dark
  areas: see high dynamic range below.
- Antialiasing (smooth edges) is enabled with `CFBORender::Parameters::samples`,
  e.g. 4. Depth values are never averaged.

### High dynamic range (HDR)

By default, light above 1 (white) is clipped: a window cannot be brighter than
a white wall. With `setHDR()`, the scene is rendered into a floating point image
(`GL_RGBA16F`), and then converted to 8 bits as a camera does:

```cpp
mrpt::opengl::CFBORender::HDRParameters hdr;
hdr.enabled = true;
// Optional, defaults to an automatic exposure:
hdr.exposureMode = mrpt::opengl::CFBORender::HDRParameters::ExposureMode::Manual;
hdr.exposureEV = -2.0f;  // 2 stops darker: light x 1/4
renderer.setHDR(hdr);
```

The steps are, in this order: lens distortion, glow (light spread by the lens),
exposure and white balance, tone curve, sRGB encoding, and noise.

- The automatic exposure maps the log-average luminance of each image, with its
  glow, to `autoKey`, within limits. `autoAdaptation` simulates the reaction time of the
  camera; 0 locks the exposure measured in the first image, needed if several renders
  form one image.
- `whiteBalance` enables an automatic white balance. By default colors are kept.
- `lastExposureEV()` returns the exposure used in the last image.
- `render_RGB_linear()` returns the light of each pixel as `float` values,
  not clipped at 1, for user code with its own sensor model. It does not need HDR to be
  enabled.
- Background colors are sRGB colors, also with HDR. Use values above 1 for a
  bright sky: e.g. 2 is about 5 times brighter than white, and 4 about 25 times.
- Text messages and image views are part of the image, so they are exposed too.
- Only `CFBORender` images have HDR: GUI windows still clip the light at 1.

See \ref opengl_offscreen_render_example and \ref opengl_multithread_rendering.

## 2.6 Shader system

The rendering pipeline uses a set of built-in GLSL shader programs, each
identified by a numeric ID defined in mrpt::opengl::DefaultShaderID.
Shader programs are owned by the `ShaderProgramManager` of each
`CompiledScene` (i.e. of each GUI window or CFBORender), shared by all its
viewports, and compiled the first time they are used. Users can override
individual built-in shaders for custom effects (see below).

### Built-in shaders

The following shaders are defined (GLSL ES 3.00, so they also run on
OpenGL ES 3.0 and WebGL2; source files live in `modules/mrpt_opengl/shaders/`):

- **POINTS** (ID 0): Renders point primitives. Vertex shader transforms
  positions by the model-view-projection matrix; fragment shader outputs
  the per-vertex color.
- **WIREFRAME** (ID 1): Renders line primitives (wireframe edges, grids,
  CSetOfLines, CSimpleLine) as `GL_LINES`, 1 pixel wide. Supports per-vertex
  color.
- **TEXT** (ID 2): A legacy text shader, not used by the current renderer:
  text (CText, CText3D, and the 2D text messages of viewports) is converted
  into triangles and drawn with the triangle shaders.
- **POINTS_HIDE_BACK_FACING** (ID 3): Like POINTS, plus a per-vertex
  direction attribute; points whose direction faces away from the camera are
  moved out of the clip volume. Selected by `PointsProxy` only when the object
  has `enableHideBackFacingPoints()` and a direction per point
  (`setPointDirections()`), see section 2.12.
- **WIREFRAME_THICK** (ID 4): Renders lines wider than 1 pixel as
  screen-aligned quads, without a geometry shader (see section 2.13).
- **SKYBOX** (ID 5): Renders a cube-mapped skybox behind the scene.
- **TRIANGLES_LIGHT** (ID 10): Renders lit, non-textured triangles with
  Blinn-Phong lighting from all the light sources in TLightParameters
  (see section 2.11), plus hemisphere ambient, emission, fog and SSAO.
- **TEXTURED_TRIANGLES_LIGHT** (ID 11): Same as TRIANGLES_LIGHT but
  samples a diffuse texture map, an emissive map (texture unit 5), optional
  detail maps (units 7 and 8, see section 2.9), and
  supports normal mapping via a tangent-space normal map (texture unit 2). The vertex shader passes
  per-vertex tangent vectors (attribute location 4) to the fragment
  shader, which builds a TBN matrix and perturbs the surface normal
  before lighting. Used by CSetOfTexturedTriangles, CMesh, CTexturedPlane,
  the textured meshes of CAssimpModel, etc.
- **TRIANGLES_NO_LIGHT** (ID 12): Renders unlit, non-textured triangles
  (flat color from vertex attributes). Used when lighting is disabled, and for
  text.
- **TEXTURED_TRIANGLES_NO_LIGHT** (ID 13): Unlit textured triangles
  (with the optional detail color map).
- **TRIANGLES_SHADOW_1ST** (ID 20): First pass of shadow mapping.
  Renders the scene from the light's point of view into a depth-only FBO.
  Used for non-textured triangles, and for textured ones without alpha cutout.
- **TRIANGLES_SHADOW_2ND** (ID 21): Second pass of shadow mapping.
  Renders lit triangles while sampling the shadow depth maps (directional
  light cascades and point/spot light cube maps) to determine whether each
  fragment is in shadow. Includes PCF soft-shadow filtering (see section 2.7).
- **TEXTURED_TRIANGLES_SHADOW_1ST** (ID 22): First pass of shadow mapping
  for textured triangles with alpha cutout (`TAlphaMode::Mask`): it samples
  the texture alpha, so the cut-out parts (e.g. foliage) cast no shadows.
- **TEXTURED_TRIANGLES_SHADOW_2ND** (ID 23): Same as TRIANGLES_SHADOW_2ND
  but with diffuse texture sampling, normal mapping and detail maps.
- **DEBUG_TEXTURE_TO_SCREEN** (ID 30): Debug helper that renders a texture
  as a full-screen quad (useful for visualizing the shadow map).
- **SSAO_GEOMETRY** (ID 40): SSAO geometry pre-pass. Renders view-space
  position and normal into a two-attachment G-buffer (MRT). Only triangle
  objects with lit shaders participate.
- **SSAO_COMPUTE** (ID 41): SSAO hemisphere-sampling compute pass.
  Full-screen triangle shader that reads the G-buffer and accumulates
  ambient occlusion using a random hemisphere kernel rotated by a tiling
  noise texture.
- **SSAO_BLUR** (ID 42): SSAO blur pass. A 5x5 box blur of the raw
  per-pixel AO result, to suppress noise before it is used by lit shaders.
- **FBO_RGB_POSTPROCESS** (ID 50): Lens distortion, high dynamic range and
  pixel noise of the RGB images of CFBORender.
- **FBO_RGB_REDUCE** (ID 51): Shrinks the image of CFBORender by 4, to measure
  its exposure and to draw the glow (only with high dynamic range).
- **FBO_RGB_RESOLVE** (ID 52): Averages the samples of the images of CFBORender
  with both antialiasing and high dynamic range, so edges next to very bright
  areas are smooth too. It is GLSL 3.30 core, for its multisampled texture.

### Custom shaders

A built-in shader can be replaced with a custom program, compiled with
`ShaderProgramManager::loadCustomProgram()` and installed with
`ShaderProgramManager::overrideBuiltinProgram()`. Both must run on the
OpenGL thread: for a `mrpt::gui::CDisplayWindow3D`, use
`sendFunctionWithShaderManager()` once the window is open:

```cpp
win.wait_for_GL_context();
win.sendFunctionWithShaderManager(
    [vertexSrc, fragmentSrc](mrpt::opengl::ShaderProgramManager& mgr)
    {
      std::string errMsg;
      auto prog = mgr.loadCustomProgram("my_shader", vertexSrc, fragmentSrc, "", &errMsg);
      if (prog)
      {
        mgr.overrideBuiltinProgram(mrpt::opengl::DefaultShaderID::TRIANGLES_NO_LIGHT, prog);
      }
    });
```

Each object is drawn with the shader given by its proxy (section 2.4): e.g.
`TRIANGLES_NO_LIGHT` is only used by triangles with lighting disabled
(`VisualObjectParams_Triangles::enableLight(false)`) and by text, while lit
objects use `TRIANGLES_LIGHT`, or `TRIANGLES_SHADOW_2ND` if shadows are
enabled. The custom program must use the same vertex attribute locations as
the built-in shader it replaces (see the shader sources). The renderer only sets
the uniforms a program declares, so it may use a subset of them; common ones
(`pmv_matrix`, `mv_matrix`, `p_matrix`, `v_matrix`, `m_matrix`, ...) are
registered automatically. Triangle shaders must also apply the per-instance
model matrix attribute `instanceMatrix` (location 5,
`INSTANCE_MATRIX_ATTRIB_LOCATION`) as the built-in ones do
(`gl_Position = pmv_matrix * (instanceMatrix * vec4(position, 1.0))`), or
copies of a shared object drawn instanced would all appear at the same place
(section 2.8). See the example \ref opengl_custom_shaders_demo.

## 2.7 Shadow mapping

MRPT supports real-time shadow mapping using a standard two-pass algorithm
with Percentage-Closer Filtering (PCF): cascaded shadow maps for the primary
directional light, and cube shadow maps for point and spot lights with
`TLight::cast_shadows` (see "Point and spot light shadows" below).

### Enabling shadows

Shadows are enabled per viewport (mrpt::viz::Viewport), and are disabled by
default. The cascaded shadows are those of the "primary" directional light:
the first directional light among those of the viewport,
`viewport->lightParameters().lights`, followed by those of the visible
`mrpt::viz::CLight` objects of the scene, wherever it is in that list (see
`TLightParameters::primaryDirectionalDirection()`).

```cpp
auto vp = scene.getViewport();  // the "main" viewport
vp->enableShadowCasting(true);  // optionally: (true, 4096, 4096)

// Shadows of a point light (in addition to the default directional light):
auto& lp = vp->lightParameters();
auto lamp = mrpt::viz::TLight::PointLight({0.0f, 0.0f, 3.0f});
lamp.range = 10.0f;
lamp.cast_shadows = true;
lp.lights.push_back(lamp);
```

Objects that should not cast shadows: `CVisualObject::castShadows(false)`.

### How it works

**Pass 1 (depth from light):**
The scene is rendered from the light's viewpoint into depth-only
framebuffers (the "shadow maps"). The view frustum of the camera is split
into up to 4 depth ranges (cascades); for each one, the light uses an
orthographic projection fitted to the bounding sphere of that slice of the
camera frustum, rendered into one layer of a 2D array depth texture. The
shadow map resolution defaults to 2048 x 2048 pixels per cascade.
Shader used: TRIANGLES_SHADOW_1ST (ID 20), or TEXTURED_TRIANGLES_SHADOW_1ST
(ID 22) for textures with alpha cutout.

**Pass 2 (render with shadows):**
The scene is rendered normally from the camera's viewpoint. For each
fragment, the shadow shader selects the cascade from its view-space depth,
transforms the fragment position into that cascade's light clip space and
samples the shadow map to determine if the fragment is occluded. If the depth
stored in the shadow map is less than the fragment's depth from the light,
the fragment is in shadow, and the diffuse and specular contributions of the
primary light are removed (ambient and other lights remain).
Shaders used: TRIANGLES_SHADOW_2ND (ID 21) and
TEXTURED_TRIANGLES_SHADOW_2ND (ID 23).

### PCF soft shadows

The shadow fragment shader (`shadow-calculation.f.glsl`) uses a 3 x 3 PCF
kernel: it takes 9 samples around the fragment position, each one a
hardware-filtered 2x2 depth comparison, and averages the results, producing
soft shadow edges instead of hard aliased boundaries.

Three bias parameters (in `TLightParameters`) prevent shadow acne
(self-shadowing artifacts):
- `shadow_bias`: constant depth bias.
- `shadow_bias_cam2frag`: bias proportional to the distance from the camera.
- `shadow_bias_normal`: bias proportional to the surface angle relative to the
  light direction (`1 - dot(normal, -light_direction)`).

### Light configuration

Shadow-related API:
- `Viewport::enableShadowCasting(bool, sizeX, sizeY)`: Enable/disable
  shadow mapping and optionally set the shadow map resolution.
- `Viewport::setLightShadowClipDistances(near, far)`: depth range of the
  camera covered by the cascades (default: 0.01 to 1000 m). The effective far
  plane is `min(far, camera_clip_far)` (see
  `Viewport::setViewportClipDistances()`), so cascades never extend beyond
  what the camera can see.
- `TLightParameters::shadow_max_distance`: maximum distance from the camera
  at which shadows are drawn, which further limits the far plane above. 0
  (default) means automatic: 4 times the orbit distance for orbit cameras, or
  40 m for cameras with a free pose (6DOF mode, e.g. simulated sensors).
- `TLightParameters::shadow_cascades` and `shadow_cascade_lambda`: see below.
- `TLightParameters::primaryDirectionalDirection()`: Returns the direction
  of the first directional light in the `lights` array (used for the shadow
  map light-view matrices).
- `TLightParameters::point_shadow_map_size`: size of each cube face of the
  point/spot light shadow maps.

`TLightParameters::eyeDistance2lightShadowExtension` and
`minimum_shadow_map_extension_ratio` only affect the single (non-cascaded)
light projection of `TRenderMatrices::computeLightProjectionMatrix()`, which
the renderer does not use.

### Shadow resolution and cascade sizing

Shadow quality (texel density in world space) is determined by:

    texel_size = cascade_frustum_diameter / shadow_map_size_px

Each cascade's frustum diameter is that of the bounding sphere of the 8
corners of its slice of the camera frustum. If the depth range covered by the
cascades is too large, the cascades are large too and shadows become
pixelated: that is why the far plane is limited by the camera far plane and
by `shadow_max_distance`.

Cascade split distances follow the PSSM scheme: the far plane of cascade
`i` (of `N`) is `lambda * c_log + (1 - lambda) * c_uni`, with
`c_log = near * (far/near)^(i/N)` and `c_uni = near + (far - near) * i/N`.

Default cascade parameters (tuned for robot-scale scenes):

| Parameter | Default | Notes |
|-----------|---------|-------|
| `shadow_cascades` | 4 | 1 to 4. More cascades → finer near-camera shadows |
| `shadow_cascade_lambda` | 0.75 | 0=uniform, 1=logarithmic; 0.75 concentrates resolution near the camera |

### Point and spot light shadows

Point and spot lights with `TLight::cast_shadows = true` also cast shadows,
in viewports with shadow casting enabled. All of them can cast shadows
(`MAX_SHADOW_POINT_LIGHTS` = `MAX_LIGHTS` = 8).

**Pass 1:** each light renders the scene into a cube shadow map: six depth
passes with a 90 degree perspective projection, one per cube face, into six
layers of a single `GL_TEXTURE_2D_ARRAY` (`GL_DEPTH_COMPONENT24`) shared by
all the lights. A single 2D array (instead of cube map textures) needs only
one texture unit (`POINT_SHADOW_MAP_TEXTURE_UNIT`) and works on OpenGL ES 3.0,
which has neither geometry shaders nor cube map arrays. The size of each face
is `TLightParameters::point_shadow_map_size` (default: 512 pixels).

To keep its cost low:
- The far plane of the cube faces is the light reach: its `range`, or where
  its attenuation drops below 1/256, or the farthest shadow caster for lights
  with unlimited reach. Only the objects within the frustum of each face are
  drawn.
- Spot lights only render the cube faces their cone reaches (e.g. a single
  face for a spot light pointing straight down, with an outer cutoff angle
  below 35 degrees, i.e. a cone narrower than 70 degrees).
- Each cube face is reused in later frames while neither the light nor any
  shadow caster within its frustum changes (a signature of the light
  parameters and of the `RenderableProxy::m_changeCount` of those objects). In
  a scene with static lamps, only the lamps near moving objects render again.

**Pass 2:** the shadow 2nd-pass shaders (`PointShadowCalculation()` in
`shadow-calculation.f.glsl`) select the cube face from the major axis of the
light-to-fragment vector, compute the depth of the fragment in that face, and
take 4 hardware 2x2 PCF samples. A normal offset of about 1.5 texels avoids
shadow acne. Lights only do this for fragments they actually light (facing
them, and within their range and cone).

Objects enclosing a light (e.g. a lamp shade) must not cast shadows:
`CVisualObject::castShadows(false)`. The cube face convention is duplicated in
`CompiledViewport.cpp` and `shadow-calculation.f.glsl`.

Rendering cost (1280x800, 400 objects, NVIDIA RTX 5060, milliseconds per
frame, including the frame read back):

| Point lights with shadows | Static | Moving |
|---|---|---|
| 0 | 2.05 | 2.04 |
| 1 | 2.13 | 2.41 |
| 2 | 2.13 | 2.71 |
| 4 | 2.21 | 3.36 |
| 7 | 2.36 | 4.35 |

GPU memory: about 6 MB per light with the default 512 pixel faces. Each
viewport (e.g. a GUI view and each simulated camera) renders its own cube
maps.

## 2.8 Proxy system details

Each CVisualObject in the scene can produce **multiple** rendering proxies
(one per kind of geometry). For example, a CBox with both solid faces
and wireframe edges gets two proxies: a TrianglesProxy and a LinesProxy.
The function `CompiledScene::createProxiesByType()` inspects the object's
`VisualObjectParams_*` mixins and creates one proxy for each:
`TexturedTrianglesProxy` (or else `TrianglesProxy`), `PointsProxy` and
`LinesProxy`. `CSkyBox`, `CText` and `CText3D` get their own special proxies.

When the `dataVersion()` of an object changes (via `notifyChange()`), the
next update re-uploads the geometry buffers of all of its proxies; when only
its `transformVersion()` changes, only their model matrices and visibility are
updated (section 2.4).

Frustum culling is performed in the render queue builder: each proxy's
bounding box is tested against the clip volume of the camera (or of the light,
in shadow passes) with a conservative 8-corner test
(`mrpt::opengl::boxIntersectsClipVolume()`), and invisible proxies are skipped.

### Shared objects and instancing

The same object may be inserted at several places of the scene graph (e.g. a
3D model loaded once and inserted into many `CSetOfObjects` with different
poses). `CompiledScene` compiles such an object once: its GPU proxies are
shared by all its positions, and each position adds to the viewport a
lightweight proxy with its own model matrix, visibility and shadow casting,
whose `geometry()` is the shared proxy.

In each render pass, opaque queue elements with the same shader and geometry
are drawn with one `glDrawArraysInstanced()` call. Their model matrices are
uploaded together into a per-viewport buffer and read by the triangle shaders
as the per-instance attribute `instanceMatrix` (locations 5 to 8,
`INSTANCE_MATRIX_ATTRIB_LOCATION`), which is the identity in regular draws.
Only proxies with `supportsInstancing()` (plain and textured triangles) and
model matrices made of a rotation and a uniform scale are batched: normals are
transformed with the instance matrix itself instead of its inverse transpose.
Transparent objects are always drawn one by one, from back to front.
`ViewportRenderStats::numInstancedDrawCalls` counts the instanced draws, and
the environment variable `MRPT_OPENGL_NO_INSTANCING=1` disables them (e.g. to
compare performance).

## 2.9 Normal mapping and detail maps

Normal mapping adds per-texel surface detail (brick walls, terrain,
metal panels) without extra geometry, by perturbing the surface normal
in the fragment shader using a tangent-space normal map.

### Assigning a normal map

Any object that inherits from `VisualObjectParams_TexturedTriangles`
(CSetOfTexturedTriangles, CMesh, CTexturedPlane, the textured meshes of
CAssimpModel, etc.) can have a normal map:

```cpp
auto mesh = mrpt::viz::CSetOfTexturedTriangles::Create();
mesh->assignImage(diffuseImg);
mesh->assignNormalMap(normalMapImg);
```

`CAssimpModel` loads normal maps automatically from model materials
(`aiTextureType_NORMALS` / `aiTextureType_HEIGHT`), so `.obj`, `.gltf`,
`.fbx` and other formats with embedded or referenced normal maps work
out of the box.

### How it works

**Vertex format**: `TTriangle::Vertex` stores a per-vertex `tangent`
vector alongside the existing `normal` and `uv` fields. Assimp provides
tangents via `aiProcess_CalcTangentSpace`; when tangents are missing
(e.g. procedurally generated geometry), the proxy compilation step
computes them from UV-coordinate deltas as a fallback. It also computes,
per triangle, the handedness w (+1 or -1) of the UV mapping, passed as the
tangent `w` component (see mrpt::opengl::triangleTangent()). It is computed
with the vertex normals, which the shaders use, so the relief is right for
mirrored UV mappings and for triangles whose winding disagrees with their
normals (e.g. a CMesh with a decreasing X or Y range).

**GPU pipeline**: The vertex shader transforms the tangent vector to
world space (attribute location 4) and passes it to the fragment shader,
flipping w if the model matrix is mirrored (negative determinant).
The fragment shader:

1. Re-orthogonalizes T with respect to N via Gram-Schmidt.
2. Computes the bitangent as B = cross(N, T) * w.
3. Builds the TBN matrix = mat3(T, B, N).
4. Samples the normal map (texture unit 2, uniform `normalMapSampler`),
   decodes from [0,1] to [-1,1], and transforms the tangent-space normal
   to world space: `normal = normalize(TBN * tangentNormal)`.
5. Uses this perturbed normal for all lighting calculations (diffuse,
   specular, hemisphere ambient, shadow bias).

**Default texture**: When no normal map is assigned, a 1x1 flat-blue
texture (RGB = 128,128,255) is bound, encoding the identity
tangent-space normal (0,0,1). After the TBN transform this practically
reproduces the original geometric normal, with no branching in the shader.

**sRGB handling**: Normal maps are uploaded with `isColorData = false`
(`GL_RGB8` instead of `GL_SRGB8`) so the GPU does not apply the
sRGB-to-linear decode that would distort the encoded normal directions.

### Texture units

| Unit | Constant | Purpose |
|------|----------|---------|
| 0 | `MATERIAL_DIFFUSE_TEXTURE_UNIT` | Diffuse (color) map |
| 1 | `SHADOW_MAP_TEXTURE_UNIT` | Cascaded shadow depth array |
| 2 | `NORMAL_MAP_TEXTURE_UNIT` | Tangent-space normal map |
| 3 | `SSAO_NOISE_TEXTURE_UNIT` | SSAO random rotation noise (4x4) |
| 4 | `SSAO_TEXTURE_UNIT` | Blurred AO result (read by lit shaders) |
| 5 | `EMISSIVE_MAP_TEXTURE_UNIT` | Emissive map |
| 6 | `POINT_SHADOW_MAP_TEXTURE_UNIT` | Cube shadow maps of point/spot lights |
| 7 | `DETAIL_MAP_TEXTURE_UNIT` | Detail (tiled) color map |
| 8 | `DETAIL_NORMAL_MAP_TEXTURE_UNIT` | Detail (tiled) normal map |
| 9-11 | `IRRADIANCE_TEXTURE_UNIT` | Precomputed indirect light (R, G, B) |
| 12 | `IRRADIANCE_PROBES_TEXTURE_UNIT` | Visibility of its probes |

Every sampler a shader declares is set to a texture unit, even when unused:
samplers of different types (e.g. a shadow sampler and a color one) must not
share a texture unit. Disabled detail map samplers point to unit 0, which
always holds a `sampler2D` texture.

### Performance

One extra texture sample plus one 3x3 matrix-vector multiply per
fragment. Runs on any GPU supporting OpenGL ES 3.0 / OpenGL 3.3.

### Detail maps

Large surfaces with a single texture stretched over them (e.g. terrains
hundreds of meters wide, at 5-20 cm per texel) look blurry up close. As in
game terrain rendering, a small high-resolution **detail map** tiled many
times over the surface adds the missing fine grain, while the main texture
breaks the visible repetition of the tile (new in MRPT 3.8.0, which changes
the ABI of textured objects with respect to 3.7.x):

```cpp
// One detail tile every 2 m over a 200x200 m CMesh terrain, whose texture
// spans the whole mesh:
terrain->assignDetailMap(detailImg, {100.0f, 100.0f});
terrain->assignDetailNormalMap(detailNormalImg);  // optional
// A detail normal map can also be used alone:
other->assignDetailNormalMap(img);
other->setDetailMapUVScale({50.0f, 50.0f});
```

- The detail maps are sampled at the main texture coordinates times
  `uvScale` (repetitions per unit of u and v; `setDetailMapUVScale()`). In
  `CMesh`, u runs along +y and v along +x.
- Color: `color = texture(uv) * vertexColor * 2 * detail(uv * uvScale)`. The
  detail map is uploaded as linear data (no sRGB decoding), so 50% gray is
  practically neutral (exactly 127.5; 128 brightens by 0.4%), and a detail
  map averaging 50% gray keeps the average brightness. Far away, its mipmaps
  average out and the main texture dominates. Alpha is not modified. Since
  the product is in linear space, a detail image adds less visible contrast
  than with gamma-space "detail x2" shaders (e.g. Unity legacy ones).
- Normals: the detail normal map (same convention as normal maps) is combined
  with the main normal map, or the geometric normal if there is none, with
  Reoriented Normal Mapping (RNM, Barre-Brisebois and Hill, 2012):
  `t = n1 + (0,0,1)`, `u = n2 * (-1,-1,1)`, `n = t * dot(t,u) / t.z - u`, with
  `n1` and `n2` the main and detail tangent-space normals.
- The detail texture coordinates are computed per vertex in a `highp`
  varying (`frag_detailUV`), since they reach large values.
- Shaders sample them only if the `detailMapEnabled` /
  `detailNormalMapEnabled` uniforms are set, which happens only when a detail
  texture was uploaded; otherwise nothing is bound to units 7 and 8, their
  samplers point to unit 0 (same `sampler2D` type, always bound, so WebGL
  does not warn about empty units), and objects render exactly as before.
- Images are shallow copies: objects with the same detail image share one GPU
  texture, within one OpenGL context (compiled scene), as other textures.
- `MRPT_VIZ_HAS_DETAIL_MAPS` is defined in `CVisualObject.h` for user code
  that must also build with older versions.

See the \ref opengl_normal_maps example (press "D" to cycle the detail maps
of its terrain).

## 2.10 Screen-Space Ambient Occlusion (SSAO)

SSAO adds contact shadows in crevices, corners, and concavities, giving
geometry a grounded appearance without extra geometry or baked light maps.
It is disabled by default and is applied only to lit triangle shaders.

### Enabling SSAO

SSAO is controlled through `TLightParameters`, which is accessed via
`viewport->lightParameters()` (the values below are the defaults):

```cpp
auto vp = scene.getViewport();
vp->enableSSAO();  // same as: vp->lightParameters().ssao_enabled = true;
auto& lp = vp->lightParameters();
lp.ssao_radius = 0.5f;          // world-space sampling radius
lp.ssao_bias = 0.025f;          // depth bias against self-occlusion
lp.ssao_power = 1.0f;           // exponent of the AO factor: >1 darkens
lp.ssao_ambient_floor = 0.3f;   // ambient kept in fully occluded areas
lp.ssao_kernel_size = 32;       // hemisphere samples (up to 64)
```

### How it works (three-pass algorithm)

**Pass 1: Geometry pre-pass (G-buffer):**
All visible lit triangle objects are re-rendered using the `SSAO_GEOMETRY`
shader into a pair of floating-point textures (MRT):
- Attachment 0 (`GL_RGBA32F`): view-space position (`gPosition`; its alpha
  marks the pixels with geometry).
- Attachment 1 (`GL_RGBA16F`): view-space normal (`gNormal`).

A shared depth renderbuffer is attached so that only the closest surface
at each pixel is written.

**Pass 2: AO compute:**
A full-screen triangle is drawn using the `SSAO_COMPUTE` shader. For each
screen pixel it:
1. Reads the fragment's view-space position and normal from the G-buffer.
2. Builds a TBN matrix from the normal and a random rotation vector sampled
   from a tiling 4x4 noise texture (`SSAO_NOISE_TEXTURE_UNIT = 3`).
3. Takes `ssao_kernel_size` samples of a fixed 64-sample hemisphere kernel
   (generated once per context), transforms each into view space, and
   projects it onto the screen to look up the stored position.
4. A sample is considered occluded when the stored surface is closer to the
   camera than the sample point. A `smoothstep` range check avoids false
   occlusion from distant geometry.
5. The average occlusion is inverted (1 - occlusion) to give an AO factor in
   [0, 1] where 1 = fully lit.

The result is stored in a single-channel `GL_R16F` render target.

**Pass 3: Blur:**
A 5x5 box blur (`SSAO_BLUR` shader) smooths the raw noisy AO result into
the final AO texture. Lit shaders read this texture at
`SSAO_TEXTURE_UNIT = 4`, apply `ssao_power`, remap it to
`[ssao_ambient_floor, 1]` (so fully occluded surfaces facing away from all
lights do not become pitch black), and multiply it into the ambient term:

```glsl
mediump float ao_raw = ssao_enabled
    ? pow(texture(ssaoTexture, gl_FragCoord.xy / vec2(textureSize(ssaoTexture, 0))).r, ssao_power)
    : 1.0;
mediump float ao = mix(ssao_ambient_floor, 1.0, ao_raw);
mediump vec3 totalDiffuse = ao * light_ambient * ambientColor;
```

All four lit shaders (`TRIANGLES_LIGHT`, `TEXTURED_TRIANGLES_LIGHT`,
`TRIANGLES_SHADOW_2ND`, `TEXTURED_TRIANGLES_SHADOW_2ND`) include this AO
sampling.

### Performance notes

SSAO adds three full extra passes per frame:
- G-buffer pass: re-renders all triangle objects (no lighting math).
- Compute pass: one full-screen draw with up to 64 texture lookups per pixel.
- Blur pass: one full-screen 5x5 box-blur draw.

For performance, reduce `ssao_kernel_size` (default 32; values of 8 to 16 are
acceptable for preview quality).

## 2.11 Lights and emission

### Light sources

`TLightParameters::lights` holds up to `MAX_LIGHTS` (8) `TLight` sources of
three types, all used by the four lit shaders:
- **Directional** (`TLight::Directional()`): parallel rays, like the sun. The
  first one is the "primary" directional light, the one casting cascaded
  shadows. By default, `lights` holds one directional light.
- **Point** (`TLight::PointLight()`): emits in all directions from a position.
- **Spot** (`TLight::SpotLight()`): a point light restricted to a cone, with
  smooth edges between `spot_inner_cutoff_deg` and `spot_outer_cutoff_deg`.

Point and spot lights fade with distance *d* as
`1 / (attenuation_constant + attenuation_linear*d + attenuation_quadratic*d^2)`.
If `TLight::range` is set (default 0: unlimited), that is multiplied by the
smooth window `(1 - (d/range)^4)^2`, which reaches exactly zero at `range`.
Lights without shadows go through walls, so a finite range is the cheap way
to keep e.g. a lamp in its room. It also bounds the cost of its shadows.

Both the diffuse and the Blinn-Phong specular terms of each light are weighted
by N·L, so a light at a grazing angle (e.g. a headlight close to the floor)
leaves no bright highlight on a surface it barely lights. The specular
intensity and exponent of each object are `CVisualObject::materialShininess()`
(default 0.2) and `CVisualObject::materialSpecularExponent()` (default 16;
typical values: 8 for rough, 128 for metal).

Surfaces are lit on the side facing the camera: when the geometric normal of a
fragment points away from the camera, the opposite normal is used, so the
bottom of a thin plane (e.g. a roof seen from inside) is lit by the lamps below
it, not by the sun above. This is decided per fragment from the normals, not
from the triangle winding (`gl_FrontFacing`), which is not consistent in all
meshes.

Besides the lights, the ambient term (`TLightParameters::ambient`) uses
hemisphere ambient lighting: the color blends from `ambientGroundColor`
(surfaces facing down) to `ambientSkyColor` (facing up); both default to
white (flat ambient). It is optionally attenuated by SSAO.

### Precomputed indirect light

The ambient light above is the same in the whole scene. For static scenes,
`TLightParameters::irradiance_volume` replaces it with a
mrpt::viz::CIrradianceVolume: a 3D grid of probes with the light arriving from
all directions, computed beforehand by the user (e.g. with a path tracer).

```cpp
auto volume = mrpt::viz::CIrradianceVolume::Create();
volume->setGrid({20, 30, 8} /*probes*/, {-5.0f, -7.5f, 0.1f} /*first one*/, 0.5f /*step*/);
for (...)
{
  auto& probe = volume->probe(ix, iy, iz);
  probe.light = ...;         // First-order spherical harmonics, per channel
  probe.freeDistance = ...;  // To the closest wall along each axis
}
scene->getViewport()->lightParameters().irradiance_volume = volume;
```

- It holds everything except the direct light of `TLightParameters::lights`,
  which is still added by the shaders.
- The free distances of each probe prevent light from going through the walls
  that cross the axes of the probes, if they are thicker than 5% of the grid
  step. Objects that fit between probes do not block light. Places without any
  probe in sight, such as closed cupboards, get the light of all the probes
  around.
- Surfaces also get a reflection of this light, stronger at grazing angles.
- Light is looked up half a grid step in front of each surface. If that point is
  out of the volume (more than half a step beyond the first or last probes, along
  any axis), the usual ambient light applies.
- The volume must not change after being assigned: assign a new one instead.
- `CIrradianceVolume::lightAt()` is the CPU version of the diffuse part, without
  the reflection. Keep it in sync with `irradiance-volume.f.glsl`.

Lit shaders also implement distance fog (`TLightParameters::fog_enabled`,
`fog_color`, and `fog_mode`: linear between `fog_near` and `fog_far`, or
exponential / squared exponential with `fog_density`).

### Lights in the scene graph

The lights above are given in world coordinates. A `mrpt::viz::CLight` object
holds a `TLight` given in its own frame instead, composed with the poses of
its parent containers, so e.g. the headlights inserted into the
`CSetOfObjects` of a vehicle move with it. It is switched on and off with
`setVisibility()`, and it is off while any parent is hidden. It is not drawn:
insert a model with an emissive material next to it to show the lamp.

```cpp
auto vehicle = mrpt::viz::CSetOfObjects::Create();
vehicle->insert(mrpt::viz::CLight::Create(mrpt::viz::TLight::SpotLight(
    {0.5f, 0, 0.4f} /*position*/, {1, 0, -0.2f} /*direction*/)));
scene->insert(vehicle);
```

While compiling the scene, `CompiledScene` collects the visible `CLight`
objects of each viewport in world coordinates (only when the scene changes),
and `CompiledViewport` appends them to the lights of the viewport. If there
are more than `MAX_LIGHTS` in total, it keeps all directional lights, then the
point/spot lights closest to the camera (to the point it looks at, for orbit
cameras), minus their `range`. `MRPT_VIZ_HAS_CLIGHT` is defined in
`TLightParameters.h` for user code that must also build with older versions.

### Emission

`CVisualObject::materialEmissive()` adds a color to an object regardless of
the lights (e.g. a glowing lamp shade):

    color = emissive + materialColor * (ambient + diffuse) + specular

Objects with textured triangles can also have an emissive map
(`assignEmissiveMap(CImage)`), multiplied by the emissive color, so only
parts of the surface glow (e.g. the bulb of a lamp). It is sampled as sRGB
color data from `EMISSIVE_MAP_TEXTURE_UNIT`; without one, a 1x1 white texture
is bound, so the emissive color applies to the whole object.

`CAssimpModel` loads both from the model materials (`AI_MATKEY_COLOR_EMISSIVE`
and `aiTextureType_EMISSIVE`, e.g. glTF `emissiveFactor` and
`emissiveTexture`). Model parts sharing a diffuse texture but with different
material properties (emissive color or map, normal map, specular) go into
separate meshes, since these properties are per mesh.

### Gamma correction

Lighting is computed in linear color space. Color textures are stored as
`GL_SRGB8` / `GL_SRGB8_ALPHA8`, so the GPU decodes them to linear values when
sampling, and `GL_FRAMEBUFFER_SRGB` is enabled while rendering, so it encodes
the output back to sRGB. This is controlled by
`TLightParameters::gamma_correction` (default: `true`). The color attachment
of `CFBORender` is `GL_SRGB8` too, so off-screen images match on-screen ones
(except in its high dynamic range mode, always linear until its last step).
Data textures (normal maps, detail maps) are uploaded as linear data.

## 2.12 Hiding back-facing points

Point clouds of surfaces (e.g. LiDAR maps) look cluttered when a wall is seen
from behind. Any `VisualObjectParams_Points` object (`CPointCloud`,
`CPointCloudColoured`, ...) can hide such points, given one direction vector
per point pointing to the side from which it should be visible:

```cpp
auto pc = mrpt::viz::CPointCloudColoured::Create();
pc->loadFromPointsMap(&myMap);
pc->setPointDirections(myDirections);  // one TPoint3Df per point
pc->setBackFacingMaxAngle(90.0f);      // optional, degrees
pc->enableHideBackFacingPoints(true);
```

- A point is hidden if the angle between its direction and the direction
  from the point towards the camera (constant for orthographic cameras) is
  larger than the max angle. The default, 90 degrees, hides everything seen
  from behind; larger values also keep points seen nearly edge-on, and 180
  hides nothing. Points with a zero direction are always drawn.
- Directions need not be normalized. If their count differs from the number
  of points (e.g. after resizing the cloud), they are ignored and all points
  are drawn.
- Directions, the flag and the tolerance are serialized with the object.
- `mrpt::maps::CPointsMap` sets this up from its own point fields when
  `renderOptions.hide_back_facing` is true (see
  `CPointsMap::getPointDirectionsForRendering()`): surface normals
  `normal_{x,y,z}` if present, otherwise `view_{x,y,z}` (direction towards the
  sensor that observed each point), with a different max angle for each:
  `back_facing_max_angle_normals_deg` (default 90) and
  `back_facing_max_angle_view_deg` (default 120). The latter is wider since a
  view vector is only a rough proxy of the surface side: e.g. distant ground
  points have almost horizontal view vectors.

**How it works.** `PointsProxy` uploads the directions as vertex attribute 2
and switches to the `POINTS_HIDE_BACK_FACING` shader only while hiding is
enabled and the directions are valid. Its vertex shader moves hidden points
out of the clip volume, so they are dropped before rasterization. Every other
point cloud keeps using the plain `POINTS` shader with no extra cost, and the
direction buffer is only allocated on the GPU while the feature is in use.

## 2.13 Line width

`VisualObjectParams_Lines::setLineWidth()` sets the width of lines in pixels.
`glLineWidth()` cannot draw them: widths larger than 1 are not supported in
OpenGL core profile (forward-compatible contexts, e.g. macOS), OpenGL ES or
WebGL. Instead, `LinesProxyBase` picks one of two shaders:

- Effective width of 1 pixel: `GL_LINES` with the `WIREFRAME` shader, as
  always.
- Wider lines: `WIREFRAME_THICK`. One instanced draw of a 4-vertex triangle
  strip per segment (`glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, n)`).
  The two endpoints and colors of each segment are per-instance attributes
  (locations 0-3) read from the same vertex and color buffers as the
  `GL_LINES` path, with a stride of two vertices, so no extra data is stored.
  The vertex shader projects both endpoints, clips the segment against the
  near plane (so endpoints behind the camera do not flip the quad), and
  offsets each corner perpendicular to the segment direction in pixels
  (`viewport_size` uniform). Quads have square caps (extended by half the
  width), which closes the gaps at polyline joints.

Lines take the thick path when their width rounds to 2 pixels or more. Like
`glLineWidth()`, the widths of aliased lines are rounded to whole pixels, so
the default 1.3 of grid planes still draws 1-pixel `GL_LINES`. Anti-aliased
lines (`enableAntiAliasing()`) keep fractional widths: the quad grows by one
pixel on each side and the fragment shader fades the alpha of the edges with
the distance to the segment axis. Such objects are drawn in the transparent
pass, and without writing depth, so their faded edges do not hide what is
drawn after them.

Depth: the quads face the camera, so all across their width they would have
the depth of the segment axis, and the part of a line lying on a surface
(e.g. a path on the ground) that is "below" the surface would be hidden. The
vertex shader draws them nearer to the camera by twice their half width (in
world units at the depth of the segment, as if the line were a tube), which
keeps lines whole on surfaces seen from more than about 27 degrees above
grazing. For perspective and orthographic projections, that is a constant
shift of the clip-space z per draw. Projections with no camera
(`CCamera::setNoProjection()`) get no shift.

Cost: 4 vertex shader runs per segment instead of 2, and the same fragments
as a native wide line. Lines don't take part in shadow or SSAO passes.
Polyline joints are not mitered: square caps overlap, which shows as darker
dots at the joints of translucent or anti-aliased polylines.

# 3. Relevant C++ classes

The main class for building 3D scenes is mrpt::viz::Scene, which allows the
user to create, load, save, and render 3D scenes using predefined 3D entities.

A Scene contains one or more **Viewports** (mrpt::viz::Viewport), each one
associated with a set of visual objects and, optionally, a preferred camera
position. Both orthogonal (2D/3D) and projective camera models can be used for
each viewport independently.

An instance of mrpt::viz::Scene always contains **at least one viewport**
(mrpt::viz::Viewport) named `"main"`, covering the entire window area by default.
If you do not provide a viewport name in API calls, `"main"` will always be
used by default.

Viewports are referenced by their names (case-sensitive strings). Each viewport
contains a different 3D scene (i.e. they render different objects), though a
mechanism exists to share the same 3D scene by a number of viewports so memory
is not wasted replicating the same smart pointers
(see mrpt::viz::Viewport::setCloneView()).

Users will never normally need to invoke rendering manually, but use instead:
- Off-screen rendering: mrpt::opengl::CFBORender
- the 3D standalone viewer: \ref app_SceneViewer3D
- the basic runtime 3D display windows mrpt::gui::CDisplayWindow3D
- the advanced GUI-controls capable display mrpt::gui::CDisplayWindowGUI
- scene views inside Dear ImGui user interfaces: mrpt::imgui::CImGuiSceneView

An object mrpt::viz::Scene can be saved to a `.3Dscene` file using
mrpt::viz::Scene::saveToFile(), for posterior visualization from
the standalone application \ref app_SceneViewer3D.

# 4. Creating, populating and updating a Scene

The 3D scene of a mrpt::gui::CDisplayWindow3D is rendered in a separate (GUI)
thread, so special care must be taken when updating it. Updating here means
either (i) inserting/removing new primitives to the Scene object associated
with the window, or (ii) modifying the pose, color, contents, etc. of any of
the primitives previously inserted into such Scene object.

The common properties of each object, set through the mrpt::viz::CVisualObject
API (pose, color, name, visibility, etc.), are protected by its own mutex, so
changing them is safe from any thread. Class-specific properties (e.g.
mrpt::viz::CSphere::setRadius()) are not necessarily protected: unless their
API states otherwise, change them while holding the window lock below. If
several windows share a scene or objects, their locks are different: all the
code that uses those objects must coordinate (for example, by acquiring the
locks of all the windows involved, always in the same order). The
structure of the scene graph (case (i)) must not change while it is being
rendered, so the window provides a lock, held while rendering, which must be
used as follows:

```cpp
mrpt::gui::CDisplayWindow3D win("My window", 1024, 800);

// Lock the scene (enter the critical section):
mrpt::viz::Scene::Ptr& ptrScene = win.get3DSceneAndLock();

// Modify the scene or its objects:
ptrScene->insert(mrpt::viz::CBox::Create());

// Unlock it (exit the critical section):
win.unlockAccess3DScene();

// Redraw the window:
win.forceRepaint();
```

`mrpt::gui::CDisplayWindow3DLocker` does the same in a RAII way, which is
safer against exceptions:

```cpp
{
  mrpt::viz::Scene::Ptr scene;
  mrpt::gui::CDisplayWindow3DLocker locker(win, scene);
  scene->insert(mrpt::viz::CBox::Create());
}  // unlocked here, also if an exception is thrown
```

An alternative way of updating the scene is by creating,
before locking the 3D window, a new object of class Scene, then locking
the window only for replacing the smart pointer (`ptrScene = otherScene;`
with get3DSceneAndLock(), or `*scene = *otherScene;` with the locker, which
holds a copy of the pointer). This may be advantageous
if generating the 3D scene takes a long time, since while the window is locked
it will not be responsive to the user input or window redraw.


# 5. Existing visualization primitives

For a list of existing visualization primitive classes, browse the namespace mrpt::viz,
or inspect the example: \ref opengl_objects_demo

![MRPT opengl primitives](opengl_objects_demo_screenshot.webp)

# 6. Text messages

GUI windows offer the possibility of displaying any number of text labels on
top of the rendered scene. Refer to:

- \ref gui_display3D_example
- API: mrpt::gui::CDisplayWindow3D::addTextMessage(), or
  mrpt::viz::Viewport::addTextMessage() for each viewport
  (see mrpt::viz::CTextMessageCapable).

# 7. Advanced UI controls

For more advanced UI controls, including subwindows that can be dragged,
minimized and restored, etc. see:
- mrpt::gui::CDisplayWindowGUI and \ref gui_nanogui_demo
- mrpt::imgui::CImGuiSceneView and \ref imgui_mrpt_example

# 8. What's new in MRPT 3

## 8.1 Architecture changes

- **Two-module split**: The scene graph (`mrpt_viz`) is now fully decoupled
  from the OpenGL renderer (`mrpt_opengl`). Scenes can be built and serialized
  on systems with no GPU.
- **Proxy pattern**: Each visual object is compiled into one or more
  `RenderableProxy` objects that own all GPU resources. Incremental updates
  only re-upload data for changed objects, and only update the model matrix of
  objects whose pose changed.
- **Shared objects and instancing**: an object inserted at several places of
  the scene graph is uploaded to the GPU once, and its copies are drawn with
  instanced draw calls.
- **OpenGL ES 3.0 / WebGL2 compatible shaders** (GLSL ES 3.00), including the
  lines wider than 1 pixel (`WIREFRAME_THICK`).
- **Shadow mapping**: cascaded shadow maps for the primary directional light
  (MRPT 2.x had a single shadow map), and cube shadow maps for point and spot
  lights.

## 8.2 Rendering quality improvements

- **Blinn-Phong specular lighting**: the lit shaders use the half-vector
  (Blinn-Phong) instead of `reflect()` (Phong), with a per-object specular
  exponent, `CVisualObject::materialSpecularExponent()` (section 2.11).
- **Gamma-correct rendering**: lighting in linear space, with sRGB textures
  and framebuffers (section 2.11).
- **Normal mapping**: tangent-space normal maps on any textured object, also
  loaded by CAssimpModel from model materials (section 2.9).
- **Multiple lights**: up to 8 directional, point and spot lights, with
  distance attenuation and an optional `range` where they fade to zero, and
  lights attached to objects of the scene graph (`CLight`). Any of them can
  cast shadows. See sections 2.7 and 2.11.
- **Hemisphere ambient lighting and distance fog** (section 2.11).
- **Screen-space ambient occlusion** (SSAO, section 2.10).
- **Emission**: per-object emissive color and emissive maps (also loaded by
  CAssimpModel). See section 2.11.
- **Detail maps** (MRPT 3.8.0): small color and normal textures tiled over
  large textured surfaces (e.g. terrains), for fine grain up close. See
  section 2.9.
- **Hiding back-facing points**: point clouds with per-point normals or view
  directions can skip points seen from behind, on the GPU. See section 2.12.

# 9. Possible future improvements

- **Specular/gloss maps**: per-texel variation of the specular intensity and
  exponent (e.g. wet vs dry areas, metallic parts of a robot), with a 1x1
  default texture matching the per-object material values when none is
  assigned. It would need a new texture unit.
- **Sharing cube shadow maps between viewports**: the cube shadow maps of
  point and spot lights do not depend on the camera, so viewports rendering
  the same scene could share them instead of rendering their own.
