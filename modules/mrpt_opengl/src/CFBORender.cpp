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

#include <mrpt/core/bits_math.h>
#include <mrpt/core/get_env.h>
#include <mrpt/img/camera_geometry.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/opengl/DefaultShaders.h>
#include <mrpt/opengl/OpenGLDepth2LinearLUTs.h>
#include <mrpt/opengl/config.h>
#include <mrpt/opengl/opengl_api.h>

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>

#define FBO_USE_LUT
// #define FBO_PROFILER

#ifdef FBO_PROFILER
#include <mrpt/system/CTimeLogger.h>
#endif

#if MRPT_HAS_EGL
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif

#define HAVE_FBO (MRPT_HAS_OPENGL && MRPT_HAS_EGL)

using namespace std;
using namespace mrpt;
using namespace mrpt::opengl;
using mrpt::img::CImage;

namespace
{
const thread_local bool MRPT_FBORENDER_SHOW_DEVICES =
    mrpt::get_env<bool>("MRPT_FBORENDER_SHOW_DEVICES");

const thread_local bool MRPT_FBORENDER_USE_LUT =
    mrpt::get_env<bool>("MRPT_FBORENDER_USE_LUT", true);

#if HAVE_FBO
/** Creates an RGB texture and attaches it as the color buffer of the currently
 * bound framebuffer. By default it is GL_SRGB8, so GL_FRAMEBUFFER_SRGB can
 * encode linear to sRGB on write. Floating point textures hold linear values
 * instead, not clipped at 1. */
unsigned int createColorTextureForFBO(
    unsigned int width, unsigned int height, bool floatingPoint = false)
{
  unsigned int tex = 0;
  glGenTextures(1, &tex);
  CHECK_OPENGL_ERROR();

  glBindTexture(GL_TEXTURE_2D, tex);
  CHECK_OPENGL_ERROR();

  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  CHECK_OPENGL_ERROR_IN_DEBUG();

  if (floatingPoint)
  {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, width, height, 0, GL_RGBA, GL_HALF_FLOAT, nullptr);
  }
  else
  {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
  }
  CHECK_OPENGL_ERROR_IN_DEBUG();

  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
  CHECK_OPENGL_ERROR();

  if (floatingPoint && glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
  {
    glDeleteTextures(1, &tex);
    THROW_EXCEPTION("This OpenGL context cannot render to floating point images (GL_RGBA16F)");
  }

  return tex;
}

/** Restores the framebuffer bindings upon destruction, also if there is an
 * exception. */
class FrameBufferBindingGuard
{
 public:
  FrameBufferBindingGuard() = default;
  ~FrameBufferBindingGuard() { FrameBuffer::Bind(m_old); }
  FrameBufferBindingGuard(const FrameBufferBindingGuard&) = delete;
  FrameBufferBindingGuard& operator=(const FrameBufferBindingGuard&) = delete;
  FrameBufferBindingGuard(FrameBufferBindingGuard&&) = delete;
  FrameBufferBindingGuard& operator=(FrameBufferBindingGuard&&) = delete;

 private:
  const FrameBufferBinding m_old = FrameBuffer::CurrentBinding();
};

/** Makes glReadPixels() write tightly packed images, whatever the settings of
 * the user of this OpenGL context, which are restored upon destruction. */
class TightPixelPackGuard
{
 public:
  TightPixelPackGuard()
  {
    for (auto& [name, tight, old] : m_settings)
    {
      glGetIntegerv(name, &old);
      glPixelStorei(name, tight);
    }
  }
  ~TightPixelPackGuard()
  {
    for (const auto& [name, tight, old] : m_settings)
    {
      glPixelStorei(name, old);
    }
  }
  TightPixelPackGuard(const TightPixelPackGuard&) = delete;
  TightPixelPackGuard& operator=(const TightPixelPackGuard&) = delete;
  TightPixelPackGuard(TightPixelPackGuard&&) = delete;
  TightPixelPackGuard& operator=(TightPixelPackGuard&&) = delete;

 private:
  struct Setting
  {
    GLenum name;
    GLint tight;
    GLint old;
  };
  std::array<Setting, 5> m_settings = {
      {{GL_PACK_SWAP_BYTES, 0, 0},
       {GL_PACK_ALIGNMENT, 1, 4},
       {GL_PACK_ROW_LENGTH, 0, 0},
       {GL_PACK_SKIP_ROWS, 0, 0},
       {GL_PACK_SKIP_PIXELS, 0, 0}}
  };
};

/** (Re)creates a framebuffer and its color texture. If it fails, `tex` is 0.
 * The current framebuffer binding is kept. */
void recreateFrameBuffer(
    FrameBuffer& fb, unsigned int& tex, unsigned int width, unsigned int height, bool floatingPoint)
{
  const FrameBufferBindingGuard bindingGuard;
  if (tex != 0)
  {
    glDeleteTextures(1, &tex);
    tex = 0;
  }
  fb.destroy();
  fb.create(width, height);
  fb.bind();
  tex = createColorTextureForFBO(width, height, floatingPoint);
}

/** Creates a framebuffer with a floating point color texture, if it does not
 * exist yet with this size. */
void ensureFloatFrameBuffer(
    FrameBuffer& fb, unsigned int& tex, unsigned int width, unsigned int height)
{
  if (tex == 0 || fb.width() != width || fb.height() != height)
  {
    recreateFrameBuffer(fb, tex, width, height, true);
  }
}

/** Sets the OpenGL state to draw one triangle that covers a whole image, and
 * restores it upon destruction. */
class FullScreenPass
{
 public:
  FullScreenPass(unsigned int width, unsigned int height)
  {
    glGetIntegerv(GL_VIEWPORT, m_oldViewport.data());
    glGetIntegerv(GL_CURRENT_PROGRAM, &m_oldProgram);
    m_oldBlend = glIsEnabled(GL_BLEND);
    glViewport(0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height));
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
  }
  ~FullScreenPass()
  {
    // The former program may be gone, if it belonged to an already deleted scene:
    const auto oldProgram = static_cast<GLuint>(m_oldProgram);
    glUseProgram(glIsProgram(oldProgram) == GL_TRUE ? oldProgram : 0);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_DEPTH_TEST);
    if (m_oldBlend == GL_TRUE)
    {
      glEnable(GL_BLEND);
    }
    glViewport(m_oldViewport[0], m_oldViewport[1], m_oldViewport[2], m_oldViewport[3]);
  }
  FullScreenPass(const FullScreenPass&) = delete;
  FullScreenPass& operator=(const FullScreenPass&) = delete;
  FullScreenPass(FullScreenPass&&) = delete;
  FullScreenPass& operator=(FullScreenPass&&) = delete;

  void draw(unsigned int emptyVAO) const
  {
    glBindVertexArray(emptyVAO);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    CHECK_OPENGL_ERROR_IN_DEBUG();
  }

 private:
  std::array<GLint, 4> m_oldViewport = {0, 0, 0, 0};
  GLint m_oldProgram = 0;
  GLboolean m_oldBlend = GL_FALSE;
};

/** Binds a texture to a unit, and a sampler of the current program to it. */
void bindSampler(const Program& prog, const char* sampler, int unit, unsigned int texture)
{
  glActiveTexture(GL_TEXTURE0 + unit);
  glBindTexture(GL_TEXTURE_2D, texture);
  glUniform1i(prog.uniformId(sampler), unit);
}

/** Size, in both axes, of the pixel blocks averaged in the reduced image. The
 * same value is in the shader. */
constexpr unsigned int REDUCED_IMAGE_FACTOR = 4;

/** Size of the reduced image, without the padding of its texture. */
unsigned int reducedSize(unsigned int size)
{
  return (size + REDUCED_IMAGE_FACTOR - 1) / REDUCED_IMAGE_FACTOR;
}
#endif
}  // namespace

CFBORender::CFBORender(const Parameters& p) : m_params(p), m_samples(std::max(1U, p.samples))
{
#if HAVE_FBO

  MRPT_START

  if (p.create_EGL_context)
  {
    // clang-format off
    std::vector<EGLint> configAttribs = {
        EGL_SURFACE_TYPE,    EGL_PBUFFER_BIT,
        EGL_BLUE_SIZE,       p.blueSize,
        EGL_GREEN_SIZE,      p.greenSize,
        EGL_RED_SIZE,        p.redSize,
        EGL_DEPTH_SIZE,      p.depthSize
    };
    // clang-format on

    if (p.conformantOpenGLES2)
    {
      configAttribs.push_back(EGL_CONFORMANT);
      configAttribs.push_back(EGL_OPENGL_ES2_BIT);
    }
    if (p.renderableOpenGLES2)
    {
      configAttribs.push_back(EGL_RENDERABLE_TYPE);
      configAttribs.push_back(EGL_OPENGL_ES2_BIT);
    }
    configAttribs.push_back(EGL_NONE);

    constexpr int pbufferWidth = 9;
    constexpr int pbufferHeight = 9;

    static const EGLint pbufferAttribs[] = {
        EGL_WIDTH, pbufferWidth, EGL_HEIGHT, pbufferHeight, EGL_NONE,
    };

    static const int MAX_DEVICES = 32;
    EGLDeviceEXT eglDevs[MAX_DEVICES];
    EGLint numDevices = 0;

    auto eglQueryDevicesEXT = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(  // NOLINT
        eglGetProcAddress("eglQueryDevicesEXT"));
    ASSERT_(eglQueryDevicesEXT);

    eglQueryDevicesEXT(MAX_DEVICES, eglDevs, &numDevices);

    if (MRPT_FBORENDER_SHOW_DEVICES)
    {
      printf("[mrpt EGL] Detected %d devices\n", numDevices);

      auto eglQueryDeviceStringEXT = reinterpret_cast<PFNEGLQUERYDEVICESTRINGEXTPROC>(  // NOLINT
          eglGetProcAddress("eglQueryDeviceStringEXT"));
      ASSERT_(eglQueryDeviceStringEXT);

      for (int i = 0; i < numDevices; i++)
      {
        const char* devExts = eglQueryDeviceStringEXT(eglDevs[i], EGL_EXTENSIONS);
        printf(
            "[mrpt EGL] Device #%i. Extensions: %s\n", i, devExts != nullptr ? devExts : "(None)");
      }
    }

    ASSERT_GE_(p.deviceIndexToUse, 0);
    ASSERT_LT_(p.deviceIndexToUse, numDevices);

    auto eglGetPlatformDisplayEXT = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(  // NOLINT
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    ASSERT_(eglGetPlatformDisplayEXT);

    m_eglDpy = eglGetPlatformDisplayEXT(EGL_PLATFORM_DEVICE_EXT, eglDevs[p.deviceIndexToUse], 0);

    // 1. Initialize EGL
    if (m_eglDpy == EGL_NO_DISPLAY)
    {
      THROW_EXCEPTION("Failed to get EGL display");
    }

    EGLint major = 0;
    EGLint minor = 0;

    if (eglInitialize(m_eglDpy, &major, &minor) == EGL_FALSE)
    {
      THROW_EXCEPTION_FMT("Failed to initialize EGL display: %x\n", eglGetError());
    }

    // 2. Select an appropriate configuration
    EGLint numConfigs = 0;

    eglChooseConfig(m_eglDpy, configAttribs.data(), &m_eglCfg, 1, &numConfigs);
    if (numConfigs != 1)
    {
      THROW_EXCEPTION_FMT("Failed to choose exactly 1 config, chose %d\n", numConfigs);
    }

    // 3. Create a surface
    m_eglSurf = eglCreatePbufferSurface(m_eglDpy, m_eglCfg, pbufferAttribs);

    // 4. Bind the API
    if (0 == eglBindAPI(p.bindOpenGLES_API ? EGL_OPENGL_ES_API : EGL_OPENGL_API))
    {
      THROW_EXCEPTION("no opengl api in egl");
    }

    // 5. Create a context and make it current
    // clang-format off
    std::vector<EGLint> ctxAttribs = {
        EGL_CONTEXT_OPENGL_PROFILE_MASK, EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT,
        EGL_CONTEXT_OPENGL_DEBUG, p.contextDebug ? EGL_TRUE : EGL_FALSE
    };
    // clang-format on

    if (p.contextMajorVersion != 0 && p.contextMinorVersion != 0)
    {
      ctxAttribs.push_back(EGL_CONTEXT_MAJOR_VERSION);
      ctxAttribs.push_back(p.contextMajorVersion);
      ctxAttribs.push_back(EGL_CONTEXT_MINOR_VERSION);
      ctxAttribs.push_back(p.contextMinorVersion);
    }
    ctxAttribs.push_back(EGL_NONE);

    m_eglContext = eglCreateContext(m_eglDpy, m_eglCfg, EGL_NO_CONTEXT, ctxAttribs.data());

    ASSERT_(m_eglContext != EGL_NO_CONTEXT);

    if (eglMakeCurrent(m_eglDpy, m_eglSurf, m_eglSurf, m_eglContext) == EGL_FALSE)
    {
      EGLint err = eglGetError();
      THROW_EXCEPTION_FMT("eglMakeCurrent failed: 0x%X", err);
    }

    // With some drivers, the first commands of a context may be lost if it is created in a
    // new thread. Wait until the context works, so none of them belongs to an image:
    glFinish();
  }

  // -------------------------------
  // Create frame buffer object:
  // -------------------------------
  m_fb.create(p.width, p.height);
  const auto oldFB = m_fb.bind();

  // -------------------------------
  // Create texture:
  // -------------------------------
  m_texRGB = createColorTextureForFBO(m_fb.width(), m_fb.height());

  if (m_samples > 1)
  {
    // Both color and depth must support the number of samples:
    for (const GLenum limit : {GL_MAX_SAMPLES, GL_MAX_COLOR_TEXTURE_SAMPLES})
    {
      GLint maxSamples = 1;
      glGetIntegerv(limit, &maxSamples);
      m_samples = std::min(m_samples, static_cast<unsigned int>(std::max(1, maxSamples)));
    }
    clearOpenGLErrors();  // If multisampled textures are not supported
  }

  // Unbind
  FrameBuffer::Bind(oldFB);

  MRPT_END
#else
  THROW_EXCEPTION("This class requires MRPT built with: OpenCV, OpenGL, and EGL.");
#endif
}

CFBORender::~CFBORender()
{
#if HAVE_FBO
  // Release the objects in the context that owns them, then go back to the current one:
  const EGLDisplay oldDisplay = eglGetCurrentDisplay();
  const EGLSurface oldDraw = eglGetCurrentSurface(EGL_DRAW);
  const EGLSurface oldRead = eglGetCurrentSurface(EGL_READ);
  const EGLContext oldContext = eglGetCurrentContext();
  const bool ownsContext = m_eglContext != EGL_NO_CONTEXT;
  const bool switchContext = ownsContext && oldContext != m_eglContext;
  if (switchContext && eglMakeCurrent(m_eglDpy, m_eglSurf, m_eglSurf, m_eglContext) == EGL_FALSE)
  {
    // It may be in use in another thread. Do not touch the objects of other EGL contexts:
    eglMakeCurrent(m_eglDpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
  }

  // Clear compiled scene first (releases GPU resources)
  m_compiledScene.reset();

  // Delete the current textures and framebuffer objects
  for (unsigned int tex :
       {m_texRGB, m_texScene, m_texLUT, m_texReduced, m_texMeasure, m_texLinear, m_texMultisample})
  {
    if (tex != 0)
    {
      glDeleteTextures(1, &tex);
    }
  }
  if (m_postVAO != 0)
  {
    glDeleteVertexArrays(1, &m_postVAO);
  }
  m_postProgram.reset();
  m_reduceProgram.reset();
  m_resolveProgram.reset();
  m_fbMultisample.destroy();
  m_fbScene.destroy();
  m_fbReduced.destroy();
  m_fbMeasure.destroy();
  m_fbLinear.destroy();
  m_fb.destroy();

  if (ownsContext)
  {
    if (switchContext && oldContext != EGL_NO_CONTEXT)
    {
      eglMakeCurrent(oldDisplay, oldDraw, oldRead, oldContext);
    }
    else
    {
      eglMakeCurrent(m_eglDpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    }
    // Do not terminate the display: other renderers share it.
    eglDestroySurface(m_eglDpy, m_eglSurf);
    eglDestroyContext(m_eglDpy, m_eglContext);
  }
#endif
}

void CFBORender::ensureCompiledScene(const mrpt::viz::Scene& scene)
{
  // Check if we need to create or recreate the compiled scene. The Scene may
  // be stack-allocated (no shared_from_this()), so a new one may reuse the
  // address of a previous one: isCompiledFrom() also checks its viewports.
  if (!m_compiledScene || !m_compiledScene->isCompiledFrom(scene))
  {
    // Different scene or first time - create new compiled scene
    m_compiledScene = std::make_unique<CompiledScene>();
    m_compiledScene->setAutoUpdate(false);  // We manage updates explicitly
    m_compiledScene->compile(scene);
  }
  else
  {
    // Same scene - just update if needed
    m_compiledScene->updateIfNeeded();
  }
}

void CFBORender::internal_render_RGBD(
    [[maybe_unused]] const mrpt::viz::Scene& scene,
    [[maybe_unused]] const mrpt::optional_ref<mrpt::img::CImage>& optoutRGB,
    [[maybe_unused]] const mrpt::optional_ref<mrpt::math::CMatrixFloat>& optoutDepth,
    [[maybe_unused]] const mrpt::optional_ref<std::vector<float>>& optoutLinearRGB)
{
#if HAVE_FBO

  MRPT_START

  ASSERT_(optoutRGB.has_value() || optoutDepth.has_value() || optoutLinearRGB.has_value());

#ifdef FBO_PROFILER
  thread_local mrpt::system::CTimeLogger profiler(true, "FBO_RENDERER");

  using namespace std::string_literals;
  const std::string sSec = mrpt::format("%ux%u_", m_fb.width(), m_fb.height());

  auto tleR = mrpt::system::CTimeLoggerEntry(profiler, sSec + ".prepAndRender"s);
#endif

  // If we own an EGL context, make it current.
  // Otherwise, assume the caller (e.g. a GUI thread) already has a valid GL context.
  if (m_eglContext != EGL_NO_CONTEXT)
  {
    if (eglGetCurrentContext() != m_eglContext)
    {
      if (eglMakeCurrent(m_eglDpy, m_eglSurf, m_eglSurf, m_eglContext) == EGL_FALSE)
      {
        EGLint err = eglGetError();
        THROW_EXCEPTION_FMT("eglMakeCurrent failed: 0x%X", err);
      }
    }
  }

  // Clear any stale errors after context switch
  clearOpenGLErrors();

  // The context may belong to the user:
  const FrameBufferBindingGuard bindingGuard;
  const TightPixelPackGuard pixelPackGuard;

  // Ensure compiled scene is ready
  ensureCompiledScene(scene);

  ASSERTMSG_(
      !m_distortedCamera || !optoutDepth.has_value(),
      "Lens distortion is only supported by render_RGB(), not by render_RGBD() or "
      "render_depth()");

  // With lens distortion, noise or HDR, the scene is rendered into m_fbScene,
  // then post-processed into m_fb (or m_fbLinear):
  const bool postProcess =
      optoutLinearRGB.has_value() || (optoutRGB.has_value() && needsPostProcessing());
  if (postProcess)
  {
    preparePostProcessing(m_hdr.enabled || optoutLinearRGB.has_value());
  }
  FrameBuffer& sceneFB = postProcess ? m_fbScene : m_fb;

  // Camera: the override, if set. With lens distortion, only its pose is
  // kept, with the intrinsics of the enlarged ideal camera:
  if (auto mainVp = m_compiledScene->getViewport("main"); mainVp)
  {
    if (m_distortedCamera)
    {
      mrpt::viz::CCamera cam = m_cameraOverride;
      if (!m_useCameraOverride)
      {
        if (const auto vizVp = scene.getViewport("main"); vizVp)
        {
          cam = vizVp->resolveActiveCamera();
        }
      }
      cam.setProjectiveFromPinhole(m_idealCamera);
      mainVp->updateCamera(cam);
      m_viewportCameraReplaced = true;
    }
    else if (m_useCameraOverride)
    {
      mainVp->updateCamera(m_cameraOverride);
    }
    else if (m_viewportCameraReplaced)
    {
      // Lens distortion was cleared: restore the scene camera.
      if (const auto vizVp = scene.getViewport("main"); vizVp)
      {
        mainVp->updateCamera(vizVp->resolveActiveCamera());
      }
      m_viewportCameraReplaced = false;
    }
  }

  // With antialiasing, the scene is first rendered into m_fbMultisample:
  const bool multisample = m_samples > 1 && (optoutRGB.has_value() || optoutLinearRGB.has_value());
  if (multisample)
  {
    prepareMultisample(sceneFB.width(), sceneFB.height(), postProcess && m_texSceneIsFloat);
  }

  // Bind the framebuffer
  (multisample ? m_fbMultisample : sceneFB).bind();

  glBindTexture(GL_TEXTURE_2D, postProcess ? m_texScene : m_texRGB);
  CHECK_OPENGL_ERROR_IN_DEBUG();

  glEnable(GL_DEPTH_TEST);
  CHECK_OPENGL_ERROR_IN_DEBUG();

  // Enable y-flip projection to avoid having to flip the final images:
  for (const auto& [_, viewport] : m_compiledScene->getViewports())
  {
    viewport->flipVerticalProjection(true);
    viewport->linearColorTarget(postProcess && m_texSceneIsFloat);
  }

  // ---------------------------
  // Render using CompiledScene
  // ---------------------------
  m_compiledScene->render(
      static_cast<int>(sceneFB.width()), static_cast<int>(sceneFB.height()),
      0,  // offsetX
      0   // offsetY
  );

  for (const auto& [_, viewport] : m_compiledScene->getViewports())
  {
    viewport->flipVerticalProjection(false);
    viewport->linearColorTarget(false);
  }

  if (multisample)
  {
    averageSamples(sceneFB);
  }

#ifdef FBO_PROFILER
  tleR.stop();
#endif

  // ---------------------------
  // Depth output
  // ---------------------------
  if (optoutDepth.has_value())
  {
    auto& outDepth = optoutDepth.value().get();

#ifdef FBO_PROFILER
    auto tle1 = mrpt::system::CTimeLoggerEntry(profiler, sSec + ".glReadPixels_float"s);
#endif

    outDepth.resize(sceneFB.height(), sceneFB.width());

    glReadPixels(
        0, 0, sceneFB.width(), sceneFB.height(), GL_DEPTH_COMPONENT, GL_FLOAT, outDepth.data());
    CHECK_OPENGL_ERROR();

    // No manual flip needed: flipVerticalProjection(true) already handles
    // the vertical orientation (same as for RGB).

#ifdef FBO_PROFILER
    tle1.stop();
#endif

    // Convert to linear depth if requested
    if (!m_params.raw_depth)
    {
      // Get clip planes from the compiled viewport's render matrices
      auto mainVp = m_compiledScene->getViewport("main");
      float zn = 0.01f;
      float zf = 1000.0f;
      bool isProjective = true;

      if (mainVp)
      {
        const auto& mats = mainVp->getRenderMatrices();
        zn = mats.getLastClipZNear();
        zf = mats.getLastClipZFar();
        isProjective = mats.is_projective;
      }

      convertDepthToLinear(outDepth, zn, zf, isProjective);
    }
  }

  // ---------------------------
  // RGB output
  // ---------------------------
  if (optoutRGB.has_value())
  {
    auto& outRGB = optoutRGB.value().get();
    AppliedExposure exposure = m_exposure;

    if (postProcess)
    {
#ifdef FBO_PROFILER
      auto tlePost = mrpt::system::CTimeLoggerEntry(profiler, sSec + ".postProcess"s);
#endif
      m_fb.bind();
      renderPostProcessing(false, exposure);
    }

    // Resize the outRGB if necessary
    if (outRGB.isEmpty() || outRGB.getWidth() != static_cast<size_t>(m_fb.width()) ||
        outRGB.getHeight() != static_cast<size_t>(m_fb.height()) || outRGB.channels() != 3 ||
        outRGB.getPixelDepth() != mrpt::img::PixelDepth::D8U)
    {
      outRGB.resize(m_fb.width(), m_fb.height(), mrpt::img::CH_RGB);
    }

    ASSERT_(!outRGB.isEmpty());
    ASSERT_EQUAL_(outRGB.getWidth(), static_cast<size_t>(m_fb.width()));
    ASSERT_EQUAL_(outRGB.getHeight(), static_cast<size_t>(m_fb.height()));
    ASSERT_EQUAL_(outRGB.channels(), 3);
    ASSERT_(outRGB.getPixelDepth() == mrpt::img::PixelDepth::D8U);

#ifdef FBO_PROFILER
    auto tle1 = mrpt::system::CTimeLoggerEntry(profiler, sSec + ".glReadPixels_rgb"s);
#endif

    glReadPixels(
        0, 0, m_fb.width(), m_fb.height(), GL_RGB, GL_UNSIGNED_BYTE, outRGB.ptrLine<uint8_t>(0));
    CHECK_OPENGL_ERROR();

    // Only now, so failed images do not count:
    m_exposure = exposure;

#ifdef FBO_PROFILER
    tle1.stop();
#endif
    // No manual flip needed: flipVerticalProjection(true) already handles it.
  }

  // ---------------------------
  // Linear light output
  // ---------------------------
  if (optoutLinearRGB.has_value())
  {
    ensureFloatFrameBuffer(m_fbLinear, m_texLinear, m_fb.width(), m_fb.height());
    m_fbLinear.bind();
    AppliedExposure unused;
    renderPostProcessing(true, unused);

    // RGBA is the only format that OpenGL ES ensures for these images:
    const size_t nPixels = static_cast<size_t>(m_fb.width()) * m_fb.height();
    std::vector<float> rgba(4 * nPixels);
    glReadPixels(0, 0, m_fb.width(), m_fb.height(), GL_RGBA, GL_FLOAT, rgba.data());
    CHECK_OPENGL_ERROR();

    auto& out = optoutLinearRGB.value().get();
    out.resize(3 * nPixels);
    for (size_t i = 0; i < nPixels; i++)
    {
      for (size_t ch = 0; ch < 3; ch++)
      {
        out[3 * i + ch] = rgba[4 * i + ch];
      }
    }
  }

  MRPT_END
#endif
}

void CFBORender::convertDepthToLinear(
    mrpt::math::CMatrixFloat& depth, float zn, float zf, bool isProjective) const
{
  if (!isProjective)
  {
    // Orthographic projection: window depth is linear in the eye distance.
    for (auto& d : depth)
    {
      d = (d == 1.0f) ? 0.0f /* no "echo return" */ : zn + d * (zf - zn);
    }
    return;
  }

  using depth_lut_t = OpenGLDepth2LinearLUTs<18>;

  const depth_lut_t::lut_t* lut = nullptr;

#if !defined(FBO_USE_LUT)
  const bool do_use_lut = false;
#else
  bool do_use_lut = MRPT_FBORENDER_USE_LUT;
  // Don't use LUT for really small image areas
  if (m_fb.height() * m_fb.width() < 10000)
  {
    do_use_lut = false;
  }
#endif

  if (do_use_lut)
  {
#ifdef FBO_PROFILER
    auto tle_lut = mrpt::system::CTimeLoggerEntry(profiler, sSec + ".get_lut"s);
#endif
    lut = &depth_lut_t::Instance().lut_from_zn_zf(zn, zf);
  }

#ifdef FBO_PROFILER
  auto tle2 = mrpt::system::CTimeLoggerEntry(profiler, sSec + ".linear"s);
#endif

  if (!do_use_lut)
  {
    // Depth buffer -> linear depth (no LUT)
    const auto linearDepth = [zn, zf](float depthSample) -> float
    {
      depthSample = 2.0f * depthSample - 1.0f;
      float zLinear = 2.0f * zn * zf / (zf + zn - depthSample * (zf - zn));
      return zLinear;
    };

    for (auto& d : depth)
    {
      if (d == 1.0f)
      {
        d = 0.0f;  // No "echo return" - max depth
      }
      else
      {
        d = linearDepth(d);
      }
    }
  }
  else
  {
    // Map d in [0,1] ==> real depth values using LUT
    for (auto& d : depth)
    {
      d = (*lut)[static_cast<size_t>((d + 1.0f) * (depth_lut_t::NUM_ENTRIES - 1) / 2)];
    }
  }
}

void CFBORender::render_RGB(const mrpt::viz::Scene& scene, CImage& outRGB)
{
  internal_render_RGBD(scene, outRGB, std::nullopt);
}

void CFBORender::render_RGB_linear(const mrpt::viz::Scene& scene, std::vector<float>& outRGB)
{
  internal_render_RGBD(scene, std::nullopt, std::nullopt, outRGB);
}

void CFBORender::render_RGBD(
    const mrpt::viz::Scene& scene, mrpt::img::CImage& outRGB, mrpt::math::CMatrixFloat& outDepth)
{
  if (m_samples > 1)
  {
    // The depth of multisampled images is not that at the center of pixels:
    render_depth(scene, outDepth);
    render_RGB(scene, outRGB);
    return;
  }
  internal_render_RGBD(scene, outRGB, outDepth);
}

void CFBORender::render_depth(const mrpt::viz::Scene& scene, mrpt::math::CMatrixFloat& outDepth)
{
  internal_render_RGBD(scene, std::nullopt, outDepth);
}

void CFBORender::setLensDistortion(const mrpt::img::TCamera& distortedCamera)
{
  MRPT_START

  const auto& cam = distortedCamera;
  if (cam.distortion == mrpt::img::DistortionModel::none)
  {
    clearLensDistortion();
    return;
  }

  ASSERT_EQUAL_(cam.ncols, m_params.width);
  ASSERT_EQUAL_(cam.nrows, m_params.height);

  const int W = static_cast<int>(cam.ncols);
  const int H = static_cast<int>(cam.nrows);

  const char* tooStrongMsg =
      "Lens distortion too strong: the undistorted field of view would be more than 3 times the "
      "image size";

  // Where each output (distorted) pixel lands in an ideal pinhole image.
  // Same convention as the pinhole projection used to render: the center of
  // pixel (u,v) is at image coordinates (u+0.5,v+0.5).
  std::vector<float> lut(2 * static_cast<size_t>(W) * static_cast<size_t>(H));
  float minX = 0;
  auto maxX = static_cast<float>(W);
  float minY = 0;
  auto maxY = static_cast<float>(H);
  for (int v = 0; v < H; v++)
  {
    for (int u = 0; u < W; u++)
    {
      mrpt::img::TPixelCoordf und;
      mrpt::img::camera_geometry::undistort_point(
          mrpt::img::TPixelCoordf(static_cast<float>(u) + 0.5f, static_cast<float>(v) + 0.5f), und,
          cam);
      ASSERTMSG_(std::isfinite(und.x) && std::isfinite(und.y), tooStrongMsg);

      const size_t i = 2 * (static_cast<size_t>(v) * W + u);
      lut[i + 0] = und.x;
      lut[i + 1] = und.y;
      minX = std::min(minX, und.x);
      maxX = std::max(maxX, und.x);
      minY = std::min(minY, und.y);
      maxY = std::max(maxY, und.y);
    }
  }

  // Enlarge the ideal image to cover the whole distorted field of view, so
  // there are no black borders. Bounded, to keep the rendered image size sane:
  const auto margin = [&](float outside, int size)
  {
    const int px = static_cast<int>(std::ceil(outside)) + 1;
    ASSERTMSG_(px <= size, tooStrongMsg);
    return px;
  };
  const int left = margin(-minX, W);
  const int right = margin(maxX - static_cast<float>(W), W);
  const int top = margin(-minY, H);
  const int bottom = margin(maxY - static_cast<float>(H), H);

  mrpt::img::TCamera ideal = cam;
  ideal.distortion = mrpt::img::DistortionModel::none;
  ideal.dist.fill(0);
  ideal.ncols = static_cast<uint32_t>(W + left + right);
  ideal.nrows = static_cast<uint32_t>(H + top + bottom);
  ideal.cx(cam.cx() + left);
  ideal.cy(cam.cy() + top);

  // Normalized texture coordinates:
  const auto idealW = static_cast<float>(ideal.ncols);
  const auto idealH = static_cast<float>(ideal.nrows);
  for (size_t i = 0; i < lut.size(); i += 2)
  {
    lut[i + 0] = (lut[i + 0] + static_cast<float>(left)) / idealW;
    lut[i + 1] = (lut[i + 1] + static_cast<float>(top)) / idealH;
  }

  m_distortedCamera = cam;
  m_idealCamera = ideal;
  m_distortionLUT = std::move(lut);
  m_distortionLUTChanged = true;

  MRPT_END
}

void CFBORender::clearLensDistortion()
{
  m_distortedCamera.reset();
  m_distortionLUT.clear();
}

void CFBORender::setRGBNoise(float stdIntensityLevels, uint32_t seed)
{
  ASSERT_GE_(stdIntensityLevels, 0.0f);
  m_noiseStd = stdIntensityLevels;
  m_noiseSeed = seed;
  m_noiseFrameIndex = 0;
}

void CFBORender::setHDR(const HDRParameters& p)
{
  const auto inUnitRange = [](float v) { return v >= 0.0f && v <= 1.0f; };

  // Half precision images lose accuracy for light darker than 2^-14:
  constexpr float MAX_EV = 14.0f;

  ASSERT_(std::isfinite(p.exposureEV));
  ASSERT_LE_(p.exposureEV, MAX_EV);
  ASSERT_(std::isfinite(p.autoKey) && p.autoKey > 0);
  ASSERT_(std::isfinite(p.autoMinEV) && std::isfinite(p.autoMaxEV));
  ASSERT_LE_(p.autoMinEV, p.autoMaxEV);
  ASSERT_LE_(p.autoMaxEV, MAX_EV);
  ASSERT_(inUnitRange(p.autoAdaptation));
  ASSERT_(inUnitRange(p.whiteBalance));
  ASSERT_(inUnitRange(p.glow));

  m_hdr = p;
  if (!m_hdr.enabled)
  {
    m_exposure.measured.reset();
  }
}

void CFBORender::preparePostProcessing([[maybe_unused]] bool floatScene)
{
#if HAVE_FBO
  MRPT_START

  // Scene framebuffer, the size of the (enlarged) ideal image:
  const unsigned int w = m_distortedCamera ? m_idealCamera.ncols : m_fb.width();
  const unsigned int h = m_distortedCamera ? m_idealCamera.nrows : m_fb.height();

  if (m_texScene == 0 || m_fbScene.width() != w || m_fbScene.height() != h ||
      m_texSceneIsFloat != floatScene)
  {
    recreateFrameBuffer(m_fbScene, m_texScene, w, h, floatScene);
    m_texSceneIsFloat = floatScene;
  }

  if (m_distortedCamera && m_distortionLUTChanged)
  {
    if (m_texLUT == 0)
    {
      glGenTextures(1, &m_texLUT);
      CHECK_OPENGL_ERROR();
    }
    glBindTexture(GL_TEXTURE_2D, m_texLUT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(
        GL_TEXTURE_2D, 0, GL_RG32F, static_cast<GLsizei>(m_distortedCamera->ncols),
        static_cast<GLsizei>(m_distortedCamera->nrows), 0, GL_RG, GL_FLOAT, m_distortionLUT.data());
    CHECK_OPENGL_ERROR();
    m_distortionLUTChanged = false;
  }

  if (!m_postProgram)
  {
    m_postProgram = LoadDefaultShader(DefaultShaderID::FBO_RGB_POSTPROCESS);
  }
  if (m_postVAO == 0)
  {
    glGenVertexArrays(1, &m_postVAO);
    CHECK_OPENGL_ERROR();
  }

  MRPT_END
#endif
}

void CFBORender::prepareMultisample(
    [[maybe_unused]] unsigned int width,
    [[maybe_unused]] unsigned int height,
    [[maybe_unused]] bool floatScene)
{
#if HAVE_FBO
  MRPT_START

  if (m_texMultisample != 0 && m_fbMultisample.width() == width &&
      m_fbMultisample.height() == height && m_texMultisampleIsFloat == floatScene)
  {
    return;
  }
  const FrameBufferBindingGuard bindingGuard;
  if (m_texMultisample != 0)
  {
    glDeleteTextures(1, &m_texMultisample);
    m_texMultisample = 0;
  }
  m_fbMultisample.destroy();
  m_fbMultisample.create(width, height, static_cast<int>(m_samples));

  m_fbMultisample.bind();
  glGenTextures(1, &m_texMultisample);
  glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, m_texMultisample);
  glTexImage2DMultisample(
      GL_TEXTURE_2D_MULTISAMPLE, static_cast<GLsizei>(m_samples),
      floatScene ? GL_RGBA16F : GL_SRGB8_ALPHA8, static_cast<GLsizei>(width),
      static_cast<GLsizei>(height), GL_TRUE);
  glFramebufferTexture2D(
      GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D_MULTISAMPLE, m_texMultisample, 0);
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
  {
    glDeleteTextures(1, &m_texMultisample);
    m_texMultisample = 0;
    THROW_EXCEPTION("This OpenGL context cannot render antialiased images");
  }
  // Drivers may use more samples than requested:
  glGetIntegerv(GL_SAMPLES, &m_multisampleCount);
  CHECK_OPENGL_ERROR();
  m_texMultisampleIsFloat = floatScene;

  MRPT_END
#endif
}

void CFBORender::averageSamples([[maybe_unused]] FrameBuffer& target)
{
#if HAVE_FBO
  MRPT_START

  target.bind();
  const auto targetIds = FrameBuffer::CurrentBinding();
  m_fbMultisample.bind();
  const auto sourceIds = FrameBuffer::CurrentBinding();
  glBindFramebuffer(GL_READ_FRAMEBUFFER, sourceIds.readFbId);
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, targetIds.drawFbId);

  // Average the light that the sRGB values stand for, not those values:
  glEnable(GL_FRAMEBUFFER_SRGB);
  const auto w = static_cast<GLint>(target.width());
  const auto h = static_cast<GLint>(target.height());
  glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
  glDisable(GL_FRAMEBUFFER_SRGB);
  target.bind();
  CHECK_OPENGL_ERROR();

  MRPT_END
#endif
}

void CFBORender::averageSamplesAsExposed([[maybe_unused]] const std::array<float, 3>& gains)
{
#if HAVE_FBO
  MRPT_START

  if (!m_resolveProgram)
  {
    m_resolveProgram = LoadDefaultShader(DefaultShaderID::FBO_RGB_RESOLVE);
  }
  const auto oldFB = m_fbScene.bind();
  {
    const FullScreenPass pass(m_fbScene.width(), m_fbScene.height());
    auto& prog = *m_resolveProgram;
    prog.use();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, m_texMultisample);
    glUniform1i(prog.uniformId("samplesTex"), 0);
    glUniform1i(prog.uniformId("sampleCount"), m_multisampleCount);
    glUniform3fv(prog.uniformId("gains"), 1, gains.data());
    glUniform1i(prog.uniformId("toneCurve"), static_cast<GLint>(m_hdr.toneCurve));
    pass.draw(m_postVAO);
  }
  FrameBuffer::Bind(oldFB);

  MRPT_END
#endif
}

void CFBORender::renderReducedImage()
{
#if HAVE_FBO
  MRPT_START

  ensureFloatFrameBuffer(
      m_fbReduced, m_texReduced, mrpt::round2up(reducedSize(m_fb.width())),
      mrpt::round2up(reducedSize(m_fb.height())));

  if (!m_reduceProgram)
  {
    m_reduceProgram = LoadDefaultShader(DefaultShaderID::FBO_RGB_REDUCE);
  }

  const auto oldFB = m_fbReduced.bind();
  {
    const FullScreenPass pass(m_fbReduced.width(), m_fbReduced.height());
    auto& prog = *m_reduceProgram;
    prog.use();
    bindSampler(prog, "sceneTex", 0, m_texScene);
    bindSampler(prog, "lutTex", 1, m_texLUT);
    glUniform1i(prog.uniformId("useLUT"), m_distortedCamera ? 1 : 0);
    glUniform2i(
        prog.uniformId("outputSize"), static_cast<GLint>(m_fb.width()),
        static_cast<GLint>(m_fb.height()));
    pass.draw(m_postVAO);
  }
  FrameBuffer::Bind(oldFB);

  glBindTexture(GL_TEXTURE_2D, m_texReduced);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
  glGenerateMipmap(GL_TEXTURE_2D);
  CHECK_OPENGL_ERROR();

  MRPT_END
#endif
}

void CFBORender::setupPostProgram([[maybe_unused]] float glow)
{
#if HAVE_FBO
  const auto& prog = *m_postProgram;
  bindSampler(prog, "sceneTex", 0, m_texScene);
  bindSampler(prog, "lutTex", 1, m_texLUT);
  bindSampler(prog, "reducedTex", 2, m_texReduced);

  // The same glow, relative to the image size, for all resolutions:
  const auto size = static_cast<float>(std::max(m_fb.width(), m_fb.height()));
  glUniform1f(prog.uniformId("glow"), glow);
  glUniform1f(prog.uniformId("glowFirstLevel"), std::log2(size / REDUCED_IMAGE_FACTOR) - 8.0f);
#endif
}

void CFBORender::measureLight(
    [[maybe_unused]] AppliedExposure& exposure, [[maybe_unused]] float glow)
{
#if HAVE_FBO
  MRPT_START

  // Use a mipmap level small enough to be read fast, but with enough detail to
  // tell apart the dark and bright areas. Only the texels within the image:
  constexpr unsigned int MAX_SIZE = 64;
  unsigned int w = reducedSize(m_fb.width());
  unsigned int h = reducedSize(m_fb.height());
  GLint level = 0;
  while (std::max(w, h) > MAX_SIZE)
  {
    w = std::max(1U, w / 2);
    h = std::max(1U, h / 2);
    level++;
  }

  std::vector<float> rgba(4 * static_cast<size_t>(w) * h);
  ensureFloatFrameBuffer(m_fbMeasure, m_texMeasure, w, h);
  const auto oldFB = m_fbMeasure.bind();
  {
    const FullScreenPass pass(w, h);
    m_postProgram->use();
    setupPostProgram(glow);
    glUniform1i(m_postProgram->uniformId("measuredLevel"), level);
    pass.draw(m_postVAO);
  }
  glReadPixels(
      0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h), GL_RGBA, GL_FLOAT, rgba.data());
  FrameBuffer::Bind(oldFB);
  CHECK_OPENGL_ERROR();

  // Exposure: from the log-average, so small bright areas (e.g. windows) do
  // not darken the rest of the image too much.
  constexpr double MIN_LUMINANCE = 1e-4;
  double sumLog = 0;
  for (size_t i = 0; i < rgba.size(); i += 4)
  {
    const double luminance = 0.2126 * rgba[i] + 0.7152 * rgba[i + 1] + 0.0722 * rgba[i + 2];
    sumLog += std::log2(MIN_LUMINANCE + luminance);
  }
  const double logAverage = sumLog / static_cast<double>(rgba.size() / 4);

  MeasuredLight now;
  now.exposureEV = std::clamp(
      static_cast<float>(std::log2(m_hdr.autoKey) - logAverage), m_hdr.autoMinEV, m_hdr.autoMaxEV);

  // White balance: from the average color, in which areas brighter than white
  // count as white.
  const bool automatic = m_hdr.exposureMode == HDRParameters::ExposureMode::Automatic;
  const float gain = std::exp2(automatic ? now.exposureEV : m_hdr.exposureEV);
  std::array<double, 3> sumRGB = {0, 0, 0};
  for (size_t i = 0; i < rgba.size(); i++)
  {
    if (const size_t ch = i % 4; ch < 3)
    {
      sumRGB[ch] += std::min(gain * rgba[i], 1.0f);
    }
  }
  constexpr double MAX_WHITE_BALANCE_EV = 2.0;
  constexpr double MIN_SUM = 1e-6;
  for (size_t ch = 0; ch < 3; ch++)
  {
    const double ev = std::log2((sumRGB[1] + MIN_SUM) / (sumRGB[ch] + MIN_SUM));
    now.whiteBalanceEV[ch] =
        static_cast<float>(std::clamp(ev, -MAX_WHITE_BALANCE_EV, MAX_WHITE_BALANCE_EV));
  }

  if (!exposure.measured)
  {
    exposure.measured = now;
    return;
  }
  const auto adapt = [this](float& value, float target)
  { value += m_hdr.autoAdaptation * (target - value); };
  adapt(exposure.measured->exposureEV, now.exposureEV);
  for (size_t ch = 0; ch < 3; ch++)
  {
    adapt(exposure.measured->whiteBalanceEV[ch], now.whiteBalanceEV[ch]);
  }

  MRPT_END
#endif
}

void CFBORender::renderPostProcessing(
    [[maybe_unused]] bool linearLight, [[maybe_unused]] AppliedExposure& exposure)
{
#if HAVE_FBO
  MRPT_START

  const float glow = m_hdr.enabled ? m_hdr.glow : 0.0f;
  std::array<float, 3> gains = {1.0f, 1.0f, 1.0f};
  int toneCurve = static_cast<int>(HDRParameters::ToneCurve::Clip);

  // Exposure and white balance. Nothing to measure if they are fixed or locked:
  const bool develop = m_hdr.enabled && !linearLight;
  const bool autoExposure = m_hdr.exposureMode == HDRParameters::ExposureMode::Automatic;
  const bool measure = develop && (autoExposure || m_hdr.whiteBalance > 0) &&
                       (!exposure.measured || m_hdr.autoAdaptation > 0);
  if (measure || glow > 0)
  {
    renderReducedImage();
  }
  if (measure)
  {
    measureLight(exposure, glow);
  }
  if (develop)
  {
    // The limits may have changed after the exposure was measured:
    exposure.EV = autoExposure
                      ? std::clamp(exposure.measured->exposureEV, m_hdr.autoMinEV, m_hdr.autoMaxEV)
                      : m_hdr.exposureEV;
    for (size_t ch = 0; ch < 3; ch++)
    {
      const float balanceEV = m_hdr.whiteBalance > 0
                                  ? m_hdr.whiteBalance * exposure.measured->whiteBalanceEV[ch]
                                  : 0.0f;
      gains[ch] = std::exp2(exposure.EV + balanceEV);
    }
    toneCurve = static_cast<int>(m_hdr.toneCurve);
    if (m_samples > 1)
    {
      // The later pass mixes this image with the glow. This is an approximation in the
      // edges, since each sample should include the glow too.
      const float ownLight = std::max(1.0f - glow, 1e-3f);
      averageSamplesAsExposed({gains[0] * ownLight, gains[1] * ownLight, gains[2] * ownLight});
    }
  }

  const FullScreenPass pass(m_fb.width(), m_fb.height());
  auto& prog = *m_postProgram;
  prog.use();

  setupPostProgram(glow);
  glUniform1i(prog.uniformId("measuredLevel"), -1);
  glUniform1i(prog.uniformId("useLUT"), m_distortedCamera ? 1 : 0);

  glUniform1i(prog.uniformId("hdr"), m_texSceneIsFloat ? 1 : 0);
  glUniform1i(prog.uniformId("linearOutput"), linearLight ? 1 : 0);
  glUniform3fv(prog.uniformId("gains"), 1, gains.data());
  glUniform1i(prog.uniformId("toneCurve"), toneCurve);
  glUniform1f(prog.uniformId("noiseStd"), linearLight ? 0.0f : m_noiseStd / 255.0f);
  glUniform1ui(prog.uniformId("noiseSeed"), m_noiseSeed);
  glUniform1ui(prog.uniformId("frameIndex"), m_noiseFrameIndex);
  if (!linearLight)
  {
    m_noiseFrameIndex++;
  }

  pass.draw(m_postVAO);

  MRPT_END
#endif
}
