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

#include <mrpt/core/optional_ref.h>
#include <mrpt/img/CImage.h>
#include <mrpt/img/TCamera.h>
#include <mrpt/math/CMatrixF.h>
#include <mrpt/opengl/CompiledScene.h>
#include <mrpt/opengl/FrameBuffer.h>
#include <mrpt/opengl/Shader.h>
#include <mrpt/viz/CCamera.h>
#include <mrpt/viz/Scene.h>

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

/** Defined if mrpt::opengl::CFBORender::setHDR() exists. Meant for user code
 * that must also build with older versions. */
#define MRPT_OPENGL_HAS_HDR 1

/** Defined if mrpt::opengl::CFBORender::Parameters::samples exists. */
#define MRPT_OPENGL_HAS_ANTIALIASING 1

namespace mrpt::opengl
{
/** Render 3D scenes off-screen directly to RGB and/or RGB+D images.
 *
 * Main methods:
 * - render_RGB(): Renders a scene into an RGB image.
 * - render_RGBD(): Renders a scene into an RGB and depth images.
 *
 * To define a background color, define it in your
 * `scene.getViewport()->setCustomBackgroundColor()`. Overlaid text messages
 * are added to the viewports of the scene too, see
 * mrpt::viz::Viewport::addTextMessage().
 *
 * The SE(3) pose from which the scene is rendered is defined by the scene
 * `"main"` viewport camera pose, or can be overridden via setCamera().
 *
 * RGB images can simulate a real camera with lens distortion
 * (setLensDistortion()), pixel noise (setRGBNoise()), and an exposure and
 * tone curve for scenes with high dynamic range (setHDR()). All are applied on
 * the GPU, in a second render pass.
 *
 * Architecture (MRPT 3.0):
 * - Uses mrpt::viz::Scene as the abstract scene graph
 * - Internally maintains a CompiledScene for GPU-side representation
 * - Updates it incrementally when the scene or its objects change (change
 *   counters, see mrpt::viz::sceneChangeCount())
 *
 * See \ref gui_fbo_render_example for code examples.
 *
 * \sa \ref opengl_offscreen_render_example , \ref gui_fbo_render_example
 * \ingroup mrpt_opengl_grp
 */
class CFBORender
{
 public:
  /** Parameters for CFBORender constructor */
  struct Parameters
  {
    Parameters() = default;

    Parameters(unsigned int Width, unsigned int Height) : width(Width), height(Height) {}

    unsigned int width = 800;   //!< Width of images to render.
    unsigned int height = 600;  //!< Height of images to render.

    /** If false (default), depth values returned in
     * CFBORender::render_RGBD() or CFBORender::render_depth() are real
     * depth values (e.g. units=meters).
     * If this is "true", raw OpenGL depth values in the range [0,1] are
     * left in the returned depth matrix, so it is the user responsibility
     * to map those logarithm depths to linear ones. Useful when only
     * a subset of all depths are required.
     */
    bool raw_depth = false;

    /** By default, each CFBORender constructor will create its own EGL
     * context, which enables using them in different threads, use in
     * head-less applications, etc.
     *
     * Set this to false to save that effort, only if it is ensured that
     * render calls will always happen from a thread where OpenGL has been
     * already initialized and a context created.
     */
    bool create_EGL_context = true;

    /** Can be used to select a particular GPU (or software-emulated)
     * device.
     *
     * Create a CFBORender object with the environment variable
     * MRPT_FBORENDER_SHOW_DEVICES=true to see a list of available and
     * detected GPU devices.
     */
    int deviceIndexToUse = 0;

    /** Antialiasing of RGB images: number of samples per pixel (1: none).
     * Usual values are 2, 4 and 8. It is limited to what the driver supports,
     * which may also round it up. With high dynamic range (see setHDR()), it
     * needs OpenGL 4.5 or the extension GL_ARB_ES3_1_compatibility.
     *
     * Depth values do not change: render_RGBD() renders them apart.
     * \note New in MRPT 3.9.0 */
    unsigned int samples = 1;

    int blueSize = 8, redSize = 8, greenSize = 8, depthSize = 24;
    bool conformantOpenGLES2 = false;  //!< Default: EGL_OPENGL_ES_BIT
    bool renderableOpenGLES2 = false;  //!< Default: EGL_OPENGL_ES_BIT
    bool bindOpenGLES_API = false;     //!< Default: EGL_OPENGL_API
    int contextMajorVersion = 0;       //!< 0=default
    int contextMinorVersion = 0;       //!< 0=default
    /// See https://www.khronos.org/opengl/wiki/Debug_Output
    bool contextDebug = false;
  };

  /** Main constructor */
  explicit CFBORender(const Parameters& p);

  /** Convenience constructor with just dimensions */
  CFBORender(unsigned int width = 800, unsigned int height = 600) :
      CFBORender(Parameters(width, height))
  {
  }

  /** Destructor */
  ~CFBORender();

  // Non-copyable, non-movable
  CFBORender(const CFBORender&) = delete;
  CFBORender& operator=(const CFBORender&) = delete;
  CFBORender(CFBORender&&) = delete;
  CFBORender& operator=(CFBORender&&) = delete;

  /** @name Camera Control
   * @{ */

  /** Set the camera to use for rendering, overriding the scene's viewport camera.
   *
   * If not called, the camera from the scene's "main" viewport is used.
   */
  void setCamera(const mrpt::viz::CCamera& camera)
  {
    m_cameraOverride = camera;
    m_useCameraOverride = true;
  }

  /** Clear any camera override, reverting to using the scene's viewport camera. */
  void clearCameraOverride() { m_useCameraOverride = false; }

  /** Get a mutable reference to the camera override.
   * \note Only valid if setCamera() was previously called.
   */
  [[nodiscard]] mrpt::viz::CCamera& getCameraOverride() { return m_cameraOverride; }

  /** Get the camera override (const version). */
  [[nodiscard]] const mrpt::viz::CCamera& getCameraOverride() const { return m_cameraOverride; }

  /** Returns true if a camera override is set. */
  [[nodiscard]] bool hasCameraOverride() const { return m_useCameraOverride; }

  /** @} */

  /** @name Lens distortion and pixel noise
   * @{ */

  /** Makes render_RGB() output images as seen by this camera, including its
   * lens distortion (any model supported by
   * mrpt::img::camera_geometry::undistort_point()).
   *
   * Its `ncols` and `nrows` must match the renderer width and height. The
   * scene is rendered with an enlarged pinhole camera without distortion,
   * which covers the whole distorted field of view, and then warped on the
   * GPU into the output image. While this is set, the intrinsic parameters
   * and projection model of the scene camera (or the camera override) are
   * ignored: only its pose is used.
   *
   * Setting a camera without distortion is the same as clearLensDistortion().
   * Only render_RGB() and render_RGB_linear() support this: render_RGBD() and
   * render_depth() throw while it is set.
   *
   * \exception std::exception If the distortion is too strong, that is, if
   * the undistorted field of view is more than 3 times the image size.
   * \note New in MRPT 3.6.0
   */
  void setLensDistortion(const mrpt::img::TCamera& distortedCamera);

  /** Disables lens distortion, see setLensDistortion() */
  void clearLensDistortion();

  /** The camera passed to setLensDistortion(), if any */
  [[nodiscard]] const std::optional<mrpt::img::TCamera>& getLensDistortion() const
  {
    return m_distortedCamera;
  }

  /** Adds independent Gaussian noise to each channel of each pixel of the
   * rendered RGB images. The noise changes in each rendered image, and the
   * sequence of noisy images is reproducible for the same `seed`.
   *
   * \param stdIntensityLevels Standard deviation, in intensity levels (0-255
   * scale). 0 (default) disables it.
   * \note New in MRPT 3.6.0
   */
  void setRGBNoise(float stdIntensityLevels, uint32_t seed = 0);

  /** The noise standard deviation set in setRGBNoise() */
  [[nodiscard]] float getRGBNoise() const { return m_noiseStd; }

  /** @} */

  /** @name High dynamic range (HDR)
   * @{ */

  /** How the light of the scene becomes an image, see setHDR().
   * \note New in MRPT 3.9.0
   */
  struct HDRParameters
  {
    enum class ExposureMode : uint8_t
    {
      Manual = 0,    //!< Fixed: exposureEV
      Automatic = 1  //!< Measured in each image, see autoKey
    };

    enum class ToneCurve : uint8_t
    {
      Clip = 0,   //!< Proportional to the light, clipped at white
      Filmic = 1  //!< A soft shoulder towards white, as in real cameras
    };

    /** If false (default), light above 1 is clipped, and all the other
     * parameters are ignored. */
    bool enabled = false;

    ExposureMode exposureMode = ExposureMode::Automatic;

    /** Exposure in ExposureMode::Manual, in stops: the light is multiplied by
     * `2^exposureEV`, so larger values give brighter images. */
    float exposureEV = 0.0f;

    /** ExposureMode::Automatic: the log-average luminance of the image, with its
     * glow, is mapped to this value (before the tone curve). */
    float autoKey = 0.24f;

    /** ExposureMode::Automatic: limits, in the same units as exposureEV. */
    float autoMinEV = -5.0f;
    float autoMaxEV = 5.0f;

    /** How much the automatic exposure and white balance move, in each image,
     * towards the values measured in it: 1 (default) adapts at once, and 0
     * keeps those of the former image. For a camera with a reaction time
     * `tau` and a time `dt` between images, use `1-exp(-dt/tau)`. Use 0 for
     * all but the first of several renders that form one image.
     * The first image is always fully adapted. */
    float autoAdaptation = 1.0f;

    /** Automatic white balance, from 0 (disabled) to 1 (the average color of
     * the image becomes gray). */
    float whiteBalance = 0.0f;

    /** Fraction of the light, in the range [0,1], that the lens spreads around
     * its actual position. */
    float glow = 0.05f;

    ToneCurve toneCurve = ToneCurve::Filmic;
  };

  /** Enables rendering the scene in high dynamic range, that is, without
   * clipping the light at 1, and sets how that light is converted into the
   * images of render_RGB() and render_RGBD(): exposure, white balance, lens
   * glow, and tone curve.
   *
   * The scene light is always linear in this mode:
   * mrpt::viz::TLightParameters::gamma_correction is ignored.
   *
   * These settings can be changed at any moment without losing the current
   * automatic exposure, which is only forgotten if HDR is disabled.
   *
   * \exception std::exception If any parameter is out of range.
   * \note New in MRPT 3.9.0
   * \sa render_RGB_linear()
   */
  void setHDR(const HDRParameters& p);

  /** The parameters set in setHDR() */
  [[nodiscard]] const HDRParameters& getHDR() const { return m_hdr; }

  /** The exposure of the last RGB image rendered with HDR enabled, in stops
   * (see HDRParameters::exposureEV).
   * \note New in MRPT 3.9.0
   */
  [[nodiscard]] float lastExposureEV() const { return m_exposure.EV; }

  /** @} */

  /** @name Rendering Methods
   * @{ */

  /** Render the scene and get the rendered RGB image.
   *
   * Resizes the image buffer if necessary to the configured render resolution.
   *
   * \param scene The abstract viz scene to render
   * \param outRGB Output RGB image (resized if needed)
   *
   * \note The scene is compiled on first call, then incrementally updated.
   *
   * \sa render_RGBD()
   */
  void render_RGB(const mrpt::viz::Scene& scene, mrpt::img::CImage& outRGB);

  /** Like render_RGB(), but returns the light that reaches each pixel, as
   * linear values that are not clipped at 1 (but at 65000, about the largest
   * 16-bit float), e.g. to simulate the sensor and exposure of a camera in user
   * code.
   *
   * Includes the lens effects: distortion, and glow if HDR is enabled. The
   * exposure, white balance, tone curve, and noise are not applied. HDR does
   * not need to be enabled.
   *
   * \param scene The abstract viz scene to render
   * \param outRGB Output values, by rows from the top one, with 3 values (R,G,B)
   * per pixel (resized if needed)
   *
   * \note New in MRPT 3.9.0
   * \sa render_RGB(), setHDR()
   */
  void render_RGB_linear(const mrpt::viz::Scene& scene, std::vector<float>& outRGB);

  /** Render the scene and get the rendered RGB and depth images.
   *
   * Resizes the provided buffers if necessary to the configured render
   * resolution.
   *
   * The output depth image is in linear depth distance units (e.g. "meters").
   * Note that values are depth, not range, that is, it's the "+z" coordinate
   * of a point as seen from the camera, with +Z pointing forward in the view
   * direction (the common convention in computer vision).
   *
   * Pixels without any observed object in the valid viewport {clipMin,
   * clipMax} range will be returned with a depth of `0.0`.
   *
   * \param scene The abstract viz scene to render
   * \param outRGB Output RGB image (resized if needed)
   * \param outDepth Output depth matrix (resized if needed)
   *
   * \sa render_RGB(), Parameters::raw_depth
   */
  void render_RGBD(
      const mrpt::viz::Scene& scene, mrpt::img::CImage& outRGB, mrpt::math::CMatrixFloat& outDepth);

  /** Like render_RGBD(), but only renders the depth image.
   *
   * \param scene The abstract viz scene to render
   * \param outDepth Output depth matrix (resized if needed)
   *
   * \sa render_RGBD()
   */
  void render_depth(const mrpt::viz::Scene& scene, mrpt::math::CMatrixFloat& outDepth);

  /** @} */

  /** @name Status and Configuration
   * @{ */

  /** Returns the current render width in pixels */
  [[nodiscard]] unsigned int width() const { return m_fb.width(); }

  /** Returns the current render height in pixels */
  [[nodiscard]] unsigned int height() const { return m_fb.height(); }

  /** Returns the parameters used to construct this renderer */
  [[nodiscard]] const Parameters& getParameters() const { return m_params; }

  /** Force recompilation of the scene on next render.
   *
   * Normally not needed as changes are detected automatically via change
   * counters.
   */
  void invalidateCompiledScene() { m_compiledScene.reset(); }

  /** The GPU-side representation of the last rendered scene (e.g. to read
   * its viewports render statistics), or nullptr if nothing was rendered. */
  [[nodiscard]] const CompiledScene* compiledScene() const { return m_compiledScene.get(); }

  /** @} */

 protected:
  // EGL context (opaque pointers to avoid including EGL headers)
  void* m_eglDpy = nullptr;
  void* m_eglCfg = nullptr;
  void* m_eglContext = nullptr;
  void* m_eglSurf = nullptr;

  unsigned int m_texRGB = 0;

  const Parameters m_params;

  FrameBuffer m_fb;

  // Camera override
  mrpt::viz::CCamera m_cameraOverride;
  bool m_useCameraOverride = false;

  // Compiled scene (lazy-initialized on first render)
  std::unique_ptr<CompiledScene> m_compiledScene;

  // Lens distortion and pixel noise (see setLensDistortion(), setRGBNoise()):
  std::optional<mrpt::img::TCamera> m_distortedCamera;
  mrpt::img::TCamera m_idealCamera;  //!< Enlarged camera, without distortion
  /** For each output pixel, its normalized (x,y) coordinates in the image of
   * m_idealCamera */
  std::vector<float> m_distortionLUT;
  bool m_distortionLUTChanged = false;
  /** Whether the scene viewport camera was replaced by m_idealCamera */
  bool m_viewportCameraReplaced = false;

  float m_noiseStd = 0;
  uint32_t m_noiseSeed = 0;
  uint32_t m_noiseFrameIndex = 0;

  // High dynamic range (see setHDR()):
  HDRParameters m_hdr;
  /** Automatic exposure and white balance */
  struct MeasuredLight
  {
    float exposureEV = 0;
    /** Gains (in stops) that make gray the average color of the image */
    std::array<float, 3> whiteBalanceEV = {0, 0, 0};
  };
  struct AppliedExposure
  {
    float EV = 0;                           //!< See lastExposureEV()
    std::optional<MeasuredLight> measured;  //!< After autoAdaptation, if measured
  };
  AppliedExposure m_exposure;  //!< Of the last image returned to the user

  // GPU resources of the post-processing pass, created on first use:
  FrameBuffer m_fbScene;  //!< The scene is rendered here, then post-processed into m_fb
  unsigned int m_texScene = 0;
  bool m_texSceneIsFloat = false;
  unsigned int m_samples = 1;   //!< Per pixel, if supported
  int m_multisampleCount = 0;   //!< Actual samples per pixel of m_fbMultisample
  FrameBuffer m_fbMultisample;  //!< Scene, before averaging the samples
  unsigned int m_texMultisample = 0;
  bool m_texMultisampleIsFloat = false;
  /** The output image shrunk by 4, in linear light, with mipmaps. The sizes
   * are the next powers of two, for the mipmaps to be exact averages. */
  FrameBuffer m_fbReduced;
  unsigned int m_texReduced = 0;
  FrameBuffer m_fbMeasure;  //!< Average light of blocks of the image, after the glow
  unsigned int m_texMeasure = 0;
  FrameBuffer m_fbLinear;  //!< Output of render_RGB_linear()
  unsigned int m_texLinear = 0;
  unsigned int m_texLUT = 0;
  unsigned int m_postVAO = 0;
  Program::Ptr m_postProgram;
  Program::Ptr m_reduceProgram;
  Program::Ptr m_resolveProgram;

  /** Whether render_RGB() needs the post-processing pass */
  [[nodiscard]] bool needsPostProcessing() const
  {
    return m_distortedCamera.has_value() || m_noiseStd > 0 || m_hdr.enabled;
  }

  /** Creates or updates the GPU resources for the post-processing pass.
   * \param floatScene Whether the scene image must hold values above 1 */
  void preparePostProcessing(bool floatScene);

  /** Renders the post-processed image into the currently bound framebuffer
   * \param linearLight Output linear light, see render_RGB_linear()
   * \param exposure In: that of the former image. Out: that of this one. Not
   *        used for linear light. */
  void renderPostProcessing(bool linearLight, AppliedExposure& exposure);

  /** Creates or updates m_fbMultisample */
  void prepareMultisample(unsigned int width, unsigned int height, bool floatScene);

  /** Averages the samples of m_fbMultisample into `target`, which is left bound */
  void averageSamples(FrameBuffer& target);

  /** Like averageSamples() for the color of m_fbScene, but averaging the samples
   * as exposed with these gains (exposure and white balance) and after the tone
   * curve, for smooth edges next to very bright areas */
  void averageSamplesAsExposed(const std::array<float, 3>& gains);

  /** Updates m_texReduced from the scene image */
  void renderReducedImage();

  /** Updates the measured light from m_texReduced */
  void measureLight(AppliedExposure& exposure, float glow);

  /** Binds the textures, and sets the glow, for the current m_postProgram */
  void setupPostProgram(float glow);

  /** Internal rendering implementation */
  void internal_render_RGBD(
      const mrpt::viz::Scene& scene,
      const mrpt::optional_ref<mrpt::img::CImage>& outRGB,
      const mrpt::optional_ref<mrpt::math::CMatrixFloat>& outDepth,
      const mrpt::optional_ref<std::vector<float>>& outLinearRGB = std::nullopt);

  /** Ensures the compiled scene is up-to-date with the source scene */
  void ensureCompiledScene(const mrpt::viz::Scene& scene);

  /** Converts raw OpenGL depth buffer to linear depth values.
   * \param isProjective false for orthographic cameras, whose depth buffer
   *        is already linear. */
  void convertDepthToLinear(
      mrpt::math::CMatrixFloat& depth, float zNear, float zFar, bool isProjective) const;
};

}  // namespace mrpt::opengl