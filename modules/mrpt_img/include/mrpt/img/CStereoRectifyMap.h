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

#include <mrpt/img/CImage.h>
#include <mrpt/img/TStereoCamera.h>
#include <mrpt/math/CQuaternion.h>

namespace mrpt::img
{
/** Use this class to rectify stereo images if the same distortion maps are
 * reused over and over again.
 *  The rectify maps are cached internally and only computed once for the
 * camera parameters.
 * The stereo camera calibration must be supplied in a
 * mrpt::util::TStereoCamera structure
 *  (which provides method for loading from a plain text config file) or
 * directly from the
 *  parameters of a mrpt::obs::CObservationStereoImages object.
 *
 * Remember that the rectified images have a different set of intrinsic
 * parameters than the
 *  original images, which can be retrieved with \a getRectifiedImageParams()
 *
 *  Works with grayscale or color images.
 *
 *  Refer to the program stereo-calib-gui for a tool that generates the
 * required stereo camera parameters
 *  from a set of stereo images of a checkerboard.
 *
 *  Example of usage with mrpt::obs::CObservationStereoImages:
 *
 * \code
 *   CStereoRectifyMap   rectify_map;
 *   // Set options as desired:
 *   // rectify_map.setAlpha(...);
 *   // rectify_map.enableBothCentersCoincide(...);
 *
 *   while (true) {
 *     mrpt::obs::CObservationStereoImages::Ptr obs_stereo = ... // Grab stereo
 * observation from wherever
 *
 *     // Only once, construct the rectification maps:
 *     if (!rectify_map.isSet())
 *       rectify_map.setFromCamParams(*obs_stereo);
 *
 *     // Rectify in place:
 *     unmap.rectify(*obs_stereo);
 *     // Rectified images are now in: obs_stereo->imageLeft &
 * obs_stereo->imageRight
 *   }
 * \endcode
 *
 *  Read also the tutorial page online:
 * https://www.mrpt.org/tutorials/programming/images-image-processing-camera-models/rectifying_stereo_images/
 *
 * \sa CUndistortMap, mrpt::obs::CObservationStereoImages,
 * mrpt::img::TCamera, the application <a
 * href="https://docs.mrpt.org/reference/latest/applications.html" >camera-calib</a> for
 * calibrating a camera.
 *
 * \note This class provides a uniform wrap over different OpenCV versions. The
 * "alpha" parameter is ignored if built against OpenCV 2.0.X
 *
 * \ingroup mrpt_img_grp
 */
class CStereoRectifyMap
{
 public:
  CStereoRectifyMap() = default;

  /** @name Rectify map preparation and setting/getting of parameters
    @{ */
  /** Returns true if \a setFromCamParams() has been already called, false
   * otherwise.
   *  Can be used within loops to determine the first usage of the object and
   * when it needs to be initialized.
   */
  [[nodiscard]] bool isSet() const { return !m_dat_mapx_left.empty(); }

  /** Prepares the mapping from the intrinsic, distortion and relative pose
   * parameters of a stereo camera.
   * Must be called before invoking \a rectify().
   * The \a alpha parameter can be changed with \a setAlpha() before invoking
   * this method; otherwise, the current rectification maps will be marked as
   * invalid and should be prepared again.
   * \sa setAlpha()
   */
  void setFromCamParams(const mrpt::img::TStereoCamera& params);

  /** Returns the camera parameters which were used to generate the distortion
   * map, as passed by the user to \a setFromCamParams */
  [[nodiscard]] const mrpt::img::TStereoCamera& getCameraParams() const { return m_camera_params; }

  /** After computing the rectification maps, this method retrieves the
   * calibration parameters of the rectified images
   *  (which won't have any distortion).
   * The returned `rightCameraPose` describes the RECTIFIED geometry: a pure
   * translation of the baseline length along +x, with no relative rotation.
   * It is not a copy of the (possibly rotated, possibly oblique) input pose.
   * \exception std::exception If the rectification maps have not been
   * computed.
   */
  [[nodiscard]] const mrpt::img::TStereoCamera& getRectifiedImageParams() const;

  /** Just like \a getRectifiedImageParams() but for the left camera only */
  [[nodiscard]] const mrpt::img::TCamera& getRectifiedLeftImageParams() const;

  /** Just like \a getRectifiedImageParams() but for the right camera only */
  [[nodiscard]] const mrpt::img::TCamera& getRectifiedRightImageParams() const;

  /** Sets the \a alpha parameter which controls the zoom in/out of the
   * rectified images, such that:
   *  - alpha=0 => rectified images are zoom in so that only valid pixels are
   * visible
   *  - alpha=1 => rectified images will contain large "black areas" but no
   * pixel from the original image will be lost.
   * Intermediary values leads to intermediary results.
   * Its default value (-1) means auto guess by the OpenCV's algorithm.
   * \note Call this method before building the rectification maps, otherwise
   * they'll be marked as invalid.
   */
  void setAlpha(double alpha);

  /** Return the \a alpha parameter \sa setAlpha */
  [[nodiscard]] double getAlpha() const { return m_alpha; }

  /** If enabled, the computed maps will rectify images to a size different
   * than their original size.
   * \note Call this method before building the rectification maps, otherwise
   * they'll be marked as invalid.
   */
  void enableResizeOutput(
      bool enable, unsigned int target_width = 0, unsigned int target_height = 0);

  /** Returns whether resizing is enabled (default=false) \sa
   * enableResizeOutput */
  [[nodiscard]] bool isEnabledResizeOutput() const { return m_resize_output; }

  /** Only when \a isEnabledResizeOutput() returns true, this gets the target
   * size  \sa enableResizeOutput */
  [[nodiscard]] mrpt::img::TImageSize getResizeOutputSize() const { return m_resize_output_value; }

  /** Change remap interpolation method (default=Lineal). This parameter can
   * be safely changed at any instant without consequences. */
  void setInterpolationMethod(const mrpt::img::TInterpolationMethod interp)
  {
    m_interpolation_method = interp;
  }

  /** Get the currently selected interpolation method \sa
   * setInterpolationMethod */
  [[nodiscard]] mrpt::img::TInterpolationMethod getInterpolationMethod() const
  {
    return m_interpolation_method;
  }

  /** If enabled (default=false), the principal points in both output images
   * will coincide.
   * \note Call this method before building the rectification maps, otherwise
   * they'll be marked as invalid.
   */
  void enableBothCentersCoincide(bool enable = true);

  /** \sa enableBothCentersCoincide */
  [[nodiscard]] bool isEnabledBothCentersCoincide() const { return m_enable_both_centers_coincide; }

  /** After computing the rectification maps, get the rotation applied to the
   * left/right camera so their virtual image plane is the same after
   * rectification */
  [[nodiscard]] const mrpt::math::CQuaternionDouble& getLeftCameraRot() const { return m_rot_left; }

  /** See \a getLeftCameraRot()  */
  [[nodiscard]] const mrpt::math::CQuaternionDouble& getRightCameraRot() const
  {
    return m_rot_right;
  }

  /** Direct input access to rectify maps.
   * Each map stores float source pixel coordinates, one per output pixel.
   */
  void setRectifyMaps(
      const std::vector<float>& left_x,
      const std::vector<float>& left_y,
      const std::vector<float>& right_x,
      const std::vector<float>& right_y);

  /** Direct input access to rectify maps. This method swaps the vectors so
   * the inputs are no longer available.*/
  void setRectifyMapsFast(
      std::vector<float>& left_x,
      std::vector<float>& left_y,
      std::vector<float>& right_x,
      std::vector<float>& right_y);

  /** @} */

  /** @name Rectify methods
    @{ */

  /** Rectify the input image pair and save the result in a different output
   * images - \a setFromCamParams() must have been set prior to calling this.
   * The previous contents of the output images are completely ignored, but
   * if they are already of the
   * correct size and type, allocation time will be saved.
   * Recall that \a getRectifiedImageParams() provides you the new intrinsic
   * parameters of these images.
   * \exception std::exception If the rectification maps have not been
   * computed.
   */
  void rectify(
      const mrpt::img::CImage& in_left_image,
      const mrpt::img::CImage& in_right_image,
      mrpt::img::CImage& out_left_image,
      mrpt::img::CImage& out_right_image) const;

  /** @} */

 private:
  double m_alpha{-1};
  bool m_resize_output{false};
  bool m_enable_both_centers_coincide{false};
  mrpt::img::TImageSize m_resize_output_value{0, 0};
  mrpt::img::TInterpolationMethod m_interpolation_method{mrpt::img::IMG_INTERP_LINEAR};

  std::vector<float> m_dat_mapx_left, m_dat_mapx_right;
  std::vector<float> m_dat_mapy_left, m_dat_mapy_right;

  /** A copy of the data provided by the user */
  mrpt::img::TStereoCamera m_camera_params;
  /** Resulting images params */
  mrpt::img::TStereoCamera m_rectified_image_params;

  /** The rotation applied to the left/right camera so their virtual image
   * plane is the same after rectification. */
  mrpt::math::CQuaternionDouble m_rot_left;
  mrpt::math::CQuaternionDouble m_rot_right;

  void internal_invalidate();

};  // end class

}  // namespace mrpt::img
