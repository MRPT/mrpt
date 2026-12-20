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

#include <mrpt/containers/PerThreadDataHolder.h>
#include <mrpt/viz/CVisualObject.h>

#include <array>

namespace mrpt::viz
{
/** Draw a 3D world axis, with coordinate marks at some regular interval
 *  \sa mrpt::viz::Scene
 *
 *  ![mrpt::viz::CAxis](preview_CAxis.png)
 *
 * \ingroup mrpt_viz_grp
 */
class CAxis : virtual public CVisualObject, public VisualObjectParams_Lines
{
  DEFINE_SERIALIZABLE(CAxis, mrpt::viz)
 public:
  /** Constructor */
  CAxis(
      float xmin = -1.0f,
      float ymin = -1.0f,
      float zmin = -1.0f,
      float xmax = 1.0f,
      float ymax = 1.0f,
      float zmax = 1.0f,
      float frecuency = 1.f,
      float lineWidth = 3.0f,
      bool marks = true);

  void setAxisLimits(float xmin, float ymin, float zmin, float xmax, float ymax, float zmax);
  /** Changes the frequency of the "ticks" */
  void setFrequency(float f);
  float getFrequency() const;
  /** Changes the size of text labels (default:0.25) */
  void setTextScale(float f);
  float getTextScale() const;
  /** axis: {0,1,2}=>{X,Y,Z} */
  void setTextLabelOrientation(int axis, float yaw_deg, float pitch_deg, float roll_deg);
  /** axis: {0,1,2}=>{X,Y,Z} */
  void getTextLabelOrientation(int axis, float& yaw_deg, float& pitch_deg, float& roll_deg) const;

  void enableTickMarks(bool v = true);
  void enableTickMarks(bool show_x, bool show_y, bool show_z);
  /** As a ratio of "marks frequency" (default: 0.05) */
  void setTickMarksLength(float len);
  float getTickMarksLength() const { return m_markLen; }

  mrpt::math::TBoundingBoxf internalBoundingBoxLocal() const override;

  void updateBuffers() const override;

  bool isCompositeObject() const override { return true; }

  /** Access to internal text labels (for rendering pipeline) */
  const ListVisualObjects& getInternalChildren() const override;

 protected:
  float m_xmin, m_ymin, m_zmin;
  float m_xmax, m_ymax, m_zmax;
  float m_frequency;
  /** draw marks for X,Y,Z */
  std::array<bool, 3> m_marks = {false, false, false};
  float m_textScale{0.10f};
  float m_textRot[3][3];  // {x,y,z},{yaw,pitch,roll}
  float m_markLen{0.07f};

  /** Text labels, built for each calling thread when the axis changes */
  struct Labels
  {
    uint64_t dataVersion = 0;  //!< 0: never built
    mrpt::viz::ListVisualObjects objects;
  };
  mutable mrpt::containers::PerThreadDataHolder<Labels> m_gl_labels;

  /** Generates the tick mark lines and/or the text labels (either may be
   * nullptr) */
  void generateTicksAndLabels(
      std::vector<mrpt::math::TPoint3Df>* tickLines, ListVisualObjects* labels) const;
};

}  // namespace mrpt::viz
