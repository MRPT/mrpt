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

#include <mrpt/viz/CVisualObject.h>

namespace mrpt::viz
{
/** A 2D text that always "faces the observer" despite it having a real 3D
 * position, used to compute its position on the screen, and depth (so it can be
 * occluded).
 *
 * Use setString() and setFont() to change the text and its appareance.
 *
 * ![mrpt::viz::CText](preview_CText.png)
 *
 * \sa CText3D, mrpt::viz::Scene
 * \ingroup mrpt_viz_grp
 */
class CText : public CVisualObject
{
  DEFINE_SERIALIZABLE(CText, mrpt::viz)
 protected:
  std::string m_str;
  std::string m_fontName = "sans";
  int m_fontHeight = 20;

 public:
  /** Sets the text to display */
  void setString(const std::string& s)
  {
    if (m_str == s)
    {
      return;
    }
    m_str = s;
    CVisualObject::notifyChange();
  }
  /** Return the current text associated to this label */
  std::string getString() const { return m_str; }

  /** Sets the font among "sans", "serif", "mono". */
  void setFont(const std::string& s, int height)
  {
    if (m_fontName == s && m_fontHeight == height)
    {
      return;
    }
    m_fontName = s;
    m_fontHeight = height;
    CVisualObject::notifyChange();
  }
  std::string getFont() const { return m_fontName; }

  /** Nominal font size, as given to setFont(). The label keeps this size on
   * screen whatever the viewport projection is; the glyphs it actually draws
   * are about half of it in cap height (the default 20 yields the ~6x10 px
   * characters the app layouts are written against). \sa setFont() */
  int getFontHeight() const { return m_fontHeight; }

  /** Evaluates the bounding box of this object (including possible children)
   * in the coordinate frame of the object parent. */
  mrpt::math::TBoundingBoxf internalBoundingBoxLocal() const override;

  /** Constructor */
  CText(const std::string& str = std::string("")) : m_str(str) {}

  virtual ~CText() override;

  void toYAMLMap(mrpt::containers::yaml& propertiesMap) const override;
};

}  // namespace mrpt::viz
