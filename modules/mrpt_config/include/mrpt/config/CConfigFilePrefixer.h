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

#include <mrpt/config/CConfigFileBase.h>

namespace mrpt::config
{
/** A wrapper for other CConfigFileBase-based objects that prefixes a given
 * token to every key and/or section.
 *  If, for example, your code expect:
 *   \code
 *     [params1]
 *     foo = 34.0
 *     bar = /dev/ttyUSB0
 *   \endcode
 *
 *  Using this class with key entries prefix `s1_` will enable the same
 * existing code to transparently parse this file content:
 *
 *   \code
 *     [params1]
 *     s1_foo = 34.0
 *     s1_bar = /dev/ttyUSB0
 *   \endcode
 *
 * See: \ref config_file_format
 * \sa CConfigFileBase
 * \ingroup mrpt_config_grp
 */
class CConfigFilePrefixer : public CConfigFileBase
{
 private:
  /** The object we are wrapping */
  CConfigFileBase* m_bound_object{nullptr};
  std::string m_prefix_sections, m_prefix_keys;
  void ensureIsBound() const;

 protected:
  void writeString(
      const std::string& section, const std::string& name, const std::string& str) override;
  std::string readString(
      const std::string& section,
      const std::string& name,
      const std::string& defaultStr,
      bool failIfNotFound = false) const override;

 public:
  /** Unbound constructor: must bind this object to CConfigFileBase before
   * usage with \a bind() and \a setPrefixes() */
  CConfigFilePrefixer();
  /** Construct and bind to (wrap) a given object with given prefix texts */
  CConfigFilePrefixer(
      const CConfigFileBase& o, const std::string& prefix_sections, const std::string& prefix_keys);

  /** Make this object to wrap the given existing CConfigFileBase object. Can
   * be changed at any moment after construction */
  void bind(const CConfigFileBase& o);

  /** Change the prefix for sections and keys. Can be called at any moment. */
  void setPrefixes(const std::string& prefix_sections, const std::string& prefix_keys);

  std::string getSectionPrefix() const;
  std::string getKeyPrefix() const;
  /** Returns the currently-bounded config source, or nullptr if none. */
  CConfigFileBase* getBoundConfigFileBase() const;

  ~CConfigFilePrefixer() override;

  /** Returns the sections of the bound object whose names start with the
   * section prefix, with the prefix removed (case insensitive, as section
   * lookups) */
  void getAllSections(std::vector<std::string>& sections) const override;
  /** Returns the keys of the prefixed `section` of the bound object whose
   * names start with the key prefix, with the prefix removed (case
   * insensitive, as key lookups) */
  void getAllKeys(const std::string& section, std::vector<std::string>& keys) const override;
  void clear() override;

};  // End of class def.
}  // namespace mrpt::config
