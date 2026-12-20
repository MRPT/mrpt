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

#include <mrpt/config/CConfigFilePrefixer.h>
#include <mrpt/system/string_utils.h>

using namespace mrpt::config;
using namespace std;

CConfigFilePrefixer::CConfigFilePrefixer() = default;
CConfigFilePrefixer::CConfigFilePrefixer(
    const CConfigFileBase& o, const std::string& prefix_sections, const std::string& prefix_keys) :
    m_bound_object(const_cast<CConfigFileBase*>(&o)),
    m_prefix_sections(prefix_sections),
    m_prefix_keys(prefix_keys)
{
}
CConfigFilePrefixer::~CConfigFilePrefixer()
{
  // Nothing to free manually
}

void CConfigFilePrefixer::bind(const CConfigFileBase& o)
{
  m_bound_object = const_cast<CConfigFileBase*>(&o);
}

void CConfigFilePrefixer::setPrefixes(
    const std::string& prefix_sections, const std::string& prefix_keys)
{
  m_prefix_sections = prefix_sections;
  m_prefix_keys = prefix_keys;
}

std::string CConfigFilePrefixer::getSectionPrefix() const { return m_prefix_sections; }
std::string CConfigFilePrefixer::getKeyPrefix() const { return m_prefix_keys; }
CConfigFileBase* CConfigFilePrefixer::getBoundConfigFileBase() const { return m_bound_object; }

void CConfigFilePrefixer::ensureIsBound() const
{
  ASSERTMSG_(m_bound_object, "You must first bind CConfigFilePrefixer to an existing object!");
}

namespace
{
// Keeps the names starting with `prefix`, without it:
std::vector<std::string> filterAndStripPrefix(
    const std::vector<std::string>& names, const std::string& prefix)
{
  std::vector<std::string> ret;
  for (const auto& name : names)
  {
    if (mrpt::system::strStartsI(name, prefix))
    {
      ret.push_back(name.substr(prefix.size()));
    }
  }
  return ret;
}
}  // namespace

void CConfigFilePrefixer::getAllSections(std::vector<std::string>& sections) const
{
  ensureIsBound();
  std::vector<std::string> all;
  m_bound_object->getAllSections(all);
  sections = filterAndStripPrefix(all, m_prefix_sections);
}

void CConfigFilePrefixer::getAllKeys(
    const std::string& section, std::vector<std::string>& keys) const
{
  ensureIsBound();
  std::vector<std::string> all;
  m_bound_object->getAllKeys(m_prefix_sections + section, all);
  keys = filterAndStripPrefix(all, m_prefix_keys);
}
void CConfigFilePrefixer::clear()
{
  ensureIsBound();
  m_bound_object->clear();
}

void CConfigFilePrefixer::writeString(
    const std::string& section, const std::string& name, const std::string& str)
{
  ensureIsBound();
  m_bound_object->writeString(m_prefix_sections + section, m_prefix_keys + name, str);
}

std::string CConfigFilePrefixer::readString(
    const std::string& section,
    const std::string& name,
    const std::string& defaultStr,
    bool failIfNotFound) const
{
  ensureIsBound();
  return m_bound_object->readString(
      m_prefix_sections + section, m_prefix_keys + name, defaultStr, failIfNotFound);
}
