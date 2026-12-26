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

#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/serialization/aligned_serialization.h>
#include <mrpt/serialization/stl_serialization.h>
#include <mrpt/viz/CPointCloudColoured.h>

#include <algorithm>

#include "CPointsMap_crtp_common.h"
#include "mrpt/core/bits_mem.h"
#include "points_cloudini_io.h"

using namespace mrpt;
using namespace mrpt::maps;
using namespace mrpt::obs;
using namespace mrpt::img;
using namespace mrpt::poses;
using namespace mrpt::math;
using namespace mrpt::config;

namespace
{
// Growth factor so incremental reserve() calls (e.g. from
// insertAnotherMap()) amortize to O(1) instead of reallocating on every
// insertion.
size_t applyReserveGrowthFactor(size_t requestedLength, size_t currentCapacity)
{
  if (requestedLength > currentCapacity)
  {
    return std::max(requestedLength, currentCapacity * 2);
  }
  return requestedLength;
}
}  // namespace

//  =========== Begin of Map definition ============
MAP_DEFINITION_REGISTER("mrpt::maps::CGenericPointsMap", mrpt::maps::CGenericPointsMap)

CGenericPointsMap::TMapDefinition::TMapDefinition() = default;

void CGenericPointsMap::TMapDefinition::loadFromConfigFile_map_specific(
    const CConfigFileBase& source, const std::string& sectionNamePrefix)
{
  using namespace std::string_literals;

  insertionOpts.loadFromConfigFile(source, sectionNamePrefix + "_insertOpts"s);
  likelihoodOpts.loadFromConfigFile(source, sectionNamePrefix + "_likelihoodOpts"s);
}

void CGenericPointsMap::TMapDefinition::dumpToTextStream_map_specific(std::ostream& out) const
{
  this->insertionOpts.dumpToTextStream(out);
  this->likelihoodOpts.dumpToTextStream(out);
}

mrpt::maps::CMetricMap::Ptr CGenericPointsMap::internal_CreateFromMapDefinition(
    const mrpt::maps::TMetricMapInitializer& _def)
{
  const CGenericPointsMap::TMapDefinition& def =
      *dynamic_cast<const CGenericPointsMap::TMapDefinition*>(&_def);
  auto obj = CGenericPointsMap::Create();
  obj->insertionOptions = def.insertionOpts;
  obj->likelihoodOptions = def.likelihoodOpts;
  return obj;
}
//  =========== End of Map definition Block =========

IMPLEMENTS_SERIALIZABLE(CGenericPointsMap, CPointsMap, mrpt::maps)

CGenericPointsMap::CGenericPointsMap() = default;

CGenericPointsMap::CGenericPointsMap(const CGenericPointsMap& o)
{  //
  impl_copyFrom(o);
}

CGenericPointsMap& CGenericPointsMap::operator=(const CGenericPointsMap& o)
{
  impl_copyFrom(o);
  return *this;
}

void CGenericPointsMap::reserve(size_t newLength)
{
  // The growth factor is applied to each buffer on its own: fields registered after a large
  // reserve() have a smaller capacity than the coordinates, and would otherwise be reallocated
  // each time points are added.
  const auto reserveBuffer = [newLength](auto& v)
  { v.reserve(applyReserveGrowthFactor(newLength, v.capacity())); };

  reserveBuffer(m_x);
  reserveBuffer(m_y);
  reserveBuffer(m_z);
  for (auto& field : m_float_fields)
  {
    reserveBuffer(field.second);
  }
  for (auto& field : m_double_fields)
  {
    reserveBuffer(field.second);
  }
  for (auto& field : m_uint16_fields)
  {
    reserveBuffer(field.second);
  }
  for (auto& field : m_uint8_fields)
  {
    reserveBuffer(field.second);
  }
  for (auto& field : m_uint32_fields)
  {
    reserveBuffer(field.second);
  }
}

void CGenericPointsMap::resize(size_t newLength)
{
  this->reserve(newLength);  // apply growth factor
  m_x.resize(newLength, 0);
  m_y.resize(newLength, 0);
  m_z.resize(newLength, 0);
  for (auto& field : m_float_fields)
  {
    field.second.resize(newLength, 0);
  }
  for (auto& field : m_double_fields)
  {
    field.second.resize(newLength, 0);
  }
  for (auto& field : m_uint16_fields)
  {
    field.second.resize(newLength, 0);
  }
  for (auto& field : m_uint8_fields)
  {
    field.second.resize(newLength, 0);
  }
  for (auto& field : m_uint32_fields)
  {
    field.second.resize(newLength, 0);
  }
  mark_as_modified();
}

void CGenericPointsMap::setSize(size_t newLength)
{
  this->reserve(newLength);  // apply growth factor
  m_x.assign(newLength, 0);
  m_y.assign(newLength, 0);
  m_z.assign(newLength, 0);
  for (auto& field : m_float_fields)
  {
    field.second.assign(newLength, 0);
  }
  for (auto& field : m_double_fields)
  {
    field.second.assign(newLength, 0);
  }
  for (auto& field : m_uint16_fields)
  {
    field.second.assign(newLength, 0);
  }
  for (auto& field : m_uint8_fields)
  {
    field.second.assign(newLength, 0);
  }
  for (auto& field : m_uint32_fields)
  {
    field.second.assign(newLength, 0);
  }
  mark_as_modified();
}

// Uncompressed maps keep the v4 format, readable by older MRPT versions.
uint8_t CGenericPointsMap::serializeGetVersion() const
{
  using namespace mrpt::maps::internal;
  return points_encoding_for_writing(m_x.size()) == kPointsEncodingRaw ? 4 : 5;
}
void CGenericPointsMap::serializeTo(mrpt::serialization::CArchive& out) const
{
  using namespace mrpt::maps::internal;

  const uint8_t encoding = points_encoding_for_writing(m_x.size());
  if (encoding == kPointsEncodingRaw)
  {
    serializeToV4(out);
    return;
  }

  // v5: field names and sizes first, then all the data, as columns:
  const auto n = static_cast<uint32_t>(m_x.size());
  out << encoding << n;

  const auto xyzRes = xyz_resolution();
  std::vector<PointColumn> columns = {
      PointColumn::of(m_x.data(), n, xyzRes), PointColumn::of(m_y.data(), n, xyzRes),
      PointColumn::of(m_z.data(), n, xyzRes)};

  auto lambdaWriteFields = [&](const auto& fields)
  {
    out.WriteAs<uint32_t>(fields.size());
    for (const auto& [name, v] : fields)
    {
      out << name;
      out.WriteAs<uint32_t>(v.size());
      columns.push_back(PointColumn::of(v.data(), v.size(), field_resolution(name)));
    }
  };
  lambdaWriteFields(m_float_fields);
  lambdaWriteFields(m_double_fields);
  lambdaWriteFields(m_uint16_fields);
  lambdaWriteFields(m_uint8_fields);
  lambdaWriteFields(m_uint32_fields);

  write_point_columns(out, encoding, columns);

  insertionOptions.writeToStream(out);
  likelihoodOptions.writeToStream(out);
}

void CGenericPointsMap::serializeToV4(mrpt::serialization::CArchive& out) const
{
  const auto n = static_cast<uint32_t>(m_x.size());
  out << n;
  if (n > 0)
  {
    out.WriteBufferFixEndianness(m_x.data(), n);
    out.WriteBufferFixEndianness(m_y.data(), n);
    out.WriteBufferFixEndianness(m_z.data(), n);
  }

  auto lambdaWriteFields = [&](const auto& fields)
  {
    out.WriteAs<uint32_t>(fields.size());
    for (const auto& [name, v] : fields)
    {
      out << name;
      out.WriteAs<uint32_t>(v.size());
      if (!v.empty())
      {
        out.WriteBufferFixEndianness(v.data(), v.size());
      }
    }
  };
  lambdaWriteFields(m_float_fields);
  lambdaWriteFields(m_double_fields);
  lambdaWriteFields(m_uint16_fields);
  lambdaWriteFields(m_uint8_fields);
  lambdaWriteFields(m_uint32_fields);

  insertionOptions.writeToStream(out);
  likelihoodOptions.writeToStream(out);
}

void CGenericPointsMap::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  internal_clear();

  auto lambdaReadVector = [&](auto& v)
  {
    if (version < 3)
    {
      in >> v;
    }
    else
    {
      const auto n = in.ReadAs<uint32_t>();
      v.resize(n);
      if (n != 0)
      {
        in.ReadBufferFixEndianness(v.data(), n);
      }
    }
  };

  switch (version)
  {
    case 5:
    {
      using namespace mrpt::maps::internal;

      mark_as_modified();

      const auto encoding = in.ReadAs<uint8_t>();
      const auto n = in.ReadAs<uint32_t>();
      // The arrays are resized while reading (in parallel for large clouds):
      std::vector<PointColumn> columns = {
          PointColumn::resizing(m_x, n), PointColumn::resizing(m_y, n),
          PointColumn::resizing(m_z, n)};

      auto lambdaReadFields = [&](auto& fields, const auto& registerField)
      {
        const auto nFields = in.ReadAs<uint32_t>();
        for (uint32_t i = 0; i < nFields; i++)
        {
          std::string name;
          in >> name;
          const auto fieldSize = in.ReadAs<uint32_t>();
          registerField(name);
          columns.push_back(PointColumn::resizing(fields.at(name), fieldSize));
        }
      };
      lambdaReadFields(m_float_fields, [this](const auto& f) { registerField_float(f); });
      lambdaReadFields(m_double_fields, [this](const auto& f) { registerField_double(f); });
      lambdaReadFields(m_uint16_fields, [this](const auto& f) { registerField_uint16(f); });
      lambdaReadFields(m_uint8_fields, [this](const auto& f) { registerField_uint8(f); });
      lambdaReadFields(m_uint32_fields, [this](const auto& f) { registerField_uint32(f); });

      read_point_columns(in, encoding, columns);

      insertionOptions.readFromStream(in);
      likelihoodOptions.readFromStream(in);
    }
    break;
    case 0:
    case 1:
    case 2:
    case 3:
    case 4:
    {
      mark_as_modified();

      // XYZ
      {
        const auto n = in.ReadAs<uint32_t>();
        m_x.resize(n);
        m_y.resize(n);
        m_z.resize(n);
        if (n > 0)
        {
          in.ReadBufferFixEndianness(m_x.data(), n);
          in.ReadBufferFixEndianness(m_y.data(), n);
          in.ReadBufferFixEndianness(m_z.data(), n);
        }
      }
      // Float fields
      {
        const auto n = in.ReadAs<uint32_t>();
        for (uint32_t i = 0; i < n; i++)
        {
          std::string name;
          in >> name;
          this->registerField_float(name);
          auto itF = m_float_fields.find(name);
          ASSERT_(itF != m_float_fields.end());
          lambdaReadVector(itF->second);
        }
      }
      // double fields
      if (version >= 1)
      {
        const auto n = in.ReadAs<uint32_t>();
        for (uint32_t i = 0; i < n; i++)
        {
          std::string name;
          in >> name;
          this->registerField_double(name);
          auto itD = m_double_fields.find(name);
          ASSERT_(itD != m_double_fields.end());
          lambdaReadVector(itD->second);
        }
      }
      // Uint16 fields
      {
        const auto n = in.ReadAs<uint32_t>();
        for (uint32_t i = 0; i < n; i++)
        {
          std::string name;
          in >> name;
          this->registerField_uint16(name);
          auto itU16 = m_uint16_fields.find(name);
          ASSERT_(itU16 != m_uint16_fields.end());
          lambdaReadVector(itU16->second);
        }
      }
      // u8 fields
      if (version >= 2)
      {
        const auto n = in.ReadAs<uint32_t>();
        for (uint32_t i = 0; i < n; i++)
        {
          std::string name;
          in >> name;
          this->registerField_uint8(name);
          auto itU8 = m_uint8_fields.find(name);
          ASSERT_(itU8 != m_uint8_fields.end());
          lambdaReadVector(itU8->second);
        }
      }
      // uint32 fields (v4)
      if (version >= 4)
      {
        const auto n = in.ReadAs<uint32_t>();
        for (uint32_t i = 0; i < n; i++)
        {
          std::string name;
          in >> name;
          this->registerField_uint32(name);
          auto itU32 = m_uint32_fields.find(name);
          ASSERT_(itU32 != m_uint32_fields.end());
          lambdaReadVector(itU32->second);
        }
      }

      insertionOptions.readFromStream(in);
      likelihoodOptions.readFromStream(in);
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}

void CGenericPointsMap::internal_clear()
{
  vector_strong_clear(m_x);
  vector_strong_clear(m_y);
  vector_strong_clear(m_z);
  m_float_fields.clear();
  m_double_fields.clear();
  m_uint16_fields.clear();
  m_uint8_fields.clear();
  m_uint32_fields.clear();
  mark_as_modified();
}

bool CGenericPointsMap::registerField_float(const std::string& fieldName)
{
  if (hasPointField(fieldName))
  {
    THROW_EXCEPTION_FMT("Field '%s' already exists.", fieldName.c_str());
  }
  auto& v = m_float_fields[fieldName];
  v.reserve(m_x.capacity());  // as the coordinates, so all grow together
  v.resize(size(), 0);
  return true;
}

bool CGenericPointsMap::registerField_double(const std::string& fieldName)
{
  if (hasPointField(fieldName))
  {
    THROW_EXCEPTION_FMT("Field '%s' already exists.", fieldName.c_str());
  }
  auto& v = m_double_fields[fieldName];
  v.reserve(m_x.capacity());  // as the coordinates, so all grow together
  v.resize(size(), 0);
  return true;
}

bool CGenericPointsMap::registerField_uint16(const std::string& fieldName)
{
  if (hasPointField(fieldName))
  {
    THROW_EXCEPTION_FMT("Field '%s' already exists.", fieldName.c_str());
  }
  auto& v = m_uint16_fields[fieldName];
  v.reserve(m_x.capacity());  // as the coordinates, so all grow together
  v.resize(size(), 0);
  return true;
}

bool CGenericPointsMap::registerField_uint8(const std::string& fieldName)
{
  if (hasPointField(fieldName))
  {
    THROW_EXCEPTION_FMT("Field '%s' already exists.", fieldName.c_str());
  }
  auto& v = m_uint8_fields[fieldName];
  v.reserve(m_x.capacity());  // as the coordinates, so all grow together
  v.resize(size(), 0);
  return true;
}

bool CGenericPointsMap::registerField_uint32(const std::string& fieldName)
{
  if (hasPointField(fieldName))
  {
    THROW_EXCEPTION_FMT("Field '%s' already exists.", fieldName.c_str());
  }
  auto& v = m_uint32_fields[fieldName];
  v.reserve(m_x.capacity());  // as the coordinates, so all grow together
  v.resize(size(), 0);
  return true;
}

bool CGenericPointsMap::unregisterField(const std::string& fieldName)
{
  if (m_float_fields.erase(fieldName) > 0)
  {
    return true;
  }
  if (m_double_fields.erase(fieldName) > 0)
  {
    return true;
  }
  if (m_uint16_fields.erase(fieldName) > 0)
  {
    return true;
  }
  if (m_uint8_fields.erase(fieldName) > 0)
  {
    return true;
  }
  if (m_uint32_fields.erase(fieldName) > 0)
  {
    return true;
  }
  return false;
}

void CGenericPointsMap::getPointAllFieldsFast(size_t index, std::vector<float>& point_data) const
{
  const size_t nFields = 3 + m_float_fields.size() + m_double_fields.size() +
                         m_uint16_fields.size() + m_uint8_fields.size() + m_uint32_fields.size();
  point_data.resize(nFields);
  point_data[0] = m_x[index];
  point_data[1] = m_y[index];
  point_data[2] = m_z[index];

  size_t i = 3;
  for (const auto& [name, vec] : m_float_fields) point_data[i++] = vec[index];
  for (const auto& [name, vec] : m_double_fields) point_data[i++] = static_cast<float>(vec[index]);
  for (const auto& [name, vec] : m_uint16_fields) point_data[i++] = static_cast<float>(vec[index]);
  for (const auto& [name, vec] : m_uint8_fields) point_data[i++] = static_cast<float>(vec[index]);
  for (const auto& [name, vec] : m_uint32_fields) point_data[i++] = static_cast<float>(vec[index]);
}

void CGenericPointsMap::setPointAllFieldsFast(size_t index, const std::vector<float>& point_data)
{
  const size_t nFields = 3 + m_float_fields.size() + m_double_fields.size() +
                         m_uint16_fields.size() + m_uint8_fields.size() + m_uint32_fields.size();
  ASSERT_EQUAL_(point_data.size(), nFields);
  m_x[index] = point_data[0];
  m_y[index] = point_data[1];
  m_z[index] = point_data[2];

  size_t i = 3;
  for (auto& [name, vec] : m_float_fields) vec[index] = point_data[i++];
  for (auto& [name, vec] : m_double_fields) vec[index] = static_cast<double>(point_data[i++]);
  for (auto& [name, vec] : m_uint16_fields) vec[index] = static_cast<uint16_t>(point_data[i++]);
  for (auto& [name, vec] : m_uint8_fields) vec[index] = static_cast<uint8_t>(point_data[i++]);
  for (auto& [name, vec] : m_uint32_fields) vec[index] = static_cast<uint32_t>(point_data[i++]);
}

bool CGenericPointsMap::hasPointField(const std::string& fieldName) const
{
  return CPointsMap::hasPointField(fieldName) ||  //
         m_float_fields.count(fieldName) ||       //
         m_double_fields.count(fieldName) ||      //
         m_uint16_fields.count(fieldName) ||      //
         m_uint8_fields.count(fieldName) ||       //
         m_uint32_fields.count(fieldName);
}

std::vector<std::string> CGenericPointsMap::getPointFieldNames_float() const
{
  std::vector<std::string> names = CPointsMap::getPointFieldNames_float();
  for (const auto& f : m_float_fields) names.push_back(f.first);
  return names;
}
std::vector<std::string> CGenericPointsMap::getPointFieldNames_double() const
{
  std::vector<std::string> names = CPointsMap::getPointFieldNames_double();
  for (const auto& f : m_double_fields) names.push_back(f.first);
  return names;
}
std::vector<std::string> CGenericPointsMap::getPointFieldNames_uint16() const
{
  std::vector<std::string> names = CPointsMap::getPointFieldNames_uint16();
  for (const auto& f : m_uint16_fields) names.push_back(f.first);
  return names;
}
std::vector<std::string> CGenericPointsMap::getPointFieldNames_uint8() const
{
  std::vector<std::string> names = CPointsMap::getPointFieldNames_uint8();
  for (const auto& f : m_uint8_fields) names.push_back(f.first);
  return names;
}
std::vector<std::string> CGenericPointsMap::getPointFieldNames_uint32() const
{
  std::vector<std::string> names = CPointsMap::getPointFieldNames_uint32();
  for (const auto& f : m_uint32_fields) names.push_back(f.first);
  return names;
}

float CGenericPointsMap::getPointField_float(size_t index, const std::string& fieldName) const
{
  auto it = m_float_fields.find(fieldName);
  if (it == m_float_fields.end())
  {
    return CPointsMap::getPointField_float(index, fieldName);
  }
  ASSERT_LT_(index, it->second.size());
  return it->second[index];
}

double CGenericPointsMap::getPointField_double(size_t index, const std::string& fieldName) const
{
  auto it = m_double_fields.find(fieldName);
  if (it == m_double_fields.end())
  {
    return 0;
  }
  ASSERT_LT_(index, it->second.size());
  return it->second[index];
}

uint16_t CGenericPointsMap::getPointField_uint16(size_t index, const std::string& fieldName) const
{
  auto it = m_uint16_fields.find(fieldName);
  if (it == m_uint16_fields.end())
  {
    return 0;
  }
  ASSERT_LT_(index, it->second.size());
  return it->second[index];
}

uint8_t CGenericPointsMap::getPointField_uint8(size_t index, const std::string& fieldName) const
{
  auto it = m_uint8_fields.find(fieldName);
  if (it == m_uint8_fields.end())
  {
    return 0;
  }
  ASSERT_LT_(index, it->second.size());
  return it->second[index];
}

uint32_t CGenericPointsMap::getPointField_uint32(size_t index, const std::string& fieldName) const
{
  auto it = m_uint32_fields.find(fieldName);
  if (it == m_uint32_fields.end())
  {
    return 0;
  }
  ASSERT_LT_(index, it->second.size());
  return it->second[index];
}

void CGenericPointsMap::setPointField_float(size_t index, const std::string& fieldName, float value)
{
  auto it = m_float_fields.find(fieldName);
  if (it == m_float_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  ASSERT_LT_(index, it->second.size());
  it->second[index] = value;
}
void CGenericPointsMap::setPointField_double(
    size_t index, const std::string& fieldName, double value)
{
  auto it = m_double_fields.find(fieldName);
  if (it == m_double_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  ASSERT_LT_(index, it->second.size());
  it->second[index] = value;
}

void CGenericPointsMap::setPointField_uint16(
    size_t index, const std::string& fieldName, uint16_t value)
{
  auto it = m_uint16_fields.find(fieldName);
  if (it == m_uint16_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  ASSERT_LT_(index, it->second.size());
  it->second[index] = value;
}
void CGenericPointsMap::setPointField_uint8(
    size_t index, const std::string& fieldName, uint8_t value)
{
  auto it = m_uint8_fields.find(fieldName);
  if (it == m_uint8_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  ASSERT_LT_(index, it->second.size());
  it->second[index] = value;
}
void CGenericPointsMap::setPointField_uint32(
    size_t index, const std::string& fieldName, uint32_t value)
{
  auto it = m_uint32_fields.find(fieldName);
  if (it == m_uint32_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  ASSERT_LT_(index, it->second.size());
  it->second[index] = value;
}

void CGenericPointsMap::insertPointField_float(const std::string& fieldName, float value)
{
  auto it = m_float_fields.find(fieldName);
  if (it == m_float_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  auto& vec = it->second;
  if (vec.size() < m_x.size() - 1) vec.resize(m_x.size() - 1, 0);  // Pad
  ASSERT_EQUAL_(vec.size(), m_x.size() - 1);
  vec.push_back(value);
}

void CGenericPointsMap::insertPointField_double(const std::string& fieldName, double value)
{
  auto it = m_double_fields.find(fieldName);
  if (it == m_double_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  auto& vec = it->second;
  if (vec.size() < m_x.size() - 1) vec.resize(m_x.size() - 1, 0);  // Pad
  ASSERT_EQUAL_(vec.size(), m_x.size() - 1);
  vec.push_back(value);
}

void CGenericPointsMap::insertPointField_uint16(const std::string& fieldName, uint16_t value)
{
  auto it = m_uint16_fields.find(fieldName);
  if (it == m_uint16_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  auto& vec = it->second;
  if (vec.size() < m_x.size() - 1) vec.resize(m_x.size() - 1, 0);  // Pad
  ASSERT_EQUAL_(vec.size(), m_x.size() - 1);
  vec.push_back(value);
}

void CGenericPointsMap::insertPointField_uint8(const std::string& fieldName, uint8_t value)
{
  auto it = m_uint8_fields.find(fieldName);
  if (it == m_uint8_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  auto& vec = it->second;
  if (vec.size() < m_x.size() - 1) vec.resize(m_x.size() - 1, 0);  // Pad
  ASSERT_EQUAL_(vec.size(), m_x.size() - 1);
  vec.push_back(value);
}

void CGenericPointsMap::insertPointField_uint32(const std::string& fieldName, uint32_t value)
{
  auto it = m_uint32_fields.find(fieldName);
  if (it == m_uint32_fields.end())
  {
    THROW_EXCEPTION_FMT("Field '%s' is not registered.", fieldName.c_str());
  }
  auto& vec = it->second;
  if (vec.size() < m_x.size() - 1) vec.resize(m_x.size() - 1, 0);  // Pad
  ASSERT_EQUAL_(vec.size(), m_x.size() - 1);
  vec.push_back(value);
}

void CGenericPointsMap::reserveField_float(const std::string& fieldName, size_t n)
{
  auto it = m_float_fields.find(fieldName);
  ASSERT_(it != m_float_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
}
void CGenericPointsMap::reserveField_double(const std::string& fieldName, size_t n)
{
  auto it = m_double_fields.find(fieldName);
  ASSERT_(it != m_double_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
}
void CGenericPointsMap::reserveField_uint16(const std::string& fieldName, size_t n)
{
  auto it = m_uint16_fields.find(fieldName);
  ASSERT_(it != m_uint16_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
}
void CGenericPointsMap::reserveField_uint8(const std::string& fieldName, size_t n)
{
  auto it = m_uint8_fields.find(fieldName);
  ASSERT_(it != m_uint8_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
}
void CGenericPointsMap::reserveField_uint32(const std::string& fieldName, size_t n)
{
  auto it = m_uint32_fields.find(fieldName);
  ASSERT_(it != m_uint32_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
}

void CGenericPointsMap::resizeField_float(const std::string& fieldName, size_t n)
{
  auto it = m_float_fields.find(fieldName);
  ASSERT_(it != m_float_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
  it->second.resize(n, 0);
}
void CGenericPointsMap::resizeField_double(const std::string& fieldName, size_t n)
{
  auto it = m_double_fields.find(fieldName);
  ASSERT_(it != m_double_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
  it->second.resize(n, 0);
}
void CGenericPointsMap::resizeField_uint16(const std::string& fieldName, size_t n)
{
  auto it = m_uint16_fields.find(fieldName);
  ASSERT_(it != m_uint16_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
  it->second.resize(n, 0);
}
void CGenericPointsMap::resizeField_uint8(const std::string& fieldName, size_t n)
{
  auto it = m_uint8_fields.find(fieldName);
  ASSERT_(it != m_uint8_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
  it->second.resize(n, 0);
}
void CGenericPointsMap::resizeField_uint32(const std::string& fieldName, size_t n)
{
  auto it = m_uint32_fields.find(fieldName);
  ASSERT_(it != m_uint32_fields.end());
  it->second.reserve(applyReserveGrowthFactor(n, it->second.capacity()));
  it->second.resize(n, 0);
}

namespace mrpt::maps::detail
{
using mrpt::maps::CGenericPointsMap;

template <>
struct pointmap_traits<CGenericPointsMap>
{
  inline static void internal_loadFromRangeScan2D_init(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] CPointsMap::TLaserRange2DInsertContext& lric)
  {
  }
  inline static void internal_loadFromRangeScan2D_prepareOneRange(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] const float gx,
      [[maybe_unused]] const float gy,
      [[maybe_unused]] const float gz,
      [[maybe_unused]] CPointsMap::TLaserRange2DInsertContext& lric)
  {
  }
  inline static void internal_loadFromRangeScan2D_postPushBack(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] CPointsMap::TLaserRange2DInsertContext& lric)
  {
    // Nothing
  }

  inline static void internal_loadFromRangeScan3D_init(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] CPointsMap::TLaserRange3DInsertContext& lric)
  {
  }
  inline static void internal_loadFromRangeScan3D_prepareOneRange(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] const float gx,
      [[maybe_unused]] const float gy,
      [[maybe_unused]] const float gz,
      [[maybe_unused]] CPointsMap::TLaserRange3DInsertContext& lric)
  {
  }
  inline static void internal_loadFromRangeScan3D_postPushBack(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] CPointsMap::TLaserRange3DInsertContext& lric)
  {
    // Anything to do?
  }
  inline static void internal_loadFromRangeScan3D_postOneRange(
      [[maybe_unused]] CGenericPointsMap& me,
      [[maybe_unused]] CPointsMap::TLaserRange3DInsertContext& lric)
  {
  }
};
}  // namespace mrpt::maps::detail

void CGenericPointsMap::loadFromRangeScan(
    const CObservation2DRangeScan& rangeScan,
    const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  mrpt::maps::detail::loadFromRangeImpl<CGenericPointsMap>::templ_loadFromRangeScan(
      *this, rangeScan, robotPose);
  // Only X,Y,Z are filled in: give default values to the other fields of the new points.
  resize(size());
}

void CGenericPointsMap::loadFromRangeScan(
    const CObservation3DRangeScan& rangeScan,
    const std::optional<const mrpt::poses::CPose3D>& robotPose)
{
  mrpt::maps::detail::loadFromRangeImpl<CGenericPointsMap>::templ_loadFromRangeScan(
      *this, rangeScan, robotPose);
  // Only X,Y,Z are filled in: give default values to the other fields of the new points.
  resize(size());
}

// ====PLY files import & export virtual methods
void CGenericPointsMap::PLY_import_set_vertex_count(size_t N) { this->setSize(N); }

void CGenericPointsMap::PLY_import_set_vertex(
    size_t idx, const mrpt::math::TPoint3Df& pt, const TColorf* pt_color)
{
  this->setPointFast(idx, pt.x, pt.y, pt.z);
  if (pt_color)
  {
    // Register the R,G,B fields only if the file has colors:
    if (!hasColor_f())
    {
      for (const auto* f : {POINT_FIELD_COLOR_Rf, POINT_FIELD_COLOR_Gf, POINT_FIELD_COLOR_Bf})
      {
        if (!hasPointField(f))
        {
          registerField_float(f);
        }
      }
    }
    this->setPointField_float(idx, POINT_FIELD_COLOR_Rf, pt_color->R);
    this->setPointField_float(idx, POINT_FIELD_COLOR_Gf, pt_color->G);
    this->setPointField_float(idx, POINT_FIELD_COLOR_Bf, pt_color->B);
  }
}

void CGenericPointsMap::PLY_export_get_vertex(
    size_t idx, mrpt::math::TPoint3Df& pt, bool& pt_has_color, TColorf& pt_color) const
{
  pt.x = m_x[idx];
  pt.y = m_y[idx];
  pt.z = m_z[idx];

  pt_has_color = false;
  if (this->hasColor_f())
  {
    pt_has_color = true;
    pt_color.R = this->getPointField_float(idx, POINT_FIELD_COLOR_Rf);
    pt_color.G = this->getPointField_float(idx, POINT_FIELD_COLOR_Gf);
    pt_color.B = this->getPointField_float(idx, POINT_FIELD_COLOR_Bf);
  }
  else if (this->hasColor_u8())
  {
    pt_has_color = true;
    pt_color.R = mrpt::u8tof(this->getPointField_uint8(idx, POINT_FIELD_COLOR_Ru8));
    pt_color.G = mrpt::u8tof(this->getPointField_uint8(idx, POINT_FIELD_COLOR_Gu8));
    pt_color.B = mrpt::u8tof(this->getPointField_uint8(idx, POINT_FIELD_COLOR_Bu8));
  }
}
