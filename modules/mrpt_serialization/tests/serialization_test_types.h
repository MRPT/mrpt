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

#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CSerializable.h>
#include <mrpt/typemeta/TEnumType.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

/** Minimal serializable classes shared by this module's unit tests. */
namespace SerTestNS
{
/** Note the short class name: stripped of its namespace it is exactly 3 chars,
 * which keeps the hand-crafted pre-MRPT-0.5.5 stream headers in the tests
 * readable. */
class Foo : public mrpt::serialization::CSerializable
{
 public:
  uint32_t m_value{0};

  DEFINE_SERIALIZABLE(Foo, SerTestNS)
};

/** A second class, to check that class identities are enforced on reading. */
class Bar : public mrpt::serialization::CSerializable
{
 public:
  double m_value{0};

  DEFINE_SERIALIZABLE(Bar, SerTestNS)
};

/** A class that does support schema-based (JSON,...) serialization. */
class WithSchema : public mrpt::serialization::CSerializable
{
 public:
  int32_t m_int{0};
  std::string m_str;

  DEFINE_SERIALIZABLE(WithSchema, SerTestNS)
  DEFINE_SCHEMA_SERIALIZABLE()
};

enum class TestEnum : uint8_t
{
  First = 0,
  Second
};

/** Registers the classes above exactly once, whatever test runs first. */
void registerTestClasses();

}  // namespace SerTestNS

MRPT_ENUM_TYPE_BEGIN(SerTestNS::TestEnum)
MRPT_FILL_ENUM_MEMBER(SerTestNS::TestEnum, First);
MRPT_FILL_ENUM_MEMBER(SerTestNS::TestEnum, Second);
MRPT_ENUM_TYPE_END()

/** A read-only archive whose read() returns fewer bytes than requested if there
 * are no more, or more than `maxPerRead`, as archives of files or ports do. */
class ShortReadsArchive : public mrpt::serialization::CArchive
{
 public:
  explicit ShortReadsArchive(std::vector<uint8_t> data, size_t maxPerRead = SIZE_MAX) :
      m_data(std::move(data)), m_maxPerRead(maxPerRead)
  {
  }

 protected:
  size_t write(const void*, size_t) override { throw std::runtime_error("Read-only archive"); }
  size_t read(void* buf, size_t len) override
  {
    const size_t n = std::min({len, m_maxPerRead, m_data.size() - m_pos});
    std::copy_n(m_data.begin() + static_cast<std::ptrdiff_t>(m_pos), n, static_cast<uint8_t*>(buf));
    m_pos += n;
    return n;
  }

 private:
  std::vector<uint8_t> m_data;
  size_t m_maxPerRead;
  size_t m_pos = 0;
};
