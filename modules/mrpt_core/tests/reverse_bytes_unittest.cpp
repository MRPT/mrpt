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

#include <gtest/gtest.h>
#include <mrpt/core/bit_cast.h>
#include <mrpt/core/config.h>
#include <mrpt/core/reverse_bytes.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>

// Load data from constant file and check for exact match.
TEST(bits, reverseBytes)
{
  {
    uint8_t val = 0x88, val_r;
    const uint8_t val_r_ok = 0x88;

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    int8_t val = 0x66, val_r;
    const int8_t val_r_ok = 0x66;

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    uint16_t val = 0x1122, val_r;
    const uint16_t val_r_ok = 0x2211;

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    int16_t val = 0x1122, val_r;
    const int16_t val_r_ok = 0x2211;

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    uint32_t val = UINT32_C(0x11223344), val_r;
    const uint32_t val_r_ok = UINT32_C(0x44332211);

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    int32_t val = INT32_C(0x11223344), val_r;
    const int32_t val_r_ok = INT32_C(0x44332211);

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    uint64_t val = UINT64_C(0x1122334455667788), val_r;
    const uint64_t val_r_ok = UINT64_C(0x8877665544332211);

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    int64_t val = INT64_C(0x1122334455667766), val_r;
    const int64_t val_r_ok = INT64_C(0x6677665544332211);

    mrpt::reverseBytes(val, val_r);
    EXPECT_EQ(val_r, val_r_ok);
    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, val_r_ok);
  }
  {
    bool valTrue = true;
    bool valFalse = false;
    mrpt::reverseBytesInPlace(valTrue);
    mrpt::reverseBytesInPlace(valFalse);
    EXPECT_TRUE(valTrue);
    EXPECT_FALSE(valFalse);
  }
  {
    uint8_t val = UINT8_C(0xc1);

    mrpt::reverseBytesInPlace(val);
    EXPECT_EQ(val, 0xc1);
  }
  {
    // 1.0 == 0x3F800000
    float val = 1;
    const uint32_t val_r_ok = UINT32_C(0x803f);

    mrpt::reverseBytesInPlace(val);
    auto val_check = mrpt::bit_cast<uint32_t>(val);
    EXPECT_EQ(val_check, val_r_ok);
  }
  {
    // 1.0 == 0x3ff0000000000000
    double val = 1;
    const uint64_t val_r_ok = UINT32_C(0xf03f);

    mrpt::reverseBytesInPlace(val);
    auto val_check = mrpt::bit_cast<uint64_t>(val);
    EXPECT_EQ(val_check, val_r_ok);
  }
  {
    std::chrono::time_point<mrpt::Clock> t = mrpt::Clock::now();
    const auto t_org = t;
    mrpt::reverseBytesInPlace(t);
    EXPECT_NE(t, t_org);
    mrpt::reverseBytesInPlace(t);
    EXPECT_EQ(t, t_org);
  }
}

TEST(bits, reverseBytesLongDouble)
{
  // Compare raw bytes, since a value copy may not preserve padding bytes.
  std::array<unsigned char, sizeof(long double)> org_bytes{};
  for (size_t i = 0; i < org_bytes.size(); i++)
  {
    org_bytes[i] = static_cast<unsigned char>(i + 1);
  }
  long double val = 0;
  std::memcpy(&val, org_bytes.data(), sizeof(long double));

  mrpt::reverseBytesInPlace(val);

  // IBM double-double keeps its two doubles in place, byte-swapping each one.
  std::array<unsigned char, sizeof(long double)> expected_bytes = org_bytes;
  if constexpr (
      std::numeric_limits<long double>::digits == 106 && sizeof(long double) == 2 * sizeof(double))
  {
    std::reverse(expected_bytes.begin(), expected_bytes.begin() + sizeof(double));
    std::reverse(expected_bytes.begin() + sizeof(double), expected_bytes.end());
  }
  else
  {
    std::reverse(expected_bytes.begin(), expected_bytes.end());
  }

  std::array<unsigned char, sizeof(long double)> rev_bytes{};
  std::memcpy(rev_bytes.data(), &val, sizeof(long double));
  EXPECT_EQ(rev_bytes, expected_bytes);

  const long double org = 3.125L;
  long double val2 = org;
  mrpt::reverseBytesInPlace(val2);
  mrpt::reverseBytesInPlace(val2);
  EXPECT_EQ(val2, org);
}

// Fields of packed structs (as in sensor packets) may be misaligned, so they
// must be passed by value, not by reference:
#pragma pack(push, 1)
struct PackedField
{
  uint8_t header = 0;
  uint32_t value = 0;
};
#pragma pack(pop)

TEST(bits, toNativeEndiannessOfPackedField)
{
  // Little-endian bytes of 0x12345678, as stored in files and packets:
  const std::array<uint8_t, 4> le_bytes = {0x78, 0x56, 0x34, 0x12};
  uint32_t raw = 0;
  std::memcpy(&raw, le_bytes.data(), sizeof(raw));

  PackedField p;
  p.value = raw;
  EXPECT_EQ(mrpt::toNativeEndianness(p.value), uint32_t(0x12345678));
}
