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

#include <mrpt/core/config.h>  // MRPT_IS_BIG_ENDIAN
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/core/reverse_bytes.h>
#include <mrpt/serialization/CSchemeArchiveBase.h>
#include <mrpt/system/string_utils.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

/** Internal helpers to store numeric arrays in schema (JSON) archives as
 * base64 blobs, much smaller and faster than one JSON number per element.
 *
 * Each array is written as `{"dtype": "<f4", "base64": "..."}`, where dtype
 * uses NumPy notation for the little-endian element type, so in Python:
 * `np.frombuffer(base64.b64decode(d["base64"]), dtype=d["dtype"])`.
 */
namespace mrpt::obs::internal
{
template <typename T>
constexpr const char* schemaDType()
{
  if constexpr (std::is_same_v<T, float>)
  {
    return "<f4";
  }
  else if constexpr (std::is_same_v<T, double>)
  {
    return "<f8";
  }
  else if constexpr (std::is_same_v<T, int32_t>)
  {
    return "<i4";
  }
  else if constexpr (std::is_same_v<T, uint16_t>)
  {
    return "<u2";
  }
  else if constexpr (std::is_same_v<T, uint32_t>)
  {
    return "<u4";
  }
  else if constexpr (sizeof(T) == 1 && std::is_integral_v<T>)
  {
    return "u1";  // raw bytes (e.g. bool-like char flags)
  }
  else
  {
    static_assert(sizeof(T) == 0, "schemaDType(): unsupported element type");
    return "";
  }
}

/** Writes `v` into `entry` as {"dtype", "base64"} (little-endian elements). */
template <typename VECTOR>
void writeBase64Array(mrpt::serialization::CSchemeArchiveBase entry, const VECTOR& v)
{
  using T = typename VECTOR::value_type;
  std::vector<uint8_t> bytes(v.size() * sizeof(T));
  if (!v.empty())
  {
    std::memcpy(bytes.data(), v.data(), bytes.size());
  }
#if MRPT_IS_BIG_ENDIAN
  if constexpr (sizeof(T) > 1)
  {
    for (size_t i = 0; i < v.size(); i++)
    {
      T x;
      std::memcpy(&x, bytes.data() + i * sizeof(T), sizeof(T));
      mrpt::reverseBytesInPlace(x);
      std::memcpy(bytes.data() + i * sizeof(T), &x, sizeof(T));
    }
  }
#endif
  std::string b64;
  mrpt::system::encodeBase64(bytes, b64);
  // encodeBase64() wraps lines (MIME style); one line is better for JSON.
  b64.erase(std::remove(b64.begin(), b64.end(), '\n'), b64.end());

  entry["dtype"] = std::string(schemaDType<T>());
  entry["base64"] = b64;
}

/** Reads what writeBase64Array() wrote into `v`, resizing it. Throws if the
 * dtype does not match or the data is not a whole number of elements. */
template <typename VECTOR>
void readBase64Array(mrpt::serialization::CSchemeArchiveBase entry, VECTOR& v)
{
  using T = typename VECTOR::value_type;
  const auto dtype = static_cast<std::string>(entry["dtype"]);
  ASSERTMSG_(
      dtype == schemaDType<T>(),
      mrpt::format("base64 array: expected dtype `%s`, got `%s`", schemaDType<T>(), dtype.c_str()));

  std::vector<uint8_t> bytes;
  const bool decodedOk =
      mrpt::system::decodeBase64(static_cast<std::string>(entry["base64"]), bytes);
  ASSERTMSG_(decodedOk, "base64 array: invalid base64 data");
  ASSERTMSG_(
      bytes.size() % sizeof(T) == 0,
      mrpt::format(
          "base64 array: %zu bytes is not a whole number of `%s` elements", bytes.size(),
          dtype.c_str()));

  v.resize(bytes.size() / sizeof(T));
  if (!bytes.empty())
  {
    std::memcpy(v.data(), bytes.data(), bytes.size());
  }
#if MRPT_IS_BIG_ENDIAN
  if constexpr (sizeof(T) > 1)
  {
    for (auto& x : v)
    {
      mrpt::reverseBytesInPlace(x);
    }
  }
#endif
}

/** Writes matrix `m` as {"rows", "cols", "dtype", "base64"}, with the elements
 * in row-major order (in NumPy: `.reshape(rows, cols)`). */
template <typename MATRIX>
void writeBase64Matrix(mrpt::serialization::CSchemeArchiveBase entry, const MATRIX& m)
{
  using T = typename MATRIX::value_type;
  const auto nRows = static_cast<size_t>(m.rows());
  const auto nCols = static_cast<size_t>(m.cols());
  std::vector<T> v;
  v.reserve(nRows * nCols);
  for (size_t r = 0; r < nRows; r++)
  {
    for (size_t c = 0; c < nCols; c++)
    {
      v.push_back(m(r, c));
    }
  }
  entry["rows"] = static_cast<uint32_t>(nRows);
  entry["cols"] = static_cast<uint32_t>(nCols);
  writeBase64Array(std::move(entry), v);
}

/** Reads what writeBase64Matrix() wrote into `m`, resizing it. Throws if the
 * data does not hold exactly rows*cols elements. */
template <typename MATRIX>
void readBase64Matrix(mrpt::serialization::CSchemeArchiveBase entry, MATRIX& m)
{
  using T = typename MATRIX::value_type;
  const auto nRows = static_cast<size_t>(static_cast<uint32_t>(entry["rows"]));
  const auto nCols = static_cast<size_t>(static_cast<uint32_t>(entry["cols"]));
  std::vector<T> v;
  readBase64Array(std::move(entry), v);
  // 64-bit product: rows*cols must not wrap around on 32-bit platforms.
  ASSERTMSG_(
      static_cast<uint64_t>(v.size()) == static_cast<uint64_t>(nRows) * nCols,
      mrpt::format("base64 matrix: %zu elements for a %zux%zu matrix", v.size(), nRows, nCols));
  m.resize(nRows, nCols);
  for (size_t r = 0; r < nRows; r++)
  {
    for (size_t c = 0; c < nCols; c++)
    {
      m(r, c) = v[r * nCols + c];
    }
  }
}

}  // namespace mrpt::obs::internal
