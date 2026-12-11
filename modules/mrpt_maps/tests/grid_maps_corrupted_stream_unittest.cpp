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

// Grid maps whose serialized dimensions disagree with the stored cell count
// must be rejected on load, instead of leaving an object whose cell accessors
// index past the end of its buffer.

#include <gtest/gtest.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/maps/CGasConcentrationGridMap2D.h>
#include <mrpt/maps/CHeightGridMap2D.h>
#include <mrpt/maps/CHeightGridMap2D_MRF.h>
#include <mrpt/maps/COccupancyGridMap3D.h>
#include <mrpt/maps/CRandomFieldGridMap3D.h>
#include <mrpt/maps/CReflectivityGridMap2D.h>
#include <mrpt/maps/CWirelessPowerGridMap2D.h>
#include <mrpt/serialization/CArchive.h>

#include <cstdint>
#include <cstring>
#include <vector>

namespace
{
using bytes_t = std::vector<uint8_t>;

bytes_t serialize(const mrpt::serialization::CSerializable& obj)
{
  mrpt::io::CMemoryStream buf;
  auto arch = mrpt::serialization::archiveFrom(buf);
  arch << obj;
  const auto* p = static_cast<const uint8_t*>(buf.getRawBufferData());
  return bytes_t(p, p + buf.getTotalBytesCount());
}

bool loads(const bytes_t& data)
{
  mrpt::io::CMemoryStream buf;
  buf.assignMemoryNotOwn(data.data(), data.size());
  auto arch = mrpt::serialization::archiveFrom(buf);
  try
  {
    const auto obj = arch.ReadObject();
    return obj != nullptr;
  }
  catch (const std::exception&)
  {
    return false;
  }
}

// MRPT archives are little-endian:
bytes_t toBytes(const std::vector<uint32_t>& values)
{
  bytes_t out;
  for (const uint32_t v : values)
  {
    for (int i = 0; i < 4; i++)
    {
      out.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xff));
    }
  }
  return out;
}

// Replaces the (unique) sequence of grid dimensions in the stream.
bytes_t withDims(
    const bytes_t& data, const std::vector<uint32_t>& dims, const std::vector<uint32_t>& newDims)
{
  const bytes_t pattern = toBytes(dims);
  size_t found = 0;
  size_t pos = 0;
  for (size_t i = 0; i + pattern.size() <= data.size(); i++)
  {
    if (std::memcmp(&data[i], pattern.data(), pattern.size()) == 0)
    {
      found++;
      pos = i;
    }
  }
  EXPECT_EQ(found, 1u) << "Grid dimensions not uniquely located in the stream";

  bytes_t out = data;
  const bytes_t replacement = toBytes(newDims);
  std::memcpy(&out[pos], replacement.data(), replacement.size());
  return out;
}

template <class MAP>
void checkRejects2D(const MAP& map)
{
  const auto sx = static_cast<uint32_t>(map.getSizeX());
  const auto sy = static_cast<uint32_t>(map.getSizeY());
  const bytes_t data = serialize(map);
  ASSERT_TRUE(loads(data));

  // Dimensions larger than the stored cell count:
  EXPECT_FALSE(loads(withDims(data, {sx, sy}, {sx + 1, sy})));
  EXPECT_FALSE(loads(withDims(data, {sx, sy}, {512, 512})));
  // ...and smaller:
  EXPECT_FALSE(loads(withDims(data, {sx, sy}, {sx, sy - 1})));
}

template <class MAP>
void checkRejects3D(const MAP& map, const std::vector<uint32_t>& dims)
{
  const bytes_t data = serialize(map);
  ASSERT_TRUE(loads(data));

  EXPECT_FALSE(loads(withDims(data, dims, {dims[0] + 1, dims[1], dims[2]})));
  // Voxel count wraps around in size_t:
  EXPECT_FALSE(loads(withDims(data, dims, {1U << 21, 1U << 21, 1U << 22})));
  EXPECT_FALSE(loads(withDims(data, dims, {0xffffffff, 0xffffffff, 0xffffffff})));
}
}  // namespace

// Distinctive grid sizes, so the dimensions are found only once in the stream:
// 31x23 cells in 2D, 11x13x7 voxels in 3D.

TEST(GridMapsCorruptedStream, CHeightGridMap2D)
{
  checkRejects2D(mrpt::maps::CHeightGridMap2D(
      mrpt::maps::CHeightGridMap2D::mrSimpleAverage, 0, 3.1, 0, 2.3, 0.1));
}

TEST(GridMapsCorruptedStream, CHeightGridMap2D_MRF)
{
  checkRejects2D(mrpt::maps::CHeightGridMap2D_MRF(
      mrpt::maps::CHeightGridMap2D_MRF::mrGMRF_SD, 0, 3.1, 0, 2.3, 0.1,
      false /*run_first_map_estimation_now*/));
}

TEST(GridMapsCorruptedStream, CGasConcentrationGridMap2D)
{
  checkRejects2D(mrpt::maps::CGasConcentrationGridMap2D(
      mrpt::maps::CGasConcentrationGridMap2D::mrKalmanFilter, 0, 3.1f, 0, 2.3f, 0.1f));
}

TEST(GridMapsCorruptedStream, CWirelessPowerGridMap2D)
{
  checkRejects2D(mrpt::maps::CWirelessPowerGridMap2D(
      mrpt::maps::CWirelessPowerGridMap2D::mrKalmanFilter, 0, 3.1, 0, 2.3, 0.1));
}

TEST(GridMapsCorruptedStream, CReflectivityGridMap2D)
{
  checkRejects2D(mrpt::maps::CReflectivityGridMap2D(0, 3.1, 0, 2.3, 0.1));
}

TEST(GridMapsCorruptedStream, CRandomFieldGridMap3D)
{
  const mrpt::maps::CRandomFieldGridMap3D map(0, 5.5, 0, 6.5, 0, 3.5, 0.5);
  checkRejects3D(map, {11, 13, 7});
}

TEST(GridMapsCorruptedStream, COccupancyGridMap3D)
{
  const mrpt::maps::COccupancyGridMap3D map({0, 0, 0}, {5.5, 6.5, 3.5}, 0.5f);
  checkRejects3D(map, {11, 13, 7});
}
