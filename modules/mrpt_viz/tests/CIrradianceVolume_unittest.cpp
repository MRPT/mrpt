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
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/math/TBoundingBox.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CIrradianceVolume.h>
#include <mrpt/viz/TLightParameters.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <vector>

using mrpt::math::TBoundingBoxf;
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3Df;
using mrpt::viz::CIrradianceVolume;

namespace
{
constexpr float BRIGHT = 1.0f;
constexpr float DARK = 0.02f;

/** Fills the free distances and the valid flags of all probes */
void findFreeDistances(CIrradianceVolume& vol, const std::vector<TBoundingBoxf>& solids)
{
  const auto [nx, ny, nz] = vol.size();
  for (size_t iz = 0; iz < nz; iz++)
  {
    for (size_t iy = 0; iy < ny; iy++)
    {
      for (size_t ix = 0; ix < nx; ix++)
      {
        const auto p = vol.probePosition(ix, iy, iz);
        auto& probe = vol.probe(ix, iy, iz);
        for (const auto& box : solids)
        {
          int numAxesWithin = 0;
          size_t otherAxis = 0;
          for (size_t axis = 0; axis < 3; axis++)
          {
            if (p[axis] >= box.min[axis] && p[axis] <= box.max[axis])
            {
              numAxesWithin++;
            }
            else
            {
              otherAxis = axis;
            }
          }
          if (numAxesWithin == 3)
          {
            probe.valid = false;
          }
          else if (numAxesWithin == 2)
          {
            const bool towardsMax = box.min[otherAxis] > p[otherAxis];
            const float d =
                towardsMax ? box.min[otherAxis] - p[otherAxis] : p[otherAxis] - box.max[otherAxis];
            auto& free = probe.freeDistance[2 * otherAxis + (towardsMax ? 0 : 1)];
            free = std::min(free, d);
          }
        }
      }
    }
  }
}

/** A bright room (x<0), and a dark one behind a wall, both 2.5 m high */
struct TwoRooms
{
  explicit TwoRooms(float thickness, const TPoint3Df& gridOffset, bool withFreeDistances = true) :
      wall(thickness)
  {
    volume.setGrid({32, 25, 21}, TPoint3Df(-2.4f, -1.8f, -0.3f) + gridOffset, 0.15f);
    const float far = 5.0f;
    if (withFreeDistances)
    {
      findFreeDistances(
          volume, {
                      {   {0, -far, -far},  {wall, far, far}}, // between both rooms
                      {{-far, -far, -far},     {far, far, 0}}, // floor
                      {{-far, -far, 2.5f},   {far, far, far}}, // ceiling
                      {{-far, -far, -far}, {far, -1.5f, far}}, // sides
                      {{-far, 1.5f, -far},   {far, far, far}},
      });
    }
    const auto [nx, ny, nz] = volume.size();
    for (size_t iz = 0; iz < nz; iz++)
    {
      for (size_t iy = 0; iy < ny; iy++)
      {
        for (size_t ix = 0; ix < nx; ix++)
        {
          const float light = volume.probePosition(ix, iy, iz).x < 0.5f * wall ? BRIGHT : DARK;
          for (auto& channel : volume.probe(ix, iy, iz).light)
          {
            channel = {light, 0, 0, 0};
          }
        }
      }
    }
  }

  /** The largest and smallest light on the surfaces of a room, up to 0.6 m from
   * the wall between them */
  [[nodiscard]] std::pair<float, float> lightRange(bool darkRoom) const
  {
    std::vector<std::pair<TPoint3Df, TVector3Df>> points;
    // Not exactly at the lines between walls, where numerical errors decide
    // the side:
    const float eps = 1e-3f;
    const float dirX = darkRoom ? 1.0f : -1.0f;
    const float wallX = darkRoom ? wall : 0;
    for (int i = 0; i <= 60; i++)
    {
      const float a = static_cast<float>(i) / 60.0f;
      const float x = wallX + dirX * (eps + 0.6f * a);
      for (int j = 0; j <= 60; j++)
      {
        const float b = static_cast<float>(j) / 60.0f;
        const float y = -1.5f + eps + (3.0f - 2 * eps) * b;
        const float z = eps + (2.5f - 2 * eps) * b;
        points.emplace_back(TPoint3Df(x, y, 0), TVector3Df(0, 0, 1));
        points.emplace_back(TPoint3Df(x, y, 2.5f), TVector3Df(0, 0, -1));
        points.emplace_back(TPoint3Df(x, -1.5f, z), TVector3Df(0, 1, 0));
        points.emplace_back(TPoint3Df(x, 1.5f, z), TVector3Df(0, -1, 0));
        points.emplace_back(
            TPoint3Df(wallX, y, eps + (2.5f - 2 * eps) * a), TVector3Df(dirX, 0, 0));
      }
    }
    std::pair<float, float> range = {1e6f, -1e6f};
    for (const auto& [p, n] : points)
    {
      const auto l = volume.lightAt(p, n);
      EXPECT_TRUE(l.has_value()) << p << n;
      if (l)
      {
        range.first = std::min(range.first, l->R);
        range.second = std::max(range.second, l->R);
      }
    }
    return range;
  }

  CIrradianceVolume volume;
  float wall;
};

}  // namespace

TEST(CIrradianceVolume, NoLightLeaksThroughThinWalls)
{
  // For any position of the grid with respect to the walls:
  for (const float thickness : {0.10f, 0.02f})
  {
    for (int i = 0; i < 27; i++)
    {
      const TPoint3Df offset(
          0.05f * static_cast<float>(i % 3) + 0.013f, 0.05f * static_cast<float>((i / 3) % 3),
          0.05f * static_cast<float>(i / 9));
      const TwoRooms rooms(thickness, offset);
      EXPECT_NEAR(rooms.lightRange(true).second, DARK, 0.002f) << thickness << offset;
      EXPECT_NEAR(rooms.lightRange(false).first, BRIGHT, 0.002f) << thickness << offset;
    }
  }

  // The same without the data on the walls, to ensure that this test works:
  const TwoRooms leaky(0.10f, {0.05f, 0, 0}, false);
  EXPECT_GT(leaky.lightRange(true).second, DARK + 0.1f);
}

TEST(CIrradianceVolume, NoStepsNextToCellsWithWalls)
{
  // A floor, wherever it is with respect to the lowest probes:
  const float step = 0.5f;
  for (const float height : {0.0f, 0.01f, 0.025f, 0.04f, 0.1f, 0.3f})
  {
    CIrradianceVolume vol;
    vol.setGrid({4, 4, 4}, {0, 0, height}, step);
    for (size_t i = 0; i < vol.probes().size(); i++)
    {
      auto& p = vol.probe(i, 0, 0);
      const auto iz = static_cast<float>(i / 16);
      p.light[0] = {1.0f + 0.4f * iz, 0, 0, 0};
      p.freeDistance[5] = height + step * iz;
    }
    // And a wall in one of the cells:
    vol.probe(2, 1, 0).freeDistance[0] = 0.3f;
    EXPECT_TRUE(vol.isClearCell(1, 1, 0));
    EXPECT_FALSE(vol.isClearCell(2, 1, 0));
    const auto before = vol.lightAt({2 * step - 1e-3f, 0.7f, 0}, {0, 0, 1});
    const auto after = vol.lightAt({2 * step + 1e-3f, 0.7f, 0}, {0, 0, 1});
    ASSERT_TRUE(before.has_value() && after.has_value());
    EXPECT_NEAR(before->R, after->R, 0.01f) << "height=" << height;
  }
}

TEST(CIrradianceVolume, InterpolatesInOpenSpace)
{
  CIrradianceVolume vol;
  EXPECT_TRUE(vol.empty());
  EXPECT_FALSE(vol.lightAt({0, 0, 0}, {0, 0, 1}).has_value());

  vol.setGrid({4, 5, 6}, {1, 2, 3}, 0.5f);
  EXPECT_EQ(vol.probes().size(), 4U * 5U * 6U);
  EXPECT_EQ(vol.probePosition(1, 2, 3), TPoint3Df(1.5f, 3.0f, 4.5f));
  for (size_t iz = 0; iz < 6; iz++)
  {
    for (size_t iy = 0; iy < 5; iy++)
    {
      for (size_t ix = 0; ix < 4; ix++)
      {
        // Light that changes linearly with X, and in green only from above:
        auto& p = vol.probe(ix, iy, iz);
        p.light[0] = {vol.probePosition(ix, iy, iz).x, 0, 0, 0};
        p.light[1] = {0.5f, 0, 0, 0.5f};
      }
    }
  }
  EXPECT_TRUE(vol.isClearCell(0, 0, 0));
  EXPECT_FALSE(vol.isClearCell(3, 0, 0));  // there is no such cell

  const auto up = vol.lightAt({1.7f, 3.1f, 4.2f}, {0, 0, 1});
  ASSERT_TRUE(up.has_value());
  EXPECT_NEAR(up->R, 1.7f, 1e-4f);
  EXPECT_NEAR(up->G, 1.0f, 1e-4f);
  EXPECT_NEAR(up->B, 0.0f, 1e-4f);
  EXPECT_NEAR(vol.lightAt({1.7f, 3.1f, 4.2f}, {0, 0, -1})->G, 0.0f, 1e-4f);
  EXPECT_NEAR(vol.lightAt({1.7f, 3.1f, 4.2f}, {0, 0, 1}, {1, 0, 0})->G, 0.5f, 1e-4f);

  EXPECT_FALSE(vol.lightAt({3.0f, 3, 4}, {0, 0, 1}).has_value());
  EXPECT_FALSE(vol.lightAt({2, 3, 7}, {0, 0, 1}).has_value());

  // Solid objects all around:
  for (size_t i = 0; i < 8; i++)
  {
    vol.probe(i & 1, (i >> 1) & 1, i >> 2).valid = false;
  }
  EXPECT_FALSE(vol.isClearCell(0, 0, 0));
  EXPECT_FALSE(vol.lightAt({1.2f, 2.2f, 3.0f}, {0, 0, 1}).has_value());
}

TEST(CIrradianceVolume, RejectsInvalidGrids)
{
  CIrradianceVolume vol;
  EXPECT_THROW(vol.setGrid({1, 5, 5}, {0, 0, 0}, 0.1f), std::exception);
  EXPECT_THROW(vol.setGrid({5, 5, 5}, {0, 0, 0}, 0.0f), std::exception);
  EXPECT_THROW(vol.setGrid({5, 5, 100000}, {0, 0, 0}, 0.1f), std::exception);
}

TEST(CIrradianceVolume, Serialization)
{
  const auto vol = std::make_shared<CIrradianceVolume>(TwoRooms(0.10f, {0, 0, 0}).volume);

  const auto expectEqual = [&vol](const CIrradianceVolume& other)
  {
    EXPECT_EQ(other.size(), vol->size());
    EXPECT_EQ(other.origin(), vol->origin());
    EXPECT_EQ(other.step(), vol->step());
    ASSERT_EQ(other.probes().size(), vol->probes().size());
    for (size_t i = 0; i < other.probes().size(); i++)
    {
      ASSERT_EQ(other.probes()[i].light, vol->probes()[i].light);
      ASSERT_EQ(other.probes()[i].freeDistance, vol->probes()[i].freeDistance);
      ASSERT_EQ(other.probes()[i].valid, vol->probes()[i].valid);
    }
  };

  // As part of the light parameters, with and without a volume:
  for (const bool withVolume : {true, false})
  {
    mrpt::viz::TLightParameters lp;
    if (withVolume)
    {
      lp.irradiance_volume = vol;
    }
    mrpt::io::CMemoryStream buf;
    auto arch = mrpt::serialization::archiveFrom(buf);
    arch << lp;
    buf.Seek(0);

    mrpt::viz::TLightParameters lp2;
    lp2.irradiance_volume = std::make_shared<CIrradianceVolume>();  // must be overwritten
    arch >> lp2;
    ASSERT_EQ(lp2.irradiance_volume != nullptr, withVolume);
    if (withVolume)
    {
      expectEqual(*lp2.irradiance_volume);
    }
  }

  // And in files:
  const auto file = mrpt::system::getTempFileName();
  ASSERT_TRUE(vol->saveToFile(file));
  CIrradianceVolume fromFile;
  EXPECT_TRUE(fromFile.loadFromFile(file));
  expectEqual(fromFile);

  // Invalid files do not change the volume:
  std::filesystem::resize_file(file, std::filesystem::file_size(file) / 2);
  EXPECT_FALSE(fromFile.loadFromFile(file));
  expectEqual(fromFile);
  mrpt::system::deleteFile(file);
  EXPECT_FALSE(fromFile.loadFromFile(file));
  expectEqual(fromFile);
}
