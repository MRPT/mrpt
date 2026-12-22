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

#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/viz/CIrradianceVolume.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

using namespace mrpt::viz;

IMPLEMENTS_SERIALIZABLE(CIrradianceVolume, CSerializable, mrpt::viz)

namespace
{
constexpr size_t MAX_SIZE_PER_AXIS = 2048;  // Guaranteed for OpenGL 3D textures in most GPUs
constexpr uint64_t MAX_PROBES = uint64_t(1) << 28;

// Width of the transition between visible and hidden probes, in grid steps. The
// shader uses the same value.
constexpr float VISIBILITY_RAMP = 0.1f;

}  // namespace

void CIrradianceVolume::setGrid(
    const std::array<size_t, 3>& size, const mrpt::math::TPoint3Df& origin, float step)
{
  ASSERT_GT_(step, 0.0f);
  uint64_t count = 1;
  for (const size_t n : size)
  {
    ASSERT_GE_(n, 2U);
    ASSERT_LE_(n, MAX_SIZE_PER_AXIS);
    count *= n;
  }
  ASSERT_LE_(count, MAX_PROBES);

  m_size = size;
  m_origin = origin;
  m_step = step;
  m_probes.assign(static_cast<size_t>(count), Probe());
}

mrpt::math::TPoint3Df CIrradianceVolume::probePosition(size_t ix, size_t iy, size_t iz) const
{
  return m_origin + mrpt::math::TPoint3Df(
                        static_cast<float>(ix) * m_step, static_cast<float>(iy) * m_step,
                        static_cast<float>(iz) * m_step);
}

bool CIrradianceVolume::isClearCell(size_t ix, size_t iy, size_t iz) const
{
  const std::array<size_t, 3> cell = {ix, iy, iz};
  for (size_t axis = 0; axis < 3; axis++)
  {
    if (cell[axis] + 1 >= m_size[axis])
    {
      return false;
    }
  }
  for (size_t corner = 0; corner < 8; corner++)
  {
    const std::array<size_t, 3> upper = {corner & 1, (corner >> 1) & 1, (corner >> 2) & 1};
    const auto& p = probe(ix + upper[0], iy + upper[1], iz + upper[2]);
    if (!p.valid)
    {
      return false;
    }
    for (size_t axis = 0; axis < 3; axis++)
    {
      // Towards the opposite corner of the cell:
      if (p.freeDistance[2 * axis + upper[axis]] < m_step)
      {
        return false;
      }
    }
  }
  return true;
}

// Keep in sync with the shader irradiance-volume.f.glsl in mrpt_opengl
std::optional<mrpt::img::TColorf> CIrradianceVolume::lightAt(
    const mrpt::math::TPoint3Df& point,
    const mrpt::math::TVector3Df& surfaceNormal,
    const mrpt::math::TVector3Df& shadingNormal) const
{
  if (empty())
  {
    return {};
  }

  // The surface and the lookup points, in grid units:
  const auto surface = (point - m_origin) * (1.0f / m_step);
  auto lookup = surface + surfaceNormal * LOOKUP_OFFSET;

  std::array<size_t, 3> cell;
  for (size_t axis = 0; axis < 3; axis++)
  {
    const auto last = static_cast<float>(m_size[axis] - 1);
    if (!(lookup[axis] >= -0.5f && lookup[axis] <= last + 0.5f))
    {
      return {};
    }
    lookup[axis] = std::clamp(lookup[axis], 0.0f, last);
    cell[axis] = std::min(static_cast<size_t>(lookup[axis]), m_size[axis] - 2);
  }
  const bool clear = isClearCell(cell[0], cell[1], cell[2]);

  std::array<std::array<float, 4>, 3> light{};
  float sumWeights = 0;
  for (size_t corner = 0; corner < 8; corner++)
  {
    const std::array<size_t, 3> upper = {corner & 1, (corner >> 1) & 1, (corner >> 2) & 1};
    const auto& p = probe(cell[0] + upper[0], cell[1] + upper[1], cell[2] + upper[2]);
    if (!p.valid)
    {
      continue;
    }

    float weight = 1;
    float visibility = 1;
    float heightOverSurface = 0;
    for (size_t axis = 0; axis < 3; axis++)
    {
      const auto probeCoord = static_cast<float>(cell[axis] + upper[axis]);
      const float fromProbe = lookup[axis] - probeCoord;
      weight *= 1.0f - std::abs(fromProbe);

      heightOverSurface += (probeCoord - surface[axis]) * surfaceNormal[axis];

      // Rounded as in the GPU, which has 5 bits for each distance:
      const float free =
          std::floor(
              31.0f * std::clamp(p.freeDistance[2 * axis + upper[axis]] / m_step, 0.0f, 1.0f)) /
          31.0f;
      if (free < 1.0f)
      {
        visibility = std::min(
            visibility,
            std::clamp(0.5f - (std::abs(fromProbe) - free) / VISIBILITY_RAMP, 0.0f, 1.0f));
      }
    }
    if (!clear)
    {
      // Neither those behind the surface. If no probe is visible, use them all:
      visibility =
          std::min(visibility, std::clamp(1.0f + heightOverSurface / VISIBILITY_RAMP, 0.0f, 1.0f));
      weight *= std::max(visibility, 1e-6f);
    }

    sumWeights += weight;
    for (size_t ch = 0; ch < 3; ch++)
    {
      for (size_t i = 0; i < 4; i++)
      {
        light[ch][i] += weight * p.light[ch][i];
      }
    }
  }
  if (sumWeights <= 0)
  {
    return {};
  }

  std::array<float, 3> rgb;
  for (size_t ch = 0; ch < 3; ch++)
  {
    const auto& l = light[ch];
    rgb[ch] = std::max(
        0.0f, (l[0] + l[1] * shadingNormal.x + l[2] * shadingNormal.y + l[3] * shadingNormal.z) /
                  sumWeights);
  }
  return mrpt::img::TColorf(rgb[0], rgb[1], rgb[2]);
}

bool CIrradianceVolume::saveToFile(const std::string& fileName) const
{
  try
  {
    mrpt::io::CCompressedOutputStream f(fileName);
    mrpt::serialization::archiveFrom(f) << *this;
    return true;
  }
  catch (const std::exception& e)
  {
    std::cerr << "[mrpt::viz::CIrradianceVolume] Error saving '" << fileName << "': " << e.what()
              << "\n";
    return false;
  }
}

bool CIrradianceVolume::loadFromFile(const std::string& fileName)
{
  try
  {
    mrpt::io::CCompressedInputStream f(fileName);
    CIrradianceVolume volume;  // Keep the current one if the file is not valid
    mrpt::serialization::archiveFrom(f) >> volume;
    *this = std::move(volume);
    return true;
  }
  catch (const std::exception& e)
  {
    std::cerr << "[mrpt::viz::CIrradianceVolume] Error loading '" << fileName << "': " << e.what()
              << "\n";
    return false;
  }
}

uint8_t CIrradianceVolume::serializeGetVersion() const { return 0; }

void CIrradianceVolume::serializeTo(mrpt::serialization::CArchive& out) const
{
  for (const size_t n : m_size)
  {
    out.WriteAs<uint32_t>(n);
  }
  out << m_origin << m_step;
  for (const auto& p : m_probes)
  {
    for (const auto& channel : p.light)
    {
      out.WriteBufferFixEndianness(channel.data(), channel.size());
    }
    out.WriteBufferFixEndianness(p.freeDistance.data(), p.freeDistance.size());
    out << p.valid;
  }
}

void CIrradianceVolume::serializeFrom(mrpt::serialization::CArchive& in, uint8_t version)
{
  switch (version)
  {
    case 0:
    {
      std::array<size_t, 3> size;
      for (size_t& n : size)
      {
        n = in.ReadAs<uint32_t>();
      }
      mrpt::math::TPoint3Df origin;
      float step = 0;
      in >> origin >> step;

      *this = CIrradianceVolume();
      if (size == std::array<size_t, 3>{0, 0, 0})
      {
        break;
      }
      setGrid(size, origin, step);
      for (auto& p : m_probes)
      {
        for (auto& channel : p.light)
        {
          in.ReadBufferFixEndianness(channel.data(), channel.size());
        }
        in.ReadBufferFixEndianness(p.freeDistance.data(), p.freeDistance.size());
        in >> p.valid;
      }
    }
    break;
    default:
      MRPT_THROW_UNKNOWN_SERIALIZATION_VERSION(version);
  };
}
