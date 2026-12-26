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

#include <mrpt/img/TColor.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/serialization/CSerializable.h>

#include <array>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace mrpt::viz
{
/** Precomputed ("baked") indirect light of a static scene: a regular 3D grid of
 * probes, each one with the light arriving from all directions.
 *
 * If assigned to TLightParameters::irradiance_volume, it replaces the constant
 * ambient light of lit triangles inside the volume, giving light which falls
 * off away from the windows, bounces between walls, etc. It does not include
 * the light sources in TLightParameters::lights, whose direct light is added by
 * the renderer as usual: a volume should only hold their bounces.
 *
 * Light does not go through thin walls, even if both sides are within the same
 * grid cell: each probe has the free distance along the axes, and it does not
 * light points farther than that. This is exact for axis-aligned walls, and an
 * approximation for others. Limitations, to choose the grid step:
 * - Walls must be thicker than 5% of the step.
 * - Places without any probe in sight, e.g. closed cupboards or gaps smaller than
 *   the step, get the light of all the closest probes, even through walls.
 *
 * Light is static: moving objects receive it, but do not change it.
 *
 * \sa TLightParameters
 * \ingroup mrpt_viz_grp
 */
class CIrradianceVolume : public mrpt::serialization::CSerializable
{
  DEFINE_SERIALIZABLE(CIrradianceVolume, mrpt::viz)

 public:
  CIrradianceVolume() = default;

  /** The light arriving at one point of the grid */
  struct Probe
  {
    /** For each color channel (R,G,B), the coefficients (L0, Lx, Ly, Lz) of the
     * light on a surface with unit normal n, max(0, L0 + Lx*n.x + Ly*n.y + Lz*n.z),
     * as irradiance/pi: that is, the brightness that a white diffuse surface
     * would have. It is linear, and it can be greater than 1. */
    std::array<std::array<float, 4>, 3> light{};

    /** Free distance [meters] towards +X, -X, +Y, -Y, +Z, -Z. Only values
     * smaller than the grid step matter. */
    std::array<float, 6> freeDistance = {FAR_AWAY, FAR_AWAY, FAR_AWAY,
                                         FAR_AWAY, FAR_AWAY, FAR_AWAY};

    /** False for probes inside of solid objects, which are ignored */
    bool valid = true;
  };

  /** A distance greater than any grid step */
  static constexpr float FAR_AWAY = std::numeric_limits<float>::max();

  /** Sets the size of the grid, and all probes to their default (no light).
   * \param size Number of probes along X, Y, Z. At least 2 in each one.
   * \param origin Coordinates of the first probe, in the world frame.
   * \param step Distance between probes [meters].
   */
  void setGrid(const std::array<size_t, 3>& size, const mrpt::math::TPoint3Df& origin, float step);

  /** Number of probes along X, Y, Z. All zeros if setGrid() was not called. */
  [[nodiscard]] const std::array<size_t, 3>& size() const { return m_size; }
  [[nodiscard]] const mrpt::math::TPoint3Df& origin() const { return m_origin; }
  [[nodiscard]] float step() const { return m_step; }
  [[nodiscard]] bool empty() const { return m_probes.empty(); }

  /** All probes. X indices change first, then Y, then Z. */
  [[nodiscard]] const std::vector<Probe>& probes() const { return m_probes; }

  [[nodiscard]] Probe& probe(size_t ix, size_t iy, size_t iz)
  {
    return m_probes[probeIndex(ix, iy, iz)];
  }
  [[nodiscard]] const Probe& probe(size_t ix, size_t iy, size_t iz) const
  {
    return m_probes[probeIndex(ix, iy, iz)];
  }
  [[nodiscard]] mrpt::math::TPoint3Df probePosition(size_t ix, size_t iy, size_t iz) const;

  /** True if nothing hides any of the 8 probes of a grid cell from any point in
   * it, that is, if the light can be interpolated without further checks. The
   * indices are those of the first probe of the cell. */
  [[nodiscard]] bool isClearCell(size_t ix, size_t iy, size_t iz) const;

  /** Light on a point of a surface, as irradiance/pi (see Probe::light). It is
   * evaluated in the same way as the renderer does.
   * \param point The point on the surface.
   * \param surfaceNormal Unit normal of the surface.
   * \param shadingNormal Unit normal to evaluate the light for: normally the same
   *        one, except for normal maps.
   * \return Nothing if the point is out of the volume, or if there are only
   *         solid objects around it.
   */
  [[nodiscard]] std::optional<mrpt::img::TColorf> lightAt(
      const mrpt::math::TPoint3Df& point,
      const mrpt::math::TVector3Df& surfaceNormal,
      const mrpt::math::TVector3Df& shadingNormal) const;

  /** \overload */
  [[nodiscard]] std::optional<mrpt::img::TColorf> lightAt(
      const mrpt::math::TPoint3Df& point, const mrpt::math::TVector3Df& surfaceNormal) const
  {
    return lightAt(point, surfaceNormal, surfaceNormal);
  }

  /** Light is looked up at this distance in front of the surface, in grid
   * steps. */
  static constexpr float LOOKUP_OFFSET = 0.5f;

  /** Saves to a compressed binary file, with any extension.
   * \return false on any I/O error. */
  bool saveToFile(const std::string& fileName) const;

  /** Loads from a file written with saveToFile().
   * \return false on any I/O or format error; the volume does not change then. */
  bool loadFromFile(const std::string& fileName);

 private:
  std::array<size_t, 3> m_size = {0, 0, 0};
  mrpt::math::TPoint3Df m_origin{0, 0, 0};
  float m_step = 0;
  std::vector<Probe> m_probes;

  [[nodiscard]] size_t probeIndex(size_t ix, size_t iy, size_t iz) const
  {
    return ix + m_size[0] * (iy + m_size[1] * iz);
  }
};

}  // namespace mrpt::viz
