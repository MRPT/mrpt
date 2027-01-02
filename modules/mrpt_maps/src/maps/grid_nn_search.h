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

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace mrpt::maps::internal
{
/** Query point or size of a grid, in cells. The center of cell (i,j,k) is at
 * (i+0.5, j+0.5, k+0.5). 2D grids have sz=1 and a query with z=0.5 */
template <typename T>
struct GridNNVector
{
  T x{}, y{}, z{};
};

struct GridNNCell
{
  int cx = 0, cy = 0, cz = 0;
  double distSqr = 0;  //!< From the query to the cell center, in cells

  bool operator<(const GridNNCell& o) const { return distSqr < o.distSqr; }
};

/** Finds the cells for which `isOccupied(cx,cy,cz)` is true that are closest to
 * a point, which may be outside of the grid. Used by the nn_*() methods of
 * occupancy grids.
 *
 * Cells are visited in square (2D) or cubic (3D) shells around the query. The
 * corners of one shell are farther away than the sides of the next ones, so the
 * search only ends when no cell left to visit can be closer than those found.
 *
 * \param maxCount Maximum number of cells to return.
 * \param maxDistSqr Ignore cells farther away than this, in squared cells.
 * \return Up to `maxCount` cells, sorted by ascending distance.
 */
template <typename IsOccupied>
std::vector<GridNNCell> gridNearestCells(
    const GridNNVector<double>& query,
    const GridNNVector<int>& size,
    const size_t maxCount,
    const double maxDistSqr,
    const IsOccupied& isOccupied)
{
  std::vector<GridNNCell> found;  // max-heap: the farthest cell goes first

  if (maxCount == 0 || size.x <= 0 || size.y <= 0 || size.z <= 0 || !std::isfinite(query.x) ||
      !std::isfinite(query.y) || !std::isfinite(query.z))
  {
    return found;
  }

  // Cell of the query point:
  const auto x0 = static_cast<int64_t>(std::floor(query.x));
  const auto y0 = static_cast<int64_t>(std::floor(query.y));
  const auto z0 = static_cast<int64_t>(std::floor(query.z));

  // First and last shells with cells inside the grid:
  const auto firstShell = [](int64_t c, int n) { return std::max<int64_t>({0, -c, c - (n - 1)}); };
  const auto lastShell = [](int64_t c, int n) { return std::max<int64_t>(c, (n - 1) - c); };

  const int64_t rFirst =
      std::max({firstShell(x0, size.x), firstShell(y0, size.y), firstShell(z0, size.z)});
  const int64_t rLast =
      std::max({lastShell(x0, size.x), lastShell(y0, size.y), lastShell(z0, size.z)});

  const auto visit = [&](int64_t x, int64_t y, int64_t z)
  {
    GridNNCell c;
    c.cx = static_cast<int>(x);
    c.cy = static_cast<int>(y);
    c.cz = static_cast<int>(z);
    if (!isOccupied(c.cx, c.cy, c.cz))
    {
      return;
    }
    const double dx = c.cx + 0.5 - query.x;
    const double dy = c.cy + 0.5 - query.y;
    const double dz = c.cz + 0.5 - query.z;
    c.distSqr = dx * dx + dy * dy + dz * dz;
    if (c.distSqr > maxDistSqr)
    {
      return;
    }
    if (found.size() == maxCount)
    {
      if (!(c < found.front()))
      {
        return;
      }
      std::pop_heap(found.begin(), found.end());
      found.pop_back();
    }
    found.push_back(c);
    std::push_heap(found.begin(), found.end());
  };

  for (int64_t r = rFirst; r <= rLast; r++)
  {
    // Centers of the cells in this shell, and in the next ones, are at least
    // this far away:
    const double minDist = std::max(0.0, static_cast<double>(r) - 0.5);
    const double minDistSqr = minDist * minDist;
    if (minDistSqr > maxDistSqr ||
        (found.size() == maxCount && found.front().distSqr <= minDistSqr))
    {
      break;
    }

    const int64_t xMin = std::max<int64_t>(0, x0 - r), xMax = std::min<int64_t>(size.x - 1, x0 + r);
    const int64_t yMin = std::max<int64_t>(0, y0 - r), yMax = std::min<int64_t>(size.y - 1, y0 + r);
    const int64_t zMin = std::max<int64_t>(0, z0 - r), zMax = std::min<int64_t>(size.z - 1, z0 + r);

    for (int64_t z = zMin; z <= zMax; z++)
    {
      for (int64_t y = yMin; y <= yMax; y++)
      {
        if (std::abs(z - z0) == r || std::abs(y - y0) == r)
        {
          // The whole row is part of the shell:
          for (int64_t x = xMin; x <= xMax; x++)
          {
            visit(x, y, z);
          }
        }
        else
        {
          // Only its two ends, if they are inside the grid:
          if (x0 - r >= 0)
          {
            visit(x0 - r, y, z);
          }
          if (x0 + r < size.x)
          {
            visit(x0 + r, y, z);
          }
        }
      }
    }
  }

  std::sort_heap(found.begin(), found.end());
  return found;
}

}  // namespace mrpt::maps::internal
