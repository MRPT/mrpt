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

#include <mrpt/core/exceptions.h>
#include <mrpt/core/round.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace mrpt::containers
{
namespace internal
{
// Aux class.
struct dynamic_grid_txt_saver
{
  dynamic_grid_txt_saver() = default;
  virtual ~dynamic_grid_txt_saver() = default;

  [[nodiscard]] bool saveToTextFile(const std::string& fileName) const;
  [[nodiscard]] virtual unsigned int getSizeX() const = 0;
  [[nodiscard]] virtual unsigned int getSizeY() const = 0;
  [[nodiscard]] virtual float getCellAsFloat(unsigned int cx, unsigned int cy) const = 0;
};
}  // namespace internal

/** A 2D grid of dynamic size which stores any kind of data at each cell.
 * \tparam T The type of each cell in the 2D grid.
 * \ingroup mrpt_containers_grp
 */
template <class T>
class CDynamicGrid
{
 public:
  using grid_data_t = std::vector<T>;
  using iterator = typename grid_data_t::iterator;
  using const_iterator = typename grid_data_t::const_iterator;

  /** Constructor */
  CDynamicGrid(
      double x_min = -10.,
      double x_max = 10.,
      double y_min = -10.,
      double y_max = 10.,
      double resolution = 0.1)
  {
    setSize(x_min, x_max, y_min, y_max, resolution);
  }

  /** Destructor */
  virtual ~CDynamicGrid() = default;
  /** Changes the size of the grid, ERASING all previous contents.
   * If \a fill_value is left as nullptr, the contents of cells may be
   * undefined (some will remain with
   *  their old values, the new ones will have the default cell value, but
   * the location of old values
   *  may change wrt their old places).
   * If \a fill_value is not nullptr, it is assured that all cells will have
   * a copy of that value after resizing.
   * \sa resize, fill
   */
  void setSize(
      const double x_min,
      const double x_max,
      const double y_min,
      const double y_max,
      const double resolution,
      const T* fill_value = nullptr)
  {
    // Adjust sizes to adapt them to full sized cells according to the
    // resolution:
    m_x_min = resolution * round(x_min / resolution);
    m_y_min = resolution * round(y_min / resolution);
    m_x_max = resolution * round(x_max / resolution);
    m_y_max = resolution * round(y_max / resolution);

    // Res:
    m_resolution = resolution;

    // Now the number of cells should be integers:
    m_size_x = static_cast<std::size_t>(round((m_x_max - m_x_min) / m_resolution));
    m_size_y = static_cast<std::size_t>(round((m_y_max - m_y_min) / m_resolution));

    // Cells memory:
    if (fill_value)
    {
      m_map.assign(m_size_x * m_size_y, *fill_value);
    }
    else
    {
      m_map.resize(m_size_x * m_size_y);
    }
  }

  /** Erase the contents of all the cells. */
  void clear()
  {
    m_map.clear();
    m_map.resize(m_size_x * m_size_y);
  }

  /** Fills all the cells with the same value
   */
  void fill(const T& value)
  {
    for (auto it = m_map.begin(); it != m_map.end(); ++it)
    {
      *it = value;
    }
  }

  /** Changes the size of the grid, maintaining previous contents.
   * \sa setSize
   */
  virtual void resize(
      double new_x_min,
      double new_x_max,
      double new_y_min,
      double new_y_max,
      const T& defaultValueNewCells,
      double additionalMarginMeters = 2.0)
  {
    // Is resize really necessary?
    if (new_x_min >= m_x_min && new_y_min >= m_y_min && new_x_max <= m_x_max &&
        new_y_max <= m_y_max)
    {
      return;
    }

    if (new_x_min > m_x_min)
    {
      new_x_min = m_x_min;
    }
    if (new_x_max < m_x_max)
    {
      new_x_max = m_x_max;
    }
    if (new_y_min > m_y_min)
    {
      new_y_min = m_y_min;
    }
    if (new_y_max < m_y_max)
    {
      new_y_max = m_y_max;
    }

    // Additional margin:
    if (additionalMarginMeters > 0)
    {
      if (new_x_min < m_x_min)
      {
        new_x_min = floor(new_x_min - additionalMarginMeters);
      }
      if (new_x_max > m_x_max)
      {
        new_x_max = ceil(new_x_max + additionalMarginMeters);
      }
      if (new_y_min < m_y_min)
      {
        new_y_min = floor(new_y_min - additionalMarginMeters);
      }
      if (new_y_max > m_y_max)
      {
        new_y_max = ceil(new_y_max + additionalMarginMeters);
      }
    }

    // Adjust sizes to adapt them to full sized cells according to the
    // resolution:
    if (fabs(new_x_min / m_resolution - round(new_x_min / m_resolution)) > 0.05)
    {
      new_x_min = m_resolution * round(new_x_min / m_resolution);
    }
    if (fabs(new_y_min / m_resolution - round(new_y_min / m_resolution)) > 0.05)
    {
      new_y_min = m_resolution * round(new_y_min / m_resolution);
    }
    if (fabs(new_x_max / m_resolution - round(new_x_max / m_resolution)) > 0.05)
    {
      new_x_max = m_resolution * round(new_x_max / m_resolution);
    }
    if (fabs(new_y_max / m_resolution - round(new_y_max / m_resolution)) > 0.05)
    {
      new_y_max = m_resolution * round(new_y_max / m_resolution);
    }

    // Change the map size: Extensions at each side:
    const auto extra_x_left = static_cast<std::size_t>(round((m_x_min - new_x_min) / m_resolution));
    const auto extra_y_top = static_cast<std::size_t>(round((m_y_min - new_y_min) / m_resolution));

    const auto new_size_x = static_cast<std::size_t>(round((new_x_max - new_x_min) / m_resolution));
    const auto new_size_y = static_cast<std::size_t>(round((new_y_max - new_y_min) / m_resolution));

    // Reserve new memory:
    grid_data_t new_map;
    new_map.resize(new_size_x * new_size_y, defaultValueNewCells);

    // Copy previous rows:
    iterator itSrc;
    iterator itDst;
    for (std::size_t y = 0; y < m_size_y; y++)
    {
      const auto idxSrc = static_cast<typename std::vector<T>::difference_type>(y * m_size_x);
      const auto idxDst = static_cast<typename std::vector<T>::difference_type>(
          extra_x_left + (y + extra_y_top) * new_size_x);

      std::size_t x = 0;
      for (x = 0, itSrc = (m_map.begin() + idxSrc), itDst = (new_map.begin() + idxDst);
           x < m_size_x; ++x, ++itSrc, ++itDst)
      {
        *itDst = *itSrc;
      }
    }

    // Update the new map limits:
    m_x_min = new_x_min;
    m_x_max = new_x_max;
    m_y_min = new_y_min;
    m_y_max = new_y_max;

    m_size_x = new_size_x;
    m_size_y = new_size_y;

    // Keep the new map only:
    m_map.swap(new_map);
  }

  /** Returns a pointer to the contents of a cell given by its coordinates, or
   * nullptr if it is out of the map extensions.
   */
  T* cellByPos(double x, double y)
  {
    const int cx = x2idx(x);
    const int cy = y2idx(y);
    if (cx < 0 || cx >= static_cast<int>(m_size_x))
    {
      return nullptr;
    }
    if (cy < 0 || cy >= static_cast<int>(m_size_y))
    {
      return nullptr;
    }
    return &m_map[static_cast<size_t>(cx) + static_cast<size_t>(cy) * m_size_x];
  }
  /** \overload */
  const T* cellByPos(double x, double y) const
  {
    const int cx = x2idx(x);
    const int cy = y2idx(y);
    if (cx < 0 || cx >= static_cast<int>(m_size_x))
    {
      return nullptr;
    }
    if (cy < 0 || cy >= static_cast<int>(m_size_y))
    {
      return nullptr;
    }
    return &m_map[static_cast<size_t>(cx) + static_cast<size_t>(cy) * m_size_x];
  }

  /** Returns a pointer to the contents of a cell given by its cell indexes,
   * or nullptr if it is out of the map extensions.
   */
  T* cellByIndex(unsigned int cx, unsigned int cy)
  {
    if (cx >= m_size_x || cy >= m_size_y)
    {
      return nullptr;
    }
    return &m_map[cx + cy * m_size_x];
  }

  /** Returns a pointer to the contents of a cell given by its cell indexes,
   * or nullptr if it is out of the map extensions.
   */
  const T* cellByIndex(unsigned int cx, unsigned int cy) const
  {
    if (cx >= m_size_x || cy >= m_size_y)
    {
      return nullptr;
    }
    return &m_map[cx + cy * m_size_x];
  }

  /** Returns the horizontal size of grid map in cells count */
  [[nodiscard]] size_t getSizeX() const { return m_size_x; }
  /** Returns the vertical size of grid map in cells count */
  [[nodiscard]] size_t getSizeY() const { return m_size_y; }
  /** Returns the "x" coordinate of left side of grid map */
  [[nodiscard]] double getXMin() const { return m_x_min; }
  /** Returns the "x" coordinate of right side of grid map */
  [[nodiscard]] double getXMax() const { return m_x_max; }
  /** Returns the "y" coordinate of top side of grid map */
  [[nodiscard]] double getYMin() const { return m_y_min; }
  /** Returns the "y" coordinate of bottom side of grid map */
  [[nodiscard]] double getYMax() const { return m_y_max; }
  /** Returns the resolution of the grid map */
  [[nodiscard]] double getResolution() const { return m_resolution; }
  /** Transform a coordinate values into cell indexes */
  [[nodiscard]] int x2idx(double x) const { return static_cast<int>((x - m_x_min) / m_resolution); }
  [[nodiscard]] int y2idx(double y) const { return static_cast<int>((y - m_y_min) / m_resolution); }
  [[nodiscard]] int xy2idx(double x, double y) const
  {
    return x2idx(x) + y2idx(y) * static_cast<int>(m_size_x);
  }

  /** Transform a global (linear) cell index value into its corresponding
   * (x,y) cell indexes. */
  void idx2cxcy(int idx, int& cx, int& cy) const
  {
    cx = idx % static_cast<int>(m_size_x);
    cy = idx / static_cast<int>(m_size_x);
  }

  /** Transform a cell index into a coordinate value of the cell central point
   */
  [[nodiscard]] double idx2x(int cx) const { return m_x_min + (cx + 0.5) * m_resolution; }
  [[nodiscard]] double idx2y(int cy) const { return m_y_min + (cy + 0.5) * m_resolution; }

  /** Get the entire grid as a matrix.
   *  \tparam MAT The type of the matrix, typically a
   * mrpt::math::CMatrixDouble.
   *  \param[out] m The output matrix; will be set automatically to the
   * correct size.
   *  Entry (cy,cx) in the matrix contains the grid cell with indices
   * (cx,cy).
   * \note This method will compile only for cell types that can be
   * converted to the type of the matrix elements (e.g. double).
   */
  template <class MAT>
  void getAsMatrix(MAT& m) const
  {
    m.setSize(m_size_y, m_size_x);
    if (m_map.empty())
    {
      return;
    }
    const T* c = m_map.data();
    for (size_t cy = 0; cy < m_size_y; cy++)
    {
      for (size_t cx = 0; cx < m_size_x; cx++)
      {
        m(cy, cx) = *c++;
      }
    }
  }

  /** The user must implement this in order to provide "saveToTextFile" a way
   * to convert each cell into a numeric value */
  virtual float cell2float(const T& /*unused*/) const { return 0; }
  /** Saves a float representation of the grid (via "cell2float()") to a text
   * file. \return false on error */
  [[nodiscard]] bool saveToTextFile(const std::string& fileName) const
  {
    struct aux_saver : public internal::dynamic_grid_txt_saver
    {
      aux_saver(const CDynamicGrid<T>& obj) : m_obj(obj) {}
      [[nodiscard]] unsigned int getSizeX() const override
      {
        return static_cast<unsigned int>(m_obj.getSizeX());
      }
      [[nodiscard]] unsigned int getSizeY() const override
      {
        return static_cast<unsigned int>(m_obj.getSizeY());
      }
      [[nodiscard]] float getCellAsFloat(unsigned int cx, unsigned int cy) const override
      {
        return m_obj.cell2float(m_obj.m_map[cx + cy * m_obj.getSizeX()]);
      }
      const CDynamicGrid<T>& m_obj;
    };
    aux_saver aux(*this);
    return aux.saveToTextFile(fileName);
  }

  /** @name Direct and range-based access to data
   * @{ */
  const grid_data_t& data() const { return m_map; }
  iterator begin() { return m_map.begin(); }
  iterator end() { return m_map.end(); }
  const_iterator begin() const { return m_map.begin(); }
  const_iterator end() const { return m_map.end(); }
  /** @} */

 protected:
  template <class STREAM>
  void dyngridcommon_writeToStream(STREAM& out) const
  {
    out << m_x_min << m_x_max << m_y_min << m_y_max;
    out << m_resolution;
    out.template WriteAs<uint32_t>(m_size_x).template WriteAs<uint32_t>(m_size_y);
  }
  template <class STREAM>
  void dyngridcommon_readFromStream(STREAM& in, bool cast_from_float = false)
  {
    if (!cast_from_float)
    {
      in >> m_x_min >> m_x_max >> m_y_min >> m_y_max;
      in >> m_resolution;
    }
    else
    {
      float xmin;
      float xmax;
      float ymin;
      float ymax;
      float res;
      in >> xmin >> xmax >> ymin >> ymax >> res;
      m_x_min = xmin;
      m_x_max = xmax;
      m_y_min = ymin;
      m_y_max = ymax;
      m_resolution = res;
    }
    const uint64_t size_x = in.template ReadAs<uint32_t>();
    const uint64_t size_y = in.template ReadAs<uint32_t>();
    // Reject corrupted headers: the cell count must fit in size_t.
    ASSERT_(m_resolution > 0);
    ASSERT_LE_(size_x * size_y, std::numeric_limits<size_t>::max());
    m_size_x = static_cast<size_t>(size_x);
    m_size_y = static_cast<size_t>(size_y);
    m_map.resize(m_size_x * m_size_y);
  }

  /** The cells  */
  grid_data_t m_map;
  /** Used only from logically const method that really need to modify the
   * object */
  grid_data_t& m_map_castaway_const() const { return const_cast<grid_data_t&>(m_map); }

  double m_x_min{0}, m_x_max{0}, m_y_min{0}, m_y_max{0}, m_resolution{0};
  size_t m_size_x{0}, m_size_y{0};

};  // end of CDynamicGrid<>

}  // namespace mrpt::containers
