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

#include <mrpt/math/CMatrixD.h>
#include <mrpt/math/CMatrixDynamic.h>
#include <mrpt/math/CMatrixF.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/serialization/CArchive.h>

/** \file matrix_serialization.h
 * This file implements matrix/vector text and binary serialization */
namespace mrpt::math
{
/** \addtogroup container_ops_grp
 *  @{ */

/** @name Operators for binary streaming of MRPT matrices
  @{ */

/** Read operator from a CStream. The format is compatible with that of CMatrixF
 * & CMatrixD */
template <mrpt::math::matrix_dim_t NROWS, mrpt::math::matrix_dim_t NCOLS>
mrpt::serialization::CArchive& operator>>(
    mrpt::serialization::CArchive& in, CMatrixFixed<float, NROWS, NCOLS>& M)
{
  CMatrixF aux;
  in.ReadObject(&aux);
  ASSERTMSG_(
      M.cols() == aux.cols() && M.rows() == aux.rows(),
      mrpt::format(
          "Size mismatch: deserialized is %ux%u, expected is %ux%u",
          static_cast<unsigned>(aux.rows()), static_cast<unsigned>(aux.cols()),
          static_cast<unsigned>(NROWS), static_cast<unsigned>(NCOLS)));
  M = aux;
  return in;
}
/** Read operator from a CStream. The format is compatible with that of CMatrixF
 * & CMatrixD */
template <mrpt::math::matrix_dim_t NROWS, mrpt::math::matrix_dim_t NCOLS>
mrpt::serialization::CArchive& operator>>(
    mrpt::serialization::CArchive& in, CMatrixFixed<double, NROWS, NCOLS>& M)
{
  CMatrixD aux;
  in.ReadObject(&aux);
  ASSERTMSG_(
      M.cols() == aux.cols() && M.rows() == aux.rows(),
      mrpt::format(
          "Size mismatch: deserialized is %ux%u, expected is %ux%u",
          static_cast<unsigned>(aux.rows()), static_cast<unsigned>(aux.cols()),
          static_cast<unsigned>(NROWS), static_cast<unsigned>(NCOLS)));
  M = aux;
  return in;
}

/** Write operator for writing into a CStream. The format is compatible with
 * that of CMatrixF & CMatrixD */
template <mrpt::math::matrix_dim_t NROWS, mrpt::math::matrix_dim_t NCOLS>
mrpt::serialization::CArchive& operator<<(
    mrpt::serialization::CArchive& out, const CMatrixFixed<float, NROWS, NCOLS>& M)
{
  CMatrixF aux;
  aux = M;
  out.WriteObject(&aux);
  return out;
}
/** Write operator for writing into a CStream. The format is compatible with
 * that of CMatrixF & CMatrixD */
template <mrpt::math::matrix_dim_t NROWS, mrpt::math::matrix_dim_t NCOLS>
mrpt::serialization::CArchive& operator<<(
    mrpt::serialization::CArchive& out, const CMatrixFixed<double, NROWS, NCOLS>& M)
{
  CMatrixD aux;
  aux = M;
  out.WriteObject(&aux);
  return out;
}

/** Write operator for fixed-size matrices of integer types. The format is:
 * the number of rows and columns (as uint32_t), then all elements in row-major
 * order. */
template <
    typename T,
    mrpt::math::matrix_dim_t NROWS,
    mrpt::math::matrix_dim_t NCOLS,
    std::enable_if_t<
        std::is_integral_v<T> && !std::is_same_v<T, bool> &&
            mrpt::serialization::is_simple_type<T>::value,
        int> = 0>
mrpt::serialization::CArchive& operator<<(
    mrpt::serialization::CArchive& out, const CMatrixFixed<T, NROWS, NCOLS>& M)
{
  out.WriteAs<uint32_t>(NROWS).WriteAs<uint32_t>(NCOLS);
  out.WriteBufferFixEndianness<T>(M.data(), static_cast<size_t>(NROWS * NCOLS));
  return out;
}

/** Read operator for fixed-size matrices of integer types. The format is that
 * of the corresponding write operator. */
template <
    typename T,
    mrpt::math::matrix_dim_t NROWS,
    mrpt::math::matrix_dim_t NCOLS,
    std::enable_if_t<
        std::is_integral_v<T> && !std::is_same_v<T, bool> &&
            mrpt::serialization::is_simple_type<T>::value,
        int> = 0>
mrpt::serialization::CArchive& operator>>(
    mrpt::serialization::CArchive& in, CMatrixFixed<T, NROWS, NCOLS>& M)
{
  const auto nRows = in.ReadAs<uint32_t>();
  const auto nCols = in.ReadAs<uint32_t>();
  ASSERTMSG_(
      nRows == static_cast<uint32_t>(NROWS) && nCols == static_cast<uint32_t>(NCOLS),
      mrpt::format(
          "Size mismatch: deserialized is %ux%u, expected is %ux%u", static_cast<unsigned>(nRows),
          static_cast<unsigned>(nCols), static_cast<unsigned>(NROWS),
          static_cast<unsigned>(NCOLS)));
  const auto nElements = static_cast<size_t>(NROWS * NCOLS);
  const size_t nRead = in.ReadBufferFixEndianness<T>(M.data(), nElements);
  ASSERTMSG_(
      nRead == sizeof(T) * nElements, "Unexpected end of stream while reading the matrix elements");
  return in;
}

/** @} */  // end MRPT matrices stream operators

/** @name Binary serialization of symmetric matrices
  @{ */

/** Binary serialization of symmetric matrices, saving the space of duplicated
 * values. \sa serializeSymmetricMatrixTo() */
template <typename MAT>
void deserializeSymmetricMatrixFrom(MAT& m, mrpt::serialization::CArchive& in)
{
  ASSERT_EQUAL_(m.rows(), m.cols());
  auto N = m.cols();
  for (decltype(N) i = 0; i < N; i++)
  {
    in >> m(i, i);
  }
  for (decltype(N) r = 0; r < N - 1; r++)
  {
    for (decltype(N) c = r + 1; c < N; c++)
    {
      typename MAT::Scalar x;
      in >> x;
      m(r, c) = m(c, r) = x;
    }
  }
}

/** Binary serialization of symmetric matrices, saving the space of duplicated
 * values. \sa deserializeSymmetricMatrixFrom() */
template <typename MAT>
void serializeSymmetricMatrixTo(MAT& m, mrpt::serialization::CArchive& out)
{
  ASSERT_EQUAL_(m.rows(), m.cols());
  auto N = m.cols();
  for (decltype(N) i = 0; i < N; i++)
  {
    out << m(i, i);
  }
  for (decltype(N) r = 0; r < N - 1; r++)
  {
    for (decltype(N) c = r + 1; c < N; c++)
    {
      out << m(r, c);
    }
  }
}

/** @} */  // end MRPT matrices stream operators

/**  @} */  // end of grouping
}  // namespace mrpt::math
