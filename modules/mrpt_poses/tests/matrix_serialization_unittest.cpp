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

// Note: Matrices unit tests have been split in different files since
// building them with eigen3 eats a lot of RAM and may be a problem while
// compiling in small systems.

#include <gtest/gtest.h>
#include <mrpt/io/CMemoryStream.h>
#include <mrpt/math/CMatrixD.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/matrix_serialization.h>  // serialization of matrices
#include <mrpt/serialization/CArchive.h>

using namespace mrpt;
using namespace mrpt::math;
using namespace std;

const double dat_A[] = {4, 5, 8, -2, 1, 3};

TEST(Matrices, SerializeCMatrixD)
{
  CMatrixDouble A(3, 2, dat_A);
  CMatrixFixed<double, 3, 2> fA;

  CMatrixD As = CMatrixD(A);

  mrpt::io::CMemoryStream membuf;
  auto arch = mrpt::serialization::archiveFrom(membuf);
  arch << As;
  membuf.Seek(0);
  arch >> fA;

  EXPECT_NEAR(0, std::abs((CMatrixDouble(fA) - A).sum()), 1e-9);

  try
  {
    // Now, if we try to de-serialize into the wrong type, we should get an
    // exception:
    membuf.Seek(0);
    CMatrixFixed<double, 2, 2> fB;
    arch >> fB;  // Wrong size!

    GTEST_FAIL() << "Exception not launched when it was expected!";
  }
  catch (...)  // NOLINT
  {
    // OK, exception occurred, as expected
  }
}

TEST(Matrices, SerializeCMatrixFixedInteger)
{
  using vertex_indices_t = CMatrixFixed<uint32_t, 1, 4>;
  const uint32_t a_vals[4] = {1, 2, 0xFFFFFFFFu, 4};
  const vertex_indices_t a(a_vals);
  CMatrixFixed<int16_t, 2, 3> b;
  b.fill(-7);
  b(1, 2) = 12345;

  mrpt::io::CMemoryStream membuf;
  auto arch = mrpt::serialization::archiveFrom(membuf);
  arch << a << b;
  // Two uint32_t sizes per matrix, then the elements:
  EXPECT_EQ(membuf.getTotalBytesCount(), static_cast<uint64_t>(2 * (2 * 4) + 4 * 4 + 6 * 2));

  membuf.Seek(0);
  vertex_indices_t a2;
  CMatrixFixed<int16_t, 2, 3> b2;
  arch >> a2 >> b2;
  EXPECT_TRUE(a2 == a);
  EXPECT_TRUE(b2 == b);

  // Deserializing into a matrix of the wrong size must fail:
  membuf.Seek(0);
  CMatrixFixed<uint32_t, 4, 1> wrong;
  EXPECT_THROW(arch >> wrong, std::exception);
}

TEST(Matrices, SerializeCMatrixFixedIntegerTruncatedPayload)
{
  // A valid 1x4 header, but only one of the four elements:
  mrpt::io::CMemoryStream membuf;
  auto arch = mrpt::serialization::archiveFrom(membuf);
  arch.WriteAs<uint32_t>(1).WriteAs<uint32_t>(4).WriteAs<uint32_t>(7);

  membuf.Seek(0);
  CMatrixFixed<uint32_t, 1, 4> m;
  EXPECT_THROW(arch >> m, std::exception);
}
