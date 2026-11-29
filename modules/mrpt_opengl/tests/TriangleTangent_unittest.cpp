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

/** Tests of the tangent space of textured triangles for normal mapping: the
 *  shaders build the bitangent as cross(N, T) * w, with N the vertex normal,
 *  which must point towards increasing v whatever the triangle winding.
 */

#include <gtest/gtest.h>
#include <mrpt/opengl/RenderableProxy.h>
#include <mrpt/poses/CPose3D.h>

#include <array>
#include <cmath>
#include <random>
#include <string>
#include <utility>

namespace
{
using mrpt::math::TPoint2Df;
using mrpt::math::TVector3Df;
using mrpt::viz::TTriangle;

using Corners = std::array<TPoint2Df, 3>;

// Seen from above (+Z):
const Corners ccw = {
    {{0, 0}, {1, 0}, {0, 1}}
};
const Corners cw = {
    {{0, 0}, {0, 1}, {1, 0}}
};

/** A triangle on the XY plane with the given vertex normal and texture
 *  coordinates u = uAxis.p, v = vAxis.p */
TTriangle makeTriangle(
    const Corners& xy, const TVector3Df& normal, const TPoint2Df& uAxis, const TPoint2Df& vAxis)
{
  TTriangle t;
  for (size_t i = 0; i < 3; i++)
  {
    t.vertex(i) = {xy[i].x, xy[i].y, 0.0f};
    t.vertices[i].normal = normal;
    t.u(i) = uAxis.x * xy[i].x + uAxis.y * xy[i].y;
    t.v(i) = vAxis.x * xy[i].x + vAxis.y * xy[i].y;
  }
  return t;
}

TVector3Df tangentOf(const std::array<float, 4>& t) { return {t[0], t[1], t[2]}; }

/** The bitangent built by the shaders */
TVector3Df shaderBitangent(const std::array<float, 4>& t, const TVector3Df& n)
{
  return n.cross(tangentOf(t)) * t[3];
}

TVector3Df axis3D(const TPoint2Df& a) { return {a.x, a.y, 0.0f}; }

}  // namespace

// Orthonormal mappings, mirrored or not (e.g. u along +y and v along +x, as in
// CMesh), with vertex normals up or down, and either winding:
TEST(TriangleTangent, BitangentAlongIncreasingV)
{
  const std::array<TPoint2Df, 4> axes = {
      {{1, 0}, {0, 1}, {-1, 0}, {0, -1}}
  };
  for (const auto& uAxis : axes)
  {
    for (const float side : {1.0f, -1.0f})
    {
      const TPoint2Df vAxis(-uAxis.y * side, uAxis.x * side);
      for (const float nz : {1.0f, -1.0f})
      {
        const TVector3Df n(0, 0, nz);
        const auto tCcw = mrpt::opengl::triangleTangent(makeTriangle(ccw, n, uAxis, vAxis));
        const auto tCw = mrpt::opengl::triangleTangent(makeTriangle(cw, n, uAxis, vAxis));
        const std::string name =
            "u=" + uAxis.asString() + " v=" + vAxis.asString() + " nz=" + std::to_string(nz);

        EXPECT_EQ(tCcw, tCw) << name;
        EXPECT_NEAR(tangentOf(tCcw).dot(axis3D(uAxis)), 1.0f, 1e-5f) << name;
        EXPECT_NEAR(shaderBitangent(tCcw, n).dot(axis3D(vAxis)), 1.0f, 1e-5f) << name;
      }
    }
  }
}

// Without vertex normals, the face normal (from the winding) is used:
TEST(TriangleTangent, ZeroNormalsUseFaceNormal)
{
  const TVector3Df zero(0, 0, 0);
  const TPoint2Df uAxis(1, 0);
  const TPoint2Df vAxis(0, -1);
  const auto tCcw = mrpt::opengl::triangleTangent(makeTriangle(ccw, zero, uAxis, vAxis));
  const auto tCw = mrpt::opengl::triangleTangent(makeTriangle(cw, zero, uAxis, vAxis));
  EXPECT_NEAR(shaderBitangent(tCcw, {0, 0, 1}).dot(axis3D(vAxis)), 1.0f, 1e-5f);
  EXPECT_NEAR(shaderBitangent(tCw, {0, 0, -1}).dot(axis3D(vAxis)), 1.0f, 1e-5f);
}

TEST(TriangleTangent, DegenerateMapping)
{
  const auto t = mrpt::opengl::triangleTangent(makeTriangle(ccw, {0, 0, 1}, {0, 0}, {0, 0}));
  const std::array<float, 4> expected = {1.0f, 0.0f, 0.0f, 1.0f};
  EXPECT_EQ(t, expected);
}

// Sheared and scaled mappings (mirrored or not) on a rotated triangle, with
// vertex normals on either side, and either winding:
TEST(TriangleTangent, ShearedMappingOnRotatedTriangle)
{
  const auto pose = mrpt::poses::CPose3D::FromYawPitchRoll(0.3, -0.7, 1.1);
  const TVector3Df ex = pose.rotateVector({1, 0, 0}).cast<float>();
  const TVector3Df ey = pose.rotateVector({0, 1, 0}).cast<float>();
  const TVector3Df ez = pose.rotateVector({0, 0, 1}).cast<float>();
  const TVector3Df origin(1, 2, 3);

  // (u,v) = M (a,b) + offset, with (a,b) the coordinates along (ex,ey), and M
  // given row-major:
  using Mat = std::array<float, 4>;
  for (const Mat& m : {
           Mat{2.0f,  0.5f, 0.3f, -1.5f},
           Mat{0.5f, -0.8f, 1.2f,  0.4f}
  })
  {
    // Directions of increasing u and v: the columns of M^-1 in 3D:
    const float detM = m[0] * m[3] - m[1] * m[2];
    const TVector3Df dPdu = (ex * m[3] - ey * m[2]) * (1.0f / detM);
    const TVector3Df dPdv = (ey * m[0] - ex * m[1]) * (1.0f / detM);

    for (const Corners& c : {ccw, cw})
    {
      for (const float side : {1.0f, -1.0f})
      {
        const TVector3Df n = ez * side;
        TTriangle t;
        for (size_t i = 0; i < 3; i++)
        {
          t.vertex(i) = origin + ex * c[i].x + ey * c[i].y;
          t.vertices[i].normal = n;
          t.u(i) = m[0] * c[i].x + m[1] * c[i].y + 0.25f;
          t.v(i) = m[2] * c[i].x + m[3] * c[i].y + 0.75f;
        }
        const auto tt = mrpt::opengl::triangleTangent(t);
        const std::string name = "detM=" + std::to_string(detM) + " side=" + std::to_string(side);
        EXPECT_NEAR((tangentOf(tt) - dPdu).norm(), 0.0f, 1e-4f) << name;
        EXPECT_GT(shaderBitangent(tt, n).dot(dPdv), 0.0f) << name;
      }
    }
  }
}

// Vertex normals on both sides of the face: their sum decides.
TEST(TriangleTangent, NormalsOnBothSidesOfTheFace)
{
  for (const float nz : {1.0f, -1.0f})
  {
    TTriangle t = makeTriangle(ccw, {0, 0, nz}, {1, 0}, {0, 1});
    const auto expected = mrpt::opengl::triangleTangent(t);
    // Two normals slightly on the other side, outweighed by the third:
    t.vertices[1].normal = {0.98f, 0.0f, -0.2f * nz};
    t.vertices[2].normal = {0.0f, 0.98f, -0.2f * nz};
    EXPECT_EQ(mrpt::opengl::triangleTangent(t), expected) << "nz=" << nz;
  }
}

// Random triangles and mappings: with the normals of the winding, w is the
// sign of the UV determinant and the shaders' bitangent points towards
// increasing v; reversing the winding keeps (T, w), and flipping the normals
// flips w:
TEST(TriangleTangent, RandomTriangles)
{
  std::mt19937 rng(1234);
  std::uniform_real_distribution<float> unif(-1.0f, 1.0f);
  int tested = 0;
  for (int iter = 0; iter < 1000; iter++)
  {
    TTriangle t;
    for (size_t i = 0; i < 3; i++)
    {
      t.vertex(i) = {unif(rng), unif(rng), unif(rng)};
      t.u(i) = unif(rng);
      t.v(i) = unif(rng);
    }
    const TVector3Df e1 = t.vertex(1) - t.vertex(0);
    const TVector3Df e2 = t.vertex(2) - t.vertex(0);
    const float du1 = t.u(1) - t.u(0);
    const float dv1 = t.v(1) - t.v(0);
    const float du2 = t.u(2) - t.u(0);
    const float dv2 = t.v(2) - t.v(0);
    const float det = du1 * dv2 - du2 * dv1;
    const TVector3Df faceNormal = e1.cross(e2);
    if (faceNormal.norm() < 0.05f || std::abs(det) < 0.05f)
    {
      continue;  // nearly degenerate
    }
    tested++;

    t.computeNormals();
    const auto tt = mrpt::opengl::triangleTangent(t);
    EXPECT_EQ(tt[3], det < 0 ? -1.0f : 1.0f);
    const TVector3Df dPdv = (e2 * du1 - e1 * du2) * (1.0f / det);
    EXPECT_GT(shaderBitangent(tt, faceNormal * (1.0f / faceNormal.norm())).dot(dPdv), 0.0f);

    TTriangle reversed = t;
    std::swap(reversed.vertices[1], reversed.vertices[2]);
    const auto tr = mrpt::opengl::triangleTangent(reversed);
    EXPECT_EQ(tr[3], tt[3]);
    EXPECT_NEAR((tangentOf(tr) - tangentOf(tt)).norm(), 0.0f, 1e-4f * tangentOf(tt).norm());

    for (auto& vtx : reversed.vertices)
    {
      vtx.normal = -vtx.normal;
    }
    EXPECT_EQ(mrpt::opengl::triangleTangent(reversed)[3], -tt[3]);
  }
  EXPECT_GT(tested, 500);
}
