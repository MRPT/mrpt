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

#include <array>
#include <string>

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
