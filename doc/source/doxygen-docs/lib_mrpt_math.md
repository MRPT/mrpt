\defgroup mrpt_math_grp [mrpt-math]

Math C++ library: vectors and matrices, probability distributions, statistics, geometry, etc.

[TOC]

# Library mrpt-math

This library is part of MRPT and can be installed in Debian-based systems with:

		sudo apt install libmrpt-math-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

The main classes and concepts associated with this library:

 - \ref mrpt_math_vectors_matrices_grp "Vectors, matrices, linear Algebra": Vectors and matrices (compatible with
the Eigen library).
 - \ref geometry_grp "Lightweight SE(2)/SE(3) types, geometry functions.": TPose2D, TPose3D, TPoint3D, TLine3D, geometry
functions, etc. (See also: \ref mrpt_poses_grp, and the
[2D/3D geometry tutorial](tutorial-2d-3d-geometry.html))

Other important elements:
 - \ref filtering_grp
 - \ref fresnel_integrals_grp
 - \ref fourier_grp
 - \ref gausspdf_transform_grp
 - \ref interpolation_grp
 - KD-Trees: mrpt::math::KDTreeCapable
 - \ref polynomial_roots
 - \ref ransac_grp
 - \ref stats_grp

## Eigen integration (MRPT 3.x)

MRPT uses Eigen 3 to implement its matrix and vector operations. Key points
for MRPT 3 users (see \ref mrpt_math_vectors_matrices_grp for details):

- `mrpt::math::CMatrixDynamic<T>` and `mrpt::math::CMatrixFixed<T,R,C>` are
  thin containers, not Eigen classes, which keeps Eigen out of most MRPT
  headers. They can be serialized with `mrpt::serialization::CArchive`:
  fixed-size ones directly (`<mrpt/math/matrix_serialization.h>`; `float`,
  `double` or integer elements), and dynamic ones (`float` or `double`)
  through the `CSerializable` wrappers mrpt::math::CMatrixD and
  mrpt::math::CMatrixF.
- Use `.asEigen()` on any MRPT matrix to get an `Eigen::Map` view, for use with
  Eigen algorithms (decompositions, solvers, etc.). This requires
  `#include <Eigen/Dense>` and linking your target against `Eigen3::Eigen`,
  since `mrpt::mrpt_math` does not export Eigen to its users.
- `mrpt::math::CVectorDynamic<T>` and `mrpt::math::CVectorFixed<T,N>` are the
  column-vector equivalents.
- Sparse matrices: use `Eigen::SparseMatrix<double>` directly. MRPT only
  provides `mrpt::math::CSparseMatrixTemplate`, a simple map-based container
  with no linear algebra.
- Geometric operations (e.g. point clouds): lightweight structs
  `mrpt::math::TPoint2Df`, `mrpt::math::TPoint3Df` (float) and their double
  variants are used for performance; they can be built from and converted to
  `mrpt::math::CMatrixFixed` column vectors.

## KD-tree nearest-neighbor search

mrpt::math::KDTreeCapable is a CRTP adapter around
[nanoflann](https://github.com/jlblancoc/nanoflann) providing:

- `kdTreeClosestPoint2D()` / `kdTreeClosestPoint3D()`: single NN query.
- `kdTreeNClosestPoint2D()` / `kdTreeNClosestPoint3D()`: k-NN query.
- `kdTreeRadiusSearch2D()` / `kdTreeRadiusSearch3D()`: radius search.

Derived classes must implement `kdtree_get_point_count()` and
`kdtree_get_pt(idx, dim)`. The KD-tree index is built lazily on first query and
invalidated by calling `kdtree_mark_as_outdated()`.

Points with NaN or infinite coordinates are left out of the index. This is done
in `kdtree_get_bbox()`, which derived classes had to implement in versions before
3.9.0: remove it from them, or make sure that all their points are finite.

The query itself must have finite coordinates in `kdTreeClosestPoint*()`: with
NaN nothing is found, and the returned index is not valid.

# Library contents
