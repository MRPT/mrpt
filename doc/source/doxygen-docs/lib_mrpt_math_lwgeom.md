\defgroup geometry_grp Lightweight SE(2)/SE(3) types, geometry functions.
\ingroup mrpt_math_grp

Lightweight SE(2)/SE(3) data types, geometry functions, etc.

The "lightweight" adjective is used here in contrast to classes derived
from mrpt::poses::CPoseOrPoint. 
The "lightweight" alternative types here, defined in mrpt::math, are simple
C++ structures without special memory alignment requirements and without 
a deep hierarchy of class inheritance, as the "heavier" classes in mrpt::poses have.
In turn, the latter ones offer:
 - Serialization as mrpt::serialization::CSerializable objects (see: \ref mrpt_serialization_grp).
Lightweight types can still be streamed to/from a mrpt::serialization::CArchive with `<<` and `>>`.
 - Buffered trigonometric calculations (e.g. mrpt::poses::CPose3D), hence they
will be preferred to lightweight alternatives (e.g. mrpt::math::TPose3D) if the
same pose is to be used over and over again to transform multiple points/poses.

See list of classes below.

