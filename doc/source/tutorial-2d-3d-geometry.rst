.. _tutorial-2d-3d-geometry:

===========================================================================
2D/3D geometry: points, poses and rigid transformations
===========================================================================

This page describes how MRPT represents points, poses and rigid-body
transformations in 2D and 3D: the C++ classes and structs, the conventions
(units, yaw/pitch/roll angles, quaternions, homogeneous matrices), and the
pose composition operators :math:`\oplus` and :math:`\ominus`, which are used
all across MRPT. The classes live in the
`mrpt-poses <group_mrpt_poses_grp.html>`_ library, and the lightweight structs
in `mrpt-math <group_mrpt_math_grp.html>`_.

All these types hold one single value. For probability distributions over
points and poses (Gaussians, particles, etc.), see
:ref:`tutorial-pdf-over-poses`.

.. contents:: :local:

1. Units and conventions
=========================

MRPT uses SI units in all its APIs:

========================  ==================
Magnitude                 Unit
========================  ==================
Coordinates, distances    meters (m)
Angles                    radians (rad)
Time intervals            seconds (s)
Linear velocities         m/s
Angular velocities        rad/s
========================  ==================

The exception is text meant for humans: ``operator<<``, ``asString()`` and
``fromString()`` of poses and twists use **degrees**, and so do many
configuration-file parameters (for example, the ``pose_yaw``, ``pose_pitch``
and ``pose_roll`` of sensors). Getters such as ``CPose2D::phi()`` or
``CPose3D::yaw()`` always return radians. ``<mrpt/core/bits_math.h>`` provides
the conversion functions ``mrpt::DEG2RAD()`` and ``mrpt::RAD2DEG()``, and the
``_deg`` literal suffix:

.. code-block:: cpp

   #include <mrpt/core/bits_math.h>  // DEG2RAD(), RAD2DEG(), _deg
   #include <mrpt/poses/CPose2D.h>

   #include <iostream>

   using namespace mrpt::literals;  // enables the _deg suffix

   int main()
   {
     const double a = mrpt::DEG2RAD(30.0);  // 0.5236 rad
     const double b = 30.0_deg;             // the same, from a floating-point literal
     const mrpt::poses::CPose2D p(1.0, 2.0, 90.0_deg);

     std::cout << a << " " << b << "\n";
     std::cout << p << "\n";                       // operator<< shows degrees
     std::cout << p.phi() << "\n";                 // getters return radians
     std::cout << mrpt::RAD2DEG(p.phi()) << "\n";  // back to degrees
   }

Output:

.. code-block:: text

   0.523599 0.523599
   (1.000,2.000,90.00deg)
   1.5708
   90

``_deg`` is only defined for floating-point literals: write ``90.0_deg``, since
``90_deg`` does not compile.

All coordinate frames are right-handed. Vehicle frames have :math:`+X`
pointing forward, :math:`+Y` to the left and :math:`+Z` upward, while camera
(optical) frames have :math:`+Z` along the optical axis, :math:`+X` to the right
and :math:`+Y` downward. Positive rotations are counterclockwise when looking
from the positive side of the rotation axis toward the origin.

2. Classes
===========

2.1. Overview
--------------

Each kind of entity has a class in ``mrpt::poses`` and a lightweight
counterpart in ``mrpt::math``:

.. list-table::
   :header-rows: 1
   :widths: 25 25 25 25

   * - Entity
     - Parameters
     - Class (``mrpt::poses``)
     - Struct (``mrpt::math``)
   * - 2D point
     - :math:`(x,y)`
     - `CPoint2D <class_mrpt_poses_CPoint2D.html>`_
     - `TPoint2D <struct_mrpt_math_TPoint2D_.html>`_
   * - 3D point
     - :math:`(x,y,z)`
     - `CPoint3D <class_mrpt_poses_CPoint3D.html>`_
     - `TPoint3D <struct_mrpt_math_TPoint3D_.html>`_
   * - 2D pose, SE(2)
     - :math:`(x,y,\phi)`
     - `CPose2D <class_mrpt_poses_CPose2D.html>`_
     - `TPose2D <struct_mrpt_math_TPose2D.html>`_
   * - 3D pose, SE(3)
     - :math:`(x,y,z,\text{yaw},\text{pitch},\text{roll})`
     - `CPose3D <class_mrpt_poses_CPose3D.html>`_
     - `TPose3D <struct_mrpt_math_TPose3D.html>`_
   * - 3D pose, SE(3)
     - :math:`(x,y,z,q_r,q_x,q_y,q_z)`
     - `CPose3DQuat <class_mrpt_poses_CPose3DQuat.html>`_
     - `TPose3DQuat <struct_mrpt_math_TPose3DQuat.html>`_

A *pose* is a position plus an orientation, and can also be seen as the rigid
transformation from the frame attached to it to the frame in which it is
expressed. Each class has its own header, for example
``<mrpt/poses/CPose3D.h>`` or ``<mrpt/math/TPose3D.h>``.

**Which one to use?**

- The ``mrpt::poses`` classes are the natural choice for computations. They
  are serializable (``CSerializable``), so they can be stored in datasets and
  sent over a network. ``CPose3D`` stores the 3x3 rotation matrix (and computes
  yaw/pitch/roll only on demand), and ``CPose2D`` caches
  :math:`\cos\phi` and :math:`\sin\phi`: transforming many points with the same
  pose is cheap. They implement all the composition operators of section 4,
  and the Jacobians needed for uncertainty propagation.
- The ``mrpt::math`` structs are plain structs with public fields
  (``p.x``, ``p.yaw``,...) and ``constexpr`` constructors, used in many APIs as
  simple, cheap parameters and return values. ``TPoint2D`` and ``TPoint3D``
  (also named ``TVector2D``, ``TVector3D``) support vector algebra: sum,
  difference and scaling, plus the dot and cross products in 3D. ``TPose2D`` and ``TPose3D``
  support composition, but ``TPose3D`` recomputes the rotation matrix from its
  angles in every operation. ``TPose3DQuat`` only stores values: convert it to
  ``CPose3DQuat`` to operate with it.
- Between ``CPose3D`` and ``CPose3DQuat``, prefer ``CPose3D``: it has the
  widest support across MRPT. Use ``CPose3DQuat`` when an algorithm (or its
  Jacobians) is naturally written for quaternions.

2.2. Construction and access
-----------------------------

The code fragments in the rest of this page assume the two ``using``
directives of this one:

.. code-block:: cpp

   using namespace mrpt::literals;  // _deg
   using namespace mrpt::poses;

   const CPoint2D pt2(1.0, 2.0);                         // (x,y)
   const CPoint3D pt3(1.0, 2.0, 3.0);                    // (x,y,z)
   const CPose2D p2(1.0, 2.0, 45.0_deg);                 // (x,y,phi)
   const CPose3D p3(1.0, 2.0, 3.0, 90.0_deg, 0.0, 0.0);  // (x,y,z,yaw,pitch,roll)

   // (x,y,z) and the identity rotation, (qr,qx,qy,qz)=(1,0,0,0):
   const CPose3DQuat pq(1.0, 2.0, 3.0, mrpt::math::CQuaternionDouble());

   // Lightweight struct: public fields tp.x, ..., tp.yaw, tp.pitch, tp.roll
   const mrpt::math::TPose3D tp(1.0, 2.0, 3.0, 90.0_deg, 0.0, 0.0);

   // Reading and modifying a CPose3D:
   CPose3D p = p3;
   p.x(5.0);                               // setters x(), y(), z()
   p.setYawPitchRoll(0.0, 10.0_deg, 0.0);  // the rotation is only changed by setters
   const double pitch = p.pitch();         // radians
   const auto [yaw, pitch2, roll] = p.getYawPitchRoll();

All classes have ``x()`` and ``y()`` getters and setters (and ``z()`` for the
3D ones). ``CPose2D`` has ``phi()``, ``CPose3D`` has ``yaw()``, ``pitch()``,
``roll()``, ``setFromValues()`` and ``setYawPitchRoll()``, and ``CPose3DQuat``
gives access to its quaternion with ``quat()``. The default constructors
create the origin, or the identity transformation.

3. Rotations and homogeneous matrices
======================================

3.1. 2D poses
--------------

.. image:: images/CPose2D.gif
   :alt: A 2D pose: position (x,y) and heading phi
   :align: right

A 2D pose :math:`(x,y,\phi)` is a position plus a heading angle :math:`\phi`,
measured counterclockwise from the :math:`+X` axis. It is the typical
representation of ground robots on flat terrain. Its rotation and homogeneous
matrices are:

.. math::

   \mathbf{R}(\phi) =
   \begin{pmatrix}
     \cos\phi & -\sin\phi \\
     \sin\phi & \cos\phi
   \end{pmatrix}
   \qquad
   \mathbf{T} =
   \begin{pmatrix}
     \cos\phi & -\sin\phi & x \\
     \sin\phi & \cos\phi & y \\
     0 & 0 & 1
   \end{pmatrix}

The ``(x, y, phi)`` constructor and the composition operators of ``CPose2D`` wrap
:math:`\phi` to :math:`[-\pi,\pi)`, and ``normalizePhi()`` does it on demand (e.g. after
constructing from a ``TPose2D``, whose :math:`\phi` is copied as is). Note that
``CPose2D::getHomogeneousMatrix()`` returns the 4x4 matrix of the equivalent 3D
pose (:math:`z=0`, rotation about :math:`Z`), and ``getRotationMatrix()`` the
2x2 matrix above.

3.2. 3D poses: yaw, pitch and roll
-----------------------------------

.. image:: images/CPose3D.gif
   :alt: Yaw, pitch and roll angles of a 3D pose
   :align: right

``CPose3D`` and ``TPose3D`` parameterize the rotation with three angles:
yaw :math:`\phi`, pitch :math:`\chi` and roll :math:`\psi`. Starting from the
reference frame, the rotated frame is obtained by rotating:

1. an angle **yaw** about the :math:`Z` axis,
2. then an angle **pitch** about the *new* :math:`Y` axis,
3. then an angle **roll** about the *new* :math:`X` axis.

Rotations about the axes of a frame that is itself already rotated compose by
right-multiplication, so the rotation matrix is:

.. math::

   \mathbf{R} = \mathbf{R}_z(\phi) \, \mathbf{R}_y(\chi) \, \mathbf{R}_x(\psi)

.. math::

   \mathbf{R}_z(\phi) =
   \begin{pmatrix}
     \cos\phi & -\sin\phi & 0 \\
     \sin\phi & \cos\phi & 0 \\
     0 & 0 & 1
   \end{pmatrix}
   \quad
   \mathbf{R}_y(\chi) =
   \begin{pmatrix}
     \cos\chi & 0 & \sin\chi \\
     0 & 1 & 0 \\
     -\sin\chi & 0 & \cos\chi
   \end{pmatrix}
   \quad
   \mathbf{R}_x(\psi) =
   \begin{pmatrix}
     1 & 0 & 0 \\
     0 & \cos\psi & -\sin\psi \\
     0 & \sin\psi & \cos\psi
   \end{pmatrix}

Multiplying them, with the abbreviations :math:`c_\phi = \cos\phi`,
:math:`s_\phi = \sin\phi`, and so on:

.. math::

   \mathbf{R} =
   \begin{pmatrix}
     c_\phi c_\chi & c_\phi s_\chi s_\psi - s_\phi c_\psi & c_\phi s_\chi c_\psi + s_\phi s_\psi \\
     s_\phi c_\chi & s_\phi s_\chi s_\psi + c_\phi c_\psi & s_\phi s_\chi c_\psi - c_\phi s_\psi \\
     -s_\chi & c_\chi s_\psi & c_\chi c_\psi
   \end{pmatrix}

This is the "intrinsic Z-Y-X" (Tait-Bryan) convention, equivalent to rotating
about the *fixed* axes in the opposite order: roll about :math:`X`, then pitch
about :math:`Y`, then yaw about :math:`Z`. Some consequences worth remembering:

- The columns of :math:`\mathbf{R}` are the axes of the rotated frame,
  expressed in the reference frame. The first one,
  :math:`(c_\phi c_\chi, s_\phi c_\chi, -s_\chi)^\top`, shows that a
  **positive pitch points the** :math:`X` **axis downward**, below the
  :math:`XY` plane ("nose down" for a vehicle).
- The angles are not unique. When they are computed from a rotation matrix
  (for example, after a pose composition), pitch lies in
  :math:`[-\pi/2,\pi/2]`, and yaw and roll in :math:`[-\pi,\pi]`. Angles given
  to the constructor or to ``setFromValues()`` are only wrapped to
  :math:`[-\pi,\pi)`, and are returned as they were given until the rotation
  changes.
- At pitch :math:`=\pm 90^\circ` (gimbal lock) only the difference (or the sum)
  of yaw and roll is defined: MRPT then returns roll :math:`=0`. Prefer rotation
  matrices or quaternions for orientations that can get there.

You can check other conventions interactively with the
:ref:`3d-rotation-converter <app_3d_rotation-converter>` application.

3.3. Homogeneous matrices
--------------------------

A 3D pose with rotation :math:`\mathbf{R}` and translation
:math:`\mathbf{t}=(x,y,z)^\top` is equivalent to the 4x4 homogeneous matrix:

.. math::

   \mathbf{T} =
   \begin{pmatrix}
     \mathbf{R} & \mathbf{t} \\
     \mathbf{0}^\top & 1
   \end{pmatrix}
   \qquad
   \mathbf{T}^{-1} =
   \begin{pmatrix}
     \mathbf{R}^\top & -\mathbf{R}^\top \mathbf{t} \\
     \mathbf{0}^\top & 1
   \end{pmatrix}

which maps the coordinates :math:`\mathbf{l}` of a point in the pose's own
(local) frame into its coordinates in the reference (global) frame,
:math:`\mathbf{g} = \mathbf{R} \mathbf{l} + \mathbf{t}`. A point is
equivalent to a pure translation, with :math:`\mathbf{R}=\mathbf{I}`.

.. code-block:: cpp

   const CPose3D p(1.0, 2.0, 3.0, 30.0_deg, 0.0_deg, 0.0_deg);

   const mrpt::math::CMatrixDouble33 R = p.getRotationMatrix();
   const mrpt::math::CMatrixDouble44 T = p.getHomogeneousMatrix();
   std::cout << T << "\n";

   // And back, from a 4x4 matrix, or from R and t:
   const auto p1 = CPose3D::FromHomogeneousMatrix(T);
   const auto p2 = CPose3D::FromRotationAndTranslation(R, p.translation());

Output:

.. code-block:: text

   0.866025     -0.5        0        1
        0.5 0.866025        0        2
         -0        0        1        3
          0        0        0        1

``getInverseHomogeneousMatrixVal<mrpt::math::CMatrixDouble44>()`` returns
:math:`\mathbf{T}^{-1}`. ``CPose3D`` does not re-orthonormalize the rotation
matrices it receives: make sure they are valid rotations.

3.4. Quaternions
-----------------

`mrpt::math::CQuaternionDouble <class_mrpt_math_CQuaternion.html>`_ stores a
unit quaternion :math:`\mathbf{q} = q_r + q_x i + q_y j + q_z k` (Hamilton
convention), in the order :math:`(q_r,q_x,q_y,q_z)`, that is, with the real
part first. Beware when exchanging quaternions with libraries that store them
as :math:`(x,y,z,w)`, like ROS messages. Its rotation matrix is:

.. math::

   \mathbf{R}(\mathbf{q}) =
   \begin{pmatrix}
     q_r^2+q_x^2-q_y^2-q_z^2 & 2(q_x q_y - q_r q_z) & 2(q_z q_x + q_r q_y) \\
     2(q_x q_y + q_r q_z) & q_r^2-q_x^2+q_y^2-q_z^2 & 2(q_y q_z - q_r q_x) \\
     2(q_z q_x - q_r q_y) & 2(q_y q_z + q_r q_x) & q_r^2-q_x^2-q_y^2+q_z^2
   \end{pmatrix}

and, from the yaw :math:`\phi`, pitch :math:`\chi` and roll :math:`\psi` angles:

.. math::

   \begin{pmatrix} q_r \\ q_x \\ q_y \\ q_z \end{pmatrix} =
   \begin{pmatrix}
     \cos\frac{\psi}{2}\cos\frac{\chi}{2}\cos\frac{\phi}{2} + \sin\frac{\psi}{2}\sin\frac{\chi}{2}\sin\frac{\phi}{2} \\
     \sin\frac{\psi}{2}\cos\frac{\chi}{2}\cos\frac{\phi}{2} - \cos\frac{\psi}{2}\sin\frac{\chi}{2}\sin\frac{\phi}{2} \\
     \cos\frac{\psi}{2}\sin\frac{\chi}{2}\cos\frac{\phi}{2} + \sin\frac{\psi}{2}\cos\frac{\chi}{2}\sin\frac{\phi}{2} \\
     \cos\frac{\psi}{2}\cos\frac{\chi}{2}\sin\frac{\phi}{2} - \sin\frac{\psi}{2}\sin\frac{\chi}{2}\cos\frac{\phi}{2}
   \end{pmatrix}

:math:`\mathbf{q}` and :math:`-\mathbf{q}` represent the same rotation. The
constructor ``CQuaternionDouble(qr, qx, qy, qz)`` throws if the quaternion is
not normalized, and flips its sign if needed so that :math:`q_r \geq 0`.
Conversions between poses and quaternions:

.. code-block:: cpp

   const CPose3D p(1.0, 2.0, 3.0, 90.0_deg, 0.0_deg, 0.0_deg);

   mrpt::math::CQuaternionDouble q;
   p.getAsQuaternion(q);  // the rotation part only
   std::cout << q.r() << " " << q.x() << " " << q.y() << " " << q.z() << "\n";

   const CPose3DQuat pq(1.0, 2.0, 3.0, q);  // translation + quaternion
   const auto p2 = CPose3D::FromQuaternionAndTranslation(q, 1.0, 2.0, 3.0);
   std::cout << pq << "\n" << p2 << "\n";

Output:

.. code-block:: text

   0.707107 0 0 0.707107
   (x,y,z,qr,qx,qy,qz)=(1.0000,2.0000,3.0000,0.7071,0.0000,0.0000,0.7071)
   (x,y,z,yaw,pitch,roll)=(1.0000,2.0000,3.0000,90.00deg,-0.00deg,0.00deg)

``CQuaternion::rpy(roll, pitch, yaw)`` gives the three angles: note the order
of its arguments. ``CQuaternion`` also has ``crossProduct()`` (the product of
two quaternions, which composes their rotations), ``rotatePoint()``,
``conj()``, ``ln()`` and ``exp()``. See also the example
`poses_quaternions_example <page_poses_quaternions_example.html>`_.

4. Pose composition
====================

4.1. The :math:`\oplus` and :math:`\ominus` operators
--------------------------------------------------------

Let :math:`\mathbf{a}` be the pose of a frame :math:`A` (a robot, say) in the
world, and :math:`\mathbf{b}` the pose of a frame :math:`B` (a sensor on the
robot) relative to :math:`A`. The **pose composition**
:math:`\mathbf{c} = \mathbf{a} \oplus \mathbf{b}` is the pose of :math:`B` in
the world, and the **inverse pose composition**
:math:`\mathbf{b} = \mathbf{c} \ominus \mathbf{a}` recovers the pose of
:math:`B` as seen from :math:`A`. In terms of homogeneous matrices:

.. math::

   \mathbf{T}_{\mathbf{a} \oplus \mathbf{b}} = \mathbf{T}_\mathbf{a} \mathbf{T}_\mathbf{b}
   \qquad
   \mathbf{T}_{\mathbf{c} \ominus \mathbf{a}} = \mathbf{T}_\mathbf{a}^{-1} \mathbf{T}_\mathbf{c}
   \qquad
   \mathbf{T}_{\ominus \mathbf{a}} = \mathbf{T}_\mathbf{a}^{-1}

where :math:`\ominus \mathbf{a}` (unary) is the **inverse** of
:math:`\mathbf{a}`, the pose of the world as seen from :math:`A`. When the
right operand is a point, the same operators transform its coordinates
between frames:

.. math::

   \mathbf{a} \oplus \mathbf{l} = \mathbf{R}_\mathbf{a} \mathbf{l} + \mathbf{t}_\mathbf{a}
   \qquad
   \mathbf{g} \ominus \mathbf{a} = \mathbf{R}_\mathbf{a}^\top (\mathbf{g} - \mathbf{t}_\mathbf{a})

For 2D poses :math:`\mathbf{a}=(x_a,y_a,\phi_a)`, these operations are:

.. math::

   \mathbf{a} \oplus \mathbf{b} =
   \begin{pmatrix}
     x_a + x_b \cos\phi_a - y_b \sin\phi_a \\
     y_a + x_b \sin\phi_a + y_b \cos\phi_a \\
     \phi_a + \phi_b
   \end{pmatrix}
   \qquad
   \mathbf{c} \ominus \mathbf{a} =
   \begin{pmatrix}
     (x_c - x_a) \cos\phi_a + (y_c - y_a) \sin\phi_a \\
     -(x_c - x_a) \sin\phi_a + (y_c - y_a) \cos\phi_a \\
     \phi_c - \phi_a
   \end{pmatrix}

.. math::

   \ominus \mathbf{a} =
   \begin{pmatrix}
     -x_a \cos\phi_a - y_a \sin\phi_a \\
     x_a \sin\phi_a - y_a \cos\phi_a \\
     -\phi_a
   \end{pmatrix}

with the resulting angles wrapped to :math:`[-\pi,\pi)`. Useful properties:
:math:`\oplus` is associative but **not commutative**;
:math:`(\mathbf{a} \oplus \mathbf{b}) \ominus \mathbf{a} = \mathbf{b}`;
:math:`\mathbf{a} \oplus (\mathbf{c} \ominus \mathbf{a}) = \mathbf{c}`; and
:math:`\mathbf{c} \ominus \mathbf{a} = (\ominus \mathbf{a}) \oplus \mathbf{c}`.

4.2. In C++
------------

The binary operators ``+`` and ``-`` implement :math:`\oplus` and
:math:`\ominus`, and the unary ``-`` the inverse:

.. code-block:: cpp

   const CPose2D A(1.0, 1.0, 90.0_deg);  // a robot, in the world frame
   const CPose2D B(2.0, 0.0, 0.0_deg);   // an object 2 m ahead, in the robot frame
   const CPose2D C = A + B;              // the object in the world: (1,3,90deg)
   const CPose2D B2 = C - A;             // back to the robot frame: equal to B

   const CPoint2D l(2.0, 0.0);  // a point 2 m ahead, in the robot frame
   const CPoint2D g = A + l;    // in the world: (1,3)
   const CPoint2D l2 = g - A;   // back to the robot frame: (2,0)

.. code-block:: cpp

   const CPose2D Ainv = -A;  // the inverse: A + Ainv is the identity
   CPose2D A2 = A;
   A2.inverse();  // the same, in place

   const CPose2D N = A.getOppositeScalar();  // (-x,-y,-phi): NOT the inverse

Two common mistakes:

- The unary ``-`` is the inverse transformation, **not** the negation of each
  component: here ``-A`` is :math:`(-1,1,-90^\circ)`, while
  ``getOppositeScalar()`` gives :math:`(-1,-1,-90^\circ)`. Likewise,
  ``CPose3D::addComponents()`` and ``operator*=`` operate on the components,
  and are not compositions.
- ``C - B`` is :math:`(\ominus \mathbf{b}) \oplus \mathbf{c}`, not
  :math:`\mathbf{c} \oplus (\ominus \mathbf{b})`. To undo the last composition
  of ``C = A + B``, that is, to recover ``A``, write ``C + (-B)``.

4.3. Mixing classes
--------------------

Points and poses, 2D and 3D, can be mixed in ``+`` and ``-`` for the
combinations listed below (rows: left operand; columns: right operand). Any
other combination does not compile: convert one of the operands explicitly
(see section 5). For example, ``CPose3D + CPose2D`` is not defined, but
``a + CPose3D(b)`` is.

.. list-table:: Result of ``a + b``
   :header-rows: 1
   :stub-columns: 1

   * - a \\ b
     - CPoint2D
     - CPoint3D
     - CPose2D
     - CPose3D
     - CPose3DQuat
   * - CPose2D
     - CPoint2D
     - CPoint3D
     - CPose2D
     - CPose3D
     -
   * - CPose3D
     - CPoint3D
     - CPoint3D
     -
     - CPose3D
     -
   * - CPose3DQuat
     -
     - CPoint3D
     -
     -
     - CPose3DQuat
   * - CPoint3D
     -
     - CPoint3D (*)
     -
     - CPose3D
     -

.. list-table:: Result of ``a - b``
   :header-rows: 1
   :stub-columns: 1

   * - a \\ b
     - CPoint3D
     - CPose2D
     - CPose3D
     - CPose3DQuat
   * - CPose2D
     -
     - CPose2D
     - CPose3D
     -
   * - CPose3D
     -
     -
     - CPose3D
     -
   * - CPose3DQuat
     -
     -
     -
     - CPose3DQuat
   * - CPoint2D
     -
     - CPoint2D
     -
     -
   * - CPoint3D
     - CPoint3D (*)
     -
     - CPoint3D
     - CPoint3D

(*) Between two points, ``+`` and ``-`` are the plain vector sum and
difference, which is what :math:`\oplus` and :math:`\ominus` become for pure
translations. The unary ``-`` (inverse) is defined for ``CPose2D``,
``CPose3D`` and ``CPose3DQuat``. Composing a 2D pose with a 3D one gives a 3D
result, and a point composed with a pose gives a point:

.. code-block:: cpp

   const CPose3D A(1.0, 2.0, 0.5, 30.0_deg, 0.0_deg, 0.0_deg);
   const CPose2D B(1.0, 0.0, 0.0_deg);

   const CPose3D C1 = B + A;           // defined: CPose2D + CPose3D gives a CPose3D
   const CPose3D C2 = A + CPose3D(B);  // A + B does not compile: promote B explicitly

   // Points as lightweight structs, without temporary objects:
   mrpt::math::TPoint3D g = A.composePoint({1.0, 0.0, 0.0});  // A (+) l
   mrpt::math::TPoint3D l = A.inverseComposePoint(g);         // g (-) A

4.4. Efficient variants and lightweight structs
-------------------------------------------------

- ``composePoint()`` and ``inverseComposePoint()`` transform points given as
  ``TPoint3D`` (or ``TPoint2D`` for 2D poses), or as separate coordinates. The
  ``CPose3D`` and ``CPose3DQuat`` versions can also return the Jacobians of the
  transformation.
- ``p.composeFrom(a, b)`` and ``p.inverseComposeFrom(c, a)`` store
  :math:`\mathbf{a} \oplus \mathbf{b}` and :math:`\mathbf{c} \ominus \mathbf{a}`
  in ``p`` without temporaries, and ``p += b`` is
  :math:`\mathbf{p} \leftarrow \mathbf{p} \oplus \mathbf{b}`.
- ``TPose2D`` and ``TPose3D`` support ``+`` and ``-`` between poses, and
  ``composePoint()`` and ``inverseComposePoint()``; ``TPose2D + TPoint2D``
  transforms a point. ``TPose3D`` also has the unary ``-`` (inverse), but
  ``TPose2D`` does not: ``-p`` converts ``p`` implicitly into a ``TPose3D``.
  Use ``TPose2D::Identity() - p``, or ``CPose2D``, to invert a 2D pose.
- Between the classes and the structs, ``CPose2D + TPoint2D`` and
  ``CPose3DQuat + TPoint3D`` are defined; otherwise, use ``composePoint()``.

5. Conversions
===============

Conversions between classes are done with explicit constructors, so that
information is never lost by accident:

.. code-block:: cpp

   const CPose2D p2(1.0, 2.0, 30.0_deg);
   const CPose3D p3(p2);      // 2D to 3D: z = pitch = roll = 0
   const CPose2D back(p3);    // 3D to 2D: z, pitch and roll are dropped
   const CPoint3D pos(p3);    // pose to point: the rotation is dropped
   const CPose3DQuat pq(p3);  // yaw/pitch/roll to quaternion

   const mrpt::math::TPose3D tp = p3.asTPose();  // class to lightweight struct
   const CPose3D p3b(tp);                        // and back

   // CPose3D p3c = p2;  // error: conversions must be explicit

- Classes to structs: ``asTPose()`` for poses, and ``asTPoint()`` for points.
- Structs to classes: the explicit constructors ``CPose2D(TPose2D)``,
  ``CPose3D(TPose3D)``, ``CPoint3D(TPoint3D)``, etc.; ``CPose3DQuat`` can also be
  built implicitly from a ``TPose3DQuat``.
- Between structs: ``TPose3D`` can be built implicitly from a ``TPose2D`` or a
  ``TPoint2D``; the other conversions, where they exist, are explicit.
- To and from matrices and quaternions: sections 3.3 and 3.4.
- To and from vectors: ``asVectorVal()`` returns all the parameters as a fixed-size
  vector (for ``CPose3D``: ``[x y z yaw pitch roll]``), and
  ``CPose3D::getAs12Vector()`` and ``setFrom12Vector()`` use the rotation
  matrix and the translation instead.
- To and from ROS messages: see :ref:`tutorial-mrpt-ros2`.

6. Distances and norms
=======================

.. code-block:: cpp

   const CPose2D a(1.0, 1.0, 0.0_deg);
   const CPose3D b(4.0, 5.0, 12.0, 90.0_deg, 0.0_deg, 0.0_deg);

   const double d = b.distanceTo(a);             // 13 (the 2D pose has z=0)
   const double d2 = b.sqrDistanceTo(a);         // 169
   const double dxy = b.distance2DTo(1.0, 1.0);  // 5 (z is ignored)
   const double n = b.norm();                    // 13.6015 = |(4,5,12)|

   // Shortest signed angle between two headings, in [-pi,pi]: here, pi/2
   const double dang = mrpt::math::angDistance(a.phi(), b.yaw());

These methods, common to all the point and pose classes, only use the
**positions**: ``distanceTo()`` and ``sqrDistanceTo()`` between two objects,
``distance2DTo(x,y)`` and ``distance3DTo(x,y,z)`` (and their ``...Square``
versions) to given coordinates, and ``norm()``, the distance to the origin.
For orientations, ``mrpt::math::wrapToPi()`` and ``mrpt::math::angDistance()``
handle the wrapping of angles. ``CPose3D::distanceEuclidean6D()`` compares the
six parameters as a vector, which is rarely meaningful for rotations. Instead,
the angle between two 3D orientations is the norm of the rotation vector
(logarithm map) of their relative rotation, from
`mrpt::poses::Lie <group_mrpt_poses_lie_grp.html>`_
(header ``<mrpt/poses/Lie/SO.h>``):

.. code-block:: cpp

   // Angle between the orientations of two CPose3D poses p1 and p2, in [0,pi]:
   const double ang = Lie::SO<3>::log((p2 - p1).getRotationMatrix()).norm();

7. Printing and parsing
========================

All points and poses can be printed with ``operator<<``, with angles in
degrees:

.. code-block:: cpp

   const CPose3D p(1.0, 2.0, 3.0, 90.0_deg, 0.0, 0.0);

   std::cout << CPoint3D(p) << "\n";
   std::cout << CPose2D(p) << "\n";
   std::cout << p << "\n";
   std::cout << CPose3DQuat(p) << "\n";
   std::cout << p.asTPose() << "\n";  // the structs print like asString()

   std::cout << p.asString() << "\n";
   const auto p2 = CPose3D::FromString("[1 2 3 90 0 0]");  // angles in degrees

Output:

.. code-block:: text

   (1,2,3)
   (1.000,2.000,90.00deg)
   (x,y,z,yaw,pitch,roll)=(1.0000,2.0000,3.0000,90.00deg,0.00deg,0.00deg)
   (x,y,z,qr,qx,qy,qz)=(1.0000,2.0000,3.0000,0.7071,0.0000,0.0000,0.7071)
   [1.000000 2.000000 3.000000 90.000000 0.000000 0.000000]
   [1.000000 2.000000 3.000000 90.000000 0.000000 0.000000]

``asString()`` returns a compact text form, ``[x y z yaw pitch roll]`` for
``CPose3D``, and ``fromString()`` (or the static ``FromString()``) parses it,
also with the angles in degrees. This is handy for configuration files and the
command line.

8. Example: a camera on a mobile robot
=======================================

.. image:: images/tutorial_2d_3d_geometry_robot_camera.png
   :alt: A robot with a camera observes a landmark

A robot moves on a flat floor, so its pose is 2D, :math:`\mathbf{R}`. It
carries a camera at the 3D pose :math:`\mathbf{C}` relative to the robot. We
want the coordinates :math:`\mathbf{L}'` of a landmark, whose position in the
world :math:`\mathbf{L}` is known, as seen from the camera:

.. math::

   \mathbf{L}' = \mathbf{L} \ominus (\mathbf{R} \oplus \mathbf{C})

Composing back must give the original landmark,
:math:`\mathbf{R} \oplus \mathbf{C} \oplus \mathbf{L}' = \mathbf{L}`.
The camera is mounted with yaw :math:`=-90^\circ`, pitch :math:`=0` and
roll :math:`=-90^\circ`, which turns the robot frame (:math:`+X` forward,
:math:`+Z` up) into the usual camera frame (:math:`+Z` forward, :math:`+X` right,
:math:`+Y` down). The complete program is:

.. code-block:: cpp

   #include <mrpt/poses/CPoint3D.h>
   #include <mrpt/poses/CPose2D.h>
   #include <mrpt/poses/CPose3D.h>

   #include <iostream>

   using namespace mrpt::literals;  // _deg
   using namespace mrpt::poses;

   int main()
   {
     // The landmark, in the world frame (x,y,z):
     const CPoint3D L(0.0, 4.0, 2.0);
     // The robot pose on the ground (x,y,phi):
     const CPose2D R(2.0, 1.0, 45.0_deg);
     // The camera pose on the robot (x,y,z,yaw,pitch,roll):
     const CPose3D C(0.5, 0.5, 1.5, -90.0_deg, 0.0_deg, -90.0_deg);

     const CPose3D RC = R + C;    // the camera, in the world frame
     const CPoint3D Lc = L - RC;  // the landmark, in the camera frame

     std::cout << "R (+) C        = " << RC << "\n";
     std::cout << "L'             = " << Lc << "\n";
     std::cout << "R (+) C (+) L' = " << (RC + Lc) << "\n";
     std::cout << "distance       = " << RC.distanceTo(L) << "\n";
   }

To build it, link against ``mrpt::mrpt_poses`` as explained in
:ref:`mrpt_from_cmake`. Its output:

.. code-block:: text

   R (+) C        = (x,y,z,yaw,pitch,roll)=(2.0000,1.7071,1.5000,-45.00deg,0.00deg,-90.00deg)
   L'             = (-3.03553,-0.5,0.207107)
   R (+) C (+) L' = (-1.94289e-16,4,2)
   distance       = 3.0834

In the camera frame, the landmark is 3 m to the left (:math:`x'<0`), 0.5 m
above (:math:`y'<0`), and only 0.2 m in front of the camera (:math:`z'>0`).
The example
`poses_geometry_3D_example <page_poses_geometry_3D_example.html>`_ contains a
similar program.

9. See also
============

- `mrpt-poses <group_mrpt_poses_grp.html>`_: the list of classes of the
  library, including pose interpolation and trajectories.
- :ref:`tutorial-pdf-over-poses`: Gaussians, particles and other probability
  distributions over points and poses, and the propagation of uncertainty
  through :math:`\oplus` and :math:`\ominus`.
- `mrpt::poses::Lie <group_mrpt_poses_lie_grp.html>`_: the exponential and
  logarithm maps of SO(2), SO(3), SE(2) and SE(3), and their Jacobians, for
  on-manifold optimization. See also the example
  `poses_se3_lie_example <page_poses_se3_lie_example.html>`_.
- `mrpt::poses::SE_average <class_mrpt_poses_SE_average.html>`_: averages of
  several poses.
- `math_slerp_example <page_math_slerp_example.html>`_: interpolation between
  two 3D poses.
- J.L. Blanco-Claraco, `"A tutorial on SE(3) transformation parameterizations
  and on-manifold optimization" <https://arxiv.org/abs/2103.15980>`_, Technical
  report 012010, University of Malaga: the derivations of most of the formulas
  and Jacobians implemented in MRPT.
