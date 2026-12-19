"""
mrpt.kinematics — Vehicle kinematic models and simulators.

Provides:
  - CVehicleVelCmd            : Base class of velocity commands
  - CVehicleVelCmd_DiffDriven : Velocity command for differential-drive robots
  - CVehicleVelCmd_Holo       : Velocity command for holonomic robots
  - CVehicleSimulVirtualBase  : Abstract base for vehicle simulators
  - CVehicleSimul_DiffDriven  : Differential-drive robot simulator
  - CVehicleSimul_Holo        : Holonomic robot simulator

Example — simulate a diff-drive robot::

    import mrpt.kinematics as kin
    import mrpt.math

    robot = kin.CVehicleSimul_DiffDriven()
    robot.movementCommand(lin_vel=0.5, ang_vel=0.1)
    for _ in range(100):
        robot.simulateOneTimeStep(dt=0.01)
    pose = robot.getCurrentGTPose()
    print(f"Pose: ({pose.x:.3f}, {pose.y:.3f}, {pose.phi:.3f})")
"""

import mrpt.math  # noqa: F401  (TTwist2D and other math types used in kinematics)
import mrpt.serialization  # noqa: F401  (CSerializable, base of CVehicleVelCmd)
import mrpt.viz  # noqa: F401  (its C++ library is loaded with this one)

from mrpt.kinematics._bindings import (
    CVehicleSimul_DiffDriven,
    CVehicleSimul_Holo,
    CVehicleSimulVirtualBase,
    CVehicleVelCmd,
    CVehicleVelCmd_DiffDriven,
    CVehicleVelCmd_Holo,
)

__all__ = [
    "CVehicleVelCmd",
    "CVehicleVelCmd_DiffDriven",
    "CVehicleVelCmd_Holo",
    "CVehicleSimulVirtualBase",
    "CVehicleSimul_DiffDriven",
    "CVehicleSimul_Holo",
]
