import mrpt.math   # noqa: F401  (TPoint2D, TPose2D, TTwist2D)
import mrpt.poses  # noqa: F401  (CPose2D)
import mrpt.kinematics  # noqa: F401  (CVehicleVelCmd)
import mrpt.maps  # noqa: F401  (its C++ library is loaded with this one)

from . import _bindings as _b

# Waypoint structures
TWaypoint = _b.TWaypoint
TWaypointSequence = _b.TWaypointSequence
TWaypointStatus = _b.TWaypointStatus

# PTG base class + factory
CParameterizedTrajectoryGenerator = _b.CParameterizedTrajectoryGenerator

# Navigation log record
CLogFileRecord = _b.CLogFileRecord

__all__ = [
    'TWaypoint',
    'TWaypointSequence',
    'TWaypointStatus',
    'CParameterizedTrajectoryGenerator',
    'CLogFileRecord',
]
