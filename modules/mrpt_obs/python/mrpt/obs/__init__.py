"""
mrpt.obs — Python bindings for MRPT sensor observations and actions.
"""

import mrpt.rtti          # noqa: F401
import mrpt.serialization  # noqa: F401
import mrpt.config         # noqa: F401 (CLoadableOptions, base of the map definitions)
import mrpt.math           # noqa: F401 (TTwist3D, CMatrixDouble33, ...)
import mrpt.img            # noqa: F401 (CImage, TCamera in camera observations)
import mrpt.poses          # noqa: F401 (CPose3D used in sensor poses)
import mrpt.viz            # noqa: F401 (its C++ library is loaded with this one)
import mrpt.io             # noqa: F401 (CRawlog.iterateFile)

from . import _bindings as _b

# Base classes
CObservation = _b.CObservation
CAction = _b.CAction

# Range sensor observations
CObservation2DRangeScan = _b.CObservation2DRangeScan
CObservation3DRangeScan = _b.CObservation3DRangeScan
T3DPointsProjectionParams = _b.T3DPointsProjectionParams

# GNSS
CObservationGPS = _b.CObservationGPS
GnssFixType = _b.GnssFixType
gnss = _b.gnss

# Camera observations
CObservationImage = _b.CObservationImage
CObservationStereoImages = _b.CObservationStereoImages
CObservationVelodyneScan = _b.CObservationVelodyneScan
CObservationRotatingScan = _b.CObservationRotatingScan
VelodyneCalibration = _b.VelodyneCalibration
VelodyneGeneratePointCloudParameters = _b.VelodyneGeneratePointCloudParameters

# IMU
CObservationIMU = _b.CObservationIMU
TIMUDataIndex = _b.TIMUDataIndex

# Odometry / Pose
CObservationOdometry = _b.CObservationOdometry
CObservationRobotPose = _b.CObservationRobotPose

# Actions
CActionRobotMovement2D = _b.CActionRobotMovement2D
CActionRobotMovement3D = _b.CActionRobotMovement3D
CActionCollection = _b.CActionCollection

# Containers and datasets
CSensoryFrame = _b.CSensoryFrame
CRawlog = _b.CRawlog


def _iterateFile(fileName):
    """Reads a rawlog file one entry at a time, without loading it all in memory.

    Yields the objects stored in the file, in order: observations (classes
    derived from CObservation) in rawlogs of observations, or CActionCollection
    and CSensoryFrame objects in rawlogs of (actions, sensory frame) pairs.
    The file may be compressed (gzip or zstd). Raises an exception on any error,
    including a file that ends in the middle of an object, or truncated or
    corrupted compressed data. Example::

        for obj in CRawlog.iterateFile("dataset.rawlog"):
            if isinstance(obj, CObservationIMU):
                print(obj.timestamp, obj.get(TIMUDataIndex.IMU_WZ))
    """
    import os

    fileName = os.fspath(fileName)
    if not os.path.isfile(fileName):
        raise FileNotFoundError(f"Rawlog file not found: {fileName}")
    stream = mrpt.io.CCompressedInputStream(fileName)
    try:
        archive = mrpt.io.archiveFrom(stream)
        while True:
            start = stream.getUncompressedPosition()
            try:
                obj = archive.ReadObject()
            except EOFError:
                if stream.getUncompressedPosition() != start:
                    raise RuntimeError(
                        f"Unexpected end of file in the middle of an object: {fileName}"
                    ) from None
                return
            if isinstance(obj, CRawlog):
                # An old format: the whole dataset as a single CRawlog object
                yield from obj
            else:
                yield obj
    finally:
        stream.close()


_iterateFile.__name__ = "iterateFile"
_iterateFile.__qualname__ = "CRawlog.iterateFile"
CRawlog.iterateFile = staticmethod(_iterateFile)
del _iterateFile

# Metric map definitions and view-based maps (namespace mrpt::maps in C++, but
# part of the mrpt_obs library). Also re-exported by mrpt.maps.
CSimpleMap = _b.CSimpleMap
TMapGenericParams = _b.TMapGenericParams
TMetricMapInitializer = _b.TMetricMapInitializer
TSetOfMetricMapInitializers = _b.TSetOfMetricMapInitializers

__all__ = [
    "CObservation",
    "CObservation2DRangeScan",
    "CObservation3DRangeScan",
    "T3DPointsProjectionParams",
    "CObservationGPS",
    "GnssFixType",
    "gnss",
    "CObservationImage",
    "CObservationStereoImages",
    "CObservationVelodyneScan",
    "CObservationRotatingScan",
    "VelodyneCalibration",
    "VelodyneGeneratePointCloudParameters",
    "CObservationIMU",
    "TIMUDataIndex",
    "CObservationOdometry",
    "CObservationRobotPose",
    "CAction",
    "CActionRobotMovement2D",
    "CActionRobotMovement3D",
    "CActionCollection",
    "CSensoryFrame",
    "CRawlog",
    "CSimpleMap",
    "TMapGenericParams",
    "TMetricMapInitializer",
    "TSetOfMetricMapInitializers",
]

# CObservationPointCloud and the map types TSetOfMetricMapInitializers uses
# are in mrpt.maps, which imports this module: import them last.
try:
    from mrpt.maps._bindings import CObservationPointCloud  # noqa: E402
    import mrpt.maps  # noqa: F401, E402
except ImportError:  # mrpt.maps not installed
    pass
else:
    __all__.append("CObservationPointCloud")
