"""
mrpt-poses Python API.
"""

# pybind11 uses a process-global type registry: base classes must be
# registered before derived classes.  CPose2D et al. inherit from
# CSerializable (mrpt.serialization) which itself relies on CObject
# (mrpt.rtti).  Import those modules first so their types are known
# to pybind11 before _bindings registers the poses hierarchy.
import numpy as np

import mrpt.rtti          # noqa: F401  (CObject)
import mrpt.serialization  # noqa: F401  (CSerializable)
import mrpt.math           # noqa: F401  (CMatrixFixed used by getRotationMatrix, etc.)
import mrpt.bayes          # noqa: F401  (CParticleFilterCapable, base of the particle PDFs)

# Import the compiled pybind11 module
from . import _bindings as _b

# ----- Classes -----
# 2D Poses
CPose2D = _b.CPose2D

# 3D Poses
CPose3D = _b.CPose3D

# Quaternion pose
CPose3DQuat = _b.CPose3DQuat

# Points
CPoint2D = _b.CPoint2D
CPoint3D = _b.CPoint3D

# PDFs
CPosePDF = _b.CPosePDF
CPose3DPDF = _b.CPose3DPDF
CPose3DPDFGaussian = _b.CPose3DPDFGaussian
CPose3DPDFGaussianInf = _b.CPose3DPDFGaussianInf
CPosePDFGaussian = _b.CPosePDFGaussian
CPosePDFGaussianInf = _b.CPosePDFGaussianInf
CPosePDFParticles = _b.CPosePDFParticles
CPose3DPDFParticles = _b.CPose3DPDFParticles
CPosePDFSOG = _b.CPosePDFSOG

# Interpolators
TInterpolatorMethod = _b.TInterpolatorMethod
imSpline = _b.imSpline
imLinear2Neig = _b.imLinear2Neig
imLinear4Neig = _b.imLinear4Neig
imSSLLLL = _b.imSSLLLL
imSSLSLL = _b.imSSLSLL
imLinearSlerp = _b.imLinearSlerp
imSplineSlerp = _b.imSplineSlerp
CPose2DInterpolator = _b.CPose2DInterpolator
CPose3DInterpolator = _b.CPose3DInterpolator

# Random sampling
CPoseRandomSampler = _b.CPoseRandomSampler

# Averaging
SE_average2 = _b.SE_average2
SE_average3 = _b.SE_average3


# NumPy conversion, with the values of the equivalent mrpt.math types: [x, y,
# phi], [x, y, z, yaw, pitch, roll], [x, y, z, qr, qx, qy, qz], [x, y], [x, y, z]
def _pose_array(self, dtype=None, **kw):
    return np.asarray(self.asTPose(), dtype=dtype)


for _cls in (CPose2D, CPose3D, CPose3DQuat):
    _cls.__array__ = _pose_array
CPoint2D.__array__ = lambda self, dtype=None, **kw: np.array([self.x, self.y], dtype=dtype)
CPoint3D.__array__ = lambda self, dtype=None, **kw: np.array(
    [self.x, self.y, self.z], dtype=dtype)
del _cls, _pose_array

# ----- Optional __all__ -----
__all__ = [
    "CPose2D",
    "CPose3D",
    "CPose3DQuat",
    "CPoint2D",
    "CPoint3D",
    "CPosePDF",
    "CPose3DPDF",
    "CPose3DPDFGaussian",
    "CPose3DPDFGaussianInf",
    "CPosePDFGaussian",
    "CPosePDFGaussianInf",
    "CPosePDFParticles",
    "CPose3DPDFParticles",
    "CPosePDFSOG",
    "TInterpolatorMethod",
    "imSpline",
    "imLinear2Neig",
    "imLinear4Neig",
    "imSSLLLL",
    "imSSLSLL",
    "imLinearSlerp",
    "imSplineSlerp",
    "CPose2DInterpolator",
    "CPose3DInterpolator",
    "CPoseRandomSampler",
    "SE_average2",
    "SE_average3",
]
