from __future__ import annotations
import mrpt.img
import mrpt.viz
import numpy
import typing
__all__: list[str] = ['CFBORender', 'CFBORenderHDRParameters', 'CFBORenderParameters']
class CFBORenderParameters:
    """
    Parameters for CFBORender constructor.
    """
    contextDebug: bool
    contextMajorVersion: int
    contextMinorVersion: int
    create_EGL_context: bool
    deviceIndexToUse: int
    height: int
    raw_depth: bool
    width: int
    def __init__(self, width: int = 800, height: int = 600) -> None:
        """
        Builds the parameters for the given image size.
        """
    @property
    def samples(self) -> int:
        """
        Antialiasing of RGB images: samples per pixel (1: none)
        """
    @samples.setter
    def samples(self, arg0: int) -> None:
        ...
class CFBORenderHDRParameters:
    """
    How the light of the scene becomes an image, see CFBORender.setHDR().
    """
    class ExposureMode:
        """
        Members:
        
          Manual : Fixed: exposureEV
        
          Automatic : Measured in each image, see autoKey
        """
        Automatic: typing.ClassVar[CFBORenderHDRParameters.ExposureMode]
        Manual: typing.ClassVar[CFBORenderHDRParameters.ExposureMode]
        __members__: typing.ClassVar[dict[str, CFBORenderHDRParameters.ExposureMode]]
        def __eq__(self, other: typing.Any) -> bool:
            ...
        def __getstate__(self) -> int:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: int) -> None:
            ...
        def __int__(self) -> int:
            ...
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: int) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class ToneCurve:
        """
        Members:
        
          Clip : Proportional to the light, clipped at white
        
          Filmic : A soft shoulder towards white, as in real cameras
        """
        Clip: typing.ClassVar[CFBORenderHDRParameters.ToneCurve]
        Filmic: typing.ClassVar[CFBORenderHDRParameters.ToneCurve]
        __members__: typing.ClassVar[dict[str, CFBORenderHDRParameters.ToneCurve]]
        def __eq__(self, other: typing.Any) -> bool:
            ...
        def __getstate__(self) -> int:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: int) -> None:
            ...
        def __int__(self) -> int:
            ...
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: int) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    def __init__(self) -> None:
        """
        Default parameters, with HDR disabled.
        """
    @property
    def autoAdaptation(self) -> float:
        """
        How much the automatic exposure and white balance change in each image, from 0 (locked) to 1 (at once).
        """
    @autoAdaptation.setter
    def autoAdaptation(self, arg0: float) -> None:
        ...
    @property
    def autoKey(self) -> float:
        """
        Automatic exposure: the log-average luminance of the image is mapped to this value.
        """
    @autoKey.setter
    def autoKey(self, arg0: float) -> None:
        ...
    @property
    def autoMaxEV(self) -> float:
        """
        Automatic exposure: maximum value, in the units of exposureEV.
        """
    @autoMaxEV.setter
    def autoMaxEV(self, arg0: float) -> None:
        ...
    @property
    def autoMinEV(self) -> float:
        """
        Automatic exposure: minimum value, in the units of exposureEV.
        """
    @autoMinEV.setter
    def autoMinEV(self, arg0: float) -> None:
        ...
    @property
    def enabled(self) -> bool:
        """
        If false (default), light above 1 is clipped, and all the other parameters are ignored.
        """
    @enabled.setter
    def enabled(self, arg0: bool) -> None:
        ...
    @property
    def exposureEV(self) -> float:
        """
        Manual exposure, in stops: the light is multiplied by 2^exposureEV.
        """
    @exposureEV.setter
    def exposureEV(self, arg0: float) -> None:
        ...
    @property
    def exposureMode(self) -> CFBORenderHDRParameters.ExposureMode:
        """
        Fixed or automatic (default) exposure.
        """
    @exposureMode.setter
    def exposureMode(self, arg0: CFBORenderHDRParameters.ExposureMode) -> None:
        ...
    @property
    def glow(self) -> float:
        """
        Fraction of the light, in [0,1], that the lens spreads around its actual position.
        """
    @glow.setter
    def glow(self, arg0: float) -> None:
        ...
    @property
    def toneCurve(self) -> CFBORenderHDRParameters.ToneCurve:
        """
        How the light is converted into image intensities.
        """
    @toneCurve.setter
    def toneCurve(self, arg0: CFBORenderHDRParameters.ToneCurve) -> None:
        ...
    @property
    def whiteBalance(self) -> float:
        """
        Automatic white balance, from 0 (disabled, default) to 1 (the average color becomes gray).
        """
    @whiteBalance.setter
    def whiteBalance(self, arg0: float) -> None:
        ...
class CFBORender:
    """
    Render 3D scenes off-screen directly to RGB and/or RGB+D images.
    """
    @typing.overload
    def __init__(self, width: int = 800, height: int = 600) -> None:
        """
        Convenience constructor with just dimensions.
        """
    @typing.overload
    def __init__(self, parameters: CFBORenderParameters) -> None:
        """
        Constructor with all the parameters, e.g. to enable antialiasing.
        """
    def clearCameraOverride(self) -> None:
        """
        Clear any camera override, reverting to using the scene's viewport camera.
        """
    def getHDR(self) -> CFBORenderHDRParameters:
        """
        Returns a copy of the parameters set in setHDR().
        """
    def hasCameraOverride(self) -> bool:
        """
        Returns true if a camera override is set.
        """
    def height(self) -> int:
        """
        Returns the current render height in pixels.
        """
    def invalidateCompiledScene(self) -> None:
        """
        Force recompilation of the scene on next render.
        """
    def lastExposureEV(self) -> float:
        """
        The exposure, in stops, of the last RGB image rendered with HDR enabled.
        """
    def render_RGB(self, scene: mrpt.viz.Scene) -> mrpt.img.CImage:
        """
        Render scene to an RGB CImage
        """
    def render_RGBD(self, scene: mrpt.viz.Scene) -> tuple[mrpt.img.CImage, numpy.ndarray]:
        """
        Render scene to a tuple (RGB CImage, depth float32 NumPy array)
        """
    def render_RGB_linear(self, scene: mrpt.viz.Scene) -> numpy.ndarray:
        """
        Render the light that reaches each pixel, as linear values not clipped at 1: a float32 NumPy array (rows, cols, 3)
        """
    def render_depth(self, scene: mrpt.viz.Scene) -> numpy.ndarray:
        """
        Render scene to a depth map: a float32 NumPy array (rows, cols)
        """
    def setCamera(self, camera: mrpt.viz.CCamera) -> None:
        """
        Set the camera to use for rendering, overriding the scene's viewport camera.
        """
    def setHDR(self, params: CFBORenderHDRParameters) -> None:
        """
        Enables rendering without clipping the light at 1, and sets how that light is converted into images: exposure, white balance, lens glow, and tone curve.
        """
    def width(self) -> int:
        """
        Returns the current render width in pixels.
        """
