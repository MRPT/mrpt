.. _env_vars:

====================================================
Environment variables that MRPT looks for
====================================================

The following environment variables change some MRPT behaviors at run time, without rebuilding.
For Boolean flags, unless noted otherwise, ``true``, ``True``, ``TRUE`` or a value starting with a
nonzero integer (e.g. ``1``; also ``1.5``) mean "true", an empty value selects the default, and
anything else means "false".
Variables marked with "(any value)" are enabled just by being defined.

.. contents:: :local:


Debugging and diagnostics
-------------------------

- ``MRPT_BACKTRACE_DISABLE_BFD``: Set to ``1`` to disable BFD while generating stack backtraces
  (``mrpt::callStackBackTrace()``, used in exception messages), falling back to ``dladdr()``.

- ``MRPT_BACKTRACE_PRINT_ADDRESS``: Set to ``1`` to show program counter addresses in stack
  backtraces (``mrpt::TCallStackBackTrace::asString()``).

- ``MRPT_DEBUG_IMG_LAZY_LOAD``: Prints traces whenever an ``mrpt::img::CImage`` with delay-load
  (external) content is created, loaded or destroyed.

- ``MRPT_DEBUG_OBSIMG_LAZY_LOAD``: Prints traces whenever an ``mrpt::obs::CObservationImage``
  with delay-load content is loaded or unloaded.

- ``MRPT_DEBUG_OBSPTS_LAZY_LOAD``: Prints traces whenever an
  ``mrpt::obs::CObservationPointCloud`` with delay-load content is loaded or unloaded.

- ``MRPT_EXPR_VERBOSE``: Set to ``1`` to print debug traces from
  `mrpt::expr::CRuntimeCompiledExpression::eval() <class_mrpt_expr_CRuntimeCompiledExpression.html>`_.
  Any other value is a ``|``-separated list of substrings: only the expressions that contain one
  of them are traced.

- ``MRPT_YAML_PARSER_VERBOSE``: Set to ``1`` to print debug information while parsing YAML
  documents with `mrpt::containers::yaml <class_mrpt_containers_yaml.html>`_.


Point clouds and images
-----------------------

- ``MRPT_IMG_LIBJPEG_TURBO``: Set to ``0`` to decode JPEG images with stb_image instead of
  libjpeg-turbo, in builds with libjpeg-turbo support. Default: ``1``.

- ``MRPT_POINTS_CLOUDINI``: Set to ``0`` to store point maps uncompressed when serializing them
  (for example, into rawlogs or ``.simplemap`` files), instead of compressing large clouds with
  `Cloudini <https://github.com/facontidavide/cloudini>`_. Default: ``1``. These three variables
  set the initial values of ``mrpt::maps::CPointsMap::serializationOptions()``.

- ``MRPT_POINTS_CLOUDINI_MIN_POINTS``: Point clouds with fewer points than this are stored
  uncompressed. ``0`` compresses all of them, as long as compression is enabled
  (``MRPT_POINTS_CLOUDINI``) and MRPT was built with Cloudini. Default: ``250000``.

- ``MRPT_POINTS_CLOUDINI_XYZ_RESOLUTION``: Quantization step, in meters, of the compressed x, y,
  z coordinates (the maximum error is half of it). Default: ``0.0001``.


Sensors (mrpt::hwdrivers)
-------------------------

- ``MRPT_CCAMERA_KINECT_TIMEOUT_MS``: Timeout, in milliseconds, to wait for a new frame from a
  Kinect sensor grabbed through ``mrpt::hwdrivers::CCameraSensor``. Default: ``3000``.

- ``MRPT_HWDRIVERS_DEFAULT_LEAP_SECONDS``: Offset from GPS time to UTC time, in seconds, used by
  the Novatel OEM6 parser of ``mrpt::hwdrivers::CGPSInterface`` until a GNSS message reports it.
  Default: ``18`` (valid since January 2017).

- ``MRPT_HWDRIVERS_VERBOSE``: Set to ``1`` to enable verbose output from the
  ``mrpt::hwdrivers`` sensor classes and ``rawlog-grabber``. Default: ``0``. Only values starting with
  a nonzero integer mean "true" (not ``true``).


3D rendering (OpenGL)
---------------------

- ``MRPT_FBORENDER_SHOW_DEVICES``: Set to ``true`` so that ``mrpt::opengl::CFBORender`` prints
  the available GPU devices when created.

- ``MRPT_FBORENDER_USE_LUT``: Set to ``false`` so that ``mrpt::opengl::CFBORender`` converts
  OpenGL depth values to linear distances with the exact formula, instead of a discretized
  lookup table (faster for large images). Default: ``true``.

- ``MRPT_OPENGL_NO_INSTANCING``: Set to ``1`` to disable instanced rendering of repeated
  objects, e.g. to rule it out when debugging rendering problems.

- ``MRPT_OPENGL_VERBOSE``: Set to ``1`` to print debug traces about OpenGL textures.

- ``MRPT_REVEAL_OPENGL_BUFFER_LEAKS`` (any value): Prints a warning whenever an OpenGL resource
  is destroyed from a thread other than the one that created it. Destroying it there would crash
  the program, so it is silently skipped instead, leaking the resource. This variable helps
  finding application designs that do not create and destroy OpenGL resources in the rendering
  thread.

- ``MRPT_SHADER_VERBOSE``: Set to ``1`` to print debug traces about shader programs.

- ``MRPT_TEXTURE_MAX_ANISOTROPY``: Maximum anisotropic filtering of mipmapped textures
  (default: ``16``, clamped to what the GPU supports). It keeps textures sharp when seen at
  grazing angles, e.g. the ground far away. Set to ``1`` to disable it, e.g. for faster software
  rendering.

- ``MRPT_VIEWPORT_VERBOSE``: Set to ``1`` to print debug traces about the rendering of viewports.


GUI windows
-----------

- ``MRPT_IMGUI_FILE_DIALOG``: Forces the backend of the file dialogs of ImGui applications
  (`mrpt::imgui::CImGuiFileDialog <class_mrpt_imgui_CImGuiFileDialog.html>`_): ``native`` (the
  dialogs of the system) or ``imgui`` (drawn with ImGui). By default, native dialogs are used
  when available.

- ``MRPT_IMGUI_MAX_FRAMES``: ImGui applications based on
  `mrpt::imgui::CImGuiAppShell <class_mrpt_imgui_CImGuiAppShell.html>`_ exit after this number
  of frames (useful for automated tests and screenshots).

- ``MRPT_IMGUI_SCREENSHOT``: In those same applications, saves the last frame to this image
  file before exiting.

- ``MRPT_WX_SUBSYSTEM_VERBOSE``: Set to ``1`` to print debug traces from the wxWidgets thread
  behind ``mrpt::gui`` windows.

- ``MRPT_WXSUBSYS_TIMEOUT_MS``: Timeout, in milliseconds, to wait for the wxWidgets thread
  behind ``mrpt::gui`` windows to start, and for it to create each window, before reporting an
  error. Defaults: ``5000`` and ``6000`` respectively in Release builds, ``30000`` in Debug
  builds.


Unit tests
----------

These only affect MRPT's own :ref:`unit tests <unit_testing>`. Set them to exactly ``1``
(``true`` does not work):

- ``MRPT_SKIP_GUI_TESTS``: Set to ``1`` to skip the tests that open windows (e.g. in remote
  sessions without a display). The ``mrpt_gui`` tests only check that the value starts with
  ``1``, while the ``mrpt_imgui`` ones need exactly ``1``.

- ``MRPT_UPDATE_RENDER_REFERENCES``: Set to ``1`` so that the rendering tests of
  ``mrpt_opengl`` overwrite their reference images with the new results, instead of comparing
  against them.
