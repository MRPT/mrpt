^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_imgui
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-26)
------------------
* package.xml: declare all the MRPT packages used directly (`#1554 <https://github.com/MRPT/mrpt/issues/1554>`_)
* Contributors: Jose Luis Blanco-Claraco

3.8.1 (2026-12-11)
------------------

3.8.0 (2026-12-01)
------------------

3.7.0 (2026-11-28)
------------------

3.6.4 (2026-11-20)
------------------

3.6.3 (2026-11-13)
------------------

3.6.2 (2026-11-07)
------------------

3.6.1 (2026-11-01)
------------------
* Grow into a Dear ImGui application framework: CImGuiAppShell, CImGuiBackgroundScene, CImGuiTimeline, CImGuiPlotPanel, CImGuiImageView, CImGuiLogConsole, CImGuiFileDialog, AsyncTask
* New CImGuiAboutDialog, CImGuiMessageQueue, status bar and frame grab helpers
* CImGuiSceneView: optional 6DOF camera pose override (`#1482 <https://github.com/MRPT/mrpt/issues/1482>`_)
* CImGuiTimeline: step through keys sharing the same time
* AsyncTask::cancelAndWait(); visible edges for plot bands
* Message boxes ignore the key press that opened them
* Contributors: Jose Luis Blanco-Claraco

3.6.0 (2026-10-28)
------------------

3.5.3 (2026-10-16)
------------------

3.5.2 (2026-10-11)
------------------

3.5.1 (2026-10-09)
------------------
* CImGuiSceneView background mode restores the active texture unit
* Contributors: Jose Luis Blanco-Claraco

3.5.0 (2026-10-07)
------------------
* imgui: unbind ImGui's sampler before rendering the scene as background
* mrpt_imgui: depend on mrpt_imgui_vendor
* imgui: renderAsBackground() uses the viewport of its window; document sRGB need
* imgui: CImGuiSceneView::renderAsBackground() renders straight into the framebuffer
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-10-04)
------------------
* mrpt_imgui: move CImGuiSceneView GL calls out of the inline header
* Contributors: Jose Luis Blanco-Claraco

3.3.1 (2026-09-29)
------------------

3.3.0 (2026-09-26)
------------------
* Merge pull request `#1419 <https://github.com/MRPT/mrpt/issues/1419>`_ from MRPT/fix/windows-imgui-glew-link
* fix(mrpt_imgui): add bundled GLEW target to the CMake export set
* fix(mrpt_imgui): propagate bundled GLEW link on Windows to consumers
* changelogs
* Contributors: Jose Luis Blanco-Claraco

3.2.0 (2026-09-16)
------------------
* Merge branch 'develop' into fix/stereo-rectify-map-axis-swap
* Contributors: Jose Luis Blanco-Claraco

3.1.4 (2026-09-04)
------------------

3.1.3 (2026-08-12)
------------------

3.1.2 (2026-07-07)
------------------

3.1.1 (2026-07-04)
------------------

3.1.0 (2026-07-03)
------------------

3.0.4 (2026-06-17)
------------------

3.0.3 (2026-06-15)
------------------

3.0.2 (2026-06-11)
------------------

3.0.1 (2026-06-11)
------------------

3.0.0 (2026-06-06)
------------------

2.20.0 (2026-06-06)
-------------------
* Last release of the 2.x series. Starting from 3.0.0, changes are tracked
  in each module's own CHANGELOG.rst file.
* Contributors: Jose Luis Blanco-Claraco

