.. _tutorial-3d-navigation-cheatsheet:

======================================================
MRPT 3D viewport navigation: mouse and keyboard usage
======================================================

All the 3D views of MRPT share the same mouse bindings: the GUI applications
(based on Dear ImGui, wxWidgets or Qt), and the windows
`mrpt::gui::CDisplayWindow3D <class_mrpt_gui_CDisplayWindow3D.html>`_ and
`mrpt::gui::CDisplayWindowGUI <class_mrpt_gui_CDisplayWindowGUI.html>`_ of
user programs. The camera orbits around a "look-at" point, from a given
distance (zoom), azimuth and elevation.

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Action
     - Mouse
   * - **Orbit** (change azimuth and elevation)
     - Left button + drag
   * - **Pan** (move the look-at point in the XY plane)
     - Right or middle button + drag
   * - **Zoom** in / out
     - Wheel, or Shift + left button + drag up / down
   * - **Move up / down** (move the look-at point along the Z axis)
     - Shift + wheel
   * - **Look around** (rotate the camera while its position stays fixed)
     - Ctrl + left button + drag
   * - **Roll** (rotate around the viewing direction)
     - Alt + left button + drag up / down

Notes:

- The elevation is limited to the range :math:`(-90, 90)` degrees. The zoom
  distance is limited to :math:`[0.01, 3200]` by default, and applications may
  change these limits.
- In ``CDisplayWindow3D`` windows, Alt+Enter toggles full screen.
- Applications may use other keys and clicks for their own tools (e.g. to set
  a navigation target): see the page of each application.

For developers
--------------

These bindings are implemented, independently of any GUI toolkit, by
`mrpt::viz::COrbitCameraController <class_mrpt_viz_COrbitCameraController.html>`_.
Its public members ``orbitSensitivity``, ``panSensitivity``,
``zoomSensitivity`` and ``rollSensitivity`` tune the speed of each motion.
To use it in another UI, forward the mouse events to it and copy its state to
the camera before rendering:

.. code-block:: cpp

   #include <mrpt/viz/COrbitCameraController.h>

   using C = mrpt::viz::COrbitCameraController;
   C ctrl;
   ctrl.setZoomDistance(15.0f);

   // From the event handlers of your UI toolkit (x, y in widget pixels):
   ctrl.onMouseButton(100, 100, C::ButtonLeft, true /*down*/);
   ctrl.onMouseMove(120, 90, C::ButtonLeft, C::ModNone);  // orbit
   ctrl.onScroll(+1.0f, C::ModNone);                      // one wheel notch: zoom in

   // Before rendering:
   mrpt::viz::CCamera cam;
   ctrl.applyTo(cam);
