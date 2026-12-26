A tour of mrpt::gui::CDisplayWindow3D: 3D objects, several viewports, lights,
text messages, mouse picking and camera control.

It shows how to:

- Add viewports: two that show the main one from other viewpoints
  (`setCloneView()`), one of them placed in pixel coordinates, and a
  transparent one with an orthographic camera.
- Use materials and lights: a shiny sphere, an emissive sphere moving with a
  point light, and hemisphere ambient lighting (fog can be enabled in the
  code).
- Animate objects, and draw 2D text messages over the scene at relative or
  absolute (pixel) coordinates.
- Pick 3D points with the mouse: press 'P' to toggle the "place object" mode,
  in which a sphere follows the intersection of the ray under the mouse
  cursor (`getLastMousePositionRay()`) with the ground plane.

Use the left and right arrow keys to rotate the camera, and ESC to quit.

See: \ref tutorial_3D_scenes
