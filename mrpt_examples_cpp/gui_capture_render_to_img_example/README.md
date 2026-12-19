Saves the frames rendered by a 3D window (mrpt::gui::CDisplayWindow3D) to
`GRAB_NNNNNN.png` image files in the current directory, while some objects
move in the scene.

Capture is enabled with `captureImagesStart()`, and the latest frame is read
with `getLastWindowImagePtr()` once per loop iteration, after requesting a
repaint, so frames rendered between two reads are not saved. To let the
window save each frame by itself, use `grabImagesStart()` instead. Press ESC in the window (or
any key in the console) to quit; the left and right arrow keys rotate the
camera.
