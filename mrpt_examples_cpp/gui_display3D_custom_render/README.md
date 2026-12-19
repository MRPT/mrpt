A 3D window (mrpt::gui::CDisplayWindow3D) with a ball moving along a 3D curve
and a frames-per-second counter, both updated from the main loop of the
program.

The scene is locked with `get3DSceneAndLock()` while modifying it, then
`unlockAccess3DScene()` and `forceRepaint()` render the new frame. MRPT 3 has
no pre-render or post-render events, so this is the way to update a scene for
each frame. Keys: 'h' prints help, the left and right arrows rotate the
camera, Alt+Enter toggles full screen and ESC quits.

See: \ref tutorial_3D_scenes
