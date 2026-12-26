MATLAB/Octave-like 2D plots from C++ with mrpt::gui::CDisplayWindowPlots:
a curve, covariance ellipses, and an ellipse moving in a loop.

The first window plots a Gaussian probability density function and adds a
custom entry to its right-click popup menu. The second one draws two
covariance ellipses: the one with a name is redrawn at a new position on each
iteration of the main loop. Plot styles are MATLAB-like format strings (e.g.
`"r-3"`: red line, 3 pixels wide), and `enableMousePanZoom()` enables mouse
pan and zoom. Press any key in a window or in the console to quit.
