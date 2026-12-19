Prints the events of a 2D image window, a 3D window and a plots window
(mrpt::gui::CDisplayWindow, mrpt::gui::CDisplayWindow3D and
mrpt::gui::CDisplayWindowPlots) received by an observer
(mrpt::system::CObserver): key strokes, mouse clicks, window resizing and
closing.

The observer is called from the GUI thread, so its code must be thread safe.
See mrpt::gui::CBaseGUIWindow for the list of events.
