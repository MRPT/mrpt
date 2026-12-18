\page dependencies External library dependencies and build options

# List of all MRPT dependencies

## 1. Mandatory

### `eigen3`

MRPT crucially relies on Eigen3, so this dependency is mandatory. Still, for
convenience of users, if Eigen3 is not present in the system MRPT's CMake build
system will automatically switch to an embedded version of this library.

Read more about the integration of MRPT and Eigen3 in
https://www.mrpt.org/tutorials/programming/maths-and-geometry/matrices_vectors_arrays_and_linear_algebra_mrpt_and_eigen_classes/

## 2. Optional but strongly recommended

### `wxwidgets`

If this library is not present in the system, the following will raise an exception upon usage:

- All window classes in mrpt::gui except those based on nanogui.

Also, most GUI apps will not be built if wxWidgets is not found.

### `opengl`

This optional library is required to render 3D graphics. It is used by the
rendering backend in mrpt::opengl and displayed via mrpt::gui windows.

Note however that nothing prevents you from creating scene-graph objects in
mrpt::viz, manipulating them, building 3D scenes, saving them to disk, etc.
even without OpenGL support.
An exception will be raised only if you try to **render** them in
a mrpt::gui::CDisplayWindow3D or by any other means.

## 2b. Removed dependencies (MRPT 3.0)

### `OpenCV`

MRPT 3.0 **no longer depends on OpenCV** for building or running. All image
I/O and processing in mrpt::img::CImage is handled natively (STB for codecs,
custom kernels for filtering, optional SIMD optimizations). Image
undistortion (mrpt::img::CUndistortMap, mrpt::img::CStereoRectifyMap) and
camera geometry are implemented from scratch using Eigen.

## 3. Optional

### `libftdi`

This optional library is needed for interfacing FTDI USB chips in the FIFO parallel mode.

If not present, the following classes will raise exceptions upon usage:
- mrpt::comms::CInterfaceFTDI
- All its children classes.


### `libpcap`

This optional library is needed to support reading/writing PCAP files (Network dump files) in these classes:

- mrpt::hwdrivers::CVelodyneScanner


### `libusb`

This optional library is needed as a dependency of the embedded version of libfreenect for communicating with Kinect sensors.

If not present, the following classes will raise exceptions upon usage:
- mrpt::hwdrivers::CKinect ( unless a different underlying implementation is used, see https://www.mrpt.org/Kinect_and_MRPT/ )


### `ZeroMQ`

ZeroMQ is not required to compile MRPT, but if the user application uses it,
then MRPT offers a few functions for sending and receiving MRPT objects via
ZMQ sockets.

See:
- Available functions in: \ref noncstream_serialization_zmq
- [Example code](https://github.com/MRPT/mrpt/tree/master/doc/mrpt-zeromq-example):
	- Publisher: [main_pub.cpp](https://github.com/MRPT/mrpt/blob/master/doc/mrpt-zeromq-example/main_pub.cpp)
	- Subscriber: [main_sub.cpp](https://github.com/MRPT/mrpt/blob/master/doc/mrpt-zeromq-example/main_sub.cpp)
