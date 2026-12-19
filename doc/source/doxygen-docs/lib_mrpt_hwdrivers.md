\defgroup mrpt_hwdrivers_grp [mrpt-hwdrivers]

Sensor and hardware-related drivers.

[TOC]

# Library mrpt-hwdrivers

This C++ library is part of MRPT and can be installed in Debian-based systems
with:

		sudo apt install libmrpt-hwdrivers-dev

Read also [how to import MRPT into your CMake scripts](mrpt_from_cmake.html).

This library provides sensor drivers and hardware interface utilities, from
low-level serial/USB helpers to high-level sensor wrappers.

All sensor drivers derive from mrpt::hwdrivers::CGenericSensor, which provides
a unified `doProcess()` / `getObservations()` interface, so they can be used
from [rawlog-grabber](page_app_rawlog-grabber.html).

## Supported sensors

See also the [list of supported sensors](supported-sensors.html).

| Class | Sensor / Protocol |
|-------|-------------------|
| mrpt::hwdrivers::CCameraSensor | Generic camera (OpenCV, IEEE1394, FlyCapture2, ffmpeg, MYNT EYE-D, Kinect, OpenNI2, etc.) |
| mrpt::hwdrivers::CKinect | Microsoft Kinect v1 (libfreenect) |
| mrpt::hwdrivers::COpenNI2Sensor | OpenNI2-compatible RGB-D cameras |
| mrpt::hwdrivers::COpenNI2_RGBD360 | Radial rig of several OpenNI2 RGB-D cameras |
| mrpt::hwdrivers::CVelodyneScanner | Velodyne HDL-64, HDL-32 and VLP-16 LiDARs |
| mrpt::hwdrivers::CHokuyoURG | Hokuyo URG/UTM/UXM laser scanners |
| mrpt::hwdrivers::CSickLaserSerial | SICK LMS2xx laser scanners (serial port) |
| mrpt::hwdrivers::CSickLaserUSB | SICK LMS2xx laser scanners, through a custom USB to RS-422 board |
| mrpt::hwdrivers::CLMS100Eth | SICK LMS100 laser scanners (Ethernet) |
| mrpt::hwdrivers::CSICKTim561Eth | SICK TiM55x/56x laser scanners (Ethernet) |
| mrpt::hwdrivers::CRoboPeakLidar | RoboPeak (Slamtec) RPLIDAR laser scanners |
| mrpt::hwdrivers::CIbeoLuxETH | Ibeo Lux 4-layer LiDAR (Ethernet) |
| mrpt::hwdrivers::CGPSInterface | GNSS receivers (NMEA 0183 and Novatel OEM6 binary frames) |
| mrpt::hwdrivers::CGPS_NTRIP | Combined GNSS receiver + NTRIP correction stream |
| mrpt::hwdrivers::CNTRIPEmitter | Receives NTRIP corrections and forwards them to a serial port |
| mrpt::hwdrivers::CIMUXSens_MT4 | XSens MTi IMU (MT4 protocol) |
| mrpt::hwdrivers::CGyroKVHDSP3000 | KVH DSP-3000 fiber-optic gyro |
| mrpt::hwdrivers::CTaoboticsIMU | Taobotics IMU |
| mrpt::hwdrivers::CGillAnemometer | Gill ultrasonic anemometer |
| mrpt::hwdrivers::CEnoseModular | Modular electronic nose |
| mrpt::hwdrivers::CRaePID | RAE PID gas detector |
| mrpt::hwdrivers::CWirelessPower | WiFi RSSI scanner |
| mrpt::hwdrivers::CPhidgetInterfaceKitProximitySensors | Phidget proximity sensors |
| mrpt::hwdrivers::CNationalInstrumentsDAQ | National Instruments DAQ |
| mrpt::hwdrivers::CCANBusReader | J1939 CAN bus frames |
| mrpt::hwdrivers::CImpinjRFID | Impinj RFID reader |

Lower-level classes, used by the drivers above or directly from user code:
mrpt::hwdrivers::CImageGrabber_OpenCV, mrpt::hwdrivers::CImageGrabber_dc1394,
mrpt::hwdrivers::CImageGrabber_FlyCapture2,
mrpt::hwdrivers::CStereoGrabber_Bumblebee_libdc1394,
mrpt::hwdrivers::CFFMPEG_InputStream, mrpt::hwdrivers::CMyntEyeCamera,
mrpt::hwdrivers::CNTRIPClient and mrpt::hwdrivers::CJoystick.

RGB-D cameras produce mrpt::obs::CObservation3DRangeScan observations: see
[3D point clouds from RGB-D observations](tutorial-rgbd-point-clouds.html).

# Library contents
