.. _supported-sensors:

####################
Supported sensors
####################

This page lists the **supported sensors**. All hardware and sensor-related
classes can be found in
the `mrpt-hwdrivers library <group_mrpt_hwdrivers_grp.html>`__,
which contains
the `mrpt::hwdrivers <namespace_mrpt_hwdrivers.html>`__ namespace.
Drivers derived from
`mrpt::hwdrivers::CGenericSensor <class_mrpt_hwdrivers_CGenericSensor.html>`__
can record datasets with :ref:`doxid-app_rawlog-grabber`, which has commented
sample configuration files for most of them in
``modules/mrpt_data/config_files/rawlog-grabber/``.

Unless specifically noted, all devices are supported under \ **both
Windows and Linux**, with only some (for now) supported on MacOS.

.. contents:: Contents
   :local:
   :backlinks: none


1. 3D range cameras
-------------------

These cameras produce
`mrpt::obs::CObservation3DRangeScan <class_mrpt_obs_CObservation3DRangeScan.html>`__
observations (except for multi-camera rigs, see below). See :ref:`tutorial-rgbd-point-clouds` to generate point clouds
from them, and :ref:`tutorial-grabbing-3dcamera-dataset` to record datasets.

Any 3D camera supported by OpenNI2
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/kinect1-150x150.jpg
   :align: right

The C++ interface is implemented in the
class `mrpt::hwdrivers::COpenNI2Sensor <class_mrpt_hwdrivers_COpenNI2Sensor.html>`__.
Several cameras can be grabbed at once, as a radial rig with a wider field of
view, with
`mrpt::hwdrivers::COpenNI2_RGBD360 <class_mrpt_hwdrivers_COpenNI2_RGBD360.html>`__,
which produces
`mrpt::obs::CObservationRGBD360 <class_mrpt_obs_CObservationRGBD360.html>`__
observations (currently, without the captured images: its ``getNextObservation()`` does not
copy them into the returned observation).
See the example
`hwdrivers_openni2_driver_demo <page_hwdrivers_openni2_driver_demo.html>`__.

Xbox Kinect v1 (RGB+D camera)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The C++ interface is implemented in the
class `mrpt::hwdrivers::CKinect <class_mrpt_hwdrivers_CKinect.html>`__,
based on libfreenect. See the live viewer
`kinect-3d-view <page_app_kinect-3d-view.html>`__ and the example
`hwdrivers_kinect_online_offline_example <page_hwdrivers_kinect_online_offline_example.html>`__.
For the Kinect for Windows v2, use OpenNI2.

MYNT EYE-D depth cameras
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Supported by the
class `mrpt::hwdrivers::CMyntEyeCamera <class_mrpt_hwdrivers_CMyntEyeCamera.html>`__,
also available from ``rawlog-grabber`` through ``CCameraSensor`` with
``grabber_type = myntd``.
See the example `hwdrivers_mynteye_icp <page_hwdrivers_mynteye_icp.html>`__.


2. 2D laser scanners
--------------------

SICK LMS 2XX
~~~~~~~~~~~~~~~~~

.. image:: images/SickLMS200-150x150.jpg
   :align: right

SICK LMS2XX laser scanners are supported by the
class \ `mrpt::hwdrivers::CSickLaserSerial <class_mrpt_hwdrivers_CSickLaserSerial.html>`__,
which supports a wide variety of configurations (different aperture
angles, 0.25/0.50/1.0 degrees separation between rays...) and operating
baud rates, including 500Kbauds for the USB2SERIAL converters that allow
that configuration (based on FTDI chips).
`mrpt::hwdrivers::CSickLaserUSB <class_mrpt_hwdrivers_CSickLaserUSB.html>`__
supports a custom USB to RS-422 interface board for these scanners.

SICK LMS 100 (Ethernet)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/SICK_LMS100-150x150.jpg
   :align: right

SICK LMS 100 laser scanners with Ethernet interface are supported by the
class \ `mrpt::hwdrivers::CLMS100Eth <class_mrpt_hwdrivers_CLMS100Eth.html>`__.

SICK TiM 55x/56x (Ethernet)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/SICKTim561-150x150.png
   :align: right

SICK TiM laser scanners with Ethernet interface are supported by the
class `mrpt::hwdrivers::CSICKTim561Eth <class_mrpt_hwdrivers_CSICKTim561Eth.html>`_.

Note: Since MRPT 1.9.9.

Hokuyo URG/UTM/UXM
~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/hokuyos.png
   :align: right

A wide range of Hokuyo laser scanners are supported by one single class,
the `mrpt::hwdrivers::CHokuyoURG <class_mrpt_hwdrivers_CHokuyoURG.html>`__.
See also the example
`hwdrivers_hokuyo_example <page_hwdrivers_hokuyo_example.html>`__.

See the manufacturer website: \ http://www.hokuyo-aut.jp/ 

Ibeo Automotive Laser Scanners
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/ibeo_Lux_scanner-150x150.jpg
   :align: right

Ibeo LUX laser scanner, Ethernet-interfaced, is supported since MRPT
0.9.4 through the class \ `mrpt::hwdrivers::CIbeoLuxETH <class_mrpt_hwdrivers_CIbeoLuxETH.html>`__.

See the manufacturer website: \ http://www.ibeo-as.com/ 

RoboPeak RP-LIDAR laser Scanners
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/robopeak_RP_LIDAR_final_render02-150x120.jpg
   :align: right

The low-cost RP-LIDAR sensor (now made by Slamtec), USB-interfaced, is
supported since MRPT 1.2.2 through the
class `mrpt::hwdrivers::CRoboPeakLidar <class_mrpt_hwdrivers_CRoboPeakLidar.html>`__.
See the example
`hwdrivers_robopeaklidar_example <page_hwdrivers_robopeaklidar_example.html>`__.

See the manufacturer website: https://www.slamtec.com/

3. 3D LIDARs
-------------

Velodyne
~~~~~~~~~~~~~

.. image:: images/vlp-16_600-150x150.jpg
   :align: right

`Velodyne 3D LIDARs <https://velodynelidar.com/>`__ are supported by
means of:

-  `mrpt::hwdrivers::CVelodyneScanner <class_mrpt_hwdrivers_CVelodyneScanner.html>`__
-  `mrpt::obs::CObservationVelodyneScan <class_mrpt_obs_CObservationVelodyneScan.html>`__
-  :ref:`doxid-app_velodyne-view`
-  Visualization of datasets: :ref:`app_RawLogViewer`
-  Grabbing LiDAR scans, simultaneously to other sensors, is possible
   via: :ref:`doxid-app_rawlog-grabber`

4. Cameras
----------

**Important:** MRPT provides a universal class capable of managing all
the following cameras with a common interface, deciding which camera to
open at runtime (with its ``grabber_type`` parameter) and converting the
images from all the cameras to one single format,
`mrpt::img::CImage <class_mrpt_img_CImage.html>`__. See the
class `mrpt::hwdrivers::CCameraSensor <class_mrpt_hwdrivers_CCameraSensor.html>`__.

Monocular and stereo cameras
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/firewire-cam-150x150.jpg
   :align: right

Apart from the generic CCameraSensor class, MRPT offers this
implementation-specific classes:

-  All \ **cameras supported by OpenCV** are accessible by means of the
   class \ `mrpt::hwdrivers::CImageGrabber_OpenCV <class_mrpt_hwdrivers_CImageGrabber_OpenCV.html>`__.
-  **Firewire cameras** are specifically supported in GNU/Linux by means
   of the libdc1394 library and the
   class \ `mrpt::hwdrivers::CImageGrabber_dc1394 <class_mrpt_hwdrivers_CImageGrabber_dc1394.html>`__.
-  All \ **Point Grey Research (PGR) cameras** supported
   by \ `FlyCapture2 <http://www.ptgrey.com/flycapture-sdk>`__ can be
   read with the
   class \ `mrpt::hwdrivers::CImageGrabber_FlyCapture2 <class_mrpt_hwdrivers_CImageGrabber_FlyCapture2.html>`__ (Requires:
   MRPT 1.0.3). \ **Stereo pairs** built from two independent PGR
   cameras are supported
   via \ `mrpt::hwdrivers::CCameraSensor <class_mrpt_hwdrivers_CCameraSensor.html>`__.

Bumblebee/Bumblebee2 Stereo cameras
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Bumblebee stereo cameras are supported in GNU/Linux by means of the
libdc1394 library, in the
class `mrpt::hwdrivers::CStereoGrabber_Bumblebee_libdc1394 <class_mrpt_hwdrivers_CStereoGrabber_Bumblebee_libdc1394.html>`__.

IP cameras and video files
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/IP-cam-150x150.jpg
   :align: right

Both IP cameras and offline video files (in many common video formats
and codecs) are supported by means of the ffmpeg libraries, within the
MRPT
class \ `mrpt::hwdrivers::CFFMPEG_InputStream <class_mrpt_hwdrivers_CFFMPEG_InputStream.html>`__.

5. Inertial Sensors (IMUs)
----------------------------

5.1. xSens MTi Inertial Units (IMUs), 4th generation devices
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/MTi_10-series-150x150.jpg
   :align: right

The interface to this sensor is implemented in the
class \ `mrpt::hwdrivers::CIMUXSens_MT4 <class_mrpt_hwdrivers_CIMUXSens_MT4.html>`__.

Required: MRPT 1.0.3

5.2. KVH DSP3000 (Fiber Optic Gyro)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/KVH_dsp3000_IMU-150x150.jpg
   :align: right

A precise fiber optic gyro. The interface to this sensor is implemented
in the
class \ `mrpt::hwdrivers::CGyroKVHDSP3000 <class_mrpt_hwdrivers_CGyroKVHDSP3000.html>`__.

See the manufacturer
website: `KVH DSP-3000 <http://www.kvh.com/Military-and-Government/Gyros-Inertial-Systems-and-Compasses/Gyros-IMUs-and-INS/Fiber-Optic-Gyros/DSP-3000.aspx>`__

5.3. Taobotics IMUs
~~~~~~~~~~~~~~~~~~~

The Taobotics HFI-A9, HFI-B9 and HFI-B6 IMUs are supported by the
class `mrpt::hwdrivers::CTaoboticsIMU <class_mrpt_hwdrivers_CTaoboticsIMU.html>`__.
See the example `hwdrivers_taobotics_imu <page_hwdrivers_taobotics_imu.html>`__.

6. GPS receivers
----------------

Parser of standard NMEA commands and Novatel binary frames
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/gps_usb_bu-353-150x150.jpg
   :align: right

An implementation of a parser of NMEA commands from a wide range of GPS
devices, also capable of receiving Novatel frames (this latter feature,
only available in MRPT 1.3.3 or newer), can be found in the
class \ `mrpt::hwdrivers::CGPSInterface <class_mrpt_hwdrivers_CGPSInterface.html>`__.

RTK corrections via NTRIP
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/rtks86_enl-150x150.jpg
   :align: right

You can use advanced RTK GPS receivers with MRPT. For that, MRPT
includes a class that receives NTRIP RTK corrections from an Internet
server and sends them to a serial port connected to the GPS receiver.
See `mrpt::hwdrivers::CNTRIPEmitter <class_mrpt_hwdrivers_CNTRIPEmitter.html>`__,
and `mrpt::hwdrivers::CGPS_NTRIP <class_mrpt_hwdrivers_CGPS_NTRIP.html>`__ for a
driver that combines a GNSS receiver and the NTRIP corrections in one sensor.

7. Joysticks
------------

.. image:: images/joystick-150x150.jpg
   :align: right

A cross-platform and very simple interface to joysticks is provided via
the
class \ `mrpt::hwdrivers::CJoystick <class_mrpt_hwdrivers_CJoystick.html>`__.

8. Range-only or RFID sensors
-----------------------------

Impinj's RFID Speedway Revolution Reader
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This sensor is supported by the MRPT
class \ `mrpt::hwdrivers::CImpinjRFID <class_mrpt_hwdrivers_CImpinjRFID.html>`__.
Note however that this sensor requires an external program outside of
MRPT for communications (refer to the Doxygen documentation of the C++
class).

See the specifications of the sensor
in: \ http://www.impinj.com/products/speedway/

9. Generic I/O boards
---------------------

Phidgets boards
~~~~~~~~~~~~~~~~~~~~~

.. image:: images/1018-150x150.jpg
   :align: right

Phidgets Inc.'s board "PhidgetInterfaceKit 8/8/8" is supported by
class \ `mrpt::hwdrivers::CPhidgetInterfaceKitProximitySensors <class_mrpt_hwdrivers_CPhidgetInterfaceKitProximitySensors.html>`__.

Manufacturer web: \ http://www.phidgets.com/products.php?product_id=1018

National Instruments boards compatible with DAQmx Base
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

| See
  class: \ `mrpt::hwdrivers::CNationalInstrumentsDAQ <class_mrpt_hwdrivers_CNationalInstrumentsDAQ.html>`__
| Read \ `this blog
  entry <https://www.mrpt.org/NI_DAQmx_Base_in_openSUSE_64bit/>`__ about
  the limitations of NI PCI/USB DAQ boards in 64bit Linux distributions.

Note: Since MRPT 1.0.3

10. Gas and Wind sensing devices
--------------------------------

MiniRAE Lite photoionization detector (PID)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This sensor for fast detection of volatile organic compounds (VOC) is
supported by the software driver C++
class \ `mrpt::hwdrivers::CRaePID <class_mrpt_hwdrivers_CRaePID.html>`__

Manufacturer web: \ http://www.raesystems.com/products/minirae-lite

Gill WindSonic Wind sensor
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. image:: images/wind-sensor-150x150.png
   :align: right

Speed and direction ultrasonic wind sensor. Supported by the software
driver C++
class \ `mrpt::hwdrivers::CGillAnemometer <class_mrpt_hwdrivers_CGillAnemometer.html>`__ 

Manufacturer
web: \ http://gillinstruments.com/products/anemometer/windsonic.htm
