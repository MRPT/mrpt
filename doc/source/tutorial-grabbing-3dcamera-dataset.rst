.. _tutorial-grabbing-3dcamera-dataset:

===================================================================
Grabbing your own RGBD camera datasets
===================================================================

.. contents:: :local:

Preparation
----------------

You will need MRPT built with support for your camera: libfreenect for the
Kinect v1 (``CKinect``; enabled by default in GNU/Linux if libusb-1.0 is
found, using the system libfreenect or an embedded copy), or OpenNI2
(``COpenNI2Sensor``) for most other RGB-D cameras. See :ref:`downloadmrpt` and
:ref:`supported-sensors`.

Make sure the camera is properly working by running one of the tests, for example:

  - Example: `hwdrivers_openni2_driver_demo <page_hwdrivers_openni2_driver_demo.html>`_

Under GNU/Linux you may need root privileges (executing as ``sudo``) to access
a Kinect v1. To avoid that, copy ``scripts/51-kinect.rules`` from the MRPT
sources into ``/etc/udev/rules.d/``.

Calibrate your camera with any standard tool (e.g. the ROS ``camera_calibration``
package). For ``CKinect`` and ``COpenNI2Sensor``, put the intrinsic parameters
of the depth and RGB cameras in the ``[<SECTION>_LEFT]`` and
``[<SECTION>_RIGHT]`` sections of the ``rawlog-grabber`` configuration file,
and the pose of the RGB camera with respect to the depth camera in
``[<SECTION>_LEFT2RIGHT_POSE]``, where ``<SECTION>`` is the name of the sensor
section. Add ``distortion_model = plumb_bob`` to the camera sections:
otherwise, their ``dist`` coefficients are ignored. The meaning of each
parameter is explained in :ref:`tutorial-rgbd-point-clouds`.

Make sure you have enough free space in some disk partition with bandwidth enough.
Prefer native filesystems, that is, e.g. do NOT grab into an NTFS partition from a GNU/Linux OS.

Make sure you have installed or compiled the programs:

  - `rawlog-grabber <page_app_rawlog-grabber.html>`_,
  - `rawlog-edit <page_app_rawlog-edit.html>`_, and
  - :ref:`app_RawLogViewer`.

Grabbing
-------------

Prepare a configuration file for `rawlog-grabber <page_app_rawlog-grabber.html>`_.
Start from one of these templates in ``modules/mrpt_data/config_files/rawlog-grabber/``:
`kinect.ini <https://github.com/MRPT/mrpt/blob/develop/modules/mrpt_data/config_files/rawlog-grabber/kinect.ini>`_
or
`openNI2.ini <https://github.com/MRPT/mrpt/blob/develop/modules/mrpt_data/config_files/rawlog-grabber/openNI2.ini>`_.
Check the calibration sections of the template against your own calibration:
the ``resolution`` of each camera must match the size of its images.

Notice that RGB-D camera drivers embed all data and images into one big binary
file. This is done to reduce the OS overhead of creating dozens of small files
per second, allocate them in the partition tables, etc. For the same reason,
keep ``rawlog_GZ_compress_level = 0`` in the ``[global]`` section, as in the
templates: compressing the data in real time would become a bottleneck.

Typically you should disable the option ``grab_3D_points`` to reduce the
computational load. To regenerate 3D point clouds, use
``rawlog-edit --generate-3d-pointclouds`` or the C++ APIs explained in
:ref:`tutorial-rgbd-point-clouds`.

Modify the parameter ``grab_decimation`` according to the processing
power/bandwidth available in your recording computer. Under ideal conditions,
``grab_decimation = 1`` will record all frames.

By the way: You could also simultaneously grab any other set of sensors by adding new sections to the configuration file. See the examples.

Execute rawlog-grabber to actually record your dataset, invoking it with your config file as the only argument

.. code-block:: bash

   rawlog-grabber <YOUR_CONFIG_FILE>


Press any key in the console to end the recording. A single big
:ref:`.rawlog <rawlog_format>` file should have been generated with your
dataset.

Post-processing
---------------------

It is normally preferred to strip the rawlog so RGB & depth images are stored
in a separate directory ("externalize the rawlog"). In this way, the .rawlog file
can be entirely and very quickly loaded into your programs or in RawLogViewer without
needing GBs of RAM, you can inspect the images with any other standard tool, etc.

To do so, execute this command:

.. code-block:: bash

   rawlog-edit -i INPUT.rawlog -o OUTPUT.rawlog --externalize


Note: MRPT programs expect the external directory with the RGB & depth files to
be named like the rawlog file, without its extension, plus ``_Images`` (e.g.
``OUTPUT_Images`` for ``OUTPUT.rawlog``). This will be normally observed when
using MRPT tools, but take it into account when modifying the file names
manually.

Inspect your dataset with :ref:`app_RawLogViewer`
(see the video below) or load it from your program to start with the real work!

.. raw:: html

    <div style="position: relative; padding-bottom: 56.25%; height: 0; overflow: hidden; max-width: 100%; height: auto;">
        <iframe src="https://www.youtube.com/embed/RZhMZWRplO0" frameborder="0" allowfullscreen style="position: absolute; top: 0; left: 0; width: 100%; height: 100%;"></iframe>
    </div>
