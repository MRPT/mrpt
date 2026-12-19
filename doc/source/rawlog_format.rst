:orphan:

.. _rawlog_format:

======================================
Rawlog format for robotics datasets
======================================

A *rawlog* (``.rawlog`` file) is the MRPT format for robotics datasets: it stores, as faithfully as
possible, all the data gathered by a robot (or any other sensor platform) as it moves around.

.. contents::
   :local:
   :depth: 1


Tools
=====

- `RawLogViewer <app_RawLogViewer.html>`_: GUI to inspect the contents of any dataset, edit it,
  and export or import it to other formats.
- `rawlog-edit <page_app_rawlog-edit.html>`_: the command-line counterpart of RawLogViewer.
- `rawlog-grabber <page_app_rawlog-grabber.html>`_: records observations from any number of sensors
  into a single, timestamp-ordered rawlog.
- Converters from other dataset formats:
  `carmen2rawlog <page_app_carmen2rawlog.html>`_,
  `gps2rawlog <page_app_gps2rawlog.html>`_,
  `kitti_dataset2rawlog <page_kitti_dataset2rawlog.html>`_,
  `rgbd_dataset2rawlog <page_rgbd_dataset2rawlog.html>`_ (TUM RGB-D datasets).

The class `mrpt::obs::CRawlog <class_mrpt_obs_CRawlog.html>`_, the applications above, and most
localization and SLAM applications support the two rawlog formats described next.


Format #1: actions and sensory frames
=====================================

Bayesian filtering methods split the robot data into **actions** (:math:`u_k`, e.g. odometry or any
other motor command) and **observations** (:math:`z_k`, readings from all other sensors: LiDARs,
cameras, sonars, etc.). In this format, a rawlog is a sequence of alternating objects of these two
classes:

- `mrpt::obs::CActionCollection <class_mrpt_obs_CActionCollection.html>`_: one or more actions,
  e.g. an odometry increment.
- `mrpt::obs::CSensoryFrame <class_mrpt_obs_CSensoryFrame.html>`_: the observations gathered
  (approximately) at the same time, between two consecutive actions. Each observation still keeps
  its own timestamp.


Format #2: a timestamp-ordered list of observations
===================================================

Datasets with many sensors working at different rates, or without odometry, are more naturally
stored as a plain sequence of observations: objects of any class derived from
`mrpt::obs::CObservation <class_mrpt_obs_CObservation.html>`_, sorted by timestamp. This is the
format written by ``rawlog-grabber``, and the recommended one for new datasets.


File contents and compression
=============================

In both formats, the file is a sequence of objects serialized with
:ref:`mrpt::serialization <doxid-group__mrpt__serialization__grp>` (``mrpt::serialization::CArchive``), written into a
compressed stream. New files are compressed with Zstandard by default
(`mrpt::io::CCompressedOutputStream <class_mrpt_io_CCompressedOutputStream.html>`_); gzip-compressed and
uncompressed files are also read, since
`mrpt::io::CCompressedInputStream <class_mrpt_io_CCompressedInputStream.html>`_ detects the format of
each file automatically.


Odometry in each format
=======================

- In format #1, odometry is stored as actions
  (`mrpt::obs::CActionRobotMovement2D <class_mrpt_obs_CActionRobotMovement2D.html>`_), that is,
  as **increments** of odometry between consecutive steps.
- In format #2, odometry is just one more sensor, stored as
  `mrpt::obs::CObservationOdometry <class_mrpt_obs_CObservationOdometry.html>`_ objects with the
  **absolute** odometry pose.


Writing rawlog files
====================

To record live sensor data, use `rawlog-grabber <page_app_rawlog-grabber.html>`_. To convert other
datasets, or to write rawlogs from your own code, serialize the objects into a compressed stream.

Format #2 (observations only):

.. code-block:: cpp

   #include <mrpt/io/CCompressedOutputStream.h>
   #include <mrpt/obs/CObservation2DRangeScan.h>
   #include <mrpt/obs/CObservationOdometry.h>
   #include <mrpt/serialization/CArchive.h>

   mrpt::io::CCompressedOutputStream f("dataset.rawlog");
   auto arch = mrpt::serialization::archiveFrom(f);

   while (there_is_more_data)
   {
     auto odo = mrpt::obs::CObservationOdometry::Create();
     odo->sensorLabel = "ODOMETRY";
     odo->timestamp = mrpt::Clock::now();
     odo->odometry = mrpt::poses::CPose2D(x, y, phi);  // absolute odometry
     arch << *odo;

     auto scan = mrpt::obs::CObservation2DRangeScan::Create();
     scan->sensorLabel = "LIDAR";
     scan->timestamp = mrpt::Clock::now();
     // ... fill in the scan data ...
     arch << *scan;
   }

Format #1 (actions and sensory frames):

.. code-block:: cpp

   #include <mrpt/io/CCompressedOutputStream.h>
   #include <mrpt/obs/CActionCollection.h>
   #include <mrpt/obs/CActionRobotMovement2D.h>
   #include <mrpt/obs/CObservation2DRangeScan.h>
   #include <mrpt/obs/CSensoryFrame.h>
   #include <mrpt/serialization/CArchive.h>

   mrpt::io::CCompressedOutputStream f("dataset.rawlog");
   auto arch = mrpt::serialization::archiveFrom(f);

   while (there_is_more_data)
   {
     // The action: an odometry increment
     mrpt::obs::CActionRobotMovement2D odoIncrement;
     odoIncrement.computeFromOdometry(
         mrpt::poses::CPose2D(dx, dy, dphi),
         mrpt::obs::CActionRobotMovement2D::TMotionModelOptions());
     mrpt::obs::CActionCollection actions;
     actions.insert(odoIncrement);

     // The observations
     auto scan = mrpt::obs::CObservation2DRangeScan::Create();
     scan->sensorLabel = "LIDAR";
     scan->timestamp = mrpt::Clock::now();
     // ... fill in the scan data ...
     mrpt::obs::CSensoryFrame sf;
     sf.insert(scan);

     arch << actions << sf;
   }


Reading rawlog files
====================

Option A: streaming from the file
---------------------------------

Entries are read one by one, so only the current one is in memory. This is the recommended way for
large datasets (e.g. with thousands of images or millions of scans), and it works for both formats:

.. code-block:: cpp

   #include <mrpt/io/CCompressedInputStream.h>
   #include <mrpt/obs/CRawlog.h>

   mrpt::io::CCompressedInputStream f("dataset.rawlog");
   auto arch = mrpt::serialization::archiveFrom(f);

   mrpt::obs::CActionCollection::Ptr actions;
   mrpt::obs::CSensoryFrame::Ptr sf;
   mrpt::obs::CObservation::Ptr obs;
   size_t entryIndex = 0;

   while (mrpt::obs::CRawlog::getActionObservationPairOrObservation(
       arch, actions, sf, obs, entryIndex))
   {
     if (obs)
     {
       // Format #2: a single observation in "obs"
     }
     else
     {
       // Format #1: an (actions, sf) pair
     }
   }

Option B: loading the whole file
--------------------------------

`mrpt::obs::CRawlog <class_mrpt_obs_CRawlog.html>`_ loads a complete dataset into memory. This is the
easiest way for small and mid-sized datasets:

.. code-block:: cpp

   #include <mrpt/obs/CRawlog.h>

   mrpt::obs::CRawlog dataset;
   if (!dataset.loadFromRawLogFile("dataset.rawlog"))
   {
     std::cerr << "Error loading the dataset\n";
   }
   std::cout << dataset.size() << " entries loaded.\n";

From Python
-----------

``CRawlog`` and the observation classes are available in the ``mrpt.obs`` module of the
`Python bindings <python_api.html>`_. ``CRawlog.iterateFile()`` streams a file, yielding its objects
one by one (observations, or ``CActionCollection`` and ``CSensoryFrame`` objects, depending on the
format), and ``CRawlog.loadFromRawLogFile()`` loads it whole. Timestamps are timezone-aware (UTC)
``datetime`` objects:

.. code-block:: python

   from mrpt.obs import CObservationIMU, CObservationPointCloud, CRawlog, TIMUDataIndex

   for obs in CRawlog.iterateFile("dataset.rawlog"):
       if isinstance(obs, CObservationPointCloud):
           fields = obs.pointcloud.getPointFieldsAsNumpy()  # dict: "x", "y", "z", ...
           print(obs.timestamp, obs.sensorLabel, len(fields["x"]), obs.sensorPose)
       elif isinstance(obs, CObservationIMU):
           t = obs.timestamp.timestamp()  # UNIX time, in seconds
           w = obs.getRawMeasurementsAsNumpy()[
               [TIMUDataIndex.IMU_WX, TIMUDataIndex.IMU_WY, TIMUDataIndex.IMU_WZ]]
           print(t, obs.sensorLabel, w)


Joining rawlog files
====================

A dataset recorded in several segments (for example, because the grabber was restarted) can be
joined into a single rawlog by just concatenating the files, as long as all of them use the same
compression (all Zstandard, all gzip, or all uncompressed). A compressed stream made of several
concatenated frames is read as one continuous stream:

.. code-block:: bash

   $ cat part1.rawlog part2.rawlog part3.rawlog > all.rawlog

Things to check first:

- **Same compression in all files.** Mixing formats does not raise an error: reading silently
  stops at the end of the first file. Files written by MRPT 3 use Zstandard; older datasets may be
  gzip-compressed. Use ``rawlog-edit --info -i FILE`` to check that the joined file has the expected
  number of objects, or recompress the parts first (for example, ``gunzip``, or rewrite them with
  ``rawlog-edit`` as below, which writes Zstandard files).
- **No truncated objects.** If a recording was interrupted, its last object may be incomplete, and
  reading stops there (so everything after it in the joined file would be lost). Rewriting the file
  with ``rawlog-edit`` keeps all the complete objects and drops the truncated one (in the
  "actions-sensory frames" format, only complete action/sensory frame pairs are kept):

  .. code-block:: bash

     $ rawlog-edit --cut --from-index 0 -i part1.rawlog -o part1_fixed.rawlog

- **External files.** Images and other data stored outside the rawlog are read from a single
  directory next to the joined file (``all_Images``), not from the directory of each part. Either
  copy the contents of all the ``<part>_Images`` directories into ``all_Images``, making sure that
  no file names collide, or embed the external files into each part before joining:

  .. code-block:: bash

     $ rawlog-edit --de-externalize -i part1.rawlog -o part1_full.rawlog

- **Order.** In the observations-only format, objects should be sorted by timestamp. Concatenating
  consecutive recordings in order keeps them sorted; otherwise, sort the result with
  ``rawlog-edit --sort-by-timestamp -i all.rawlog -o all_sorted.rawlog``.
