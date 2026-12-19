.. _robotics_file_formats:

########################
Robotics file formats
########################

MRPT defines a few file formats to exchange datasets and maps between programs and C++ or Python
code. Except for graphs, they are binary files with objects serialized with
``mrpt::serialization``, so they can also be read or written with that library directly. Datasets,
simple maps and 3D scenes are written compressed with Zstandard by default; gzip-compressed and
uncompressed files are also read, and the format is detected automatically.

.. contents:: :local:


1. Datasets
------------

**Typical extension**: ``.rawlog``

A sequence of sensor observations (and, optionally, odometry actions) gathered by any mix of
sensors, for later processing. See :ref:`rawlog_format` for the format, and how to read, write,
and join these files.

See also:

- :ref:`app_RawLogViewer`, `rawlog-edit <page_app_rawlog-edit.html>`_ and
  `rawlog-grabber <page_app_rawlog-grabber.html>`_.
- `mrpt::obs::CRawlog <class_mrpt_obs_CRawlog.html>`_
- The offline SLAM and localization `applications <applications.html>`_.


2. "Simple maps" (keyframe maps)
---------------------------------

**Typical extension**: ``.simplemap``

Also called "view-based maps" in the literature: a sequence of keyframes, each one a pose (with
its uncertainty) and the observations taken from it. Implemented by
`mrpt::maps::CSimpleMap <class_mrpt_maps_CSimpleMap.html>`_ (``saveToFile()``,
``loadFromFile()``). SLAM applications save their result in this format, and any metric map
(point clouds, occupancy grids...) can be rebuilt from it.

See also:

- `robot-map-gui <page_app_robot-map-gui.html>`_, to view and edit them.
- `observations2map <page_app_observations2map.html>`_, to build metric maps from them.


3. Occupancy grid maps
------------------------

**Typical extension**: ``.gridmap``

A serialized `mrpt::maps::COccupancyGridMap2D <class_mrpt_maps_COccupancyGridMap2D.html>`_
(written with ``mrpt::serialization``, like any other object). Grid maps can also be exported to and imported from image files (``saveAsBitmapFile()``,
``loadFromBitmapFile()``, and the `image2gridmap <page_app_image2gridmap.html>`_ app), and loaded
from the ROS ``map_server`` YAML format (``loadFromROSMapServerYAML()``).


4. Point clouds
-----------------

Point maps (`mrpt::maps::CPointsMap <class_mrpt_maps_CPointsMap.html>`_ and derived classes) can be
serialized like any other object, and also exported to and imported from common formats:

- Plain text files, one point per line (``save3D_to_text_file()``, ``load3D_from_text_file()``,
  and their 2D versions).
- PLY files (``saveToPlyFile()``, ``loadFromPlyFile()``).
- KITTI Velodyne binary files (``saveToKittiVelodyneFile()``, ``loadFromKittiVelodyneFile()``).
- PCL PCD files (``savePCDFile()``), only from code that includes the PCL headers before the MRPT
  ones. ``loadPCDFile()`` currently returns without importing the points: read the file with
  ``pcl::io::loadPCDFile()`` and pass the cloud to ``setFromPCLPointCloud()`` instead, which
  imports only the x, y, z coordinates (copy other fields, such as colors, separately).


5. Graph SLAM maps
--------------------

**Typical extension**: ``.graph``

The plain-text format for 2D and 3D pose graphs (``VERTEX_SE2``, ``EDGE_SE2``,
``VERTEX_SE3:QUAT``...) used by TORO, g2o and other tools.

See also:

- :ref:`Application: graph-slam <doxid-app_graph-slam>`


6. 3D scenes
-----------------

**Typical extension**: ``.3dscene``

A serialized `mrpt::viz::Scene <class_mrpt_viz_Scene.html>`_ (``saveToFile()``, ``loadFromFile()``):
a 3D scene with any visualization objects, for later viewing.

See also:

- :ref:`doxid-app__scene_viewer3_d`, to view them.
- :ref:`doxid-tutorial_3_d_scenes`.
