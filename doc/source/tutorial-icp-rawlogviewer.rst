.. _tutorial-icp-rawlogviewer:

===================================================================
Experimenting with ICP (formerly in RawLogViewer)
===================================================================

Older versions of `RawLogViewer <app_RawLogViewer.html>`_ had a "ScanMatching"
module, to run `mrpt::slam::CICP <class_mrpt_slam_CICP.html>`_ between the
point clouds of two observations of a dataset while changing the ICP
parameters, with a step-by-step animation of the iterations. **This module does
not exist in MRPT 3**, whose RawLogViewer focuses on inspecting datasets.

Alternatives to experiment with ICP and its parameters:

- :ref:`tutorial-icp-alignment`: the algorithms and all the parameters of
  ``CICP``, with videos of the old module showing the effect of the threshold
  distance on convergence, and the two kinds of 2D reference maps (point maps
  and occupancy grids).
- The examples `slam_icp_simple_example <page_slam_icp_simple_example.html>`_
  (2D) and `slam_icp3d_simple_example <page_slam_icp3d_simple_example.html>`_
  (3D), easy to modify to try other parameters or input data.
- `icp-slam <page_app_icp-slam.html>`_, to build maps from a whole dataset
  with ICP, with all the parameters in a configuration file.
- The `mp2p_icp <https://github.com/MOLAorg/mp2p_icp>`_ library, for 3D ICP:
  its ``icp-run`` tool aligns two point clouds with a given ICP pipeline, and
  ``icp-log-viewer`` inspects the result and the correspondences of each
  iteration.

This video shows the old module aligning two Velodyne VLP-16 3D scans:

.. raw:: html

    <div style="position: relative; padding-bottom: 56.25%; height: 0; overflow: hidden; max-width: 100%; height: auto;">
        <iframe src="https://www.youtube.com/embed/wh12Gvd3GY4" frameborder="0" allowfullscreen style="position: absolute; top: 0; left: 0; width: 100%; height: 100%;"></iframe>
    </div>
