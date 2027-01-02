.. _mola_lidar_odometry:

====================================================
LiDAR odometry and LiDAR-inertial odometry (LO/LIO)
====================================================

:octicon:`mark-github` `MOLA LiDAR odometry (MOLA-LO) <https://github.com/MOLAorg/mola_lidar_odometry/>`_ is
the main MOLA component for 3D and 2D LiDAR odometry and localization.
It is designed to provide accurate and robust motion tracking, with a
default configuration provided to **work out of the box** for you without
parameter tuning: it works for **16 to 128** ring LiDARs,
indoors or outdoors, with motion profiles ranging from
hand-held, slow wheeled or quadruped robots, to fast vehicles on highways.

If a synchronized IMU stream is available, the LIO mode can be enabled to provide
better scan deskewing.

This page explains the role of this component in the MOLA ecosystem,
how to deal with generated maps, and gives a glimpse into its internal
theoretical design.

.. note::
  After :ref:`installing <installing>` and getting familiar with the core ideas,
  you can jump into running some demos with
  the :ref:`provided GUI applications <mola_lo_apps>`,
  the :ref:`CLI interface <mola_lidar_odometry_cli>`,
  or learn how to :ref:`run it on your own ROS 2 bag <your_own_rosbag>`.

.. contents::
   :depth: 1
   :local:
   :backlinks: none

.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 512px;">
       <source src="https://mrpt.github.io/videos/mola_main_page_video.mp4" type="video/mp4">
     </video>
   </div>

|

.. _mola_lo_ros2_quickstart:

LiDAR-inertial odometry on ROS 2 in three commands
--------------------------------------------------

Install the binary packages for your ROS 2 distribution, launch MOLA-LO on your
LiDAR and IMU topics, and play a bag (or run it live on the sensor):

.. code-block:: bash

   sudo apt install ros-$ROS_DISTRO-mola \
     ros-$ROS_DISTRO-mola-state-estimation \
     ros-$ROS_DISTRO-mola-lidar-odometry

   # LIO for an Ouster LiDAR with its built-in IMU, taking both sensor poses
   # from /tf (drop the IMU argument for LiDAR-only odometry):
   ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
     lidar_topic_name:=/ouster/points \
     imu_topic_name:=/ouster/imu \
     mola_tf_base_link:=os_sensor \
     publish_localization_following_rep105:=False \
     use_sim_time:=true

   # In another terminal, replay a recorded bag publishing /clock:
   ros2 bag play /path/to/your/bag --clock

Giving the IMU topic is all that the LiDAR-inertial odometry needs: the scans are de-skewed with
the IMU, and the first pose is leveled with it. Leave the vehicle still for the first second if
possible. The MOLA-LIO article also uses the :ref:`smoother <mola_sta_est_smoother>`
(``use_state_estimator:=True``): in most places the live pose is as accurate without it, but it helps
where the LiDAR sees little geometry, such as open fields, above all with fast motion.

For a live sensor, omit ``use_sim_time:=true`` and the bag. The sensor poses must be
on ``/tf`` or ``/tf_static``, from the bag or the robot description: if they are not, see the
"LIO usage (No /tf)" example in the :ref:`launch arguments <ros2_node_lo_docs>`.
Next steps: all those launch arguments (2D LiDARs, namespaces, ...), the :ref:`MOLA in ROS 2 cookbook <mola_ros2_cookbook>`,
and how to :ref:`build a map from your own bag <your_own_rosbag>`.

|

.. _mola_lo_published_results:

Accuracy on public datasets
---------------------------

These are results of MOLA-LO with its default pipeline and **LiDAR data only** (no IMU),
as published in :cite:`blanco2025mola_lo`, next to KISS-ICP, a widely used LiDAR odometry
baseline run on the same data. RTE is the KITTI relative translational error;
ATE is the absolute trajectory error (RMSE). Smaller is better.

.. list-table::
   :header-rows: 1

   * - Dataset
     - Platform and LiDAR
     - Metric
     - MOLA-LO
     - KISS-ICP
   * - KITTI odometry, sequences 00-10
     - Car, Velodyne HDL-64E
     - Average RTE
     - 0.55 %
     - 0.55 %
   * - KITTI odometry, sequences 11-21 (online benchmark)
     - Car, Velodyne HDL-64E
     - Average RTE
     - 0.62 %
     - 0.61 %
   * - Newer College, 14 sequences
     - Handheld, Ouster OS0-128 and OS1-64
     - ATE
     - 0.06 to 0.90 m, no divergence
     - 0.07 to 1.78 m, diverged in 3 sequences
   * - DARPA SubT Final Event, 4 sequences
     - ANYmal C quadruped in caves, Velodyne VLP-16
     - ATE
     - 0.16 to 3.15 m, no divergence
     - diverged in all 4 sequences
   * - UAL campus, 3.4 km
     - Vehicle, Velodyne VLP-16
     - ATE
     - 6.65 m
     - 10.06 m

On these datasets MOLA-LO took 13 to 23 ms per scan, faster than the 10 Hz sensor rate.
The paper validates it on 85 sequences (256 km) in total: the results for more datasets
are on their :ref:`dataset pages <supported_datasets>`, and the
:ref:`wrappers of other methods <wrappers_3rd_party>` run them on the same inputs for comparison.

|

.. _mola-lo-role:

Role within the MOLA ecosystem
----------------------------------

At a conceptual level, an odometry module takes **raw sensory data** as input
and outputs an **estimated trajectory** of the sensor or vehicle.

By picking a subset of the **input raw data** and pairing them with the **corresponding
pose** at which it was sensed, we can build a sparse "graph" of tuples "(Observation, pose)".
We dub such data structure **view-based map** or **simple-map**.

.. figure:: imgs/odometry_inputs_outputs.png
   :width: 400

   Role of an "odometry" module (Figure adapted from :cite:`blanco2025mola_lo`).


**Simple-maps** can then be used as input to :ref:`mp2p_icp applications <map-tools>` for analysis, filtering,
or creation of arbitrarily-complex **metric maps** of different kinds, like point clouds, voxel maps, 2D grid maps, etc.
Refer to :ref:`mp2p_icp_basics`.
Most often, users might be interested in **analyzing generated simple-maps** with :ref:`sm-cli <app_sm-cli>`,
in **generating metric maps** using :ref:`sm2mm <app_sm2mm>`,
and in **visualizing those maps** with  :ref:`mm-viewer <app_mm-viewer>`.


MOLA-LO is provided as the C++ class `mola::LidarOdometry <class_mola_LidarOdometry.html>`_, which 
implements the `mola::ExecutableBase` interface so it is able to communicate
with other input and output MOLA modules:

.. figure:: imgs/mola_system_scheme.png
   :width: 690

   Scheme of MOLA launcher with input, output, and a LO module (modified from :cite:`blanco2019modular`).


As shown in the figure above, once encapsulated within a MOLA application container,
the LO module can take **input sensory data** from other MOLA input modules, 
and the live LO output can optionally be either **visualized** in the ``mola_viz`` GUI,
and/or **published** to an external ROS 2 system.

Therefore, the most flexible way to use MOLA LO is by means of **different combinations
of input and output modules**, depending on what are the desired input data sources,
and that is defined by means of **mola-cli launch files**.

:ref:`mola-cli <mola-launcher>` is a standalone command line interface (CLI) program
provided by the `mola_launcher <https://github.com/MOLAorg/mola/tree/develop/mola_launcher>`_ package.
**Predefined launch files** `are provided <https://github.com/MOLAorg/mola_lidar_odometry/tree/develop/mola-cli-launchs>`_
for common tasks like running MOLA-LO on well-known public datasets 
or from rosbags.
However, to make things simpler, a set of executable scripts are provided
to make launching them easier: :ref:`MOLA GUI apps <mola_lo_apps>`.

Apart from this way to run MOLA-LO, two additional ways are provided for convenience:

* :ref:`mola-lidar-odometry-cli <mola_lidar_odometry_cli>`: this standalone program
  is provided as a way to **process a given dataset as fast as possible**, without
  any interaction with GUIs, message subscription or reception, etc.
  It is also great for scripting and automating SLAM pipelines from raw datasets or rosbags.
* :ref:`ROS 2 integration <mola_lo_ros>`: ROS 2 launch files are also provided for easier integration
  for real-time odometry and mapping.

When running within ROS 2, its health status is published on ``/diagnostics``:
see :ref:`ROS 2 diagnostics (REP-107) <mola_lo_diagnostics>`.

|

.. _mola-internal-arch:

Internal architecture
-------------------------

Internally, MOLA LO is based on mp2p_icp filtering and ICP pipelines:

.. figure:: imgs/mola_lidar_odometry_architecture.png
   :width: 690

   Block diagram of the MOLA-LO module (Figure adapted from :cite:`blanco2025mola_lo`).


Most blocks in the diagram above can be redefined without coding, just changing the :ref:`MOLA-LO pipeline configuration YAML file <mola_lo_pipelines>`.
Refer to the MOLA LO paper for further details.

.. note::

  You cannot debug what you cannot see. A powerful GUI named :ref:`icp-log-viewer <app_icp-log-viewer>`
  is provided to carefully inspect the internals of ICP optimization iterations.

