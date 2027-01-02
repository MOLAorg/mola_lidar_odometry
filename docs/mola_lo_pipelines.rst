.. _mola_lo_pipelines:

============================
LO/LIO pipelines
============================

.. contents::
   :depth: 1
   :local:
   :backlinks: none

____________________________________________


Most :ref:`parts <mola-internal-arch>` of the MOLA-LO system are **configured dynamically** from a YAML file.
Basically, the whole design about how many **local map layers** exist, the pointcloud **processing pipelines**,
**ICP matchers and optimizers**, etc. can be changed from this YAML file, without the need to touch the code or recompile.
Users can design new systems by learning how to modify the provided pipeline files.

The best way to understand the different parts of this file is to browse the YAML file of :ref:`the GICP pipeline <mola_3d_gicp_pipeline>`,
the base of :ref:`the default one <mola_3d_dual_pipeline>` for 3D LiDARs. Most of the times, comments in the YAML are self-explanatory.
The 3D pipeline files are short: each one lists the :ref:`pipeline blocks <mola_lo_pipeline_blocks>` it is made of,
and each block holds one part of the configuration (sensor inputs, ICP, local map, ...).
In case of doubts, do not hesitate to `open an issue <https://github.com/MOLAorg/mola/issues>`_ to ask.

.. note::

   This page also enumerates all **environment variables** that can be defined to modify the behavior of the pipelines.

.. dropdown:: MOLA-specific YAML extensions
    :icon: light-bulb

    MOLA-LO uses the C++ library ``mola_yaml`` to parse YAML files, hence all YAML language extensions defined there
    applies to input YAML files used anywhere in a MOLA-LO system, e.g. ``${VAR|default}`` means "replace by environment
    variable ``VAR`` or, if it does not exist, by ``default``". Read all about :ref:`MOLA YAML extensions <yaml_extensions>`.

.. dropdown:: Specifying the pipeline file in MOLA-LO apps
   :icon: checklist

   All MOLA-LO :ref:`GUI applications <mola_lo_apps>` default to the symlink ``lidar3d-default.yaml``, which at present
   points to the :ref:`3D LiDAR GICP pipeline with a dual map <mola_3d_dual_pipeline>`
   defined below. To use the alternative 2D pipeline or any other custom pipeline, please set the corresponding environment
   variable before invoking the :ref:`GUI application <mola_lo_apps>` (or derive your own script by copying and modifying the provided ones).
   For example:

   .. code-block:: bash

      # Example using the 3D-NDT alternative pipeline:
      MOLA_ODOMETRY_PIPELINE_YAML=$(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry/pipelines/lidar3d-ndt.yaml \
      MOLA_LOCAL_VOXELMAP_RESOLUTION=5.0 \
      mola-lo-gui-rosbag2  # [...]

   The ``mola-lo-cli-*`` wrappers use the same default and variable. If you call the
   :ref:`CLI interface <mola_lidar_odometry_cli>` directly instead, the pipeline file must always be
   given with ``-c``: there is none by default.

.. _mola_lo_essential_parameters:

Essential parameters (start here)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Most users only need the ``MOLA_*`` variables below; the rest of this page documents
the individual pipeline blocks and the knobs of each one. Defaults are those of the
shipped launch files and :ref:`default 3D pipeline <mola_3d_dual_pipeline>`, unless noted otherwise.

.. list-table::
   :header-rows: 1
   :widths: 32 18 50

   * - Variable
     - Default
     - What it changes
   * - ``MOLA_ODOMETRY_PIPELINE_YAML``
     - ``lidar3d-default.yaml``
     - Pipeline file to use (see the dropdown above). Set it to ``lidar3d-gicp.yaml`` for the point
       map alone. See :ref:`mola_icp_pipelines_summary`.
   * - ``MOLA_LIDAR_TOPIC``, ``MOLA_IMU_TOPIC``
     - ``/ouster/points``, ``/imu``
     - ROS topics of the LiDAR and the IMU, for ROS bags and live ROS 2 input.
       See :ref:`these variables <mola_lo_ros_mola-cli-env-vars>`.
   * - ``MOLA_LIDAR_NAME``, ``MOLA_IMU_NAME``
     - ``lidar``, ``imu``
     - Sensor labels the pipeline reads, not ROS topics: the shipped launch files give these labels to
       the topics above, so change them only for other data sources (e.g. a rawlog with other labels).
       See :ref:`mola_lo_pipeline_sensor_inputs`.
   * - ``MOLA_DESKEW_METHOD``
     - automatic
     - Per-point de-skew method. By default, that of the IMU if there is one and a constant twist if not
       (GICP and cells pipelines; the ICP and NDT ones use the constant twist: set
       ``MotionCompensationMethod::IMU`` for them if there is an IMU). See :ref:`mola_lo_pipeline_deskew`.
   * - ``MOLA_LOCALMAP_CLASS``
     - ``mola::IncrementalPointCloud``
     - Local map class. ``mola::KeyframePointCloudMap`` keeps the points of each keyframe apart, for
       maps whose trajectory may be corrected afterwards (loop closure). See :ref:`gicp_localmap_class`.
   * - ``MOLA_INCREMENTAL_MAP_MAX_SIZE``
     - 200 m, or the sensor range if larger
     - Half side of the cube of local map kept around the vehicle: memory and matching cost grow with it.
       ``mola::KeyframePointCloudMap`` uses ``MOLA_LOCAL_MAP_MAX_SIZE`` instead.
       See :ref:`details <mola_lo_incremental_map_params>`.
   * - ``MOLA_MINIMUM_ICP_QUALITY``
     - ``0.25`` (``0.50`` in ``lidar3d-gicp.yaml`` and ``lidar3d-cells.yaml``)
     - Minimum ICP quality, in [0, 1], to accept a registration. A rejected scan is not added to the
       map, and the pose follows the motion model prediction, if any.
       See :ref:`mola_lo_pipeline_general_options`.
   * - ``MOLA_LO_PUBLISH_REF_FRAME``
     - ``odom`` (``map`` with the ROS 2 launch file)
     - Reference (parent) frame of the published poses and maps.
       See :ref:`mola_lo_pipeline_general_options`.
   * - ``MOLA_LO_PUBLISH_VEHICLE_FRAME``
     - ``base_link``
     - Name of the vehicle (child) frame of the published poses; no transformation is applied.
       See :ref:`mola_lo_pipeline_general_options`.
   * - ``MOLA_LO_INITIAL_LOCALIZATION_METHOD``
     - ``InitLocalization::Auto``
     - Start-up pose: ``FixedPose`` (``MOLA_INITIAL_X``, ..., ``MOLA_INITIAL_ROLL``, all ``0`` by
       default), ``PitchAndRollFromIMU``, ``Auto`` (the latter if there is an IMU, the former if not),
       or ``FromStateEstimator`` (wait for the state estimator,
       e.g. with GNSS). See :ref:`mola_lo_pipeline_initial_localization`.
   * - ``MOLA_MIN_TIME_BETWEEN_SCANS``
     - ``1e-3`` s
     - Optional fixed decimation to save CPU: for 1 of N scans of an F Hz LiDAR, use ``(N - 0.5) / F``.
       See :ref:`mola_lo_pipeline_sensor_inputs`.
   * - ``MOLA_GENERATE_SIMPLEMAP``, ``MOLA_SIMPLEMAP_OUTPUT``
     - ``false``, ``final_map.simplemap``
     - Save the keyframe map (simple-map) at the end of the session, e.g. to build a metric map from
       it later. See :ref:`mola_lo_pipeline_simplemap`.
   * - ``MOLA_GUI_SHOW_LOCAL_MAP``
     - ``true`` (``false`` in the NDT pipeline)
     - Render the local map in the GUI; turn it off for very large maps or low-end GPUs.
       See :ref:`mola_lo_pipeline_visualization`.

.. note::

   ``ros2-lidar-odometry.launch.py`` sets several of these variables from its
   :ref:`launch arguments <mola_lo_ros_launch_arguments>`, which take precedence over exported values:
   use ``lidar_topic_name``, ``imu_topic_name``, ``mola_lo_pipeline``, ``mola_deskew_method`` (or
   ``use_imu_for_lio:=True``), ``mola_lo_reference_frame``, ``mola_tf_base_link`` (the vehicle frame),
   ``initial_localization_method``, ``min_time_between_scans`` and ``generate_simplemap`` instead.

|

____________________________________________

|

.. _mola_icp_pipelines_summary:

Summary of ICP pipelines
~~~~~~~~~~~~~~~~~~~~~~~~

The table below summarizes the optimization algorithm and local-map types used by the ICP pipelines in MOLA-LO.
When saving a map to a ``*.mm`` file, the corresponding C++ class will match the “Local map type” column.
Remember that the accompanying ``.simplemap`` file will always contain a keyframe-map representation
independent of the local map type used for ICP.

To use a prepared ``.mm`` map for localization, ensure it contains a layer named ``localmap`` with the **exact C++ class** listed below.
Any other layer of the pipeline that the file lacks (e.g. the ``cells`` layer of the default one, in maps saved with
another pipeline) starts empty, and does not take part in the registration while it is.

+-----------------------+---------------------------------------------------------+---------------------------------------------+
| Pipeline config file  | Local map type and layer name                           | ICP algorithm                               |
+=======================+=========================================================+=============================================+
| ``lidar3d-gicp-``     | The point cloud of ``lidar3d-gicp.yaml`` (layer:        | Generalized ICP (“cov-to-cov”) with the     |
| ``dual-cells.yaml``   | ``localmap``), plus a voxel map of surface statistics   | points and with the planes and Gaussians    |
|    (Default)          | (``mola::VoxelStatsMap``, layer: ``cells``)             | of the cells, in one solve                  |
+-----------------------+---------------------------------------------------------+---------------------------------------------+
| ``lidar3d-gicp.yaml`` | Incremental 3D point cloud with a voxel-hash index      | Generalized ICP (“cov-to-cov”)              |
|                       | (``mola::IncrementalPointCloud``, layer: ``localmap``)  |                                             |
|                       |                                                         |                                             |
|                       | Alternatively, keyframe-based 3D point clouds           |                                             |
|                       | (:ref:`doxid-classmola_1_1_keyframe_point_cloud_map`),  |                                             |
|                       | selected via ``MOLA_LOCALMAP_CLASS``: see               |                                             |
|                       | :ref:`gicp_localmap_class`.                             |                                             |
+-----------------------+---------------------------------------------------------+---------------------------------------------+
| ``lidar3d-icp.yaml``  | Voxel-based 3D point clouds (layer: ``localmap``)       | Standard ICP (point-to-point)               |
|                       | (:ref:`doxid-classmola_1_1_hashed_voxel_point_cloud`)   |                                             |
+-----------------------+---------------------------------------------------------+---------------------------------------------+
| ``lidar3d-ndt.yaml``  | Voxel-based 3D NDT map (layer: ``localmap``)            | Standard ICP (point-to-plane, point-to-     |
|                       | (:ref:`doxid-classmola_1_1_n_d_t`)                      | point)                                      |
+-----------------------+---------------------------------------------------------+---------------------------------------------+
| ``lidar2d.yaml``      | Voxel-based 2D occupancy map (layer: ``localmap``)      | Standard ICP (point-to-occupied-voxel)      |
|                       | (``mrpt::maps::CVoxelMap``)                             |                                             |
+-----------------------+---------------------------------------------------------+---------------------------------------------+

____________________________________________

|

.. _mola_3d_gicp_pipeline:

1. Generalized ICP (GICP) pipeline for 3D LiDAR (``lidar3d-gicp.yaml``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
This is the base of the :ref:`default pipeline <mola_3d_dual_pipeline>`, which adds a second map next to it: everything
below applies to both.

This pipeline keeps a local point cloud map around the vehicle (see :ref:`gicp_localmap_class` below), and exploits the
Generalized ICP algorithm :cite:`segal2009gicp`.

.. image:: https://mrpt.github.io/imgs/MOLA_LIO_Oxford_Spires_stairs.gif


.. note::

   This pipeline can be LO (default) or LIO. To **actually employ IMU data**, you must enable the ROS 2 launch file argument:

   .. code-block:: bash

      ros2 launch [...] \
        mola_deskew_method:=MotionCompensationMethod::IMU \
        [...]

   or, if using MOLA from the CLI: 

   .. code-block:: bash

      MOLA_DESKEW_METHOD=MotionCompensationMethod::IMU \
      mola-lo-gui-rosbag2 [...]


.. note::

   See: :ref:`pipelines_env_vars`

.. _gicp_localmap_class:

Selecting the local map class
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

This pipeline can build its local map with either of two classes. Both implement
the ``mp2p_icp::NearestPointWithCovCapable`` interface required by the
``Matcher_Cov2Cov`` matcher, and the choice applies to **both** the ``localmap``
layer and the per-scan ``observation`` layer, since ICP pairs the two:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - ``MOLA_LOCALMAP_CLASS``
     - Description
   * - ``mola::IncrementalPointCloud``
     - **Default.** Single global frame, holding one incremental spatial index
       that is updated in place instead of being rebuilt on every scan. The
       index is selectable: a hashed voxel grid (``VoxelHash``, the default) or
       an incremental, self-balancing k-d tree (``KDTree``).
       With a central map that closes loops (e.g. ``mola_mapper``), the local
       map is rebuilt from the corrected keyframes after each correction (see
       ``MOLA_LO_LOCAL_MAP_REBUILD``).
   * - ``mola::KeyframePointCloudMap``
     - Keyframe-based: points are stored in per-keyframe local frames, so the
       map survives a loop-closure re-map. Select it for SLAM
       (``mola_sm_loop_closure``) and for any mapping session where the
       trajectory may be corrected after the fact.

To select the keyframe map from the CLI:

.. code-block:: bash

   MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap \
   MOLA_ODOMETRY_PIPELINE_YAML=$(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry/pipelines/lidar3d-gicp.yaml \
   mola-lo-gui-rosbag2 /path/to/dataset.mcap

or from a ROS 2 launch file:

.. code-block:: bash

   MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap \
   ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py [...]

Without ``MOLA_ODOMETRY_PIPELINE_YAML``, the same class is used for the point map of the default pipeline.

.. note::

   The default ``VoxelHash`` index of ``mola::IncrementalPointCloud`` has no
   extra requirements. The ``KDTree`` index needs ``mola_metric_maps`` to have
   been built against **nanoflann >= 1.10.0**, the release that introduced the
   incremental k-d tree index. On ROS distributions shipping an older nanoflann
   selecting it throws an explanatory error rather than silently falling back.

Tuning is done through the ``MOLA_INCREMENTAL_MAP_*`` variables, see
:ref:`pipelines_env_vars`.

.. dropdown:: YAML listing
    :icon: code-review

    File: `mola_lidar_odometry/pipelines/lidar3d-gicp.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/lidar3d-gicp.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/lidar3d-gicp.yaml
       :language: yaml

    See :ref:`mola_lo_pipeline_blocks` for the contents of each block.

|

____________________________________________

|

.. _mola_3d_icp_pipeline:

2. ICP pipeline for 3D LiDAR (``lidar3d-icp.yaml``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
This was the **reference configuration** used for most examples in the MOLA-LO paper :cite:`blanco2025mola_lo`,
and should work great out of the box for most common situations, although the newer pipeline :ref:`lidar3d-gicp-dual-cells.yaml <mola_3d_dual_pipeline>`
is now the default and recommended in general.

As described in the paper :cite:`blanco2025mola_lo`, this pipeline defines a **voxel-based 3D point-cloud local map**,
and filtering pipelines to **downsample** incoming raw LiDAR data.

.. image:: https://mrpt.github.io/imgs/mola-slam-kitti-demo.gif

.. note::

   See: :ref:`pipelines_env_vars`

.. dropdown:: YAML listing
    :icon: code-review

    File: `mola_lidar_odometry/pipelines/lidar3d-icp.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/lidar3d-icp.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/lidar3d-icp.yaml
       :language: yaml

    See :ref:`mola_lo_pipeline_blocks` for the contents of each block.


|

____________________________________________

|


.. _mola_3d_ndt_pipeline:

3. 3D mapping pipeline using 3D-NDT (``lidar3d-ndt.yaml``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
This is an **alternative configuration** for 3D mapping used in the MOLA-LO paper, and should also work great
out of the box for most common situations where, *at least*, part of the environment has flat surfaces.

As described in the paper :cite:`blanco2025mola_lo`, this pipeline uses an NDT-like :cite:`magnusson2007scan` local map, based on **3D voxels**
whose contents switch between bare points and Gaussians depending on how planar and how many points are.
This pipeline exploits the **point-to-plane pairings**.

.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mola-slam-mulran-demo-ndt.mp4" type="video/mp4">
     </video>
   </div>

.. note::

   See: :ref:`pipelines_env_vars`

.. dropdown:: YAML listing
    :icon: code-review

    File: `mola_lidar_odometry/pipelines/lidar3d-ndt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/lidar3d-ndt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/lidar3d-ndt.yaml
       :language: yaml

    See :ref:`mola_lo_pipeline_blocks` for the contents of each block.


|

____________________________________________

|


4. Pipeline for 2D LiDAR (``lidar2d.yaml``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
This alternative configuration uses an **occupancy voxel map** instead of point clouds
as local map, and performs **ray-tracing** to accumulate evidence about the freeness
or occupancy of voxels from 2D LiDAR scans.
It is recommended to use wheel odometry to help the mapping process.

.. image:: https://mrpt.github.io/imgs/lidar2d-radish-demo.gif

.. note::

   See: :ref:`pipelines_env_vars`

.. dropdown:: YAML listing
    :icon: code-review

    File: `mola_lidar_odometry/pipelines/lidar2d.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/lidar2d.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/lidar2d.yaml
       :language: yaml


|

____________________________________________

|

.. _mola_lo_cells_pipeline:

5. Scan against a map of surface statistics (``lidar3d-cells.yaml``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
An experimental alternative to the GICP pipeline, with the same inputs, de-skew, decimation and acceptance. The
local map holds no points: a ``mola::VoxelStatsMap`` (layer ``cells``) keeps the running mean and scatter of each
0.5 m cell, with equal weight per scan, and offers a plane or Gaussian model in metric units once a cell has seen
``MOLA_CELLS_MIN_SCANS`` scans. ``mp2p_icp::Matcher_VoxelCell`` pairs each ``decimated_for_icp`` point, with the
covariance of its own 2 m neighborhood in the scan (``mp2p_icp_filters::FilterPointCovariances``, in
m\ :sup:`2`), with the cell it falls in, as cov2cov pairings, so the solver is the GICP one.

A cell update is cheap, so the map is fed every 0.2 m / 2 deg (``MOLA_MIN_XYZ_BETWEEN_MAP_UPDATES``,
``MOLA_MIN_ROT_BETWEEN_MAP_UPDATES``) instead of at the keyframe spacing of the point-map pipelines.

Its knobs (all optional): ``MOLA_CELLS_WEIGHT`` (scale of every pairing's information, default 1),
``MOLA_CELLS_PAIRS_REF`` (each pairing weighs ``N_ref / N``, default 3000), ``MOLA_CELLS_RESIDUAL_SIGMA``
(0.01 m), ``MOLA_CELLS_NEIGHBOR_FALLBACK`` (true), ``MOLA_CELLS_VOXEL_SIZE`` (0.5 m), ``MOLA_CELLS_MIN_SCANS``
(5), ``MOLA_CELLS_PLANE_MAX_THICKNESS`` (0.03 m), ``MOLA_CELLS_PLANE_MIN_RATIO`` (20),
``MOLA_CELLS_MAP_INPUT_LAYER`` (``decimated_for_map``), ``MOLA_CELLS_MAP_EXTENT`` (half side of the cube of cells
kept; if set, its value is used as given, otherwise the default is
``max(MOLA_INCREMENTAL_MAP_MIN_SIZE, 1.0*ESTIMATED_OBSERVATION_RADIUS)``, the same as the point map's), ``MOLA_CELLS_SCAN_COV_KNN``
(20), ``MOLA_CELLS_SCAN_COV_RADIUS`` (2 m), ``MOLA_CELLS_LOW_SUPPORT`` (``none``, or ``drop``, the
default in ``lidar3d-gicp-dual-cells.yaml``: withholds the cells fed by fewer than
``MOLA_CELLS_LOW_SUPPORT_MIN_RINGS`` scan lines, default 3, since one or two lines define no surface normal, or a poor
one, and on open ground they move with the sensor; clouds without a ``ring`` field are not affected; do not use it in
``lidar3d-cells.yaml`` with LiDARs of few rings, since it would leave the map almost empty), ``MOLA_CELLS_THIN_RINGS`` (``0``, off; ``3`` in
``lidar3d-gicp-dual-cells.yaml``: cells fed by fewer scan lines than this, which define no surface normal, are
paired by their full covariance and without information along the elevation of the scan point, with an angular sigma
``MOLA_CELLS_THIN_ELEVATION_SIGMA_DEG``, 10 deg; the elevation is that of the vehicle frame, so the LiDAR is assumed
to spin around a nearly vertical axis; it needs releases of mp2p_icp and mola after 3.4.0 and 3.8.0, older ones ignore
it); see the block files for the rest.

.. dropdown:: YAML listing
    :icon: code-review

    File: `mola_lidar_odometry/pipelines/lidar3d-cells.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/lidar3d-cells.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/lidar3d-cells.yaml
       :language: yaml

|

____________________________________________

|

.. _mola_3d_dual_pipeline:

6. GICP with a dual map (``lidar3d-gicp-dual-cells.yaml``)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
This is the **default configuration** for 3D LiDARs, and the recommended one with an IMU: ``lidar3d-default.yaml``
points to it. It keeps the point map of :ref:`lidar3d-gicp.yaml <mola_3d_gicp_pipeline>`, with all its options, and adds
the cell layer of :ref:`lidar3d-cells.yaml <mola_lo_cells_pipeline>` next to it, as a second cov2cov block in the same
solve. The points keep the detail; the cells, which average many scans, hold the long flat surfaces that define the
vertical and the heading.

With the **LiDAR alone** it depends on the place: over 12 sequences run without their IMU, its error was clearly lower on
three and clearly higher on five, and higher on long drives. The profiles for LiDAR alone (KITTI, Paris-LuCo and
rawlogs) use the point map, except that of KITTI-360, where the dual map was better in the six drives tested. To select it for any other input (with the ROS 2 launch file, also
``mola_lo_pipeline:=../pipelines/lidar3d-gicp.yaml``):

.. code-block:: bash

   MOLA_ODOMETRY_PIPELINE_YAML=$(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry/pipelines/lidar3d-gicp.yaml \
   mola-lo-gui-rosbag2 /path/to/dataset.mcap

A metric cell pairing carries 10-20x the information of a GICP one, so its share is set with ``MOLA_CELLS_WEIGHT``
(default 0.25), and that of the cells without a plane, relative to it, with ``MOLA_CELLS_GAUSSIAN_WEIGHT`` (default
0.28). By default a point whose own cell is not active stays unpaired (``MOLA_CELLS_NEIGHBOR_FALLBACK=false``) and
each pair weighs the same however many there are (``MOLA_CELLS_PAIRS_REF=0``). The ICP quality is that of the points
alone (``MOLA_CELLS_COUNT_IN_PAIRED_RATIO=false``): far from the sensor, e.g. for a drone high above the ground, the
points are farther apart than the cells and leave most of them empty, however good the registration is. For the same
reason, ``MOLA_ICP_COV_MAX_PAIR_SIGMA`` (1.41 m, that of a GICP pairing) bounds what a cell adds to the covariance of the
registration along the directions that it does not observe. Eight more defaults differ from those of
``lidar3d-gicp.yaml``: ``MOLA_MINIMUM_ICP_QUALITY`` (0.25), ``MOLA_MINIMUM_ICP_QUALITY_AT_START`` (0.55),
``MOLA_GYRO_ROTATION_PRIOR`` (``true``),
``MOLA_OBSERVATION_RADIUS_OUTLIER_RATIO`` (10), ``MOLA_OBSERVATION_RADIUS_LAYER`` (``decimated_for_icp``),
``MOLA_MAXIMUM_RANGE_FILTER`` (1.6 times the observation radius),
``MOLA_MAX_ICP_ITERATIONS_NO_MOTION_MODEL`` (50) and ``MOLA_ONLY_FIRST_MATCHER_NO_MOTION_MODEL`` (``true``). Two environment
variables select its blocks:

- ``MOLA_CELLS_FEED``: which scans each layer takes.

  - ``keyframes``: both layers, the keyframes of ``blocks/localmap-updates.yaml``.
  - ``between``: also, between keyframes, the cells take a scan every 0.5 m / 10 deg
    (``MOLA_CELLS_MIN_XYZ_BETWEEN_UPDATES``, ``MOLA_CELLS_MIN_ROT_BETWEEN_UPDATES``).
  - ``points`` (default): as ``between``, and from every scan between keyframes the point map takes the points that
    fall where it has none closer than ``MOLA_POINTS_MIN_DISTANCE_TO_MAP`` (Default: ``0.11`` [m]). The keyframe
    distance grows with the turn rate and with the farthest return, and a surface that is not in the point map yet is
    paired with its neighbors, e.g. the next tread of a staircase with the one below. The rest of the scan is not
    inserted: a second copy of what the map has, placed with the last poses, would pull the next scans toward them. It
    needs an mp2p_icp whose ``FilterMerge`` has ``min_distance_to_target``; with an older one, a warning is shown and
    ``points`` is the same as ``between``.

    Only the scans de-skewed with an IMU are inserted this way, since the others are less reliable if taken while
    turning. With the rest ``points`` is the same as ``between``: with the ``Linear`` method, with ``None`` (e.g. clouds
    that arrive already corrected), and for clouds without a time per point. The pipeline variable
    ``DESKEW_WITHOUT_IMU`` is 1 for them, and 0 for the scans de-skewed with an IMU. Nor does ``points`` differ from
    ``between`` with ``MOLA_LOCALMAP_CLASS=mola::KeyframePointCloudMap``, where each insertion is a keyframe.
- ``MOLA_CELLS_SCAN_SIDE``: ``keypoints`` (default), a scan layer of its own (``decimated_for_cells``): one point per
  1 m voxel (``MOLA_CELLS_KEYPOINT_VOXEL``), the representative closest to the voxel average, chosen among those of a
  0.25 m grid (``MOLA_CELLS_KEYPOINT_FINE_VOXEL``, layer ``cells_keypoints_fine``): evenly spread points from the
  middle of their voxels, rather than the first point of each voxel in scan order; ``points``, the decimated scan
  points; ``point_covs``, the same points with their 2 m k-NN covariances. The cells are fed from that 0.25 m layer in
  the three cases (``MOLA_CELLS_MAP_INPUT_LAYER``).

These weights are low on purpose: with more, the cells can pull the registration off on hand-held sensors that move
fast close to the surfaces. In wide places a higher weight is more accurate: with ``MOLA_LO_TUNED=1``, the wrappers
for Oxford Spires, BotanicGarden, MCD and VBR set ``MOLA_CELLS_GAUSSIAN_WEIGHT=1`` and ``MOLA_CELLS_PAIRS_REF=3000``.
That variable enables the settings tuned for each dataset, which those for GEODE and GrandTour have too. Without it, all
the datasets with an IMU run with the same settings.

It needs a mola built with ``mola::VoxelStatsMap`` (against an ``mp2p_icp`` with ``NearestCellCapable``); without it,
the start fails rather than falling back, so mp2p_icp, mola and mola_lidar_odometry are released together.
``mp2p_icp`` <= 3.4.0 ignores ``MOLA_CELLS_GAUSSIAN_WEIGHT``, ``MOLA_CELLS_COUNT_IN_PAIRED_RATIO`` and
``MOLA_ICP_COV_MAX_PAIR_SIGMA``: the result is less accurate, and high above the ground it does not work.

.. dropdown:: YAML listing
    :icon: code-review

    File: `mola_lidar_odometry/pipelines/lidar3d-gicp-dual-cells.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/lidar3d-gicp-dual-cells.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/lidar3d-gicp-dual-cells.yaml
       :language: yaml

|

____________________________________________

|

.. _mola_lo_pipeline_blocks:

Pipeline blocks
~~~~~~~~~~~~~~~~~~~~~~~~

The 3D pipeline files (``lidar3d-gicp.yaml``, ``lidar3d-icp.yaml``, ``lidar3d-ndt.yaml``) are assembled from
**blocks**: small YAML files under ``pipelines/blocks/``, each holding one part of the configuration.
A pipeline file lists its blocks under the ``$import`` key, and then sets only what is particular to it:

.. code-block:: yaml

   $import:
     - ${MOLA_LO_BLOCK_INPUTS|blocks/inputs.yaml}
     - ${MOLA_LO_BLOCK_ICP|blocks/icp-gicp.yaml}
     # [...]

   params:
     pipeline_name: "GICP (Generalized ICP) with cov-to-cov pairings"

The blocks are merged in the order they are listed, and the keys written in the pipeline file itself override them all.
Maps are merged key by key, while lists (e.g. a sequence of filters) are replaced as a whole, so each list belongs to exactly one block.
Blocks shared by several pipelines are what keeps them from drifting apart: a new option added to, e.g., ``inputs.yaml``
reaches every pipeline at once.

.. list-table::
   :header-rows: 1
   :widths: 28 22 38 12

   * - Block file(s)
     - Environment variable
     - Contents
     - Used by
   * - ``inputs.yaml``
     - ``MOLA_LO_BLOCK_INPUTS``
     - LiDAR, IMU and GNSS sensor labels, multi-LiDAR synchronization, observation radius estimation
     - all 3D
   * - ``imu-gravity.yaml``
     - ``MOLA_LO_BLOCK_IMU_GRAVITY``
     - Online map-frame gravity estimation from the IMU (optional map-frame re-level)
     - GICP
   * - ``runtime.yaml``
     - ``MOLA_LO_BLOCK_RUNTIME``
     - Published frame names, diagnostics thresholds, trajectory output, profiling, debug traces, scan validity checks
     - all 3D
   * - ``acceptance.yaml``
     - ``MOLA_LO_BLOCK_ACCEPTANCE``
     - Acceptance of registration results: minimum ICP quality, pose prior weight, Mahalanobis gate, debug ICP logs
     - all 3D
   * - ``adaptive-threshold.yaml``
     - ``MOLA_LO_BLOCK_ADAPTIVE_THRESHOLD``
     - Adaptive matching threshold controller
     - all 3D
   * - ``simplemap.yaml``
     - ``MOLA_LO_BLOCK_SIMPLEMAP``
     - Keyframe map (simplemap) generation
     - all 3D
   * - ``visualization.yaml``
     - ``MOLA_LO_BLOCK_VISUALIZATION``
     - GUI options
     - all 3D
   * - ``initial-localization.yaml``
     - ``MOLA_LO_BLOCK_INITIAL_LOCALIZATION``
     - Initial localization method and its parameters
     - all 3D
   * - ``icp-gicp.yaml``, ``icp-pt2pt.yaml``, ``icp-ndt.yaml``
     - ``MOLA_LO_BLOCK_ICP``
     - ICP settings: solver, matchers, quality evaluators (one file per method)
     - one each
   * - ``localmap-updates.yaml``
     - ``MOLA_LO_BLOCK_LOCALMAP_UPDATES``
     - When to insert keyframes into the local map, and how far to keep them
     - all 3D
   * - ``localmap-gicp.yaml``, ``localmap-pt2pt.yaml``, ``localmap-ndt.yaml``
     - ``MOLA_LO_BLOCK_LOCALMAP``
     - Local map class and options, and how observations are inserted into it (one file per method)
     - one each
   * - ``observations-common.yaml``
     - ``MOLA_LO_BLOCK_OBSERVATIONS_COMMON``
     - Per-point timestamp adjustment and the optional user pre-filter
     - all 3D
   * - ``observations-gicp.yaml``, ``observations-pt2pt.yaml``, ``observations-ndt.yaml``
     - ``MOLA_LO_BLOCK_OBSERVATIONS``
     - Observation generators and filter passes (decimation, de-skew) (one file per method)
     - one each
   * - ``deskew-early.yaml``
     - ``MOLA_LO_BLOCK_DESKEW_EARLY``
     - Range filter and de-skew of the whole raw scan, before decimation
     - GICP
   * - ``deskew-viz.yaml``
     - ``MOLA_LO_BLOCK_DESKEW_VIZ``
     - De-skew of the raw scan for visualization only
     - GICP, ICP

**Replacing a block.** Each block can be replaced by your own file by setting its environment variable, without editing
or copying any shipped file. The simplest replacement file imports the stock block and changes only what you need:

.. code-block:: yaml

   # my-adaptive-threshold.yaml
   $import: $(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry/pipelines/blocks/adaptive-threshold.yaml

   params:
     adaptive_threshold:
       kp: 1.0

.. code-block:: bash

   MOLA_LO_BLOCK_ADAPTIVE_THRESHOLD=/path/to/my-adaptive-threshold.yaml \
   mola-lo-gui-rosbag2 /path/to/dataset.mcap

Use an **absolute path** in the environment variable: a relative one is resolved against the directory of the
pipeline file, not the current directory.

**Deriving a new pipeline.** To change more than one block, write a new pipeline file that imports a shipped one and
overrides what it needs, as ``lidar3d-gicp-single-filter.yaml``, ``lidar3d-gicp-dual-tsdf.yaml`` or
``lidar3d-icp-blend.yaml`` do. Copying a pipeline file to another directory no longer works on its own,
since its blocks are referenced by relative paths: import it instead. Import ``lidar3d-gicp.yaml`` rather than
``lidar3d-default.yaml`` if you replace the filters of the first pass: the cells of the latter need the scan layer
``cells_keypoints_fine``, which that pass makes.

.. dropdown:: YAML listings of all blocks
    :icon: code-review

    File: `pipelines/blocks/acceptance.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/acceptance.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/acceptance.yaml
       :language: yaml

    File: `pipelines/blocks/adaptive-threshold.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/adaptive-threshold.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/adaptive-threshold.yaml
       :language: yaml

    File: `pipelines/blocks/deskew-early.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/deskew-early.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/deskew-early.yaml
       :language: yaml

    File: `pipelines/blocks/deskew-viz.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/deskew-viz.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/deskew-viz.yaml
       :language: yaml

    File: `pipelines/blocks/icp-gicp.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/icp-gicp.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/icp-gicp.yaml
       :language: yaml

    File: `pipelines/blocks/icp-ndt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/icp-ndt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/icp-ndt.yaml
       :language: yaml

    File: `pipelines/blocks/icp-pt2pt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/icp-pt2pt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/icp-pt2pt.yaml
       :language: yaml

    File: `pipelines/blocks/imu-gravity.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/imu-gravity.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/imu-gravity.yaml
       :language: yaml

    File: `pipelines/blocks/initial-localization.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/initial-localization.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/initial-localization.yaml
       :language: yaml

    File: `pipelines/blocks/inputs.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/inputs.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/inputs.yaml
       :language: yaml

    File: `pipelines/blocks/localmap-gicp.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/localmap-gicp.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/localmap-gicp.yaml
       :language: yaml

    File: `pipelines/blocks/localmap-ndt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/localmap-ndt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/localmap-ndt.yaml
       :language: yaml

    File: `pipelines/blocks/localmap-pt2pt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/localmap-pt2pt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/localmap-pt2pt.yaml
       :language: yaml

    File: `pipelines/blocks/localmap-updates.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/localmap-updates.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/localmap-updates.yaml
       :language: yaml

    File: `pipelines/blocks/observations-common.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/observations-common.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/observations-common.yaml
       :language: yaml

    File: `pipelines/blocks/observations-gicp.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/observations-gicp.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/observations-gicp.yaml
       :language: yaml

    File: `pipelines/blocks/observations-ndt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/observations-ndt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/observations-ndt.yaml
       :language: yaml

    File: `pipelines/blocks/observations-pt2pt.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/observations-pt2pt.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/observations-pt2pt.yaml
       :language: yaml

    File: `pipelines/blocks/runtime.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/runtime.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/runtime.yaml
       :language: yaml

    File: `pipelines/blocks/simplemap.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/simplemap.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/simplemap.yaml
       :language: yaml

    File: `pipelines/blocks/visualization.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/pipelines/blocks/visualization.yaml>`_

    .. literalinclude:: ../../../mola_lidar_odometry/pipelines/blocks/visualization.yaml
       :language: yaml

|

____________________________________________

|

.. _pipelines_env_vars:

Configuring pipelines via environment variables
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

All the following environment variables can be set with ``export VAR=VALUE`` before
invoking any of the MOLA-LO programs (cli, gui, or ROS node), or directly as prefixes
to the invocation line, e.g. ``VAR1=VALUE1 VAR2=VALUE2 mola-xxx``.

Unless said otherwise, all variables are valid for all the pipelines described above.

.. note::

   If using MOLA-LO via mola-cli (which includes the GUI applications or the ROS 2 interface),
   there are additional environment variables to tune each particular
   `mola-cli launch file <https://github.com/MOLAorg/mola_lidar_odometry/tree/develop/mola-cli-launchs>`_.
   Those variables are documented :ref:`here <mola-gui-apps-common-env-vars>`.

.. _mola_lo_pipeline_sensor_inputs:

Sensor inputs: LiDAR
^^^^^^^^^^^^^^^^^^^^^

.. dropdown:: Overriding the LiDAR sensor pose
   :icon: checklist

   To manually override the sensor pose on the vehicle/robot, see also :ref:`these environment variables <mola_lo_ros_mola-cli-env-vars>`,
   or the corresponding :ref:`ROS2 launch arguments <mola_lo_ros_launch_arguments>`.


- ``MOLA_LIDAR_NAME`` (Default: ``['lidar', '/ouster/points']``): A **sensor label** (maybe including a regular expression) of what
  observations are to be treated as input LiDAR point clouds. For most dataset sources, the default ``lidar`` is enough.
  It is **not a ROS topic**: the shipped launch files for ROS bags and live ROS 2 read the topic in ``MOLA_LIDAR_TOPIC``
  and give it this label, so leave it unchanged there. Custom launch files that keep ROS topic names as sensor labels
  need the topic name here instead.
  Read carefully the contents of the `mola-cli launch files <https://github.com/MOLAorg/mola_lidar_odometry/tree/develop/mola-cli-launchs>`_
  and the comments therein to understand the differences.

- ``MOLA_LIDAR_COUNT`` (Default: ``1``): Useful only if using several lidar_sensor_labels or regex's. Can be used to
  work with vehicles with two or more LiDARs.

- ``MOLA_LIDAR_MAX_TIME_OFFSET`` (Default: ``0.1`` [s]): Maximum delay between different LiDAR observations to handle them together.
  Note that deskewing takes into account the exact delays between clouds from different LiDARs.

- ``MOLA_MIN_TIME_BETWEEN_SCANS`` (Default: ``1e-3`` [s]): Skip scans closer in time than this
  to the last processed scan of the same sensor, measured in sensor time. Use it to save CPU by
  processing only 1 out of N scans of an F Hz LiDAR with a value of (N - 0.5) / F, e.g. ``0.15``
  (1 of 2) or ``0.25`` (1 of 3) at 10 Hz. Skipped scans cost almost nothing, and their IMU readings
  are still used. Keep the resulting gap well below the state estimator's
  ``max_time_to_use_velocity_model`` (``MOLA_MAX_TIME_TO_USE_VELOCITY_MODEL``, 0.75 s in the shipped
  estimator files), or its velocity model is lost between scans.

  Measured guidance (22 sequences with an IMU: hand-held, legged and wheeled platforms; plus
  LiDAR-only runs):

  - **With an IMU** (IMU de-skew and the gyroscope rotation prior, ``MOLA_GYRO_ROTATION_PRIOR``),
    1 of 2 kept the accuracy on every sequence and cut the process CPU by 35-45%. 1 of 3 and 1 of 4
    save 50-70%, but made registration fail on a hand-held sequence whose scene was already
    marginal. Without the gyroscope rotation prior, 1 of 2 still lost accuracy on some hand-held
    runs with the simple estimator.
  - **Without an IMU**, the prediction over the larger gap is a constant-velocity extrapolation.
    Hand-held runs failed already at 1 of 2, and car sequences at 1 of 3. Use it only on smooth
    vehicles, and at most 1 of 2.

- ``MOLA_ADAPTIVE_DECIMATION`` (Default: ``false``): Skip LiDAR scans while the platform moves
  little, and process every scan when it moves more. A scan is skipped only if, by the next scan,
  the motion since the last processed one stays within all these budgets:

  - ``MOLA_ADAPTIVE_DECIMATION_MAX_ROTATION_DEG`` (Default: ``8.0`` [deg]): rotation, from the
    integrated gyroscope.
  - ``MOLA_ADAPTIVE_DECIMATION_MAX_DISTANCE`` (Default: ``1.5`` [m]): distance, from the state
    estimator's linear speed.
  - ``MOLA_ADAPTIVE_DECIMATION_MAX_SKIPPED`` (Default: ``3``): consecutive skipped scans.
  - ``MOLA_ADAPTIVE_DECIMATION_MAX_TIME_GAP`` (Default: ``0.45`` [s]): time between processed
    scans. Keep it well below the estimator's ``max_time_to_use_velocity_model``.

  It also processes the scan after a rejected registration or after a dropped scan, and every scan
  for ``MOLA_ADAPTIVE_DECIMATION_QUALITY_HOLD_TIME`` (Default: ``2.0`` [s]) after a registration
  whose quality fell below ``MOLA_ADAPTIVE_DECIMATION_MIN_QUALITY_RATIO`` (Default: ``0.97``) times
  its recent median (``0`` in either turns this rule off): in scenes where registration is
  marginal, the larger steps of skipped scans are what makes it fail. The distance budget uses the
  estimator speed only once the motion model is in use again, so right after a (re)localization
  every scan is processed.

  It needs an IMU: without gyroscope readings every scan is processed, unless
  ``MOLA_ADAPTIVE_DECIMATION_REQUIRE_GYRO`` is ``false``, which takes the rotation from the
  estimator twist. That twist is one processed scan old and misses the start of fast turns.
  It also needs ``MOLA_GYRO_ROTATION_PRIOR=true``, and is ignored (with a warning) without it:
  the rotation of the skipped scans only reaches the registration through that prior. Without it,
  on a hand-held rig, skipping up to 3 scans while the net rotation stayed small broke the
  registration on several sequences (sensor rocking back and forth while walking).
  It acts on top of ``MOLA_MIN_TIME_BETWEEN_SCANS``, and is ignored with several LiDARs. It is
  available in the 3D pipelines (``lidar3d-*.yaml``), not in ``lidar2d.yaml`` nor in
  ``extras/lidar3d-kissicp-like.yaml``. Skipped scans are reported in the diagnostics as
  ``adaptive_skipped_scans``.

  Measured with the defaults on the same 22 IMU sequences as above: it processed 26-36% of the
  scans (fewer on slow, smooth platforms), with no registration failure, including the sequence
  where a fixed 1 of 3 or 1 of 4 broke. That is fewer scans than the safe fixed setting (1 of 2).

- ``MOLA_GYRO_ROTATION_PRIOR`` (Default: ``true`` in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`, ``false`` in the rest):
  ICP pose prior rotation from the gyroscope:
  the last registered pose rotated by the gyroscope rotation since then, with sigma
  ``MOLA_GYRO_ROTATION_PRIOR_SIGMA_DEG`` (Default: ``0.05`` [deg]) plus
  ``MOLA_GYRO_ROTATION_PRIOR_SIGMA_DEG_PER_S`` (Default: ``0.5`` [deg/s]) times the interval. It
  constrains rotations the scene does not (e.g. yaw with few distinctive structures in view), and
  is inert without an IMU. It uses the gyroscope bias of an IMU bias source when one is active
  (e.g. the smoother with IMU preintegration, by default in versions with
  ``imu_bias_from_preintegration``, or with ``MOLA_NAVSTATE_IMU_BIAS_TRACKING=true``); otherwise the
  raw readings.
  Measured with an IMU on 37 sequences (hand-held, legged and wheeled): it lowered the error of
  hand-held runs in a large building by up to 60%, was neutral on most others, and made a few
  worse (up to x1.8). On a hand-held rig with a MEMS gyroscope biased by ~0.7 deg/s and no bias
  source, it bent the whole trajectory (meters of error, doubled walls): that was the delay between the clocks of
  its two sensors, not the bias, and is what the check below is for.

  With ``MOLA_GYRO_ROTATION_PRIOR_CHECK_CLOCK`` (Default: ``true``), the rotations of the first scans are compared
  with the gyroscope for a range of delays between both sensors. If they disagree by more than
  ``MOLA_GYRO_ROTATION_PRIOR_MAX_CLOCK_DELAY`` (Default: ``0.025`` [s]) the prior is not used, and a warning tells
  the delay: correct the stamps of one of the two sensors, since the de-skew suffers from it too. Until there is an
  answer, usually in the first seconds of motion, the prior is only used at rest or in a steady turn, where a delay
  does not matter.

- ``MOLA_LO_PRIOR_COV_FROM_INNOVATION`` (Default: ``false``): builds the covariance of the ICP
  pose prior from the running statistics of the prior-free innovation (the registration the
  point pairings alone would give, relative to the prediction), plus flat floors
  ``MOLA_LO_PRIOR_COV_INNOVATION_FLOOR_LIN`` (Default: ``0.02`` [m]) and
  ``MOLA_LO_PRIOR_COV_INNOVATION_FLOOR_ANG`` (Default: ``0.005`` [rad]), instead of the state
  estimator's prediction covariance. The prior then stays safe whatever the scale of the
  registration covariance (by default that covariance is pessimistic, which keeps the prior weak).
  The estimator's covariance is still used until the statistics are ready (the first
  ``MOLA_LO_PRIOR_COV_INNOVATION_MIN_SAMPLES`` registrations), and always with an mp2p_icp that does
  not report the pairing information (``MP2P_ICP_HAS_MEASUREMENT_INFORMATION``; a warning at start).
  It does not improve accuracy on its own: on 14 LiDAR-inertial sequences it was neutral on most,
  and worse along a long tunnel and on a stairwell. Other knobs:
  ``MOLA_LO_PRIOR_COV_INNOVATION_TAU`` (``10`` [s], time constant of the statistics),
  ``MOLA_LO_PRIOR_COV_INNOVATION_MIN_SAMPLES`` (``10``) and
  ``MOLA_LO_PRIOR_COV_INNOVATION_KEEP_ANCHOR`` (``false``: add the last registration
  covariance).

- ``MOLA_ABS_MIN_SENSOR_RANGE`` (Default: ``5.0`` [m]): Absolute minimum for the otherwise
  automatically detected observation radius (see ``ESTIMATED_OBSERVATION_RADIUS``).

- ``MOLA_OBSERVATION_RADIUS_OUTLIER_RATIO`` (Default: ``10`` in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`,
  ``0``, off, in the rest): The radius of a scan is at most this many times the 99.9 % quantile of the ranges of its
  points, so a few stray returns hundreds of meters away do not enlarge every parameter that depends on it.

- ``MOLA_OBSERVATION_RADIUS_LAYER`` (Default: ``decimated_for_icp`` in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`,
  empty in the rest): The layer of the filtered scan whose points define the observation radius. Empty: the first one with
  points, by name.

- ``MOLA_MINIMUM_RANGE_FILTER`` (Default: 3% of the estimated observation radius): Minimum range
  (L-infinity cube around ``base_link``) for 3D points used by ICP; intended to cut out points coming from
  the robot/vehicle body itself or a person standing right next to it.

- ``MOLA_MAXIMUM_RANGE_FILTER`` (Default: 1.6 times the estimated observation radius in the
  :ref:`dual map pipeline <mola_3d_dual_pipeline>`, 1.2 times in the rest): Maximum range of the 3D points used by ICP.
  In a long tunnel, the farthest points are those that tell the advance.

- ``MOLA_MINIMUM_RANGE_FILTER_L_INFINITY`` (Default: ``true``): Shape of the minimum (and maximum) range
  filter. ``true``: L-infinity cube around ``base_link``, which covers a vehicle footprint. ``false``:
  Euclidean sphere, which keeps the closest structure along the cube's diagonals (narrow stairwells and
  corridors). The hand-held dataset profiles set it to ``false``.

- ``MOLA_SPARSE_SCAN_REFILTER`` (Default: ``true``): The range filter follows the observation radius of
  recent scans, so when the sensor suddenly sees only nearby surfaces (e.g. a hand-held sensor brought
  close to a wall), its minimum range can remove every point. If enabled, a scan whose ``decimated_for_icp``
  layer keeps fewer than ``MOLA_SPARSE_SCAN_REFILTER_MIN_POINTS`` (Default: ``200``) points is filtered again
  with the radius of that scan alone (the 0.98 quantile of its point norms, at least
  ``MOLA_ABS_MIN_SENSOR_RANGE``), if smaller. Every parameter derived from ``ESTIMATED_OBSERVATION_RADIUS``
  takes that radius for that scan only. Scans with enough points are not affected.

Sensor inputs: IMU (optional)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. dropdown:: Overriding the IMU sensor pose
   :icon: checklist

   To manually override the sensor pose on the vehicle/robot, see also :ref:`these environment variables <mola_lo_ros_mola-cli-env-vars>`,
   or the corresponding :ref:`ROS2 launch arguments <mola_lo_ros_launch_arguments>`.

- ``MOLA_IMU_NAME`` (Default: ``imu``): **Sensor label** (or regex) of the observations with IMU data, if it exists.
  This is used to estimate the vehicle's pose and velocity, and to deskew point clouds.
  For most dataset sources, the default ``imu`` is enough.
  It is **not a ROS topic**: the shipped launch files for ROS bags and live ROS 2 read the topic in ``MOLA_IMU_TOPIC``
  and always label it ``imu``, so changing this there makes the pipeline ignore the IMU. Custom launch files that keep
  ROS topic names as sensor labels need the topic name here instead.
  Read carefully the contents of the `mola-cli launch files <https://github.com/MOLAorg/mola_lidar_odometry/tree/develop/mola-cli-launchs>`_
  and the comments therein to understand the differences.

- ``MOLA_DESKEW_IGNORE_ACCELEROMETER`` (Default: ``false``): Enable if a noisy IMU sensor causes shaky motion in the estimation,
  but you still want to use gyroscope for precise deskewing in LIO.


Sensor inputs: Wheels odometry (optional)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Wheel (or other) odometry readings are fused by the state estimator, not by the pipeline. The shipped
launch files forward them under the **sensor label** ``MOLA_ODOM_SENSOR_LABEL`` (default ``odom_wheels``).
The pipeline itself uses an odometry label in optional features such as:

- ``MOLA_DESKEW_ODOMETRY_NAME`` (Default: empty, disabled): **Sensor label** of an odometry source (e.g. leg
  or wheel odometry) whose velocity is used to de-skew each sweep, instead of the state estimator's.

Sensor inputs: GPS (GNSS) (optional)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. dropdown:: Overriding the GNSS/GPS sensor pose
   :icon: checklist

   To manually override the sensor pose on the vehicle/robot, see also :ref:`these environment variables <mola_lo_ros_mola-cli-env-vars>`,
   or the corresponding :ref:`ROS2 launch arguments <mola_lo_ros_launch_arguments>`.


- ``MOLA_GPS_NAME`` (Default: ``gps``): **Sensor label** (or regex) of GNSS observations inside the pipeline.
  Used only for storage in simple-maps for post-processing (geo-referencing, etc.).

  .. note::

     For ROS 2 live or rosbag sources, the ROS topic name that the bridge subscribes to is controlled separately
     by ``MOLA_GNSS_TOPIC`` (see :ref:`the sensor-input environment variables <mola_lo_ros_mola-cli-env-vars>`). These are two different variables:
     ``MOLA_GPS_NAME`` is the internal sensor label; ``MOLA_GNSS_TOPIC`` is the ROS topic.

- ``MOLA_ATTITUDE_IMU_NAME`` (Default: empty, disabled): **Sensor label** (or regex) of a second IMU whose
  readings are only stored into simple-map keyframes, instead of those of ``MOLA_IMU_NAME``. Use it for an external
  AHRS providing absolute attitude (azimuth), which ``mola-sm-georeferencing`` uses to observe the map yaw, while
  the LiDAR's own IMU keeps doing de-skew and the initial leveling.
  With ``mola-lidar-odometry-cli`` and rosbag2 input, setting the topic in ``MOLA_ATTITUDE_IMU_TOPIC`` is enough
  (the label ``imu_attitude`` is assigned automatically).


.. _mola_lo_pipeline_deskew:

Scan de-skew options
^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_DESKEW_METHOD`` (Default: automatic): Selects the scan de-skew (motion compensation) method:
  ``MotionCompensationMethod::None``, ``Linear`` (constant twist), or ``IMU``. If not set, the GICP pipelines (the
  default one among them) and ``lidar3d-cells.yaml`` start with ``Linear`` and switch to ``IMU`` with the first reading
  that has both accelerometer and gyroscope (parameter ``deskew_with_imu_if_available``), so nothing has to be set with
  an IMU nor without one. The ICP and NDT pipelines use ``Linear``. Set it to ``MotionCompensationMethod::None`` if the
  clouds are already de-skewed but keep the time of each point: de-skewing them again would distort them.

  .. note::

     **IMPORTANT**: With the ICP and NDT pipelines, if you do not set this variable, IMU data will not be used for
     deskewing. To achieve the best accuracy with them when an IMU is available, set it to
     ``MotionCompensationMethod::IMU``.
     Always do so on hand-held and legged platforms: ``Linear`` assumes a constant velocity over the sweep, which
     their motion violates, and combined with inertial propagation (``MOLA_NAVSTATE_IMU_PROPAGATION``) it was seen
     to diverge on such motion after a stretch of poor registrations.

  With the IMU methods, the linear velocity is the state estimator's estimate right after the previous scan,
  carried to the current sweep by integrating the accelerometer; the gyroscope gives the rotation.
  This needs a velocity that follows accelerations: with the simple state estimator, keep
  ``MOLA_NAVSTATE_IMU_PROPAGATION`` enabled (the default) in custom parameter files.
  It also needs ``mola_state_estimation`` newer than 3.2.0: earlier versions return their filtered
  velocity at the stamp of the last pose, even with propagation enabled, so the IMU methods would carry
  a lagged velocity. With those, set ``MOLA_DESKEW_TWIST_WITH_IMU_METHODS=true``.
  If that velocity is not within the de-skew sample window (twice the time span of the sweep around the
  scan reference time), e.g. after a dropped scan or with a span shorter than half the scan period,
  the twist variables are used at the scan reference time instead, with a throttled warning.

- ``MOLA_DESKEW_TIME_SPAN_LAYER`` (Default: ``raw``): With the IMU methods, the layer whose per-point times size
  the de-skew sample window. By default, the whole sweep: in a narrow place the range filter may leave only a
  small sector of the scan, and a window sized after those points would miss the samples that the integration
  starts from, so the scan would be used without any de-skew. An empty value sizes it after the points left, as
  in earlier versions. Requires ``mp2p_icp`` newer than 3.4.0; ignored by earlier versions.
  An optional user prefilter (``MOLA_LO_OBS_PREFILTER_PIPELINE_FILE``) runs before and modifies the ``raw`` layer: if it
  leaves less than a quarter of the sweep, e.g. by masking a sector, the problem remains.

  Scans that an IMU method could not de-skew, for lack of samples in its window (also with gaps in the IMU data), are
  used as they are, and counted in the run totals reported at shutdown (``scans_without_deskew``). Built against
  ``mp2p_icp`` 3.4.0 or older there is no such total, even if there were such scans.

- ``MOLA_DESKEW_TWIST_WITH_IMU_METHODS`` (Default: ``false``): If ``true``, the IMU methods apply the twist
  variables at the scan reference time instead, as in earlier versions.

- ``MOLA_IGNORE_NO_POINT_STAMPS`` (Default: ``true``): If enabled (default), input point clouds without per-point timestamps
  will be processed without doing any de-skew. If set to ``false``, an exception is triggered in that event,
  which can be used as a fail-safe check against missing stamps, important in high-velocity scenarios.

- ``MOLA_SCAN_POINT_STAMPS_ADJUST_METHOD`` (Default: ``TimestampAdjustMethod::MiddleIsZero``): Method for adjusting
  per-point timestamps so that the scan mid-point is at time zero. Affects how twist is applied during deskewing.
  With several LiDARs, it applies to their merged clouds, so time zero (and the pose timestamp) is the middle of the
  combined sweep.

- ``MOLA_POINT_TIME_OUTLIERS`` (Default: ``true``): Before the per-point times are adjusted, points whose time
  is far outside the usual range of their sensor are removed (block ``point_time_outliers`` of ``inputs.yaml``, also
  in ``extras/lidar3d-kissicp-like.yaml``; a pipeline without that block keeps the filter on with its defaults). The
  usual range is the median of the minimum and of the maximum time of the last 50 scans of that sensor, widened by the
  largest of ``MOLA_POINT_TIME_OUTLIERS_MARGIN_RATIO`` (Default: ``0.5``) of its width, 10 ms, and the sensor period.
  In the first 10 scans after a start or reset, the usual range is that of the bulk of each scan instead, which keeps
  all the points of a normal scan if its sweep lasts up to 0.2 s, or if its points are evenly spread in time.
  It catches columns stamped seconds away from the rest after a jump of the LiDAR clock (e.g. an Ouster in
  ``TIME_FROM_SYNC_PULSE_IN`` mode with spurious pulses) or in place of lost packets, which would otherwise move the
  scan time, and with it the pose stamp, by that much. After those first 10 scans, normal scans are never modified.
  The cost is one pass over the time field per scan.
  Not covered: one of those first 10 scans with half or more of its distinct times wrong, and the raw observations
  stored in keyframes (simplemap, central map), which keep their original times for later processing.


.. _mola_lo_pipeline_general_options:

General options
^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_OPTIMIZE_TWIST`` (Default: ``true`` for most pipelines, hardcoded ``false`` in the GICP pipeline):
  Whether to optimize vehicle twist (linear and angular velocity vectors) within the ICP loop.
  Useful for high-dynamics scenarios. Requires incoming point clouds with per-point timestamps.
  In the GICP pipeline the early-deskew pass takes priority; use ``lidar3d-gicp-optimize-twist.yaml``
  to re-enable it.

- ``MOLA_MAPPING_ENABLED`` (Default: ``true``): Whether to update the local map. Can be temporarily disabled,
  or permanently disabled when using MOLA-LO for localization from a prebuilt map.

- ``MOLA_LOAD_MM`` (Default: none): Path to a metric map (``*.mm``) file with a prebuilt metric map to load at startup.
  Useful for multisession mapping or localization-only mode. Layers that the pipeline uses and the file lacks start empty.

- ``MOLA_SAVE_MM`` (Default: none): If set to a non-empty path, the final local metric map is saved to a ``*.mm`` file
  at the end of the session.

- ``MOLA_MINIMUM_ICP_QUALITY`` (Default: ``0.25``; ``0.50`` in ``lidar3d-gicp.yaml``): Minimum quality (from ``mp2p_icp`` quality evaluators), in the
  range [0, 1], to consider an ICP optimization valid. The first registrations of a new map may need more, see the next one.

- ``MOLA_MINIMUM_ICP_QUALITY_AT_START`` (Default: ``0.55`` in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`; ``0`` in the
  rest, i.e. the same as ``MOLA_MINIMUM_ICP_QUALITY``): The same, if larger, for the first registrations of a new map,
  until there is a motion model. If one does not reach it, the map starts again with the next scan.

- ``MOLA_START_ACTIVE`` (Default: ``true``): If set to ``false``, the odometry pipeline will ignore incoming observations
  until active is set to ``true`` (e.g. via the GUI).

- ``MOLA_PROFILER`` (Default: ``true``): Enable pipeline and ICP step-level timing profiler. Disable to reduce overhead
  in production deployments.

- ``MOLA_LO_DISABLE_VERSION_CHECK`` (Default: ``false``): If set to ``true``, skips the daily online check for a newer
  release.

- ``MOLA_LO_PUBLISH_REF_FRAME`` (Default: ``odom``): Reference frame name used when publishing pose updates.

- ``MOLA_LO_PUBLISH_VEHICLE_FRAME`` (Default: ``base_link``): Vehicle frame name used when publishing pose updates.

- ``MOLA_LO_PUBLISH_DESKEWED_SCANS`` (Default: ``false``): If enabled, deskewed scans are published as ROS 2 messages,
  mostly for visualization. May slow down the system.


Adaptive threshold
^^^^^^^^^^^^^^^^^^^^^^

The adaptive threshold controls the ICP matching window (sigma), following the approach of KISS-ICP.

- ``MOLA_SIGMA_INITIAL`` (Default: ``0.50`` [m]): Initial sigma value at startup. If it lies outside
  ``[MOLA_SIGMA_MIN_MOTION, MOLA_SIGMA_MAX_MOTION]``, it is clamped into that range with a warning.

- ``MOLA_SIGMA_MIN_MOTION`` (Default: ``0.50`` [m]; ``0.04`` in ``lidar2d``): Absolute minimum for sigma. Must not
  exceed ``MOLA_SIGMA_MAX_MOTION``.

- ``MOLA_SIGMA_MAX_MOTION`` (Default: ``2.00`` [m]): Upper cap for sigma.

- ``MOLA_SIGMA_MAX_STEP`` (Default: ``0.05`` [m]): Largest change of sigma per scan, before the low-pass filter.
  Must be ``>= 0``.

- ``MOLA_SIGMA_CONTROLLER_QUALITY_SETPOINT`` (Default: ``0.85``): ICP quality the controller drives towards, in
  ``[0,1]``.

- ``MOLA_SIGMA_CONTROLLER_GAIN`` (Default: ``2.0``): Proportional gain of the controller. Must be ``> 0``.

- ``MOLA_ADAPT_THRESHOLD_ALPHA`` (Default: ``0.90``): Alpha parameter of the IIR low-pass filter for the adaptive
  threshold proportional controller (refer to the paper), in ``[0,1)``.

- ``MOLA_ADAPT_THRESHOLD_RECOVER`` (Default: ``true``): If enabled, sigma is grown multiplicatively after a streak
  of bad ICP results, up to ``MOLA_SIGMA_MAX_MOTION``, allowing the matcher window to re-open and ICP to recover
  from sustained failure.

- ``MOLA_ADAPT_THRESHOLD_RECOVER_AFTER_N_BAD`` (Default: ``2``): Number of consecutive bad ICP results before
  recovery growth kicks in, when ``MOLA_ADAPT_THRESHOLD_RECOVER`` is enabled.

- ``MOLA_ADAPT_THRESHOLD_RECOVER_GROWTH_FACTOR`` (Default: ``2.0``): Multiplicative growth factor applied to sigma
  per bad frame during recovery.

Out-of-range values of these parameters stop the module at startup with an error that names the parameter.


Prediction plausibility and stall recovery
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_MOTION_MODEL_MAX_EXTRA_ACC`` (Default: ``50.0`` [m/s^2]): Between two scans, the IMU accelerations, rotated
  with the odometry attitude, without gravity and without the accelerometer bias of an IMU bias source, give the
  velocity change of the vehicle. If the speed of the state estimator prediction changes by more than that, plus this
  margin times the interval, the prediction is not used (ICP starts from the last pose) and the state estimator is
  reset. A reset also discards what a healthy estimator knows, so a small margin (e.g. ``10.0``) may do more harm
  than good where the geometry is poor. Not checked during the first second after a start or reset. Needs an IMU; ``0``
  disables it.

- ``MOLA_STALL_RECOVERY`` (Default: ``true``): If ICP fails and there is no usable prediction, the pose cannot move,
  and no later scan can register against the map either. After ``MOLA_STALL_RECOVERY_AFTER_N_SCANS`` (Default:
  ``5``) such consecutive scans, the local map restarts at the last registered pose and the state estimator is
  reset. The trajectory is kept. Never applied to a loaded map, or with local map updates disabled.

- ``MOLA_STALL_RECOVERY_AT_LAST_POSE`` (Default: ``true``): Restart the local map at the last output pose instead of
  the last registered one. That pose may come from predictions: this helps when registration was lost while the
  predictions stayed plausible, since they carry the motion made meanwhile; it hurts if the predictions ran away.


Local map update
^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_MIN_XYZ_BETWEEN_MAP_UPDATES`` (Default: heuristic formula, see YAML file): Minimum distance in meters between
  updates to the local map.

- ``MOLA_MIN_ROT_BETWEEN_MAP_UPDATES`` (In degrees. Default: heuristic formula, see YAML file): Minimum angle in degrees
  between updates to the local map.

  A pipeline file can also feed some layers between keyframes (e.g. a map of cell statistics, whose update is cheap):
  an ``insert_observation_between_keyframes`` filter list, in the format of ``insert_observation_into_local_map``,
  with its own distance policy in ``params.local_map_updates.between_keyframes`` (the same keys), measured against
  the keyframes and the scans inserted by that list. More lists take consecutive numbers
  (``insert_observation_between_keyframes_2`` with ``between_keyframes_2``, and so on), each with its own policy; a
  gap in the numbers is an error. A list never acts while its ``min_translation_between_keyframes`` is ``1e6`` or more,
  whatever the rotation, nor if it feeds a ``mola::KeyframePointCloudMap``, where each insertion is a keyframe.

- ``MOLA_LOCAL_MAP_MAX_SIZE`` (In meters; default: heuristic formula, see YAML file): Parts of the local metric map farther
  away than this distance, measured from the current robot pose, will be removed. This saves memory and avoids
  inconsistencies before loop-closure (which is handled outside of the LO module).

- ``MOLA_LO_LOCAL_MAP_REBUILD`` (Default: ``true``): If a central map that corrects the pushed keyframes is
  running (e.g. ``mola_mapper``, after loop closures), rebuild the local map after each correction from its keyframes
  within ``MOLA_LOCAL_MAP_MAX_SIZE``, with their corrected poses, including those of earlier visits to the same place.
  The rebuilt map is anchored at the newest pushed keyframe, so the vehicle pose does not jump.

- ``MOLA_LO_LOCAL_MAP_REBUILD_SPACING`` (In meters; default: ``1.0``): Minimum distance between the keyframes used to
  rebuild the local map (the newest ones are kept).

- ``MOLA_LOCAL_VOXELMAP_RESOLUTION`` (In meters; default: heuristic formula, see YAML file): Size of voxels for the local map.
  **Not used in the GICP pipeline**, which uses a keyframe-based map instead.

- ``MOLA_MIN_NEARBY_POSES_OCCUPIED`` (Default: ``1``): Minimum number of nearby local-map poses that must be occupied
  before a new keyframe is accepted into the map.

  .. note::

     **Non-repetitive / solid-state LiDARs (e.g. Livox AVIA)**: a single scan does not cover the full
     field of view uniformly. Set this to ``2`` or higher so that multiple frames are accumulated from
     each location before the robot moves on, producing denser local-map coverage.
     For spinning LiDARs (Velodyne, Ouster, ...) the default of ``1`` is correct.

- ``MOLA_SIMPLEMAP_MIN_NEARBY_POSES`` (Default: ``1``): Same criterion, applied to the simplemap keyframe
  insertion instead of the local map.
  Set to ``2+`` for non-repetitive LiDARs for the same reason as ``MOLA_MIN_NEARBY_POSES_OCCUPIED`` above.

- ``MOLA_PUBLISH_LOCAL_MAP_UPDATES_EVERY_N`` (Default: ``40`` in GICP, ``5`` in NDT): Publish local map visualization
  updates every N ICP iterations.


Observation filter pipeline
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_LO_OBS_PREFILTER_PIPELINE_FILE`` (Default: none): Path to an optional user-defined ``mp2p_icp`` pipeline YAML
  file applied to raw observations before any built-in filtering. Use this to inject custom filters (e.g. a ring-based
  ground filter or a sector masking filter) without modifying the main pipeline file.

- ``MOLA_RAY_CORRECTION_RANGE`` (Default: none) and ``MOLA_RAY_CORRECTION_ELEVATION`` (Default: ``0`` [deg]): a
  correction common to all the beams of the LiDAR, applied to the raw points before the de-skew. The first one is the
  offset of the range (measured minus true) against the range, as a list of ``range:offset`` pairs in meters (e.g.
  ``2.5:0.04, 5:0.02, 7:0``); in between it is interpolated, and outside of the list the first and last offsets are
  used. The second one is added to the measured elevation. Some sensors measure a few centimeters too much in the first
  meters, and others report the elevation of the beams with an offset of 0.1 to 0.2 deg. Either error is small in a scan,
  but it bends the map: its tilt grows with the distance walked, and so does the height error.

- ``MOLA_RAY_CORRECTION_LEARN`` (Default: ``off``): learn that correction while running, starting from the two values
  above. ``read_only`` computes and logs it, and applies nothing; ``on`` applies it. It is read from the ground alone: a
  spot seen by two scans from two distances differs in height by the error of the sensor, whatever the shape of the
  ground. It needs no IMU, map, nor flat ground, but it does need ground in view at several distances: without it, or if
  the reading is not clear, nothing changes. The ground only answers about ranges that are wrong under 7 m; an offset of
  the elevation needs gravity (see ``MOLA_RAY_CORRECTION_GRAVITY`` below). Only for a single LiDAR.

  The first value is taken after 10 to 20 m of path, if two halves of the readings agree. From then on it is reviewed all
  along: it follows the readings of the last 200 m, slowly, and it is dropped if the last 20 m say that it does more harm
  than none. The readings are always those of the raw points, so a wrong value does not confirm itself.

  A given start that no reading has ever confirmed fades to zero: it loses 5 % every 5 m, after the first 50 m. This is
  the case of a vehicle whose LiDAR never sees the ground from close, e.g. along a tunnel: a wrong table is down to a
  third after some 150 m. A value that readings did confirm, instead, is kept where nothing can be seen, since the error
  belongs to the sensor.

- ``MOLA_RAY_CORRECTION_GRAVITY`` (Default: ``false``): adjust the size of the learned correction so that the registered
  path does not bend against gravity. The ground gives the shape of the error of the first meters, but not always how
  much of it bends the map (tall grass or gravel look lower from close than from far). The bend is how much the
  registered path tilts per meter against gravity, which is read from the accelerometer in windows of 4 s, turned with
  the registered attitudes and without the acceleration of the registered path. It scales the table of ranges, between 0
  and 1.8 times, or decides an elevation where there is no table. It can also deny a value. It needs an IMU, with its
  pose in the vehicle known within one or two degrees; the state estimator is not used nor changed.

  An elevation is taken within the first 200 m of path or not at all. What was walked before keeps its bend, so on a loop
  half a bend is worse than one that is the same all along, which closes. For the same reason, one that turns out to have
  the wrong sign is dropped, and not turned around, and a table that the ground gives later on does not replace one. The
  reading is usually clear after 50 to 150 m. It needs a LiDAR with rings, which is told from its points, held within
  30 deg of vertical, upright or upside down.

  ``MOLA_RAY_CORRECTION_LOG`` (Default: none) names a text file with one row per decision. The run totals have the
  correction at 20, 50, 100 and 200 m, the first, the last, and the largest change. The last one can be given to later
  recordings of the same sensor as their start.

- ``MOLA_CLOUD_DECIMATION_VOXEL_SIZE_MAP`` (Default: ``0.15`` [m]) and ``MOLA_CLOUD_DECIMATION_VOXEL_SIZE_ICP``
  (Default: ``0.10`` [m]; GICP pipeline only): Voxel size of each of the two adaptive decimation stages, the cloud
  inserted into the local map and the cloud registered with ICP (taken from the former). The older single
  ``MOLA_CLOUD_DECIMATION_VOXEL_SIZE`` has no effect, and a warning is printed if it is set. See also ``MOLA_DECIMATED_POINTS_MAP`` and
  ``MOLA_DECIMATED_POINTS_ICP``.

- ``MOLA_DECIMATE_METHOD`` (Default: ``DecimateMethod::FirstPoint``; GICP pipeline only): Which point represents each
  voxel in both decimation stages (``FirstPoint``, ``RotatingIndex``, ``ClosestToAverage``, ``VoxelAverage``,
  ``RandomPoint``).

- ``MOLA_DECIMATE_METHOD_ICP`` (Default: the value of ``MOLA_DECIMATE_METHOD``; GICP pipeline only): The same, for the
  ICP stage alone. ``FirstPoint`` keeps the first point of each voxel in the sensor's order, a sample biased towards
  where the sweep enters the voxel.

- ``MOLA_DECIMATED_POINTS_MAP`` (Default: ``10000``; GICP pipeline only): Target point count for the cloud inserted
  into the local map after adaptive decimation.

- ``MOLA_DECIMATED_POINTS_ICP`` (Default: ``3000``; GICP pipeline only): Target point count for the cloud used in
  ICP matching after adaptive decimation.


ICP settings
^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_MAX_ICP_ITERATIONS`` (Default: ``16`` in the GICP pipelines): Maximum number of ICP iterations per scan.

- ``MOLA_MAX_ICP_ITERATIONS_NO_MOTION_MODEL`` (Default: ``50`` in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`; ``0`` in the
  rest, i.e. the same number): The same for the scans without a motion model, e.g. after a hole in the recording, whose
  first guess may be far away. Not used by a pipeline that defines ``icp_settings_without_vel``.

- ``MOLA_ONLY_FIRST_MATCHER_NO_MOTION_MODEL`` (Default: ``true`` in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`;
  ``false`` in the rest): Those same scans are registered with the first ICP matcher of the pipeline only, there the
  points. The cells need a first guess closer than their size: on a fast platform, a few wrong pairings with them would
  hold the scan where it starts. Not used by a pipeline that defines ``icp_settings_without_vel``.

- ``MOLA_GYRO_MAX_EXCESS_ROTATION_DEG`` (Default: ``5`` [deg], with ``MOLA_GYRO_ROTATION_PRIOR`` only; ``0``: off):
  A registration that turns, since the last one, this much more than the fastest reading of the gyroscope within 1 s
  allows is refused, whatever its quality. Over flat ground alone, the scan fits after any turn. Not checked if the last
  registration is more than 2 s old, if there are no recent readings, or once the clock of the gyroscope is found to be
  wrong.

- ``MOLA_LOCALMAP_LAYER_NAME`` (Default: ``localmap``; GICP and ICP pipelines): Name of the metric map layer used
  as the local map for ICP matching and map insertion.

- ``MOLA_LOCALMAP_CLASS`` (Default: ``mola::IncrementalPointCloud``; GICP pipeline only): C++ class used for
  both the local map and the per-scan observation layer. The alternative is ``mola::KeyframePointCloudMap``
  (survives a loop-closure re-map). See :ref:`gicp_localmap_class`.

- ``MOLA_LO_ROBUST_KERNEL`` (Default: ``RobustKernel::GemanMcClure``; GICP pipeline only): Robust kernel type
  used in the ICP Gauss-Newton solver.

- ``MOLA_LO_ROBUST_KERNEL_SCALE`` (Default: ``2.449489742783178``): Scale of the robust kernel: the residual
  size at which down-weighting sets in, in sigmas of the whitened residual (normalized covariance units for
  the GICP pipeline). Replaces ``MOLA_LO_ROBUST_KERNEL_PARAM``, which named the square of this quantity: its
  ``6.0`` and this ``sqrt(6.0)`` are the same kernel, so the shipped behavior is unchanged. Exporting the old
  variable name has no effect, and prints a warning. Only the GICP-family pipelines read this variable; the adaptive
  point-to-point, NDT and 2D ones set their kernel scale from their own ``ADAPTIVE_THRESHOLD_SIGMA``
  schedule, and ignore it.

- ``MOLA_LO_ROBUST_KERNEL_PRIOR_REF_BLEND`` (Default: ``0.0``): Blend factor in [0, 1] for the residual
  reference used by the robust kernel in the Gauss-Newton solver. ``0.0`` (default) keeps the classic
  behavior, where each factor is judged only by how much it diverges from the current linearization point.
  With values ``>0`` the kernel residual is blended toward the value predicted at the prior mean pose
  (e.g. the motion model / IMU prior), so correspondences inconsistent with the prior are down-weighted even
  when the current iterate is already corrupted. Has no effect when no prior is supplied to ICP.

- ``MOLA_ICP_COVARIANCE_METHOD`` (Default: ``Censi3D``; GICP pipeline only): Post-optimization SE(3) covariance
  estimation method. ``Censi3D`` is the sandwich estimator suited for cov-to-cov pipelines.

- ``MOLA_ICP_COV_DEFAULT_POINT_SIGMA`` (Default: ``0.01`` [m]; GICP pipeline only): Per-point sigma used in
  covariance estimation.

- ``MOLA_ICP_COV_MAX_PAIR_SIGMA`` (Default: ``1.4142`` [m]; GICP pipelines only): Upper bound of the sigma of each
  pairing in the ``Censi3D`` method, ``0`` for none. That method weighs all the pairings alike, so those with a
  negligible weight would otherwise add their huge variance to the covariance of the registration. Do not set it to
  ``0`` unless ``MOLA_LOCALMAP_NEW_SURFACE_PATH`` is ``0`` too. The default is the sigma of a regular pairing within its
  plane. In ``lidar3d-cells.yaml`` it is ``0``.

- ``MOLA_ICP_COV_FLOOR_XYZ`` (Default: ``0.001`` [m]; GICP pipeline only): Floor on the XYZ diagonal of the output
  covariance, to keep downstream filters numerically stable.

- ``MOLA_ICP_COV_FLOOR_ANGLES_DEG`` (Default: ``0.1`` [deg]; GICP pipeline only): Floor on the angular diagonal
  of the output covariance.


.. _mola_lo_incremental_map_params:

The following only apply when ``MOLA_LOCALMAP_CLASS=mola::IncrementalPointCloud``:

- ``MOLA_INCREMENTAL_MAP_MAX_SIZE`` (Default: unset, i.e.
  ``max(MOLA_INCREMENTAL_MAP_MIN_SIZE, 1.0*ESTIMATED_OBSERVATION_RADIUS)`` [m]): **Half side**
  of the axis-aligned cube of points kept around the robot; everything outside it is evicted on each map update.
  If set, its value replaces the whole rule, as before this default existed (``0`` or a negative value disables
  eviction). Unlike the keyframe map's
  ``MOLA_LOCAL_MAP_MAX_SIZE``, which is a radius over keyframe *centers*, here every
  point inside the cube is kept in a single tree and rendered, so memory and matching cost grow with this size.

- ``MOLA_INCREMENTAL_MAP_MIN_SIZE`` (Default: ``200.0`` [m]): Floor of the default cube half side above. A point
  is evicted at a map update once it is outside the cube, i.e. farther than the resolved half side
  (``max(MIN_SIZE, R)``) from the robot along some axis; a place left that far behind is no longer in the map when
  the platform comes back, and the return is pure odometry. With 100 m (the floor before this variable existed)
  such returns drifted on long walks over a large site; 200 m was neutral or better on most sequences of a 96-sequence corpus, with ~1.0-1.4x the map memory
  depending on the site. Unlike the rest of this list, it also applies whatever the point-map class: it is the
  floor of the cell layer's default window too (``MOLA_CELLS_MAP_EXTENT`` unset), in the dual-cells pipelines and
  in ``lidar3d-cells.yaml``.

- ``MOLA_INCREMENTAL_MAP_INDEX_TYPE`` (Default: empty, i.e. the class default, ``PointIndexType::VoxelHash``):
  The spatial index answering the map's nearest-neighbor queries, ``PointIndexType::VoxelHash`` or
  ``PointIndexType::KDTree``. Both return the same neighbors. The voxel index has O(1) insertion and removal and no
  rebuilds, hence no latency spikes, no background thread and deterministic runs. On KITTI-07 it took the mean time
  per scan from 75 to 56 ms and the worst local map update from 131 to 30 ms, against the k-d tree with background
  rebuilds, at the same accuracy. The ``ASYNC_REBUILD`` and ``ALPHA_*`` variables below only apply to ``KDTree``.

- ``MOLA_INCREMENTAL_MAP_INDEX_VOXEL_SIZE`` (Default: ``1.0`` [m]): Voxel side of the ``VoxelHash`` index. Results
  are exact for any value; it only trades the number of voxels a query visits against the points it scans in each.
  On KITTI, 1.0 m was faster than 0.5 m and 1.5 m.

- ``MOLA_INCREMENTAL_MAP_ASYNC_REBUILD`` (Default: ``true``, ``KDTree`` index only): Run the k-d tree balancing rebuilds on a background
  thread, so the mapping thread never pays for them. Measured on the Oxford Spires dataset, this takes local map
  insertion from mean 28 ms / max 371 ms down to mean 10 ms / max 38 ms, removing all latency spikes. Costs
  roughly twice the index memory plus one worker thread; set to ``false`` on core-constrained targets. Makes runs
  depend on thread scheduling, so ``mola-lidar-odometry-cli`` defaults it to ``false`` (an explicit setting still
  wins).

- ``MOLA_INCREMENTAL_MAP_RESERVE_POINTS`` (Default: ``20000000``): Room reserved for this many points. If the map
  outgrows it, all its buffers are copied in one insertion, a stop of more than 100 ms with 2 million points. The
  memory is only taken as it is used, so a large value costs address space only, some 120 bytes per point (2.4 GB with
  the default). Reduce it if the address space or the committed memory of the process is limited (e.g. ``ulimit -v``,
  or ``vm.overcommit_memory=2``). With ``ASYNC_REBUILD`` enabled this also prevents the mapping thread from ever having
  to wait for the background worker, which it must do before the point buffers can be reallocated.

- ``MOLA_INCREMENTAL_MAP_ALPHA_BALANCE`` (Default: ``0.75``, ``KDTree`` index only): A subtree is rebuilt when its larger child holds
  more than this fraction of its points. Lower values keep queries faster at the price of more frequent rebuilds.

- ``MOLA_INCREMENTAL_MAP_ALPHA_DELETED`` (Default: ``0.5``, ``KDTree`` index only): A subtree is rebuilt, physically dropping evicted
  points, once this fraction of it is dead. Lower values reclaim memory more aggressively.

- ``MOLA_INCREMENTAL_MAP_MIN_POINT_DISTANCE`` (Default: ``0.05`` [m]): Inserted points closer than this to a point
  already in the map are dropped; ``0`` keeps every point. Otherwise, wherever consecutive scans overlap the map
  grows much denser than the scan decimation, and matching, rebuild and memory costs grow with revisits rather than
  with the area covered. The default was accuracy-neutral on average over 36 sequences of 6 datasets, with ~20%
  less CPU and about half the memory; larger values save more but start to hurt accuracy on some sequences.

- ``MOLA_LOCALMAP_JOINT_PAIR_DIRECTION`` (Default: ``true``): The direction along which a pair of points holds the
  pose is the normal of the plane that best fits the neighbors of both points together, each side counting as much
  as its own flatness allows. With ``false`` it is that of the sum of the covariances of both points, as in GICP:
  halfway between their normals, even if one of them is much worse known. It applies to the local map and to the scan,
  which need the same ``MOLA_LOCALMAP_PLANE_REG_LAMBDA`` and ``MOLA_OBSLAYER_PLANE_REG_LAMBDA``; otherwise, it is as if
  it were ``false``.

- ``MOLA_LOCALMAP_PAIR_IN_PLANE_WEIGHT`` (Default: ``1e-4``): Factor for the information along the surface of the pairs
  that ``MOLA_LOCALMAP_JOINT_PAIR_DIRECTION`` acts on, those of two points with a plane; ``1`` keeps it as in GICP. Along
  the surface, a pair only says that nearest neighbors are close to each other, which holds the sensor where the
  prediction puts it. On open and flat ground, where most pairs say nothing about the horizontal motion, the sum of
  these small terms would exceed what the few other surfaces say.

- ``MOLA_LOCALMAP_NEW_SURFACE_PATH`` (Default: ``0.22`` [m]): Path that the sensor must travel, since a surface first
  appeared, for its points to count as any other in the registration; ``0`` disables it. What has just appeared was
  placed with the last poses, and it may be moving along with the sensor, like a person walking next to it, so it says
  little about the motion. Such pairs only count by their excess over the others, hence fully if there is nothing else.

  Versions of ``mola_metric_maps`` up to 3.8.0 ignore ``MOLA_LOCALMAP_JOINT_PAIR_DIRECTION`` and this one, and those up to
  3.9.0, ``MOLA_LOCALMAP_PAIR_IN_PLANE_WEIGHT``. A local map loaded from a file keeps its own options.


GICP local map parameters
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The following variables tune the local map of the GICP pipeline, whichever class
``MOLA_LOCALMAP_CLASS`` selects (``mola::IncrementalPointCloud`` by default, or ``mola::KeyframePointCloudMap``).
Those marked *KeyframePointCloudMap only* have no effect with the other class.
They have no effect on the ICP or NDT pipelines.

- ``MOLA_LOCALMAP_MAX_SEARCH_KEYFRAMES`` (Default: ``3``; *KeyframePointCloudMap only*): Maximum number of keyframes searched for correspondences
  per ICP step.

- ``MOLA_LOCALMAP_K_CORRESPONDENCES_FOR_COV`` (Default: ``20``): Number of nearest neighbors used to estimate
  per-point covariance in the local map.

- ``MOLA_LOCALMAP_USE_VIEW_DIRECTION_FILTER`` (Default: ``true``): Master switch of the view-direction filter,
  which rejects cov-to-cov pairs of points seen from opposite sides of a thin surface (e.g. the two faces of a
  wall). It uses the per-point ``view_x/y/z`` fields added by the observation generator. Applies to both local map
  classes; ``false`` disables it whatever ``MOLA_LOCALMAP_VIEW_DIRECTION_FILTER`` says.

- ``MOLA_LOCALMAP_VIEW_DIRECTION_FILTER`` (Default: empty, i.e. each class's own default): How pairs are judged,
  one of ``ViewDirectionFilter::None``, ``ViewDirectionFilter::MaxAngle`` (reject pairs whose view directions are
  more than ``MOLA_LOCALMAP_VIEW_DIRECTION_FILTER_ANGLE_DEG`` apart) or ``ViewDirectionFilter::SurfaceSide``
  (reject pairs seen from opposite sides of the matched point's surface, as given by its covariance normal). The
  class defaults are ``MaxAngle`` for ``mola::KeyframePointCloudMap`` and ``SurfaceSide`` for
  ``mola::IncrementalPointCloud``: that map keeps the whole area around the robot, where ``MaxAngle`` also rejects
  the same surface seen from very different azimuths (e.g. ground), and it measured consistently worse there on
  hand-held sequences. ``SurfaceSide`` only rejects a pair when the matched point's neighborhood is actually flat
  and both views are clearly (more than ~14.5 deg) off its plane. ``ViewDirectionFilter::SurfaceSideGravityAligned``
  (opt-in) is ``SurfaceSide`` except on near-horizontal surfaces (tilt under ~26 deg): when both views are steeper
  than the surface's tilt by ~1.7 deg, the side of each one is the sign of its vertical component, even within the
  ~14.5 deg where ``SurfaceSide`` does not judge. The top face of a floor slab seen at grazing incidence (e.g. from
  the top of a staircase) is then not paired with its underside, mapped from below. Views closer to a sloped surface
  than that fall back to ``SurfaceSide``. It needs a map frame whose +z axis points up, as with an IMU; in a tilted
  map frame it could reject the same face seen at grazing incidence. It also needs a ``mola_metric_maps`` version
  that has this mode: older ones reject the value, and cannot load maps saved with it.

- ``MOLA_LOCALMAP_VIEW_DIRECTION_FILTER_ANGLE_DEG`` (Default: ``120`` [deg]): Maximum angle between the view
  directions of a pair, for ``ViewDirectionFilter::MaxAngle`` only.

- ``MOLA_LOCALMAP_DIVERSE_KEYFRAMES`` (Default: ``1``; *KeyframePointCloudMap only*): Number of diverse keyframes to force into the candidate set
  regardless of proximity. Must be less than ``MOLA_LOCALMAP_MAX_SEARCH_KEYFRAMES``.

- ``MOLA_LOCALMAP_VIZ_MAX_POINTS_PER_KF`` (Default: ``10000``; *KeyframePointCloudMap only*): Maximum points rendered per keyframe in the GUI.

- ``MOLA_LOCALMAP_VIZ_MAX_POINTS_OVERALL`` (Default: ``500000``): Maximum total points rendered for the local map
  in the GUI (e.g. to avoid FoxGlove WebSocket overflow).


.. _mola_lo_pipeline_simplemap:

Simple-map generation
^^^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_GENERATE_SIMPLEMAP`` (Default: ``false``): If enabled, a simple-map will be saved at the end of the mapping
  session. This can then be used as input to any of the ``mp2p_icp`` applications.

- ``MOLA_LOAD_SM`` (Default: none): If set, loads an existing simple-map file at startup and continues appending
  keyframes to it.

- ``MOLA_SIMPLEMAP_OUTPUT`` (Default: ``final_map.simplemap``): Output file name for simple-maps.

- ``MOLA_SIMPLEMAP_MIN_XYZ`` (in meters), ``MOLA_SIMPLEMAP_MIN_ROT`` (in degrees): Minimum distance between
  simple-map keyframes. Useful to control the density of generated simple-maps. Defaults are heuristic formulas.

- ``MOLA_SIMPLEMAP_MIN_NEARBY_POSES`` (Default: ``1``): Minimum number of nearby poses occupied before a new
  keyframe is accepted into the simple-map.

- ``MOLA_SIMPLEMAP_GENERATE_LAZY_LOAD`` (Default: ``false``): If enabled, generated simple-map files will be much
  smaller since all heavy observations will be stored in external files, making those maps faster to process later.
  The external files go to ``<map>_Images/`` next to ``MOLA_SIMPLEMAP_OUTPUT``. With ``mola-lidar-odometry-cli``,
  this is ignored if ``--output-simplemap`` is used: set ``MOLA_GENERATE_SIMPLEMAP=true`` and
  ``MOLA_SIMPLEMAP_OUTPUT`` instead.

- ``MOLA_SIMPLEMAP_ALSO_NON_KEYFRAMES`` (Default: ``false``): If enabled, all LiDAR observations will generate a
  KeyFrame in the simple-map, but without raw sensory data if the keyframe does not fulfill the minimum distance
  criteria. Useful to generate, in post-processing, the full vehicle trajectory without missing any timestep.

- ``MOLA_SAVE_DESKEWED_SCANS`` (Default: ``false``): If enabled, deskewed (motion-compensated) scans are stored
  into simple-map keyframes instead of raw scans. Useful when post-processing requires already-compensated clouds.

- ``MOLA_SIMPLEMAP_ATTACH_LABEL`` (Default: empty, disabled): Sensor label (regex) of observations of another sensor,
  e.g. camera images, to store in simple-map keyframes, the one closest in time to each keyframe, as for GNSS and
  IMU. ``MOLA_SIMPLEMAP_ATTACH_MAX_AGE`` (Default: ``0.5`` s) is the maximum time offset, and
  ``MOLA_SIMPLEMAP_ATTACH_ONCE`` (Default: ``true``) never stores the same observation in two keyframes, and
  ``MOLA_SIMPLEMAP_ATTACH_QUEUE_SIZE`` (Default: ``10``) is how many recent observations are kept to choose from (raise
  it for high-rate cameras). A regex matching several cameras (e.g. ``camera.*``) stores one image of each in every
  keyframe. Other sensors can be listed in the ``simplemap.attach_observations`` section of the pipeline. Only observations
  received by the time a keyframe is created are candidates: ``mola-sm-attach-from-rosbag2`` (or ``-rosbag1``)
  adds them offline from a bag instead, choosing the closest keyframe of each one. Image inputs: with
  ``mola-lidar-odometry-cli``, ``MOLA_CAMERA_TOPIC_0``, ``_1``, ``_2`` (labels ``image_0``, ``image_1``,
  ``image_2``: use ``image_.*``); with ``mola-lo-gui-rosbag2`` and ``mola-lo-gui-rosbag1``, ``MOLA_CAMERA_TOPIC``,
  ``_1``, ``_2`` (labels ``camera``, ``camera_1``, ``camera_2``: use ``camera.*``; note the different names of the
  first camera in the CLI and the GUIs); with the ROS 2 node, ``camera_topic_name:=/a,/b`` (which also sets
  ``MOLA_SIMPLEMAP_ATTACH_LABEL`` to their labels).

- ``MOLA_SIMPLEMAP_IMAGE_FORMAT`` (Default: ``jpg``): Keyframe images are written as ``jpg`` or ``png`` files to
  ``<map>_Images/`` next to ``MOLA_SIMPLEMAP_OUTPUT`` (``MOLA_SIMPLEMAP_JPEG_QUALITY``, default ``95``), or kept
  ``inline`` in the ``.simplemap``. They are also inline with ``mola-lidar-odometry-cli --output-simplemap``. Images
  are written as keyframes are created; those already stored as files, or not 8-bit, are kept as they are. A map saved
  elsewhere with the ``map_save`` service still refers to the files in ``<map>_Images/`` of ``MOLA_SIMPLEMAP_OUTPUT``.


Trajectory files generation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_SAVE_TRAJECTORY`` (Default: ``false``): If enabled, a TUM file will be saved at the end with the full
  vehicle trajectory.

- ``MOLA_TUM_TRAJECTORY_OUTPUT`` (Default: ``estimated_trajectory.tum``): Output file name for the TUM trajectory.


Observation validity filter
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_ENABLE_OBS_VALIDITY_FILTER`` (Default: ``false``): Enables a pre-filter that discards incoming scans that
  appear incomplete, e.g. due to faulty network connections or missing UDP packets.

- ``MOLA_OBS_VALIDITY_MIN_POINTS`` (Default: ``1000``): Minimum number of points a scan must contain to be accepted
  when ``MOLA_ENABLE_OBS_VALIDITY_FILTER`` is enabled.


.. _mola_lo_pipeline_initial_localization:

Initial localization
^^^^^^^^^^^^^^^^^^^^^^

- ``MOLA_LO_INITIAL_LOCALIZATION_METHOD`` (Default: ``InitLocalization::Auto``): Strategy used to determine the
  initial pose at startup. Options:

  - ``InitLocalization::Auto``: ``PitchAndRollFromIMU`` if there is an IMU, and ``FixedPose`` if not, if a map was
    loaded, or if the fixed pose below has a pitch or a roll. The scans are kept until the first IMU reading arrives,
    for up to ``MOLA_LO_INITIAL_WAIT_FOR_IMU`` seconds (Default: ``1.0``): without an IMU, they are then all processed,
    and with an IMU that starts later than that, the first pose is not leveled.

  - ``InitLocalization::FixedPose``: Use a fixed pose defined by ``MOLA_INITIAL_*`` below.
  - ``InitLocalization::PitchAndRollFromIMU``: Collect IMU samples to determine initial orientation.
  - ``InitLocalization::FromStateEstimator``: Wait for an external state estimator to converge.

- ``MOLA_INITIAL_X``, ``MOLA_INITIAL_Y``, ``MOLA_INITIAL_Z`` (Default: ``0.0`` [m]): Initial position when using
  ``InitLocalization::FixedPose``.

- ``MOLA_INITIAL_YAW``, ``MOLA_INITIAL_PITCH``, ``MOLA_INITIAL_ROLL`` (Default: ``0.0`` [deg]): Initial orientation
  when using ``InitLocalization::FixedPose``.

- ``MOLA_LO_INITIAL_IMU_WINDOW`` (Default: ``1.0`` [s]): Seconds of accelerometer data averaged for the initial
  pitch and roll when using ``InitLocalization::PitchAndRollFromIMU``. ``MOLA_LO_INITIAL_IMU_MIN_SAMPLES``
  (Default: ``20``) is the minimum number of samples in that window.

- ``MOLA_LO_INITIAL_IMU_NO_DATA_TIMEOUT`` (Default: ``0`` [s]): If no IMU data at all arrives in this time after the
  first scan, start at the fixed pose instead of waiting for it. ``0``: wait indefinitely. The ROS 2 launch file sets
  it to ``5.0``, unless already set, when it selects this method by itself for ``gnss_mode:=live_georef``.

- ``MOLA_LO_INITIAL_IMU_USE_ORIENTATION`` (Default: ``true``): Whether to use the IMU orientation quaternion (if
  provided by the driver) directly, instead of computing orientation from accelerometer readings.

- ``MOLA_LO_INIT_SE_MAX_POS_SIGMA`` (Default: ``0.5`` [m]): Maximum position uncertainty accepted from the state
  estimator for ``InitLocalization::FromStateEstimator`` to be considered converged.

- ``MOLA_LO_INIT_SE_MAX_ORI_SIGMA`` (Default: ``3.0`` [deg]): Maximum orientation uncertainty accepted from the
  state estimator for ``InitLocalization::FromStateEstimator``.

- ``MOLA_LO_INIT_SE_TIMEOUT`` (Default: ``60.0`` [s]): Timeout for ``InitLocalization::FromStateEstimator``.
  Each time it expires, an error reports what is missing (geo-referencing, or the state estimator convergence),
  and the wait continues, so a map can still be loaded at runtime (e.g. via the ``map_load`` service).

- ``MOLA_LO_INIT_GLOBAL_SEARCH`` (Default: ``false``): For ``InitLocalization::FromStateEstimator``, if the state
  estimator pose may be too uncertain for ICP to converge from it (e.g. plain GNSS, or no heading at all), search
  for the pose in the map around it (with ``mola_relocalization``), and only accept an unambiguous match. Yaw is
  searched too if uncertain. While searching, the state estimator pose is accepted up to
  ``MOLA_LO_INIT_GLOBAL_SEARCH_MAX_POS_SIGMA`` (Default: ``5.0`` [m]) of position uncertainty, and its
  orientation uncertainty is not checked. A search may take seconds and the scans arriving meanwhile are
  dropped: the found pose is carried to the end of the search with the motion of
  ``MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY``, or taken as is (the vehicle assumed still) without one.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY`` (Default: empty): Sensor label of a relative odometry source
  (``CObservationOdometry`` or ``CObservationRobotPose``, e.g. wheel odometry) whose planar motion during a
  global search is added to the found pose. Never a GNSS-aided pose, nor the state estimator: until localized,
  its pose follows the GNSS noise, which would be taken as motion. Empty or ``none``: the vehicle is assumed
  still. The ROS 2 launch file sets it to its external odometry (``odom_topic_name`` or
  ``forward_ros_tf_odom_to_mola``), if any, unless already set.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_Z_FROM_MAP_RADIUS`` (Default: ``5.0`` [m]): The z of the searched poses is the one
  that puts the ground of the scan on the ground of the map below the prior (the lowest points within this
  horizontal radius), instead of the prior z (e.g. a GNSS altitude, often meters off). ``0``: use the prior z.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_MIN_XY`` / ``MOLA_LO_INIT_GLOBAL_SEARCH_MAX_XY`` (Default: ``0.0`` / ``20.0`` [m]):
  Limits of the half-width of the searched region (3 sigmas otherwise). The minimum covers biases the state
  estimator doesn't model, e.g. GNSS multipath.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_MIN_YAW`` (Default: ``0.0`` [deg]): Minimum half-width of the searched yaw range
  (3 sigmas otherwise). For a heading source with a bias that the estimator takes as independent readings (e.g. a
  magnetometer-based IMU attitude), whose fused sigma shrinks while the vehicle stands still.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_RES_XY``, ``MOLA_LO_INIT_GLOBAL_SEARCH_RES_YAW`` (Default: ``1.0`` [m],
  ``30.0`` [deg]): Spacing of the initial guesses of the search.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_MAX_GUESSES`` (Default: ``5000``): A search with more initial guesses than this
  (one ICP each) is not run, but retried later: a search cannot be interrupted by new scans. Each retry uses the
  latest state estimator pose only if it gives a search no larger than the previous one (the estimator
  uncertainty may grow a lot between measurements), or if it is out of the previous search region.

- ``MOLA_LO_INIT_GLOBAL_SEARCH_MIN_QUALITY``, ``MOLA_LO_INIT_GLOBAL_SEARCH_MIN_MARGIN`` (Default: ``0.5``, ``0.1``):
  Minimum ICP quality of a match, and by how much the best match must beat any other distinct pose. Otherwise
  (e.g. identical crop rows), the search is retried later and no pose is reported.

- ``MOLA_LO_SEARCH_AFTER_GAP`` (Default: ``false``): With any initial localization method, search in the local map
  (with ``mola_relocalization``) for the pose of the first scan after a gap in the scans, if the state estimator has
  no usable prediction for it, e.g. all the sensors stopped, or the LiDAR did for longer than the estimator can
  predict with the IMU. Without it, that scan is registered from the last pose, and the path is usually lost if the
  platform moved some meters, or turned some tens of degrees, during the gap. The found pose is only the start of the
  regular registration. If the scan does not fit well anywhere, the start is that of the same motion as before the gap.
  It does not always succeed: it is less reliable the longer the gap and the faster the platform (e.g. a car), and in
  repetitive scenes (stairwells, corridors, tunnels, parking lots) the found place may be a wrong one that looks the same. It has no
  effect while there are no gaps. A search takes from a fraction of a second to a few seconds: the scans that arrive
  meanwhile wait, or are dropped, as with any other slow scan.

- ``MOLA_LO_SEARCH_AFTER_GAP_MIN_TIME`` (Default: ``0.3`` [s]): Shorter gaps are not searched.

- ``MOLA_LO_SEARCH_AFTER_GAP_SPEED_CHANGE``, ``MOLA_LO_SEARCH_AFTER_GAP_MAX_YAW_RATE`` (Default: ``1.0`` [m/s],
  ``60.0`` [deg/s]): What the platform may do during the gap, for the size of the searched region: it covers from
  standing still to 1.5 times the motion before the gap, plus this change of speed. If the gyroscope went on during
  the gap, and its rotation is in use (``MOLA_GYRO_ROTATION_PRIOR``), the yaw is taken from it, instead.

- ``MOLA_LO_SEARCH_AFTER_GAP_MAX_XY`` (Default: ``50.0`` [m]): If the half-width of that region is larger than this
  (a long gap), there is no search.


.. _mola_lo_pipeline_visualization:

Visualization
^^^^^^^^^^^^^^^^^^^

.. note::

   These settings only have effect if launched via :ref:`MOLA-LO GUI applications <mola_lo_apps>`.

- ``MOLA_VEHICLE_MODEL_FILE`` (Default: none): Path to a 3D model file loadable via Assimp (e.g. Collada ``*.dae``)
  with a representation of the vehicle/robot to show in the GUI.

- ``MOLA_VEHICLE_MODEL_X``, ``MOLA_VEHICLE_MODEL_Y``, ``MOLA_VEHICLE_MODEL_Z``, ``MOLA_VEHICLE_MODEL_YAW``,
  ``MOLA_VEHICLE_MODEL_PITCH``, ``MOLA_VEHICLE_MODEL_ROLL`` (Default: ``0``): Transformation applied to the 3D asset
  defined in ``MOLA_VEHICLE_MODEL_FILE``. Translations are in meters, rotations in degrees.

.. dropdown:: Additional GUI visualization variables
   :icon: eye

   - ``MOLA_GUI_SHOW_CURRENT_OBS`` (Default: ``false``): Show live deskewed LiDAR points for the current frame.
   - ``MOLA_GUI_SHOW_DESKEWED_DECAY`` (Default: ``true``): Show deskewed LiDAR points from recent frames, fading over time.
   - ``MOLA_GUI_LAST_CLOUDS_POINT_SIZE`` (Default: ``1.0``): Point size for the recent deskewed cloud visualization.
   - ``MOLA_GUI_LAST_CLOUDS_COLORMAP`` (Default: ``cmJET``): Colormap for recent deskewed clouds (``mrpt::img::TColormap`` name).
   - ``MOLA_GUI_LAST_CLOUDS_COLOR_FIELD`` (Default: ``intensity``): Point field used for colormap (e.g. ``x``, ``y``, ``z``, ``ring``, ``intensity``).
   - ``MOLA_GUI_CLOUDS_DECAY_SECS`` (Default: ``10.0`` [s]): Fade-out duration for the deskewed cloud decay visualization.
   - ``MOLA_GUI_CURRENT_CLOUD_POINT_SIZE`` (Default: ``2.0``): Point size for the current-frame cloud.
   - ``MOLA_GUI_CURRENT_CLOUD_COLORMAP`` (Default: ``cmHOT``): Colormap for the current-frame cloud.
   - ``MOLA_GUI_CURRENT_CLOUD_COLOR_FIELD`` (Default: ``intensity``): Point field used to colorize the current-frame cloud.
   - ``MOLA_GUI_SHOW_ESTIMATED_GRAVITY_VECTOR`` (Default: ``false``): Overlay the estimated gravity direction vector in the 3D view.
   - ``MOLA_GUI_BACKGROUND_GRAY_LEVEL`` (Default: ``0.3``): Background brightness for the 3D view (0=black, 1=white).
   - ``MOLA_GUI_SHOW_LOCAL_MAP`` (Default: ``true``): Whether to render the local map in the GUI.
   - ``MOLA_GUI_LOCAL_MAP_HIDDEN_LAYERS`` (Default: the cells in the :ref:`dual map pipeline <mola_3d_dual_pipeline>`, none in
     the rest): Layers of the local map not to be drawn, separated by commas. Each one that is drawn is copied while the map
     waits, some tenths of a second with a million cells.
   - ``MOLA_GUI_LOCAL_MAP_VIEW`` (Default: ``false``): Render the local map in a 3D view of its own (a
     separate, dockable window with its own camera; ImGui GUI only), in the odometry's own frame, instead of
     in the main view, where a mapper (e.g. ``mola_mapper``) draws its global map. The view also shows the
     vehicle and the last scan (white), and, after each local map rebuild from the mapper's loop closures,
     the local map as it was before it (magenta), to see what the rebuild changed.
   - ``MOLA_GUI_LOCAL_MAP_VIEW_BEFORE_REBUILD`` (Default: ``true``): In that view, show the local map before
     the last rebuild. Also a checkbox in the "View" panel.
   - ``MOLA_GUI_SHOW_GROUND_GRID`` (Default: ``true``): Whether to show the ground reference grid in the GUI.
   - ``MOLA_GUI_LOCAL_MAP_COLOR_BY_COORDINATE`` (Default: ``intensity``): Point field used to
     colorize the local map in the GUI (e.g. ``x``, ``y``, ``z``, ``ring``, ``intensity``).
   - All the ``*_COLOR_FIELD`` variables and ``MOLA_GUI_LOCAL_MAP_COLOR_BY_COORDINATE`` also accept ``rgb``,
     to show the per-point ``color_r/g/b`` fields of RGB LiDARs (e.g. Ouster Rev8 "-RGB" models) instead of a colormap.
   - ``MOLA_GUI_COLOR_OUTLIERS_PERCENTILE`` (Default: ``0.05``): Fraction of points at each end of the colored
     field left out of the colormap range, in the local map and the observation clouds. Heavy-tailed fields
     (``intensity``, ``reflectivity``: a few retroreflector returns) otherwise squeeze almost all points into one
     color; ``0.10`` suits Ouster ``reflectivity``. ``0``: the full range.
   - ``MOLA_GUI_LOCAL_MAP_COLOR_MIN`` / ``MOLA_GUI_LOCAL_MAP_COLOR_MAX`` (Default: empty): Fixed colormap limits for the
     local map (e.g. a ``z`` range in meters), instead of the automatic one.
   - Local maps that render themselves (e.g. ``mola::KeyframePointCloudMap``) ignore the local map colormap options
     above and use their own render options.


Motion model
^^^^^^^^^^^^^^^^^^^^^^
A constant velocity motion model is used by default, provided by the ``mola_state_estimation_simple`` module.

- ``MOLA_MAX_TIME_TO_USE_VELOCITY_MODEL`` (Default: ``0.75`` [s]): Maximum time between LiDAR frames to use the
  velocity model. Larger delays will cause the latest vehicle pose to be used as the initial guess instead.
- ``MOLA_NAVSTATE_SIGMA_RANDOM_WALK_LINACC`` (Default: ``1.0`` [m/s^2]): Linear acceleration standard deviation.
- ``MOLA_NAVSTATE_SIGMA_RANDOM_WALK_ANGACC`` (Default: ``10.0`` [rad/s^2]): Angular acceleration standard deviation.
- ``MOLA_NAVSTATE_IMU_PROPAGATION`` (Default: ``true``): If IMU accelerometer readings are available, predict with
  the IMU between scans and estimate the velocity inertially. This prediction is the ICP initial guess and gives the
  twist variables (e.g. for ``Linear`` de-skew) and the velocity for IMU de-skew. Without accelerometer readings, the
  constant velocity model above is used. It needs a map frame with +Z up (e.g. initialized from the IMU pitch and
  roll): set it to ``false`` otherwise.
- ``MOLA_NAVSTATE_IMU_PROPAGATION_SIGMA_POSITION`` (Default: ``0`` [m], that of ``MOLA_NAVSTATE_SIGMA_POSITION``) and
  ``MOLA_NAVSTATE_IMU_PROPAGATION_SIGMA_BIAS`` (Default: ``0.1`` [m/s^2/sqrt(s)]): Noise of the motion between two scans
  and of the accelerometer bias in that prediction. On open and flat ground, where a scan says little about the
  horizontal motion, ``0.01`` and ``0.02`` keep the velocity from drifting. Use them only with the GICP pipelines: they
  make the prior of the registration much heavier, and the ICP and NDT ones may diverge. The smoother
  (``use_state_estimator:=True`` in the ROS 2 launch file) does not need them. Releases of
  ``mola_state_estimation_simple`` up to 3.7.0 silently ignore the first one.


.. _pipeline_icp_log_files:

ICP log files
^^^^^^^^^^^^^^^^^^^^^^

- ``MP2P_ICP_GENERATE_DEBUG_FILES`` (Default: ``false``): If enabled, ``mp2p_icp::ICP`` log files will be saved
  into a subdirectory ``icp-logs`` under the current directory. Those logs can be analyzed
  with the GUI tool: :ref:`icp-log-viewer <app_icp-log-viewer>`.

- ``MOLA_WRITE_DEBUG_ICP_LOG_IF_QUALITY_UNDER`` (Default: none): If set to a value in [0, 1], ``.icplog`` debug files
  are saved whenever ICP quality drops below that threshold, independently of ``MP2P_ICP_GENERATE_DEBUG_FILES``.
  Useful for targeted debugging of bad frames without enabling full logging.

- ``MOLA_DEBUG_DUMP_ICP_LOG_FROM_TIMESTAMP`` / ``MOLA_DEBUG_DUMP_ICP_LOG_TO_TIMESTAMP`` (Default: ``0``, disabled):
  A valid, non-empty window (both set, with ``TO >= FROM``) saves ``.icplog`` files for all ICP runs whose timestamp
  falls within the ``[FROM, TO]`` range (in seconds, as Unix epoch or dataset time), independently of
  ``MP2P_ICP_GENERATE_DEBUG_FILES``. Useful to capture a specific time window without enabling full logging. Each
  ``.icplog`` embeds the full local-map snapshot for that call (tens of MB), so keep the range narrow.

.. note::

   Enabling ICP log files is the most powerful tool to **debug mapping or localization** issues or to understand what
   is going on under the hood. However, **it introduces a significant cost** in both CPU running time and disk space.


If ``MP2P_ICP_GENERATE_DEBUG_FILES`` is not enabled, the rest of parameters that follow have no effect:

- ``MP2P_ICP_LOG_FILES_DECIMATION`` (Default: ``10``): How many ICP runs to drop before saving one to disk.
- ``MP2P_ICP_LOG_FILES_SAVE_DETAILS`` (Default: ``false``): If enabled, results and pairings of **intermediate**
  optimization steps are also stored in the ICP logs. Great to learn how ICP actually works, but increases log file sizes.
- ``MP2P_ICP_LOG_FILES_SAVE_DETAILS_DECIMATION`` (Default: ``3``): If ``MP2P_ICP_LOG_FILES_SAVE_DETAILS`` is enabled,
  how many ICP internal iterations to drop for each saved one.


Trace debug files
^^^^^^^^^^^^^^^^^^^^^^
"Trace" files are optional CSV files with low-level debugging information, sampled once per time step.

- ``MOLA_SAVE_DEBUG_TRACES`` (Default: ``false``): Whether to generate and save this debug information to a file.
- ``MOLA_DEBUG_TRACES_FILE`` (Default: ``mola-lo-traces.csv``): The name of the file to store trace information, if enabled.