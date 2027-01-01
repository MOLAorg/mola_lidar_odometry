.. This file is included from mola_lo_apps.rst (section: ROS 2 node).

.. note::

   It is recommended to start with the tutorial on how to :ref:`build a map <building-maps>`.

This launch file (`view sources <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/ros2-launchs/ros2-lidar-odometry.launch.py>`__)
runs **MOLA-LO** live on point clouds received from a ROS 2 topic, **demonstrating a few features**:

.. tip::

   See the :ref:`MOLA in ROS 2 cookbook <mola_ros2_cookbook>` for a
   configuration-by-configuration walkthrough (Simple vs Smoother,
   namespaced, GNSS modes, etc.) with live-editable commands.

* Launching and visualizing LO in both, ``mola_viz`` and ``RViz2`` (or use FoxGlove if preferred).
* How MOLA ``mola_lidar_odometry`` publishes the local map,
  the estimated trajectory, and `/tf` for the estimated odometry.

.. image:: https://mrpt.github.io/imgs/mola-lo-ros2-launch-demo-live-forest.png

.. tab-set::

   .. tab-item:: Basic LO usage

      .. code-block:: bash

         # Minimal LO use case (requires correct LiDAR sensor /tf), without
         # wheel odometry, so map -> base_link is published (no "odom" frame):
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
            lidar_topic_name:=ouster/points \
            publish_localization_following_rep105:=False

         # LO usage without sensor /tf:
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
            lidar_topic_name:=ouster/points \
            ignore_lidar_pose_from_tf:=True \
            publish_localization_following_rep105:=False

   .. tab-item:: LIO usage (Ouster with /tf)
      :selected:

      This is how to use LiDAR-Inertial Odometry (LIO) by using LiDAR clouds plus an IMU:

      .. code-block:: bash

         # Example LIO usage for Ouster LiDAR + integrated IMU:
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
           lidar_topic_name:=/ouster/points \
           imu_topic_name:=/ouster/imu \
           mola_tf_base_link:=os_sensor \
           publish_localization_following_rep105:=False

   .. tab-item:: LIO usage (No /tf)

      This is how to use LiDAR-Inertial Odometry (LIO) by using LiDAR clouds plus an IMU,
      when no /tf is available for the sensor poses so you must manually specify them:

      .. code-block:: bash

         # Example LIO usage for LiDAR + IMU for Oxford Spires Dataset:
         IMU_POSE_YAW=90 \
         LIDAR_POSE_YAW=180 \
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
           lidar_topic_name:=/hesai/pandar \
           imu_topic_name:=/alphasense_driver_ros/imu \
           ignore_lidar_pose_from_tf:=True \
           ignore_imu_pose_from_tf:=True \
           publish_localization_following_rep105:=False


   .. tab-item:: Rosbag playback

      To replay a recorded bag with simulated time (required when playing ``.mcap`` or ``.db3`` bags):

      .. code-block:: bash

         # Terminal 1: launch MOLA-LO with sim time enabled:
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
            lidar_topic_name:=/ouster/points \
            use_sim_time:=true

         # Terminal 2: play the bag and publish the /clock topic:
         ros2 bag play /path/to/your/bag --clock

      .. note::

         Both ``use_sim_time:=true`` **and** ``--clock`` are required together.
         ``--clock`` makes the bag publish on ``/clock``; ``use_sim_time:=true``
         makes all nodes subscribe to it instead of the wall clock.

   .. tab-item:: Robot with NS

      If your robot uses a ROS 2 namespace ``ROBOT_NS`` for all its sensor and tf topics, use:

      .. code-block:: bash

         # Minimal use case:
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
            lidar_topic_name:=ouster/points \
            use_namespace:=True \
            namespace:=ROBOT_NS

   .. tab-item:: 2D LiDAR

      To use with a 2D LiDAR, define the argument `lidar_topic_type:=LaserScan`, e.g.:

      .. code-block:: bash

         # Minimal use case:
         ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
            lidar_topic_name:=/scan \
            lidar_topic_type:=LaserScan \
            mola_lo_pipeline:=../pipelines/lidar2d.yaml \
            ignore_lidar_pose_from_tf:=False \
            publish_localization_following_rep105:=True

|

.. dropdown:: How to invoke for a rosbag (``.mcap``, ``.db3``)
    :icon: list-unordered

    You can also directly run MOLA-LO on a dataset instead of live ROS messages, which is normally more efficient.
    See MOLA-LO GUI apps for all the details.

    To play a bag through the ROS 2 launch file with correct simulated time, use the
    ``use_sim_time:=true`` argument together with ``ros2 bag play --clock``.
    See the **Rosbag playback** tab above for the full example.
    Note however that MOLA-LO GUI apps can directly read rosbags
    without the need to replay them.

    .. code-block:: bash

       # Example: run MOLA-LIO on a Ouster dataset.
       MOLA_DESKEW_METHOD=MotionCompensationMethod::IMU  \
       MOLA_IMU_TOPIC=/ouster/imu \
       MOLA_LIDAR_TOPIC=/ouster/points \
       MOLA_TF_BASE_LINK=os_sensor \
       mola-lo-gui-rosbag2  /path/to/your/dataset.mcap

|


.. _mola_lo_ros_launch_arguments:

.. dropdown:: All launch arguments
    :open:
    :icon: list-unordered

    This listing is kept in sync with
    `ros2-lidar-odometry.launch.py <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/ros2-launchs/ros2-lidar-odometry.launch.py>`_.
    You can always regenerate it locally with:

    .. code-block:: bash

       ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py --show-args

    Arguments (pass as ``<name>:=<value>``):

    * ``attitude_imu_topic_name`` (default ``""``, disabled):
      Optional second ``sensor_msgs/Imu`` topic with absolute attitude (e.g. an AHRS).
      Its readings are only stored into simplemap keyframes, for later
      geo-referencing, instead of those of ``imu_topic_name``.

    * ``camera_topic_name`` (default ``""``, disabled):
      Optional ``sensor_msgs/Image`` topics, comma-separated, up to three (labels ``camera``,
      ``camera_1``, ``camera_2``). Their images are only stored into simplemap keyframes, one
      of each camera per keyframe, the closest in time (``MOLA_SIMPLEMAP_ATTACH_LABEL``, set to
      their labels by the launch file unless already set), e.g. for visual place recognition.
      Needs ``generate_simplemap:=True`` and a ``BridgeROS2`` with image support. Raw images only
      (not ``CompressedImage``), and the camera frames must be in ``/tf`` (or use the fixed poses
      below). Use low-rate topics: every image is decoded.

    * ``enforce_planar_motion`` (default ``False``):
      Whether to enforce z, pitch, and roll to be zero.

    * ``estimate_geo_reference`` (default ``""``) *[Smoother only]*:
      Whether to estimate the best geo-referencing for ``{enu} -> {map}`` from incoming
      GNSS readings. If empty (default), the pipeline YAML fallback is used (``false``)
      and ``gnss_mode:=live_georef`` may flip it to ``true`` automatically.

    * ``forward_ros_tf_odom_to_mola`` (default ``False``):
      Whether to import an existing ``/tf`` ``odom → base_link`` odometry (2D
      ``CObservationOdometry``). Mutually exclusive with ``odom_topic_name``.

    * ``generate_simplemap`` (default ``False``):
      Whether to create a ``.simplemap``.

    * ``gnss_mode`` (default ``none``):
      High-level GNSS usage: ``none | log_only | live_georef | relocalize``.
      ``live_georef`` and ``relocalize`` require ``use_state_estimator:=True``.
      ``live_georef`` also levels the first pose with the IMU
      (``initial_localization_method:=InitLocalization::PitchAndRollFromIMU``), which takes 1 to 3
      seconds of IMU data, unless ``initial_localization_method``, ``initial_pose`` or an initial map
      are given. If no IMU data arrives in 5 seconds (``MOLA_LO_INITIAL_IMU_NO_DATA_TIMEOUT``), it
      starts at the default pose, without leveling.

    * ``gnss_topic_name`` (default ``gps``):
      Topic name to listen for ``NavSatFix`` input from a GNSS (e.g. ``/gps``).

    * ``gpsfix_topic_name`` (default ``gpsfix``):
      Topic name to listen for ``gps_msgs/GPSFix`` input from a GNSS (e.g. ``/gpsfix``).

    * ``ignore_imu_pose_from_tf`` (default ``false``):
      If ``true``, the IMU pose is assumed to be at the origin (``base_link``). Leave
      ``false`` if you want to read the actual sensor pose from ``/tf``.

    * ``ignore_lidar_pose_from_tf`` (default ``false``):
      If ``true``, the LiDAR pose is assumed to be at the origin (``base_link``).
      Leave ``false`` if you want to read the actual sensor pose from ``/tf``.

    * ``imu_topic_name`` (default ``""``):
      Topic name to listen for ``Imu`` input (e.g. ``/imu``). Giving it also selects the smoother (see
      ``use_state_estimator``). If empty, ``imu`` is listened to.

    * ``imu_qos_reliability`` (default ``best_effort``):
      QoS reliability of the IMU subscription. Options: ``best_effort`` or
      ``reliable``. Defaults to ``best_effort`` per REP-2003. Set to ``reliable``
      to match a reliable high-rate publisher (e.g. Ouster's 640 Hz IMU)
      and avoid silent drops. The publisher must also be ``reliable`` for
      end-to-end reliable delivery.

    * ``imu_qos_depth`` (default ``50``):
      QoS history depth of the IMU subscription. The default of 50 absorbs
      moderate executor stalls; raise (e.g. 200-1000) for high-rate IMUs
      consumed together with a heavy SLAM pipeline.

    * ``lidar_qos_reliability`` (default ``best_effort``):
      QoS reliability of the LiDAR subscription. Options: ``best_effort`` or
      ``reliable``. See ``imu_qos_reliability`` for guidance.

    * ``lidar_qos_depth`` (default ``50``):
      QoS history depth of the LiDAR subscription.

    * ``initial_localization_method`` (default ``""``):
      Initial-localization method. Options: ``InitLocalization::FixedPose`` (start at
      identity or given pose), ``InitLocalization::FromStateEstimator`` (wait for
      smoother convergence, e.g. from GNSS), ``InitLocalization::PitchAndRollFromIMU``
      (use IMU to estimate pitch/roll at startup, assumes sensor stationary),
      ``InitLocalization::Auto`` (the latter if there is an IMU). If empty
      (default), the pipeline YAML fallback is used (``Auto``) and
      ``gnss_mode:=relocalize`` may switch it to ``FromStateEstimator``.

    * ``initial_pose`` (default ``""``):
      Known initial pose for ``InitLocalization::FixedPose``, as
      ``"[x, y, z, yaw_deg, pitch_deg, roll_deg]"`` in the frame of the loaded map. If empty
      (default), the pipeline YAML fallback is used (the origin, or ``MOLA_INITIAL_X``, ``_Y``,
      ``_Z``, ``_YAW``, ``_PITCH``, ``_ROLL``).

    * ``lidar_scan_validity_minimum_point_count`` (default ``100``):
      Minimum number of points required in an incoming LiDAR scan for it to be processed;
      scans below this threshold are discarded.

    * ``lidar_topic_name`` (**required**):
      Topic name to listen for LiDAR input, e.g. ``/ouster/points`` for ``PointCloud2``
      or ``/scan`` for ``LaserScan``. See ``lidar_topic_type``.

    * ``lidar_topic_type`` (default ``PointCloud2``):
      The type of LiDAR topic to subscribe to. Options: ``PointCloud2`` or ``LaserScan``.

    * ``localization_publish_tf_source`` (default ``""``):
      Which localization source (``method``) is published to ``/tf``. If empty (default),
      ``state_estimation`` with ``use_state_estimator:=True``, else (``auto`` included) ``lidar_odometry``.
      With the smoother publishing ``map → odom`` itself (``MOLA_PUBLISH_MAP_TO_ODOM_TF=true``),
      set it to ``state_estimation/map_odom``.

    * ``min_time_between_scans`` (default ``1e-3``):
      Skip LiDAR scans closer in time than this [seconds] to the last processed one, to save
      CPU. To process 1 out of N scans of an F Hz LiDAR, use (N - 0.5) / F, e.g. ``0.15``
      (1 of 2) or ``0.25`` (1 of 3) for a 10 Hz sensor. Sets ``MOLA_MIN_TIME_BETWEEN_SCANS``.
      Use it with an IMU (e.g. ``mola_deskew_method:=MotionCompensationMethod::IMU``): without
      one, only on smooth vehicles and at most 1 of 2 (see ``MOLA_MIN_TIME_BETWEEN_SCANS`` in the
      pipeline documentation for the measurements).
      With ``publish_localization_following_rep105:=True``, ``map -> odom`` is still
      re-broadcast at a fixed rate; in direct ``map -> base_link`` mode without the smoother,
      ``/tf`` is only updated once per processed scan.

    * ``adaptive_decimation`` (default ``False``):
      Skip LiDAR scans while the platform moves little, and process every scan when it turns,
      moves fast, or registration gets marginal. Needs an IMU and the gyroscope rotation prior
      (on in the default pipeline; ignored without it). Sets ``MOLA_ADAPTIVE_DECIMATION``; see that variable in the pipeline
      documentation for its budgets.

    * ``gyro_rotation_prior`` (default empty):
      ICP rotation prior from the gyroscope (``True``/``False``). Empty keeps
      ``MOLA_GYRO_ROTATION_PRIOR`` from the environment, else what the pipeline sets: on in the
      default one, where it checks by itself that both sensors share a clock. See that variable in the
      pipeline documentation for when to enable it.

    * ``mola_bridge_odometry_frame`` (default ``odom``):
      BridgeROS2's odom ``/tf`` frame name (the REP-105 "odom" child or the parent of
      an externally-published odometry TF).

    * ``mola_deskew_method`` (default ``""``):
      Motion-compensation (deskew) method for LiDAR scans. Options:
      ``MotionCompensationMethod::None``, ``MotionCompensationMethod::Linear``
      (constant-velocity), ``MotionCompensationMethod::IMU`` (requires an IMU topic).
      If empty, see ``use_imu_for_lio``.

    * ``mola_footprint_to_base_link_tf`` (default ``[0, 0, 0, 0, 0, 0]``):
      Custom transformation between ``base_footprint`` and ``base_link``, as
      ``[x, y, z, yaw_deg, pitch_deg, roll_deg]``.

    * ``mola_initial_map_mm_file`` (default ``""``):
      Optional path to a metric map ``.mm`` file to load as the initial map.

    * ``mola_initial_map_sm_file`` (default ``""``):
      Optional path to a keyframes ``.simplemap`` file to load.

    * ``mola_lo_pipeline`` (default ``../pipelines/lidar3d-default.yaml``):
      The LO pipeline configuration YAML file. A relative path is relative to the
      installed ``share/mola_lidar_odometry/mola-cli-launchs/`` directory, so the
      provided pipelines can be given as ``../pipelines/<name>.yaml``.

    * ``mola_lo_reference_frame`` (default ``map``):
      Parent ``/tf`` frame of the localization update emitted by MOLA-LO (the
      ``reference_frame`` of its ``LocalizationUpdate``; see ROS 2 API docs on
      published ``/tf``).

    * ``mola_state_estimator_reference_frame`` (default ``map``):
      Parent ``/tf`` frame of the pose updates emitted by the MOLA State Estimator,
      and BridgeROS2's ``reference_frame`` parameter.

    * ``mola_tf_base_link`` (default ``base_link``):
      The ``/tf`` frame name for the robot base link.

    * ``namespace`` (default ``""``):
      Top-level ROS 2 namespace to push the MOLA stack into (together with
      ``use_namespace:=True``).

    * ``odom_sensor_label`` (default ``odom_wheels``):
      ``sensorLabel`` attached to observations from ``odom_topic_name``. Use distinct
      labels per source when fusing multiple external odometries.

    * ``odom_topic_name`` (default ``""``):
      If non-empty, BridgeROS2 subscribes directly to this ``nav_msgs/Odometry`` topic
      and forwards each message as a 3D ``CObservationRobotPose`` (6×6 covariance),
      preferred for smoother fusion. Mutually exclusive with ``forward_ros_tf_odom_to_mola``.
      With ``MOLA_ODOM_AS_ROBOT_POSE_OBS=false``, it is forwarded as a planar
      ``CObservationOdometry`` instead, which the smoother fuses with its wheel odometry
      motion model (``odom_motion_model_a1..a4``) rather than with the
      ``relative_pose_increment_sigma_*`` shared by every pose source (e.g. LiDAR odometry
      published in its own frame), so wheels and LiDAR odometry can be weighted apart.
      This odometry (or that of ``forward_ros_tf_odom_to_mola``) is also taken as the vehicle
      motion during an initial global search, unless ``MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY``
      is already set: it must be relative (e.g. wheels), never GNSS-aided (set that variable
      to ``none`` to opt out). Without any, the vehicle is assumed still during the search.

    * ``publish_local_map`` (default ``True``):
      Whether to publish the local map as a point cloud on ``/lidar_odometry/localmap_points``.
      Copying a large map out costs CPU and bandwidth; disable it if nothing consumes it.
      As for all map topics (REP-2003), it is published as reliable and transient-local, and
      only when the map changes: subscribe with the same QoS. A best-effort subscriber gets
      no retransmission of lost fragments, so it may silently miss large clouds.

    * ``publish_localization_following_rep105`` (default ``True``):
      Whether the bridge publishes localization TFs as ``map → odom`` (REP-105, true)
      or directly ``map → base_link`` (false). REP-105 needs an ``odom → base_link`` from
      another source (e.g. wheel odometry): set it to ``false`` if there is none. Recent bridge
      versions fall back to ``map → base_link`` when no ``odom`` frame appears within a few
      seconds. It works with both state estimators.

    * ``start_active`` (default ``True``):
      Whether MOLA-LO starts active (processing incoming sensor data) or idle.

    * ``min_nearby_poses_occupied`` (default ``1``):
      Minimum number of stored scans from a pose region before that region is considered
      "occupied" in the **local map** distance checker and no new keyframe is inserted
      there. The default of ``1`` reproduces the classic behavior. Increase to ``2`` or
      more for non-repetitive-scan lidars (e.g. Livox) so that multiple scans are
      accumulated from each location before moving on.
      Maps to the env var ``MOLA_MIN_NEARBY_POSES_OCCUPIED`` and the pipeline YAML key
      ``local_map_updates.min_nearby_poses_occupied``.

    * ``simplemap_min_nearby_poses`` (default ``1``):
      Same as ``min_nearby_poses_occupied`` but for the **simplemap** keyframe insertion.
      Maps to the env var ``MOLA_SIMPLEMAP_MIN_NEARBY_POSES`` and the pipeline YAML key
      ``simplemap.min_nearby_poses_occupied``.

    * ``start_mapping_enabled`` (default ``True``):
      Whether MOLA-LO starts with map update enabled, or in localization-only mode.

    * ``state_estimator_config_yaml`` (default ``""``):
      Path to estimator YAML. If empty, it is auto-resolved based on ``use_state_estimator``.

    * ``use_diagnostic_aggregator`` (default ``False``):
      Launch a standalone ``diagnostic_aggregator`` with the bundled MOLA-LO
      config (publishes ``/diagnostics_agg`` for ``rqt_robot_monitor``).
      Enable only for isolated bring-up/demos; leave disabled when a central
      aggregator is launched elsewhere in the robot stack. See
      :ref:`mola_lo_diagnostics`.

    * ``use_imu_for_lio`` (default ``auto``):
      Whether the odometry uses the IMU: for the de-skew of the scans, to level the first pose, and
      with the smoother (see ``use_state_estimator``). ``auto``: as soon as it gives readings.
      ``True``: the same, and the de-skew requires it (``MotionCompensationMethod::IMU``).
      ``False``: LiDAR-only odometry, as by default in releases up to 3.9.0.

    * ``use_mola_gui`` (default ``True``):
      Whether to open the MolaViz GUI for live mapping visualization and control.

    * ``use_namespace`` (default ``false``):
      Whether to apply ``namespace`` to the MOLA stack (remaps ``/tf`` and ``/tf_static``).

    * ``use_namespaced_tf`` (default ``true``):
      With ``use_namespace:=True``, whether ``/tf`` and ``/tf_static`` are also namespaced.
      Set it to ``false`` for namespaced sensor topics with global ``/tf`` and ``/tf_static``.

    * ``use_rviz`` (default ``True``):
      Whether to launch RViz2 with the default ``lidar-odometry.rviz`` configuration.

    * ``use_sim_time`` (default ``false``):
      If ``true``, all nodes use the ``/clock`` topic as their time source instead
      of the system wall clock. Enable this when replaying a rosbag with
      ``ros2 bag play --clock``.

    * ``use_state_estimator`` (default ``auto``):
      If ``True``, uses ``StateEstimationSmoother`` (requires the optional
      ``mola_state_estimation_smoother`` package); if ``False``, the simple estimator. ``auto``: the
      smoother if ``imu_topic_name`` is given (or ``use_imu_for_lio:=True``) and its package is installed,
      unless there is a map to localize in, mapping is disabled, there is another odometry source, the
      LiDAR is 2D, or ``enforce_planar_motion:=True`` (the first pose is not leveled then either).
      Chosen by ``auto``, the smoother only predicts the motion for the LiDAR odometry, which still is
      the source of ``/tf`` and of ``/lidar_odometry/pose``; ``/state_estimation/pose`` is published too.
      With ``True``, ``/tf`` and the pose topic come from the smoother.
      Do not use the smoother without IMU readings, e.g. if the topic gives none, or if the pose of the
      IMU is not on ``/tf``: its predictions are then less accurate than those of the simple estimator,
      and the odometry may fail in turns.
      With the smoother and the LiDAR as the only source of the pose, the smoother takes the LiDAR poses by
      their increments (``MOLA_LO_STATE_ESTIMATOR_FRAME``); the frames of ``/tf`` do not change.

    **Smoother-only arguments** (applied only with the smoother):

    * ``navstate_imu_gravity_alignment_sigma`` (default empty):
      Sigma [deg] of the IMU accelerometer gravity factor (``0`` disables it).
      Empty means ``0`` in localization-only mode (``start_mapping_enabled:=False``),
      since the loaded map is already gravity-aligned, and the smoother default
      when mapping. A ``MOLA_IMU_GRAVITY_ALIGNMENT_SIGMA`` environment variable is
      respected.

    * ``navstate_kinematic_model`` (default empty, ``KinematicModel::ConstantVelocity`` in the smoother):
      Kinematic model for internal motion-model factors. Options:
      ``KinematicModel::ConstantVelocity``, ``KinematicModel::Tricycle``.

    * ``navstate_sigma_random_walk_angacc`` (default empty, ``10.0`` in the smoother):
      Random-walk angular acceleration uncertainty [rad/s²].

    * ``navstate_sigma_random_walk_linacc`` (default empty, ``0.5`` in the smoother):
      Random-walk linear acceleration uncertainty [m/s²].

    * ``navstate_sliding_window_sec`` (default empty, ``6.0`` in the smoother):
      Time window [seconds] to keep past observations in the filter.

.. _mola_lo_ros_mola-cli-env-vars:

.. dropdown:: Configure sensor inputs for ROS 2 node and rosbag2 input
    :icon: list-unordered

    The following environment variables can be set to change the behavior of how ``BridgeROS2``
    handles input ROS 2 messages on sensor inputs.
    Please, refer to the actual mola-cli launch files where these variables are defined:

    - `mola-cli-launchs/lidar_odometry_from_rosbag2.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/mola-cli-launchs/lidar_odometry_from_rosbag2.yaml>`_
    - `mola-cli-launchs/lidar_odometry_ros2.yaml <https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/mola-cli-launchs/lidar_odometry_ros2.yaml>`_

    Environment variables:

    - ``MOLA_TF_BASE_LINK`` (Default: ``"base_link"``): The robot reference frame id in ``/tf``. Used to get sensor poses with respect to the vehicle.

    - ``MOLA_TF_FOOTPRINT_LINK`` (Default: ``base_footprint``): If not empty, the node will broadcast a static /tf from base_footprint to base_link with the TF base_footprint_to_base_link_tf at start up.

    - ``MOLA_TF_FOOTPRINT_TO_BASE_LINK`` (Default: ``'[0, 0, 0, 0, 0, 0]'``): [x, y, z, yaw_deg, pitch_deg, roll_deg].

    - ``MOLA_LIDAR_TOPIC`` (Default: ``'/ouster/points'``): The ``sensor_msgs/PointCloud2`` topic with raw LiDAR data (mandatory).

    - ``MOLA_USE_FIXED_LIDAR_POSE`` (Default: ``false``): If false, sensor pose will be retrieved from ``/tf``. You can also set it to true and then the sensor pose will be given by these env. variables:

        - ``LIDAR_POSE_X``, ``LIDAR_POSE_Y``, ``LIDAR_POSE_Z`` (in meters).
        - ``LIDAR_POSE_YAW``, ``LIDAR_POSE_PITCH``, ``LIDAR_POSE_ROLL`` (in degrees).

    - ``MOLA_LIDAR_TIME_OFFSET`` (Default: ``0.0``): A constant correction, in seconds, added to
      the LiDAR stamps, e.g. for a driver that stamps each cloud at the end of its sweep.
      ROS 1 bags only (rosbag1 launch and ``mola-lidar-odometry-cli`` with a ``.bag``); not
      available for ROS 2 bags or live input.

    - ``MOLA_GNSS_TOPIC`` (Default: ``'/gps'``): The ``sensor_msgs/NavSatFix`` topic with GNSS data (optional).
    
    - ``MOLA_USE_FIXED_GNSS_POSE`` (Default: ``false``): If false, sensor pose will be retrieved from ``/tf``. You can also set it to true and then the sensor pose will be given by these env. variables:

        - ``GNSS_POSE_X``, ``GNSS_POSE_Y``, ``GNSS_POSE_Z`` (in meters).
        - ``GNSS_POSE_YAW``, ``GNSS_POSE_PITCH``, ``GNSS_POSE_ROLL`` (in degrees).

    - ``MOLA_IMU_TOPIC`` (Default: ``'/imu'``): The ``sensor_msgs/Imu`` topic with IMU data (optional).
    
    - ``MOLA_USE_FIXED_IMU_POSE`` (Default: ``false``): If false, sensor pose will be retrieved from ``/tf``. You can also set it to true and then the sensor pose will be given by these env. variables:

        - ``IMU_POSE_X``, ``IMU_POSE_Y``, ``IMU_POSE_Z`` (in meters).
        - ``IMU_POSE_YAW``, ``IMU_POSE_PITCH``, ``IMU_POSE_ROLL`` (in degrees).

    - ``MOLA_ATTITUDE_IMU_TOPIC`` (Default: empty, disabled): A second ``sensor_msgs/Imu`` topic with absolute
      attitude (e.g. an AHRS), stored into simple-map keyframes for geo-referencing instead of ``MOLA_IMU_TOPIC``.
      Setting the topic is enough with ``mola-lo-gui-rosbag2``, ``mola-lo-cli-rosbag2`` and the ROS 2 launch file
      (``attitude_imu_topic_name:=``). Running ``lidar_odometry_from_rosbag2.yaml`` directly with ``mola-cli`` also
      needs ``MOLA_ATTITUDE_IMU_NAME=imu_attitude`` (see :ref:`pipeline sensor inputs <mola_lo_pipeline_sensor_inputs>`).

    - ``MOLA_CAMERA_TOPIC``, ``MOLA_CAMERA_TOPIC_1``, ``MOLA_CAMERA_TOPIC_2`` (Default: empty, disabled): Up to
      three ``sensor_msgs/Image`` topics (labels ``MOLA_CAMERA_SENSOR_NAME``, ``_1``, ``_2``, defaults ``camera``,
      ``camera_1``, ``camera_2``), whose images are stored into simple-map keyframes if
      ``MOLA_SIMPLEMAP_ATTACH_LABEL`` matches their labels (the ROS 2 launch file sets all of them with
      ``camera_topic_name:=``). ``MOLA_CAMERA_QOS_DEPTH`` (Default: ``5``) and ``MOLA_CAMERA_QOS_RELIABILITY``
      (Default: ``best_effort``), live only.

    - ``MOLA_USE_FIXED_CAMERA_POSE`` (Default: ``false``): If false, the camera pose will be retrieved from ``/tf``.
      Else, from ``CAMERA_POSE_X``, ``CAMERA_POSE_Y``, ``CAMERA_POSE_Z`` (in meters) and ``CAMERA_POSE_YAW``,
      ``CAMERA_POSE_PITCH``, ``CAMERA_POSE_ROLL`` (in degrees). The same for the other two cameras with
      ``MOLA_USE_FIXED_CAMERA_1_POSE`` / ``CAMERA_1_POSE_*`` and ``MOLA_USE_FIXED_CAMERA_2_POSE`` /
      ``CAMERA_2_POSE_*`` (ROS 2 node and rosbag1 inputs).


.. dropdown:: More LO parameters
    :icon: list-unordered

    The default :ref:`pipeline <mola_lo_pipelines>` has plenty of additional parameters and options that you can
    explore: :ref:`those of its dual map <mola_3d_dual_pipeline>`, and those that it shares with
    :ref:`lidar3d-gicp.yaml <mola_3d_gicp_pipeline>`.

    See also the docs for the :ref:`ROS 2 API <mola_ros2api>` and :ref:`this tutorial <tutorial-mola-lo-map-and-localize>` on how to save and load a map using ROS 2 MOLA-LO nodes.

.. _mola_lo_ros_fastdds_large_clouds:

.. dropdown:: Large point clouds and Fast DDS: late ``/tf``
    :icon: alert

    With the default Fast DDS settings (the default ROS 2 middleware, e.g. in Jazzy), nodes that
    subscribe to large point clouds may receive small messages such as ``/tf`` late. Messages
    larger than the default shared memory segments (512 KB) go through fragmented UDP, and in a
    simulation publishing ~1 MB clouds at 10 Hz this delayed ``/tf`` by up to ~1 s in the nodes
    subscribed to them.

    Symptoms: transform lookups at the scan stamp fail ("extrapolation into the future",
    "no transform at the scan's stamp"), ``map -> odom`` seems to lag the LiDAR by about a
    second, or obstacles end up misplaced, or a local map goes stale. This can affect any node
    that needs timely ``/tf`` and also receives the clouds, including MOLA when sensor poses are
    read from ``/tf`` (``MOLA_USE_FIXED_LIDAR_POSE=false``).

    Fix: use shared memory segments large enough for the clouds, with a Fast DDS profile:

    .. code-block:: xml

        <?xml version="1.0" encoding="UTF-8"?>
        <profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
          <transport_descriptors>
            <transport_descriptor>
              <transport_id>shm_large</transport_id>
              <type>SHM</type>
              <segment_size>16777216</segment_size>
            </transport_descriptor>
            <transport_descriptor>
              <transport_id>udp_buffers</transport_id>
              <type>UDPv4</type>
              <sendBufferSize>4194304</sendBufferSize>
              <receiveBufferSize>4194304</receiveBufferSize>
            </transport_descriptor>
          </transport_descriptors>
          <participant profile_name="large_msgs_participant" is_default_profile="true">
            <rtps>
              <userTransports>
                <transport_id>shm_large</transport_id>
                <transport_id>udp_buffers</transport_id>
              </userTransports>
              <useBuiltinTransports>false</useBuiltinTransports>
            </rtps>
          </participant>
        </profiles>

    Enable it for **all** nodes, before launching them:

    .. code-block:: bash

        export FASTRTPS_DEFAULT_PROFILES_FILE=/path/to/fastdds_large_msgs.xml

    In that simulation, the ``/tf`` delay dropped to below 0.3 s. Each DDS participant (one per
    process in ROS 2, by default) reserves one segment in ``/dev/shm``: in Docker, whose
    default ``/dev/shm`` is 64 MB, raise it
    (``shm_size: "1gb"`` in compose, or ``docker run --shm-size=1g``), or Fast DDS falls back to
    UDP. The UDP buffer sizes above are capped by the kernel limits
    (``net.core.rmem_max``, ``net.core.wmem_max``). Another ROS 2 middleware (e.g. Cyclone DDS)
    may also avoid the issue, but was not tested here.
