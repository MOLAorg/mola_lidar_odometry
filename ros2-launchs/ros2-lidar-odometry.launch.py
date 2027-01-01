# ROS 2 launch file

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import (DeclareLaunchArgument, SetEnvironmentVariable,
                            GroupAction, SetLaunchConfiguration, Shutdown, OpaqueFunction)
from ament_index_python import (PackageNotFoundError, get_package_prefix,
                                get_package_share_directory)
import os
import re


def level_start_from_imu(context):
    """
    Take pitch and roll of the first pose from the IMU, unless the user chose how
    to start: `initial_localization_method`, a known `initial_pose` (or the environment
    variables of any of both), or an initial map to localize in. Without any IMU data it
    starts as by default, after a few seconds.
    """
    method, timeout = 'MOLA_LO_INITIAL_LOCALIZATION_METHOD', 'MOLA_LO_INITIAL_IMU_NO_DATA_TIMEOUT'
    env_vars = (method, 'MOLA_INITIAL_PITCH', 'MOLA_INITIAL_ROLL')
    chosen_by_user = any(v in os.environ for v in env_vars) or any(
        LaunchConfiguration(arg).perform(context).strip().strip('"')
        for arg in ('initial_localization_method', 'initial_pose',
                    'mola_initial_map_mm_file', 'mola_initial_map_sm_file'))
    if chosen_by_user:
        return []

    actions = [SetEnvironmentVariable(name=method, value='InitLocalization::PitchAndRollFromIMU')]
    if timeout not in os.environ:
        actions.append(SetEnvironmentVariable(name=timeout, value='5.0'))
    return actions


def resolve_gnss_mode(context, *args, **kwargs):
    """
    Translate the user-facing `gnss_mode` into the low-level env vars that
    control georef estimation and initial localization.

    Values:
      - none         : do not use GNSS for estimation or relocalization (default).
      - log_only     : subscribe to GNSS and include readings in the simplemap,
                       but do not affect state estimation (useful for offline
                       post-processing georeferencing).
      - live_georef  : estimate the enu->map transform online. Requires smoother.
                       The first pose is leveled with the IMU, since a tilted
                       map cannot be aligned with GNSS (see level_start_from_imu()).
      - relocalize   : use GNSS to auto-initialize localization in a loaded
                       geo-referenced map. Requires smoother + initial map.

    Explicit `estimate_geo_reference` / `initial_localization_method` args
    still win when set by the user: we only apply the gnss_mode-implied
    override when that arg was left empty by the user.
    """
    mode = LaunchConfiguration('gnss_mode').perform(context).strip().lower()
    use_smoother = LaunchConfiguration(
        'use_state_estimator').perform(context).lower() == 'true'

    if mode in ('', 'none'):
        return []

    actions = []

    if mode == 'log_only':
        actions.append(SetEnvironmentVariable(
            name='MOLA_GENERATE_SIMPLEMAP', value='True'))
    elif mode == 'live_georef':
        if not use_smoother:
            raise RuntimeError(
                "\n\n[ERROR] gnss_mode:=live_georef requires use_state_estimator:=True "
                "(the smoother).\n"
            )
        user_geo_ref = LaunchConfiguration(
            'estimate_geo_reference').perform(context).strip()
        if not user_geo_ref:
            actions.append(SetEnvironmentVariable(
                name='MOLA_ESTIMATE_GEO_REF', value='True'))
        actions.extend(level_start_from_imu(context))
    elif mode == 'relocalize':
        if not use_smoother:
            raise RuntimeError(
                "\n\n[ERROR] gnss_mode:=relocalize requires use_state_estimator:=True "
                "(the smoother).\n"
            )
        user_loc_method = LaunchConfiguration(
            'initial_localization_method').perform(context).strip()
        if not user_loc_method:
            actions.append(SetEnvironmentVariable(
                name='MOLA_LO_INITIAL_LOCALIZATION_METHOD',
                value='InitLocalization::FromStateEstimator'))
    else:
        raise RuntimeError(
            f"\n\n[ERROR] Unknown gnss_mode '{mode}'. "
            "Valid values: none, log_only, live_georef, relocalize.\n"
        )

    return actions


def resolve_use_imu_for_lio(context, *args, **kwargs):
    """
    The de-skew method, from `use_imu_for_lio` and `mola_deskew_method`, and, for a LiDAR-only
    odometry, a start without waiting for the IMU. Nothing is set where neither argument says
    anything: the pipeline then uses the IMU if there is one.
    """
    use_imu = LaunchConfiguration('use_imu_for_lio').perform(context).strip().lower()
    method = LaunchConfiguration('mola_deskew_method').perform(context).strip()
    planar = LaunchConfiguration('enforce_planar_motion').perform(context).strip().lower()

    if use_imu == 'true':
        method = 'MotionCompensationMethod::IMU'
    elif use_imu == 'false' and not method:
        method = 'MotionCompensationMethod::Linear'

    actions = []
    if method:
        actions.append(SetEnvironmentVariable(name='MOLA_DESKEW_METHOD', value=method))
    start = 'MOLA_LO_INITIAL_LOCALIZATION_METHOD'
    # Nor is the first pose leveled if its pitch and roll must be zero:
    if (use_imu == 'false' or planar == 'true') and start not in os.environ and \
            not LaunchConfiguration('initial_localization_method').perform(context).strip():
        actions.append(SetEnvironmentVariable(name=start, value='InitLocalization::FixedPose'))
    return actions


def resolve_use_state_estimator(context, *args, **kwargs):
    """
    use_state_estimator:=auto (default): the smoother if an IMU is given for the odometry
    (`imu_topic_name`, or `use_imu_for_lio:=True`) and MOLA-LO is used as a 3D odometry, i.e.
    without a map to localize in, without another odometry source, mapping, and neither with a
    2D LiDAR nor with a planar motion. Otherwise, or if the package of the smoother is not
    installed, the simple estimator.

    The smoother chosen here only predicts the motion for the odometry: what is published
    does not change, i.e. /tf and `lidar_odometry/pose` still come from the LiDAR odometry. The
    poses of the smoother, in between scans too, are published as well (`state_estimation/pose`).
    """
    def value(arg):
        return LaunchConfiguration(arg).perform(context).strip().strip('"')

    if value('use_state_estimator').lower() != 'auto':
        return []
    use_imu = value('use_imu_for_lio').lower()
    use_smoother = (
        (use_imu == 'true' or (bool(value('imu_topic_name')) and use_imu != 'false'))
        and value('start_mapping_enabled').lower() == 'true'
        and value('lidar_topic_type') != 'LaserScan'
        and value('enforce_planar_motion').lower() != 'true'
        and value('forward_ros_tf_odom_to_mola').lower() != 'true'
        and not value('odom_topic_name')
        and not value('mola_initial_map_mm_file')
        and not value('mola_initial_map_sm_file')
    )
    if use_smoother:
        try:
            get_package_prefix('mola_state_estimation_smoother')
        except PackageNotFoundError:
            print("[mola_lidar_odometry] Package 'mola_state_estimation_smoother' was not found: "
                  'using the simple state estimator, although there is an IMU.')
            use_smoother = False
    actions = [SetLaunchConfiguration('use_state_estimator', str(use_smoother))]
    if use_smoother:
        actions.append(SetLaunchConfiguration('localization_publish_odom_source', 'any'))
        if not value('localization_publish_tf_source'):
            actions.append(SetLaunchConfiguration(
                'localization_publish_tf_source', 'lidar_odometry'))
    return actions


def lidar_poses_as_odometry(context, *args, **kwargs):
    """
    With the smoother, give it the LiDAR poses in a frame of their own instead of `map`:
    it then takes them by their increments, as the odometry that they are, and predicts the
    next one with the IMU. The frame is only known to the smoother: /tf does not change.

    Not for the uses where the LiDAR poses are absolute or not the only source of `map`: a map
    to localize in, mapping disabled, GNSS, or another odometry source. Also not if the LiDAR
    poses are published in a frame that is not that of the smoother.
    """
    var = 'MOLA_LO_STATE_ESTIMATOR_FRAME'

    def value(arg):
        return LaunchConfiguration(arg).perform(context).strip().strip('"')

    applies = (
        var not in os.environ
        and value('use_state_estimator').lower() == 'true'
        and value('mola_lo_reference_frame') == value('mola_state_estimator_reference_frame')
        and value('start_mapping_enabled').lower() == 'true'
        and value('gnss_mode').lower() in ('', 'none', 'log_only')
        and not value('mola_initial_map_mm_file')
        and not value('mola_initial_map_sm_file')
        and not value('odom_topic_name')
    )
    return [SetEnvironmentVariable(name=var, value='lidar_odometry')] if applies else []


def validate_odometry_sources(context, *args, **kwargs):
    """
    Enforce the BridgeROS2 invariants on external odometry:

    1. Exactly one pathway at a time. The TF-based path
       (`forward_ros_tf_odom_to_mola:=True`) is a single-source legacy
       mechanism that hardcodes sensorLabel='odom'; combining it with a
       direct `nav_msgs/Odometry` subscription (`odom_topic_name:=...`)
       would feed duplicate observations of the same physical source to
       the state estimator.

    2. The TF-based path is incompatible with `use_state_estimator:=True`.
       The smoother publishes `map -> base_link` directly (not REP-105),
       so if an external wheel driver is also broadcasting
       `odom -> base_link` to /tf (which is exactly what Variant A needs
       to be there in order to be read), `base_link` ends up with two
       parents and tf2 rejects the tree. Use `odom_topic_name:=...`
       instead: nav_msgs/Odometry is consumed as an observation and does
       not collide with the bridge's /tf broadcast.
    """
    tf_path = LaunchConfiguration(
        'forward_ros_tf_odom_to_mola').perform(context).lower() == 'true'
    topic = LaunchConfiguration('odom_topic_name').perform(context).strip()
    use_smoother = LaunchConfiguration(
        'use_state_estimator').perform(context).lower() == 'true'
    if tf_path and topic:
        raise RuntimeError(
            "\n\n[ERROR] Two odometry sources are enabled simultaneously:\n"
            "  forward_ros_tf_odom_to_mola:=True  (via /tf)\n"
            f"  odom_topic_name:={topic!r}  (via nav_msgs/Odometry topic)\n"
            "These are mutually exclusive. Disable one of them.\n"
        )
    if tf_path and use_smoother:
        raise RuntimeError(
            "\n\n[ERROR] forward_ros_tf_odom_to_mola:=True is incompatible "
            "with use_state_estimator:=True (smoother).\n"
            "The smoother publishes `map -> base_link` directly; if an "
            "external driver is also publishing `odom -> base_link` to "
            "/tf, the tf2 tree becomes invalid (two parents for "
            "base_link).\n"
            "Use `odom_topic_name:=<your /odom topic>` instead: "
            "nav_msgs/Odometry observations do not participate in /tf.\n"
        )
    return []


def resolve_global_search_motion_odometry(context, *args, **kwargs):
    """
    The vehicle motion during an initial global search must come from a
    relative odometry source, never from the state estimator pose (it follows
    the GNSS noise until localized). Take the external odometry this launch
    feeds to MOLA, if any, unless MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY is
    already set. Without one, LO assumes the vehicle still during the search.
    """
    if os.environ.get('MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY', '').strip():
        return []
    if LaunchConfiguration('odom_topic_name').perform(context).strip():
        label = LaunchConfiguration('odom_sensor_label').perform(context).strip()
    elif LaunchConfiguration('forward_ros_tf_odom_to_mola').perform(context).lower() == 'true':
        label = 'odom'  # the label hardcoded by that pathway
    else:
        return []
    return [SetEnvironmentVariable(
        name='MOLA_LO_INIT_GLOBAL_SEARCH_MOTION_ODOMETRY', value=label)]


def resolve_state_estimator_config(context, *args, **kwargs):
    """
    Runtime logic to resolve the YAML path. This prevents the launch file 
    from crashing if the optional smoother package is missing.
    """
    use_smoother = LaunchConfiguration(
        'use_state_estimator').perform(context).lower() == 'true'
    user_provided_path = LaunchConfiguration(
        'state_estimator_config_yaml').perform(context)

    # If the user manually provided a path via CLI, use that.
    if user_provided_path.strip() != "":
        return [SetEnvironmentVariable(name='MOLA_STATE_ESTIMATOR_YAML', value=user_provided_path)]

    # Otherwise, determine the default based on the estimator type
    if use_smoother:
        try:
            smoother_dir = get_package_share_directory(
                "mola_state_estimation_smoother")
            yaml_path = os.path.join(
                smoother_dir, "params", "state-estimation-smoother.yaml")
        except Exception:
            # Package missing: We only throw an error if the user explicitly requested the smoother
            raise RuntimeError(
                "\n\n[ERROR] 'use_state_estimator' is True, but the package 'mola_state_estimation_smoother' "
                "was not found. Please install it or set 'use_state_estimator:=False'.\n"
            )
    else:
        # Default path for the simple estimator
        yaml_path = '../state-estimator-params/state-estimation-simple.yaml'

    actions = [SetEnvironmentVariable(name='MOLA_STATE_ESTIMATOR_YAML', value=yaml_path)]

    # The smoother's defaults suit LiDAR odometry alone (tight per-increment
    # sigmas, IMU preintegration). The sigmas are shared by every odometry
    # source, so another one (wheel odometry) gets the looser values, with
    # preintegration off, unless already set in the environment.
    other_odometry = (
        LaunchConfiguration('odom_topic_name').perform(context).strip() != '' or
        LaunchConfiguration('forward_ros_tf_odom_to_mola').perform(context).lower() == 'true')
    if use_smoother and other_odometry:
        for name, value in (('MOLA_REL_POSE_INCR_SIGMA_ANG', '0.005'),
                            ('MOLA_REL_POSE_INCR_SIGMA_LIN', '0.02'),
                            ('MOLA_SMOOTHER_IMU_PREINTEGRATION', 'false')):
            if not os.environ.get(name):
                actions.append(SetEnvironmentVariable(name=name, value=value))
    return actions


def generate_launch_description():
    myDir = get_package_share_directory("mola_lidar_odometry")

    # -------------------
    #     Arguments
    # -------------------
    # Mandatory
    lidar_topic_name_arg = DeclareLaunchArgument(
        "lidar_topic_name", description="Topic name to listen for LiDAR input, for example '/ouster/points' for PointCloud2 or '/scan' for LaserScan; see lidar_topic_type")
    lidar_topic_env_var = SetEnvironmentVariable(
        name='MOLA_LIDAR_TOPIC', value=LaunchConfiguration('lidar_topic_name'))

    # ~~~~~~~~~~~~
    # Smoother Specific Arguments (Only applied if use_state_estimator=True)
    # ~~~~~~~~~~~~
    navstate_kinematic_model_arg = DeclareLaunchArgument(
        "navstate_kinematic_model",
        default_value="",
        description="[Smoother only] (Empty: the smoother parameters file default) Kinematic model for internal motion model factors. Options: KinematicModel::ConstantVelocity, KinematicModel::Tricycle.")

    navstate_sliding_window_sec_arg = DeclareLaunchArgument(
        "navstate_sliding_window_sec",
        default_value="",
        description="[Smoother only] (Empty: the smoother parameters file default) Time window to keep past observations in the filter [seconds].")

    navstate_sigma_random_walk_linacc_arg = DeclareLaunchArgument(
        "navstate_sigma_random_walk_linacc",
        default_value="",
        description="[Smoother only] (Empty: the smoother parameters file default) Random walk model for linear acceleration uncertainty [m/s²].")

    navstate_sigma_random_walk_angacc_arg = DeclareLaunchArgument(
        "navstate_sigma_random_walk_angacc",
        default_value="",
        description="[Smoother only] (Empty: the smoother parameters file default) Random walk angular acceleration uncertainty [rad/s²].")

    navstate_imu_gravity_alignment_sigma_arg = DeclareLaunchArgument(
        "navstate_imu_gravity_alignment_sigma",
        default_value="",
        description="[Smoother only] Sigma [deg] of the IMU accelerometer gravity factor (0 disables it). "
                    "Empty (default): 0 in localization-only mode (start_mapping_enabled:=False), where the "
                    "loaded map is already gravity-aligned and the accelerometer only adds vibration and "
                    "vehicle acceleration noise to roll/pitch; the smoother default when mapping.")

    estimate_geo_reference_arg = DeclareLaunchArgument(
        "estimate_geo_reference",
        default_value="",
        description="[Smoother only] Whether to estimate the best geo-referencing for {enu} -> {map} from incoming GNSS readings. "
                    "If empty (default), the pipeline YAML fallback is used (false) and `gnss_mode:=live_georef` may flip it to true automatically.")

    # ~~~~~~~~~~~~
    # Standard Arguments
    # ~~~~~~~~~~~~
    lidar_topic_type_arg = DeclareLaunchArgument(
        "lidar_topic_type", default_value="PointCloud2", description="The type of LiDAR topic to subscribe to. Options: 'PointCloud2' (default) or 'LaserScan'")
    lidar_topic_type_env_var = SetEnvironmentVariable(
        name='MOLA_LIDAR_TOPIC_TYPE', value=LaunchConfiguration('lidar_topic_type'))
    # ~~~~~~~~~~~~
    ignore_lidar_pose_from_tf_arg = DeclareLaunchArgument(
        "ignore_lidar_pose_from_tf", default_value="false", description="If true, the LiDAR pose will be assumed to be at the origin (base_link). Set to false (default) if you want to read the actual sensor pose from /tf")
    ignore_lidar_pose_from_tf_env_var = SetEnvironmentVariable(
        name='MOLA_USE_FIXED_LIDAR_POSE', value=LaunchConfiguration('ignore_lidar_pose_from_tf'))

    ignore_imu_pose_from_tf_arg = DeclareLaunchArgument(
        "ignore_imu_pose_from_tf", default_value="false", description="If true, the IMU pose will be assumed to be at the origin (base_link). Set to false (default) if you want to read the actual sensor pose from /tf")
    ignore_imu_pose_from_tf_env_var = SetEnvironmentVariable(
        name='MOLA_USE_FIXED_IMU_POSE', value=LaunchConfiguration('ignore_imu_pose_from_tf'))

    gnss_topic_name_arg = DeclareLaunchArgument(
        "gnss_topic_name", default_value="gps", description="Topic name to listen for NavSatFix input from a GNSS (for example '/gps')")
    gps_topic_env_var = SetEnvironmentVariable(
        name='MOLA_GNSS_TOPIC', value=LaunchConfiguration('gnss_topic_name'))
    # ~~~~~~~~~~~~
    gpsmsg_topic_name_arg = DeclareLaunchArgument(
        "gpsfix_topic_name", default_value="gpsfix", description="Topic name to listen for gps_msgs/GPSFix input from a GNSS (for example '/gpsfix')")
    gpsmsg_topic_env_var = SetEnvironmentVariable(
        name='MOLA_GPS_FIX_TOPIC', value=LaunchConfiguration('gpsfix_topic_name'))
    # ~~~~~~~~~~~~
    imu_topic_name_arg = DeclareLaunchArgument(
        "imu_topic_name", default_value="",
        description="Topic name to listen for Imu input (for example '/imu'). Giving it also selects "
                    "the smoother, see use_state_estimator. If empty, 'imu' is listened to.")
    imu_topic_name_env_var = SetEnvironmentVariable(
        name='MOLA_IMU_TOPIC',
        value=PythonExpression(["'", LaunchConfiguration('imu_topic_name'), "' or 'imu'"]))
    # ~~~~~~~~~~~~
    attitude_imu_topic_name_arg = DeclareLaunchArgument(
        "attitude_imu_topic_name", default_value="",
        description="Optional second Imu topic with absolute attitude (e.g. an AHRS). Its readings are only "
                    "stored into simplemap keyframes (for later geo-referencing), instead of those of "
                    "imu_topic_name. Empty (default) disables it.")

    # The odometry only routes readings by label once the label is set, so
    # set it only when the topic is given (an unset topic must leave the main
    # IMU feeding the keyframes).
    def _apply_attitude_imu_topic(context, *args, **kwargs):
        v = LaunchConfiguration('attitude_imu_topic_name').perform(context).strip()
        if not v:
            return []
        return [SetEnvironmentVariable(name='MOLA_ATTITUDE_IMU_TOPIC', value=v),
                SetEnvironmentVariable(name='MOLA_ATTITUDE_IMU_NAME', value='imu_attitude')]
    attitude_imu_topic_env_var = OpaqueFunction(function=_apply_attitude_imu_topic)
    # ~~~~~~~~~~~~
    camera_topic_name_arg = DeclareLaunchArgument(
        "camera_topic_name", default_value="",
        description="Optional sensor_msgs/Image topics (raw, not compressed; e.g. low-rate cameras), "
                    "comma-separated, up to three. Their images are only stored into simplemap keyframes "
                    "(needs generate_simplemap:=True), one of each camera per keyframe, the closest in "
                    "time (for visual place recognition), as jpg/png files next to the simplemap. Their "
                    "frames must be in /tf (or set MOLA_USE_FIXED_CAMERA_POSE, _CAMERA_1_POSE, "
                    "_CAMERA_2_POSE). Empty (default) disables it.")

    # Naming the topics is enough: they go to the camera slots of the YAML
    # (labels camera, camera_1, camera_2, or MOLA_CAMERA_SENSOR_NAME[_1,_2]), and
    # the odometry is told to store their images, unless
    # MOLA_SIMPLEMAP_ATTACH_LABEL is already set.
    def _apply_camera_topic(context, *args, **kwargs):
        v = LaunchConfiguration('camera_topic_name').perform(context)
        topics = [t.strip() for t in v.split(',') if t.strip()]
        if not topics:
            return []
        if len(topics) > 3:
            raise RuntimeError(
                f"camera_topic_name: at most three topics are supported, got {len(topics)}")
        suffixes = ['', '_1', '_2']
        defaults = ['camera', 'camera_1', 'camera_2']
        actions = []
        labels = []
        for i, sfx in enumerate(suffixes):
            # Slots not given are cleared, so none is inherited from the shell:
            topic = topics[i] if i < len(topics) else ''
            actions.append(SetEnvironmentVariable(name='MOLA_CAMERA_TOPIC' + sfx, value=topic))
            if topic:
                labels.append(os.environ.get('MOLA_CAMERA_SENSOR_NAME' + sfx) or defaults[i])
        if not os.environ.get('MOLA_SIMPLEMAP_ATTACH_LABEL'):
            actions.append(SetEnvironmentVariable(
                name='MOLA_SIMPLEMAP_ATTACH_LABEL', value='|'.join(re.escape(l) for l in labels)))
        return actions
    camera_topic_env_var = OpaqueFunction(function=_apply_camera_topic)

    # ~~~~~~~~~~~~
    # Subscription QoS overrides (per REP-2003 the defaults are best-effort
    # with a depth of 50; raise depth and/or switch to reliable when the
    # publisher is reliable and high-rate, e.g. a 640 Hz IMU consumed
    # together with a heavy SLAM pipeline).
    # ~~~~~~~~~~~~
    imu_qos_reliability_arg = DeclareLaunchArgument(
        "imu_qos_reliability", default_value="best_effort",
        description="QoS reliability for the IMU subscription. Options: 'best_effort' (default) or 'reliable'. Set to 'reliable' to match a reliable high-rate publisher and avoid silent drops.")
    imu_qos_reliability_env_var = SetEnvironmentVariable(
        name='MOLA_IMU_QOS_RELIABILITY', value=LaunchConfiguration('imu_qos_reliability'))

    imu_qos_depth_arg = DeclareLaunchArgument(
        "imu_qos_depth", default_value="50",
        description="QoS history depth for the IMU subscription. Default 50; raise (e.g. 200-1000) for high-rate IMUs under SLAM load.")
    imu_qos_depth_env_var = SetEnvironmentVariable(
        name='MOLA_IMU_QOS_DEPTH', value=LaunchConfiguration('imu_qos_depth'))

    lidar_qos_reliability_arg = DeclareLaunchArgument(
        "lidar_qos_reliability", default_value="best_effort",
        description="QoS reliability for the LiDAR subscription. Options: 'best_effort' (default) or 'reliable'.")
    lidar_qos_reliability_env_var = SetEnvironmentVariable(
        name='MOLA_LIDAR_QOS_RELIABILITY', value=LaunchConfiguration('lidar_qos_reliability'))

    lidar_qos_depth_arg = DeclareLaunchArgument(
        "lidar_qos_depth", default_value="50",
        description="QoS history depth for the LiDAR subscription. Default 50.")
    lidar_qos_depth_env_var = SetEnvironmentVariable(
        name='MOLA_LIDAR_QOS_DEPTH', value=LaunchConfiguration('lidar_qos_depth'))

    use_rviz = LaunchConfiguration('use_rviz')
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to launch RViz2 with default lidar-odometry.rviz configuration")

    # diagnostic_aggregator is OFF by default.
    #
    # Rationale: on a real robot there is typically a single, central
    # diagnostic_aggregator launched by the system integrator that groups
    # diagnostics from ALL nodes (drivers, controllers, navigation, MOLA-LO,
    # ...) into one /diagnostics_agg tree. Launching our own aggregator here
    # would duplicate / conflict with that system-wide one.
    #
    # Enable this flag only when:
    #   - You are running MOLA-LO in isolation (bring-up, demos, debugging).
    #   - You just want to quickly visualize MOLA-LO's own health in
    #     rqt_robot_monitor without setting up a central aggregator.
    #
    # Leave it False when:
    #   - MOLA-LO is part of a larger robot stack that already launches
    #     diagnostic_aggregator (the common production case). In that case
    #     just include "LidarOdometry" (or the relevant startswith/contains
    #     pattern) in your central aggregator YAML.
    use_diagnostic_aggregator = LaunchConfiguration(
        'use_diagnostic_aggregator')
    use_diagnostic_aggregator_arg = DeclareLaunchArgument(
        "use_diagnostic_aggregator", default_value="False",
        description=(
            "Whether to launch a standalone diagnostic_aggregator with the "
            "MOLA-LO sample config (publishes /diagnostics_agg for "
            "rqt_robot_monitor). Enable for isolated bring-up/demos; leave "
            "disabled when a central aggregator is launched elsewhere in "
            "the robot stack."))

    use_mola_gui_arg = DeclareLaunchArgument(
        "use_mola_gui", default_value="True", description="Whether to open MolaViz GUI interface for watching live mapping and control UI")
    use_mola_gui_env_var = SetEnvironmentVariable(
        name='MOLA_WITH_GUI', value=LaunchConfiguration('use_mola_gui'))

    publish_local_map_arg = DeclareLaunchArgument(
        "publish_local_map", default_value="True", description="Whether to publish the local map as a ROS 2 point cloud (topic /lidar_odometry/localmap_points)")
    publish_local_map_env_var = SetEnvironmentVariable(
        name='MOLA_PUBLISH_LOCAL_MAP', value=LaunchConfiguration('publish_local_map'))

    publish_localization_following_rep105_arg = DeclareLaunchArgument(
        "publish_localization_following_rep105", default_value="True", description="Whether to publish localization TFs in between map->odom (true) or directly map->base_link (false)")
    publish_localization_following_rep105_env_var = SetEnvironmentVariable(
        name='MOLA_LOCALIZ_USE_REP105', value=LaunchConfiguration('publish_localization_following_rep105'))

    start_mapping_enabled_arg = DeclareLaunchArgument(
        "start_mapping_enabled", default_value="True", description="Whether MOLA-LO should start with map update enabled (true), or in localization-only mode (false)")
    start_mapping_enabled_env_var = SetEnvironmentVariable(
        name='MOLA_MAPPING_ENABLED', value=LaunchConfiguration('start_mapping_enabled'))

    min_nearby_poses_occupied_arg = DeclareLaunchArgument(
        "min_nearby_poses_occupied", default_value="1",
        description="Minimum number of scans from a pose region before that region is considered 'occupied' in the local map. "
                    "Increase to 2+ for non-repetitive-scan lidars (e.g. Livox) to collect more data per location.")
    min_nearby_poses_occupied_env_var = SetEnvironmentVariable(
        name='MOLA_MIN_NEARBY_POSES_OCCUPIED', value=LaunchConfiguration('min_nearby_poses_occupied'))

    simplemap_min_nearby_poses_arg = DeclareLaunchArgument(
        "simplemap_min_nearby_poses", default_value="1",
        description="Same as min_nearby_poses_occupied but for the simplemap keyframe insertion.")
    simplemap_min_nearby_poses_env_var = SetEnvironmentVariable(
        name='MOLA_SIMPLEMAP_MIN_NEARBY_POSES', value=LaunchConfiguration('simplemap_min_nearby_poses'))

    start_active_arg = DeclareLaunchArgument(
        "start_active", default_value="True", description="Whether MOLA-LO should start active, that is, processing incoming sensor data (true), or ignoring them (false)")
    start_active_env_var = SetEnvironmentVariable(
        name='MOLA_START_ACTIVE', value=LaunchConfiguration('start_active'))

    mola_lo_reference_frame_arg = DeclareLaunchArgument(
        "mola_lo_reference_frame", default_value="map",
        description="Parent /tf frame of the localization update emitted by MOLA-LO (the `reference_frame` of its LocalizationUpdate; see ROS 2 API docs on published /tf).")
    mola_lo_reference_frame_env_var = SetEnvironmentVariable(
        name='MOLA_LO_PUBLISH_REF_FRAME', value=LaunchConfiguration('mola_lo_reference_frame'))

    # BridgeROS2's `odom_frame`. Under REP-105, the bridge publishes
    # `reference_frame -> odom_frame` (e.g. `map -> odom`) and reads the
    # external `odom_frame -> base_link` from /tf. This is independent from
    # LO's publish reference frame (`mola_lo_reference_frame`, the *parent*
    # of the localization TF).
    mola_bridge_odometry_frame_arg = DeclareLaunchArgument(
        "mola_bridge_odometry_frame", default_value="odom",
        description="BridgeROS2's odom /tf frame name (the REP-105 'odom' child "
                    "or the parent of an externally-published odometry TF).")
    mola_tf_estimated_odom_env_var = SetEnvironmentVariable(
        name='MOLA_TF_ESTIMATED_ODOMETRY', value=LaunchConfiguration('mola_bridge_odometry_frame'))

    mola_se_reference_frame_arg = DeclareLaunchArgument(
        "mola_state_estimator_reference_frame", default_value="map",
        description="Parent /tf frame of the pose updates emitted by the MOLA State Estimator, and BridgeROS2's `reference_frame` param.")
    mola_tf_map_env_var = SetEnvironmentVariable(
        name='MOLA_TF_MAP', value=LaunchConfiguration('mola_state_estimator_reference_frame'))

    mola_lo_pipeline_arg = DeclareLaunchArgument(
        "mola_lo_pipeline",
        default_value=os.environ.get('MOLA_ODOMETRY_PIPELINE_YAML') or
        '../pipelines/lidar3d-default.yaml',
        description="The LiDAR-Odometry pipeline configuration YAML file defining the LO system. "
                    "Default: MOLA_ODOMETRY_PIPELINE_YAML from the environment, else the default "
                    "pipeline. For LiDAR alone, ../pipelines/lidar3d-gicp.yaml is recommended.")
    mola_lo_pipeline_env_var = SetEnvironmentVariable(
        name='MOLA_ODOMETRY_PIPELINE_YAML', value=LaunchConfiguration('mola_lo_pipeline'))

    generate_simplemap_arg = DeclareLaunchArgument(
        "generate_simplemap", default_value="False", description="Whether to create a '.simplemap'")
    generate_simplemap_env_var = SetEnvironmentVariable(
        name='MOLA_GENERATE_SIMPLEMAP', value=LaunchConfiguration('generate_simplemap'))

    mola_initial_map_mm_file_arg = DeclareLaunchArgument(
        "mola_initial_map_mm_file", default_value="\"\"", description="Can be used to provide a metric map '.mm' file to be loaded as initial map. Refer to online tutorials.")
    mola_initial_map_mm_file_env_var = SetEnvironmentVariable(
        name='MOLA_LOAD_MM', value=LaunchConfiguration('mola_initial_map_mm_file'))

    mola_initial_map_sm_file_arg = DeclareLaunchArgument(
        "mola_initial_map_sm_file", default_value="\"\"", description="Initial keyframes map '.simplemap' file.")
    mola_initial_map_sm_file_env_var = SetEnvironmentVariable(
        name='MOLA_LOAD_SM', value=LaunchConfiguration('mola_initial_map_sm_file'))

    mola_footprint_to_base_link_tf_arg = DeclareLaunchArgument(
        "mola_footprint_to_base_link_tf", default_value="[0, 0, 0, 0, 0, 0]", description="Can be used to define a custom transformation between base_footprint and base_link. The coordinates are [x, y, z, yaw_deg, pitch_deg, roll_deg].")
    mola_footprint_to_base_link_tf_env_var = SetEnvironmentVariable(
        name='MOLA_TF_FOOTPRINT_TO_BASE_LINK', value=LaunchConfiguration('mola_footprint_to_base_link_tf'))

    enforce_planar_motion_arg = DeclareLaunchArgument(
        "enforce_planar_motion", default_value="False", description="Whether to enforce z, pitch, and roll to be zero.")
    enforce_planar_motion_env_var = SetEnvironmentVariable(
        name='MOLA_NAVSTATE_ENFORCE_PLANAR_MOTION', value=LaunchConfiguration('enforce_planar_motion'))

    forward_ros_tf_odom_to_mola_arg = DeclareLaunchArgument(
        "forward_ros_tf_odom_to_mola", default_value="False", description="Whether to import an existing /tf 'odom'->'base_link' odometry (2D CObservationOdometry). Mutually exclusive with `odom_topic_name`.")
    forward_ros_tf_odom_to_mola_env_var = SetEnvironmentVariable(
        name='MOLA_FORWARD_ROS_TF_ODOM_TO_MOLA', value=LaunchConfiguration('forward_ros_tf_odom_to_mola'))

    odom_topic_name_arg = DeclareLaunchArgument(
        "odom_topic_name", default_value="",
        description="If non-empty, BridgeROS2 subscribes directly to this nav_msgs/Odometry topic and forwards each message as a 3D CObservationRobotPose (6x6 covariance), preferred for smoother fusion. Mutually exclusive with `forward_ros_tf_odom_to_mola`.")
    odom_topic_name_env_var = SetEnvironmentVariable(
        name='MOLA_ODOM_TOPIC', value=LaunchConfiguration('odom_topic_name'))

    odom_sensor_label_arg = DeclareLaunchArgument(
        "odom_sensor_label", default_value="odom_wheels",
        description="sensorLabel attached to observations from `odom_topic_name`. Use distinct labels per source when fusing multiple external odometries.")
    odom_sensor_label_env_var = SetEnvironmentVariable(
        name='MOLA_ODOM_SENSOR_LABEL', value=LaunchConfiguration('odom_sensor_label'))

    initial_localization_method_arg = DeclareLaunchArgument(
        "initial_localization_method", default_value="",
        description="Initial-localization method. Options: InitLocalization::FixedPose (start at identity or given pose), "
                    "InitLocalization::FromStateEstimator (wait for smoother convergence, e.g. from GNSS), "
                    "InitLocalization::PitchAndRollFromIMU (use IMU to estimate pitch/roll at startup, assumes sensor stationary). "
                    "If empty (default), the pipeline YAML fallback is used (FixedPose), `gnss_mode:=live_georef` may switch it to PitchAndRollFromIMU, "
                    "and `gnss_mode:=relocalize` to FromStateEstimator.")

    def _apply_initial_localization_method(context, *args, **kwargs):
        v = LaunchConfiguration(
            'initial_localization_method').perform(context).strip()
        return [SetEnvironmentVariable(name='MOLA_LO_INITIAL_LOCALIZATION_METHOD', value=v)] if v else []
    initial_localization_method_env_var = OpaqueFunction(
        function=_apply_initial_localization_method)

    initial_pose_arg = DeclareLaunchArgument(
        "initial_pose", default_value="",
        description="Known initial pose for InitLocalization::FixedPose, as "
                    "\"[x, y, z, yaw_deg, pitch_deg, roll_deg]\" in the loaded map's frame "
                    "(mirrors `mola_footprint_to_base_link_tf`'s format). If empty (default), "
                    "the pipeline YAML fallback is used (identity/origin, via MOLA_INITIAL_X/Y/Z/"
                    "YAW/PITCH/ROLL, see pipelines/lidar3d-default.yaml).")

    def _apply_initial_pose(context, *args, **kwargs):
        v = LaunchConfiguration('initial_pose').perform(context).strip()
        if not v:
            return []
        components = [c.strip() for c in v.strip('[]').split(',')]
        if len(components) != 6:
            raise RuntimeError(
                "\n\n[ERROR] initial_pose must have exactly 6 comma-separated "
                f"components \"[x, y, z, yaw_deg, pitch_deg, roll_deg]\", got: {v!r}\n")
        names = ['MOLA_INITIAL_X', 'MOLA_INITIAL_Y', 'MOLA_INITIAL_Z',
                 'MOLA_INITIAL_YAW', 'MOLA_INITIAL_PITCH', 'MOLA_INITIAL_ROLL']
        return [SetEnvironmentVariable(name=n, value=c) for n, c in zip(names, components)]
    initial_pose_env_var = OpaqueFunction(function=_apply_initial_pose)

    use_state_estimator_arg = DeclareLaunchArgument(
        "use_state_estimator", default_value="auto",
        description="Whether to use StateEstimationSmoother (requires optional package) instead of "
                    "the simple estimator: True, False, or auto (default): if imu_topic_name is given, "
                    "unless there is a map to localize in or another odometry source.")

    # Convenience high-level GNSS mode selector (see resolve_gnss_mode()).
    gnss_mode_arg = DeclareLaunchArgument(
        "gnss_mode", default_value="none",
        description="High-level GNSS usage: none | log_only | live_georef | relocalize. "
                    "'live_georef' and 'relocalize' require use_state_estimator:=True.")

    # MOLA_ESTIMATE_GEO_REF is set only when the user explicitly provides
    # `estimate_geo_reference:=...`; otherwise the pipeline YAML fallback
    # (false) is used, and `gnss_mode:=live_georef` in resolve_gnss_mode()
    # may still flip it to true.
    def _apply_estimate_geo_ref(context, *args, **kwargs):
        if LaunchConfiguration('use_state_estimator').perform(context).lower() != 'true':
            return []
        v = LaunchConfiguration(
            'estimate_geo_reference').perform(context).strip()
        return [SetEnvironmentVariable(name='MOLA_ESTIMATE_GEO_REF', value=v)] if v else []

    # Smoother arguments only override its parameters file when given:
    def _apply_navstate_args(context, *args, **kwargs):
        ret = []
        for arg, var in [('navstate_kinematic_model', 'MOLA_NAVSTATE_KINEMATIC_MODEL'),
                         ('navstate_sliding_window_sec', 'MOLA_NAVSTATE_SLIDING_WINDOW_SEC'),
                         ('navstate_sigma_random_walk_linacc', 'MOLA_NAVSTATE_SIGMA_RANDOM_WALK_LINACC'),
                         ('navstate_sigma_random_walk_angacc', 'MOLA_NAVSTATE_SIGMA_RANDOM_WALK_ANGACC')]:
            v = LaunchConfiguration(arg).perform(context).strip()
            if v:
                ret.append(SetEnvironmentVariable(name=var, value=v))
        return ret

    # The gravity factor is disabled in localization-only mode unless set explicitly
    # (launch argument or MOLA_IMU_GRAVITY_ALIGNMENT_SIGMA in the environment):
    def _apply_imu_gravity_alignment_sigma(context, *args, **kwargs):
        v = LaunchConfiguration('navstate_imu_gravity_alignment_sigma').perform(context).strip()
        if not v:
            mapping = LaunchConfiguration('start_mapping_enabled').perform(context).lower()
            if mapping == 'true' or 'MOLA_IMU_GRAVITY_ALIGNMENT_SIGMA' in os.environ:
                return []
            v = '0'
        return [SetEnvironmentVariable(name='MOLA_IMU_GRAVITY_ALIGNMENT_SIGMA', value=v)]

    # Environment variables that only apply if the smoother is active.
    # Not scoped: a scoped group restores the environment when it ends, so these
    # variables would never reach the mola-cli process.
    smoother_env_vars = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_state_estimator')),
        scoped=False,
        actions=[
            OpaqueFunction(function=_apply_navstate_args),
            OpaqueFunction(function=_apply_estimate_geo_ref),
            OpaqueFunction(function=_apply_imu_gravity_alignment_sigma),
        ]
    )

    # Class selection env var
    use_state_estimator_env_var = SetEnvironmentVariable(
        name='MOLA_STATE_ESTIMATOR', value=PythonExpression([
            "'mola::state_estimation_smoother::StateEstimationSmoother' if ",
            LaunchConfiguration('use_state_estimator'),
            " else 'mola::state_estimation_simple::StateEstimationSimple'"
        ]))

    # NOTE: 'state_estimation' (not 'state_estimator') must match the
    # module *instance name* the state estimator is registered under in
    # mola-cli-launchs/lidar_odometry_ros2.yaml ("- name: state_estimation"),
    # since that's what ends up in each LocalizationUpdate/MapUpdate's
    # `.method` field (StateEstimationSmoother::spinOnce() and
    # ::publish_georef(), via getModuleInstanceName()'s colon-suffix) and is
    # therefore what publish_tf_from_slam_source/
    # publish_odometry_msgs_from_slam_source filter against. A mismatch here
    # silently discards every update from the state estimator: no /tf, no
    # odometry topic, ever, regardless of how well localization converged.
    # By default the bridge publishes /tf from the active estimator's primary
    # localization method ('state_estimation' or 'lidar_odometry'). This arg
    # lets a caller override that source, e.g. to route /tf from the smoother's
    # 'state_estimation/map_odom' method so map->odom is taken straight from the
    # estimator's own T_map_to_odom (publish_map_to_odom_tf) instead of being
    # composed by the bridge from a mismatched-timestamp odom lookup. Empty
    # keeps the default behavior.
    localization_publish_tf_source_arg = DeclareLaunchArgument(
        "localization_publish_tf_source", default_value="",
        description="Override the bridge's publish_tf_from_slam_source (the "
                    "localization `method` whose /tf is published). Empty = the "
                    "default ('state_estimation' if use_state_estimator:=True, else "
                    "'lidar_odometry').")
    localization_publish_tf_source_env_var = SetEnvironmentVariable(
        name='MOLA_LOCALIZATION_PUBLISH_TF_SOURCE',
        value=PythonExpression([
            "'", LaunchConfiguration('localization_publish_tf_source'),
            "' or ('state_estimation' if ", LaunchConfiguration(
                'use_state_estimator'), " else 'lidar_odometry')"
        ])
    )
    # 'any' (set by resolve_use_state_estimator) publishes the poses of both:
    localization_publish_odom_source_env_var = SetEnvironmentVariable(
        name='MOLA_LOCALIZATION_PUBLISH_ODOM_MSGS_SOURCE',
        value=PythonExpression([
            "'' if '", LaunchConfiguration('localization_publish_odom_source', default=''),
            "' == 'any' else 'state_estimation' if ", LaunchConfiguration(
                'use_state_estimator'), " else 'lidar_odometry'"
        ])
    )
    # Config YAML Argument (Default is empty to trigger OpaqueFunction auto-detection)
    state_estimator_config_yaml_arg = DeclareLaunchArgument(
        "state_estimator_config_yaml", default_value="",
        description="Path to estimator YAML. If empty, it is auto-resolved based on use_state_estimator.")

    lidar_scan_validity_minimum_point_count_arg = DeclareLaunchArgument(
        "lidar_scan_validity_minimum_point_count", default_value="100",
        description="Minimum number of points required in an incoming LiDAR scan for it to be processed; scans below this threshold are discarded.")
    lidar_scan_validity_minimum_point_env_var = SetEnvironmentVariable(
        name='MOLA_OBS_VALIDITY_MIN_POINTS', value=LaunchConfiguration('lidar_scan_validity_minimum_point_count'))
    lidar_scan_validity_enable_env_var = SetEnvironmentVariable(
        name='MOLA_ENABLE_OBS_VALIDITY_FILTER', value='True')

    min_time_between_scans_arg = DeclareLaunchArgument(
        "min_time_between_scans", default_value="1e-3",
        description="Skip LiDAR scans closer in time than this [seconds] to the last processed one, "
                    "to save CPU. To process 1 out of N scans of an F Hz LiDAR, use (N - 0.5) / F, "
                    "e.g. 0.15 (1 of 2) or 0.25 (1 of 3) for a 10 Hz sensor.")
    min_time_between_scans_env_var = SetEnvironmentVariable(
        name='MOLA_MIN_TIME_BETWEEN_SCANS', value=LaunchConfiguration('min_time_between_scans'))

    adaptive_decimation_arg = DeclareLaunchArgument(
        "adaptive_decimation", default_value="False",
        description="Skip LiDAR scans while the platform moves little, and process every scan "
                    "when it turns, moves fast, or registration gets marginal. Needs an IMU and "
                    "the gyroscope rotation prior, on in the default pipeline: without them, every "
                    "scan is processed.")
    adaptive_decimation_env_var = SetEnvironmentVariable(
        name='MOLA_ADAPTIVE_DECIMATION', value=LaunchConfiguration('adaptive_decimation'))

    gyro_rotation_prior_arg = DeclareLaunchArgument(
        "gyro_rotation_prior", default_value="",
        description="ICP rotation prior from the gyroscope (True/False). Helps where the scene "
                    "leaves a rotation unconstrained, but a gyroscope bias that no module "
                    "removes pulls the heading. Empty (default): MOLA_GYRO_ROTATION_PRIOR from "
                    "the environment, else what the pipeline sets (on in the default one).")

    def _apply_gyro_rotation_prior(context, *args, **kwargs):
        v = LaunchConfiguration('gyro_rotation_prior').perform(context).strip()
        if not v:
            return []
        return [SetEnvironmentVariable(name='MOLA_GYRO_ROTATION_PRIOR', value=v)]
    gyro_rotation_prior_env_var = OpaqueFunction(function=_apply_gyro_rotation_prior)

    mola_deskew_method_arg = DeclareLaunchArgument(
        "mola_deskew_method", default_value="",
        description="Motion-compensation (deskew) method for LiDAR scans. Options: MotionCompensationMethod::None, "
                    "MotionCompensationMethod::Linear (constant-velocity), MotionCompensationMethod::IMU "
                    "(requires an IMU topic). If empty (default), see `use_imu_for_lio`.")

    # Convenience flag: LiDAR-Inertial Odometry, see resolve_use_imu_for_lio().
    use_imu_for_lio_arg = DeclareLaunchArgument(
        "use_imu_for_lio", default_value="auto",
        description="Whether to use the IMU for the odometry, apart from its orientation (scan de-skew, "
                    "leveling of the first pose, and the smoother, see use_state_estimator). "
                    "auto (default): the pipeline uses it as soon as it gives readings. True: require it "
                    "for the de-skew (MotionCompensationMethod::IMU). False: LiDAR-only odometry.")
    mola_deskew_method_env_var = OpaqueFunction(function=resolve_use_imu_for_lio)
    # ~~~~~~~~~~~~
    mola_tf_base_link_arg = DeclareLaunchArgument(
        "mola_tf_base_link", default_value="base_link", description="The /tf frame name for the robot base link.")
    mola_tf_base_link_env_var = SetEnvironmentVariable(
        name='MOLA_TF_BASE_LINK', value=LaunchConfiguration('mola_tf_base_link'))
    # Ensure LO's published frame matches the bridge/SE base_link frame
    # (used in LocalizationUpdate.child_frame for TF and odometry output):
    mola_lo_publish_vehicle_frame_env_var = SetEnvironmentVariable(
        name='MOLA_LO_PUBLISH_VEHICLE_FRAME', value=LaunchConfiguration('mola_tf_base_link'))

    # Namespace (Based on Nav2's bring-up launch file!)
    # ---------------------------------------------------
    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    use_namespaced_tf = LaunchConfiguration('use_namespaced_tf')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Whether to apply a namespace to the MOLA stack')

    declare_use_namespaced_tf_cmd = DeclareLaunchArgument(
        'use_namespaced_tf',
        default_value='true',
        description='Whether to apply a namespace to /tf and /tf_static when "use_namespace" is True. Default: true. Set to false to keep reading /tf and /tf_static despite having namespaced sensor topics')

    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (bag) clock if true')

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    #
    # (JLBC further explanation) The problem is the "tf2" library. It's hardcoded to subscribe
    # to "/tf". This remapping allows "/robot/tf" to be seen as "/tf" so tf2_ros (and RViz) can see it.
    #
    # tf remapping is applied ONLY when use_namespace=true AND use_namespaced_tf is not
    # explicitly false. The use_namespaced_tf=false escape hatch covers the common rosbag
    # case where sensor topics carry a namespace (e.g. /robot/points) but /tf was recorded
    # without one; so the nodes must subscribe to the global /tf, not /robot/tf.
    tf_remaps = [('/tf', 'tf'),
                 ('/tf_static', 'tf_static')]

    # MOLA subsystem configuration YAML file
    # ------------------------------------------
    mola_system_yaml_file = os.path.join(
        myDir, 'mola-cli-launchs', 'lidar_odometry_ros2.yaml')

    # -------------------
    #        Node
    # -------------------
    def make_node_group(context, *args, **kwargs):
        _use_namespace = LaunchConfiguration(
            'use_namespace').perform(context).lower() == 'true'
        _use_namespaced_tf = LaunchConfiguration(
            'use_namespaced_tf').perform(context).lower()

        # Apply tf remapping only when the namespace is active AND the user
        # has not explicitly opted out with use_namespaced_tf:=false.
        apply_tf_remap = _use_namespace and (_use_namespaced_tf != 'false')
        active_tf_remaps = tf_remaps if apply_tf_remap else []

        return [GroupAction([
            PushRosNamespace(
                condition=IfCondition(use_namespace),
                namespace=namespace),

            Node(
                package='mola_launcher',
                executable='mola-cli',
                output='screen',
                remappings=active_tf_remaps,
                arguments=[mola_system_yaml_file],
                parameters=[{'use_sim_time': use_sim_time}],
                on_exit=Shutdown()
            ),

            Node(
                condition=IfCondition(use_rviz),
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                remappings=active_tf_remaps,
                parameters=[{'use_sim_time': use_sim_time}],
                arguments=[
                    '-d', [os.path.join(myDir, 'rviz2', 'lidar-odometry.rviz')]]
            ),

            # Optional standalone diagnostic_aggregator (see flag docs above).
            Node(
                condition=IfCondition(use_diagnostic_aggregator),
                package='diagnostic_aggregator',
                executable='aggregator_node',
                name='diagnostic_aggregator',
                parameters=[
                    os.path.join(
                        get_package_share_directory('mola_lidar_odometry'),
                        'config', 'diagnostics_aggregator.yaml'),
                    {'use_sim_time': use_sim_time},
                ],
            )
        ])]

    node_group = OpaqueFunction(function=make_node_group)

    return LaunchDescription([
        declare_namespace_cmd,
        declare_use_namespace_cmd,
        declare_use_namespaced_tf_cmd,
        declare_use_sim_time_cmd,
        enforce_planar_motion_arg,
        enforce_planar_motion_env_var,
        forward_ros_tf_odom_to_mola_arg,
        forward_ros_tf_odom_to_mola_env_var,
        odom_topic_name_arg,
        odom_topic_name_env_var,
        odom_sensor_label_arg,
        odom_sensor_label_env_var,
        generate_simplemap_arg,
        generate_simplemap_env_var,
        gnss_topic_name_arg,
        gps_topic_env_var,
        gpsmsg_topic_name_arg,
        gpsmsg_topic_env_var,
        ignore_imu_pose_from_tf_arg,
        ignore_imu_pose_from_tf_env_var,
        ignore_lidar_pose_from_tf_arg,
        ignore_lidar_pose_from_tf_env_var,
        imu_topic_name_arg,
        imu_topic_name_env_var,
        attitude_imu_topic_name_arg,
        attitude_imu_topic_env_var,
        camera_topic_name_arg,
        camera_topic_env_var,
        imu_qos_reliability_arg,
        imu_qos_reliability_env_var,
        imu_qos_depth_arg,
        imu_qos_depth_env_var,
        lidar_qos_reliability_arg,
        lidar_qos_reliability_env_var,
        lidar_qos_depth_arg,
        lidar_qos_depth_env_var,
        initial_localization_method_arg,
        initial_localization_method_env_var,
        initial_pose_arg,
        initial_pose_env_var,
        lidar_scan_validity_enable_env_var,
        lidar_scan_validity_minimum_point_count_arg,
        lidar_scan_validity_minimum_point_env_var,
        min_time_between_scans_arg,
        min_time_between_scans_env_var,
        adaptive_decimation_arg,
        adaptive_decimation_env_var,
        gyro_rotation_prior_arg,
        gyro_rotation_prior_env_var,
        lidar_topic_env_var,
        lidar_topic_name_arg,
        lidar_topic_type_arg,
        lidar_topic_type_env_var,
        use_imu_for_lio_arg,
        mola_deskew_method_arg,
        mola_deskew_method_env_var,
        mola_footprint_to_base_link_tf_arg,
        mola_footprint_to_base_link_tf_env_var,
        mola_initial_map_mm_file_arg,
        mola_initial_map_mm_file_env_var,
        mola_initial_map_sm_file_arg,
        mola_initial_map_sm_file_env_var,
        mola_lo_pipeline_arg,
        mola_lo_pipeline_env_var,
        mola_lo_reference_frame_arg,
        mola_lo_reference_frame_env_var,
        mola_bridge_odometry_frame_arg,
        mola_tf_estimated_odom_env_var,
        mola_se_reference_frame_arg,
        mola_tf_base_link_arg,
        mola_tf_base_link_env_var,
        mola_lo_publish_vehicle_frame_env_var,
        mola_tf_map_env_var,
        publish_localization_following_rep105_arg,
        publish_localization_following_rep105_env_var,
        start_active_arg,
        start_active_env_var,
        start_mapping_enabled_arg,
        start_mapping_enabled_env_var,
        min_nearby_poses_occupied_arg,
        min_nearby_poses_occupied_env_var,
        simplemap_min_nearby_poses_arg,
        simplemap_min_nearby_poses_env_var,
        use_mola_gui_arg,
        use_mola_gui_env_var,
        publish_local_map_arg,
        publish_local_map_env_var,
        use_rviz_arg,
        use_diagnostic_aggregator_arg,
        use_state_estimator_arg,
        localization_publish_tf_source_arg,
        OpaqueFunction(function=resolve_use_state_estimator),
        use_state_estimator_env_var,
        # Reject: (a) enabling the /tf pathway and a direct /odom subscription
        # at once, and (b) /tf pathway + smoother (would break tf2 tree).
        # Must run after use_state_estimator_arg is declared.
        OpaqueFunction(function=validate_odometry_sources),
        # Global search: vehicle motion from that odometry, if any.
        OpaqueFunction(function=resolve_global_search_motion_odometry),
        gnss_mode_arg,

        # Smoother Specific
        navstate_kinematic_model_arg,
        navstate_sliding_window_sec_arg,
        navstate_sigma_random_walk_linacc_arg,
        navstate_sigma_random_walk_angacc_arg,
        navstate_imu_gravity_alignment_sigma_arg,
        estimate_geo_reference_arg,
        smoother_env_vars,

        # Must run AFTER generate_simplemap_env_var, initial_localization_method_env_var,
        # and smoother_env_vars so the high-level gnss_mode overrides their low-level args.
        OpaqueFunction(function=resolve_gnss_mode),
        OpaqueFunction(function=lidar_poses_as_odometry),

        # Config YAML must come later
        state_estimator_config_yaml_arg,
        OpaqueFunction(function=resolve_state_estimator_config),

        localization_publish_tf_source_env_var,
        localization_publish_odom_source_env_var,
        # group
        node_group
    ])