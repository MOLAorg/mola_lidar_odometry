# KITTI raw recordings (https://www.cvlibs.net/datasets/kitti/raw_data.php): the
# drives that the KITTI odometry benchmark comes from, with the scans as the
# Velodyne HDL-64E measured them, and the 100 Hz IMU of the GPS/INS unit. The
# scans of the benchmark (profile "kitti") are already motion-compensated and
# come without an IMU.
#
# The dataset ships no ROS bags. Convert the unsynced drives ("*_extract.zip",
# the only ones with the IMU at 100 Hz) to rosbag2 first, with
# mola-kitti-raw-to-rosbag2, which writes one directory per sequence of the
# benchmark or per drive. The drive of sequence 03 is not in the raw release.
#
# base_link is the LiDAR. An optional "gt.tum" next to the bag, with the poses
# of the LiDAR, is drawn by the GUI.

mola_lo_profile_usage() {
  echo "Error: A KITTI sequence number or a rosbag2 of a KITTI raw drive is required."
  echo "Usage: $0 <KITTI_SEQ> [additional flags]"
  echo "       $0 /path/to/<rosbag2 directory or .mcap file> [additional flags]"
  echo "With <KITTI_SEQ> 00, 01, 02, 04, ..., 10: the rosbag2 directory \$KITTI_RAW_BASE_DIR/<KITTI_SEQ>"
  echo ""
  echo "To make the rosbag2 from the files of the dataset, see: mola-kitti-raw-to-rosbag2 --help"
  echo ""
  echo "Optional environment variables:"
  echo "  KITTI_RAW_IMU   'on' (default) or 'off': LiDAR only, as in the odometry benchmark."
}

mola_lo_profile_resolve() {
  local input=$1
  shift
  MOLA_LO_EXTRA_ARGS=("$@")

  if [[ "$input" =~ ^[0-9][0-9]$ ]]; then
    if [ -z "${KITTI_RAW_BASE_DIR:-}" ]; then
      echo "Error: set KITTI_RAW_BASE_DIR to the directory with the converted sequences, or give the path of a rosbag2." >&2
      return 1
    fi
    input="${KITTI_RAW_BASE_DIR%/}/$input"
  fi
  if [ ! -e "$input" ]; then
    echo "Error: '$input' does not exist." >&2
    return 1
  fi

  local bag_dir=$input
  if [ ! -d "$bag_dir" ]; then
    bag_dir=$(dirname -- "$input")
  fi
  if [ -z "${MOLA_GROUND_TRUTH_TUM_FILE:-}" ] && [ -f "$bag_dir/gt.tum" ]; then
    MOLA_GROUND_TRUTH_TUM_FILE="$bag_dir/gt.tum"
    export MOLA_GROUND_TRUTH_TUM_FILE
  fi

  : "${MOLA_LIDAR_TOPIC:=/velodyne_points}"
  : "${MOLA_TF_BASE_LINK:=velodyne}"
  export MOLA_LIDAR_TOPIC MOLA_TF_BASE_LINK

  # The elevation correction that the readers of the KITTI and KITTI-360
  # datasets apply by default to this sensor. Points in a bag are as recorded.
  # Without it, the relative translation error of 04, 07 and 10 is 1.2 % instead
  # of 0.4 %, LiDAR only.
  : "${MOLA_RAY_CORRECTION_ELEVATION:=0.205}"
  export MOLA_RAY_CORRECTION_ELEVATION

  # The shipped pipeline and state estimator, with or without the IMU. Over 00-10
  # without 03 nor 08 (whose ground truth has a bad stretch), one run of each:
  #
  #                                      translation %   deg/100 m   absolute, m
  #   with the IMU                           0.445         0.112        2.10
  #   with the IMU, smoother                 0.443         0.114        2.19
  #   LiDAR only                             0.463         0.126        2.01
  #   LiDAR only, voxels of "kitti"          0.461         0.124        2.03
  #   LiDAR only, map and voxels of "kitti"  0.483         0.134        2.56
  #
  # The IMU lowers the relative errors. Nothing else tried here is a gain, so
  # the settings of the profile "kitti" are not inherited.
  : "${KITTI_RAW_IMU:=on}"
  case "$KITTI_RAW_IMU" in
    on)
      : "${MOLA_IMU_TOPIC:=/imu/data}"
      : "${MOLA_DESKEW_METHOD:=MotionCompensationMethod::IMU}"
      : "${MOLA_LO_INITIAL_LOCALIZATION_METHOD:=InitLocalization::PitchAndRollFromIMU}"
      export MOLA_DESKEW_METHOD MOLA_LO_INITIAL_LOCALIZATION_METHOD

      # If the IMU messages have an orientation, it is that of the GPS/INS, that
      # is, the ground truth: it is neither used to level the start nor fused by
      # the smoother.
      : "${MOLA_LO_INITIAL_IMU_USE_ORIENTATION:=false}"
      : "${MOLA_IMU_ATTITUDE_SIGMA:=0}"
      export MOLA_LO_INITIAL_IMU_USE_ORIENTATION MOLA_IMU_ATTITUDE_SIGMA

      # The recordings start with the car moving, so waiting for a still
      # accelerometer would only drop the first 3 s of scans. Take the short
      # window before the first scan as it is: the start is leveled again after
      # the first seconds if that was not good enough.
      : "${MOLA_LO_INITIAL_IMU_WINDOW:=0.3}"
      : "${MOLA_LO_INITIAL_IMU_DISPERSION_TIMEOUT:=0.3}"
      export MOLA_LO_INITIAL_IMU_WINDOW MOLA_LO_INITIAL_IMU_DISPERSION_TIMEOUT
      ;;
    off)
      # An empty topic: the IMU of the bag is not read.
      MOLA_IMU_TOPIC=""
      ;;
    *)
      echo "Error: KITTI_RAW_IMU must be 'on' or 'off', got '$KITTI_RAW_IMU'." >&2
      return 1
      ;;
  esac
  export KITTI_RAW_IMU MOLA_IMU_TOPIC

  MOLA_INPUT_ROSBAG2="$input"
  export MOLA_INPUT_ROSBAG2

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_rosbag2.yaml
  MOLA_LO_CLI_INPUT=(--input-rosbag2 "$input")
}
