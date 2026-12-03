# Odyssey (https://odyssey.uni-goettingen.de, arXiv 2512.14428): a car with
# an Ouster OS1-128 (10 Hz, 2048 columns, real per-point times) and an
# automotive MEMS RTK/INS whose 250 Hz IMU output is already expressed in the
# LiDAR frame. 12 routes x 3 runs: urban, rural and forest roads, highways,
# two tunnels and two indoor car parks. The reference trajectory comes from a
# separate navigation-grade INS and is not part of the bag.
#
# The dataset ships no ROS bags, only one file per sweep and text IMU logs.
# Convert a sequence to rosbag2 first, with these topics and frames:
# PointCloud2 /ouster/points (frame os_sensor, stamped at the sweep start,
# fields x y z intensity, uint32 per-point time "t" in ns since the stamp,
# ring), Imu /m300/imu (frame m300, angular rate and specific force only, no
# orientation) and /tf_static os_sensor -> m300 (identity). This profile takes
# the resulting rosbag2 directory or its .mcap file.
#
# base_link is the LiDAR, which is nominally the frame the reference
# trajectory is given in.

mola_lo_profile_usage() {
  echo "Error: An Odyssey rosbag2 directory (containing metadata.yaml) or .mcap file is required."
  echo "Usage: $0 /path/to/<sequence>_lio[/<sequence>_lio.mcap] [additional flags]"
}

mola_lo_profile_resolve() {
  local file=$1
  shift
  MOLA_LO_EXTRA_ARGS=("$@")

  : "${MOLA_LIDAR_TOPIC:=/ouster/points}"
  : "${MOLA_IMU_TOPIC:=/m300/imu}"
  : "${MOLA_TF_BASE_LINK:=os_sensor}"
  export MOLA_LIDAR_TOPIC MOLA_IMU_TOPIC MOLA_TF_BASE_LINK

  # True per-point times and an IMU in the LiDAR frame: de-skew from the IMU
  # and take the initial pitch and roll from the accelerometer.
  : "${MOLA_LO_INITIAL_LOCALIZATION_METHOD:=InitLocalization::PitchAndRollFromIMU}"
  : "${MOLA_DESKEW_METHOD:=MotionCompensationMethod::IMU}"
  export MOLA_LO_INITIAL_LOCALIZATION_METHOD MOLA_DESKEW_METHOD

  MOLA_INPUT_ROSBAG2="$file"
  export MOLA_INPUT_ROSBAG2

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_rosbag2.yaml
  MOLA_LO_CLI_INPUT=(--input-rosbag2 "$file")
}
