# KITTI-360 (https://www.cvlibs.net/datasets/kitti-360/): a car with a
# Velodyne HDL-64E driving through Karlsruhe, from the authors of the KITTI
# odometry benchmark, with longer sequences.
#
# Read by mola_input_kitti360_dataset from KITTI360_BASE_DIR: a sequence name,
# no topics or bags.

mola_lo_profile_usage() {
  echo "Error: A KITTI-360 sequence name is required."
  echo "Usage: $0 <KITTI360_SEQ> [additional flags]"
  echo "With <KITTI360_SEQ> 00, 03, 04, ..., or test_0, test_1, ..."
  echo ""
  echo "The dataset location is taken from \$KITTI360_BASE_DIR."
}

mola_lo_profile_resolve() {
  local seq=$1
  shift
  MOLA_LO_EXTRA_ARGS=("$@")

  KITTI_SEQ="$seq"
  export KITTI_SEQ

  # As in KITTI, the same sensor and kind of drive:
  mola_lo_use_point_map

  # Smoother-only: without a gyroscope, predict with the velocity of the last poses
  # where it has been more accurate. A car that turns while some scans are missed is
  # then not predicted in the wrong place. Ignored by older smoothers.
  mola_lo_profile_settings MOLA_NAVSTATE_TWIST_FROM_POSES=true

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_kitti360.yaml
  MOLA_LO_CLI_INPUT=(--input-kitti360-seq "$seq")
}
