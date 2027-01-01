# KITTI-360 (https://www.cvlibs.net/datasets/kitti-360/): a car with a
# Velodyne HDL-64E driving through Karlsruhe, from the authors of the KITTI
# odometry benchmark, with longer sequences.
#
# Read by mola_input_kitti360_dataset from KITTI360_DATASET: a sequence name,
# no topics or bags.

mola_lo_profile_usage() {
  echo "Error: A KITTI-360 sequence name is required."
  echo "Usage: $0 <KITTI360_SEQ> [additional flags]"
  echo "With <KITTI360_SEQ> 00, 03, 04, ..., or test_0, test_1, ..."
  echo ""
  echo "The dataset location is taken from \$KITTI360_DATASET."
}

mola_lo_profile_resolve() {
  local seq=$1
  shift
  MOLA_LO_EXTRA_ARGS=("$@")

  KITTI_SEQ="$seq"
  export KITTI_SEQ

  # The dual map of the default pipeline, with the decimation and the planarity
  # gate of the KITTI profile (the same sensor). Relative translation error, mean
  # of three starts; the last 3 drives were not used to choose them:
  #
  #                            0003   0004   0007   0005   0006   0010
  #   point map, no tuning    0.450  0.504  1.025  0.326  0.389  0.653 %
  #   these settings          0.246  0.417  0.315  0.318  0.322  0.571 %
  #
  # Unlike in KITTI, the absolute error is lower too, except in 0005. The time
  # per scan is about 1.8 times higher: for a slow computer, select the point map
  # with MOLA_ODOMETRY_PIPELINE_YAML.
  mola_lo_profile_settings \
    MOLA_CLOUD_DECIMATION_VOXEL_SIZE_MAP=0.45 \
    MOLA_CLOUD_DECIMATION_VOXEL_SIZE_ICP=0.45 \
    MOLA_VOXEL_STRIDE_MAP=1 \
    MOLA_VOXEL_STRIDE_ICP=2 \
    MOLA_LOCALMAP_K_CORRESPONDENCES_FOR_COV=10 \
    MOLA_LOCALMAP_MAX_PLANE_DEV_FOR_COV=0.20

  # Smoother-only: without a gyroscope, predict with the velocity of the last poses
  # where it has been more accurate. A car that turns while some scans are missed is
  # then not predicted in the wrong place. Ignored by older smoothers.
  # With the dual map, the smoother can lose the track without it.
  mola_lo_profile_settings MOLA_NAVSTATE_TWIST_FROM_POSES=true

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_kitti360.yaml
  MOLA_LO_CLI_INPUT=(--input-kitti360-seq "$seq")
}
