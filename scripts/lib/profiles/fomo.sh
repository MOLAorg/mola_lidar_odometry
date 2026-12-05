# FoMo (https://fomo.norlab.ulaval.ca): a year of repeated drives of one
# off-road vehicle in a boreal forest, with six routes and twelve deployments
# that span bare ground, over a meter of snow, summer vegetation and night.
#
# The dataset ships no ROS bags, only one file per scan and CSV IMUs. Convert
# a trajectory to rosbag2 first, with these topics and frames: PointCloud2
# /robosense/points (frame robosense, float64 per-point time "t" in seconds
# relative to the scan start), Imu /vectornav/imu and /xsens/imu, and the
# robosense -> IMU transforms in /tf_static. This profile takes the
# resulting rosbag2 directory.
#
# The bag carries the 128-channel RoboSense lidar (/robosense/points, true
# per-point timestamps, not motion compensated) and the VectorNav IMU
# (/vectornav/imu, 200 Hz). The Xsens IMU is also recorded, as /xsens/imu.
# The static transforms from the lidar to both IMUs are in /tf_static.
#
# base_link is the lidar. De-skew uses the IMU by default. The reference
# trajectory is a GNSS position only, fused from three receivers, so scoring
# needs the xyz-only metrics.

mola_lo_profile_usage() {
  echo "Error: A FoMo rosbag2 directory (containing metadata.yaml) or .mcap file is required."
  echo "Usage: $0 /path/to/<trajectory>/rosbag2[/file.mcap] [additional flags]"
  echo ""
  echo "Optional environment variables:"
  echo "  MOLA_IMU_TOPIC   IMU topic (default: '/vectornav/imu'; '/xsens/imu' is the other)"
  echo "  MOLA_DESKEW_METHOD  default MotionCompensationMethod::IMU"
}

mola_lo_profile_resolve() {
  local file=$1
  shift
  MOLA_LO_EXTRA_ARGS=("$@")

  : "${MOLA_LIDAR_TOPIC:=/robosense/points}"
  : "${MOLA_IMU_TOPIC:=/vectornav/imu}"
  : "${MOLA_TF_BASE_LINK:=robosense}"
  export MOLA_LIDAR_TOPIC MOLA_IMU_TOPIC MOLA_TF_BASE_LINK

  # The lidar has true per-point times, so de-skew from the IMU. On the
  # shortest route in all twelve deployments this matches the linear default
  # (mean APE 0.119 m against 0.124 m), within the noise of the GNSS reference.
  : "${MOLA_DESKEW_METHOD:=MotionCompensationMethod::IMU}"
  export MOLA_DESKEW_METHOD

  # Map: besides the point map, a map of per-voxel surface statistics
  # (lidar3d-gicp-dual-cells.yaml). GICP keeps registering its points against
  # the point map, and a second matcher pairs one point per 1 m voxel (the one
  # closest to the average of 0.25 m representatives) with the planar cells
  # around it. The cells are fed from that same 0.25 m layer, also between
  # keyframes, and a point whose own cell is not active stays unpaired
  # instead of falling back to a neighbor cell. Feeding the cells from a
  # sparser layer leaves keypoints in cells that never form, and the first
  # scans are refused.
  # Measured on four red-route deployments against the single point map: APE
  # geomean 0.73x (4/4 better). MOLA_MAP_MODE=default restores the single
  # point map pipeline.
  : "${MOLA_MAP_MODE:=dual-cells}"
  export MOLA_MAP_MODE
  if [ "$MOLA_MAP_MODE" = "dual-cells" ]; then
    # With MOLA_MAP_MODE=dual-cells: the dual pipeline and its cell options.
    : "${MOLA_ODOMETRY_PIPELINE_YAML:=$MOLA_LO_PIPELINES_DIR/lidar3d-gicp-dual-cells.yaml}"
    : "${MOLA_CELLS_FEED:=between}"
    : "${MOLA_CELLS_NEIGHBOR_FALLBACK:=false}"
    : "${MOLA_CELLS_SCAN_SIDE:=keypoints}"
    export MOLA_ODOMETRY_PIPELINE_YAML MOLA_CELLS_FEED MOLA_CELLS_NEIGHBOR_FALLBACK
    export MOLA_CELLS_SCAN_SIDE
    if [ "$MOLA_CELLS_SCAN_SIDE" = "keypoints" ]; then
      # Only the keypoints scan side builds this 0.25 m layer; the other scan
      # sides keep the pipeline's own map input.
      : "${MOLA_CELLS_MAP_INPUT_LAYER:=cells_keypoints_fine}"
      export MOLA_CELLS_MAP_INPUT_LAYER
    fi
    # GICP keeps the previous layer here: the cell matcher draws its own
    # keypoints, which is the measured setup.
    MOLA_ICP_POINTS=${MOLA_ICP_POINTS:-default}
  fi

  # Registered points: one per 1 m voxel, the one closest to the average of
  # the voxel's points, instead of the pipeline's first point of each 0.10 m
  # voxel in the sensor's order up to a 3000-point budget. That first point
  # sits where the sweep enters the voxel, a biased sample. Measured on four
  # deployments of the red route: APE geomean 0.87x, better on all four. The
  # map stage keeps the pipeline defaults. The point count is only a floor:
  # every occupied voxel gives one. MOLA_ICP_POINTS=default restores the
  # pipeline's own ICP layer, which is the profile default with
  # MOLA_MAP_MODE=dual-cells.
  : "${MOLA_ICP_POINTS:=keypoints}"
  export MOLA_ICP_POINTS
  if [ "$MOLA_ICP_POINTS" = "keypoints" ]; then
    # With MOLA_ICP_POINTS=keypoints: one point per 1 m voxel, closest to the
    # voxel average.
    : "${MOLA_CLOUD_DECIMATION_VOXEL_SIZE_ICP:=1.0}"
    : "${MOLA_VOXEL_STRIDE_ICP:=1}"
    : "${MOLA_DECIMATED_POINTS_ICP:=1}"
    : "${MOLA_DECIMATE_METHOD_ICP:=DecimateMethod::ClosestToAverage}"
    export MOLA_CLOUD_DECIMATION_VOXEL_SIZE_ICP MOLA_VOXEL_STRIDE_ICP
    export MOLA_DECIMATED_POINTS_ICP MOLA_DECIMATE_METHOD_ICP
  fi

  MOLA_INPUT_ROSBAG2="$file"
  export MOLA_INPUT_ROSBAG2

  # Interactive runs show the front camera, for visualization only, when the
  # bag was converted with its frames (a /zedx_left/image/compressed topic).
  # The bag may be given as its directory or as a single .mcap file, whose
  # metadata.yaml sits next to it. The offline CLI never reads it.
  local bag_dir=$file
  if [ ! -d "$bag_dir" ]; then
    bag_dir=$(dirname -- "$file")
  fi
  if [ "$MOLA_LO_MODE" = "gui" ] && grep -qs "/zedx_left/image/compressed" "$bag_dir/metadata.yaml"; then
    : "${MOLA_CAMERA_TOPIC:=/zedx_left/image/compressed}"
    : "${MOLA_CAMERA_PREVIEW:=true}"
    export MOLA_CAMERA_TOPIC MOLA_CAMERA_PREVIEW
  fi

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_rosbag2.yaml
  MOLA_LO_CLI_INPUT=(--input-rosbag2 "$file")
}
