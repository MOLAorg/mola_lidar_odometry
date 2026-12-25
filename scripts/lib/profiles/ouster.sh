# Ouster sensors via mola_input_ouster (no ROS required): a live sensor, or a
# PCAP/OSF recording. Not a published dataset, so there is nothing to resolve
# on disk; the input is selected by environment variable, or an .osf recording
# is given as the first argument. There is no offline-CLI counterpart
# (mola_input_ouster is not an OfflineDatasetSource).
#
# OUSTER_VARIANT=rev8 (what mola-lo-gui-ouster-rev8 sets) adds the LIO defaults
# for Rev8 high-resolution sensors, see mola_lo_ouster_rev8_defaults().

MOLA_LO_PROFILE_NO_ARGS=1

mola_lo_profile_usage() {
  echo "Error: no input source specified."
  echo ""
  echo "Pass an .osf recording as the first argument, or set one of:"
  echo "  OUSTER_HOSTNAME=<hostname>              for a live sensor"
  echo "  OUSTER_PCAP=<file> OUSTER_META=<json>   for PCAP replay"
  echo "  OUSTER_OSF=<file>                       for OSF replay"
  echo ""
  echo "Common optional variables:"
  echo "  MOLA_LIDAR_NAME    Sensor label (default: lidar)"
  echo "  MOLA_IMU_NAME      IMU label (default: imu)"
  echo "  MOLA_TIME_WARP     Replay speed multiplier (default: 1.0) [PCAP/OSF]"
  echo "  OUSTER_LIDAR_MODE  Resolution/rate (default: MODE_1024x10) [live]"
  echo "  OUSTER_DECIMATE_COLUMNS / OUSTER_DECIMATE_ROWS"
  echo "                     Keep every N-th column / row of each scan (default: 1)"
  echo "  SENSOR_POSE_{X,Y,Z,YAW,PITCH,ROLL}  Mounting pose on vehicle (default: 0)"
}

# Rev8 sensors deliver far more than LiDAR odometry needs: 4096x256 at 5 Hz
# (~290k valid points per scan) plus a 2560 Hz IMU. Measured on such a sensor,
# replayed in real time with the GUI on a 16-core desktop:
#   - OUSTER_DECIMATE_COLUMNS=4 (4096 -> 1024 columns): full scans keep the GUI
#     at ~35 fps with 56 ms stalls, and LO at 165 ms/scan (250 ms max) for a
#     200 ms period, dropping ~3% of scans. Decimated, the GUI holds 60 fps,
#     LO takes ~60 ms/scan (100 ms max) and drops nothing, while the trajectory
#     stays within run-to-run noise of a lossless full-resolution run. For a
#     2048-column mode, use 2 to get the same 1024 columns.
#   - IMU de-skew and initial pitch/roll from the IMU: this is a LIO launcher.
#   - mola::IncrementalPointCloud local map: on fast, long-range motion (a
#     drone flight) it rejected ~32% of scans versus ~87% for the keyframe map.
#   - Inertial propagation in the state estimator
#     (MOLA_NAVSTATE_IMU_PROPAGATION=true): the ICP initial guess comes from
#     the gyroscope and accelerometer instead of a constant twist, and keeps
#     coming across a few rejected scans. With a constant twist, fast drone
#     flights were mispredicted: 60-95% of registrations hit the ICP iteration
#     cap unconverged, which showed up as along-track jitter, and one bad scan
#     froze the pose until tracking was lost.
#     Along the direction of flight the scan geometry carries ~100x less
#     information than across it, yet the thousands of pairings still outweigh
#     the prediction there; MOLA_ICP_PRIOR_WEIGHT=30 lets the (now good)
#     prediction hold that direction. Validated with ground truth on Oxford
#     Spires (APE 0.065 -> 0.062 m and 0.312 -> 0.268 m, simple estimator);
#     with the constant-twist prediction, strong priors broke tracking instead.
#     Over six Rev8 recordings (4 drone, 2 car; one drone flight held out from
#     tuning), this and a lower acceptance threshold took the drone flights from
#     losing track (85% of scans rejected on the held-out one) to 0.4-7% rejected
#     over the whole flight, cut drone jitter (scan-to-scan velocity change vs.
#     the accelerometer) up to 12x, and left the easy car recordings unchanged.
#   - The dual map of the default pipeline, against the point map alone, on fast
#     drone flights: a third to a half of the error at closed loops, half of it at
#     landing. It still leaves a few scans off, up to a bit over 1 m, where the
#     drone turns abruptly, which the point map does not.
#   - MOLA_CELLS_FEED=keyframes: with the cells fed between keyframes too, the
#     default elsewhere, one flight landed 1.3 to 1.5 m off instead of 0.9 to
#     1.1 m, most of it in height (three starts of each).
#   - MOLA_MINIMUM_ICP_QUALITY=0.2: ICP quality is the fraction of points that
#     found a pairing, i.e. scan-to-map overlap. With a narrow azimuth window,
#     a correct registration right after a fast rotation overlaps a young map
#     by little, 21 % in the hardest turn; refusing it loses the odometry, since
#     rejected scans never extend the map. The start asks for more, see
#     MOLA_MINIMUM_ICP_QUALITY_AT_START.
#   - OUSTER_IMU_DELAY=0.0065: the gyroscope of these sensors is 5 to 6.8 ms late
#     with respect to the points, in five recordings of six (the other one hardly
#     turns). Where the rate changes abruptly, that bends the de-skewed scan by
#     over a third of a degree.
#   - GUI colors from the per-point RGB of "-RGB" models, for the live clouds,
#     the local map and the sensor preview. Set OUSTER_GUI_COLOR_BY_RGB=false
#     for sensors without RGB, to get the intensity colormaps back.
# Whether the installed simple state estimator supports inertial propagation.
# Older builds silently ignore the parameter, and the strong ICP prior below
# would then pin a constant-twist prediction, which breaks fast motion.
mola_lo_simple_estimator_has_imu_propagation() {
  local IFS=:
  local p
  for p in ${AMENT_PREFIX_PATH:-} ${CMAKE_PREFIX_PATH:-}; do
    local f
    for f in "$p/include/mola_state_estimation_simple/Parameters.h" \
      "$p/include/mola_state_estimation_simple/mola_state_estimation_simple/Parameters.h"; do
      if [ -f "$f" ]; then
        grep -q imu_propagation "$f"
        return
      fi
    done
  done
  return 1
}

mola_lo_ouster_rev8_defaults() {
  : "${OUSTER_DECIMATE_COLUMNS:=4}"
  : "${MOLA_DESKEW_METHOD:=MotionCompensationMethod::IMU}"
  : "${MOLA_LO_INITIAL_LOCALIZATION_METHOD:=InitLocalization::PitchAndRollFromIMU}"
  : "${MOLA_LOCALMAP_CLASS:=mola::IncrementalPointCloud}"
  : "${OUSTER_IMU_DELAY:=0.0065}"
  : "${MOLA_CELLS_FEED:=keyframes}"
  : "${MOLA_MINIMUM_ICP_QUALITY:=0.2}"
  : "${MOLA_NAVSTATE_IMU_PROPAGATION:=true}"
  if [ "$MOLA_NAVSTATE_IMU_PROPAGATION" = true ]; then
    if mola_lo_simple_estimator_has_imu_propagation; then
      : "${MOLA_ICP_PRIOR_WEIGHT:=30}"
    else
      echo "Warning: the installed mola_state_estimation_simple has no inertial propagation" \
        "(MOLA_NAVSTATE_IMU_PROPAGATION is ignored): fast motion, e.g. drones, will be" \
        "tracked poorly. Update mola_state_estimation." >&2
    fi
  fi
  export OUSTER_DECIMATE_COLUMNS OUSTER_IMU_DELAY MOLA_CELLS_FEED MOLA_DESKEW_METHOD MOLA_LO_INITIAL_LOCALIZATION_METHOD \
    MOLA_LOCALMAP_CLASS MOLA_MINIMUM_ICP_QUALITY MOLA_NAVSTATE_IMU_PROPAGATION \
    MOLA_ICP_PRIOR_WEIGHT

  if [ "${OUSTER_GUI_COLOR_BY_RGB:-true}" = true ]; then
    : "${MOLA_GUI_LAST_CLOUDS_COLOR_FIELD:=rgb}"
    : "${MOLA_GUI_CURRENT_CLOUD_COLOR_FIELD:=rgb}"
    : "${MOLA_GUI_LOCAL_MAP_COLOR_BY_COORDINATE:=rgb}"
    : "${MOLA_GUI_PREVIEW_COLOR_FROM_Z:=false}"
    export MOLA_GUI_LAST_CLOUDS_COLOR_FIELD MOLA_GUI_CURRENT_CLOUD_COLOR_FIELD \
      MOLA_GUI_LOCAL_MAP_COLOR_BY_COORDINATE MOLA_GUI_PREVIEW_COLOR_FROM_Z
  fi
}

mola_lo_profile_resolve() {
  if [ "$#" -gt 0 ] && [[ "$1" == *.osf ]]; then
    if [ ! -f "$1" ]; then
      echo "Error: OSF file not found: '$1'" >&2
      return 1
    fi
    export OUSTER_OSF="$1"
    shift
  fi
  MOLA_LO_EXTRA_ARGS=("$@")

  if [ -z "${OUSTER_HOSTNAME:-}" ] && [ -z "${OUSTER_PCAP:-}" ] && [ -z "${OUSTER_OSF:-}" ]; then
    mola_lo_profile_usage
    return 1
  fi

  case "${OUSTER_VARIANT:-}" in
    "") ;;
    rev8) mola_lo_ouster_rev8_defaults ;;
    *)
      echo "Error: unknown OUSTER_VARIANT='${OUSTER_VARIANT}' (known: rev8)" >&2
      return 1
      ;;
  esac

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_ouster.yaml
}
