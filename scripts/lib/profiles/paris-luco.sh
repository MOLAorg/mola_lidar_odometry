# Paris-LuCo (the ParisLuco128 sequence used by CT-ICP and others).
#
# Read by mola_input_paris_luco_dataset from PARIS_LUCO_BASE_DIR: a single
# sequence, so there is nothing to select.

MOLA_LO_PROFILE_NO_ARGS=1

mola_lo_profile_usage() {
  echo "Usage: $0 [additional flags]"
  echo ""
  echo "Paris-LuCo publishes a single sequence, so no sequence argument is"
  echo "needed. The dataset location is taken from \$PARIS_LUCO_BASE_DIR."
}

mola_lo_profile_resolve() {
  MOLA_LO_EXTRA_ARGS=("$@")

  # Absolute error over the sequence, three starts of each: 5.9 m with the
  # point map, 7.8 m with the dual one. The latter is better in plan (1.5 m
  # against 3.5 m) and worse in height (7.5 m against 4.8 m).
  mola_lo_use_point_map

  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_paris_luco.yaml
  MOLA_LO_CLI_INPUT=(--input-paris-luco)
}
