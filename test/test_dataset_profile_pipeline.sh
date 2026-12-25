#!/usr/bin/env bash
# Checks which odometry pipeline the wrappers run: the shipped default, or the
# one the caller picks. Needs no dataset: the choice is made before the profile
# looks at the input.
#
# Usage: test_dataset_profile_pipeline.sh <path to dataset-profile.sh>
set -uo pipefail

LIB=$1

FAILS=0
check() {
  local label=$1 expected=$2 got=$3
  if [ "$got" = "$expected" ]; then
    echo "ok   $label"
  else
    echo "FAIL $label: expected '$expected', got '$got'"
    FAILS=$((FAILS + 1))
  fi
}

# Runs one sequence of steps in a clean shell and prints the file name of the
# pipeline the wrappers would run. Each argument is "load", a VAR=value
# export, unset:VAR, or local:VAR=value for a variable the caller keeps to
# itself.
run() {
  env -i PATH="$PATH" HOME="$HOME" bash -c '
    source "$1"
    shift
    MOLA_LO_MODE=cli
    steps() {
      local step
      for step in "$@"; do
        case "$step" in
          load) mola_lo_load_profile fomo /dev/null/rosbag2.mcap >/dev/null 2>&1 ;;
          local:*) local "${step#local:}" ;;
          unset:*) unset "${step#unset:}" ;;
          *) export "${step?}" ;;
        esac
      done
      basename "$(mola_lo_pipeline_yaml)"
    }
    steps "$@"
  ' _ "$LIB" "$@"
}

DEFAULT=lidar3d-default.yaml
check "the shipped default" "$DEFAULT" "$(run load)"
check "legacy PIPELINE_YAML from the environment" a.yaml "$(run PIPELINE_YAML=/x/a.yaml load)"
check "MOLA_ODOMETRY_PIPELINE_YAML before the legacy name" explicit.yaml \
  "$(run PIPELINE_YAML=/x/a.yaml MOLA_ODOMETRY_PIPELINE_YAML=/x/explicit.yaml load)"
check "a caller's unexported PIPELINE_YAML is not a choice" "$DEFAULT" \
  "$(run local:PIPELINE_YAML=/x/a.yaml load)"
check "repeated load: a changed legacy value is followed" b.yaml \
  "$(run PIPELINE_YAML=/x/a.yaml load PIPELINE_YAML=/x/b.yaml load)"
check "repeated load: a removed legacy value is dropped" "$DEFAULT" \
  "$(run PIPELINE_YAML=/x/a.yaml load unset:PIPELINE_YAML load)"
check "repeated load: an explicit choice made after a load survives" explicit.yaml \
  "$(run PIPELINE_YAML=/x/a.yaml load MOLA_ODOMETRY_PIPELINE_YAML=/x/explicit.yaml unset:PIPELINE_YAML load)"

# Profiles that depart from the default. Prints the pipeline and the weight of the cells.
run_profile() {
  local profile=$1 input=$2
  shift 2
  env -i PATH="$PATH" HOME="$HOME" "$@" bash -c '
    source "$1"
    MOLA_LO_MODE=cli
    mola_lo_load_profile "$2" "$3" >/dev/null 2>&1
    echo "$(basename "$(mola_lo_pipeline_yaml)") $(printenv MOLA_CELLS_GAUSSIAN_WEIGHT MOLA_CELLS_PAIRS_REF | paste -sd" ")"
  ' _ "$LIB" "$profile" "$input"
}
POINTS=lidar3d-gicp.yaml
check "kitti: the point map" "$POINTS " "$(run_profile kitti 00)"
check "kitti: the caller's choice first" "a.yaml " \
  "$(run_profile kitti 00 MOLA_ODOMETRY_PIPELINE_YAML=/x/a.yaml)"
check "kitti: the caller's legacy choice first" "a.yaml " "$(run_profile kitti 00 PIPELINE_YAML=/x/a.yaml)"
check "kitti, twice: a legacy choice made after the first load" a.yaml "$(env -i PATH="$PATH" HOME="$HOME" bash -c '
  source "$1"
  MOLA_LO_MODE=cli
  mola_lo_load_profile kitti 00 >/dev/null 2>&1
  export PIPELINE_YAML=/x/a.yaml
  mola_lo_load_profile kitti 00 >/dev/null 2>&1
  basename "$(mola_lo_pipeline_yaml)"
' _ "$LIB")"
check "kitti360: the point map" "$POINTS " "$(run_profile kitti360 00)"
check "paris-luco: the point map" "$POINTS " "$(run_profile paris-luco "")"
check "rawlog: the point map" "$POINTS " "$(run_profile rawlog /dev/null/a.rawlog)"
STRONG="$DEFAULT 1 3000"
PROFILE_DIR=$(mktemp -d)
mkdir -p "$PROFILE_DIR/seq/raw/ros2bag/part_0"
touch "$PROFILE_DIR/seq/raw/ros2bag/part_0/metadata.yaml" "$PROFILE_DIR/seq_lio.bag" \
  "$PROFILE_DIR/seq_os1_64.bag" "$PROFILE_DIR/seq_vn200.bag" "$PROFILE_DIR/a.osf"
check "botanicgarden: more weight for the cells" "$STRONG" \
  "$(run_profile botanicgarden /dev/null/a.bag)"
check "botanicgarden: the caller's choice first" "$DEFAULT 0.5 3000" \
  "$(run_profile botanicgarden /dev/null/a.bag MOLA_CELLS_GAUSSIAN_WEIGHT=0.5)"
check "oxford-spires: more weight for the cells" "$STRONG" "$(run_profile oxford-spires "$PROFILE_DIR/seq")"
check "vbr: more weight for the cells" "$STRONG" "$(run_profile vbr "$PROFILE_DIR/seq_lio.bag")"
check "mcd: more weight for the cells" "$STRONG" "$(run_profile mcd "$PROFILE_DIR/seq_os1_64.bag")"
check "ouster: the default" "$DEFAULT " "$(run_profile ouster "$PROFILE_DIR/a.osf")"
check "ouster rev8: the default" "$DEFAULT " \
  "$(run_profile ouster "$PROFILE_DIR/a.osf" OUSTER_VARIANT=rev8)"
check "the weight of a profile does not stay for the next one" "$DEFAULT " \
  "$(env -i PATH="$PATH" HOME="$HOME" bash -c '
    source "$1"
    MOLA_LO_MODE=cli
    mola_lo_load_profile botanicgarden /dev/null/a.bag >/dev/null 2>&1
    mola_lo_load_profile fomo /dev/null/a.mcap >/dev/null 2>&1
    echo "$(basename "$(mola_lo_pipeline_yaml)") ${MOLA_CELLS_GAUSSIAN_WEIGHT:-}"
  ' _ "$LIB")"
check "ouster rev8: its own settings, only for itself" "0.0065 keyframes 0.2|" \
  "$(env -i PATH="$PATH" HOME="$HOME" OUSTER_VARIANT=rev8 bash -c '
    source "$1"
    MOLA_LO_MODE=cli
    show() { printenv OUSTER_IMU_DELAY MOLA_CELLS_FEED MOLA_MINIMUM_ICP_QUALITY | paste -sd " "; }
    mola_lo_load_profile ouster "$2" >/dev/null 2>&1
    first=$(show)
    unset OUSTER_VARIANT
    mola_lo_load_profile ouster "$2" >/dev/null 2>&1
    echo "$first|$(show)"
  ' _ "$LIB" "$PROFILE_DIR/a.osf")"
check "ntu-viral: the quality for the point map does not stay for the dual map" "0.40|$DEFAULT|" \
  "$(env -i PATH="$PATH" HOME="$HOME" bash -c '
    source "$1"
    MOLA_LO_MODE=cli
    export PIPELINE_YAML=/x/lidar3d-gicp.yaml
    mola_lo_load_profile ntu-viral /dev/null/a.bag >/dev/null 2>&1
    first=${MOLA_MINIMUM_ICP_QUALITY:-}
    unset PIPELINE_YAML
    mola_lo_load_profile ntu-viral /dev/null/a.bag >/dev/null 2>&1
    echo "$first|$(basename "$(mola_lo_pipeline_yaml)")|${MOLA_MINIMUM_ICP_QUALITY:-}"
  ' _ "$LIB")"
rm -rf "$PROFILE_DIR"

# MCD input parsing: the bags come first, then every other argument is
# forwarded as is, even an option value that ends in .bag.
MCD_DIR=$(mktemp -d)
trap 'rm -rf "$MCD_DIR"' EXIT
touch "$MCD_DIR/seq_os1_64.bag" "$MCD_DIR/seq_vn200.bag"
mcd_args() {
  env -i PATH="$PATH" HOME="$HOME" MOLA_LO_SKIP_STATE_ESTIMATOR=1 bash -c '
    source "$1"
    shift
    MOLA_LO_MODE=cli
    mola_lo_load_profile mcd "$@" >/dev/null 2>&1
    echo "${MOLA_LO_BAGS_JOINED##*/}|${MOLA_LO_EXTRA_ARGS[*]}"
  ' _ "$LIB" "$@"
}
check "mcd: IMU bag found, option value ending in .bag forwarded" \
  "seq_vn200.bag|--output-tum-path result.bag" \
  "$(mcd_args "$MCD_DIR/seq_os1_64.bag" --output-tum-path result.bag)"
check "mcd: both bags given, then options" \
  "seq_vn200.bag|--foo" \
  "$(mcd_args "$MCD_DIR/seq_os1_64.bag" "$MCD_DIR/seq_vn200.bag" --foo)"

exit "$FAILS"
