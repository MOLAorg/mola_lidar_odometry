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
check "kitti360: the default" "$DEFAULT " "$(run_profile kitti360 00)"
check "kitti360: the caller's choice first" "$POINTS " \
  "$(run_profile kitti360 00 MOLA_ODOMETRY_PIPELINE_YAML=/x/$POINTS)"
check "paris-luco: the point map" "$POINTS " "$(run_profile paris-luco "")"
check "rawlog: the point map" "$POINTS " "$(run_profile rawlog /dev/null/a.rawlog)"
check "rawlog with an IMU: the default" "$DEFAULT " \
  "$(run_profile rawlog /dev/null/a.rawlog MOLA_IMU_NAME=imu)"
check "kitti: velocity from the poses for the smoother, only for itself" "true|" \
  "$(env -i PATH="$PATH" HOME="$HOME" bash -c '
    source "$1"
    MOLA_LO_MODE=cli
    mola_lo_load_profile kitti 00 >/dev/null 2>&1
    first=${MOLA_NAVSTATE_TWIST_FROM_POSES:-}
    mola_lo_load_profile rawlog /dev/null/a.rawlog >/dev/null 2>&1
    echo "$first|${MOLA_NAVSTATE_TWIST_FROM_POSES:-}"
  ' _ "$LIB")"
STRONG="$DEFAULT 1 3000"
PROFILE_DIR=$(mktemp -d)
mkdir -p "$PROFILE_DIR/seq/raw/ros2bag/part_0"
touch "$PROFILE_DIR/seq/raw/ros2bag/part_0/metadata.yaml" "$PROFILE_DIR/seq_lio.bag" \
  "$PROFILE_DIR/seq_os1_64.bag" "$PROFILE_DIR/seq_vn200.bag" "$PROFILE_DIR/a.osf"
# The settings tuned for a dataset, only if asked for. Otherwise, those of the pipeline:
for args in "botanicgarden /dev/null/a.bag" "oxford-spires $PROFILE_DIR/seq" "vbr $PROFILE_DIR/seq_lio.bag" \
  "mcd $PROFILE_DIR/seq_os1_64.bag"; do
  read -r profile input <<<"$args"
  check "$profile: the default" "$DEFAULT " "$(run_profile "$profile" "$input")"
  check "$profile, tuned: more weight for the cells" "$STRONG" "$(run_profile "$profile" "$input" MOLA_LO_TUNED=1)"
done
check "botanicgarden, tuned: the caller's choice first" "$DEFAULT 0.5 3000" \
  "$(run_profile botanicgarden /dev/null/a.bag MOLA_LO_TUNED=1 MOLA_CELLS_GAUSSIAN_WEIGHT=0.5)"
check "ouster: the default" "$DEFAULT " "$(run_profile ouster "$PROFILE_DIR/a.osf")"
check "ouster rev8: the default" "$DEFAULT " \
  "$(run_profile ouster "$PROFILE_DIR/a.osf" OUSTER_VARIANT=rev8)"
check "the weight of a profile does not stay for the next one" "$DEFAULT " \
  "$(env -i PATH="$PATH" HOME="$HOME" MOLA_LO_TUNED=1 bash -c '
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

# KITTI raw: a sequence number or the path of a bag, with or without the IMU.
RAW_DIR=$(mktemp -d)
trap 'rm -rf "$MCD_DIR" "$RAW_DIR"' EXIT
mkdir -p "$RAW_DIR/04" "$RAW_DIR/05"
touch "$RAW_DIR/04/04.mcap" "$RAW_DIR/04/gt.tum" "$RAW_DIR/05/05.mcap"
kitti_raw() {
  local input=$1
  shift
  env -i PATH="$PATH" HOME="$HOME" MOLA_LO_MODE=cli "$@" bash -c '
    source "$1"
    mola_lo_load_profile kitti-raw "$2" --foo >/dev/null 2>&1 || { echo error; exit; }
    echo "${MOLA_LO_CLI_INPUT[*]}|$MOLA_IMU_TOPIC|${MOLA_DESKEW_METHOD:-}|${MOLA_LO_INITIAL_IMU_USE_ORIENTATION:-}|${MOLA_IMU_ATTITUDE_SIGMA:-}|$MOLA_RAY_CORRECTION_ELEVATION|${MOLA_GROUND_TRUTH_TUM_FILE:-}|${MOLA_LO_EXTRA_ARGS[*]}"
  ' _ "$LIB" "$input"
}
RAW_IMU="/imu/data|MotionCompensationMethod::IMU|false|0|0.205"
check "kitti-raw: a sequence, with its ground truth" \
  "--input-rosbag2 $RAW_DIR/04|$RAW_IMU|$RAW_DIR/04/gt.tum|--foo" \
  "$(kitti_raw 04 KITTI_RAW_BASE_DIR="$RAW_DIR/")"
check "kitti-raw: the path of a bag, without ground truth" \
  "--input-rosbag2 $RAW_DIR/05/05.mcap|$RAW_IMU||--foo" "$(kitti_raw "$RAW_DIR/05/05.mcap")"
check "kitti-raw: LiDAR only" "--input-rosbag2 $RAW_DIR/05|||||0.205||--foo" \
  "$(kitti_raw 05 KITTI_RAW_BASE_DIR="$RAW_DIR" KITTI_RAW_IMU=off)"
check "kitti-raw: the caller's elevation correction, even zero" "0" \
  "$(kitti_raw 05 KITTI_RAW_BASE_DIR="$RAW_DIR" MOLA_RAY_CORRECTION_ELEVATION=0 | cut -d'|' -f6)"
check "kitti-raw: a sequence without its base directory" error "$(kitti_raw 04)"
check "kitti-raw: a sequence that does not exist" error "$(kitti_raw 03 KITTI_RAW_BASE_DIR="$RAW_DIR")"
check "kitti-raw: a wrong choice of IMU" error \
  "$(kitti_raw 04 KITTI_RAW_BASE_DIR="$RAW_DIR" KITTI_RAW_IMU=maybe)"

exit "$FAILS"
