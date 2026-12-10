#!/usr/bin/env bash
# Checks which odometry pipeline the wrappers run when a dataset profile picks
# its own (FoMo and MCD: the dual-cells pipeline) and the caller may have picked one
# too. Needs no dataset: the profile publishes its choice before it looks at
# the input.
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

DUAL=lidar3d-gicp-dual-cells.yaml
check "profile's own pipeline" "$DUAL" "$(run load)"
check "legacy PIPELINE_YAML from the environment" a.yaml "$(run PIPELINE_YAML=/x/a.yaml load)"
check "MOLA_ODOMETRY_PIPELINE_YAML before the legacy name" explicit.yaml \
  "$(run PIPELINE_YAML=/x/a.yaml MOLA_ODOMETRY_PIPELINE_YAML=/x/explicit.yaml load)"
check "a caller's unexported PIPELINE_YAML is not a choice" "$DUAL" \
  "$(run local:PIPELINE_YAML=/x/a.yaml load)"
check "MOLA_MAP_MODE=default: the shipped default" lidar3d-default.yaml "$(run MOLA_MAP_MODE=default load)"
check "MOLA_MAP_MODE=default: the legacy name still wins" a.yaml \
  "$(run MOLA_MAP_MODE=default PIPELINE_YAML=/x/a.yaml load)"
check "repeated load: a changed legacy value is followed" b.yaml \
  "$(run PIPELINE_YAML=/x/a.yaml load PIPELINE_YAML=/x/b.yaml load)"
check "repeated load: a removed legacy value is dropped" "$DUAL" \
  "$(run PIPELINE_YAML=/x/a.yaml load unset:PIPELINE_YAML load)"
check "repeated load: an explicit choice made after a load survives" explicit.yaml \
  "$(run PIPELINE_YAML=/x/a.yaml load MOLA_ODOMETRY_PIPELINE_YAML=/x/explicit.yaml unset:PIPELINE_YAML load)"

# MCD picks the dual-cells pipeline too, before it resolves its bags.
run_mcd() {
  env -i PATH="$PATH" HOME="$HOME" "$@" bash -c '
    source "$1"
    MOLA_LO_MODE=cli
    mola_lo_load_profile mcd /dev/null/seq_os1_64.bag >/dev/null 2>&1
    basename "$(mola_lo_pipeline_yaml)"
  ' _ "$LIB"
}
check "mcd: the profile's own pipeline" "$DUAL" "$(run_mcd)"
check "mcd: MOLA_MAP_MODE=default: the shipped default" lidar3d-default.yaml "$(run_mcd MOLA_MAP_MODE=default)"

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
