#!/usr/bin/env bash
# Checks which odometry pipeline the wrappers run when a dataset profile picks
# its own (FoMo: the dual-cells pipeline) and the caller may have picked one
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

# Loads the profile in a clean shell and prints the file name of the pipeline
# the wrappers would run. Each argument is a VAR=value export, or
# local:VAR=value for a variable the caller keeps to itself.
run() {
  env -i PATH="$PATH" HOME="$HOME" bash -c '
    source "$1"
    shift
    MOLA_LO_MODE=cli
    load() {
      local step
      for step in "$@"; do
        case "$step" in
          local:*) local "${step#local:}" ;;
          *) export "${step?}" ;;
        esac
      done
      mola_lo_load_profile fomo /dev/null/rosbag2.mcap >/dev/null 2>&1
      basename "$(mola_lo_pipeline_yaml)"
    }
    load "$@"
  ' _ "$LIB" "$@"
}

DUAL=lidar3d-gicp-dual-cells.yaml
check "profile's own pipeline" "$DUAL" "$(run)"
check "legacy PIPELINE_YAML from the environment" custom.yaml "$(run PIPELINE_YAML=/x/custom.yaml)"
check "MOLA_ODOMETRY_PIPELINE_YAML before the legacy name" explicit.yaml \
  "$(run PIPELINE_YAML=/x/custom.yaml MOLA_ODOMETRY_PIPELINE_YAML=/x/explicit.yaml)"
check "a caller's unexported PIPELINE_YAML is not a choice" "$DUAL" \
  "$(run local:PIPELINE_YAML=/x/custom.yaml)"
check "MOLA_MAP_MODE=default: the shipped default" lidar3d-default.yaml "$(run MOLA_MAP_MODE=default)"
check "MOLA_MAP_MODE=default: the legacy name still wins" custom.yaml \
  "$(run MOLA_MAP_MODE=default PIPELINE_YAML=/x/custom.yaml)"

exit "$FAILS"
