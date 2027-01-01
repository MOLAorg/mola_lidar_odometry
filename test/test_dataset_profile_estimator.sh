#!/usr/bin/env bash
# Checks how the dataset-profile library picks the state estimator class from
# MOLA_STATE_ESTIMATOR / MOLA_STATE_ESTIMATOR_YAML, and the smoother defaults
# that follow from it. Needs no dataset: the rawlog profile only routes the
# file name.
#
# Usage: test_dataset_profile_estimator.sh <path to dataset-profile.sh>
set -uo pipefail

LIB=$1
SMOOTHER=mola::state_estimation_smoother::StateEstimationSmoother
SIMPLE=mola::state_estimation_simple::StateEstimationSimple

TMP=$(mktemp -d)
trap 'rm -rf -- "$TMP"' EXIT
printf 'params:\n  sliding_window_length: 6.0\n' >"$TMP/smoother.yaml"
printf 'params:\n  max_time_to_use_velocity_model: 0.75\n' >"$TMP/simple.yaml"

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

# Runs one sequence of loads in a clean shell and prints the final value of
# the variable named by SHOW (default: the class). Each argument is either
# "load" or a VAR=value / unset:VAR assignment.
run() {
  env -i PATH="$PATH" HOME="$HOME" SHOW="${SHOW:-MOLA_STATE_ESTIMATOR}" ARGS="${ARGS:-}" bash -c '
    set -euo pipefail
    source "$1"
    shift
    MOLA_LO_MODE=cli
    for step in "$@"; do
      case "$step" in
        # shellcheck disable=SC2086
        load) mola_lo_load_profile rawlog /dev/null/dataset.rawlog $ARGS >/dev/null ;;
        unset:*) unset "${step#unset:}" ;;
        *) export "${step?}" ;;
      esac
    done
    echo "${!SHOW:-unset}"
  ' _ "$LIB" "$@"
}

check "smoother YAML" "$SMOOTHER" "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "simple YAML" "$SIMPLE" "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load)"
check "no YAML" unset "$(run load)"
check "explicit class wins" "$SIMPLE" \
  "$(run MOLA_STATE_ESTIMATOR="$SIMPLE" MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "skip flag" unset \
  "$(run MOLA_LO_SKIP_STATE_ESTIMATOR=1 MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "re-inferred when the YAML changes" "$SMOOTHER" \
  "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "inferred class dropped with the YAML" unset \
  "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load unset:MOLA_STATE_ESTIMATOR_YAML load)"
# A class set to the very value inferred earlier cannot be told apart from it,
# so the override uses another class.
check "explicit class set after an inference survives a YAML change" my::CustomEstimator \
  "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load MOLA_STATE_ESTIMATOR=my::CustomEstimator \
    MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"

# With an IMU topic, the smoother, unless an estimator was chosen or its package
# is not installed. A fake `ros2` gives the prefix of that package:
mkdir -p "$TMP/bin" "$TMP/ws/share/mola_state_estimation_smoother/params"
cp "$TMP/smoother.yaml" "$TMP/ws/share/mola_state_estimation_smoother/params/state-estimation-smoother.yaml"
printf '#!/bin/sh\n[ "$1 $2" = "pkg prefix" ] && [ -n "$FAKE_PREFIX" ] && echo "$FAKE_PREFIX"\n' >"$TMP/bin/ros2"
chmod +x "$TMP/bin/ros2"
with_imu() { PATH="$TMP/bin:$PATH" run FAKE_PREFIX="$TMP/ws" MOLA_IMU_TOPIC=/imu "$@" load; }
check "IMU topic: the smoother" "$SMOOTHER" "$(with_imu)"
check "IMU topic: a simple YAML wins" "$SIMPLE" "$(with_imu MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml")"
check "IMU topic: an explicit class wins" "$SIMPLE" "$(with_imu MOLA_STATE_ESTIMATOR="$SIMPLE")"
check "IMU topic: skip flag" unset "$(with_imu MOLA_LO_SKIP_STATE_ESTIMATOR=1)"
check "IMU topic: smoother not installed" unset "$(with_imu FAKE_PREFIX= 2>/dev/null)"
check "IMU label of a rawlog: the smoother" "$SMOOTHER" "$(with_imu MOLA_IMU_TOPIC= MOLA_IMU_NAME=imu)"
check "IMU topic, then none: no estimator left" unset "$(PATH="$TMP/bin:$PATH" run FAKE_PREFIX="$TMP/ws" \
  MOLA_IMU_TOPIC=/imu load unset:MOLA_IMU_TOPIC load)"
check "IMU topic, then a simple YAML: its class" "$SIMPLE" "$(PATH="$TMP/bin:$PATH" run FAKE_PREFIX="$TMP/ws" \
  MOLA_IMU_TOPIC=/imu load MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load)"
check "IMU topic: --state-estimator among the arguments wins" unset \
  "$(ARGS="--state-estimator $SIMPLE" with_imu)"
check "IMU topic: first pose pinned" 1e-6 "$(SHOW=MOLA_LINK_FIRST_POSE_SIGMA with_imu)"

# LiDAR-grade increment sigma with the smoother only, unless the caller set one:
SHOW=MOLA_REL_POSE_INCR_SIGMA_ANG
check "smoother: LiDAR increment sigma" 1e-5 "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "simple: no increment sigma" unset "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load)"
check "smoother: caller's increment sigma wins" 0.003 \
  "$(run MOLA_REL_POSE_INCR_SIGMA_ANG=0.003 MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "smoother + another odometry source: its looser sigma" 0.005 \
  "$(run MOLA_ODOMETRY_TOPIC=/odom MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "repeated load: LiDAR default replaced once an odometry topic is fused" 0.005 \
  "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load MOLA_ODOMETRY_TOPIC=/odom load)"
check "repeated load: default dropped with the simple estimator" unset \
  "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load MOLA_STATE_ESTIMATOR_YAML="$TMP/simple.yaml" load)"
check "repeated load: caller's value set after a load survives" 0.003 \
  "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load MOLA_REL_POSE_INCR_SIGMA_ANG=0.003 \
    MOLA_ODOMETRY_TOPIC=/odom load)"

# The linear sigma and preintegration follow the smoother's own defaults for
# LiDAR alone, and fall back to the wheel-odometry settings with another source:
SHOW=MOLA_REL_POSE_INCR_SIGMA_LIN
check "smoother: linear sigma from the smoother" unset "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "smoother + another odometry source: linear sigma" 0.02 \
  "$(run MOLA_ODOM_TOPIC=/odom MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "smoother + another odometry source: caller's linear sigma wins" 0.05 \
  "$(run MOLA_REL_POSE_INCR_SIGMA_LIN=0.05 MOLA_ODOMETRY_TOPIC=/odom MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "repeated load: linear sigma dropped once the odometry topic is gone" unset \
  "$(run MOLA_ODOMETRY_TOPIC=/odom MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load unset:MOLA_ODOMETRY_TOPIC load)"
SHOW=MOLA_SMOOTHER_IMU_PREINTEGRATION
check "smoother: preintegration from the smoother" unset "$(run MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "smoother + another odometry source: no preintegration" false \
  "$(run MOLA_ODOMETRY_TOPIC=/odom MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"
check "smoother + another odometry source: caller's preintegration wins" true \
  "$(run MOLA_SMOOTHER_IMU_PREINTEGRATION=true MOLA_ODOMETRY_TOPIC=/odom MOLA_STATE_ESTIMATOR_YAML="$TMP/smoother.yaml" load)"

exit "$FAILS"
