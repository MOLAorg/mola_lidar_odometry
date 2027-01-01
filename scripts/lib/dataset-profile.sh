# Shared plumbing for the mola-lo-gui-* / mola-lo-cli-* dataset wrappers.
# Sourced, never executed.
#
# A "dataset profile" (lib/profiles/<name>.sh) describes ONE public dataset:
# how it is laid out on disk, what its topics and frames are called, and which
# pipeline knobs it needs. It exports that description as environment
# variables and does not invoke anything.
#
# The point is that a single description then feeds every consumer:
#   - mola-lo-gui-<name>   online replay through mola-cli + a launch YAML,
#   - mola-lo-cli-<name>   offline batch through mola-lidar-odometry-cli,
#   - out-of-tree harnesses (batch sweeps in eval/, the CI regression job)
#     which source the profile directly instead of restating the dataset.
#
# Both binaries read the same MOLA_* variables: the launch YAMLs always did,
# and mola-lidar-odometry-cli's topic/frame options carry matching envname()
# fallbacks, so nothing has to translate env vars into flags.
#
# ---------------------------------------------------------------------------
# Profile contract
# ---------------------------------------------------------------------------
# A profile file defines two functions:
#
#   mola_lo_profile_usage       Prints the dataset-specific usage message.
#
#   mola_lo_profile_resolve     Receives the wrapper's arguments. Consumes the
#                               ones naming the dataset, exports the MOLA_*
#                               description, and sets:
#                                 MOLA_LO_LAUNCH_FILE  launch YAML basename
#                                 MOLA_LO_CLI_INPUT    array of offline input
#                                                      flags, e.g.
#                                                      (--input-rosbag1 a,b)
#                                 MOLA_LO_EXTRA_ARGS   array of leftover args
#                                                      to forward verbatim
#
# Two variables are set by the caller before the profile runs, and profiles
# may branch on them:
#
#   MOLA_LO_MODE                "gui" or "cli". A few datasets legitimately
#                               differ: a camera bag is worth replaying for a
#                               GUI preview and is dead weight in a batch run.
#
# Every value a profile publishes uses the ': "${VAR:=default}"' idiom, so a
# caller that exported the variable first always wins. That is what lets the
# CI keep its per-dataset overrides without forking the profile.
#
# A profile may also pick the odometry pipeline itself, by publishing
# MOLA_ODOMETRY_PIPELINE_YAML the same way. Do that only where a dataset has a
# measured reason to differ from the default, and state the evidence in the
# profile. A caller's exported PIPELINE_YAML (the legacy name) counts as
# setting MOLA_ODOMETRY_PIPELINE_YAML first.

# Absolute path of this library's directory, resolved through symlinks.
MOLA_LO_LIB_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" &>/dev/null && pwd)

# Where mola-cli-launchs/, pipelines/ and state-estimator-params/ live. This
# library sits in scripts/lib/ in a source checkout and in
# share/mola_lidar_odometry/scripts-lib/ once installed, so those data
# directories are one level up in the installed case and two in the source
# one. Every wrapper used to re-derive this; it lives here now.
mola_lo_share_dir() {
  if [ -d "$MOLA_LO_LIB_DIR/../mola-cli-launchs" ]; then
    (cd -- "$MOLA_LO_LIB_DIR/.." && pwd)
  else
    (cd -- "$MOLA_LO_LIB_DIR/../.." && pwd)
  fi
}

MOLA_LO_SHARE_DIR=$(mola_lo_share_dir)
MOLA_LO_LAUNCHS_DIR="$MOLA_LO_SHARE_DIR/mola-cli-launchs"
MOLA_LO_PIPELINES_DIR="$MOLA_LO_SHARE_DIR/pipelines"

# Fills the five MOLA_INPUT_ROSBAG1* slots the rosbag1 launch files expose
# from the bag list given as arguments, and sets MOLA_LO_BAGS_JOINED to the
# same list comma-joined, which is the spelling the offline CLI's
# --input-rosbag1 takes. Empty arguments are dropped; unused slots are set to
# the empty string rather than left alone, so a stale value exported by an
# earlier run cannot leak in as an extra bag.
#
# A recording split into MORE parts than there are slots is not an error: every
# bag goes into the first slot as one comma-separated list, which Rosbag1Dataset
# splits on exactly as it does for the offline CLI's --input-rosbag1. Only that
# case uses the joined spelling, so the per-slot layout every existing dataset
# produces is unchanged. Newer College is the reason: its two sequences carry 10
# and 16 bags, so before this its online arm could not run at all.
#
# The joined list is returned through a variable, not echoed: a caller
# capturing it with $(...) would run this in a subshell and lose the exports.
mola_lo_bag_slots() {
  local -a bags=()
  local b
  for b in "$@"; do
    [ -n "$b" ] && bags+=("$b")
  done

  local max_slots=5

  local joined=""
  for b in "${bags[@]}"; do
    joined="${joined:+$joined,}$b"
  done
  MOLA_LO_BAGS_JOINED="$joined"

  local i
  local var
  local value
  for ((i = 0; i < max_slots; i++)); do
    var="MOLA_INPUT_ROSBAG1"
    if [ "$i" -gt 0 ]; then
      var="MOLA_INPUT_ROSBAG1_$((i + 1))"
    fi

    if [ "${#bags[@]}" -le "$max_slots" ]; then
      value="${bags[$i]:-}"
    elif [ "$i" -eq 0 ]; then
      # More bags than slots: they all travel in the first one.
      value="$joined"
    else
      value=""
    fi

    printf -v "$var" '%s' "$value"
    export "${var?}"
  done
}

# Selects the point map alone instead of the dual map of the default pipeline.
# For LiDAR alone: without the gyroscope, the absolute error of the dual map is
# larger on long drives, although its relative error is lower.
mola_lo_use_point_map() {
  if [ -z "${MOLA_ODOMETRY_PIPELINE_YAML:-}" ]; then
    MOLA_ODOMETRY_PIPELINE_YAML="$MOLA_LO_PIPELINES_DIR/lidar3d-gicp.yaml"
    # Not a choice of the caller either (see mola_lo_load_profile):
    MOLA_LO_COPIED_PIPELINE_YAML=$MOLA_ODOMETRY_PIPELINE_YAML
    export MOLA_ODOMETRY_PIPELINE_YAML
  fi
}

# Whether the caller asks for the settings tuned for each dataset, which a few
# profiles have (MOLA_LO_TUNED=1). By default, the odometry has the same settings
# with every dataset that has an IMU: those of the pipeline.
mola_lo_tuned() {
  [ "${MOLA_LO_TUNED:-0}" = "1" ]
}

# Gives the cells of the dual map more weight than the default pipeline does:
# full weight for the cells without a plane, and a share that grows when few
# points find a cell. More accurate in wide places. The default is lower because, on hand-held sensors that move fast
# close to the surfaces, that weight can pull the registration off.
mola_lo_use_strong_cells() {
  mola_lo_profile_settings MOLA_CELLS_GAUSSIAN_WEIGHT=1 MOLA_CELLS_PAIRS_REF=3000
}

# Exports each VAR=value argument unless the caller set VAR. It is not a choice
# of the caller either, so the next profile loaded in the same shell drops it.
mola_lo_profile_settings() {
  local setting
  local var
  for setting in "$@"; do
    var=${setting%%=*}
    if [ -z "${!var:-}" ]; then
      export "${setting?}"
      MOLA_LO_PROFILE_SETTINGS="${MOLA_LO_PROFILE_SETTINGS:-} $setting"
    fi
  done
}

# Selects the mola_state_estimation_smoother instead of the default simple
# estimator, resolving its params YAML through `ros2 pkg prefix` since it
# lives in another package's install prefix. Several datasets want this.
#
# A caller that runs a method with its own internal estimator (the DLIO and
# Fast-LIO2 wrappers), or that has already chosen an estimator of its own,
# sets MOLA_LO_SKIP_STATE_ESTIMATOR=1 and gets the rest of the profile
# without this.
mola_lo_use_smoother() {
  if [ "${MOLA_LO_SKIP_STATE_ESTIMATOR:-0}" = "1" ]; then
    return 0
  fi

  # The smoother's factor graph needs the first pose pinned when nothing else
  # (e.g. GNSS) anchors the map frame: without it the very first update fails
  # as an indeterminant linear system and every later observation is dropped.
  : "${MOLA_LINK_FIRST_POSE_SIGMA:=1e-6}"
  export MOLA_LINK_FIRST_POSE_SIGMA

  # A caller's own YAML: the class follows it (mola_lo_resolve_state_estimator).
  if [ -n "${MOLA_STATE_ESTIMATOR_YAML:-}" ]; then
    return 0
  fi

  local prefix
  prefix=$(ros2 pkg prefix mola_state_estimation_smoother 2>/dev/null)
  local yaml="$prefix/share/mola_state_estimation_smoother/params/state-estimation-smoother.yaml"
  if [ -z "$prefix" ] || [ ! -f "$yaml" ]; then
    echo "Error: package 'mola_state_estimation_smoother' was not found. Please install it," >&2
    echo "       or export MOLA_STATE_ESTIMATOR_YAML to use a different estimator." >&2
    return 1
  fi

  if [ -z "${MOLA_STATE_ESTIMATOR:-}" ]; then
    MOLA_STATE_ESTIMATOR=mola::state_estimation_smoother::StateEstimationSmoother
    MOLA_LO_CHOSEN_SE_CLASS=$MOLA_STATE_ESTIMATOR
  fi
  MOLA_STATE_ESTIMATOR_YAML="$yaml"
  # Not choices of the caller (see mola_lo_load_profile):
  MOLA_LO_CHOSEN_SE_YAML=$yaml
  export MOLA_STATE_ESTIMATOR MOLA_STATE_ESTIMATOR_YAML
}

# With an IMU, the smoother is the default, unless the caller or the profile has
# already chosen an estimator. Without the package of the smoother, the simple
# estimator remains.
mola_lo_use_smoother_with_imu() {
  if [ "${MOLA_LO_SKIP_STATE_ESTIMATOR:-0}" = "1" ] ||
    [ -z "${MOLA_IMU_TOPIC:-}${MOLA_IMU_NAME:-}" ] ||
    [ -n "${MOLA_STATE_ESTIMATOR:-}" ] || [ -n "${MOLA_STATE_ESTIMATOR_YAML:-}" ]; then
    return 0
  fi
  # Also if the choice is in the arguments for the offline program:
  local arg
  for arg in "${MOLA_LO_EXTRA_ARGS[@]:-}"; do
    case "$arg" in
      --state-estimator | --state-estimator=*) return 0 ;;
    esac
  done
  if ! ros2 pkg prefix mola_state_estimation_smoother >/dev/null 2>&1; then
    echo "Note: package 'mola_state_estimation_smoother' was not found: using the simple" >&2
    echo "      state estimator, although there is an IMU." >&2
    return 0
  fi
  mola_lo_use_smoother
}

# A params YAML given without its class (MOLA_STATE_ESTIMATOR_YAML alone) would
# otherwise run whatever the launch file or the binary defaults to, which may
# not be the estimator the YAML was written for. The class is inferred from a
# key only the smoother has (and requires). Callers that pick their own
# estimator (MOLA_LO_SKIP_STATE_ESTIMATOR=1) are left alone.
mola_lo_resolve_state_estimator() {
  if [ "${MOLA_LO_SKIP_STATE_ESTIMATOR:-0}" = "1" ]; then
    return 0
  fi
  # A class inferred here for a different YAML (an earlier load in the same
  # shell) is not the caller's choice: infer it again, unless the caller has
  # set a different class since.
  if [ -n "${MOLA_LO_SE_INFERRED_FOR:-}" ] &&
    [ "$MOLA_LO_SE_INFERRED_FOR" != "${MOLA_STATE_ESTIMATOR_YAML:-}" ]; then
    if [ "${MOLA_STATE_ESTIMATOR:-}" = "${MOLA_LO_SE_INFERRED_CLASS:-}" ]; then
      unset MOLA_STATE_ESTIMATOR
    fi
    unset MOLA_LO_SE_INFERRED_FOR MOLA_LO_SE_INFERRED_CLASS
  fi
  if [ -n "${MOLA_STATE_ESTIMATOR:-}" ] || [ -z "${MOLA_STATE_ESTIMATOR_YAML:-}" ]; then
    return 0
  fi
  if grep -qsE '^[[:space:]]*sliding_window_length:' "$MOLA_STATE_ESTIMATOR_YAML"; then
    MOLA_STATE_ESTIMATOR=mola::state_estimation_smoother::StateEstimationSmoother
  else
    MOLA_STATE_ESTIMATOR=mola::state_estimation_simple::StateEstimationSimple
  fi
  MOLA_LO_SE_INFERRED_FOR=$MOLA_STATE_ESTIMATOR_YAML
  MOLA_LO_SE_INFERRED_CLASS=$MOLA_STATE_ESTIMATOR
  export MOLA_STATE_ESTIMATOR
}

# The smoother's defaults suit LiDAR odometry: tight per-increment sigmas and
# IMU preintegration. The sigmas are shared by every odometry source, so when
# another one (wheel, legged) is fused too, its looser values are used, with
# preintegration off. The angular sigma is also set for LiDAR alone, which
# older smoother versions need (their default suits wheel odometry). The
# caller's values still win.
mola_lo_smoother_lidar_defaults() {
  # A value set here by an earlier load in the same shell is not the caller's
  # choice: drop it, unless the caller has changed it since.
  local var mark
  for var in MOLA_REL_POSE_INCR_SIGMA_ANG MOLA_REL_POSE_INCR_SIGMA_LIN MOLA_SMOOTHER_IMU_PREINTEGRATION; do
    mark=MOLA_LO_DEFAULTED_$var
    if [ -n "${!mark:-}" ] && [ "${!var:-}" = "${!mark}" ]; then
      unset "$var"
    fi
    unset "$mark"
  done
  if [ "${MOLA_STATE_ESTIMATOR:-}" != "mola::state_estimation_smoother::StateEstimationSmoother" ]; then
    return 0
  fi
  if [ -n "${MOLA_ODOMETRY_TOPIC:-}" ] || [ -n "${MOLA_ODOM_TOPIC:-}" ]; then
    mola_lo_smoother_default MOLA_REL_POSE_INCR_SIGMA_ANG 0.005
    mola_lo_smoother_default MOLA_REL_POSE_INCR_SIGMA_LIN 0.02
    mola_lo_smoother_default MOLA_SMOOTHER_IMU_PREINTEGRATION false
  else
    mola_lo_smoother_default MOLA_REL_POSE_INCR_SIGMA_ANG 1e-5
  fi
}

# Sets and exports $1=$2 unless the caller set $1, remembering it was a default.
mola_lo_smoother_default() {
  if [ -z "${!1:-}" ]; then
    printf -v "$1" '%s' "$2"
    printf -v "MOLA_LO_DEFAULTED_$1" '%s' "$2"
    export "${1?}"
  fi
}

# Sources a profile and runs it. $1 is the profile name, the rest are the
# wrapper's own arguments. Returns non-zero on any failure rather than
# exiting: callers other than the wrappers (a CI harness, say) need to report
# the failure their own way before the process ends.
mola_lo_load_profile() {
  local name=$1
  shift

  local profile="$MOLA_LO_LIB_DIR/profiles/$name.sh"
  if [ ! -f "$profile" ]; then
    echo "Error: no dataset profile '$name' (looked in '$MOLA_LO_LIB_DIR/profiles/')." >&2
    return 1
  fi

  MOLA_LO_LAUNCH_FILE=""
  MOLA_LO_CLI_INPUT=()
  MOLA_LO_EXTRA_ARGS=()
  # Profiles for datasets that publish a single sequence set this: there is
  # nothing to name on the command line, so an empty invocation is valid.
  MOLA_LO_PROFILE_NO_ARGS=0

  # A caller's legacy PIPELINE_YAML is the same choice as
  # MOLA_ODOMETRY_PIPELINE_YAML, so publish it under that name before the
  # profile runs: a profile that picks its own pipeline then leaves it alone.
  # Only an exported value counts, since a script that sources this library
  # may use the name for a variable of its own. A value copied by an earlier
  # load is not a choice of the caller: drop it, so a changed or removed
  # PIPELINE_YAML takes effect.
  if [ -n "${MOLA_LO_COPIED_PIPELINE_YAML:-}" ] &&
    [ "${MOLA_ODOMETRY_PIPELINE_YAML:-}" = "$MOLA_LO_COPIED_PIPELINE_YAML" ]; then
    unset MOLA_ODOMETRY_PIPELINE_YAML
  fi
  MOLA_LO_COPIED_PIPELINE_YAML=""
  # Nor is the estimator that an earlier load chose:
  if [ -n "${MOLA_LO_CHOSEN_SE_CLASS:-}" ] &&
    [ "${MOLA_STATE_ESTIMATOR:-}" = "$MOLA_LO_CHOSEN_SE_CLASS" ]; then
    unset MOLA_STATE_ESTIMATOR
  fi
  if [ -n "${MOLA_LO_CHOSEN_SE_YAML:-}" ] &&
    [ "${MOLA_STATE_ESTIMATOR_YAML:-}" = "$MOLA_LO_CHOSEN_SE_YAML" ]; then
    unset MOLA_STATE_ESTIMATOR_YAML
  fi
  MOLA_LO_CHOSEN_SE_CLASS=""
  MOLA_LO_CHOSEN_SE_YAML=""
  local setting
  local var
  for setting in ${MOLA_LO_PROFILE_SETTINGS:-}; do
    var=${setting%%=*}
    if [ "${!var:-}" = "${setting#*=}" ]; then
      unset "$var"
    fi
  done
  MOLA_LO_PROFILE_SETTINGS=""
  if [ -z "${MOLA_ODOMETRY_PIPELINE_YAML:-}" ]; then
    local legacy_pipeline
    legacy_pipeline=$(printenv PIPELINE_YAML || true)
    if [ -n "$legacy_pipeline" ]; then
      MOLA_ODOMETRY_PIPELINE_YAML=$legacy_pipeline
      MOLA_LO_COPIED_PIPELINE_YAML=$legacy_pipeline
      export MOLA_ODOMETRY_PIPELINE_YAML
    fi
  fi

  # shellcheck source=/dev/null
  source "$profile"

  if [ "$#" -eq 0 ] && [ "$MOLA_LO_PROFILE_NO_ARGS" -eq 0 ]; then
    mola_lo_profile_usage
    if [ "${MOLA_LO_MODE:-}" = gui ]; then
      echo ""
      echo "Additional flags are passed to mola-cli, e.g. --offline-replay: every scan"
      echo "is processed, in order, and the run is reproducible (same result as the"
      echo "mola-lo-cli-* wrapper), never faster than the GUI's playback rate"
      echo "(MOLA_TIME_WARP=0: as fast as possible)."
    fi
    return 1
  fi

  mola_lo_profile_resolve "$@" || return
  mola_lo_use_smoother_with_imu || return
  mola_lo_resolve_state_estimator
  mola_lo_smoother_lidar_defaults
}

# The pipeline of both exec helpers below. mola_lo_load_profile has already
# copied an exported PIPELINE_YAML, the legacy name, to the variable read here.
mola_lo_pipeline_yaml() {
  echo "${MOLA_ODOMETRY_PIPELINE_YAML:-$MOLA_LO_PIPELINES_DIR/lidar3d-default.yaml}"
}

# True if mola-cli will run in offline replay mode, as it decides: the last
# --offline-replay flag among the given arguments is true (a bare flag, or
# --offline-replay=<value> unless CLI11 reads the value as false: a number not
# above zero, or a false word), or MOLA_OFFLINE_REPLAY is set to a value
# mola-cli reads as true: "true", or a nonzero integer.
mola_lo_offline_replay_requested() {
  local arg
  local val
  local flag=false
  for arg in "$@"; do
    case "$arg" in
    --offline-replay) flag=true ;;
    --offline-replay=*)
      val=${arg#*=}
      flag=true
      if [[ $val =~ ^[+-]?[0-9]+$ ]]; then
        if [[ ! $val =~ ^[+]?0*[1-9] ]]; then
          flag=false
        fi
      else
        case "${val,,}" in
        false | off | no | disable | f | n | -) flag=false ;;
        esac
      fi
      ;;
    esac
  done
  if [ "$flag" = true ]; then
    return 0
  fi
  case "${MOLA_OFFLINE_REPLAY:-}" in
  true | TRUE | True) return 0 ;;
  esac
  [[ ${MOLA_OFFLINE_REPLAY:-} =~ ^[[:space:]]*[+-]?0*[1-9] ]]
}

# Online: mola-cli + the profile's launch YAML.
mola_lo_exec_gui() {
  local launch="$MOLA_LO_LAUNCHS_DIR/$MOLA_LO_LAUNCH_FILE"
  if [ ! -f "$launch" ]; then
    echo "Error: launch file not found: '$launch'" >&2
    exit 1
  fi

  MOLA_ODOMETRY_PIPELINE_YAML=$(mola_lo_pipeline_yaml)
  export MOLA_ODOMETRY_PIPELINE_YAML

  # Offline replay (lossless, reproducible): the same defaults as
  # mola-lidar-odometry-cli for the real-time behaviors that drop scans or make
  # the run depend on timing, and rawlogs read whole, which that mode needs.
  # The local map is still published, for the GUI. Exported values still win.
  if mola_lo_offline_replay_requested "${MOLA_LO_EXTRA_ARGS[@]}" "$@"; then
    : "${MOLA_ASYNC_BACKEND:=false}"
    : "${MOLA_DROP_STALE_SCANS:=false}"
    : "${MOLA_INCREMENTAL_MAP_ASYNC_REBUILD:=false}"
    : "${MOLA_INPUT_RAWLOG_READ_ALL_FIRST:=true}"
    export MOLA_ASYNC_BACKEND MOLA_DROP_STALE_SCANS MOLA_INCREMENTAL_MAP_ASYNC_REBUILD \
      MOLA_INPUT_RAWLOG_READ_ALL_FIRST
  fi

  exec mola-cli "$launch" "${MOLA_LO_EXTRA_ARGS[@]}" "$@"
}

# Offline: mola-lidar-odometry-cli + the profile's input flags. Topics and
# frames are NOT passed as flags: the binary picks them up from the same
# MOLA_* variables the profile already exported.
mola_lo_exec_cli() {
  local -a args=(-c "$(mola_lo_pipeline_yaml)")

  # --state-estimator-param-file is required by the binary. Profiles that
  # call mola_lo_use_smoother have already pointed it at the smoother.
  local se_yaml=${MOLA_STATE_ESTIMATOR_YAML:-}
  if [ -z "$se_yaml" ]; then
    se_yaml="$MOLA_LO_SHARE_DIR/state-estimator-params/state-estimation-simple.yaml"
  fi
  args+=(--state-estimator-param-file "$se_yaml")
  if [ -n "${MOLA_STATE_ESTIMATOR:-}" ]; then
    args+=(--state-estimator "$MOLA_STATE_ESTIMATOR")
  fi

  args+=("${MOLA_LO_CLI_INPUT[@]}")

  exec mola-lidar-odometry-cli "${args[@]}" "${MOLA_LO_EXTRA_ARGS[@]}" "$@"
}
