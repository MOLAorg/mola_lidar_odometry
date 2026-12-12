#!/usr/bin/env bash
# Checks the defaults the GUI wrappers set for mola-cli's offline replay mode:
# when the mode is requested (flag or MOLA_OFFLINE_REPLAY, read as mola-cli
# reads them), the same defaults as mola-lidar-odometry-cli; otherwise, none.
# Exported values always win. Needs no dataset: mola-cli is a fake that prints
# what it gets.
#
# Usage: test_dataset_profile_offline_replay.sh <path to dataset-profile.sh>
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

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
touch "$TMP/launch.yaml"
cat >"$TMP/mola-cli" <<'FAKE'
#!/usr/bin/env bash
echo "${MOLA_ASYNC_BACKEND-unset}|${MOLA_DROP_STALE_SCANS-unset}|${MOLA_INCREMENTAL_MAP_ASYNC_REBUILD-unset}|${MOLA_INPUT_RAWLOG_READ_ALL_FIRST-unset}"
FAKE
chmod +x "$TMP/mola-cli"

# Runs mola_lo_exec_gui in a clean shell. Arguments: the profile's forwarded
# arguments (MOLA_LO_EXTRA_ARGS), then "--", then the environment to export.
run() {
  local -a extra=()
  while [ "$#" -gt 0 ] && [ "$1" != "--" ]; do
    extra+=("$1")
    shift
  done
  shift
  env -i PATH="$TMP:$PATH" HOME="$HOME" "$@" bash -c '
    source "$1"
    shift
    MOLA_LO_LAUNCHS_DIR=$(dirname "$1")
    MOLA_LO_LAUNCH_FILE=$(basename "$1")
    shift
    MOLA_LO_EXTRA_ARGS=("$@")
    mola_lo_exec_gui
  ' _ "$LIB" "$TMP/launch.yaml" "${extra[@]}"
}

NONE="unset|unset|unset|unset"
REPLAY="false|false|false|true"

check "no replay: nothing set" "$NONE" "$(run --)"
check "--offline-replay" "$REPLAY" "$(run --offline-replay --)"
check "--offline-replay among other flags" "$REPLAY" "$(run --foo --offline-replay bar --)"
check "--offline-replay=1" "$REPLAY" "$(run --offline-replay=1 --)"
check "--offline-replay=true" "$REPLAY" "$(run --offline-replay=true --)"
check "--offline-replay=false" "$NONE" "$(run --offline-replay=false --)"
check "--offline-replay=0" "$NONE" "$(run --offline-replay=0 --)"
check "--offline-replay=00" "$NONE" "$(run --offline-replay=00 --)"
check "--offline-replay=-1" "$NONE" "$(run --offline-replay=-1 --)"
check "--offline-replay=f" "$NONE" "$(run --offline-replay=f --)"
check "--offline-replay=Off" "$NONE" "$(run --offline-replay=Off --)"
check "--offline-replay=+2" "$REPLAY" "$(run --offline-replay=+2 --)"
check "--offline-replay=yes" "$REPLAY" "$(run --offline-replay=yes --)"
check "the last flag wins: =1 then =0" "$NONE" "$(run --offline-replay=1 --offline-replay=0 --)"
check "the last flag wins: =0 then bare" "$REPLAY" "$(run --offline-replay=0 --offline-replay --)"
check "a false flag does not override MOLA_OFFLINE_REPLAY" "$REPLAY" \
  "$(run --offline-replay=0 -- MOLA_OFFLINE_REPLAY=true)"
check "MOLA_OFFLINE_REPLAY=true" "$REPLAY" "$(run -- MOLA_OFFLINE_REPLAY=true)"
check "MOLA_OFFLINE_REPLAY=1" "$REPLAY" "$(run -- MOLA_OFFLINE_REPLAY=1)"
check "MOLA_OFFLINE_REPLAY=+1" "$REPLAY" "$(run -- MOLA_OFFLINE_REPLAY=+1)"
check "MOLA_OFFLINE_REPLAY=010" "$REPLAY" "$(run -- MOLA_OFFLINE_REPLAY=010)"
check "MOLA_OFFLINE_REPLAY=0" "$NONE" "$(run -- MOLA_OFFLINE_REPLAY=0)"
check "MOLA_OFFLINE_REPLAY=false" "$NONE" "$(run -- MOLA_OFFLINE_REPLAY=false)"
check "MOLA_OFFLINE_REPLAY empty" "$NONE" "$(run -- MOLA_OFFLINE_REPLAY=)"
check "an exported value wins" "false|true|false|true" \
  "$(run --offline-replay -- MOLA_DROP_STALE_SCANS=true)"
check "no replay: an exported value passes through" "unset|unset|unset|false" \
  "$(run -- MOLA_INPUT_RAWLOG_READ_ALL_FIRST=false)"

exit "$FAILS"
