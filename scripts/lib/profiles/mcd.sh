# MCD, the Multi-Campus Dataset (https://mcdviral.github.io/): day sequences
# from two rigs, each sensor in its own ROS 1 bag (<seq>_<sensor>.bag):
#   atv  NTU, an all-terrain vehicle: Ouster OS1-128 + VectorNav VN100
#   hhs  KTH and TUHH, a hand-held rig: Ouster OS1-64 + VectorNav VN200
# The rig follows from the LiDAR bag found (os1_128 or os1_64); MCD_RIG=atv|hhs
# forces it. The profile takes a sequence directory, or the LiDAR bag (the IMU
# bag is then found next to it), or both bags.
#
# There is no /tf in the bags, so the sensor poses are fixed here from the
# dataset's calibration (atv_calib.yaml, hhs_calib.yaml: T_body_sensor, the
# body being the IMU, z down). base_link is the LiDAR (os_sensor, z up) and the
# IMU pose below is T_lidar_imu. The ground truth tracks the IMU (the body), on
# the sensors' clock.
#
# The Ouster driver stamps each cloud at the END of its sweep, with per-point
# times counted from the sweep start (dataset documentation: t = t_header - 0.1
# + t_point): MOLA_LIDAR_TIME_OFFSET moves the stamps back to the sweep start.

mola_lo_profile_usage() {
  echo "Error: An MCD sequence directory or its Ouster '.bag' file is required."
  echo "Usage: $0 /path/to/<sequence>[/<sequence>_os1_64.bag [<sequence>_vn200.bag]] [additional flags]"
  echo ""
  echo "Environment variables:"
  echo "  MCD_RIG   atv (NTU, OS1-128 + VN100) or hhs (KTH/TUHH, OS1-64 + VN200);"
  echo "            default: from the name of the LiDAR bag"
}

mola_lo_profile_resolve() {
  # The input (a directory or up to two bags) comes first; everything from the
  # first other argument on is forwarded unchanged, so an option value ending
  # in .bag is not taken for an input.
  local -a args=()
  MOLA_LO_EXTRA_ARGS=()
  local arg
  local in_inputs=1
  for arg in "$@"; do
    if [ "$in_inputs" -eq 1 ] && { [ "${#args[@]}" -eq 0 ] || [[ "$arg" == *.bag ]]; }; then
      args+=("$arg")
    else
      in_inputs=0
      MOLA_LO_EXTRA_ARGS+=("$arg")
    fi
  done

  : "${MOLA_LIDAR_TOPIC:=/os_cloud_node/points}"
  : "${MOLA_TF_BASE_LINK:=os_sensor}"
  export MOLA_LIDAR_TOPIC MOLA_TF_BASE_LINK

  # Real per-point times and a separate IMU: de-skew with the IMU and take the
  # initial pitch and roll from the accelerometer. The IMU messages also carry
  # the VectorNav's own orientation, referenced to a z-down world: used for
  # the initial leveling it would start the run upside down, so it is neither
  # used there nor fused by the smoother.
  : "${MOLA_DESKEW_METHOD:=MotionCompensationMethod::IMU}"
  : "${MOLA_LO_INITIAL_LOCALIZATION_METHOD:=InitLocalization::PitchAndRollFromIMU}"
  : "${MOLA_LO_INITIAL_IMU_USE_ORIENTATION:=false}"
  : "${MOLA_IMU_ATTITUDE_SIGMA:=0}"
  export MOLA_DESKEW_METHOD MOLA_LO_INITIAL_LOCALIZATION_METHOD
  export MOLA_LO_INITIAL_IMU_USE_ORIENTATION MOLA_IMU_ATTITUDE_SIGMA

  if mola_lo_tuned; then
    # Against the default weight of the cells, absolute error 0.65x to 0.8x on
    # tuhh_day_04 and 0.85x to 0.9x on ntu_day_02.
    mola_lo_use_strong_cells
  fi

  # The input: a directory, or the LiDAR bag with or without the IMU bag.
  local dir
  local lidar_bag=""
  local imu_bag=""
  if [ "${#args[@]}" -eq 0 ] || [ -z "${args[0]}" ]; then
    mola_lo_profile_usage
    return 1
  fi
  if [ -d "${args[0]}" ]; then
    dir=${args[0]%/}
  else
    dir=$(dirname -- "${args[0]}")
    for arg in "${args[@]}"; do
      case "$arg" in
        *_os1_*.bag) lidar_bag=$arg ;;
        *_vn100.bag | *_vn200.bag) imu_bag=$arg ;;
      esac
    done
  fi
  if [ -z "$lidar_bag" ]; then
    lidar_bag=$(compgen -G "$dir/*_os1_128.bag" | head -n 1 || true)
    if [ -z "$lidar_bag" ]; then
      lidar_bag=$(compgen -G "$dir/*_os1_64.bag" | head -n 1 || true)
    fi
  fi
  if [ -z "$lidar_bag" ] || [ ! -f "$lidar_bag" ]; then
    echo "Error: no Ouster bag (<sequence>_os1_128.bag or <sequence>_os1_64.bag) found from '${args[0]}'." >&2
    return 1
  fi

  local rig=${MCD_RIG:-}
  if [ -z "$rig" ]; then
    case "$lidar_bag" in
      *_os1_128.bag) rig=atv ;;
      *_os1_64.bag) rig=hhs ;;
      *)
        echo "Error: cannot tell the MCD rig from '$lidar_bag': set MCD_RIG=atv or MCD_RIG=hhs." >&2
        return 1
        ;;
    esac
  fi

  # The hand-held rig has 14 ms more between its LiDAR and its IMU. The published
  # reference follows the stamps of its LiDAR: to compare with it, add 0.014 s to
  # the stamps of the estimated trajectory.
  if [ "$rig" = hhs ]; then
    : "${MOLA_LIDAR_TIME_OFFSET:=-0.114}"
  else
    : "${MOLA_LIDAR_TIME_OFFSET:=-0.1}"
  fi
  export MOLA_LIDAR_TIME_OFFSET

  # T_lidar_imu (x y z [m], yaw pitch roll [deg]) from the dataset's calibration.
  local imu_name
  local pose
  case "$rig" in
    atv)
      imu_name=vn100
      pose="0.060469 -0.012833 -0.021022 0.1993 0.6240 179.4239"
      ;;
    hhs)
      imu_name=vn200
      pose="0.048469 -0.031310 -0.018761 -0.6398 0.3982 -178.3993"
      ;;
    *)
      echo "Error: unknown MCD_RIG='$rig' (expected atv or hhs)." >&2
      return 1
      ;;
  esac
  if [ -z "$imu_bag" ]; then
    local seq
    seq=$(basename -- "$lidar_bag")
    seq=${seq%_os1_*.bag}
    imu_bag="$(dirname -- "$lidar_bag")/${seq}_${imu_name}.bag"
  fi
  if [ ! -f "$imu_bag" ]; then
    echo "Error: IMU bag '$imu_bag' not found." >&2
    return 1
  fi

  : "${MOLA_IMU_TOPIC:=/$imu_name/imu}"
  export MOLA_IMU_TOPIC

  local x
  local y
  local z
  local yaw
  local pitch
  local roll
  read -r x y z yaw pitch roll <<<"$pose"
  : "${MOLA_USE_FIXED_LIDAR_POSE:=1}"
  : "${MOLA_USE_FIXED_IMU_POSE:=1}"
  export MOLA_USE_FIXED_LIDAR_POSE MOLA_USE_FIXED_IMU_POSE
  : "${LIDAR_POSE_X:=0}" ; : "${LIDAR_POSE_Y:=0}" ; : "${LIDAR_POSE_Z:=0}"
  : "${LIDAR_POSE_YAW:=0}" ; : "${LIDAR_POSE_PITCH:=0}" ; : "${LIDAR_POSE_ROLL:=0}"
  : "${IMU_POSE_X:=$x}" ; : "${IMU_POSE_Y:=$y}" ; : "${IMU_POSE_Z:=$z}"
  : "${IMU_POSE_YAW:=$yaw}" ; : "${IMU_POSE_PITCH:=$pitch}" ; : "${IMU_POSE_ROLL:=$roll}"
  export LIDAR_POSE_X LIDAR_POSE_Y LIDAR_POSE_Z
  export LIDAR_POSE_YAW LIDAR_POSE_PITCH LIDAR_POSE_ROLL
  export IMU_POSE_X IMU_POSE_Y IMU_POSE_Z
  export IMU_POSE_YAW IMU_POSE_PITCH IMU_POSE_ROLL

  mola_lo_use_smoother || return 1

  mola_lo_bag_slots "$lidar_bag" "$imu_bag" || return 1
  MOLA_LO_LAUNCH_FILE=lidar_odometry_from_rosbag1.yaml
  MOLA_LO_CLI_INPUT=(--input-rosbag1 "$MOLA_LO_BAGS_JOINED")
}
