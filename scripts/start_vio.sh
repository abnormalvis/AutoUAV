#!/usr/bin/env bash
# VIO estimator. LOCALIZATION=schurvins runs SchurVINS from svo_ws (separate
# workspace, must not share an overlay with catkin_ws); openvins runs ov_msckf.
set -euo pipefail
RM_STAGE=vio
. "$(dirname "$(readlink -f "$0")")/common.sh"
rm_wait_ros

LOCALIZATION="${LOCALIZATION:-schurvins}"
IMU_TOPIC="${IMU_TOPIC:-/mavros/imu/data_raw}"
CAM0_TOPIC="${CAM0_TOPIC:-/camera/infra1/image_rect_raw}"
CAM1_TOPIC="${CAM1_TOPIC:-/camera/infra2/image_rect_raw}"

case "$LOCALIZATION" in
  schurvins)
    rm_wait_topic "$CAM0_TOPIC" 90
    rm_wait_topic "$IMU_TOPIC" 60
    rm_source_svo
    : "${SVO_LAUNCH:=$ROOT_DIR/config/d430_schurvins/live_d430_px4imu.launch}"
    exec roslaunch "$SVO_LAUNCH" \
      cam0_topic:="$CAM0_TOPIC" cam1_topic:="$CAM1_TOPIC" imu_topic:="$IMU_TOPIC"
    ;;
  openvins)
    rm_source_rm_drone
    : "${OV_CONFIG:?set OV_CONFIG (estimator_config.yaml) in $RM_ENV_FILE}"
    [ -f "$OV_CONFIG" ] || { rm_log "OpenVINS config not found: $OV_CONFIG"; exit 1; }
    case "${OV_MODE:-mono}" in
      mono)
        rm_wait_topic "$CAM0_TOPIC" 90
        rm_wait_topic "$IMU_TOPIC" 60
        exec roslaunch ov_msckf subscribe.launch config_path:="$OV_CONFIG" \
          topic_camera0:="$CAM0_TOPIC" topic_imu:="$IMU_TOPIC" use_stereo:=false max_cameras:=1
        ;;
      stereo)
        rm_wait_topic "$CAM0_TOPIC" 90
        rm_wait_topic "$CAM1_TOPIC" 90
        rm_wait_topic "$IMU_TOPIC" 60
        exec roslaunch "$ROOT_DIR/launch/openvins_stereo.launch" config_path:="$OV_CONFIG" \
          cam0_topic:="$CAM0_TOPIC" cam1_topic:="$CAM1_TOPIC" imu_topic:="$IMU_TOPIC"
        ;;
      *) rm_log "unknown OV_MODE=${OV_MODE}; expected mono or stereo"; exit 2 ;;
    esac
    ;;
  vins_fusion)
    rm_log "start VINS-Fusion separately; this script does not launch its estimator"
    exit 2
    ;;
  *) rm_log "unknown LOCALIZATION=$LOCALIZATION"; exit 2 ;;
esac
