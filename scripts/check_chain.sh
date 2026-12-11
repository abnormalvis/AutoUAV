#!/usr/bin/env bash
# Read-only chain check: VIO -> bridge -> /localization/odometry -> EGO/px4ctrl, plus
# consistency with PX4. Prints PASS/FAIL per item; attach the output when reporting issues.
#   scripts/check_chain.sh [schurvins|openvins|vins_fusion]
set -uo pipefail
RM_STAGE=check
. "$(dirname "$(readlink -f "$0")")/common.sh"
rm_source_rm_drone

LOCALIZATION="${1:-${LOCALIZATION:-schurvins}}"
case "$LOCALIZATION" in
  schurvins) VIO_TOPIC="${VIO_TOPIC:-/svo/pose_imu}" ;;
  openvins)  VIO_TOPIC="${VIO_TOPIC:-/ov_msckf/odomimu}" ;;
  vins_fusion) VIO_TOPIC="${VIO_TOPIC:-/vins_estimator/odometry}" ;;
  *) echo "unknown localization $LOCALIZATION"; exit 2 ;;
esac

FAILS=0
pass() { echo "PASS  $*"; }
fail() { echo "FAIL  $*"; FAILS=$((FAILS + 1)); }

rostopic list >/dev/null 2>&1 || { echo "FAIL  ROS master not reachable"; exit 1; }

# check_rate <topic> <min_hz>
check_rate() {
  local out hz
  out=$(timeout 6 rostopic hz -w 20 "$1" 2>/dev/null | grep "average rate" | tail -1)
  hz=$(echo "$out" | awk '{print $3}')
  if [ -z "$hz" ]; then fail "$1 no messages"; return; fi
  if awk -v h="$hz" -v m="$2" 'BEGIN{exit !(h>=m)}'; then pass "$1 ${hz}Hz (>= $2)"; else fail "$1 ${hz}Hz (< $2)"; fi
}

ODOM_TOPIC="${ODOM_TOPIC:-/localization/odometry}"
check_rate "${CAM0_TOPIC:-/camera/infra1/image_rect_raw}" 15
check_rate "${CAM1_TOPIC:-/camera/infra2/image_rect_raw}" 15
check_rate "${IMU_TOPIC:-/mavros/imu/data_raw}" 90
check_rate "$VIO_TOPIC" 10
check_rate "$ODOM_TOPIC" 10
check_rate /mavros/vision_pose/pose 10

# Check both MAVROS inputs; the pose input must have a single publisher and the
# alternative odometry input must have none for this launch's default mode.
publisher_count() {
  rostopic info "$1" 2>/dev/null | awk '
    /^Publishers:/ { in_publishers=1; next }
    /^Subscribers:/ { in_publishers=0 }
    in_publishers && /^[[:space:]]*\*/ { count++ }
    END { print count+0 }'
}
pose_publishers=$(publisher_count /mavros/vision_pose/pose)
odom_publishers=$(publisher_count /mavros/odometry/in)
if [ "$pose_publishers" -eq 1 ] && [ "$odom_publishers" -eq 0 ]; then
  pass "one MAVROS vision pose publisher, no odometry/in publisher"
else
  fail "MAVROS external vision publishers: pose=$pose_publishers odometry/in=$odom_publishers"
fi

valid=$(timeout 3 rostopic echo -n 1 /vins_mavros_bridge/valid 2>/dev/null | grep -m1 "data:" | awk '{print $2}')
[ "$valid" = "True" ] || [ "$valid" = "true" ] \
  && pass "/vins_mavros_bridge/valid true" \
  || fail "/vins_mavros_bridge/valid = ${valid:-none}"

connected=$(timeout 3 rostopic echo -n 1 /mavros/state 2>/dev/null | grep -m1 "connected:" | awk '{print $2}')
[ "$connected" = "True" ] || [ "$connected" = "true" ] && pass "FCU connected" || fail "FCU not connected"

# Downstream nodes must read the bridge output, not a raw VIO topic.
for n in "/drone_${DRONE_ID:-0}_ego_planner_node" /px4ctrl; do
  if rosnode list 2>/dev/null | grep -q "^${n}$"; then
    if rosnode info "$n" 2>/dev/null | grep -Fq "$ODOM_TOPIC"; then
      pass "$n subscribes $ODOM_TOPIC"
    else
      fail "$n does not subscribe $ODOM_TOPIC"
    fi
  else
    fail "node $n not running"
  fi
done

# Offset between PX4 local position and the VIO output: grows if EKF2 rejects external vision.
read -r vx vy vz < <(timeout 3 rostopic echo -n 1 "$ODOM_TOPIC/pose/pose/position" 2>/dev/null | awk '/^x:|^y:|^z:/{printf "%s ", $2}')
read -r px py pz < <(timeout 3 rostopic echo -n 1 /mavros/local_position/pose/pose/position 2>/dev/null | awk '/^x:|^y:|^z:/{printf "%s ", $2}')
if [ -n "${vx:-}" ] && [ -n "${px:-}" ]; then
  d=$(awk -v a="$vx" -v b="$vy" -v c="$vz" -v x="$px" -v y="$py" -v z="$pz" 'BEGIN{printf "%.3f", sqrt((a-x)^2+(b-y)^2+(c-z)^2)}')
  echo "INFO  PX4 vs VIO position offset ${d}m (origins may differ; not proof of fusion)"
else
  fail "could not read positions for consistency check"
fi

echo "---"
[ "$FAILS" -eq 0 ] && echo "ALL PASS" || echo "$FAILS check(s) failed"
exit "$FAILS"
