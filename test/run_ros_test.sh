#!/usr/bin/env bash
set -euo pipefail
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=187
bin="$1"
stamped="$2"
"$bin/burger_guard" --ros-args -p allow_motion:=true -p stamped_cmd_vel:="$stamped" &
guard_pid=$!
"$bin/burger_controller" --ros-args -p allow_motion:=true -p recording:=false -p stamped_cmd_vel:="$stamped" &
control_pid=$!
cleanup() {
  kill -INT "$control_pid" "$guard_pid" 2>/dev/null || true
  wait "$control_pid" "$guard_pid" 2>/dev/null || true
}
trap cleanup EXIT
"$bin/ros_test" --ros-args -p stamped_cmd_vel:="$stamped"
