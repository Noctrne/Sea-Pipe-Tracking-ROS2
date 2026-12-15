#!/usr/bin/env bash
# Run the three Day-2 lateral follow runs (reset pose before each run only).
# Captures one real /pipe/debug frame during each run and a rosbag for run 1.
set -eo pipefail

OUT_DIR="${1:?output_dir required}"
WS="$HOME/ros2_projects/pipetrackingros2_ws"
BAG_DIR="$WS/bags"
mkdir -p "$OUT_DIR" "$BAG_DIR"

set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

reset_pose() {
  local y="$1"
  gz service -s /world/pipa_underwater/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"bluerov2_heavy_pipe\", position: {x: 5.2, y: ${y}, z: -1.05}, orientation: {w: 1}"
}

run_one() {
  local run_id="$1" y0="$2" record_bag="$3"
  reset_pose "$y0" >/dev/null
  sleep 0.6
  local bag_pid="" bridge_pid=""
  if [ "$record_bag" = "1" ]; then
    ros2 run ros_gz_bridge parameter_bridge \
      '/world/pipa_underwater/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
      >"$OUT_DIR/pose_bridge.log" 2>&1 &
    bridge_pid=$!
    sleep 1.0
    rm -rf "$BAG_DIR/hari2_${run_id}"
    ros2 bag record -o "$BAG_DIR/hari2_${run_id}" \
      /pipe/offset /pipe/visible /pipe/info /world/pipa_underwater/pose/info \
      >"$OUT_DIR/rosbag_record.log" 2>&1 &
    bag_pid=$!
    sleep 1.0
  fi
  ros2 run pipe_tracker pipe_follow --ros-args \
    -p run_id:="$run_id" \
    -p csv_path:="$OUT_DIR/${run_id}.csv" \
    -p max_duration:=30.0 \
    -p target_x:=7.8 \
    -p max_x:=8.0 \
    >"$OUT_DIR/${run_id}.log" 2>&1 &
  local follow_pid=$!
  # wait for the control run to actually start
  for _ in $(seq 1 100); do
    if grep -q '\[FOLLOW-START\]' "$OUT_DIR/${run_id}.log" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  sleep 0.4
  timeout -k 2 6 ros2 run pipe_tracker save_image --ros-args \
    -p topic:=/pipe/debug -p out:="$OUT_DIR/${run_id}_debug.png" \
    >"$OUT_DIR/${run_id}_save_image.log" 2>&1 || true
  wait "$follow_pid"
  if [ -n "$bag_pid" ]; then
    kill -INT "$bag_pid" 2>/dev/null || true
    wait "$bag_pid" 2>/dev/null || true
  fi
  if [ -n "$bridge_pid" ]; then
    kill "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" 2>/dev/null || true
  fi
  sleep 2
}

run_one run1_awal_0m 0.0 1
run_one run2_awal_pos 0.4 0
run_one run3_awal_neg -0.4 0
