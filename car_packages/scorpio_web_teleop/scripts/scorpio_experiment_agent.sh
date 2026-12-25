#!/bin/bash
# Car-side experiment recorder agent (Scorpio / ROS Noetic).
#
# Run on the car after sourcing scripts/team_env.bash. It records:
#   - rosbag of configured topics (default includes /scan, /tf, /map, /cmd_vel)
#   - one JSONL metrics sample every --interval seconds
#   - rosparam, node/topic lists, tf_monitor snapshot, ROS logs
#   - latest map files
#
# It does NOT start/stop mapping or drive the robot. It only observes/records.
#
# Commands:
#   scorpio_experiment_agent.sh start --run-id ID [--topics "..."] [--interval 5]
#                                   [--bag-split 300] [--no-bag]
#   scorpio_experiment_agent.sh stop --run-id ID
#   scorpio_experiment_agent.sh status [--run-id ID]
set -uo pipefail

ROOT="${SCORPIO_EXPERIMENT_ROOT:-/home/scorpio/xsysuise_racing/run/experiments}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_TOPICS="/scan /tf /tf_static /odometry/filtered /imu_data /cmd_vel /map /rosout /ackermann_cmd /amcl_pose /move_base/status /move_base/result"

case "${1:-}" in
  -h|--help) sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
esac
ACTION="${1:-status}"
shift || true
RUN_ID=""
TOPICS="$DEFAULT_TOPICS"
INTERVAL=5
BAG_SPLIT=300
NO_BAG=0

while [ $# -gt 0 ]; do
  case "$1" in
    --run-id) shift; RUN_ID="${1:-}" ;;
    --topics) shift; TOPICS="${1:-}" ;;
    --interval) shift; INTERVAL="${1:-5}" ;;
    --bag-split) shift; BAG_SPLIT="${1:-300}" ;;
    --no-bag) NO_BAG=1 ;;
    -h|--help) sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done

if [ -z "$RUN_ID" ] && [ "$ACTION" != "status" ]; then
  echo "--run-id is required" >&2
  exit 2
fi
if [[ -n "$RUN_ID" && ! "$RUN_ID" =~ ^[A-Za-z0-9_][A-Za-z0-9_-]*$ ]]; then exit 2; fi
RUN="$ROOT/$RUN_ID"

source_ros() {
  # setup.bash is not set -u safe
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash >/dev/null 2>&1 || true
  # shellcheck disable=SC1091
  source "$HOME/xsysuise_racing/repo/scripts/team_env.bash" || exit 1
  set -u
}

pid_alive() {
  [ -f "$1" ] && kill -0 "$(cat "$1" 2>/dev/null)" 2>/dev/null
}

collect_start_meta() {
  source_ros
  {
    echo "run_id=$RUN_ID"
    echo "started_at=$(date '+%F %T %z')"
    echo "hostname=$(hostname)"
    echo "kernel=$(uname -a)"
    echo "ros_distro=$(rosversion -d 2>/dev/null || echo unknown)"
    echo "ips=$(hostname -I 2>/dev/null)"
    echo "topics=$TOPICS"
    echo "interval=$INTERVAL"
    echo "bag_split=$BAG_SPLIT no_bag=$NO_BAG"
    echo "--- interfaces ---"
    ip -brief addr show 2>/dev/null || true
    echo "--- wifi ---"
    LC_ALL=C nmcli -t -f DEVICE,STATE,CONNECTION device status 2>/dev/null | grep -E 'wlp|wifi|ethernet' || true
    iw dev wlp2s0 info 2>/dev/null | grep -E 'ssid|type|channel' || true
    echo "--- processes before ---"
    ps -eo pid,etime,cmd | grep xsysuise_racing | grep -E '[r]oslaunch|[r]oscore|[s]lam_gmapping|[w]eb_teleop|[y]dlidar' || true
  } >"$RUN/start_meta.txt" 2>&1

  rosparam dump "$RUN/params_start.yaml" >/dev/null 2>&1 || true
  rosnode list >"$RUN/nodes_start.txt" 2>&1 || true
  rostopic list >"$RUN/topics_start.txt" 2>&1 || true
  timeout 4 rosrun tf tf_monitor >"$RUN/tf_monitor_start.txt" 2>&1 || true
  for n in /slam_gmapping /web_teleop /scorpio_base_driver /ydlidar; do
    {
      echo "===== $n ====="
      timeout 3 rosnode info "$n" 2>&1 || true
    } >>"$RUN/node_info_start.txt"
  done
}

collect_end_meta() {
  source_ros
  rosparam dump "$RUN/params_end.yaml" >/dev/null 2>&1 || true
  rosnode list >"$RUN/nodes_end.txt" 2>&1 || true
  rostopic list >"$RUN/topics_end.txt" 2>&1 || true
  timeout 4 rosrun tf tf_monitor >"$RUN/tf_monitor_end.txt" 2>&1 || true
  {
    for b in "$RUN"/bag/*.bag; do
      [ -f "$b" ] || continue
      echo "===== $b ====="
      timeout 15 rosbag info "$b" 2>&1 || true
    done
  } >"$RUN/bag_info.txt" 2>&1
  {
    echo "stopped_at=$(date '+%F %T %z')"
    echo "--- processes after ---"
    ps -eo pid,etime,cmd | grep xsysuise_racing | grep -E '[r]oslaunch|[r]oscore|[s]lam_gmapping|[w]eb_teleop|[y]dlidar' || true
    echo "--- disk ---"
    df -h / 2>/dev/null || true
  } >>"$RUN/start_meta.txt"
}

copy_logs_and_maps() {
  LATEST="$HOME/xsysuise_racing/run/logs/latest"
  if [ -d "$LATEST" ]; then
    find -H "$LATEST" -maxdepth 1 -type f \( -name '*.log' -o -name '*.txt' \) \
      -exec cp -a {} "$RUN/ros_logs/" \; 2>/dev/null || true
  fi
  mkdir -p "$RUN/maps"
  cp -a "$HOME"/xsysuise_racing/run/maps/auto_map.pgm "$HOME"/xsysuise_racing/run/maps/auto_map.yaml "$RUN/maps/" 2>/dev/null || true
  cp -a "$HOME"/xsysuise_racing/run/maps/competition/map.pgm "$HOME"/xsysuise_racing/run/maps/competition/map.yaml "$RUN/maps/" 2>/dev/null || true
}

start() {
  if pid_alive "$RUN/metrics.pid" || pid_alive "$RUN/bag.pid"; then
    echo "already running run_id=$RUN_ID"
    return 0
  fi
  mkdir -p "$RUN/bag" "$RUN/ros_logs" "$RUN/maps"
  rm -f "$RUN/STOP"
  date '+%F %T %z' >"$RUN/started_at"
  printf '%s\n' "$TOPICS" >"$RUN/topics.txt"
  collect_start_meta

  # Metrics collector runs regardless of rosbag success.
  nohup python3 "$SCRIPT_DIR/scorpio_experiment_metrics.py" \
    --out "$RUN/car_metrics.jsonl" \
    --run-dir "$RUN" \
    --interval "$INTERVAL" \
    --stop-file "$RUN/STOP" \
    --hz-every 3 --map-every 10 --min-disk-gb 2 \
    >"$RUN/metrics.log" 2>&1 &
  echo $! >"$RUN/metrics.pid"

  if [ "$NO_BAG" -eq 0 ]; then
    if [ "$BAG_SPLIT" -gt 0 ]; then
      nohup rosbag record -O "$RUN/bag/ros.bag" --split --duration="$BAG_SPLIT" $TOPICS \
        >"$RUN/rosbag.log" 2>&1 &
    else
      nohup rosbag record -O "$RUN/bag/ros.bag" $TOPICS \
        >"$RUN/rosbag.log" 2>&1 &
    fi
    echo $! >"$RUN/bag.pid"
  fi

  ln -sfn "$RUN" "$ROOT/latest" 2>/dev/null || true
  echo "started run_id=$RUN_ID dir=$RUN"
  echo "bag_pid=$(cat "$RUN/bag.pid" 2>/dev/null || echo none) metrics_pid=$(cat "$RUN/metrics.pid" 2>/dev/null || echo none)"
}

stop() {
  [ -d "$RUN" ] || { echo "run dir not found: $RUN" >&2; exit 1; }
  touch "$RUN/STOP"
  if pid_alive "$RUN/bag.pid"; then
    pid=$(cat "$RUN/bag.pid")
    kill -INT "$pid" 2>/dev/null || true
    for _ in $(seq 1 30); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.5
    done
    kill -0 "$pid" 2>/dev/null && kill -TERM "$pid" 2>/dev/null || true
    echo "bag stopped pid=$pid"
  fi
  if pid_alive "$RUN/metrics.pid"; then
    pid=$(cat "$RUN/metrics.pid")
    kill -TERM "$pid" 2>/dev/null || true
    for _ in $(seq 1 10); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.3
    done
    echo "metrics stopped pid=$pid"
  fi
  collect_end_meta
  copy_logs_and_maps
  date '+%F %T %z' >"$RUN/stopped_at"
  rm -f "$RUN/STOP" "$RUN/agent.pid" "$RUN/bag.pid" "$RUN/metrics.pid"
  echo "stopped run_id=$RUN_ID dir=$RUN"
  du -sh "$RUN" 2>/dev/null || true
  ls -lh "$RUN"/bag/*.bag 2>/dev/null | tail -8 || true
}

status() {
  if [ -z "$RUN_ID" ]; then
    if [ -L "$ROOT/latest" ]; then
      RUN=$(readlink -f "$ROOT/latest")
      RUN_ID=$(basename "$RUN")
    else
      echo "no run-id and no latest run" >&2
      exit 1
    fi
  fi
  echo "run_id=$RUN_ID"
  echo "run_dir=$RUN"
  echo "agent=$( (pid_alive "$RUN/metrics.pid" || pid_alive "$RUN/bag.pid") && echo running || echo off)"
  echo "bag=$(pid_alive "$RUN/bag.pid" && echo recording || echo off)"
  echo "metrics=$(pid_alive "$RUN/metrics.pid" && echo running || echo off)"
  echo "metrics_samples=$([ -f "$RUN/car_metrics.jsonl" ] && wc -l <"$RUN/car_metrics.jsonl" || echo 0)"
  echo "bag_size=$(du -sh "$RUN/bag" 2>/dev/null | awk '{print $1}' || echo 0)"
  echo "last_metric=$(tail -1 "$RUN/car_metrics.jsonl" 2>/dev/null || true)"
  echo "disk=$(df -h / | awk 'NR==2 {print $4}')"
  echo "stopped_at=$(cat "$RUN/stopped_at" 2>/dev/null || echo active)"
}

case "$ACTION" in
  start) start ;;
  stop) stop ;;
  status) status ;;
  *) echo "usage: $0 start|stop|status" >&2; exit 2 ;;
esac
