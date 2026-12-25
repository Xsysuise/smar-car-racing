#!/bin/bash
# 车端调试数据录制（仅限本组 ROS master）
# 数据写在小车本地磁盘，不通过 WiFi 实时回传；结束后再 rsync 到本机。
set -uo pipefail

DIR=/home/scorpio/xsysuise_racing/run/debug_records
mkdir -p "$DIR"

start_record() {
  # ROS 的 setup.bash 在 set -u 下会因未定义变量提前退出
  set +u
  source /opt/ros/noetic/setup.bash >/dev/null 2>&1
  source "$HOME/xsysuise_racing/repo/scripts/team_env.bash" || exit 1
  set -u
  if [ -f "$DIR/record.pid" ] && kill -0 "$(cat "$DIR/record.pid")" 2>/dev/null; then
    echo "already recording pid=$(cat "$DIR/record.pid")"
    return 0
  fi
  local bag="$DIR/ros_$(date +%Y%m%d_%H%M%S).bag"
  nohup rosbag record -O "$bag" \
    /scan /tf /tf_static /odom /odometry/filtered /imu_data /cmd_vel /map \
    >"$DIR/record.log" 2>&1 &
  echo $! >"$DIR/record.pid"
  echo "recording $bag pid=$(cat "$DIR/record.pid")"
}

stop_record() {
  if [ -f "$DIR/record.pid" ]; then
    local pid
    pid=$(cat "$DIR/record.pid")
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
      # 大 bag 写索引需要时间，等它自己退出，避免下一个录制重叠
      for _ in $(seq 1 20); do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.5
      done
      if kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        sleep 1
      fi
      echo "stopped pid=$pid"
    else
      echo "pid=$pid not running"
    fi
    rm -f "$DIR/record.pid"
  else
    echo "not recording"
  fi
}

status_record() {
  if [ -f "$DIR/record.pid" ] && kill -0 "$(cat "$DIR/record.pid")" 2>/dev/null; then
    echo "recording pid=$(cat "$DIR/record.pid")"
  else
    echo "not recording"
  fi
  tail -3 "$DIR/record.log" 2>/dev/null || true
  ls -lh "$DIR"/*.bag* 2>/dev/null | tail -8 || true
}

case "${1:-status}" in
  start) start_record ;;
  stop) stop_record ;;
  status) status_record ;;
  *) echo "usage: $0 start|stop|status"; exit 2 ;;
esac
