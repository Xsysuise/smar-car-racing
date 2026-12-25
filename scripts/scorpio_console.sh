#!/usr/bin/env bash
# Scorpio 可视化控制台启动器
#
#   scripts/scorpio_console.sh              # 默认 127.0.0.1:8091；有桌面则打开浏览器
#   scripts/scorpio_console.sh --open       # 强制打开浏览器
#   scripts/scorpio_console.sh --no-open    # 不开浏览器，仍启动本机 RViz
#   scripts/scorpio_console.sh --no-rviz-window  # 仅保留网页内嵌 RViz
#   scripts/scorpio_console.sh --port 8091
#
# 首页使用本组 SSH 观测进程。仅在另配接管地址并手动确认时才开放低速遥控。
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
HOST="${SCORPIO_CONSOLE_HOST:-127.0.0.1}"
PORT="${SCORPIO_CONSOLE_PORT:-8091}"
OPEN="auto"
RVIZ_ARGS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --host) shift; HOST="${1:-127.0.0.1}" ;;
    --port) shift; PORT="${1:-8091}" ;;
    --open) OPEN=1 ;;
    --no-open) OPEN=0 ;;
    --no-rviz-window) RVIZ_ARGS+=(--no-rviz-window) ;;
    -h|--help) sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
  shift
done

if ! command -v python3 >/dev/null 2>&1; then
  echo "需要 python3" >&2
  exit 1
fi
if [ ! -f "$ROOT/console/server.py" ]; then
  echo "缺少 console/server.py" >&2
  exit 1
fi

OPEN_ARGS=()
if [ "$OPEN" = "1" ]; then
  OPEN_ARGS+=(--open)
elif [ "$OPEN" = "auto" ] && { [ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ]; }; then
  OPEN_ARGS+=(--open)
fi

echo "Scorpio 控制台: http://${HOST}:${PORT}/"
echo "离线演练: http://${HOST}:${PORT}/race"
echo "实车日志: http://${HOST}:${PORT}/telemetry"
echo "设备与遥控: http://${HOST}:${PORT}/tools"
echo "本组说明: http://${HOST}:${PORT}/api/docs/old"
echo "按 Ctrl-C 停止。"
exec python3 "$ROOT/console/server.py" --host "$HOST" --port "$PORT" "${OPEN_ARGS[@]}" "${RVIZ_ARGS[@]}"
