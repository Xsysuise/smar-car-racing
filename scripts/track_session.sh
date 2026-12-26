#!/usr/bin/env bash
# Local operator only. Explicit hardware handover powers the chassis even in preview.
set -eo pipefail
umask 077
cd "$(dirname "$0")/.."
[[ "$(pwd -P)" == "$HOME/xsysuise_racing/repo" ]] || exit 2
case "$#:${1:-}:${2:-}" in
    2:--hardware-handover:--preview|2:--hardware-handover:--onboard) ;;
    *) echo "需要现场交接。底盘会通电。用法 track_session.sh --hardware-handover --preview|--onboard" >&2; exit 2 ;;
esac
mode=$2
set --
source scripts/team_env.bash
[[ "$ROS_MASTER_URI" == http://127.0.0.1:11321 && "$ROS_HOSTNAME" == 127.0.0.1 ]]
systemctl --user is-active --quiet xsysuise-onboard.service
# Run both ROS launch trees in the vehicle's user manager. Losing SSH must not
# hang up a sensor or a planner that the local supervisor still needs.
if [[ -z "$INVOCATION_ID" || "$SCORPIO_TRACK_SESSION" != local ]]; then
    exec systemd-run --user --collect --unit=xsysuise-track --setenv=SCORPIO_TRACK_SESSION=local \
        --property=Restart=no --property=KillSignal=SIGINT --property=TimeoutStopSec=18 \
        /bin/bash "$PWD/scripts/track_session.sh" --hardware-handover "$mode"
fi
exec 8>"$TEAM_ROOT/run/hardware.lock"
flock -n 8 || exit 1
python3 -B - "$mode" <<'PY'
import os, socket, sys
from pathlib import Path
from competition.course import CALIBRATED
from telemetry.onboard import MASTER, ROOT, RaceMatcher
from car_packages.scorpio_web_teleop.scripts.guard_g6 import check

if sys.argv[1] == "--onboard" and not CALIBRATED:
    raise SystemExit("实车标定尚未放行")
if (ROOT / "run/onboard/active-run").exists():
    raise SystemExit("上轮停车未确认，禁止重新上电")
RaceMatcher(ROOT / "run/maps/competition")
for port in (11311, 11321, 8180):
    with socket.socket() as s:
        s.settimeout(0.3)
        if s.connect_ex(("127.0.0.1", port)) == 0:
            raise SystemExit(f"端口 {port} 正在使用，请先核实设备交接")
for dev in ("/dev/ydlidar", "/dev/CanBase", "/dev/ttyS0"):
    if not os.access(dev, os.R_OK | os.W_OK):
        raise SystemExit("设备不可用 " + dev)
    check(MASTER, Path(dev))
for dev in Path("/dev").glob("video[0-9]*"):
    check(MASTER, dev)
PY
# The driver launch owns its local master. Stopping either half stops the
# session. No automatic restart or automatic retry of a failed preflight.
roslaunch -p 11321 scorpio_web_teleop driver_g6.launch &
drivers=$!
nav=
cleanup() {
    trap - EXIT INT TERM
    if [[ -n "$nav" ]]; then kill -TERM "$nav" 2>/dev/null || true; fi
    kill -TERM "$drivers" 2>/dev/null || true
    wait || true
}
trap cleanup EXIT
trap 'exit 1' INT TERM
timeout 28s python3 -B - <<'PYREADY'
import time
import rosgraph

master = rosgraph.Master("/team_launch_check")
while True:
    try:
        pubs = dict(master.getSystemState()[0])
        if all(len(pubs.get(t, [])) == 1 for t in ("/scan", "/odometry/filtered")):
            break
    except OSError:
        pass
    time.sleep(0.4)
PYREADY
bash scripts/race_stack.sh "$mode" &
nav=$!
wait -n "$nav" "$drivers"
