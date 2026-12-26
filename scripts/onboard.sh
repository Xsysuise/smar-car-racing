#!/usr/bin/env bash
# Only the team supervisor. No roscore, drivers, planner or goal is started here.
set -euo pipefail
cd "$(dirname "$0")/.."
test "$(pwd -P)" = "$HOME/xsysuise_racing/repo"
unit=xsysuise-onboard.service
case "${1:-status}" in
    install)
        test -z "$(git status --porcelain)"
        test -f "$HOME/xsysuise_racing/catkin_ws/devel/setup.bash"
        python3 -B -c 'import telemetry.onboard'
        dest="$HOME/.config/systemd/user/$unit"
        if [[ -e "$dest" || -L "$dest" ]]; then
            test "$(realpath "$dest")" = "$PWD/scripts/$unit"
        fi
        systemctl --user enable "$PWD/scripts/$unit"
        systemctl --user daemon-reload
        # Only start if absent. Updating source never restarts a live session.
        systemctl --user start "$unit"
        ;;
    status)
        systemctl --user is-active "$unit"
        printf '%s\n' '{"manual":false,"key":""}' | python3 -Bu -m telemetry.onboard client |
            python3 -c 'import json,sys; f=json.load(sys.stdin); print({k:f.get(k) for k in ("service","mission","relocation","preflight","autonomous")})'
        ;;
    *) echo 'Usage: bash scripts/onboard.sh [install|status]' >&2; exit 2 ;;
esac
