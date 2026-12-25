#!/usr/bin/env bash
# Fast-forward the isolated checkout only. Never restart ROS or switch the active console.
set -euo pipefail
cd "$(dirname "$0")/.."
ip="${SCORPIO_IP:?Set SCORPIO_IP to the car IPv4 address}"
[[ "$ip" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || exit 2
ssh_args=(-i "$HOME/.ssh/id_ed25519_scorpio" -o StrictHostKeyChecking=yes -o BatchMode=yes -o IdentitiesOnly=yes -o ConnectTimeout=5)
remote="scorpio@$ip"
[[ "$(git branch --show-current)" == main && -z "$(git status --porcelain)" ]] || {
    echo "Commit changes on a clean main branch before deploying." >&2; exit 1;
}
sha="$(git rev-parse HEAD)"
ssh "${ssh_args[@]}" "$remote" 'bash -se' <<'SETUP'
umask 077
base=$HOME/xsysuise_racing
test ! -L "$base"
mkdir -p "$base/git"
cd "$base"
if [ ! -d git/team.git ]; then
    git init --bare -q git/team.git
    git --git-dir=git/team.git symbolic-ref HEAD refs/heads/main
fi
test ! -L repo
if [ -e repo ]; then
    test "$(git -C repo rev-parse --show-toplevel)" = "$base/repo"
    test "$(git -C repo branch --show-current)" = main
    test -z "$(git -C repo status --porcelain)"
fi
SETUP
printf -v ssh_cmd '%q ' ssh "${ssh_args[@]}"
GIT_SSH_COMMAND="$ssh_cmd" git push "$remote:xsysuise_racing/git/team.git" HEAD:refs/heads/main
ssh "${ssh_args[@]}" "$remote" "bash -se -- $sha" <<'DEPLOY'
umask 077
cd "$HOME/xsysuise_racing"
if [ ! -e repo ]; then
    git clone --no-hardlinks git/team.git repo
    git -C repo remote add github https://github.com/Xsysuise/smar-car-racing.git
fi
cd repo
test "$(git remote get-url origin)" = "$HOME/xsysuise_racing/git/team.git"
test -z "$(git status --porcelain)"
git fetch origin main
test "$(git rev-parse FETCH_HEAD)" = "$1"
git merge --ff-only FETCH_HEAD
test "$(git rev-parse HEAD)" = "$1"
git status -sb
DEPLOY
