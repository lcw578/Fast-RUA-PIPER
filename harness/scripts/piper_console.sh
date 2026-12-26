#!/usr/bin/env bash
# Match eval_piper.sh's data root and the robot observer's ROS network.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ -f "$root/harness/config/piper.env.sh" ]]; then
    source "$root/harness/config/piper.env.sh"
fi
common="$(git -C "$root" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)"
export FAST_RUA_PIPER_DATA="${FAST_RUA_PIPER_DATA:-$(dirname "$(dirname "${common:-$root/.git}")")/fast_rua_piper_data}"
unset PYTHONHOME PYTHONPATH ALLOW_MOTION
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY="${PIPER_LOCALHOST_ONLY:-0}"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export PYTHONPATH="$root/harness/src${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m rua_harness.real.piper.console "$@"
