#!/usr/bin/env bash
# Run as a Humble client without importing the model environment.
set -eo pipefail
harness="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export FAST_RUA_PIPER_DATA="${FAST_RUA_PIPER_DATA:-$(dirname "$(dirname "$harness")")/fast_rua_piper_data}"
unset PYTHONHOME PYTHONPATH
export PYTHONNOUSERSITE=1
case " $* " in
    *" --demo "*) ;;
    *) source "${ROS_SETUP:-/opt/ros/humble/setup.bash}" ;;
esac
export PYTHONPATH="$harness/src${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m rua_harness.real.piper "$@"
