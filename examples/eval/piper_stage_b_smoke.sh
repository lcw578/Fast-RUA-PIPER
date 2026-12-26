#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/examples/eval/_common.sh"
export PYTHONPATH="$ROOT/harness/src${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export FAST_RUA_PIPER_DATA="${FAST_RUA_PIPER_DATA:-$(cd "$ROOT/../../.." && pwd)/fast_rua_piper_data}"
unset PYTHONHOME
if [[ "${ALLOW_MOTION:-0}" != "1" ]]; then
    echo "Set ALLOW_MOTION=1 to run the Stage B PiPER smoke test." >&2
    exit 2
fi
venv="${FAST_RUA_PIPER_HARNESS_ENV:-$FAST_RUA_PIPER_DATA/envs/fast_rua_piper_harness}"
python="${RUA_HARNESS_PYTHON:-$venv/bin/python}"
exec "$python" "$ROOT/examples/eval/piper_stage_b_smoke.py" "$@"
