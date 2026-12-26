#!/usr/bin/env bash
# --robot --with-cameras --sam3 --task uses the current motion permissions.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/examples/eval/_common.sh"
if [[ -f "$ROOT/harness/config/piper.env.sh" ]]; then
    source "$ROOT/harness/config/piper.env.sh"
fi
if [[ -z "${FAST_RUA_PIPER_DATA:-}" ]]; then
    main_root="$ROOT"
    common_git_dir="$(git -C "$ROOT" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)"
    if [[ -n "$common_git_dir" ]]; then
        main_root="$(dirname -- "$common_git_dir")"
    fi
    export FAST_RUA_PIPER_DATA="$(dirname -- "$main_root")/fast_rua_piper_data"
fi
venv="${FAST_RUA_PIPER_HARNESS_ENV:-$FAST_RUA_PIPER_DATA/envs/fast_rua_piper_harness}"
python="${RUA_HARNESS_PYTHON:-$venv/bin/python}"
export PYTHONPATH="$ROOT/harness/src" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME
case " $* " in
    *" --check "*) ;;
    *)
        if [[ "$ALLOW_MOTION" == "1" ]]; then
            case " $* " in
                *" --robot "*)
                    case " $* " in
                        *" --allow-motion "*) ;;
                        *) set -- --allow-motion "$@" ;;
                    esac
                    ;;
            esac
        else
            case " $* " in
                *" --robot "*) ;;
                *) set -- --check "$@" ;;
            esac
        fi
        ;;
esac
exec "$python" -m rua_harness.real.piper --harness "$@"
