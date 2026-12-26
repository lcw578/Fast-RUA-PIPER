#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
ENV_PREFIX=${FAST_RUA_PIPER_HARNESS_ENV:-/data/conda/envs/fast_rua_piper_harness}
ENV_FILE="$REPO_ROOT/environment/fast-rua-piper-harness.yml"
REQUIREMENTS_FILE="$REPO_ROOT/harness/requirements.txt"

if ! command -v conda >/dev/null 2>&1; then
  echo "conda was not found on PATH" >&2
  exit 1
fi

if [[ ! -x "$ENV_PREFIX/bin/python" ]]; then
  conda env create --yes --prefix "$ENV_PREFIX" --file "$ENV_FILE"
fi

"$ENV_PREFIX/bin/python" -m pip install -r "$REQUIREMENTS_FILE"
printf 'Harness environment ready: %s\n' "$ENV_PREFIX"
printf 'Python: '
"$ENV_PREFIX/bin/python" --version
