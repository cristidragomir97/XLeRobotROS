#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD/tools${PYTHONPATH:+:$PYTHONPATH}"
viewer_env="$PWD/mac/.venv"
if [[ ! -x "$viewer_env/bin/mjpython" ]]; then
    python_bin="${XLEROBOT_MAC_PYTHON:-python3.12}"
    if ! command -v "$python_bin" >/dev/null 2>&1; then
        echo "Install Python 3.12 or set XLEROBOT_MAC_PYTHON to its executable." >&2
        exit 1
    fi
    "$python_bin" -m venv "$viewer_env"
    "$viewer_env/bin/python" -m pip install -r mac/requirements-viewer.txt
fi
exec "$viewer_env/bin/mjpython" -m xlerobot_viewer "$@"
