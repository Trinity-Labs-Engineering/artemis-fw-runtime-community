#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
VENV_DIR="$ROOT_DIR/venv"

PYTHON_BIN="${PYTHON_BIN:-}"
if [[ -z "$PYTHON_BIN" ]]; then
  if command -v python3 >/dev/null 2>&1; then
    PYTHON_BIN="$(command -v python3)"
  elif command -v python >/dev/null 2>&1; then
    PYTHON_BIN="$(command -v python)"
  else
    echo "artemis-fw ::: Python 3 is required to initialise firmware tools." >&2
    exit 1
  fi
fi

"$PYTHON_BIN" -m venv "$VENV_DIR"
if [[ "${ARTEMIS_SKIP_PIP_UPGRADE:-0}" != "1" ]]; then
  "$VENV_DIR/bin/python" -m pip install --upgrade pip
fi
"$VENV_DIR/bin/python" -m pip install -r "$ROOT_DIR/requirements.txt"
chmod +x "$ROOT_DIR/main.sh" "$SCRIPT_DIR/flash.sh" "$SCRIPT_DIR/reset.sh" "$SCRIPT_DIR/creset.sh"

echo "artemis-fw ::: ./main.sh flash can now be run"
