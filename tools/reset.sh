#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ ! -x "$ROOT_DIR/venv/bin/python" ]]; then
  "$SCRIPT_DIR/init.sh"
fi

source "$ROOT_DIR/venv/bin/activate"
cd "$ROOT_DIR/stm32cube/artemis-fw"
python tools/artemis_flash.py reset "$@"

echo "artemis-fw ::: Codec has been soft reset"
