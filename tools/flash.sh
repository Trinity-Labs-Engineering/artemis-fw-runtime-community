#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ ! -x "$ROOT_DIR/venv/bin/python" ]]; then
  "$SCRIPT_DIR/init.sh"
fi

source "$ROOT_DIR/venv/bin/activate"
cd "$ROOT_DIR/stm32cube/artemis-fw"

image="${ARTEMIS_FW_IMAGE:-}"
if [[ -z "$image" ]]; then
  image="images/artemis-fw_1_0.bin"
fi

if [[ -z "$image" || ! -f "$image" ]]; then
  echo "artemis-fw ::: No firmware image was found in stm32cube/artemis-fw/images" >&2
  exit 1
fi

if [[ $# -eq 0 ]]; then
  set -- --retry-baud 115200
fi
python -u tools/artemis_flash.py "$image" "$@"

echo "artemis-fw ::: Firmware has been flashed"
