#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOOLS_DIR="$SCRIPT_DIR/tools"

usage() {
  cat <<'EOF'
Usage: ./main.sh <tool> [args...]

Available tools:
  creset
  flash
  init
  reset
EOF
}

if [[ $# -lt 1 ]]; then
  usage
  exit 1
fi

tool_name="$1"
shift

tool_script="$TOOLS_DIR/$tool_name.sh"

if [[ ! -f "$tool_script" ]]; then
  printf 'Unknown tool: %s\n\n' "$tool_name" >&2
  usage >&2
  exit 1
fi

exec "$tool_script" "$@"
