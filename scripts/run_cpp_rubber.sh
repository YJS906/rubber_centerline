#!/usr/bin/env bash
set -euo pipefail
RUBBER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$RUBBER_ROOT/install_cpp/setup.bash" ]]; then
  echo 'Build first: ./scripts/build_cpp.sh' >&2
  exit 1
fi
set +u
source "$RUBBER_ROOT/install_cpp/setup.bash"
set -u
exec ros2 launch rubber_control cpp_rubber.launch.py "$@"
