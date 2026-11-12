#!/usr/bin/env bash
set -euo pipefail
LIGHT_CPP_RUBBER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$LIGHT_CPP_RUBBER_ROOT/scripts/run_cpp_rubber.sh" "$@"
