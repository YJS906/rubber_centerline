#!/usr/bin/env bash
set -euo pipefail
RUBBER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$RUBBER_ROOT"
set +u
source /opt/ros/"${ROS_DISTRO:-humble}"/setup.bash
source "$RUBBER_ROOT/install_cpp/setup.bash"
set -u
colcon --log-base "$RUBBER_ROOT/log_cpp" test --base-paths "$RUBBER_ROOT/packages" \
  --build-base "$RUBBER_ROOT/build_cpp" --install-base "$RUBBER_ROOT/install_cpp" \
  --packages-select rubber_cone_cpp rubber_control --return-code-on-test-failure
colcon test-result --test-result-base "$RUBBER_ROOT/build_cpp" --all
