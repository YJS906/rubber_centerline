#!/usr/bin/env bash
set -euo pipefail
RUBBER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$RUBBER_ROOT"
RUBBER_DISTRO="${ROS_DISTRO:-humble}"
if [[ ! -f "/opt/ros/$RUBBER_DISTRO/setup.bash" ]]; then
  echo "Missing ROS 2 $RUBBER_DISTRO. See README.md." >&2
  exit 1
fi
if [[ ! -f vendor/urinay/include/structures/Trace.hpp ]]; then
  echo 'Missing bundled Urinay source. Restore it from this repository.' >&2
  exit 1
fi
set +u
source "/opt/ros/$RUBBER_DISTRO/setup.bash"
set -u
export CMAKE_BUILD_PARALLEL_LEVEL="${RUBBER_BUILD_JOBS:-2}"
colcon --log-base "$RUBBER_ROOT/log_cpp" build --base-paths "$RUBBER_ROOT/packages" \
  --packages-select rubber_control_msgs rubber_cone_cpp rubber_control \
  --build-base "$RUBBER_ROOT/build_cpp" --install-base "$RUBBER_ROOT/install_cpp" \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3
