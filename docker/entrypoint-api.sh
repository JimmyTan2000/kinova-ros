#!/usr/bin/env bash
set -euo pipefail

# ROS setup scripts may reference optional vars that are unset under `set -u`.
# Temporarily relax nounset while sourcing them.
set +u
source /opt/ros/jazzy/setup.bash
set -u

cd /ws

ROSDEP_AUTO_INSTALL="${ROSDEP_AUTO_INSTALL:-1}"

if [[ "${ROSDEP_AUTO_INSTALL}" == "1" ]]; then
  echo "[api-entrypoint] Running rosdep (api package only)..."
  rosdep update
  rosdep install \
    --from-paths /ws/src/api \
    --ignore-src \
    --rosdistro jazzy \
    -r -y
else
  echo "[api-entrypoint] Skipping rosdep install (ROSDEP_AUTO_INSTALL=${ROSDEP_AUTO_INSTALL})."
fi

colcon build --packages-select api
set +u
source /ws/install/setup.bash
set -u

exec ros2 run api api_server --ros-args -p host:=0.0.0.0 -p port:=${API_PORT:-8080}
