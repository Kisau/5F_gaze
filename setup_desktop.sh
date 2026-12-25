#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$project_dir"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo 'ROS 2 Humble is required at /opt/ros/humble/setup.bash' >&2
  exit 1
fi

if [[ ! -d upstream_native_nav2/.git ]]; then
  git clone https://github.com/Kisau/native_nav2.git upstream_native_nav2
  git -C upstream_native_nav2 checkout a0120fe
fi

source /opt/ros/humble/setup.bash
colcon --log-base desktop_log build \
  --base-paths upstream_native_nav2/src \
  --packages-select u_corridor_nav2 \
  --build-base desktop_build \
  --install-base desktop_install \
  --symlink-install

echo 'Setup complete. Run: source desktop_install/setup.bash'
