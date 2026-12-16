#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
workspace="$(cd -- "$script_dir/.." && pwd)"

source /opt/ros/humble/setup.bash
set -u
cd "$workspace"
colcon build --symlink-install --base-paths src

echo
echo "Build complete. Run: source $workspace/install/setup.bash"
