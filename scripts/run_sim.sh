#!/usr/bin/env bash
# Sentry27 sim bringup helper. Usage:
#   ./scripts/run_sim.sh                 # rmuc_2026 world, headless, super_lio
#   ./scripts/run_sim.sh rmuc_2026 true  # world, headless(true/false)
set -eo pipefail

WORLD="${1:-rmuc_2026}"
HEADLESS="${2:-true}"

cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Kill any stale sim instances first.
for pat in "sim_launch.py" "gz sim" "gz_server" "parameter_bridge" "super_lio_node" "test_command_source" "static_transform_publisher"; do
  pkill -f "$pat" 2>/dev/null || true
done
sleep 2

exec ros2 launch hero2025_nav_bringup sim_launch.py \
  world:="$WORLD" headless:="$HEADLESS"
