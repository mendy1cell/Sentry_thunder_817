#!/bin/bash
# Kill every Sentry_thunder_817 sim/navigation process left behind by a
# previous run. Closing the Gazebo GUI window does NOT stop the gz server or
# the ros2 launch process tree - always run this before a fresh sim launch
# if the previous session was not Ctrl+C'd in its launch terminal.
#
# Usage: ./scripts/kill_sim.sh

echo "[kill_sim] stopping sim-related processes..."

pkill -9 -f "[g]z sim"              2>/dev/null   # gz server + gui + launcher
pkill -9 -f "[g]z::"                2>/dev/null
pkill -9 -f "[s]uper_lio_node"      2>/dev/null
pkill -9 -f "[s]mall_point_lio"     2>/dev/null
pkill -9 -f "[s]mall_gicp_reloc"    2>/dev/null
pkill -9 -f "[d]og_map_node"        2>/dev/null
pkill -9 -f "[n]av_cmd_relay"       2>/dev/null
pkill -9 -f "[t]est_command_source" 2>/dev/null
pkill -9 -f "[p]arameter_bridge"    2>/dev/null
pkill -9 -f "[s]tatic_transform_publisher" 2>/dev/null
pkill -9 -f "[r]os_gz_sim"          2>/dev/null
# nav2 servers (only those bound to this workspace's launch sessions)
pkill -9 -f "nav2_[c]ontroller"     2>/dev/null
pkill -9 -f "nav2_[p]lanner"        2>/dev/null
pkill -9 -f "nav2_[b]t_navigator"   2>/dev/null
pkill -9 -f "nav2_[s]moother"       2>/dev/null
pkill -9 -f "nav2_[b]ehavior"       2>/dev/null
pkill -9 -f "nav2_[w]aypoint"       2>/dev/null
pkill -9 -f "nav2_[v]elocity"       2>/dev/null
pkill -9 -f "nav2_[l]ifecycle"      2>/dev/null
pkill -9 -f "[r]eplay_source"       2>/dev/null

sleep 2

LEFT=$(pgrep -af "[g]z sim|[s]uper_lio_node|[d]og_map_node|nav2_[cpbswl]" 2>/dev/null | wc -l)
if [ "$LEFT" -eq 0 ]; then
  echo "[kill_sim] clean - no sim processes remain."
else
  echo "[kill_sim] WARNING: $LEFT processes still alive:"
  pgrep -af "[g]z sim|[s]uper_lio_node|[d]og_map_node|nav2_[cpbswl]" 2>/dev/null
fi
