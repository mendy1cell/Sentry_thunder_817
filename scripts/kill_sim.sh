#!/bin/bash
# Kill every Sentry_thunder_817 sim/navigation process left behind by a
# previous run. Closing the Gazebo GUI window does NOT stop the gz server or
# the ros2 launch process tree - always run this before a fresh sim launch
# if the previous session was not Ctrl+C'd in its launch terminal.
#
# Usage: ./scripts/kill_sim.sh

echo "[kill_sim] stopping sim-related processes..."

PATTERNS=(
  "[g]z sim"                    # gz server + gui + launcher
  "[g]z::"
  "[s]uper_lio_node"
  "[s]mall_point_lio"
  "[s]mall_gicp_reloc"
  "[d]og_map_node"
  "[n]av_cmd_relay"
  "[t]est_command_source"
  "[p]arameter_bridge"
  "[s]tatic_transform_publisher"
  "[r]os_gz_sim"
  "nav2_[c]ontroller"
  "nav2_[p]lanner"
  "nav2_[b]t_navigator"
  "nav2_[s]moother"
  "nav2_[b]ehavior"
  "nav2_[w]aypoint"
  "nav2_[v]elocity"
  "nav2_[l]ifecycle"
  "[r]eplay_source"
)

# pgrep -f also sees the shell that invoked this script when the caller put a
# launch command in the same `bash -c` string.  Never signal this script or any
# of its ancestors; only descendants/independent simulator processes are
# eligible for cleanup.
is_protected_pid() {
  local candidate="$1"
  local current="$$"
  while [ -n "$current" ] && [ "$current" -gt 1 ] 2>/dev/null; do
    if [ "$candidate" = "$current" ]; then
      return 0
    fi
    current=$(ps -o ppid= -p "$current" 2>/dev/null | tr -d ' ')
  done
  return 1
}

signal_matching() {
  local signal_name="$1"
  local pattern="$2"
  local pid
  while read -r pid; do
    [ -z "$pid" ] && continue
    if ! is_protected_pid "$pid"; then
      kill -"$signal_name" "$pid" 2>/dev/null || true
    fi
  done < <(pgrep -f "$pattern" 2>/dev/null || true)
}

# ros2 launch handles SIGINT as its normal shutdown path and returns cleanly;
# use it for the launch supervisor before stopping its child processes.
signal_matching INT "ros2 launch hero2025_nav_bringup sim_launch.py"
signal_matching INT "python3 scripts/smoke_sim_navigation.py"
sleep 3

# Stop launch parents and children cooperatively first.  The old script used
# SIGKILL immediately and left launch supervisors alive; they could respawn a
# half-stopped stack while the next run was starting, which looked like a
# Gazebo crash and also left stale velocity publishers behind.
for pattern in "${PATTERNS[@]}"; do
  signal_matching TERM "$pattern"
done

sleep 3

# A crashed or unresponsive simulator must still be cleaned up.  This second
# pass is deliberately after the grace period so normal shutdown flushes logs
# and sends the final zero command first.
for pattern in "${PATTERNS[@]}"; do
  signal_matching KILL "$pattern"
done
signal_matching KILL "ros2 launch hero2025_nav_bringup sim_launch.py"
signal_matching KILL "python3 scripts/smoke_sim_navigation.py"

sleep 1

# Same backends as PATTERNS: a surviving small_point_lio or small_gicp node
# must not be reported as "clean".
# Protected ancestors (the caller's shell) are skipped here too, exactly as
# in signal_matching, so they are never reported as survivors.
LEFTOVER_PATTERN="[g]z sim|[s]uper_lio_node|[s]mall_point_lio|[s]mall_gicp_reloc|[d]og_map_node|nav2_[cpbswl]"
LEFTOVERS=""
while read -r pid line; do
  [ -z "$pid" ] && continue
  is_protected_pid "$pid" || LEFTOVERS+="$pid $line"$'\n'
done < <(pgrep -af "$LEFTOVER_PATTERN" 2>/dev/null || true)
if [ -z "$LEFTOVERS" ]; then
  echo "[kill_sim] clean - no sim processes remain."
else
  echo "[kill_sim] WARNING: $(printf '%s' "$LEFTOVERS" | grep -c .) processes still alive:"
  printf '%s' "$LEFTOVERS"
fi
