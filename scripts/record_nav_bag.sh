#!/usr/bin/env bash
# Record the navigation topics into the bag folder (default ~/bags, override with SENTRY_BAG_DIR).
#
#   scripts/record_nav_bag.sh [name]          -> ~/bags/<name>_HHMMSS      (name defaults to "nav")
#   RAW=0 scripts/record_nav_bag.sh mapping   -> without /sensors/lidar and /sensors/imu (about 20x smaller;
#                                                without them the run cannot be replayed through the LIO)
#   scripts/record_nav_bag.sh --dry-run       -> only print the command
#
# Stop with Ctrl-C (repeat it if the recorder does not exit at once).
#
# metadata.yaml (the rosbag2 index) is written by the recorder only on a clean stop. It is missing when the recorder
# was killed, the terminal was closed or the machine lost power. This script therefore (1) lets Ctrl-C stop the recorder
# cleanly (also when the terminal is closed or the script is killed), and (2) if metadata.yaml is still not there afterwards
# (recorder killed, power loss), rebuilds it with
# `ros2 bag reindex`. It checks at the end and says so if the bag has no metadata.yaml.
set -eo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${SENTRY_BAG_DIR:-$HOME/bags}"
DRY=0
NAME=nav
for arg in "$@"; do
  case "$arg" in
    --dry-run) DRY=1 ;;
    -h|--help) sed -n '2,13p' "${BASH_SOURCE[0]}"; exit 0 ;;
    -*) echo "unknown option: $arg" >&2; exit 2 ;;
    *) NAME="$arg" ;;
  esac
done

TOPICS=(
  /localization/odometry /localization/state /localization/pose_trusted
  /tf /tf_static /gimbal_state
  /plan /smoother_server/minco_polynomial_trajectory
  /cmd_vel_controller /control/nav_cmd_vel /control/chassis_cmd_vel
  /rog_map/inf_occ /local_costmap/costmap /local_costmap/costmap_updates
  /global_costmap/costmap /global_costmap/costmap_updates
  /navigate_to_pose/_action/status /behavior_tree_log /goal_pose
  /rosout /diagnostics
)
if [ "${RAW:-1}" != "0" ]; then
  TOPICS=(/sensors/lidar /sensors/imu "${TOPICS[@]}")
fi

OUT="$BAG_DIR/${NAME}_$(date +%H%M%S)"
# --include-hidden-topics: /navigate_to_pose/_action/status is a hidden topic (the goal result: succeeded/aborted/canceled)
CMD=(ros2 bag record -s mcap --include-hidden-topics -o "$OUT" --topics "${TOPICS[@]}")

if [ "$DRY" = "1" ]; then
  echo "${CMD[@]}"
  exit 0
fi

mkdir -p "$BAG_DIR"
# ROS and the workspace (custom message types such as interfaces/MincoTrajectory are needed to record)
set +u
source /opt/ros/jazzy/setup.bash
source "$REPO/install/setup.bash"

echo "recording into $OUT (Ctrl-C to stop)"
# Job control gives the recorder its own process group with normal signal handling (a plain background child of a
# script would ignore SIGINT). Ctrl-C, closing the terminal (SIGHUP) and `kill` of this script are all turned into a
# clean stop (SIGINT) of the recorder; the script then waits until the recorder has written its index.
# stdin comes from /dev/null: a background job must not read the terminal (SPACE = pause/resume is therefore not available).
set -m
"${CMD[@]}" </dev/null &
REC=$!
trap 'kill -INT "$REC" 2>/dev/null' INT TERM HUP
set +e   # from here on nothing may abort the script: the terminal may be gone, and then even `echo` fails
while kill -0 "$REC" 2>/dev/null; do wait "$REC"; done
trap - INT TERM HUP

if [ -d "$OUT" ] && [ ! -f "$OUT/metadata.yaml" ] && ls "$OUT"/*.mcap >/dev/null 2>&1; then
  echo "metadata.yaml is missing (the recorder did not stop cleanly): rebuilding it with ros2 bag reindex" 2>/dev/null
  ros2 bag reindex "$OUT" -s mcap >/dev/null 2>&1
fi

if [ -f "$OUT/metadata.yaml" ]; then
  echo "bag saved: $OUT  (metadata.yaml present)" 2>/dev/null
  exit 0
elif [ -d "$OUT" ]; then
  echo "WARNING: $OUT has no metadata.yaml and it could not be rebuilt; run: ros2 bag reindex $OUT -s mcap" >&2
  exit 1
else
  echo "nothing was recorded (no $OUT)" 2>/dev/null
  exit 0
fi
