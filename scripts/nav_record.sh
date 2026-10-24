#!/usr/bin/env bash
# Record a navigation run (sim or field) for scripts/nav_report.py.
#
#   scripts/nav_record.sh [-d SECONDS] [-o OUTDIR] [--no-rosout] [--extra "topic ..."]
#                         [--ground-truth [ENTITY]] [--gt-world NAME]
#
# Start it after the navigation stack is up, send goals, stop with Ctrl-C (or
# let -d stop it). Topics that do not exist are tolerated by `ros2 bag record`.
#
# --ground-truth (simulation only) also runs a ros_gz_bridge for the length of the
# recording and records the Gazebo poses as /sim/ground_truth; nav_report.py then
# draws the estimate's error against them. The bridge is stopped on exit, Ctrl-C and
# -d timeout (it runs in its own session, so only this script's traps can stop it).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

TOPICS=(
  /tf
  /tf_static
  /localization/odometry
  /localization/state
  /localization/pose_trusted
  /localization/reloc_status
  /goal_pose
  /initialpose
  /plan
  /local_plan
  /cmd_vel_chassis
  /control/nav_cmd_vel
  /cmd_vel_controller
  /navigate_to_pose/_action/status
  /navigate_to_pose/_action/feedback
  /rosout
)

GT_TOPIC="/sim/ground_truth"
GT_DEFAULT_ENTITY="sentry_robot"
BRIDGE_PID=""
BRIDGE_LOG=""

# Stop the ground-truth bridge: TERM its whole process group (`ros2 run` does not forward
# SIGTERM to the node it launched), wait up to 3 s, then KILL whatever is left. Idempotent.
stop_bridge() {
  local pid="${BRIDGE_PID:-}"
  [[ -n "${pid}" ]] || return 0
  BRIDGE_PID=""
  kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
  if command -v pkill >/dev/null 2>&1; then pkill -TERM -P "${pid}" 2>/dev/null || true; fi
  local i
  for ((i = 0; i < 30; i++)); do
    if ! kill -0 -- "-${pid}" 2>/dev/null && ! kill -0 "${pid}" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
  wait "${pid}" 2>/dev/null || true
}

cleanup() {
  stop_bridge
  if [[ -n "${BRIDGE_LOG}" ]]; then
    rm -f -- "${BRIDGE_LOG}"
  fi
}

usage() {
  cat <<'USAGE'
Usage: nav_record.sh [options]

Record the standard navigation topics with `ros2 bag record`
(mcap if the plugin is installed, otherwise sqlite3).

Options:
  -d, --duration SECONDS  Stop after SECONDS (default: record until Ctrl-C)
  -o, --outdir DIR        Parent directory of the bag (default: <repo>/bags)
      --no-rosout         Do not record /rosout
      --extra "T1 T2"     Additional topics, whitespace separated
      --ground-truth [ENTITY]
                          Simulation only: bridge the Gazebo poses of the world
                          (/world/<world>/dynamic_pose/info) for the length of the
                          recording and record them as /sim/ground_truth.
                          ENTITY is the robot's Gazebo name (default sentry_robot);
                          nav_report.py needs it only when it is not the default.
      --gt-world NAME     Gazebo world name for --ground-truth (default "default";
                          rmul_2027 / RMUL / RMUC 2024+2026 worlds are "default")
  -h, --help              Show this help
USAGE
}

DURATION=""
OUTDIR="${REPO_ROOT}/bags"
WITH_ROSOUT=1
EXTRA=""
GROUND_TRUTH=0
GT_ENTITY="${GT_DEFAULT_ENTITY}"
GT_WORLD="default"
GT_WORLD_GIVEN=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --no-rosout)
      WITH_ROSOUT=0
      shift
      ;;
    --ground-truth)
      GROUND_TRUTH=1
      # the entity is optional: it is the next word unless that is another option
      if [[ $# -ge 2 && "$2" != -* ]]; then
        GT_ENTITY="$2"
        shift 2
      else
        shift
      fi
      ;;
    -d|--duration|-o|--outdir|--extra|--gt-world)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for $1" >&2
        exit 1
      fi
      case "$1" in
        -d|--duration) DURATION="$2" ;;
        -o|--outdir) OUTDIR="$2" ;;
        --extra) EXTRA="$2" ;;
        --gt-world) GT_WORLD="$2"; GT_WORLD_GIVEN=1 ;;
      esac
      shift 2
      ;;
    *)
      echo "Unexpected argument: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

if [[ -n "${DURATION}" ]]; then
  if ! [[ "${DURATION}" =~ ^[0-9]+([.][0-9]+)?$ ]] || [[ "${DURATION}" =~ ^0+([.]0+)?$ ]]; then
    echo "Duration must be a positive number of seconds: ${DURATION}" >&2
    exit 1
  fi
fi

if [[ "${GT_WORLD_GIVEN}" -eq 1 && "${GROUND_TRUTH}" -eq 0 ]]; then
  echo "--gt-world only makes sense together with --ground-truth" >&2
  exit 1
fi
if [[ "${GROUND_TRUTH}" -eq 1 ]]; then
  # both end up in a topic name / a printed command: keep them boring
  if ! [[ "${GT_WORLD}" =~ ^[A-Za-z0-9_]+$ ]]; then
    echo "Gazebo world name must be letters, digits and underscores: ${GT_WORLD}" >&2
    exit 1
  fi
  if ! [[ "${GT_ENTITY}" =~ ^[A-Za-z0-9_.:-]+$ ]]; then
    echo "Gazebo entity name has unexpected characters: ${GT_ENTITY}" >&2
    exit 1
  fi
fi

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 not found on PATH. Source your ROS 2 environment first." >&2
  exit 1
fi

if [[ "${WITH_ROSOUT}" -eq 0 ]]; then
  FILTERED=()
  for topic in "${TOPICS[@]}"; do
    if [[ "${topic}" != "/rosout" ]]; then
      FILTERED+=("${topic}")
    fi
  done
  TOPICS=("${FILTERED[@]}")
fi

if [[ -n "${EXTRA}" ]]; then
  read -r -a EXTRA_TOPICS <<< "${EXTRA}"
  TOPICS+=("${EXTRA_TOPICS[@]}")
fi

if [[ "${GROUND_TRUTH}" -eq 1 ]]; then
  TOPICS+=("${GT_TOPIC}")
fi

if ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1; then
  STORAGE="mcap"
else
  STORAGE="sqlite3"
fi

mkdir -p "${OUTDIR}"
BAG_DIR="${OUTDIR%/}/nav_run_$(date +%Y%m%d_%H%M%S)"

RECORD_CMD=(ros2 bag record -s "${STORAGE}" -o "${BAG_DIR}" --include-hidden-topics "${TOPICS[@]}")
if [[ -n "${DURATION}" ]]; then
  # SIGINT lets ros2 bag finalize the bag; exit 124 just means the time was up.
  RECORD_CMD=(timeout --signal=INT "${DURATION}" "${RECORD_CMD[@]}")
fi

trap cleanup EXIT
# Ctrl-C reaches `ros2 bag record` too, which finalizes the bag; keep going afterwards so the
# bridge is stopped and the report command is printed. TERM/HUP end the script (cleanup runs).
trap ':' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

if [[ "${GROUND_TRUTH}" -eq 1 ]]; then
  GT_GZ_TOPIC="/world/${GT_WORLD}/dynamic_pose/info"
  BRIDGE_CMD=(ros2 run ros_gz_bridge parameter_bridge
    "${GT_GZ_TOPIC}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
    --ros-args -r "${GT_GZ_TOPIC}:=${GT_TOPIC}" -r "__node:=nav_record_gt_bridge")
  BRIDGE_LOG="$(mktemp "${TMPDIR:-/tmp}/nav_record_gt_bridge.XXXXXX")"
  if command -v setsid >/dev/null 2>&1; then
    BRIDGE_CMD=(setsid "${BRIDGE_CMD[@]}")  # own session/process group: stopped only by stop_bridge
  fi
  "${BRIDGE_CMD[@]}" >"${BRIDGE_LOG}" 2>&1 &
  BRIDGE_PID=$!
  sleep 0.3
  if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    cat "${BRIDGE_LOG}" >&2 || true
    echo "ground-truth bridge exited right after start (is ros_gz_bridge installed and sourced?)" >&2
    BRIDGE_PID=""
    exit 1
  fi
  echo "Ground truth: bridging Gazebo ${GT_GZ_TOPIC} -> ${GT_TOPIC} (entity '${GT_ENTITY}')."
fi

echo "Recording to ${BAG_DIR} (${STORAGE}); stop with Ctrl-C${DURATION:+ or after ${DURATION} s}."
set +e
"${RECORD_CMD[@]}"
STATUS=$?
set -e
stop_bridge
case "${STATUS}" in
  0|124|130|143) ;;
  *)
    echo "ros2 bag record failed with exit code ${STATUS}" >&2
    exit "${STATUS}"
    ;;
esac

REPORT_HTML="reports/nav/$(basename "${BAG_DIR}").html"
GT_ARGS=()
if [[ "${GROUND_TRUTH}" -eq 1 && "${GT_ENTITY}" != "${GT_DEFAULT_ENTITY}" ]]; then
  GT_ARGS=(--gt-entity "${GT_ENTITY}")
fi
echo
echo "Done. Render the report from the repo root:"
printf '  python3 scripts/nav_report.py %q -o %q' "${BAG_DIR}" "${REPORT_HTML}"
if [[ ${#GT_ARGS[@]} -gt 0 ]]; then printf ' %q' "${GT_ARGS[@]}"; fi
echo
echo "Add the map for a background layer, e.g.:"
printf '  python3 scripts/nav_report.py %q -o %q --map %q' \
  "${BAG_DIR}" "${REPORT_HTML}" "navigation/hero2025_nav_bringup/maps/rmul_2027.yaml"
if [[ ${#GT_ARGS[@]} -gt 0 ]]; then printf ' %q' "${GT_ARGS[@]}"; fi
echo
