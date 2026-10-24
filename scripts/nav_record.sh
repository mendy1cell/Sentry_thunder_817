#!/usr/bin/env bash
# Record a navigation run (sim or field) for scripts/nav_report.py.
#
#   scripts/nav_record.sh [-d SECONDS] [-o OUTDIR] [--no-rosout] [--extra "topic ..."]
#
# Start it after the navigation stack is up, send goals, stop with Ctrl-C (or
# let -d stop it). Topics that do not exist are tolerated by `ros2 bag record`.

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
  -h, --help              Show this help
USAGE
}

DURATION=""
OUTDIR="${REPO_ROOT}/bags"
WITH_ROSOUT=1
EXTRA=""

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
    -d|--duration|-o|--outdir|--extra)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for $1" >&2
        exit 1
      fi
      case "$1" in
        -d|--duration) DURATION="$2" ;;
        -o|--outdir) OUTDIR="$2" ;;
        --extra) EXTRA="$2" ;;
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

echo "Recording to ${BAG_DIR} (${STORAGE}); stop with Ctrl-C${DURATION:+ or after ${DURATION} s}."
set +e
"${RECORD_CMD[@]}"
STATUS=$?
set -e
case "${STATUS}" in
  0|124|130|143) ;;
  *)
    echo "ros2 bag record failed with exit code ${STATUS}" >&2
    exit "${STATUS}"
    ;;
esac

REPORT_HTML="reports/nav/$(basename "${BAG_DIR}").html"
echo
echo "Done. Render the report from the repo root:"
printf '  python3 scripts/nav_report.py %q -o %q\n' "${BAG_DIR}" "${REPORT_HTML}"
echo "Add the map for a background layer, e.g.:"
printf '  python3 scripts/nav_report.py %q -o %q --map %q\n' \
  "${BAG_DIR}" "${REPORT_HTML}" "navigation/hero2025_nav_bringup/maps/rmul_2027.yaml"
