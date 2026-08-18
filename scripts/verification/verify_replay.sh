#!/usr/bin/env bash
# Adapted from tools/verification/verify_replay.sh in sentry_526night
# (superlio), source SHA f7997ba6f686869810d1fec0e13cf92ede226f88.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
ANALYZER="${SCRIPT_DIR}/analyze_nav_bag.py"
ODOMETRY_TOPIC="/localization/odometry"
CLOUD_TOPIC="/localization/cloud_registered"
CONTROL_TOPIC="/control/nav_cmd_vel"
NONZERO_EPSILON="0.0001"
BACKEND="super_lio"

usage() {
  cat <<'EOF'
Usage: verify_replay.sh BAG_PATH [options]

Create text and JSON replay reports for a navigation rosbag.

Options:
  --report-dir DIR          Report directory (default: reports/replay/<bag>_<timestamp>)
  --odometry-topic TOPIC    Odometry topic (default: /localization/odometry)
  --cloud-topic TOPIC       Registered cloud topic (default: /localization/cloud_registered)
  --control-topic TOPIC     Navigation control topic (default: /control/nav_cmd_vel)
  --nonzero-epsilon VALUE   Dynamic command threshold (default: 0.0001)
  --backend NAME            Backend label for the report (super_lio|small_point_lio)
  -h, --help                Show this help
EOF
}

BAG_PATH=""
REPORT_DIR=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --report-dir|--odometry-topic|--cloud-topic|--control-topic|--nonzero-epsilon|--backend)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for $1" >&2
        exit 1
      fi
      case "$1" in
        --report-dir) REPORT_DIR="$2" ;;
        --odometry-topic) ODOMETRY_TOPIC="$2" ;;
        --cloud-topic) CLOUD_TOPIC="$2" ;;
        --control-topic) CONTROL_TOPIC="$2" ;;
        --nonzero-epsilon) NONZERO_EPSILON="$2" ;;
        --backend) BACKEND="$2" ;;
      esac
      shift 2
      ;;
    *)
      if [[ -n "${BAG_PATH}" ]]; then
        echo "Unexpected argument: $1" >&2
        exit 1
      fi
      BAG_PATH="$1"
      shift
      ;;
  esac
done

if [[ -z "${BAG_PATH}" ]]; then
  echo "BAG_PATH is required." >&2
  exit 1
fi

if [[ ! -d "${BAG_PATH}" ]]; then
  echo "Bag path does not exist or is not a directory: ${BAG_PATH}" >&2
  exit 1
fi

if [[ -z "${REPORT_DIR}" ]]; then
  BAG_NAME="$(basename "${BAG_PATH}")"
  TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
  REPORT_DIR="${REPO_ROOT}/reports/replay/${BAG_NAME}_${TIMESTAMP}"
fi

mkdir -p "${REPORT_DIR}"
TEXT_REPORT="${REPORT_DIR}/nav_analysis.txt"
JSON_REPORT="${REPORT_DIR}/nav_analysis.json"
TEXT_TEMP="$(mktemp "${REPORT_DIR}/.nav_analysis.txt.XXXXXX")"
JSON_TEMP="$(mktemp "${REPORT_DIR}/.nav_analysis.json.XXXXXX")"
trap 'rm -f "${TEXT_TEMP}" "${JSON_TEMP}"' EXIT
rm -f "${TEXT_REPORT}" "${JSON_REPORT}"

ANALYZER_ARGS=(
  "${BAG_PATH}"
  --odometry-topic "${ODOMETRY_TOPIC}"
  --cloud-topic "${CLOUD_TOPIC}"
  --control-topic "${CONTROL_TOPIC}"
  --nonzero-epsilon "${NONZERO_EPSILON}"
  --backend "${BACKEND}"
)
python3 "${ANALYZER}" "${ANALYZER_ARGS[@]}" > "${TEXT_TEMP}"
python3 "${ANALYZER}" "${ANALYZER_ARGS[@]}" --json > "${JSON_TEMP}"
python3 -m json.tool "${JSON_TEMP}" > /dev/null
mv "${TEXT_TEMP}" "${TEXT_REPORT}"
mv "${JSON_TEMP}" "${JSON_REPORT}"
trap - EXIT

echo "Replay verification artifacts:"
echo "  text: ${TEXT_REPORT}"
echo "  json: ${JSON_REPORT}"
