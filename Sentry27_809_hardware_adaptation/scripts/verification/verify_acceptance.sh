#!/usr/bin/env bash
# Adapted from tools/verification/verify_acceptance.sh in sentry_526night
# (superlio), source SHA f7997ba6f686869810d1fec0e13cf92ede226f88.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
VERIFY_REPLAY="${SCRIPT_DIR}/verify_replay.sh"
CHECKER="${SCRIPT_DIR}/check_nav_acceptance.py"
ODOMETRY_TOPIC="/localization/odometry"
CLOUD_TOPIC="/localization/cloud_registered"
CONTROL_TOPIC="/control/nav_cmd_vel"
NONZERO_EPSILON="0.0001"

usage() {
  cat <<'EOF'
Usage: verify_acceptance.sh BAG_PATH [options] [checker options]

Run replay analysis and evaluate the generated JSON report.

Options:
  --report-dir DIR          Report directory (default: reports/replay/<bag>_<timestamp>)
  --odometry-topic TOPIC    Odometry topic (default: /localization/odometry)
  --cloud-topic TOPIC       Registered cloud topic (default: /localization/cloud_registered)
  --control-topic TOPIC     Navigation control topic (default: /control/nav_cmd_vel)
  --nonzero-epsilon VALUE   Dynamic command threshold (default: 0.0001)
  --expect-dynamic          Require a non-zero control command
  --require-topic TOPIC     Require an additional topic; may be repeated
  --backend NAME            Require the report backend label
  --max-command-speed V     Fail if command peak exceeds V m/s
  -h, --help                Show this help
EOF
}

BAG_PATH=""
REPORT_DIR=""
CHECKER_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --report-dir|--odometry-topic|--cloud-topic|--control-topic|--nonzero-epsilon)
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
      esac
      shift 2
      ;;
    --expect-dynamic)
      CHECKER_ARGS+=("$1")
      shift
      ;;
    --require-topic)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for --require-topic" >&2
        exit 1
      fi
      CHECKER_ARGS+=("$1" "$2")
      shift 2
      ;;
    --backend|--max-command-speed)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for $1" >&2
        exit 1
      fi
      CHECKER_ARGS+=("$1" "$2")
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

if [[ -z "${REPORT_DIR}" ]]; then
  BAG_NAME="$(basename "${BAG_PATH}")"
  TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
  REPORT_DIR="${REPO_ROOT}/reports/replay/${BAG_NAME}_${TIMESTAMP}"
fi

mkdir -p "${REPORT_DIR}"
rm -f "${REPORT_DIR}/nav_analysis.json"

"${VERIFY_REPLAY}" "${BAG_PATH}" \
  --report-dir "${REPORT_DIR}" \
  --odometry-topic "${ODOMETRY_TOPIC}" \
  --cloud-topic "${CLOUD_TOPIC}" \
  --control-topic "${CONTROL_TOPIC}" \
  --nonzero-epsilon "${NONZERO_EPSILON}"

python3 "${CHECKER}" "${REPORT_DIR}/nav_analysis.json" \
  --require-topic "${ODOMETRY_TOPIC}" \
  --require-topic "${CLOUD_TOPIC}" \
  --require-topic "${CONTROL_TOPIC}" \
  "${CHECKER_ARGS[@]}"
