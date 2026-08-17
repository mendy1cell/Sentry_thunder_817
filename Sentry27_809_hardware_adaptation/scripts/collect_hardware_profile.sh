#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
EVIDENCE_DIR="${ROOT_DIR}/.omo/evidence"
TIMESTAMP="$(date -u +%Y%m%dT%H%M%SZ)"
OUTPUT_PATH="${EVIDENCE_DIR}/hardware-profile-candidate-${TIMESTAMP}-$$.json"

usage() {
  printf '%s\n' \
    "Usage: collect_hardware_profile.sh" \
    "Collect read-only, non-secret host observations into ignored .omo/evidence JSON." \
    "The candidate is always configured=false and is never a production profile."
}

if [[ ${1:-} == "--help" || ${1:-} == "-h" ]]; then
  usage
  exit 0
fi
if [[ $# -ne 0 ]]; then
  usage >&2
  exit 2
fi

mkdir -p "${EVIDENCE_DIR}"
TEMP_DIR="$(mktemp -d)"
trap 'rm -rf "${TEMP_DIR}"' EXIT

capture() {
  local label="$1"
  shift
  local stdout_path="${TEMP_DIR}/${label}.stdout"
  local stderr_path="${TEMP_DIR}/${label}.stderr"
  local status_path="${TEMP_DIR}/${label}.status"
  local command_name="$1"

  if ! command -v "${command_name}" >/dev/null 2>&1; then
    printf '%s\n' "unavailable: command not found: ${command_name}" >"${status_path}"
    : >"${stdout_path}"
    : >"${stderr_path}"
    return
  fi
  if timeout 3s "$@" >"${stdout_path}" 2>"${stderr_path}"; then
    printf '%s\n' "available" >"${status_path}"
  else
    local exit_code=$?
    printf '%s\n' "unavailable: command exited ${exit_code}" >"${status_path}"
  fi
}

capture uname uname -a
if [[ -n ${ROS_DISTRO:-} ]]; then
  printf '%s\n' "${ROS_DISTRO}" >"${TEMP_DIR}/ros_distro.stdout"
  : >"${TEMP_DIR}/ros_distro.stderr"
  printf '%s\n' "available" >"${TEMP_DIR}/ros_distro.status"
else
  : >"${TEMP_DIR}/ros_distro.stdout"
  : >"${TEMP_DIR}/ros_distro.stderr"
  printf '%s\n' "unavailable: ROS_DISTRO is not set" >"${TEMP_DIR}/ros_distro.status"
fi
capture serial_by_id ls -l -- /dev/serial/by-id
capture udevadm udevadm --version
capture network_addresses ip -j address show
capture timedatectl timedatectl show --property=NTP --property=NTPSynchronized --property=TimeUSec
capture systemd_timesyncd systemctl is-active systemd-timesyncd.service
capture chronyd systemctl is-active chronyd.service
capture ptp4l systemctl is-active ptp4l.service

shopt -s nullglob
device_nodes=(/dev/ttyACM* /dev/ttyUSB* /dev/video*)
if [[ ${#device_nodes[@]} -gt 0 ]]; then
  capture device_nodes ls -l -- "${device_nodes[@]}"
else
  : >"${TEMP_DIR}/device_nodes.stdout"
  : >"${TEMP_DIR}/device_nodes.stderr"
  printf '%s\n' "unavailable: no matching serial or camera device nodes" >"${TEMP_DIR}/device_nodes.status"
fi

if command -v udevadm >/dev/null 2>&1 && [[ -d /dev/serial/by-id ]]; then
  udev_index=0
  for device_path in /dev/serial/by-id/*; do
    capture "udevadm_${udev_index}" udevadm info --query=property --name="${device_path}"
    printf '%s\n' "${device_path}" >"${TEMP_DIR}/udevadm_${udev_index}.device"
    udev_index=$((udev_index + 1))
  done
fi

python3 - "${TEMP_DIR}" "${OUTPUT_PATH}" "${TIMESTAMP}" <<'PY'
from __future__ import annotations

import json
import sys
from pathlib import Path


temp_dir = Path(sys.argv[1])
output_path = Path(sys.argv[2])
timestamp = sys.argv[3]
observations: dict[str, dict[str, str]] = {}
for status_path in sorted(temp_dir.glob("*.status")):
    label = status_path.stem
    stdout_path = temp_dir / f"{label}.stdout"
    stderr_path = temp_dir / f"{label}.stderr"
    observation = {
        "status": status_path.read_text(encoding="utf-8", errors="replace").strip(),
        "stdout": stdout_path.read_text(encoding="utf-8", errors="replace"),
        "stderr": stderr_path.read_text(encoding="utf-8", errors="replace"),
    }
    device_path = temp_dir / f"{label}.device"
    if device_path.exists():
        observation["device"] = device_path.read_text(encoding="utf-8", errors="replace").strip()
    observations[label] = observation

candidate = {
    "schema_version": 1,
    "configured": False,
    "production_eligible": False,
    "collected_at_utc": timestamp,
    "collection_policy": "read-only observed non-secret facts; unavailable values are not inferred",
    "observations": observations,
}
output_path.write_text(json.dumps(candidate, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print(output_path)
PY
