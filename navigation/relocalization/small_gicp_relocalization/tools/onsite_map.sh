#!/usr/bin/env bash
# Copyright 2026 HERO Sentry maintainers
# Licensed under the Apache License, Version 2.0.
#
# One command for the on-site (adaptation session) mapping: asks the LIO to save
# its map, waits until the file is written, then runs prepare_map on it.
#
#   ros2 run small_gicp_relocalization onsite_map --output DIR [options]
#
# See --help. Every option that is not listed there is passed to prepare_map.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: onsite_map --output DIR [onsite_map options] [prepare_map options]

Calls the LIO save_map service, waits for the saved PCD (newer than the call and
no longer growing), then runs prepare_map on it. Prints the total elapsed time.

onsite_map options:
  --raw FILE       raw LIO map to use instead of the default location
  --timeout S      seconds to wait for the service and for the file (default 60)
  --service NAME   save_map service (default /localization/save_map)
  --no-save        do not call the service, use the existing --raw / default file
  -h, --help       this text

Raw map location (the LIO writes it, see STARTUP.md):
  small_point_lio  ${SENTRY27_LIO_OUTPUT_DIR:-$HOME/.ros/small_point_lio}/pcd/scan.pcd  (default)
  super_lio        <source tree>/navigation/super_lio/super_lio/map/map.pcd  (pass with --raw)

All other options (--output, --start-pose X Y YAW, --voxel, --max-tilt-deg, the bundle
options, ...) are forwarded to prepare_map; run `prepare_map --help` for them.
Set ONSITE_MAP_PREPARE to use another prepare_map executable.
EOF
}

die() {
  echo "onsite_map: error: $*" >&2
  exit 1
}

raw_file=""
timeout_s=60
service="/localization/save_map"
do_save=1
output_dir=""
overwrite=0
forward=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --raw)
      [[ $# -ge 2 ]] || die "--raw needs a file"
      raw_file="$2"
      shift 2
      ;;
    --raw=*)
      raw_file="${1#--raw=}"
      shift
      ;;
    --timeout)
      [[ $# -ge 2 ]] || die "--timeout needs seconds"
      timeout_s="$2"
      shift 2
      ;;
    --service)
      [[ $# -ge 2 ]] || die "--service needs a name"
      service="$2"
      shift 2
      ;;
    --no-save)
      do_save=0
      shift
      ;;
    --input|--input=*)
      die "--input is set by onsite_map (use --raw to pick another raw map)"
      ;;
    --output)
      [[ $# -ge 2 ]] || die "--output needs a directory"
      output_dir="$2"
      forward+=("$1" "$2")
      shift 2
      ;;
    --output=*)
      output_dir="${1#--output=}"
      forward+=("$1")
      shift
      ;;
    --overwrite)
      overwrite=1
      forward+=("$1")
      shift
      ;;
    *)
      forward+=("$1")
      shift
      ;;
  esac
done

[[ -n "$output_dir" ]] || die "--output DIR is required (see --help)"
[[ "$timeout_s" =~ ^[0-9]+$ ]] || die "--timeout must be a whole number of seconds"

# Refuse a non-empty output directory now, before the (slow) save.
if [[ -e "$output_dir" ]]; then
  [[ -d "$output_dir" ]] || die "output exists and is not a directory: $output_dir"
  if [[ "$overwrite" -eq 0 && -n "$(ls -A -- "$output_dir")" ]]; then
    die "output directory is not empty (use --overwrite): $output_dir"
  fi
fi

if [[ -z "$raw_file" ]]; then
  raw_file="${SENTRY27_LIO_OUTPUT_DIR:-$HOME/.ros/small_point_lio}/pcd/scan.pcd"
fi

# prepare_map: next to this script when installed, else from the ROS environment.
prepare_cmd=()
if [[ -n "${ONSITE_MAP_PREPARE:-}" ]]; then
  prepare_cmd=("$ONSITE_MAP_PREPARE")
elif [[ -x "$(dirname -- "${BASH_SOURCE[0]}")/prepare_map" ]]; then
  prepare_cmd=("$(dirname -- "${BASH_SOURCE[0]}")/prepare_map")
else
  command -v ros2 >/dev/null 2>&1 || die "prepare_map not found and ros2 is not on the PATH (source the workspace)"
  prepare_cmd=(ros2 run small_gicp_relocalization prepare_map)
fi

start_seconds="$SECONDS"

if [[ "$do_save" -eq 1 ]]; then
  command -v ros2 >/dev/null 2>&1 || die "ros2 is not on the PATH (source the workspace) or use --no-save"
  ref_file="$(mktemp)"
  trap 'rm -f -- "$ref_file"' EXIT
  sleep 0.1  # the file mtime must be newer than the reference
  echo "onsite_map: calling $service ..."
  call_output=""
  if ! call_output="$(timeout "$timeout_s" ros2 service call "$service" std_srvs/srv/Trigger '{}' 2>&1)"; then
    echo "$call_output" >&2
    die "service call to $service failed or timed out after ${timeout_s} s (is the LIO running in mapping mode?)"
  fi
  if [[ "$call_output" != *"success=True"* ]]; then
    echo "$call_output" >&2
    die "$service did not report success"
  fi
  echo "onsite_map: waiting for $raw_file ..."
  deadline=$((SECONDS + timeout_s))
  while true; do
    if [[ -f "$raw_file" && "$raw_file" -nt "$ref_file" ]]; then
      size_a="$(stat -c %s -- "$raw_file")"
      sleep 0.5
      size_b="$(stat -c %s -- "$raw_file")"
      if [[ "$size_a" == "$size_b" && "$size_b" -gt 0 ]]; then
        break
      fi
    fi
    if [[ "$SECONDS" -ge "$deadline" ]]; then
      die "$raw_file was not updated within ${timeout_s} s (wrong location for this LIO? use --raw)"
    fi
    sleep 0.5
  done
  echo "onsite_map: map saved ($(stat -c %s -- "$raw_file") bytes)"
else
  [[ -f "$raw_file" ]] || die "raw map not found: $raw_file"
  echo "onsite_map: --no-save: using the existing $raw_file (modified $(stat -c %y -- "$raw_file"))"
fi

"${prepare_cmd[@]}" "${forward[@]}" --input "$raw_file"

echo "onsite_map: total elapsed $((SECONDS - start_seconds)) s"
