#!/usr/bin/env bash

# Run the normal CMake-built action executable for one minute and save a
# low-overhead camera/processing profile. The executable writes a per-frame
# auto_*.txt file itself; this script also samples process resources and keeps
# the one-second [CAMERA_PROFILE] summaries in the same output directory.

set -u
set -o pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build}"
ACTION_BIN="${ACTION_BIN:-${BUILD_DIR}/action}"
DURATION_SECONDS="${DURATION_SECONDS:-60}"
OUT_DIR="${OUT_DIR:-${ROOT_DIR}/logs/camera_profile}"

if [[ ! -x "${ACTION_BIN}" ]]; then
  echo "action executable not found or not executable: ${ACTION_BIN}" >&2
  echo "Build it first with: cmake --build ${BUILD_DIR} --target action -j\$(nproc)" >&2
  exit 2
fi

if [[ ! -d "${BUILD_DIR}" ]]; then
  echo "build directory not found: ${BUILD_DIR}" >&2
  exit 2
fi

if ! command -v ps >/dev/null 2>&1; then
  echo "ps is required to record process resource usage" >&2
  exit 2
fi

mkdir -p "${OUT_DIR}"
export CAMERA_PROFILE_DIR="${OUT_DIR}"
stamp="$(date +%Y%m%d_%H%M%S)"
run_log="${OUT_DIR}/${stamp}.action.log"
process_log="${OUT_DIR}/${stamp}.process.csv"
profile_log="${OUT_DIR}/${stamp}.camera_profile.log"
meta_log="${OUT_DIR}/${stamp}.meta.txt"
start_epoch="$(date +%s.%N)"

git_revision="unknown"
if command -v git >/dev/null 2>&1; then
  git_revision="$(git -C "${ROOT_DIR}" rev-parse --short HEAD 2>/dev/null || echo unknown)"
fi

{
  echo "start=$(date --iso-8601=seconds)"
  echo "duration_seconds=${DURATION_SECONDS}"
  echo "action=${ACTION_BIN}"
  echo "build_dir=${BUILD_DIR}"
  echo "git_revision=${git_revision}"
  echo "hostname=$(hostname)"
} > "${meta_log}"

if command -v stdbuf >/dev/null 2>&1; then
  (
    cd "${BUILD_DIR}" || exit 2
    exec stdbuf -oL -eL "${ACTION_BIN}"
  ) > >(tee "${run_log}") 2>&1 &
else
  (
    cd "${BUILD_DIR}" || exit 2
    exec "${ACTION_BIN}"
  ) > >(tee "${run_log}") 2>&1 &
fi
action_pid=$!

cleanup_action() {
  if kill -0 "${action_pid}" 2>/dev/null; then
    kill -INT "${action_pid}" 2>/dev/null || true
  fi
}
trap cleanup_action INT TERM EXIT

{
  echo "epoch,elapsed_s,cpu_pct,rss_kb,threads"
  while kill -0 "${action_pid}" 2>/dev/null; do
    now="$(date +%s.%N)"
    values="$(ps -p "${action_pid}" -o pcpu=,rss=,nlwp= 2>/dev/null | awk '{print $1 "," $2 "," $3}')"
    if [[ -n "${values}" ]]; then
      elapsed="$(awk -v now="${now}" -v start="${start_epoch}" 'BEGIN {printf "%.3f", now-start}')"
      echo "${now},${elapsed},${values}"
    fi
    sleep 1
  done
} > "${process_log}" &
monitor_pid=$!

deadline=$(( $(date +%s) + DURATION_SECONDS ))
while kill -0 "${action_pid}" 2>/dev/null; do
  if (( $(date +%s) >= deadline )); then
    break
  fi
  sleep 1
done

cleanup_action
wait "${action_pid}"
action_status=$?
wait "${monitor_pid}" 2>/dev/null || true

trap - INT TERM EXIT
grep "\[CAMERA_PROFILE\]" "${run_log}" > "${profile_log}" || true
echo "run_log=${run_log}"
echo "camera_profile=${profile_log}"
echo "process_csv=${process_log}"
echo "metadata=${meta_log}"

# SIGINT/SIGTERM is the expected one-minute shutdown path.
if [[ "${action_status}" -eq 130 || "${action_status}" -eq 143 ]]; then
  exit 0
fi
exit "${action_status}"
