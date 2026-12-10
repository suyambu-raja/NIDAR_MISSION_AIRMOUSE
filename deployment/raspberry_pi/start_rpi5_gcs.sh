#!/usr/bin/env bash
# ==============================================================================
# start_rpi5_gcs.sh — Offline Startup for NIDAR Web GCS on Raspberry Pi 5 (ARM64)
# Defaults to safe SIMULATION mode and localhost (127.0.0.1:8080).
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
PROFILE="${1:-${NIDAR_PROFILE:-SIMULATION}}"
BIND_HOST="${NIDAR_GCS_HOST:-127.0.0.1}"
PORT="${GCS_PORT:-8080}"
PID_FILE="${NIDAR_GCS_PID_FILE:-/tmp/nidar_gcs.pid}"
LOG_DIR="${REPO_ROOT}/NIDAR-AIR-Mouse-GCS/logs"

PY_BIN="${REPO_ROOT}/.venv_rpi5/bin/python"
if [[ ! -x "${PY_BIN}" ]]; then
  PY_BIN="$(command -v python3)"
fi

mkdir -p "${LOG_DIR}/exports" "${LOG_DIR}/backups"

if [[ -f "${PID_FILE}" ]] && kill -0 "$(cat "${PID_FILE}")" 2>/dev/null; then
  echo "[RPi5 GCS] Already running (PID $(cat "${PID_FILE}"))."
  exit 0
fi

export NIDAR_PROFILE="${PROFILE^^}"
echo "[RPi5 GCS] Starting NIDAR GCS (${NIDAR_PROFILE}) at http://${BIND_HOST}:${PORT}"
nohup "${PY_BIN}" "${REPO_ROOT}/NIDAR-AIR-Mouse-GCS/main.py" \
  --profile "${NIDAR_PROFILE}" \
  --host "${BIND_HOST}" \
  --port "${PORT}" \
  --no-browser \
  >"${LOG_DIR}/nidar_gcs_rpi5.log" 2>&1 &

echo $! > "${PID_FILE}"
echo "[RPi5 GCS] Started PID $(cat "${PID_FILE}") | Log: ${LOG_DIR}/nidar_gcs_rpi5.log"
