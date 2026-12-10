#!/usr/bin/env bash
# ==============================================================================
# stop_rpi5_gcs.sh — Graceful Shutdown for NIDAR Web GCS on Raspberry Pi 5
# Sends SIGTERM first so GCSServer.stop_server() finalizes SQLite checkpoints.
# ==============================================================================
set -euo pipefail

PID_FILE="${NIDAR_GCS_PID_FILE:-/tmp/nidar_gcs.pid}"
if [[ ! -f "${PID_FILE}" ]]; then
  echo "[RPi5 GCS] No PID file at ${PID_FILE}; GCS not running."
  exit 0
fi

PID="$(cat "${PID_FILE}")"
if kill -0 "${PID}" 2>/dev/null; then
  echo "[RPi5 GCS] Sending SIGTERM to PID ${PID}..."
  kill -TERM "${PID}"
  for _ in $(seq 1 20); do
    if ! kill -0 "${PID}" 2>/dev/null; then
      break
    fi
    sleep 0.25
  done
  if kill -0 "${PID}" 2>/dev/null; then
    echo "[RPi5 GCS] Process still alive after 5s, sending SIGKILL..."
    kill -KILL "${PID}" || true
  fi
fi

rm -f "${PID_FILE}"
echo "[RPi5 GCS] Stopped cleanly."
