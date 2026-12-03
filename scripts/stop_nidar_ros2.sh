#!/usr/bin/env bash
# =============================================================================
# stop_nidar_ros2.sh — Graceful Offline Shutdown Script for ROS 2 & GCS
# =============================================================================

set -euo pipefail

PID_DIR="${NIDAR_PID_DIR:-/tmp}"
TIMEOUT_SEC="${NIDAR_STOP_TIMEOUT:-10}"

stop_pid_file() {
  local name="$1"
  local pid_file="$2"

  if [[ ! -f "$pid_file" ]]; then
    echo "[NIDAR] ${name}: not running (no PID file at ${pid_file})."
    return 0
  fi

  local pid
  pid="$(cat "$pid_file")"
  if [[ -z "$pid" ]] || ! kill -0 "$pid" 2>/dev/null; then
    echo "[NIDAR] ${name}: stale PID file removed."
    rm -f "$pid_file"
    return 0
  fi

  echo "[NIDAR] Stopping ${name} (PID ${pid}) with SIGINT..."
  kill -INT "$pid" 2>/dev/null || true

  local elapsed=0
  while kill -0 "$pid" 2>/dev/null && [[ $elapsed -lt $TIMEOUT_SEC ]]; do
    sleep 1
    elapsed=$((elapsed + 1))
  done

  if kill -0 "$pid" 2>/dev/null; then
    echo "[NIDAR] ${name} still alive after ${TIMEOUT_SEC}s; sending SIGTERM..."
    kill -TERM "$pid" 2>/dev/null || true
    sleep 2
  fi

  if kill -0 "$pid" 2>/dev/null; then
    echo "[NIDAR] ${name} forcing SIGKILL..."
    kill -KILL "$pid" 2>/dev/null || true
  fi

  rm -f "$pid_file"
  echo "[NIDAR] ${name} stopped."
}

stop_pid_file "GCS Server" "${PID_DIR}/nidar_gcs.pid"
stop_pid_file "ROS 2 Bringup" "${PID_DIR}/nidar_ros2.pid"

