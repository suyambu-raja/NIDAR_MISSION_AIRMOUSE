#!/usr/bin/env bash
# =============================================================================
# start_nidar_ros2.sh — Offline ROS 2 Humble & GCS Startup Script (Raspberry Pi 5)
# =============================================================================
# Operates 100% offline (zero apt/pip/git/rosdep network calls).
# Usage:
#   ./scripts/start_nidar_ros2.sh [--profile SIMULATION|HARDWARE] [--build] [--with-gcs]
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

PROFILE="${NIDAR_PROFILE:-SIMULATION}"
DO_BUILD=false
WITH_GCS=false
PID_DIR="${NIDAR_PID_DIR:-/tmp}"
LOG_DIR="${REPO_ROOT}/logs"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --profile)
      PROFILE="${2^^}"
      shift 2
      ;;
    --build)
      DO_BUILD=true
      shift
      ;;
    --with-gcs)
      WITH_GCS=true
      shift
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

if [[ "$PROFILE" != "SIMULATION" && "$PROFILE" != "HARDWARE" ]]; then
  echo "Invalid profile '$PROFILE'. Use SIMULATION or HARDWARE." >&2
  exit 2
fi

if [[ -f "${REPO_ROOT}/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/.env"
  set +a
fi

export NIDAR_PROFILE="$PROFILE"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

ROS_SETUP="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ERROR: ROS 2 underlay not found at ${ROS_SETUP}" >&2
  exit 1
fi

set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u

mkdir -p "$LOG_DIR" "$PID_DIR"

if [[ "$DO_BUILD" == "true" ]]; then
  echo "[NIDAR] Building ROS 2 workspace offline in ${REPO_ROOT}..."
  (cd "$REPO_ROOT" && colcon build --symlink-install --base-paths src/backend --parallel-workers 2)
fi

OVERLAY_SETUP="${REPO_ROOT}/install/setup.bash"
if [[ -f "$OVERLAY_SETUP" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "$OVERLAY_SETUP"
  set -u
else
  echo "WARNING: Workspace overlay (${OVERLAY_SETUP}) not found. Run with --build first." >&2
fi

ROS_PID_FILE="${PID_DIR}/nidar_ros2.pid"
if [[ -f "$ROS_PID_FILE" ]] && kill -0 "$(cat "$ROS_PID_FILE")" 2>/dev/null; then
  echo "[NIDAR] ROS 2 stack already running (PID $(cat "$ROS_PID_FILE"))."
else
  echo "[NIDAR] Starting ROS 2 bringup (profile=${PROFILE})..."
  nohup ros2 launch nidar_bringup nidar_bringup_launch.py \
    profile:="$PROFILE" \
    fcu_url:="${MAVROS_FCU_URL:-/dev/ttyACM0:921600}" \
    lidar_availability:="${LIDAR_AVAILABILITY:-UNCONFIRMED}" \
    rgb_camera_availability:="${RGB_CAMERA_AVAILABILITY:-UNCONFIRMED}" \
    stereo_camera_availability:="${STEREO_CAMERA_AVAILABILITY:-UNCONFIRMED}" \
    optical_flow_availability:="${OPTICAL_FLOW_AVAILABILITY:-UNCONFIRMED}" \
    rangefinder_availability:="${DOWNWARD_RANGEFINDER_AVAILABILITY:-UNCONFIRMED}" \
    >"${LOG_DIR}/nidar_ros2.log" 2>&1 &
  echo $! >"$ROS_PID_FILE"
  echo "[NIDAR] ROS 2 launched (PID $(cat "$ROS_PID_FILE")), log: ${LOG_DIR}/nidar_ros2.log"
fi

if [[ "$WITH_GCS" == "true" ]]; then
  GCS_PID_FILE="${PID_DIR}/nidar_gcs.pid"
  if [[ -f "$GCS_PID_FILE" ]] && kill -0 "$(cat "$GCS_PID_FILE")" 2>/dev/null; then
    echo "[NIDAR] GCS server already running (PID $(cat "$GCS_PID_FILE"))."
  else
    echo "[NIDAR] Starting GCS server (profile=${PROFILE})..."
    nohup python3 "${REPO_ROOT}/NIDAR-AIR-Mouse-GCS/main.py" \
      --profile "$PROFILE" \
      --host 0.0.0.0 \
      --port "${GCS_PORT:-8080}" \
      --no-browser \
      >"${LOG_DIR}/nidar_gcs.log" 2>&1 &
    echo $! >"$GCS_PID_FILE"
    echo "[NIDAR] GCS launched (PID $(cat "$GCS_PID_FILE")), log: ${LOG_DIR}/nidar_gcs.log"
  fi
fi

