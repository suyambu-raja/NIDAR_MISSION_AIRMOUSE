#!/usr/bin/env bash
# ==============================================================================
# prepare_rpi5_env.sh — Raspberry Pi 5 (8GB ARM64) Onboard Environment Setup
# Prepares local venv + runtime log directories without altering boot configs
# or enabling physical hardware interfaces automatically.
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
VENV_DIR="${REPO_ROOT}/.venv_rpi5"
WHEEL_DIR="${REPO_ROOT}/deployment/wheelhouse/arm64"
REQ_FILE="${REPO_ROOT}/deployment/requirements/requirements-rpi5-arm64.txt"

ARCH="$(uname -m)"
echo "[RPi5 Prep] Architecture: ${ARCH} | Python: $(python3 --version 2>&1)"
if [[ "${ARCH}" != "aarch64" && "${ARCH}" != "arm64" ]]; then
  echo "[RPi5 Prep] WARNING: Not running on ARM64 target (${ARCH}). Proceeding with dry preparation only." >&2
fi

mkdir -p \
  "${REPO_ROOT}/NIDAR-AIR-Mouse-GCS/logs/exports" \
  "${REPO_ROOT}/NIDAR-AIR-Mouse-GCS/logs/backups"

if [[ ! -d "${VENV_DIR}" ]]; then
  echo "[RPi5 Prep] Creating ARM64 venv (with --system-site-packages for apt rclpy/hailort access)..."
  python3 -m venv --system-site-packages "${VENV_DIR}"
fi

if [[ -d "${WHEEL_DIR}" ]] && compgen -G "${WHEEL_DIR}/*.whl" >/dev/null; then
  echo "[RPi5 Prep] Installing offline ARM64 wheels from ${WHEEL_DIR}..."
  "${VENV_DIR}/bin/pip" install --no-index --find-links "${WHEEL_DIR}" -r "${REQ_FILE}"
else
  echo "[RPi5 Prep] Offline ARM64 wheelhouse empty (${WHEEL_DIR}); skipping pip install."
  echo "[RPi5 Prep] Run online: ${VENV_DIR}/bin/pip install -r ${REQ_FILE}"
fi

echo "[RPi5 Prep] Running read-only hardware diagnostics..."
"${VENV_DIR}/bin/python" "${REPO_ROOT}/deployment/diagnostics/rpi5_preflight_diag.py" || true

echo "[RPi5 Prep] Complete. Manual root commands still required on physical Pi 5 before HARDWARE mode:"
echo "  1) Enable I2C (/dev/i2c-1) and verify MLX90640 @ 0x33: sudo i2cdetect -y 1"
echo "  2) Install Hailo runtime: sudo apt install -y hailo-all && hailortcli fw-control identify"
echo "  3) Check serial ports: ls -l /dev/ttyACM0 /dev/ttyUSB0"
