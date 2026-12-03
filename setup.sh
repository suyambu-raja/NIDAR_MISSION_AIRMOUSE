#!/usr/bin/env bash
# setup.sh — Repeatable Raspberry Pi 5 (ARM64) Autonomy Environment Setup
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="${SCRIPT_DIR}/.venv"

echo "[NIDAR] Starting Raspberry Pi 5 ARM64 setup in ${SCRIPT_DIR}..."

if [[ "$(uname -s)" != "Linux" ]]; then
  echo "[NIDAR] ERROR: setup.sh is intended for Raspberry Pi 5 (Linux ARM64) only." >&2
  exit 1
fi

if [[ ! -d "${VENV_DIR}" ]]; then
  echo "[NIDAR] Creating Python virtual environment at ${VENV_DIR}..."
  python3 -m venv --system-site-packages "${VENV_DIR}"
else
  echo "[NIDAR] Reusing existing virtual environment at ${VENV_DIR}."
fi

# shellcheck disable=SC1091
source "${VENV_DIR}/bin/activate"
python3 -m pip install --upgrade pip wheel
python3 -m pip install -r "${SCRIPT_DIR}/requirements.txt"

echo "[NIDAR] Verifying HailoRT & sensor interfaces (read-only)..."
python3 "${SCRIPT_DIR}/scripts/verify_hardware_sensors.py" || true

echo "[NIDAR] Setup complete. Flight outputs remain DISABLED by default (NIDAR_PROFILE=SIMULATION)."
