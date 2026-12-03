#!/usr/bin/env bash
# ==============================================================================
# NIDAR AirMouse — YOLOv8n to Hailo-8L HEF Conversion & Acquisition Workflow
# Target NPU: Raspberry Pi AI HAT+ 13 TOPS (Hailo-8L, --hw-arch hailo8l)
# Host Requirement: x86_64 Linux (Ubuntu 22.04/24.04) for Hailo DFC / Model Zoo.
#                   Run-time inference runs on Raspberry Pi 5 ARM64 via HailoRT.
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

HW_ARCH="${HW_ARCH:-hailo8l}"
MODEL_NAME="${MODEL_NAME:-yolov8n}"
WEIGHTS_PATH="${WEIGHTS_PATH:-${REPO_ROOT}/models/${MODEL_NAME}.pt}"
ONNX_PATH="${ONNX_PATH:-${REPO_ROOT}/models/${MODEL_NAME}.onnx}"
HAR_PATH="${HAR_PATH:-${REPO_ROOT}/models/${MODEL_NAME}.har}"
QUANT_HAR_PATH="${QUANT_HAR_PATH:-${REPO_ROOT}/models/${MODEL_NAME}_quantized.har}"
OUTPUT_DIR="${OUTPUT_DIR:-${REPO_ROOT}/models/hailo8l}"
HEF_PATH="${HEF_PATH:-${OUTPUT_DIR}/${MODEL_NAME}.hef}"
CALIB_DIR="${CALIB_DIR:-}"
IMG_SIZE="${IMG_SIZE:-640}"
OPSET="${OPSET:-11}"
WORKFLOW_MODE="${WORKFLOW_MODE:-auto}" # auto | model-zoo | custom-dfc | export-onnx
DRY_RUN=false

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Prepare or compile a YOLOv8n model into a Hailo-8L (.hef) binary for NIDAR.

Options:
  --mode <mode>         auto (default), model-zoo, custom-dfc, or export-onnx
  --weights <path>      Input PyTorch .pt weights (default: ${WEIGHTS_PATH})
  --onnx <path>         Intermediate ONNX path (default: ${ONNX_PATH})
  --output <path>       Output .hef path (default: ${HEF_PATH})
  --calib-dir <dir>     Directory of 640x640 representative images for quantization
  --imgsz <int>         Square input size (default: 640)
  --hw-arch <arch>      Hailo architecture (default: hailo8l)
  --dry-run             Print tool availability and commands without executing
  -h, --help            Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) WORKFLOW_MODE="$2"; shift 2 ;;
    --weights) WEIGHTS_PATH="$2"; shift 2 ;;
    --onnx) ONNX_PATH="$2"; shift 2 ;;
    --output) HEF_PATH="$2"; shift 2 ;;
    --calib-dir) CALIB_DIR="$2"; shift 2 ;;
    --imgsz) IMG_SIZE="$2"; shift 2 ;;
    --hw-arch) HW_ARCH="$2"; shift 2 ;;
    --dry-run) DRY_RUN=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[ERROR] Unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

log_info() { echo "[INFO] $*"; }
log_warn() { echo "[WARN] $*"; }
log_err()  { echo "[ERROR] $*" >&2; }

run_cmd() {
  echo "+ $*"
  if [[ "${DRY_RUN}" == "false" ]]; then
    "$@"
  fi
}

check_ultralytics() {
  if command -v yolo >/dev/null 2>&1; then
    return 0
  fi
  if python3 -c "import ultralytics" >/dev/null 2>&1; then
    return 0
  fi
  return 1
}

export_onnx() {
  mkdir -p "$(dirname "${ONNX_PATH}")"
  if [[ ! -f "${WEIGHTS_PATH}" ]] && [[ "${DRY_RUN}" == "false" ]]; then
    log_err "PyTorch weights not found at: ${WEIGHTS_PATH}"
    log_err "Download yolov8n.pt or provide --weights <path-to-custom.pt> first."
    return 1
  fi
  if ! check_ultralytics; then
    log_err "Neither 'yolo' CLI nor Python 'ultralytics' package is installed."
    return 1
  fi

  log_info "Exporting ${WEIGHTS_PATH} -> ${ONNX_PATH} (imgsz=${IMG_SIZE}, opset=${OPSET})"
  if command -v yolo >/dev/null 2>&1; then
    run_cmd yolo export model="${WEIGHTS_PATH}" format=onnx imgsz="${IMG_SIZE}" opset="${OPSET}" simplify=True
  else
    run_cmd python3 -c "from ultralytics import YOLO; YOLO('${WEIGHTS_PATH}').export(format='onnx', imgsz=${IMG_SIZE}, opset=${OPSET}, simplify=True)"
  fi

  local default_exported="${WEIGHTS_PATH%.pt}.onnx"
  if [[ "${DRY_RUN}" == "false" && -f "${default_exported}" && "${default_exported}" != "${ONNX_PATH}" ]]; then
    mv -f "${default_exported}" "${ONNX_PATH}"
  fi
}

compile_with_model_zoo() {
  if ! command -v hailomz >/dev/null 2>&1; then
    log_err "'hailomz' (Hailo Model Zoo CLI) is not installed on this machine."
    log_err "Install Hailo AI Software Suite on x86_64 Ubuntu Linux before compiling HEF files."
    return 1
  fi
  mkdir -p "$(dirname "${HEF_PATH}")"
  local args=(
    compile "${MODEL_NAME}"
    --hw-arch "${HW_ARCH}"
  )
  if [[ -f "${ONNX_PATH}" ]]; then
    args+=(--ckpt "${ONNX_PATH}")
  fi
  if [[ -n "${CALIB_DIR}" ]]; then
    args+=(--calib-path "${CALIB_DIR}")
  fi
  log_info "Compiling ${MODEL_NAME} for ${HW_ARCH} via Hailo Model Zoo"
  run_cmd hailomz "${args[@]}"
  if [[ "${DRY_RUN}" == "false" && -f "${MODEL_NAME}.hef" && "${PWD}/${MODEL_NAME}.hef" != "${HEF_PATH}" ]]; then
    mv -f "${MODEL_NAME}.hef" "${HEF_PATH}"
  fi
}

compile_with_dfc() {
  if ! command -v hailo >/dev/null 2>&1; then
    log_err "'hailo' (Hailo Dataflow Compiler CLI) is not installed on this machine."
    log_err "DFC requires x86_64 Ubuntu Linux with Hailo AI Software Suite."
    return 1
  fi
  if [[ ! -f "${ONNX_PATH}" ]]; then
    export_onnx
  fi
  if [[ -z "${CALIB_DIR}" || ! -d "${CALIB_DIR}" ]]; then
    if [[ "${DRY_RUN}" == "false" ]]; then
      log_err "Custom DFC quantization requires --calib-dir <dir> with representative 640x640 images."
      return 1
    fi
    CALIB_DIR="/path/to/calib_images"
  fi
  mkdir -p "$(dirname "${HEF_PATH}")" "$(dirname "${HAR_PATH}")"
  log_info "Step 1/3: Parsing ONNX to Hailo Archive (${HAR_PATH})"
  run_cmd hailo parser onnx "${ONNX_PATH}" --hw-arch "${HW_ARCH}" -y --har-path "${HAR_PATH}"
  log_info "Step 2/3: Optimizing & quantizing model (${QUANT_HAR_PATH})"
  run_cmd hailo optimize "${HAR_PATH}" --hw-arch "${HW_ARCH}" --calib-set-path "${CALIB_DIR}" --output-har-path "${QUANT_HAR_PATH}"
  log_info "Step 3/3: Compiling HEF for ${HW_ARCH} -> ${HEF_PATH}"
  run_cmd hailo compiler "${QUANT_HAR_PATH}" --hw-arch "${HW_ARCH}" --output-dir "$(dirname "${HEF_PATH}")"
}

main() {
  log_info "Target hardware architecture: ${HW_ARCH}"
  log_info "Workflow mode: ${WORKFLOW_MODE}"
  log_info "Ultralytics available: $(check_ultralytics && echo yes || echo no)"
  log_info "hailomz available:     $(command -v hailomz >/dev/null 2>&1 && echo yes || echo no)"
  log_info "hailo DFC available:   $(command -v hailo >/dev/null 2>&1 && echo yes || echo no)"

  case "${WORKFLOW_MODE}" in
    export-onnx)
      export_onnx
      ;;
    model-zoo)
      compile_with_model_zoo
      ;;
    custom-dfc)
      compile_with_dfc
      ;;
    auto)
      if command -v hailomz >/dev/null 2>&1; then
        compile_with_model_zoo
      elif command -v hailo >/dev/null 2>&1; then
        compile_with_dfc
      else
        log_err "Hailo Model Zoo ('hailomz') and Hailo Dataflow Compiler ('hailo') were not found."
        log_err "No .hef artifact was created. See docs/hailo8l_model_workflow.md for supported build steps."
        exit 1
      fi
      ;;
    *)
      log_err "Invalid --mode '${WORKFLOW_MODE}'. Expected: auto, model-zoo, custom-dfc, export-onnx."
      exit 2
      ;;
  esac
}

main "$@"

