# YOLOv8n to Hailo-8L (`.hef`) Model Workflow

This document defines the supported workflow for obtaining or compiling a YOLOv8n human-detection model for the **Raspberry Pi AI HAT+ 13 TOPS (Hailo-8L)** used in the NIDAR AirMouse companion compute stack.

> **Current Local Verification Status:**
> Neither a compiled `.hef` model binary nor the Hailo Dataflow Compiler / `hailo_platform` runtime is installed in the local Windows development environment, and physical AI HAT+ hardware has not arrived yet. Local development uses CPU inference (`ultralytics`) or the explicit mock backend (`MockInferenceBackend`). Real `.hef` compilation and NPU execution remain **pending hardware and Hailo toolchain availability**.

---

## 1. Architecture & Runtime Split

| Stage | Environment | Purpose |
| :--- | :--- | :--- |
| **1. Model Export & Compilation** | x86_64 Ubuntu Linux (22.04 / 24.04) + Hailo AI Software Suite | Export `yolov8n.pt` -> ONNX (`opset=11`, `640x640`) and compile to `yolov8n.hef` with `--hw-arch hailo8l`. |
| **2. Onboard Deployment** | Raspberry Pi 5 (8 GB RAM, Debian/Ubuntu ARM64) + AI HAT+ (Hailo-8L) | Run `.hef` on `/dev/hailo0` via HailoRT (`hailo_platform`) inside `detection_node`. |
| **3. Local Development** | Windows / Linux Dev Workstation | Run `CPUInferenceBackend` (if `.pt` + `ultralytics` are present) or `MockInferenceBackend` for unit/pipeline testing. |

---

## 2. Option A — Pre-Compiled Official Hailo-8L Model (Recommended Baseline)

For standard COCO 80-class person detection (`class_id = 0`) at `640x640`, Hailo provides pre-compiled Hailo-8L binaries through the **Raspberry Pi `hailo-models` package / Hailo Model Zoo (`hailo8l`)**.

On Raspberry Pi OS (Bookworm 64-bit) with the AI HAT+ installed:

```bash
sudo apt update
sudo apt install -y hailo-all
# Check device visibility and firmware
hailortcli fw-control identify
# Pre-installed YOLOv8 HEF models are typically placed under:
ls -l /usr/share/hailo-models/
```

If using a pre-compiled COCO `yolov8n.hef` or `yolov8s.hef` for `hailo8l`, copy or reference its path directly via `HAILO_HEF_PATH`:

```bash
export HAILO_INFERENCE_BACKEND=hailo
export HAILO_DEVICE=/dev/hailo0
export HAILO_HEF_PATH=/usr/share/hailo-models/yolov8n_h8l.hef
```

> Verify the exact filename in `/usr/share/hailo-models/` on your target Raspberry Pi image before launching.

---

## 3. Option B — Compiling Custom `yolov8n.pt` to `.hef` (`hailo8l`)

Use this workflow when training custom disaster-response/aerial survivor weights on x86_64 Linux with the Hailo Dataflow Compiler (DFC) and Hailo Model Zoo (`hailomz`).

### Step 1: Export `yolov8n.pt` to ONNX

```bash
yolo export model=models/yolov8n.pt format=onnx imgsz=640 opset=11 simplify=True
```

Requirements for reliable Hailo parsing:
- Static square input shape (`640x640`, `dynamic=False`)
- ONNX `opset=11`
- Do **not** include unsupported dynamic post-processing ops in custom forks unless matching Hailo Model Zoo NMS post-processing config.

### Step 2: Compile via Hailo Model Zoo (`hailomz`)

```bash
./scripts/convert_yolov8_to_hailo_hef.sh \
  --mode model-zoo \
  --weights models/yolov8n.pt \
  --onnx models/yolov8n.onnx \
  --calib-dir /path/to/coco_or_aerial_calib_640 \
  --output models/hailo8l/yolov8n.hef
```

### Step 3: Or Compile via Hailo Dataflow Compiler (`hailo`)

```bash
./scripts/convert_yolov8_to_hailo_hef.sh \
  --mode custom-dfc \
  --onnx models/yolov8n.onnx \
  --calib-dir /path/to/coco_or_aerial_calib_640 \
  --output models/hailo8l/yolov8n.hef
```

Under the hood this runs:
1. `hailo parser onnx <onnx> --hw-arch hailo8l -y --har-path models/yolov8n.har`
2. `hailo optimize models/yolov8n.har --hw-arch hailo8l --calib-set-path <calib_dir> --output-har-path models/yolov8n_quantized.har`
3. `hailo compiler models/yolov8n_quantized.har --hw-arch hailo8l --output-dir models/hailo8l`

### Calibration Dataset Guidelines
- Provide at least **64–128 representative 640x640 RGB images** matching your mission camera altitude, lighting, and human targets.
- Poor calibration sets cause quantization accuracy drops on INT8 weights even when FP32 ONNX accuracy is high.

---

## 4. Configuring `detection_node` & Bringup

`detection_node` exposes modular backend parameters and environment variables in [`src/backend/detection_node/detection_node/detection_node.py`](../src/backend/detection_node/detection_node/detection_node.py):

- `inference_backend` (`HAILO_INFERENCE_BACKEND`, default `auto`):
  - `auto`: selects `HailoInferenceBackend` when `/dev/hailo0`, `hailo_platform`, and a valid `.hef` path are available; otherwise falls back cleanly to `CPUInferenceBackend` if a CPU `.pt`/`.onnx` model is configured, or logs an explicit load error.
  - `hailo`: forces Hailo-8L backend; refuses silent simulation/mock fallback and reports disconnected/unloaded status if the NPU or `.hef` is unavailable.
  - `cpu`: uses Ultralytics CPU inference (`device='cpu'`).
  - `mock`: uses `MockInferenceBackend` for deterministic offline pipeline/CI testing (`is_mock=True` is always flagged on `/detection/status`).
- `hailo_device` (`HAILO_DEVICE`, default `/dev/hailo0`)
- `hailo_hef_path` (`HAILO_HEF_PATH`, default `""`)
- `rgb_model_path` (CPU Ultralytics `.pt`/`.onnx` path)
- `rgb_confidence_threshold` (default `0.45`)

Launch example on Raspberry Pi 5 with Hailo-8L:

```bash
ros2 launch nidar_bringup nidar_bringup_launch.py \
  inference_backend:=hailo \
  hailo_device:=/dev/hailo0 \
  hailo_hef_path:=/opt/nidar/models/yolov8n_hailo8l.hef \
  rgb_confidence_threshold:=0.5
```

---

## 5. Pending Hardware & Toolchain Validation Checklist

The following items **cannot be verified locally** without the Hailo DFC toolchain and physical Raspberry Pi 5 + AI HAT+:
- [ ] Compiling `yolov8n.onnx` -> `yolov8n.hef` with `--hw-arch hailo8l` and real calibration images.
- [ ] Running `hailortcli fw-control identify` and `hailortcli run <model.hef>` on physical `/dev/hailo0`.
- [ ] Validating output tensor shapes/order (`hailo_nms` vs raw heads) on the target compiled `.hef` inside `HailoInferenceBackend`.
- [ ] Measuring end-to-end NPU FPS, latency, and AI HAT+ thermal throttling under sustained flight load.

