/**
 * Dual Camera (RGB & Thermal) View Controller for Mission Planner GCS.
 * Feeds the Payload Tab video viewports and the floating Map PiP window.
 */
class GCSCameraView {
  constructor() {
    this.rgbImg = document.getElementById("img-rgb-stream");
    this.thermalImg = document.getElementById("img-thermal-stream");
    this.pipImg = document.getElementById("pip-video-img");
    this.pipTitle = document.getElementById("pip-title");
    this.btnPipToggle = document.getElementById("btn-pip-toggle-cam");

    this.rgbBadge = document.getElementById("rgb-status-badge");
    this.thermalBadge = document.getElementById("thermal-status-badge");

    this.activePipCam = "rgb"; // "rgb" or "thermal"

    if (this.btnPipToggle) {
      this.btnPipToggle.addEventListener("click", () => {
        this.activePipCam = this.activePipCam === "rgb" ? "thermal" : "rgb";
        if (this.pipTitle) {
          this.pipTitle.textContent = this.activePipCam === "rgb" ? "FPV: RGB CAMERA" : "FPV: MLX90640 Thermal (32x24)";
        }
      });
    }
  }

  updateFrame(payload) {
    const camId = payload.camera_id;
    const b64 = payload.frame_base64;
    const src = b64 ? `data:image/jpeg;base64,${b64}` : "";
    const statusText = payload.status === "LIVE" ? "LIVE" : (payload.status === "SIMULATED" ? "SIM" : "NO SIGNAL");
    const fpsText = Number.isFinite(Number(payload.fps)) ? ` (${Number(payload.fps).toFixed(0)} fps)` : "";

    if (camId === "rgb") {
      if (this.rgbImg && src) this.rgbImg.src = src;
      if (this.rgbBadge) {
        this.rgbBadge.textContent = `${statusText}${fpsText}`;
      }
      if (this.pipImg && src && this.activePipCam === "rgb") {
        this.pipImg.src = src;
      }
    } else if (camId === "thermal") {
      if (this.thermalImg && src) this.thermalImg.src = src;
      if (this.thermalBadge) {
        this.thermalBadge.textContent = `${statusText}${fpsText}`;
      }
      if (this.pipImg && src && this.activePipCam === "thermal") {
        this.pipImg.src = src;
      }
    }
  }

  updateHudTelemetry(velocity, altitude) {
    // HUD overlays
  }

  updateStatus(camStatus) {
    if (!camStatus || typeof camStatus !== "object") return;
    const status = String(camStatus.status || "UNCONFIRMED");
    const fps = Number.isFinite(Number(camStatus.observed_fps ?? camStatus.fps))
      ? Number(camStatus.observed_fps ?? camStatus.fps).toFixed(1)
      : "0.0";
    if (this.rgbBadge) {
      this.rgbBadge.textContent =
        status === "STALE" || status === "NO_LIVE_FRAME"
          ? `${status} (${fps} fps)`
          : `${status === "SIMULATED" ? "SIM" : status} (${fps} fps)`;
    }
  }
}

window.GCSCameraView = GCSCameraView;
