/**
 * RF / Radio Link Status View Controller for NIDAR AirMouse GCS.
 */
class GCSRadioView {
  constructor() {
    this.badge = document.getElementById("radio-badge");
    this.statusText = document.getElementById("rf-status-text");
    this.rssiText = document.getElementById("rf-rssi-text");
    this.lossText = document.getElementById("rf-loss-text");
    this.latencyText = document.getElementById("rf-latency-text");
  }

  updateRadio(rf) {
    const isVirtual = Boolean(rf.is_virtual) || String(rf.radio_type || "").startsWith("SIMULATED");
    const modeTag = isVirtual ? "[VIRTUAL SiK]" : "[433MHz SiK]";
    const sikHealthEl = document.getElementById("health-sik-rf");

    if (this.badge) {
      if (!rf.connected) {
        this.badge.textContent = `NO SIGNAL ${modeTag}`;
        this.badge.style.color = "#e74c3c";
      } else if (isVirtual) {
        this.badge.textContent = `SIMULATED (${rf.rssi_dbm} dBm)`;
        this.badge.style.color = "#facc15";
      } else if (rf.signal_quality === "GOOD") {
        this.badge.textContent = `GOOD (${rf.rssi_dbm} dBm) ${modeTag}`;
        this.badge.style.color = "#2ecc71";
      } else if (rf.signal_quality === "FAIR") {
        this.badge.textContent = `FAIR (${rf.rssi_dbm} dBm) ${modeTag}`;
        this.badge.style.color = "#f39c12";
      } else {
        this.badge.textContent = `POOR (${rf.rssi_dbm} dBm) ${modeTag}`;
        this.badge.style.color = "#e74c3c";
      }
    }

    if (sikHealthEl) {
      if (!rf.connected) {
        sikHealthEl.textContent = "DISCONNECTED";
        sikHealthEl.className = "tag-disconnected";
      } else if (isVirtual) {
        sikHealthEl.textContent = `SIMULATED (${rf.rssi_dbm} dBm)`;
        sikHealthEl.className = "tag-sim";
      } else {
        sikHealthEl.textContent = `${rf.signal_quality} (${rf.rssi_dbm} dBm | ${rf.latency_ms}ms)`;
        sikHealthEl.className = "tag-ok";
      }
    }

    if (this.statusText) {
      this.statusText.textContent = rf.connected ? "CONNECTED" : "LINK LOST";
      this.statusText.style.color = rf.connected ? "var(--status-nominal)" : "var(--status-critical)";
    }

    if (this.rssiText) {
      this.rssiText.textContent = `${rf.rssi_dbm} dBm`;
      if (rf.rssi_dbm >= -70) {
        this.rssiText.style.color = "var(--status-nominal)";
      } else if (rf.rssi_dbm >= -85) {
        this.rssiText.style.color = "var(--status-warning)";
      } else {
        this.rssiText.style.color = "var(--status-critical)";
      }
    }

    if (this.lossText) {
      this.lossText.textContent = `${rf.packet_loss_pct}%`;
      if (rf.packet_loss_pct <= 1.0) {
        this.lossText.style.color = "var(--status-nominal)";
      } else if (rf.packet_loss_pct <= 4.0) {
        this.lossText.style.color = "var(--status-warning)";
      } else {
        this.lossText.style.color = "var(--status-critical)";
      }
    }

    if (this.latencyText) {
      this.latencyText.textContent = `${rf.latency_ms}ms`;
      if (rf.latency_ms <= 40) {
        this.latencyText.style.color = "var(--status-nominal)";
      } else if (rf.latency_ms <= 100) {
        this.latencyText.style.color = "var(--status-warning)";
      } else {
        this.latencyText.style.color = "var(--status-critical)";
      }
    }
  }
}

window.GCSRadioView = GCSRadioView;
