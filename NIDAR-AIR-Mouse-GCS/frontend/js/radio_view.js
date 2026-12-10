/**
 * RF / Radio Link Status View Controller for NIDAR AirMouse GCS.
 * Displays validated SiK RF transport, queue health, ACK state, and simulation badges
 * using strictly textContent DOM updates without fabricating disconnected RF readings.
 */
class GCSRadioView {
  constructor() {
    this.badge = document.getElementById("radio-badge");
    this.statusText = document.getElementById("rf-status-text");
    this.rssiText = document.getElementById("rf-rssi-text");
    this.lossText = document.getElementById("rf-loss-text");
    this.latencyText = document.getElementById("rf-latency-text");
    this.detailText = document.getElementById("hw-rf-detail");
    this.statsText = document.getElementById("hw-rf-stats");
  }

  updateRadio(rf) {
    if (!rf || typeof rf !== "object") return;
    const isVirtual = Boolean(rf.is_virtual) || String(rf.radio_type || "").startsWith("SIMULATED");
    const profile = String(rf.operating_profile || (isVirtual ? "SIMULATION" : "HARDWARE")).toUpperCase();
    const transportMode = String(rf.transport_mode || (isVirtual ? "VIRTUAL_SERIAL" : "PHYSICAL_SERIAL"));
    const portStr = String(rf.configured_port || "UNCONFIGURED");
    const linkState = String(rf.link_state || (rf.connected ? "CONNECTED" : "DISCONNECTED")).toUpperCase();
    const isStale = Boolean(rf.data_stale);
    const modeTag = isVirtual ? "[SIMULATED SiK]" : "[433MHz SiK]";
    const sikHealthEl = document.getElementById("health-sik-rf");

    const hasValidRssi = (rf.connected || isVirtual) && rf.rssi_dbm !== null && rf.rssi_dbm !== undefined && Number.isFinite(Number(rf.rssi_dbm)) && Number(rf.rssi_dbm) > -119.0;
    const rssiVal = hasValidRssi ? Number(rf.rssi_dbm) : null;
    const lossVal = rf.packet_loss_pct !== null && rf.packet_loss_pct !== undefined && Number.isFinite(Number(rf.packet_loss_pct)) ? Number(rf.packet_loss_pct) : null;
    const latVal = (rf.connected || isVirtual) && rf.latency_ms !== null && rf.latency_ms !== undefined && Number.isFinite(Number(rf.latency_ms)) ? Number(rf.latency_ms) : null;

    if (this.badge) {
      if (!rf.connected) {
        this.badge.textContent = `${linkState} ${modeTag}`;
        this.badge.style.color = "#e74c3c";
      } else if (isVirtual) {
        this.badge.textContent = `SIMULATED (${rssiVal !== null ? `${rssiVal} dBm` : "VIRTUAL"})`;
        this.badge.style.color = "#facc15";
      } else if (isStale) {
        this.badge.textContent = `STALE ${modeTag}`;
        this.badge.style.color = "#f59e0b";
      } else if (rf.signal_quality === "GOOD") {
        this.badge.textContent = `GOOD (${rssiVal !== null ? `${rssiVal} dBm` : "ONLINE"}) ${modeTag}`;
        this.badge.style.color = "#2ecc71";
      } else if (rf.signal_quality === "FAIR") {
        this.badge.textContent = `FAIR (${rssiVal !== null ? `${rssiVal} dBm` : "ONLINE"}) ${modeTag}`;
        this.badge.style.color = "#f39c12";
      } else {
        this.badge.textContent = `POOR (${rssiVal !== null ? `${rssiVal} dBm` : "ONLINE"}) ${modeTag}`;
        this.badge.style.color = "#e74c3c";
      }
    }

    if (sikHealthEl) {
      if (!rf.connected) {
        sikHealthEl.textContent = linkState;
        sikHealthEl.className = "tag-disconnected";
      } else if (isVirtual) {
        sikHealthEl.textContent = `SIMULATED (${rssiVal !== null ? `${rssiVal} dBm` : "VIRTUAL"})`;
        sikHealthEl.className = "tag-sim";
      } else if (isStale) {
        sikHealthEl.textContent = "STALE";
        sikHealthEl.className = "tag-stale";
      } else {
        sikHealthEl.textContent = `${rf.signal_quality} (${latVal !== null ? `${latVal}ms` : "--ms"})`;
        sikHealthEl.className = "tag-ok";
      }
    }

    if (this.statusText) {
      const simNote = isVirtual ? " (SIM)" : "";
      const staleNote = isStale && !isVirtual && rf.connected ? " [STALE]" : "";
      this.statusText.textContent = `${rf.connected ? "CONNECTED" : linkState}${simNote}${staleNote}`;
      this.statusText.style.color = !rf.connected
        ? "var(--status-critical)"
        : (isVirtual ? "#facc15" : (isStale ? "#f59e0b" : "var(--status-nominal)"));
    }

    if (this.rssiText) {
      if (rssiVal === null) {
        this.rssiText.textContent = "UNAVAILABLE";
        this.rssiText.style.color = "var(--status-critical)";
      } else {
        this.rssiText.textContent = isVirtual ? `${rssiVal} dBm (SIM)` : `${rssiVal} dBm`;
        this.rssiText.style.color = rssiVal >= -70
          ? "var(--status-nominal)"
          : (rssiVal >= -85 ? "var(--status-warning)" : "var(--status-critical)");
      }
    }

    if (this.lossText) {
      if (lossVal === null) {
        this.lossText.textContent = "UNAVAILABLE";
        this.lossText.style.color = "var(--status-warning)";
      } else {
        this.lossText.textContent = `${lossVal}%`;
        this.lossText.style.color = lossVal <= 1.0
          ? "var(--status-nominal)"
          : (lossVal <= 4.0 ? "var(--status-warning)" : "var(--status-critical)");
      }
    }

    if (this.latencyText) {
      if (latVal === null) {
        this.latencyText.textContent = "UNAVAILABLE";
        this.latencyText.style.color = "var(--status-warning)";
      } else {
        this.latencyText.textContent = `${latVal}ms`;
        this.latencyText.style.color = latVal <= 40
          ? "var(--status-nominal)"
          : (latVal <= 100 ? "var(--status-warning)" : "var(--status-critical)");
      }
    }

    if (this.detailText) {
      const lastTs = rf.last_packet_timestamp && Number(rf.last_packet_timestamp) > 0
        ? new Date(Number(rf.last_packet_timestamp) * 1000).toLocaleTimeString()
        : "NEVER";
      const errSuffix = rf.last_error ? ` | Err: ${String(rf.last_error)}` : "";
      this.detailText.textContent = `${profile} | ${transportMode} (${portStr}) | Last Pkt: ${lastTs}${errSuffix}`;
    }

    if (this.statsText) {
      const rx = Number(rf.packets_received || 0);
      const corr = Number(rf.corrupt_packets || 0);
      const drop = Number(rf.dropped_packets || 0);
      const rec = Number(rf.reconnect_attempts || 0);
      const qd = Number(rf.queue_depth || 0);
      const acks = Number(rf.pending_acks || 0);
      const rateSuffix = isVirtual && rf.simulated_throughput_bps ? ` | ${rf.simulated_throughput_bps} bps (SIM)` : "";
      this.statsText.textContent = `RX: ${rx} | Corrupt: ${corr} | Drop: ${drop} | Reconn: ${rec} | Q: ${qd} | ACKs: ${acks}${rateSuffix}`;
    }
  }
}

window.GCSRadioView = GCSRadioView;
