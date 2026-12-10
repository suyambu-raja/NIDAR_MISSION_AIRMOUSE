/**
 * Isolated Read-Only Historical Mission Replay Controller for NIDAR AirMouse GCS.
 * Strictly separates playback presentation from live SIMULATION / HARDWARE state:
 * - Never sends MAVLink/flight/calibration/parameter commands.
 * - Never writes to SQLite or creates live survivor cards.
 * - Uses textContent DOM construction only to prevent XSS from stored records.
 */
class GCSReplayManager {
  constructor(mapRenderer = null) {
    this.mapRenderer = mapRenderer;
    this.panel = document.getElementById("history-replay-panel");
    this.mapBanner = document.getElementById("replay-map-banner");
    this.profileBadge = document.getElementById("replay-origin-profile-badge");
    this.titleEl = document.getElementById("replay-mission-title");
    this.limitsEl = document.getElementById("replay-limitations-banner");
    this.timeReadout = document.getElementById("replay-time-readout");
    this.stateBadge = document.getElementById("replay-state-badge");
    this.poseKindBadge = document.getElementById("replay-pose-kind");
    this.scrubber = document.getElementById("replay-scrubber");
    this.markersEl = document.getElementById("replay-event-markers");
    this.speedSelect = document.getElementById("replay-speed-select");
    this.interpChk = document.getElementById("chk-replay-interpolate");
    this.telemGrid = document.getElementById("replay-telemetry-grid");
    this.metricsGrid = document.getElementById("replay-metrics-grid");
    this.survsEl = document.getElementById("replay-survivors-list");
    this.commFailsafeEl = document.getElementById("replay-comm-failsafe-box");
    this.missionStateLbl = document.getElementById("replay-mission-state-lbl");
    this.mapLabelLbl = document.getElementById("replay-map-label-lbl");

    this.missionId = null;
    this.metadata = null;
    this.events = [];
    this.durationSec = 0.0;
    this.currentSec = 0.0;
    this.speed = 1.0;
    this.playing = false;
    this.interpolate = false;
    this.active = false;
    this._timerId = null;
    this._tickInFlight = false;

    this._bindControls();
  }

  _authHeaders() {
    try {
      const qs = new URLSearchParams(window.location.search || "");
      const token = qs.get("token") || (typeof window.sessionStorage !== "undefined" ? window.sessionStorage.getItem("nidar_gcs_token") : "");
      return token ? { Authorization: `Bearer ${token}` } : {};
    } catch (_e) {
      return {};
    }
  }

  _bindControls() {
    const bind = (id, fn) => {
      const el = document.getElementById(id);
      if (el) el.addEventListener("click", fn);
    };
    bind("btn-replay-play", () => this.play());
    bind("btn-replay-pause", () => this.pause());
    bind("btn-replay-stop", () => this.stop());
    bind("btn-replay-restart", () => this.restart());
    bind("btn-replay-back", () => this.seek(this.currentSec - 5.0));
    bind("btn-replay-fwd", () => this.seek(this.currentSec + 5.0));
    bind("btn-replay-prev-evt", () => this.stepPreviousEvent());
    bind("btn-replay-next-evt", () => this.stepNextEvent());
    bind("btn-replay-exit", () => this.exitReplay());

    if (this.speedSelect) {
      this.speedSelect.addEventListener("change", (e) => {
        const s = parseFloat(e.target.value);
        this.speed = Number.isFinite(s) && s > 0 ? s : 1.0;
      });
    }
    if (this.interpChk) {
      this.interpChk.addEventListener("change", (e) => {
        this.interpolate = Boolean(e.target.checked);
        if (this.active) this.seek(this.currentSec);
      });
    }
    if (this.scrubber) {
      this.scrubber.addEventListener("input", (e) => {
        const v = parseFloat(e.target.value);
        if (Number.isFinite(v)) this.seek(v);
      });
    }
  }

  async openMission(missionId) {
    if (!missionId || typeof window.fetch !== "function") return null;
    this.pause();
    const mid = String(missionId);
    const hdrs = this._authHeaders();
    const [metaResp, evtResp] = await Promise.all([
      fetch(`/api/missions/${encodeURIComponent(mid)}/replay/metadata`, { headers: hdrs }),
      fetch(`/api/missions/${encodeURIComponent(mid)}/replay/events?limit=500`, { headers: hdrs }),
    ]);
    if (!metaResp.ok) return null;
    const meta = await metaResp.json();
    const evData = evtResp.ok ? await evtResp.json() : { events: [] };

    this.missionId = mid;
    this.metadata = meta;
    this.events = Array.isArray(evData.events) ? evData.events : [];
    this.durationSec = Math.max(0.0, Number(meta.duration_sec || 0));
    this.currentSec = 0.0;
    this.active = true;

    if (this.panel) this.panel.classList.remove("hidden");
    if (this.titleEl) this.titleEl.textContent = `${mid} (${meta.mission?.status || "UNKNOWN"})`;
    if (this.profileBadge) {
      const prof = String(meta.original_operating_profile || "SIMULATION").toUpperCase();
      this.profileBadge.textContent = prof;
      this.profileBadge.className = meta.is_simulation ? "history-badge-sim" : "history-badge-hw";
    }
    if (this.scrubber) {
      this.scrubber.min = "0";
      this.scrubber.max = String(Math.max(0.1, this.durationSec));
      this.scrubber.value = "0";
    }
    if (this.limitsEl) {
      const lims = Array.isArray(meta.limitations) ? meta.limitations.slice(0, 2).join(" | ") : "";
      this.limitsEl.textContent = `HISTORICAL REPLAY (Read-Only): ${lims}`;
    }

    this._renderMetrics(meta.performance_metrics || {});
    this._renderEventMarkers();
    const snap = await this.seek(0.0);
    if (snap && this.mapRenderer && typeof this.mapRenderer.enterReplayMode === "function") {
      this.mapRenderer.enterReplayMode(snap);
    }
    return snap;
  }

  async seek(targetSec) {
    if (!this.missionId || !this.active) return null;
    const clamped = Math.max(0.0, Math.min(this.durationSec, Number(targetSec) || 0.0));
    this.currentSec = Number(clamped.toFixed(2));
    if (this.scrubber) this.scrubber.value = String(this.currentSec);
    if (this.timeReadout) {
      this.timeReadout.textContent = `${this._fmtClock(this.currentSec)} / ${this._fmtClock(this.durationSec)}`;
    }
    if (typeof window.fetch !== "function") return null;
    try {
      const url = `/api/missions/${encodeURIComponent(this.missionId)}/replay/snapshot?t=${encodeURIComponent(String(this.currentSec))}&interpolate=${this.interpolate ? "true" : "false"}`;
      const resp = await fetch(url, { headers: this._authHeaders() });
      if (!resp.ok) return null;
      const snap = await resp.json();
      this.renderSnapshot(snap);
      if (this.mapRenderer && typeof this.mapRenderer.updateReplaySnapshot === "function") {
        this.mapRenderer.updateReplaySnapshot(snap);
      }
      return snap;
    } catch (_e) {
      return null;
    }
  }

  play() {
    if (!this.active || !this.missionId) return;
    if (this.playing) return;
    if (this.currentSec >= this.durationSec && this.durationSec > 0) {
      this.currentSec = 0.0;
    }
    this.playing = true;
    this._updatePlaybackBadge("PLAYING", "tag-ok");
    const stepMs = 250;
    this._timerId = setInterval(async () => {
      if (!this.playing || this._tickInFlight) return;
      this._tickInFlight = true;
      try {
        const nextSec = this.currentSec + (stepMs / 1000.0) * this.speed;
        if (nextSec >= this.durationSec) {
          await this.seek(this.durationSec);
          this.pause();
        } else {
          await this.seek(nextSec);
        }
      } finally {
        this._tickInFlight = false;
      }
    }, stepMs);
  }

  pause() {
    this.playing = false;
    if (this._timerId) {
      clearInterval(this._timerId);
      this._timerId = null;
    }
    if (this.active) this._updatePlaybackBadge("PAUSED", "tag-pending");
  }

  stop() {
    this.pause();
    this._updatePlaybackBadge("STOPPED", "tag-pending");
    return this.seek(0.0);
  }

  restart() {
    this.pause();
    return this.seek(0.0).then(() => this.play());
  }

  stepNextEvent() {
    if (!this.events.length) return Promise.resolve(null);
    const next = this.events.find(e => Number(e.elapsed_sec || 0) > this.currentSec + 0.02);
    return next ? this.seek(Number(next.elapsed_sec)) : this.seek(this.durationSec);
  }

  stepPreviousEvent() {
    if (!this.events.length) return Promise.resolve(null);
    const prevList = this.events.filter(e => Number(e.elapsed_sec || 0) < this.currentSec - 0.02);
    const prev = prevList.length > 0 ? prevList[prevList.length - 1] : null;
    return this.seek(prev ? Number(prev.elapsed_sec) : 0.0);
  }

  exitReplay() {
    this.pause();
    this.active = false;
    this.missionId = null;
    if (this.panel) this.panel.classList.add("hidden");
    if (this.mapBanner) this.mapBanner.classList.add("hidden");
    if (this.mapRenderer && typeof this.mapRenderer.exitReplayMode === "function") {
      this.mapRenderer.exitReplayMode();
    }
  }

  _updatePlaybackBadge(label, cls) {
    if (this.stateBadge) {
      this.stateBadge.textContent = label;
      this.stateBadge.className = cls;
    }
  }

  _fmtClock(sec) {
    const s = Math.max(0, Number(sec) || 0);
    const mins = Math.floor(s / 60);
    const rem = (s % 60).toFixed(1).padStart(4, "0");
    return `${String(mins).padStart(2, "0")}:${rem}`;
  }

  _fillKvGrid(container, pairs) {
    if (!container) return;
    container.textContent = "";
    pairs.forEach(([k, v]) => {
      const box = document.createElement("div");
      box.className = "history-kv-item";
      const lbl = document.createElement("span");
      lbl.className = "history-kv-label";
      lbl.textContent = `${k}: `;
      const val = document.createElement("b");
      val.textContent = (v === null || v === undefined || v === "") ? "UNAVAILABLE" : String(v);
      box.appendChild(lbl);
      box.appendChild(val);
      container.appendChild(box);
    });
  }

  _renderMetrics(m) {
    const simNote = m.is_simulation ? " [SIM ONLY]" : "";
    this._fillKvGrid(this.metricsGrid, [
      ["Duration", m.total_duration_sec !== undefined && m.total_duration_sec !== null ? `${m.total_duration_sec}s` : "UNAVAILABLE"],
      ["Distance", m.recorded_distance_traveled_m !== null && m.recorded_distance_traveled_m !== undefined ? `${m.recorded_distance_traveled_m} m${simNote}` : "UNAVAILABLE"],
      ["Max Alt", m.max_altitude_m !== null && m.max_altitude_m !== undefined ? `${m.max_altitude_m} m` : "UNAVAILABLE"],
      ["Avg Speed", m.avg_speed_mps !== null && m.avg_speed_mps !== undefined ? `${m.avg_speed_mps} m/s` : "UNAVAILABLE"],
      ["Min Batt", m.min_battery_pct !== null && m.min_battery_pct !== undefined ? `${m.min_battery_pct}%` : "UNAVAILABLE"],
      ["Confirmed Surv", m.confirmed_survivor_count ?? 0],
      ["Unconfirmed", m.unconfirmed_observation_count ?? 0],
      ["Time to 1st Surv", m.time_to_first_confirmed_survivor_sec !== null && m.time_to_first_confirmed_survivor_sec !== undefined ? `${m.time_to_first_confirmed_survivor_sec}s` : "UNAVAILABLE"],
      ["Comm Drops", m.comm_interruptions ?? 0],
      ["Failsafes", m.failsafe_count ?? 0],
      ["Explored Est.", m.explored_area_m2 !== null && m.explored_area_m2 !== undefined ? `${m.explored_area_m2} m² (${m.explored_area_pct}%)` : "UNAVAILABLE"],
    ]);
  }

  _renderEventMarkers() {
    if (!this.markersEl) return;
    this.markersEl.textContent = "";
    this.events.slice(0, 60).forEach(ev => {
      const chip = document.createElement("button");
      chip.type = "button";
      const isWarn = ev.kind === "FAILSAFE" || String(ev.level || "").toUpperCase() === "CRITICAL";
      chip.className = isWarn ? "replay-evt-chip replay-evt-chip-warn" : "replay-evt-chip";
      chip.textContent = `${this._fmtClock(ev.elapsed_sec)} ${String(ev.category || ev.kind || "EVT")}`;
      chip.title = String(ev.message || "");
      chip.addEventListener("click", () => this.seek(Number(ev.elapsed_sec || 0)));
      this.markersEl.appendChild(chip);
    });
  }

  renderSnapshot(snap) {
    if (!snap || typeof snap !== "object") return;
    const t = snap.telemetry;
    if (this.missionStateLbl) {
      this.missionStateLbl.textContent = String(snap.recorded_mission_state || "UNAVAILABLE");
    }
    if (this.mapLabelLbl) {
      this.mapLabelLbl.textContent = `Map: ${String(snap.map_label || "UNAVAILABLE")}`;
    }
    if (this.poseKindBadge) {
      const interp = Boolean(snap.display_position_interpolated);
      this.poseKindBadge.textContent = interp ? "INTERPOLATED DISPLAY" : "RECORDED SAMPLE";
      this.poseKindBadge.className = interp ? "tag-unverified" : "tag-ok";
    }
    if (this.mapBanner) {
      this.mapBanner.classList.remove("hidden");
      this.mapBanner.textContent = `HISTORICAL REPLAY [${snap.original_operating_profile}] | ${snap.map_label || "UNAVAILABLE"} | t=${this._fmtClock(snap.target_sec)} (Read-Only)`;
    }

    const numStr = (val, unit = "") => (val === null || val === undefined || !Number.isFinite(Number(val))) ? "UNAVAILABLE" : `${val}${unit}`;
    this._fillKvGrid(this.telemGrid, t ? [
      ["Local Pose", `${numStr(t.x_m)}m, ${numStr(t.y_m)}m, ${numStr(t.z_m)}m`],
      ["Altitude", numStr(t.altitude_m, " m")],
      ["Speed", numStr(t.speed_mps, " m/s")],
      ["Heading / Grid", `${numStr(t.heading_deg, "°")} (${t.grid_cell || "UNAVAILABLE"})`],
      ["Roll / Pitch / Yaw", `${numStr(t.roll_deg)} / ${numStr(t.pitch_deg)} / ${numStr(t.yaw_deg)}`],
      ["Battery", `${numStr(t.battery_v, "V")} (${numStr(t.battery_pct, "%")})`],
      ["Flight Mode", t.flight_mode || "UNAVAILABLE"],
      ["Telemetry Source", `${t.telemetry_source || "INTERNAL_SIMULATION"} (${t.coord_frame || "map"}${t.localization_verified === false ? " UNVERIFIED" : ""})`],
      ["Recorded Armed", t.recorded_armed ? "RECORDED: ARMED (Historical)" : "RECORDED: DISARMED (Historical)"],
    ] : [
      ["Telemetry", "UNAVAILABLE at this timestamp"],
    ]);

    if (this.survsEl) {
      this.survsEl.textContent = "";
      const survs = Array.isArray(snap.survivors) ? snap.survivors : [];
      if (survs.length === 0) {
        const empty = document.createElement("div");
        empty.className = "history-empty-note";
        empty.textContent = "No survivors detected yet at this playback timestamp.";
        this.survsEl.appendChild(empty);
      } else {
        survs.forEach(sv => {
          const row = document.createElement("div");
          row.className = "history-subrow";
          const conf = sv.confidence !== null && sv.confidence !== undefined ? `${Math.round(Number(sv.confidence) * 100)}%` : "UNAVAILABLE";
          const tag = (sv.confirmed_human === false || String(sv.status || "").toUpperCase() === "UNCONFIRMED") ? "[UNCONFIRMED]" : "[CONFIRMED]";
          const lim = sv.history_limited ? " (latest state only)" : "";
          row.textContent = `${sv.survivor_id || sv.id} ${tag} | Grid ${sv.grid_cell || "UNAVAILABLE"} (${numStr(sv.local_x)}, ${numStr(sv.local_y)}) | ${sv.source || "UNKNOWN"} | ${conf} | ${sv.status}${lim}`;
          this.survsEl.appendChild(row);
        });
      }
    }

    if (this.commFailsafeEl) {
      this.commFailsafeEl.textContent = "";
      const c = snap.comm_status;
      const commRow = document.createElement("div");
      commRow.className = "history-subrow";
      commRow.textContent = c
        ? `[HISTORICAL COMM] ${c.link_state} | Loss: ${c.packet_loss_pct ?? "UNAVAILABLE"}% | Lat: ${c.latency_ms ?? "UNAVAILABLE"}ms | RX: ${c.packets_received ?? 0} | Drop: ${c.dropped_packets ?? 0}`
        : "[HISTORICAL COMM] UNAVAILABLE";
      this.commFailsafeEl.appendChild(commRow);

      const h = snap.system_health;
      const hRow = document.createElement("div");
      hRow.className = "history-subrow";
      hRow.textContent = h && h.payload
        ? `[HISTORICAL HEALTH] FCU: ${h.payload.flight_controller_status || "UNAVAILABLE"} | Thermal: ${h.payload.thermal_array_status || "UNAVAILABLE"}`
        : "[HISTORICAL HEALTH] UNAVAILABLE (Live host metrics excluded)";
      this.commFailsafeEl.appendChild(hRow);

      const fsList = Array.isArray(snap.failsafes) ? snap.failsafes : [];
      if (fsList.length === 0) {
        const fsEmpty = document.createElement("div");
        fsEmpty.className = "history-subrow";
        fsEmpty.textContent = "[FAILSAFES] None triggered up to this timestamp.";
        this.commFailsafeEl.appendChild(fsEmpty);
      } else {
        fsList.forEach(fs => {
          const row = document.createElement("div");
          row.className = "history-subrow";
          row.style.color = "#fca5a5";
          row.textContent = `[FAILSAFE ${fs.severity}] ${fs.failsafe_type}: ${fs.action_taken || ""}`;
          this.commFailsafeEl.appendChild(row);
        });
      }
    }
  }
}

window.GCSReplayManager = GCSReplayManager;
