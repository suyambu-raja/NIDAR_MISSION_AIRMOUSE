/**
 * Mission History & Report Export Controller for NIDAR AirMouse GCS (DATA -> History tab).
 * Uses strictly safe DOM construction (textContent) to prevent XSS from stored mission fields.
 */
class GCSHistoryManager {
  constructor() {
    this.tbody = document.getElementById("history-missions-tbody");
    this.stateBanner = document.getElementById("history-state-banner");
    this.searchInput = document.getElementById("history-search");
    this.profileFilter = document.getElementById("history-profile-filter");
    this.statusFilter = document.getElementById("history-status-filter");
    this.refreshBtn = document.getElementById("btn-history-refresh");
    this.prevBtn = document.getElementById("history-prev-page");
    this.nextBtn = document.getElementById("history-next-page");
    this.pageInfo = document.getElementById("history-page-info");
    this.detailPanel = document.getElementById("history-detail-panel");
    this.detailTitle = document.getElementById("history-detail-title");
    this.detailSummaryGrid = document.getElementById("history-detail-summary");
    this.detailSurvivors = document.getElementById("history-detail-survivors");
    this.detailEvents = document.getElementById("history-detail-events");
    this.btnExportJson = document.getElementById("btn-history-export-json");
    this.btnExportCsv = document.getElementById("btn-history-export-csv");
    this.btnExportMap = document.getElementById("btn-history-export-map");
    this.btnViewReport = document.getElementById("btn-history-view-report");
    this.btnReplay = document.getElementById("btn-history-replay");

    this.limit = 10;
    this.offset = 0;
    this.total = 0;
    this.selectedMissionId = null;
    this._searchTimer = null;

    this._bindEvents();
  }

  _authHeaders() {
    const token = this._resolveToken();
    return token ? { Authorization: `Bearer ${token}` } : {};
  }

  _resolveToken() {
    try {
      const qs = new URLSearchParams(window.location.search || "");
      const fromQuery = qs.get("token");
      if (fromQuery) return fromQuery;
      if (typeof window.sessionStorage !== "undefined") {
        return window.sessionStorage.getItem("nidar_gcs_token") || "";
      }
    } catch (_e) {
      return "";
    }
    return "";
  }

  _withTokenUrl(urlPath) {
    const token = this._resolveToken();
    if (!token) return urlPath;
    const sep = urlPath.includes("?") ? "&" : "?";
    return `${urlPath}${sep}token=${encodeURIComponent(token)}`;
  }

  _bindEvents() {
    if (this.refreshBtn) {
      this.refreshBtn.addEventListener("click", () => this.loadMissions(0));
    }
    if (this.profileFilter) {
      this.profileFilter.addEventListener("change", () => this.loadMissions(0));
    }
    if (this.statusFilter) {
      this.statusFilter.addEventListener("change", () => this.loadMissions(0));
    }
    if (this.searchInput) {
      this.searchInput.addEventListener("input", () => {
        clearTimeout(this._searchTimer);
        this._searchTimer = setTimeout(() => this.loadMissions(0), 250);
      });
    }
    if (this.prevBtn) {
      this.prevBtn.addEventListener("click", () => {
        if (this.offset > 0) {
          this.loadMissions(Math.max(0, this.offset - this.limit));
        }
      });
    }
    if (this.nextBtn) {
      this.nextBtn.addEventListener("click", () => {
        if (this.offset + this.limit < this.total) {
          this.loadMissions(this.offset + this.limit);
        }
      });
    }
    if (this.btnExportJson) {
      this.btnExportJson.addEventListener("click", () => this.exportMission(this.selectedMissionId, "json"));
    }
    if (this.btnExportCsv) {
      this.btnExportCsv.addEventListener("click", () => this.exportMission(this.selectedMissionId, "csv"));
    }
    if (this.btnExportMap) {
      this.btnExportMap.addEventListener("click", () => this.exportMission(this.selectedMissionId, "map"));
    }
    if (this.btnViewReport) {
      this.btnViewReport.addEventListener("click", () => this.openPrintableReport(this.selectedMissionId));
    }
    if (this.btnReplay) {
      this.btnReplay.addEventListener("click", () => {
        if (this.selectedMissionId && window._gcsReplay && typeof window._gcsReplay.openMission === "function") {
          window._gcsReplay.openMission(this.selectedMissionId);
        }
      });
    }

    const histTabBtn = document.querySelector('.mp-tab-btn[data-tab="tab-history"]');
    if (histTabBtn) {
      histTabBtn.addEventListener("click", () => this.loadMissions(this.offset));
    }
  }

  _setBanner(kind, message) {
    if (!this.stateBanner) return;
    const allowed = new Set(["loading", "empty", "error", "hidden"]);
    const safeKind = allowed.has(kind) ? kind : "hidden";
    this.stateBanner.className = `history-state-banner history-state-${safeKind}`;
    this.stateBanner.textContent = String(message || "");
  }

  _fmtTimestamp(ts) {
    if (ts === null || ts === undefined || !Number.isFinite(Number(ts))) {
      return "UNAVAILABLE";
    }
    try {
      const d = new Date(Number(ts) * 1000);
      return d.toLocaleString();
    } catch (_e) {
      return "UNAVAILABLE";
    }
  }

  _fmtDuration(sec) {
    if (sec === null || sec === undefined || !Number.isFinite(Number(sec))) {
      return "0.0s";
    }
    const s = Math.max(0, Math.round(Number(sec)));
    const m = Math.floor(s / 60);
    const r = s % 60;
    return m > 0 ? `${m}m ${String(r).padStart(2, "0")}s` : `${r}s`;
  }

  async loadMissions(newOffset = 0) {
    this.offset = Math.max(0, Number(newOffset) || 0);
    this._setBanner("loading", "Loading mission history...");

    const params = new URLSearchParams();
    params.set("limit", String(this.limit));
    params.set("offset", String(this.offset));
    const prof = this.profileFilter ? String(this.profileFilter.value || "ALL") : "ALL";
    if (prof && prof !== "ALL") params.set("profile", prof);
    const st = this.statusFilter ? String(this.statusFilter.value || "ALL") : "ALL";
    if (st && st !== "ALL") params.set("status", st);
    const q = this.searchInput ? String(this.searchInput.value || "").trim() : "";
    if (q) params.set("search", q);

    try {
      const resp = await fetch(`/api/missions?${params.toString()}`, { headers: this._authHeaders() });
      if (!resp.ok) {
        const errText = `Failed to load mission history (HTTP ${resp.status})`;
        this._setBanner("error", errText);
        if (this.tbody) this.tbody.textContent = "";
        return;
      }
      const data = await resp.json();
      const missions = Array.isArray(data.missions) ? data.missions : [];
      this.total = Number(data.total || 0);
      this.renderMissionRows(missions);
      this._updatePagination();

      if (missions.length === 0) {
        this._setBanner("empty", "No recorded missions match the current filters.");
      } else {
        this._setBanner("hidden", "");
      }
    } catch (err) {
      this._setBanner("error", `Error loading mission history: ${String(err && err.message ? err.message : err)}`);
    }
  }

  _updatePagination() {
    if (this.pageInfo) {
      if (this.total === 0) {
        this.pageInfo.textContent = "0 of 0";
      } else {
        const start = this.offset + 1;
        const end = Math.min(this.total, this.offset + this.limit);
        this.pageInfo.textContent = `${start}-${end} of ${this.total}`;
      }
    }
    if (this.prevBtn) this.prevBtn.disabled = this.offset <= 0;
    if (this.nextBtn) this.nextBtn.disabled = (this.offset + this.limit) >= this.total;
  }

  renderMissionRows(missions) {
    if (!this.tbody) return;
    this.tbody.textContent = "";

    (missions || []).forEach((m) => {
      const tr = document.createElement("tr");
      if (this.selectedMissionId && this.selectedMissionId === m.mission_id) {
        tr.className = "history-row-selected";
      }

      const idTd = document.createElement("td");
      idTd.className = "history-id-cell";
      idTd.textContent = String(m.mission_id || "");

      const dtTd = document.createElement("td");
      dtTd.textContent = this._fmtTimestamp(m.start_timestamp);

      const durTd = document.createElement("td");
      durTd.textContent = this._fmtDuration(m.duration_sec);

      const profTd = document.createElement("td");
      const profBadge = document.createElement("span");
      const isSim = Boolean(m.is_simulation || String(m.operating_profile || "").toUpperCase() === "SIMULATION");
      profBadge.className = isSim ? "history-badge-sim" : "history-badge-hw";
      profBadge.textContent = isSim ? "SIMULATION" : "HARDWARE";
      profTd.appendChild(profBadge);

      const stTd = document.createElement("td");
      const stBadge = document.createElement("span");
      const rawStatus = String(m.status || "UNKNOWN").toUpperCase();
      const safeStCls = rawStatus === "MISSION_COMPLETE" ? "complete" : (rawStatus.includes("ABORT") || rawStatus.includes("INCOMPLETE") ? "warn" : "active");
      stBadge.className = `history-status-${safeStCls}`;
      stBadge.textContent = rawStatus;
      stTd.appendChild(stBadge);

      const survTd = document.createElement("td");
      survTd.textContent = String(m.survivor_count !== undefined ? m.survivor_count : 0);

      const actTd = document.createElement("td");
      actTd.className = "history-actions-cell";

      const makeBtn = (label, title, onClick) => {
        const b = document.createElement("button");
        b.type = "button";
        b.className = "mp-mini-btn";
        b.textContent = label;
        b.title = title;
        b.addEventListener("click", (ev) => {
          ev.stopPropagation();
          onClick();
        });
        return b;
      };

      actTd.appendChild(makeBtn("View", "Inspect mission details & report", () => this.loadMissionDetails(m.mission_id)));
      actTd.appendChild(makeBtn("Replay", "Open read-only historical mission replay", () => {
        if (window._gcsReplay && typeof window._gcsReplay.openMission === "function") {
          window._gcsReplay.openMission(m.mission_id);
        }
      }));
      actTd.appendChild(makeBtn("JSON", "Export full mission JSON", () => this.exportMission(m.mission_id, "json")));
      actTd.appendChild(makeBtn("CSV", "Export mission CSV", () => this.exportMission(m.mission_id, "csv")));

      tr.appendChild(idTd);
      tr.appendChild(dtTd);
      tr.appendChild(durTd);
      tr.appendChild(profTd);
      tr.appendChild(stTd);
      tr.appendChild(survTd);
      tr.appendChild(actTd);

      tr.addEventListener("click", () => this.loadMissionDetails(m.mission_id));
      this.tbody.appendChild(tr);
    });
  }

  async loadMissionDetails(missionId) {
    if (!missionId) return;
    this.selectedMissionId = String(missionId);
    try {
      const resp = await fetch(`/api/missions/${encodeURIComponent(this.selectedMissionId)}`, {
        headers: this._authHeaders(),
      });
      if (!resp.ok) {
        this._setBanner("error", `Could not load mission ${missionId} (HTTP ${resp.status})`);
        return;
      }
      const detail = await resp.json();
      this.renderMissionDetail(detail);
    } catch (err) {
      this._setBanner("error", `Error loading details: ${String(err && err.message ? err.message : err)}`);
    }
  }

  renderMissionDetail(detail) {
    if (!this.detailPanel || !detail || !detail.mission) return;
    const m = detail.mission;
    const s = detail.summary || {};
    this.detailPanel.classList.remove("hidden");
    this.selectedMissionId = m.mission_id;

    if (this.detailTitle) {
      this.detailTitle.textContent = `${m.mission_id} — ${m.operating_profile} (${m.status})`;
    }

    if (this.detailSummaryGrid) {
      this.detailSummaryGrid.textContent = "";
      const items = [
        ["Name", m.mission_name || "UNAVAILABLE"],
        ["Start", this._fmtTimestamp(m.start_timestamp)],
        ["End", this._fmtTimestamp(m.end_timestamp)],
        ["Duration", this._fmtDuration(m.duration_sec)],
        ["Telemetry Samples", s.telemetry_samples !== undefined && s.telemetry_samples !== null ? String(s.telemetry_samples) : "UNAVAILABLE"],
        ["Max Alt", s.max_altitude_m !== undefined && s.max_altitude_m !== null ? `${s.max_altitude_m} m` : "UNAVAILABLE"],
        ["Distance", s.distance_traveled_m !== undefined && s.distance_traveled_m !== null ? `${s.distance_traveled_m} m` : "UNAVAILABLE"],
        ["Min Battery", s.min_battery_pct !== undefined && s.min_battery_pct !== null ? `${s.min_battery_pct}%` : "UNAVAILABLE"],
        ["Map Snapshot", detail.occupancy_map_available ? "SAVED" : "UNAVAILABLE"],
      ];
      items.forEach(([k, v]) => {
        const box = document.createElement("div");
        box.className = "history-kv-item";
        const lbl = document.createElement("span");
        lbl.className = "history-kv-label";
        lbl.textContent = `${k}: `;
        const val = document.createElement("b");
        val.textContent = String(v);
        box.appendChild(lbl);
        box.appendChild(val);
        this.detailSummaryGrid.appendChild(box);
      });
    }

    if (this.detailSurvivors) {
      this.detailSurvivors.textContent = "";
      const survs = Array.isArray(detail.survivors) ? detail.survivors : [];
      const unconf = Array.isArray(detail.unconfirmed_observations) ? detail.unconfirmed_observations : [];
      const allObs = survs.concat(unconf);
      if (allObs.length === 0) {
        const empty = document.createElement("div");
        empty.className = "history-empty-note";
        empty.textContent = "No survivor detections stored for this mission.";
        this.detailSurvivors.appendChild(empty);
      } else {
        allObs.forEach((sv) => {
          const row = document.createElement("div");
          row.className = "history-subrow";
          const conf = sv.confidence !== null && sv.confidence !== undefined ? `${Math.round(Number(sv.confidence) * 100)}%` : "N/A";
          const pos = sv.x_m !== null && sv.x_m !== undefined && sv.y_m !== null && sv.y_m !== undefined ? `(${sv.x_m}, ${sv.y_m})` : "(UNAVAILABLE)";
          const tag = sv.confirmed_human === false || sv.status === "UNCONFIRMED" ? "[UNCONFIRMED]" : "[CONFIRMED]";
          const uncert = sv.uncertainty_m !== null && sv.uncertainty_m !== undefined ? `±${sv.uncertainty_m}m` : "N/A";
          row.textContent = `${sv.survivor_id} ${tag} | Grid ${sv.grid_cell} ${pos} [${sv.coord_frame || "map"} ${uncert}] | ${sv.source} | ${conf} | ${sv.status}`;
          this.detailSurvivors.appendChild(row);
        });
      }
    }

    if (this.detailEvents) {
      this.detailEvents.textContent = "";
      const evts = Array.isArray(detail.events) ? detail.events : [];
      if (evts.length === 0) {
        const empty = document.createElement("div");
        empty.className = "history-empty-note";
        empty.textContent = "No events stored for this mission.";
        this.detailEvents.appendChild(empty);
      } else {
        evts.slice(-40).forEach((ev) => {
          const row = document.createElement("div");
          row.className = "history-subrow";
          row.textContent = `[${ev.datetime_str || "--"}] [${ev.level}] [${ev.category}] ${ev.message}`;
          this.detailEvents.appendChild(row);
        });
      }
    }
  }

  exportMission(missionId, fmt) {
    if (!missionId) return;
    const url = this._withTokenUrl(`/api/missions/${encodeURIComponent(missionId)}/export?format=${encodeURIComponent(fmt)}`);
    const a = document.createElement("a");
    a.href = url;
    a.download = `${missionId}.${fmt === "csv" ? "csv" : "json"}`;
    document.body.appendChild(a);
    a.click();
    a.remove();
  }

  openPrintableReport(missionId) {
    if (!missionId) return;
    const url = this._withTokenUrl(`/api/missions/${encodeURIComponent(missionId)}/export?format=summary`);
    window.open(url, "_blank", "noopener,noreferrer");
  }
}

window.GCSHistoryManager = GCSHistoryManager;
