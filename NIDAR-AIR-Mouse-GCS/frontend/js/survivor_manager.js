/**
 * Autonomous Survivor Localisation & Rescue Registry Controller for NIDAR M2 GCS.
 * Manages detailed survivor cards with explicit states (CONFIRMED, TRACKING, DETECTED, LOST, RESCUED),
 * confidence scores, 3D positions, detection modality (RGB + Thermal), track state, and distance.
 */
class GCSSurvivorManager {
  constructor(mapRenderer) {
    this.mapRenderer = mapRenderer;
    this.container = document.getElementById("survivor-cards-container");
    this.summaryBadge = document.getElementById("survivor-summary-count");
    this.toast = document.getElementById("survivor-toast");
    this.toastDetails = document.getElementById("toast-details");
    this.toastDismiss = document.getElementById("btn-toast-dismiss");
    this.toastTimer = null;

    this.survivors = new Map();
    this.droneX = 0.0;
    this.droneY = 0.0;

    if (this.toastDismiss) {
      this.toastDismiss.addEventListener("click", () => this.hideToast());
    }

    this.maxTargets = 6;
    this._renderEmptyState();
  }

  setDronePose(x, y) {
    this.droneX = x;
    this.droneY = y;
    this._updateAllDistances();
  }

  reset() {
    this.survivors.clear();
    this.maxTargets = 6;
    this._renderEmptyState();
  }

  _renderEmptyState() {
    if (!this.container) return;
    this.container.textContent = "";
    const empty = document.createElement("div");
    empty.className = "survivor-empty-placeholder";
    empty.textContent = "No survivors confirmed yet. Searching arena corridors...";
    this.container.appendChild(empty);
    if (this.summaryBadge) {
      this.summaryBadge.textContent = `SURVIVORS: 0 / ${this.maxTargets || 6}`;
    }
  }

  addOrUpdateSurvivor(surv) {
    if (!surv || !surv.id) return;
    const sidKey = String(surv.id);
    const isNew = !this.survivors.has(sidKey);
    const existing = this.survivors.get(sidKey) || {};

    const nowStr = new Date().toTimeString().split(" ")[0];
    const rawX = surv.local_x !== undefined ? surv.local_x : (surv.x !== undefined ? surv.x : existing.local_x);
    const rawY = surv.local_y !== undefined ? surv.local_y : (surv.y !== undefined ? surv.y : existing.local_y);
    const hasCoords = rawX !== null && rawX !== undefined && rawY !== null && rawY !== undefined
      && Number.isFinite(Number(rawX)) && Number.isFinite(Number(rawY));
    const x = hasCoords ? Number(rawX) : null;
    const y = hasCoords ? Number(rawY) : null;
    const zVal = surv.z !== undefined && surv.z !== null && Number.isFinite(Number(surv.z)) ? Number(surv.z) : 0.0;
    const dist = hasCoords ? Math.hypot(x - this.droneX, y - this.droneY).toFixed(1) : "UNAVAILABLE";

    const rawId = sidKey.replace(/[^A-Za-z0-9_-]/g, "_");
    const allowedStatuses = new Set(["DETECTED", "VERIFYING", "CONFIRMED", "TRACKING", "LOST", "REACQUIRED", "UNCONFIRMED"]);
    const rawStatus = String(surv.status || existing.status || "CONFIRMED").toUpperCase().trim();
    const safeStatus = allowedStatuses.has(rawStatus) ? rawStatus : "DETECTED";
    const isConfirmed = safeStatus === "CONFIRMED" || safeStatus === "TRACKING" || safeStatus === "LOST" || safeStatus === "REACQUIRED";
    const isUnconfirmedHeat = (safeStatus === "UNCONFIRMED") || (surv.confirmed_human === false);
    const confirmedHuman = surv.confirmed_human !== undefined ? Boolean(surv.confirmed_human) : (safeStatus !== "UNCONFIRMED");

    const merged = {
      id: sidKey,
      domId: `card-${rawId}`,
      hasCoords,
      local_x: x,
      local_y: y,
      z: zVal,
      grid_cell: String(surv.grid_cell || existing.grid_cell || "UNKNOWN"),
      confidence: Number.isFinite(Number(surv.confidence)) ? Number(surv.confidence) : (existing.confidence || 0.9),
      source: String(surv.source || surv.detection_source || existing.source || "RGB + THERMAL"),
      status: safeStatus,
      confirmed_human: confirmedHuman && isConfirmed,
      is_unconfirmed: isUnconfirmedHeat,
      track: String(surv.track || existing.track || (safeStatus === "LOST" ? "LOST" : "ACTIVE")),
      first_seen: String(surv.first_seen_str || existing.first_seen || nowStr),
      last_seen: String(surv.last_seen_str || nowStr),
      distance: dist,
      coord_frame: String(surv.coord_frame || existing.coord_frame || "map"),
      uncertainty_m: Number.isFinite(Number(surv.uncertainty_m)) ? Number(surv.uncertainty_m) : existing.uncertainty_m,
      freshness: String(surv.data_freshness || existing.freshness || "FRESH"),
      operating_profile: String(surv.operating_profile || existing.operating_profile || "SIMULATION"),
      source_channel: String(surv.source_channel || existing.source_channel || "ROS2"),
    };

    this.survivors.set(merged.id, merged);

    if (!this.container) return;

    // Remove empty placeholder
    const placeholder = this.container.querySelector(".survivor-empty-placeholder");
    if (placeholder) {
      placeholder.remove();
    }

    // Find or create Card dynamically (prevent duplicates)
    let card = document.getElementById(merged.domId);
    if (!card) {
      card = document.createElement("div");
      card.id = merged.domId;
      this.container.appendChild(card);
    }
    card.className = merged.is_unconfirmed ? "survivor-card survivor-card-unconfirmed" : "survivor-card";

    const confPct = Math.max(0, Math.min(100, Math.round(merged.confidence * 100)));
    card.textContent = "";

    const makeLabelVal = (label, valText, cls = "") => {
      const span = document.createElement("span");
      if (cls) span.className = cls;
      span.appendChild(document.createTextNode(label));
      const b = document.createElement("b");
      b.textContent = valText;
      span.appendChild(b);
      return span;
    };

    // Top row
    const top = document.createElement("div");
    top.className = "surv-card-top";
    const idBox = document.createElement("div");
    idBox.className = "surv-id-box";
    const idSpan = document.createElement("span");
    idSpan.className = "surv-id";
    idSpan.textContent = merged.id;
    const statusSpan = document.createElement("span");
    statusSpan.className = `surv-status-badge surv-status-${merged.status}`;
    statusSpan.textContent = merged.status;
    const profSpan = document.createElement("span");
    profSpan.className = merged.operating_profile === "HARDWARE" ? "history-badge-hw" : "history-badge-sim";
    profSpan.textContent = merged.operating_profile;
    idBox.appendChild(idSpan);
    idBox.appendChild(statusSpan);
    idBox.appendChild(profSpan);

    const confBox = document.createElement("div");
    confBox.className = "surv-conf-box";
    const confBg = document.createElement("div");
    confBg.className = "surv-conf-bar-bg";
    const confFill = document.createElement("div");
    confFill.className = "surv-conf-bar-fill";
    confFill.style.width = `${confPct}%`;
    confBg.appendChild(confFill);
    const confText = document.createElement("span");
    confText.textContent = `${confPct}%`;
    confBox.appendChild(confBg);
    confBox.appendChild(confText);
    top.appendChild(idBox);
    top.appendChild(confBox);

    // Mid row
    const mid = document.createElement("div");
    mid.className = "surv-card-mid";
    const posStr = merged.hasCoords
      ? `(${merged.local_x.toFixed(2)}, ${merged.local_y.toFixed(2)}) [${merged.coord_frame}]`
      : `UNAVAILABLE [${merged.coord_frame}]`;
    const uncStr = merged.uncertainty_m !== undefined && merged.uncertainty_m !== null ? `±${Number(merged.uncertainty_m).toFixed(2)}m` : "N/A";
    mid.appendChild(makeLabelVal("Pos: ", posStr));
    mid.appendChild(makeLabelVal("Grid: ", merged.grid_cell));
    mid.appendChild(makeLabelVal("Uncert: ", uncStr));
    mid.appendChild(makeLabelVal("Dist: ", merged.hasCoords ? `${merged.distance}m` : "N/A", "surv-dist-val"));

    // Bottom row
    const bottom = document.createElement("div");
    bottom.className = "surv-card-bottom";
    bottom.appendChild(makeLabelVal("Source: ", `${merged.source} (${merged.source_channel})`));
    bottom.appendChild(makeLabelVal("Fresh: ", merged.freshness));
    bottom.appendChild(makeLabelVal("Seen: ", `${merged.first_seen} → ${merged.last_seen}`));

    card.appendChild(top);
    card.appendChild(mid);
    card.appendChild(bottom);

    card.onclick = () => {
      if (merged.hasCoords && this.mapRenderer && typeof this.mapRenderer.focusOnSurvivor === "function") {
        this.mapRenderer.focusOnSurvivor(merged.local_x, merged.local_y);
      }
    };

    // Update Summary count (strictly count unique confirmed human survivors)
    let confirmedCount = 0;
    let unconfirmedCount = 0;
    this.survivors.forEach((s) => {
      if (s.confirmed_human) confirmedCount++;
      else if (s.is_unconfirmed) unconfirmedCount++;
    });

    if (this.summaryBadge) {
      const limit = this.maxTargets || 6;
      const limitNote = confirmedCount > limit ? ` (> ${limit} MAX!)` : "";
      this.summaryBadge.textContent = unconfirmedCount > 0
        ? `SURVIVORS: ${confirmedCount} / ${limit}${limitNote} | HEAT CAND: ${unconfirmedCount}`
        : `SURVIVORS: ${confirmedCount} / ${limit}${limitNote}`;
    }

    if (isNew && merged.confirmed_human) {
      this.showToast(merged);
    }
  }

  _updateAllDistances() {
    this.survivors.forEach((surv) => {
      if (!surv.hasCoords) return;
      const dist = Math.hypot(surv.local_x - this.droneX, surv.local_y - this.droneY).toFixed(1);
      surv.distance = dist;
      const card = document.getElementById(surv.domId || `card-${surv.id}`);
      if (card) {
        const distEl = card.querySelector(".surv-dist-val b");
        if (distEl) distEl.textContent = `${dist}m`;
      }
    });
  }

  showToast(surv) {
    if (!this.toast || !this.toastDetails) return;
    const confPct = Math.round(surv.confidence * 100);
    const posTxt = surv.hasCoords ? `(${surv.local_x.toFixed(1)}m, ${surv.local_y.toFixed(1)}m)` : "(UNAVAILABLE)";

    this.toastDetails.textContent = `${surv.id} [${surv.status}] at Grid ${surv.grid_cell} ${posTxt} | Conf: ${confPct}% | ${surv.source}`;
    this.toast.classList.remove("hidden");

    if (this.toastTimer) clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => {
      this.hideToast();
    }, 5000);
  }

  hideToast() {
    if (this.toast) {
      this.toast.classList.add("hidden");
    }
  }
}

window.GCSSurvivorManager = GCSSurvivorManager;
