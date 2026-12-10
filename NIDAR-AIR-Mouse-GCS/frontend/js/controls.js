/**
 * TEAM HANTRAMANAV GCS Controls & View Coordinator.
 * Supports:
 * - Switching between DATA, PLAN, CALIBRATE (SETUP), CONFIG, SIMULATION, HELP with full browser URL routing
 * - Full Mission Planner Flight Plan Waypoint Planner with Edit Mode and White Mission Path
 * - Contextual ADD BELOW / ADD ABOVE waypoint insertion
 * - Custom Waypoint Naming (HOME, ENTRY, ROOM 1, SURVIVOR 1, etc.)
 * - Auto Grid Survey integration with dynamic canvas projection
 * - Home navigation and centering with safety checks
 * - Sensor & ESC Calibration with safety interlock
 * - MAVLink Telemetry Connection Toggle & Flight Actions
 */
class GCSControls {
  constructor(wsClient, mapRenderer, survivorManager = null) {
    this.ws = wsClient;
    this.map = mapRenderer;
    this.survivorManager = survivorManager;
    this.isConnected = false;
    this.operatingProfile = "SIMULATION";
    this.hardwareAvailable = false;

    // Connect Button & Ribbon
    this.btnConnect = document.getElementById("btn-toggle-connect");
    this.connectLabel = document.getElementById("mp-connect-label");
    this.plugIcon = document.getElementById("mp-plug-icon");
    this.portSelect = document.getElementById("mp-port-select");

    // Flight Action Buttons
    this.btnArm = document.getElementById("btn-arm");
    this.btnDisarm = document.getElementById("btn-disarm");
    this.btnTakeoff = document.getElementById("btn-takeoff");
    this.btnLand = document.getElementById("btn-land");
    this.btnAuto = document.getElementById("btn-auto");
    this.btnGuided = document.getElementById("btn-guided");
    this.btnRtl = document.getElementById("btn-rtl");
    this.btnPause = document.getElementById("btn-pause");
    this.btnResume = document.getElementById("btn-resume");
    this.btnStart = document.getElementById("btn-start-mission");
    this.btnAbort = document.getElementById("btn-abort-mission");
    this.btnSimSurvivor = document.getElementById("btn-sim-survivor");

    // Modal
    this.modalAbort = document.getElementById("abort-modal");
    this.btnModalCancel = document.getElementById("btn-modal-cancel");
    this.btnModalConfirm = document.getElementById("btn-modal-confirm-abort");

    // Video PiP & Tuning
    this.btnTogglePip = document.getElementById("btn-toggle-pip");
    this.pipWindow = document.getElementById("mp-floating-pip");
    this.btnPipClose = document.getElementById("btn-pip-close");
    this.btnPipToggleCam = document.getElementById("btn-pip-toggle-cam");
    this.chkTuning = document.getElementById("chk-tuning");
    this.tuningDrawer = document.getElementById("mp-tuning-drawer");
    this.btnCloseTuning = document.getElementById("btn-close-tuning");

    // Home Location & Indoor Metric Origin State (authoritative frame="map" meters)
    this.homeX = 0.0;
    this.homeY = 0.0;
    this.homeLat = 0.0;
    this.homeLon = 0.0;
    this.homeAsl = 0.00;

    // Indoor Arena & Grid Configuration (Rulebook v2.2 defaults: max 15m x 15m @ 1.0m, A1-O15)
    this.arenaWidthM = 15.0;
    this.arenaHeightM = 15.0;
    this.cellSizeM = 1.0;
    this.maxWaypoints = 200;
    this.coordFrame = "map";
    this.operationMode = "TRAINING_EVAL";
    this.competitionLocked = false;
    this.telemetrySource = "INTERNAL_SIMULATION";

    // PLAN Occupancy Map & Telemetry State
    this.planMapData = {
      occupiedCells: [],
      freeCells: [],
      cellSizeM: 1.0,
      mapSourceLabel: "NO LIVE OCCUPANCY MAP",
      dataOrigin: "UNVERIFIED",
      isSimulated: false,
    };
    this.planMapSource = "IndoorSLAMGrid";
    this.planDronePose = null;
    this.planSurvivors = new Map();

    // Waypoints for PLAN view (indoor metric map frame within 15m x 15m / 8ft clearance)
    this.waypoints = [
      { id: 1, name: "HOME / ENTRY A1", command: "TAKEOFF", p1: 0, p2: 0, p3: 0, p4: 0, x: 0.5, y: 0.5, lat: 0.5, lon: 0.5, alt: 1.25, frame: "map" },
      { id: 2, name: "ROOM S1 (C4)", command: "WAYPOINT", p1: 0, p2: 2, p3: 0, p4: 0, x: 2.5, y: 3.5, lat: 3.5, lon: 2.5, alt: 1.25, frame: "map" },
      { id: 3, name: "ROOM S2 (H2)", command: "WAYPOINT", p1: 0, p2: 2, p3: 0, p4: 0, x: 7.5, y: 1.5, lat: 1.5, lon: 7.5, alt: 1.25, frame: "map" },
      { id: 4, name: "ROOM S3 (L3)", command: "WAYPOINT", p1: 0, p2: 2, p3: 0, p4: 0, x: 11.5, y: 2.5, lat: 2.5, lon: 11.5, alt: 1.25, frame: "map" },
      { id: 5, name: "EXIT A1", command: "RETURN_TO_LAUNCH", p1: 0, p2: 0, p3: 0, p4: 0, x: 0.5, y: 0.5, lat: 0.5, lon: 0.5, alt: 1.25, frame: "map" }
    ];

    // Plan Interaction & Edit Mode State
    this.selectedWaypointIndex = 0;
    this.insertMode = "below"; // "below" or "above"
    this.surveyGrid = null; // Stores Auto Grid overlay configuration
    this.draggedWaypointIndex = null;
    this.planZoom = 1.0;
    this.planPanXM = 0.0;
    this.planPanYM = 0.0;
    this.planPanLat = 0;
    this.planPanLon = 0;
    this.showPlanGrid = true;
    this.polygonToolActive = false;
    this.polygonVertices = [];
    this.isPanningCanvas = false;
    this._panLastPx = null;
    this.hasUnsavedDraft = false;
    this.missionPlanId = "PLAN_DRAFT_001";
    this.missionPlanName = "NIDAR_INDOOR_DRAFT";
    this.planValidation = {
      status: "UNVERIFIED",
      valid: true,
      errors: [],
      warnings: ["Draft has not yet been verified against live occupancy map."],
      invalidIndices: [],
      unverifiedIndices: [],
    };
    this._configSubmitInFlight = false;

    // View Mapping & Navigation
    this.views = {
      data: document.getElementById("view-data"),
      plan: document.getElementById("view-plan"),
      calibrate: document.getElementById("view-calibrate") || document.getElementById("view-setup"),
      setup: document.getElementById("view-calibrate") || document.getElementById("view-setup"),
      config: document.getElementById("view-config"),
      simulation: document.getElementById("view-simulation"),
      help: document.getElementById("view-help")
    };

    this._bindRibbonViews();
    this._bindDataTabs();
    this._bindFlightEvents();
    this._bindPiPAndTuning();
    this._bindPlanView();
    this._bindSetupView();
    this._bindConfigView();
    this._bindSimulationView();
    this._bindEscCalibration();
    this._bindRouting();

    // Listen for WebSocket messages related to ESC calibration
    if (this.ws) {
      this.ws.on("esc_calibration_status", (data) => this._handleEscStatus(data));
      this.ws.on("command_blocked", (data) => {
        if (data && data.reason) {
          alert(`⛔ [HARDWARE LOCKED] ${data.reason}`);
        }
      });
    }
  }

  /* ========================================================================
     1. ROUTING & TOP NAVIGATION
     ======================================================================== */
  _bindRouting() {
    window.addEventListener("popstate", () => this._handleUrlRoute(false));
    window.addEventListener("hashchange", () => this._handleUrlRoute(false));
    // Initial route dispatch on page load
    setTimeout(() => this._handleUrlRoute(false), 20);
  }

  _handleUrlRoute(pushState = false) {
    let rawPath = window.location.pathname.replace(/^\/+|\/+$/g, "").toLowerCase();
    let rawHash = window.location.hash.replace(/^#\/?/, "").toLowerCase();

    // Map URL / hash to valid view key
    let targetView = rawHash || rawPath || "data";
    if (targetView === "index.html" || targetView === "" || targetView === "index") {
      targetView = "data";
    }
    if (targetView === "setup") {
      targetView = "calibrate";
    }

    const validViews = ["data", "plan", "calibrate", "config", "simulation", "help"];
    if (validViews.includes(targetView)) {
      this.navigateToView(targetView, pushState);
    } else {
      this.navigateToView("data", pushState);
    }
  }

  navigateToView(viewKey, updateHistory = true) {
    let key = (viewKey || "data").toLowerCase().trim();
    if (key === "setup") key = "calibrate";

    const targetEl = this.views[key];
    if (!targetEl) return;

    // 1. Update Ribbon Buttons
    const tools = document.querySelectorAll(".mp-tool-btn");
    tools.forEach(b => {
      const v = (b.getAttribute("data-view") || "").toLowerCase();
      const isActive = (v === key) || (key === "calibrate" && v === "setup") || (key === "setup" && v === "calibrate");
      if (isActive) {
        b.classList.add("active");
      } else {
        b.classList.remove("active");
      }
    });

    // 2. Hide all views, activate target view
    Object.values(this.views).forEach(v => {
      if (v) v.classList.remove("active");
    });
    targetEl.classList.add("active");

    // 3. Update Browser URL / History if requested
    if (updateHistory) {
      try {
        const newUrl = (key === "data") ? "/" : `/${key}`;
        if (window.location.pathname !== newUrl && window.location.pathname !== `/${key}`) {
          window.history.pushState({ view: key }, "", newUrl);
        }
      } catch (e) {
        // Fallback to hash routing if pushState is restricted
        window.location.hash = `#${key}`;
      }
    }

    // 4. View-specific activation hooks
    if (key === "plan") {
      setTimeout(() => {
        this._validatePlanLocal();
        this._renderPlanMap();
        this._renderPlanTable();
        this._syncEditPanel();
        this._fetchPlanSnapshot();
      }, 30);
    } else if (key === "data") {
      if (this.map) {
        setTimeout(() => this.map._resizeCanvas(), 50);
      }
    } else if (key === "calibrate" || key === "setup") {
      if (window._mpFeatures && typeof window._mpFeatures.loadCalibrationStatus === "function") {
        window._mpFeatures.loadCalibrationStatus();
      }
    } else if (key === "config") {
      if (window._mpFeatures && typeof window._mpFeatures.loadAuthoritativeConfig === "function") {
        window._mpFeatures.loadAuthoritativeConfig(false);
      }
    } else if (key === "simulation") {
      this._syncSimulationView();
    }
  }

  _bindRibbonViews() {
    const tools = document.querySelectorAll(".mp-tool-btn");
    tools.forEach(btn => {
      btn.addEventListener("click", () => {
        const viewKey = btn.getAttribute("data-view");
        this.navigateToView(viewKey, true);
      });
    });
  }

  _bindDataTabs() {
    const tabBtns = document.querySelectorAll(".mp-tab-btn");
    const tabPanes = document.querySelectorAll(".mp-tab-pane");

    tabBtns.forEach(btn => {
      btn.addEventListener("click", () => {
        const targetId = btn.getAttribute("data-tab");
        tabBtns.forEach(b => b.classList.remove("active"));
        tabPanes.forEach(p => p.classList.remove("active"));

        btn.classList.add("active");
        const pane = document.getElementById(targetId);
        if (pane) pane.classList.add("active");
      });
    });
  }

  _bindFlightEvents() {
    // 1. Connection Toggle Button (Plug Icon)
    if (this.btnConnect) {
      this.btnConnect.addEventListener("click", () => {
        if (!this.isConnected) {
          this.ws.send("connect");
        } else {
          this.ws.send("disconnect");
        }
      });
    }

    // 2. Flight Actions
    if (this.btnArm) {
      this.btnArm.addEventListener("click", () => {
        this.ws.send("arm", { action: "ARM" });
      });
    }
    if (this.btnDisarm) {
      this.btnDisarm.addEventListener("click", () => {
        if (confirm("Disarm motors? Ensure drone is safely on ground!")) {
          this.ws.send("disarm", { action: "DISARM" });
        }
      });
    }
    if (this.btnTakeoff) {
      this.btnTakeoff.addEventListener("click", () => {
        this.ws.send("takeoff", { altitude: 1.25 });
      });
    }
    if (this.btnLand) {
      this.btnLand.addEventListener("click", () => {
        this.ws.send("land", { action: "LAND" });
      });
    }
    if (this.btnAuto) {
      this.btnAuto.addEventListener("click", () => {
        this.ws.send("set_mode", { mode: "AUTO" });
      });
    }
    if (this.btnGuided) {
      this.btnGuided.addEventListener("click", () => {
        this.ws.send("set_mode", { mode: "GUIDED_NOGPS" });
      });
    }
    if (this.btnRtl) {
      this.btnRtl.addEventListener("click", () => {
        this.ws.send("rtl", { action: "RTL" });
      });
    }
    if (this.btnPause) {
      this.btnPause.addEventListener("click", () => {
        this.ws.send("pause_autonomy", { action: "PAUSE" });
      });
    }
    if (this.btnResume) {
      this.btnResume.addEventListener("click", () => {
        this.ws.send("resume_autonomy", { action: "RESUME" });
      });
    }

    // 3. Start Mission
    if (this.btnStart) {
      this.btnStart.addEventListener("click", () => {
        this.ws.send("start_mission");
      });
    }

    // 4. Emergency Abort Modal
    if (this.btnAbort && this.modalAbort) {
      this.btnAbort.addEventListener("click", () => {
        this.modalAbort.classList.remove("hidden");
      });
    }
    if (this.btnModalCancel && this.modalAbort) {
      this.btnModalCancel.addEventListener("click", () => {
        this.modalAbort.classList.add("hidden");
      });
    }
    if (this.btnModalConfirm && this.modalAbort) {
      this.btnModalConfirm.addEventListener("click", () => {
        this.modalAbort.classList.add("hidden");
        this.ws.send("abort_mission");
      });
    }

    // 5. Inject Simulated Survivor
    if (this.btnSimSurvivor) {
      this.btnSimSurvivor.addEventListener("click", () => {
        const randX = 2.0 + Math.random() * 16.0;
        const randY = 2.0 + Math.random() * 16.0;
        this.ws.send("simulate_survivor", { x: randX, y: randY, conf: 0.95 });
      });
    }
  }

  _bindPiPAndTuning() {
    if (this.btnTogglePip && this.pipWindow) {
      this.btnTogglePip.addEventListener("click", () => {
        this.pipWindow.classList.toggle("hidden");
      });
    }
    if (this.btnPipClose && this.pipWindow) {
      this.btnPipClose.addEventListener("click", () => {
        this.pipWindow.classList.add("hidden");
      });
    }

    if (this.chkTuning && this.tuningDrawer) {
      this.chkTuning.addEventListener("change", (e) => {
        if (e.target.checked) {
          this.tuningDrawer.classList.remove("hidden");
        } else {
          this.tuningDrawer.classList.add("hidden");
        }
      });
    }
    if (this.btnCloseTuning && this.tuningDrawer && this.chkTuning) {
      this.btnCloseTuning.addEventListener("click", () => {
        this.tuningDrawer.classList.add("hidden");
        this.chkTuning.checked = false;
      });
    }
  }

  /* ========================================================================
     2. PLAN VIEW & EDIT MODE
     ======================================================================== */
  _bindPlanView() {
    const addBtn = document.getElementById("btn-plan-add-below");
    const btnModeBelow = document.getElementById("btn-insert-mode-below");
    const btnModeAbove = document.getElementById("btn-insert-mode-above");

    const writeBtn = document.getElementById("btn-plan-write");
    const readBtn = document.getElementById("btn-plan-read");
    const saveBtn = document.getElementById("btn-plan-save");
    const loadBtn = document.getElementById("btn-plan-load");
    const writeFastBtn = document.getElementById("btn-plan-write-fast");
    const homeBtn = document.getElementById("btn-plan-home");

    // 2A. Contextual Insertion Toggle (Above / Below)
    if (btnModeBelow) {
      btnModeBelow.addEventListener("click", () => {
        this.setInsertMode("below");
      });
    }
    if (btnModeAbove) {
      btnModeAbove.addEventListener("click", () => {
        this.setInsertMode("above");
      });
    }

    // 2B. Add Waypoint Button (Contextual ADD BELOW / ADD ABOVE)
    if (addBtn) {
      addBtn.addEventListener("click", () => {
        this.addWaypoint(this.insertMode);
      });
    }

    // 2C. Edit Mode Inspector Inputs (Metric X/Y + Optional Ref Lat/Lon)
    const editName = document.getElementById("edit-wp-name");
    const editCmd = document.getElementById("edit-wp-command");
    const editX = document.getElementById("edit-wp-x");
    const editY = document.getElementById("edit-wp-y");
    const editLat = document.getElementById("edit-wp-lat");
    const editLon = document.getElementById("edit-wp-lon");
    const editAlt = document.getElementById("edit-wp-alt");
    const editFrame = document.getElementById("edit-wp-frame");

    const onInspectorChange = (sourceEl) => {
      const wp = this.waypoints[this.selectedWaypointIndex];
      if (!wp) return;
      if (editName) wp.name = editName.value.trim() || `WAYPOINT ${wp.id}`;
      if (editCmd) wp.command = editCmd.value;

      if (sourceEl === editX && editX) {
        const vx = parseFloat(editX.value);
        if (Number.isFinite(vx)) {
          wp.x = Number(vx.toFixed(2));
          wp.lon = wp.x;
        }
      } else if (sourceEl === editY && editY) {
        const vy = parseFloat(editY.value);
        if (Number.isFinite(vy)) {
          wp.y = Number(vy.toFixed(2));
          wp.lat = wp.y;
        }
      } else {
        if (editLat) {
          const vlat = parseFloat(editLat.value);
          if (Number.isFinite(vlat)) wp.lat = vlat;
        }
        if (editLon) {
          const vlon = parseFloat(editLon.value);
          if (Number.isFinite(vlon)) wp.lon = vlon;
        }
      }
      if (editAlt) {
        const valt = parseFloat(editAlt.value);
        if (Number.isFinite(valt)) wp.alt = valt;
      }
      if (editFrame) wp.frame = editFrame.value;

      this._markPlanDraftDirty(true);
      this._validatePlanLocal();
      this._renderPlanTable();
      this._renderPlanMap();
    };

    [editName, editCmd, editX, editY, editLat, editLon, editAlt, editFrame].forEach(el => {
      if (el) {
        el.addEventListener("input", () => onInspectorChange(el));
        el.addEventListener("change", () => onInspectorChange(el));
      }
    });

    // Inspector Action Buttons
    const btnEditAbove = document.getElementById("btn-edit-add-above");
    const btnEditBelow = document.getElementById("btn-edit-add-below");
    const btnEditDelete = document.getElementById("btn-edit-delete-wp");

    if (btnEditAbove) btnEditAbove.addEventListener("click", () => this.addWaypoint("above"));
    if (btnEditBelow) btnEditBelow.addEventListener("click", () => this.addWaypoint("below"));
    if (btnEditDelete) {
      btnEditDelete.addEventListener("click", () => {
        if (this.selectedWaypointIndex !== null) {
          this.deleteWaypoint(this.selectedWaypointIndex);
        }
      });
    }

    // 2D. FCU Communication & Plan File Actions
    if (writeBtn) {
      writeBtn.addEventListener("click", () => {
        const check = this._validatePlanLocal();
        if (!check.valid) {
          alert(`⛔ Draft Mission Invalid (${check.errors[0] || "Fix highlighted waypoints"}).\nDraft upload aborted.`);
          return;
        }
        if (this.isHardwareLocked() || this.operatingProfile === "HARDWARE") {
          alert("⛔ [HARDWARE LOCKED] Physical Pixhawk 6C / SiK RF mission upload is disabled while hardware is unavailable.");
          return;
        }
        this.ws.send("write_waypoints", { waypoints: this.waypoints, frame: this.coordFrame });
        alert(`✅ [SIMULATION DRAFT] Sent ${this.waypoints.length} draft waypoints to virtual simulation queue (not an autonomous navigation override).`);
      });
    }

    if (readBtn) {
      readBtn.addEventListener("click", () => {
        this.ws.send("read_waypoints");
      });
    }

    if (saveBtn) {
      saveBtn.addEventListener("click", () => {
        const check = this._validatePlanLocal();
        const payload = this.buildMissionPlanExportObject(check);
        const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(payload, null, 2));
        const a = document.createElement("a");
        a.href = dataStr;
        a.download = `${this.missionPlanName || "TEAM_HANTRAMANAV_MISSION"}.waypoints`;
        a.click();
        this._markPlanDraftDirty(false);
      });
    }

    if (loadBtn) {
      loadBtn.addEventListener("click", () => {
        const input = document.createElement("input");
        input.type = "file";
        input.accept = ".waypoints,.json";
        input.onchange = (e) => {
          const file = e.target.files[0];
          if (!file) return;
          if (file.size > 512 * 1024) {
            alert("⛔ File exceeds 512 KB mission plan limit.");
            return;
          }
          const reader = new FileReader();
          reader.onload = (event) => {
            try {
              const rawText = String(event.target.result || "");
              if (rawText.length > 512 * 1024) {
                alert("⛔ File content exceeds 512 KB mission plan limit.");
                return;
              }
              const loaded = JSON.parse(rawText);
              const result = this.importMissionPlanObject(loaded, { requireConfirmIfDirty: true });
              if (result.cancelled) return;
              if (!result.ok) {
                alert(`⛔ Rejected invalid mission file: ${result.error}`);
                return;
              }
              alert(`📁 Loaded ${this.waypoints.length} waypoints (${this.planValidation.status}).`);
            } catch (err) {
              alert("⛔ Error parsing mission file: " + err.message);
            }
          };
          reader.readAsText(file);
        };
        input.click();
      });
    }

    if (writeFastBtn) {
      writeFastBtn.addEventListener("click", () => {
        const check = this._validatePlanLocal();
        if (!check.valid) {
          alert(`⛔ Draft Mission Invalid (${check.errors[0] || "Fix highlighted waypoints"}).`);
          return;
        }
        if (this.isHardwareLocked() || this.operatingProfile === "HARDWARE") {
          alert("⛔ [HARDWARE LOCKED] Physical Pixhawk 6C write disabled while hardware is unavailable.");
          return;
        }
        this.ws.send("write_waypoints", { waypoints: this.waypoints, frame: this.coordFrame });
      });
    }

    // 2E. Top-left & Sidebar Indoor Plan Tools
    if (homeBtn) homeBtn.addEventListener("click", () => this.navigateToHomeLocation());

    const resetViewBtn = document.getElementById("btn-plan-reset-view");
    if (resetViewBtn) resetViewBtn.addEventListener("click", () => this.resetPlanView());

    const validateBtn = document.getElementById("btn-plan-validate");
    if (validateBtn) validateBtn.addEventListener("click", () => this.validatePlanRemote());

    const clearBtn = document.getElementById("btn-plan-clear");
    if (clearBtn) clearBtn.addEventListener("click", () => this.clearPlanWaypoints());

    const polygonBtn = document.getElementById("btn-plan-polygon");
    if (polygonBtn) {
      polygonBtn.addEventListener("click", () => {
        this.polygonToolActive = !this.polygonToolActive;
        polygonBtn.classList.toggle("active-tool", this.polygonToolActive);
        this._renderPlanMap();
      });
    }

    const searchBtn = document.getElementById("btn-plan-search");
    if (searchBtn) {
      searchBtn.addEventListener("click", () => this.promptJumpToLocation());
    }

    const showGridChk = document.getElementById("plan-show-grid");
    if (showGridChk) {
      showGridChk.addEventListener("change", (e) => {
        this.showPlanGrid = Boolean(e.target.checked);
        this._renderPlanMap();
      });
    }

    const mapSourceSelect = document.getElementById("plan-map-source");
    if (mapSourceSelect) {
      mapSourceSelect.addEventListener("change", (e) => {
        this.planMapSource = e.target.value;
        this._updateMapSourceStatus();
        this._renderPlanMap();
      });
    }

    const injectMapBtn = document.getElementById("btn-plan-inject");
    if (injectMapBtn) {
      injectMapBtn.addEventListener("click", () => this._fetchPlanSnapshot(true));
    }

    const viewKmlLink = document.getElementById("btn-plan-view-kml");
    if (viewKmlLink) {
      viewKmlLink.addEventListener("click", (e) => {
        e.preventDefault();
        const check = this._validatePlanLocal();
        const payload = this.buildMissionPlanExportObject(check);
        const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(payload, null, 2));
        const a = document.createElement("a");
        a.href = dataStr;
        a.download = `${this.missionPlanName || "NIDAR_DRAFT"}_summary.json`;
        a.click();
      });
    }

    // 2F. Interactive Indoor Plan Canvas Events
    const planCanvas = document.getElementById("plan-canvas");
    if (planCanvas) {
      planCanvas.addEventListener("contextmenu", (e) => e.preventDefault());

      planCanvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        const factor = e.deltaY < 0 ? 1.15 : 0.87;
        this.planZoom = Math.max(0.4, Math.min(6.0, Number((this.planZoom * factor).toFixed(2))));
        const zoomEl = document.getElementById("plan-zoom-val");
        if (zoomEl) zoomEl.textContent = `${this.planZoom.toFixed(1)}x`;
        this._renderPlanMap();
      }, { passive: false });

      planCanvas.addEventListener("mousedown", (e) => {
        const rect = planCanvas.getBoundingClientRect();
        const mouseX = e.clientX - rect.left;
        const mouseY = e.clientY - rect.top;

        // Right/Middle click or Shift+Left starts panning
        if (e.button === 1 || e.button === 2 || e.shiftKey) {
          this.isPanningCanvas = true;
          this._panLastPx = { x: mouseX, y: mouseY };
          return;
        }

        // Polygon tool appends draft search boundary vertex
        if (this.polygonToolActive) {
          const coord = this._pixelToCoord(mouseX, mouseY, planCanvas);
          this.polygonVertices.push({ x: Number(coord.x.toFixed(2)), y: Number(coord.y.toFixed(2)) });
          this._markPlanDraftDirty(true);
          this._renderPlanMap();
          return;
        }

        // Check existing waypoint hit for select + drag
        const hitIdx = this._findWaypointAtPixel(mouseX, mouseY, planCanvas);
        if (hitIdx !== -1) {
          this.selectWaypoint(hitIdx);
          this.draggedWaypointIndex = hitIdx;
          return;
        }

        // Check Home marker hit
        if (this._isHomeAtPixel(mouseX, mouseY, planCanvas)) {
          alert(`🏠 [INDOOR ARENA ORIGIN]\nX: ${this.homeX.toFixed(2)} m | Y: ${this.homeY.toFixed(2)} m\nFrame: ${this.coordFrame} | ASL: ${this.homeAsl.toFixed(2)} m`);
          return;
        }

        // Left-click empty arena space adds new metric waypoint
        const coord = this._pixelToCoord(mouseX, mouseY, planCanvas);
        const defAltRaw = parseFloat(document.getElementById("plan-default-alt")?.value || 2.5);
        const defAlt = Number.isFinite(defAltRaw) ? defAltRaw : 2.5;
        const newId = this.waypoints.length + 1;
        const wx = Number(coord.x.toFixed(2));
        const wy = Number(coord.y.toFixed(2));

        this.waypoints.push({
          id: newId,
          name: `WAYPOINT ${newId}`,
          command: "WAYPOINT",
          p1: 0, p2: 2, p3: 0, p4: 0,
          x: wx,
          y: wy,
          lat: wy,
          lon: wx,
          alt: defAlt,
          frame: this.coordFrame,
        });

        this._markPlanDraftDirty(true);
        this.selectWaypoint(this.waypoints.length - 1);
      });

      planCanvas.addEventListener("mousemove", (e) => {
        const rect = planCanvas.getBoundingClientRect();
        const mouseX = e.clientX - rect.left;
        const mouseY = e.clientY - rect.top;

        // Cursor metric readout
        const hover = this._pixelToCoord(mouseX, mouseY, planCanvas);
        const readout = document.getElementById("plan-coord-readout");
        if (readout && Number.isFinite(hover.x) && Number.isFinite(hover.y)) {
          const gridLbl = this._cellLabel(hover.x, hover.y);
          readout.textContent = `X: ${hover.x.toFixed(2)} m | Y: ${hover.y.toFixed(2)} m | Grid: ${gridLbl} | Frame: ${this.coordFrame}`;
        }

        if (this.isPanningCanvas && this._panLastPx) {
          const proj = this._getProjection(planCanvas.width, planCanvas.height);
          const dxPx = mouseX - this._panLastPx.x;
          const dyPx = mouseY - this._panLastPx.y;
          this.planPanXM -= dxPx / proj.pxPerM;
          this.planPanYM += dyPx / proj.pxPerM;
          this._panLastPx = { x: mouseX, y: mouseY };
          this._renderPlanMap();
          return;
        }

        if (this.draggedWaypointIndex === null) return;
        const wp = this.waypoints[this.draggedWaypointIndex];
        if (wp) {
          wp.x = Number(hover.x.toFixed(2));
          wp.y = Number(hover.y.toFixed(2));
          wp.lat = wp.y;
          wp.lon = wp.x;
          this._markPlanDraftDirty(true);
          this._validatePlanLocal();
          this._syncEditPanel();
          this._renderPlanTable();
          this._renderPlanMap();
        }
      });

      window.addEventListener("mouseup", () => {
        this.draggedWaypointIndex = null;
        this.isPanningCanvas = false;
        this._panLastPx = null;
      });
    }

    // Home origin metric & optional ref input changes
    const homeXEl = document.getElementById("home-x-m");
    const homeYEl = document.getElementById("home-y-m");
    const homeLatEl = document.getElementById("home-lat");
    const homeLonEl = document.getElementById("home-lon");
    const homeAslEl = document.getElementById("home-asl");
    const updateHome = () => {
      const hx = parseFloat(homeXEl?.value);
      const hy = parseFloat(homeYEl?.value);
      const lat = parseFloat(homeLatEl?.value);
      const lon = parseFloat(homeLonEl?.value);
      const asl = parseFloat(homeAslEl?.value || 0.0);
      if (Number.isFinite(hx)) this.homeX = hx;
      if (Number.isFinite(hy)) this.homeY = hy;
      if (Number.isFinite(lat)) this.homeLat = lat;
      if (Number.isFinite(lon)) this.homeLon = lon;
      if (Number.isFinite(asl)) this.homeAsl = asl;
      this._validatePlanLocal();
      this._renderPlanTable();
      this._renderPlanMap();
    };
    [homeXEl, homeYEl, homeLatEl, homeLonEl, homeAslEl].forEach(el => el && el.addEventListener("change", updateHome));
  }

  /* ========================================================================
     3. CONTEXTUAL ADD BELOW / ADD ABOVE LOGIC & WAYPOINT HELPERS
     ======================================================================== */
  _getWpXY(wp) {
    if (!wp || typeof wp !== "object") return { x: 0, y: 0, isMetric: false };
    const hasMetric = Number.isFinite(Number(wp.x)) && Number.isFinite(Number(wp.y));
    if (hasMetric) {
      return { x: Number(wp.x), y: Number(wp.y), isMetric: true };
    }
    const lon = Number(wp.lon);
    const lat = Number(wp.lat);
    return {
      x: Number.isFinite(lon) ? lon : 0,
      y: Number.isFinite(lat) ? lat : 0,
      isMetric: false,
    };
  }

  _cellLabel(x, y) {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return "--";
    if (x < 0 || y < 0 || x > this.arenaWidthM || y > this.arenaHeightM) {
      if (x >= 0.19 && x <= 0.81 && y >= -0.86 && y <= -0.24) return "LAUNCH_ZONE";
      return "OUT_OF_BOUNDS";
    }
    const cell = this.cellSizeM > 0 ? this.cellSizeM : 1.0;
    const adjX = Math.min(x, this.arenaWidthM - 1e-6);
    const adjY = Math.min(y, this.arenaHeightM - 1e-6);
    const colIdx = Math.max(0, Math.floor(adjX / cell));
    const rowIdx = Math.max(0, Math.floor(adjY / cell)) + 1;
    const colChar = String.fromCharCode(65 + Math.min(25, colIdx));
    return `${colChar}${rowIdx}`;
  }

  _markPlanDraftDirty(isDirty) {
    this.hasUnsavedDraft = Boolean(isDirty);
    const badge = document.getElementById("plan-unsaved-badge");
    if (badge) {
      badge.textContent = this.hasUnsavedDraft ? "UNSAVED DRAFT" : "SAVED DRAFT";
      badge.className = this.hasUnsavedDraft ? "plan-badge-dirty" : "plan-badge-clean";
    }
  }

  setInsertMode(mode) {
    this.insertMode = (mode === "above") ? "above" : "below";
    const addBtn = document.getElementById("btn-plan-add-below");
    const btnBelow = document.getElementById("btn-insert-mode-below");
    const btnAbove = document.getElementById("btn-insert-mode-above");

    if (this.insertMode === "above") {
      if (addBtn) addBtn.textContent = "Add Above";
      if (btnAbove) { btnAbove.classList.add("active"); btnAbove.style.background = "#22c55e"; btnAbove.style.color = "#000"; }
      if (btnBelow) { btnBelow.classList.remove("active"); btnBelow.style.background = "#1e293b"; btnBelow.style.color = "#94a3b8"; }
    } else {
      if (addBtn) addBtn.textContent = "Add Below";
      if (btnBelow) { btnBelow.classList.add("active"); btnBelow.style.background = "#22c55e"; btnBelow.style.color = "#000"; }
      if (btnAbove) { btnAbove.classList.remove("active"); btnAbove.style.background = "#1e293b"; btnAbove.style.color = "#94a3b8"; }
    }
  }

  addWaypoint(direction = "below") {
    const maxWps = Math.max(1, Number(this.maxWaypoints || 200));
    if (this.waypoints.length >= maxWps) {
      alert(`⛔ Mission draft cannot exceed ${maxWps} waypoints.`);
      return;
    }
    const defAltRaw = parseFloat(document.getElementById("plan-default-alt")?.value || 2.5);
    const defAlt = Number.isFinite(defAltRaw) ? defAltRaw : 2.5;
    const selIdx = (this.selectedWaypointIndex !== null && this.selectedWaypointIndex >= 0 && this.selectedWaypointIndex < this.waypoints.length)
      ? this.selectedWaypointIndex
      : Math.max(0, this.waypoints.length - 1);

    const refWp = this.waypoints[selIdx];
    const refXY = refWp ? this._getWpXY(refWp) : { x: this.homeX + 2.0, y: this.homeY + 2.0 };
    const insertIdx = this.waypoints.length === 0 ? 0 : ((direction === "above") ? selIdx : selIdx + 1);

    const offsetM = (direction === "above") ? -1.5 : 1.5;
    const newX = Number(Math.max(0, Math.min(this.arenaWidthM, refXY.x + offsetM)).toFixed(2));
    const newY = Number(Math.max(0, Math.min(this.arenaHeightM, refXY.y + offsetM)).toFixed(2));

    const newWp = {
      id: insertIdx + 1,
      name: `WAYPOINT ${insertIdx + 1}`,
      command: "WAYPOINT",
      p1: 0, p2: 2, p3: 0, p4: 0,
      x: newX,
      y: newY,
      lat: newY,
      lon: newX,
      alt: defAlt,
      frame: this.coordFrame,
    };

    this.waypoints.splice(insertIdx, 0, newWp);
    this.waypoints.forEach((w, i) => w.id = i + 1);

    this._markPlanDraftDirty(true);
    this.selectWaypoint(insertIdx);
  }

  selectWaypoint(idx) {
    if (idx < 0 || idx >= this.waypoints.length) return;
    this.selectedWaypointIndex = idx;
    this._validatePlanLocal();
    this._syncEditPanel();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  deleteWaypoint(idx) {
    if (this.waypoints.length === 0) return;
    this.waypoints.splice(idx, 1);
    this.waypoints.forEach((w, i) => w.id = i + 1);

    if (this.waypoints.length === 0) {
      this.selectedWaypointIndex = null;
    } else if (this.selectedWaypointIndex >= this.waypoints.length) {
      this.selectedWaypointIndex = this.waypoints.length - 1;
    }
    this._markPlanDraftDirty(true);
    this._validatePlanLocal();
    this._syncEditPanel();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  clearPlanWaypoints(skipConfirm = false) {
    if (!skipConfirm && this.waypoints.length > 0 && typeof window.confirm === "function") {
      if (!window.confirm("Clear all draft waypoints and search polygon annotations?")) return;
    }
    this.waypoints = [];
    this.polygonVertices = [];
    this.surveyGrid = null;
    this.selectedWaypointIndex = null;
    this._markPlanDraftDirty(true);
    this._validatePlanLocal();
    this._syncEditPanel();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  resetPlanView() {
    this.planZoom = 1.0;
    this.planPanXM = 0.0;
    this.planPanYM = 0.0;
    const zoomEl = document.getElementById("plan-zoom-val");
    if (zoomEl) zoomEl.textContent = "1.0x";
    this._renderPlanMap();
  }

  promptJumpToLocation() {
    if (typeof window.prompt !== "function") return;
    const ans = window.prompt("Jump to indoor Grid cell (e.g. B3, C4) or metric coords (e.g. 10.5, 12.0):", "D4");
    if (!ans) return;
    const trimmed = ans.trim().toUpperCase();
    let targetX = null;
    let targetY = null;
    const gridMatch = /^([A-Z])(\d+)$/.exec(trimmed);
    if (gridMatch) {
      const col = gridMatch[1].charCodeAt(0) - 65;
      const row = parseInt(gridMatch[2], 10) - 1;
      const cell = this.cellSizeM > 0 ? this.cellSizeM : 2.5;
      targetX = (col + 0.5) * cell;
      targetY = (row + 0.5) * cell;
    } else if (trimmed.includes(",")) {
      const parts = trimmed.split(",").map(s => parseFloat(s.trim()));
      if (parts.length === 2 && Number.isFinite(parts[0]) && Number.isFinite(parts[1])) {
        targetX = parts[0];
        targetY = parts[1];
      }
    }
    if (targetX === null || targetY === null) {
      alert("⚠️ Invalid grid cell or coordinate format. Example: B3 or 10.0, 12.5");
      return;
    }
    this.planPanXM = targetX - this.arenaWidthM / 2;
    this.planPanYM = targetY - this.arenaHeightM / 2;
    this._renderPlanMap();
  }

  _syncEditPanel() {
    const wp = this.selectedWaypointIndex !== null ? this.waypoints[this.selectedWaypointIndex] : null;
    const titleEl = document.getElementById("edit-selected-title");
    const nameEl = document.getElementById("edit-wp-name");
    const cmdEl = document.getElementById("edit-wp-command");
    const xEl = document.getElementById("edit-wp-x");
    const yEl = document.getElementById("edit-wp-y");
    const latEl = document.getElementById("edit-wp-lat");
    const lonEl = document.getElementById("edit-wp-lon");
    const altEl = document.getElementById("edit-wp-alt");
    const frameEl = document.getElementById("edit-wp-frame");

    if (!wp) {
      if (titleEl) titleEl.textContent = "Selected: None";
      return;
    }

    const xy = this._getWpXY(wp);
    const displayName = wp.name || `WAYPOINT ${wp.id}`;
    if (titleEl) titleEl.textContent = `Selected: #${wp.id} [${displayName}] (${this._cellLabel(xy.x, xy.y)})`;
    if (nameEl && document.activeElement !== nameEl) nameEl.value = displayName;
    if (cmdEl) cmdEl.value = wp.command || "WAYPOINT";
    if (xEl && document.activeElement !== xEl) xEl.value = xy.x.toFixed(2);
    if (yEl && document.activeElement !== yEl) yEl.value = xy.y.toFixed(2);
    if (latEl && document.activeElement !== latEl) latEl.value = Number(wp.lat ?? xy.y).toFixed(7);
    if (lonEl && document.activeElement !== lonEl) lonEl.value = Number(wp.lon ?? xy.x).toFixed(7);
    if (altEl && document.activeElement !== altEl) altEl.value = Number(wp.alt ?? 2.5).toFixed(1);
    if (frameEl) frameEl.value = wp.frame || this.coordFrame;

    this.setInsertMode(this.insertMode);
  }

  /* ========================================================================
     4. HOME NAVIGATION, GRID CONFIG & LIVE OCCUPANCY SYNC
     ======================================================================== */
  navigateToHomeLocation() {
    const xVal = parseFloat(document.getElementById("home-x-m")?.value);
    const yVal = parseFloat(document.getElementById("home-y-m")?.value);
    if (Number.isFinite(xVal)) this.homeX = xVal;
    if (Number.isFinite(yVal)) this.homeY = yVal;

    this.planPanXM = this.homeX - this.arenaWidthM / 2;
    this.planPanYM = this.homeY - this.arenaHeightM / 2;
    this._renderPlanMap();
  }

  setHomeLocation(lat, lon, asl = 0.0, x = null, y = null) {
    if (Number.isFinite(Number(x))) this.homeX = Number(x);
    if (Number.isFinite(Number(y))) this.homeY = Number(y);
    if (Number.isFinite(Number(lat))) this.homeLat = Number(lat);
    if (Number.isFinite(Number(lon))) this.homeLon = Number(lon);
    this.homeAsl = Number.isFinite(Number(asl)) ? Number(asl) : 0.0;

    const xEl = document.getElementById("home-x-m");
    const yEl = document.getElementById("home-y-m");
    const latEl = document.getElementById("home-lat");
    const lonEl = document.getElementById("home-lon");
    const aslEl = document.getElementById("home-asl");
    if (xEl) xEl.value = this.homeX.toFixed(2);
    if (yEl) yEl.value = this.homeY.toFixed(2);
    if (latEl) latEl.value = this.homeLat.toFixed(7);
    if (lonEl) lonEl.value = this.homeLon.toFixed(7);
    if (aslEl) aslEl.value = this.homeAsl.toFixed(2);
    this._validatePlanLocal();
    this._renderPlanMap();
  }

  setPlanGridConfig(gcfg) {
    if (!gcfg || typeof gcfg !== "object") return;
    const w = gcfg.grid_width_meters !== undefined ? gcfg.grid_width_meters : gcfg.arena_width_meters;
    const h = gcfg.grid_height_meters !== undefined ? gcfg.grid_height_meters : gcfg.arena_height_meters;
    if (Number.isFinite(Number(w)) && Number(w) > 0) {
      this.arenaWidthM = Number(w);
    }
    if (Number.isFinite(Number(h)) && Number(h) > 0) {
      this.arenaHeightM = Number(h);
    }
    if (Number.isFinite(Number(gcfg.cell_size_meters)) && Number(gcfg.cell_size_meters) > 0) {
      this.cellSizeM = Number(gcfg.cell_size_meters);
    }
    if (Number.isFinite(Number(gcfg.max_draft_waypoints)) && Number(gcfg.max_draft_waypoints) >= 1) {
      this.maxWaypoints = Math.min(200, Math.floor(Number(gcfg.max_draft_waypoints)));
    }
    this._validatePlanLocal();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  updatePlanMapData(mapData) {
    if (!mapData || typeof mapData !== "object") return;
    const occ = Array.isArray(mapData.occupied_cells) ? mapData.occupied_cells : [];
    const free = Array.isArray(mapData.free_cells) ? mapData.free_cells : [];
    const isSim = Boolean(mapData.is_simulated || this.operatingProfile === "SIMULATION");
    const hasCells = occ.length > 0 || free.length > 0;
    this.planMapData = {
      occupiedCells: occ,
      freeCells: free,
      resolutionM: Number(mapData.resolution || 0.1),
      cellSizeM: Number(mapData.cell_size_m || mapData.cell_size || this.cellSizeM || 2.5),
      mapSourceLabel: hasCells
        ? (isSim ? "SIMULATED OCCUPANCY GRID" : "LIVE SLAM OCCUPANCY GRID")
        : "NO LIVE OCCUPANCY MAP",
      dataOrigin: hasCells ? (isSim ? "SIMULATION" : "LIVE") : "UNVERIFIED",
      isSimulated: isSim,
    };
    this._updateMapSourceStatus();
    this._validatePlanLocal();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  updatePlanDronePose(x, y, heading = 0) {
    if (!Number.isFinite(Number(x)) || !Number.isFinite(Number(y))) {
      this.planDronePose = null;
      return;
    }
    this.planDronePose = {
      x: Number(x),
      y: Number(y),
      heading: Number.isFinite(Number(heading)) ? Number(heading) : 0,
    };
    if (this.views.plan && this.views.plan.classList.contains("active")) {
      this._renderPlanMap();
    }
  }

  updatePlanSurvivor(surv) {
    if (!surv || !surv.id) return;
    this.planSurvivors.set(String(surv.id), surv);
    if (this.views.plan && this.views.plan.classList.contains("active")) {
      this._renderPlanMap();
    }
  }

  _updateMapSourceStatus() {
    const statusEl = document.getElementById("plan-tile-status");
    if (!statusEl) return;
    if (this.planMapSource === "GoogleSatelliteMap" || this.planMapSource === "BingSatelliteMap" || this.planMapSource === "OpenStreetMap") {
      statusEl.textContent = `Source: ${this.planMapSource} disabled offline — metric frame preserved`;
      return;
    }
    if (this.planMapSource === "HistoricalMap") {
      statusEl.textContent = `Source: ${this.planMapData.dataOrigin === "HISTORICAL" ? "Loaded Historical Map" : "Click Load Arena Snapshot"}`;
      return;
    }
    statusEl.textContent = `Source: ${this.planMapData.mapSourceLabel} (${this.planMapData.occupiedCells.length} occ)`;
  }

  async _fetchPlanSnapshot(forceAlert = false) {
    if (typeof window.fetch !== "function") return;
    try {
      const headers = {};
      if (this.ws && this.ws.authToken) headers["X-GCS-Token"] = this.ws.authToken;
      const resp = await fetch("/api/plan/state", { headers });
      if (!resp.ok) return;
      const snap = await resp.json();
      if (Number.isFinite(Number(snap.max_waypoints)) && Number(snap.max_waypoints) >= 1) {
        this.maxWaypoints = Math.min(200, Math.floor(Number(snap.max_waypoints)));
      }
      if (snap.grid_config) this.setPlanGridConfig(snap.grid_config);
      if (snap.occupancy_map) {
        const om = snap.occupancy_map;
        const occ = Array.isArray(om.occupied_cells) ? om.occupied_cells : [];
        const free = Array.isArray(om.free_cells) ? om.free_cells : [];
        const hasCells = occ.length > 0 || free.length > 0;
        const label = snap.operating_profile === "SIMULATION"
          ? (hasCells ? "SIMULATED OCCUPANCY GRID" : "NO SIM OCCUPANCY CELLS YET")
          : (hasCells ? "HISTORICAL / LIVE OCCUPANCY GRID" : "UNVERIFIED — NO HARDWARE MAP");
        this.planMapData = {
          occupiedCells: occ,
          freeCells: free,
          resolutionM: Number(om.resolution || 0.1),
          cellSizeM: Number(om.cell_size_m || this.cellSizeM || 2.5),
          mapSourceLabel: label,
          dataOrigin: hasCells ? String(om.source || snap.operating_profile || "UNVERIFIED") : "UNVERIFIED",
          isSimulated: snap.operating_profile === "SIMULATION",
        };
        this._updateMapSourceStatus();
        this._validatePlanLocal();
        this._renderPlanTable();
        this._renderPlanMap();
      }
      if (forceAlert) {
        alert(`🗺️ Snapshot Loaded: ${this.planMapData.mapSourceLabel} (${this.planMapData.occupiedCells.length} occupied, ${this.planMapData.freeCells.length} free cells).`);
      }
    } catch (_) {
      // Offline / DOM unit test environments ignore fetch error
    }
  }

  /* ========================================================================
     4B. DRAFT MISSION VALIDATION & .WAYPOINTS IMPORT/EXPORT
     ======================================================================== */
  _pointKeyInOccupied(x, y) {
    const occ = this.planMapData?.occupiedCells || [];
    if (!occ.length) return false;
    const res = Number(this.planMapData?.resolutionM || 0.1);
    const clearance = Math.max(0.20, res * 2.5);
    for (let i = 0; i < occ.length; i++) {
      const c = occ[i];
      let ox = null;
      let oy = null;
      if (Array.isArray(c) && c.length >= 2) {
        ox = Number(c[0]);
        oy = Number(c[1]);
      } else if (c && typeof c === "object") {
        ox = Number(c.x);
        oy = Number(c.y);
      }
      if (Number.isFinite(ox) && Number.isFinite(oy) && Math.hypot(x - ox, y - oy) <= clearance) {
        return true;
      }
    }
    return false;
  }

  _validatePlanLocal() {
    const errors = [];
    const warnings = [];
    const invalidIndices = new Set();
    const unverifiedIndices = new Set();
    const allowedCmds = new Set(["WAYPOINT", "TAKEOFF", "RETURN_TO_LAUNCH", "LOITER_TIME", "LAND", "SPLINE_WAYPOINT"]);
    const compatibleFrames = new Set(["map", "Relative", "LOCAL_ENU", "local_enu"]);

    if (!Array.isArray(this.waypoints) || this.waypoints.length === 0) {
      errors.push("Mission draft contains 0 waypoints.");
    } else {
      const occAvailable = (this.planMapData?.occupiedCells?.length > 0) || (this.planMapData?.freeCells?.length > 0);
      const seenIds = new Set();
      for (let i = 0; i < this.waypoints.length; i++) {
        const wp = this.waypoints[i];
        if (seenIds.has(wp.id)) {
          errors.push(`Duplicate waypoint ID #${wp.id}.`);
          invalidIndices.add(i);
        }
        seenIds.add(wp.id);

        if (!allowedCmds.has(String(wp.command || "WAYPOINT").toUpperCase())) {
          errors.push(`WP #${wp.id}: unsupported command "${wp.command}".`);
          invalidIndices.add(i);
        }
        const frame = String(wp.frame || this.coordFrame);
        if (!compatibleFrames.has(frame)) {
          errors.push(`WP #${wp.id}: incompatible frame "${frame}" (expected "${this.coordFrame}").`);
          invalidIndices.add(i);
        }
        const xy = this._getWpXY(wp);
        if (!Number.isFinite(xy.x) || !Number.isFinite(xy.y) || !Number.isFinite(Number(wp.alt))) {
          errors.push(`WP #${wp.id}: non-finite coordinates.`);
          invalidIndices.add(i);
          continue;
        }
        if (xy.isMetric && (xy.x < 0 || xy.x > this.arenaWidthM || xy.y < 0 || xy.y > this.arenaHeightM)) {
          errors.push(`WP #${wp.id}: (${xy.x.toFixed(1)}, ${xy.y.toFixed(1)}) outside ${this.arenaWidthM}m × ${this.arenaHeightM}m arena.`);
          invalidIndices.add(i);
        } else if (occAvailable && xy.isMetric) {
          if (this._pointKeyInOccupied(xy.x, xy.y)) {
            errors.push(`WP #${wp.id}: lands inside known occupied obstacle cell.`);
            invalidIndices.add(i);
          } else if (i > 0) {
            const prev = this._getWpXY(this.waypoints[i - 1]);
            const dist = Math.hypot(xy.x - prev.x, xy.y - prev.y);
            const steps = Math.max(2, Math.ceil(dist / 0.25));
            for (let s = 1; s < steps; s++) {
              const t = s / steps;
              if (this._pointKeyInOccupied(prev.x + (xy.x - prev.x) * t, prev.y + (xy.y - prev.y) * t)) {
                errors.push(`Leg #${this.waypoints[i - 1].id}→#${wp.id} intersects known obstacle.`);
                invalidIndices.add(i);
                break;
              }
            }
          }
        } else {
          unverifiedIndices.add(i);
        }
      }
      if (!occAvailable) {
        warnings.push("Occupancy map missing/unverified: obstacle clearance is unconfirmed.");
      }
    }

    const status = errors.length > 0
      ? "INVALID"
      : (warnings.length > 0 ? "UNVERIFIED" : "VALID_DRAFT");

    this.planValidation = {
      status,
      valid: errors.length === 0,
      errors,
      warnings,
      invalidIndices: Array.from(invalidIndices),
      unverifiedIndices: Array.from(unverifiedIndices),
    };
    this._renderValidationUI();
    return this.planValidation;
  }

  async validatePlanRemote() {
    const local = this._validatePlanLocal();
    if (typeof window.fetch !== "function") return local;
    try {
      const headers = { "Content-Type": "application/json" };
      if (this.ws && this.ws.authToken) headers["X-GCS-Token"] = this.ws.authToken;
      const body = JSON.stringify(this.buildMissionPlanExportObject(local));
      const resp = await fetch("/api/plan/validate", { method: "POST", headers, body });
      if (!resp.ok) return local;
      const res = await resp.json();
      this.planValidation = {
        status: res.status || local.status,
        valid: Boolean(res.valid),
        errors: Array.isArray(res.errors) ? res.errors : local.errors,
        warnings: Array.isArray(res.warnings) ? res.warnings : local.warnings,
        invalidIndices: Array.isArray(res.invalid_waypoint_indices) ? res.invalid_waypoint_indices : local.invalidIndices,
        unverifiedIndices: Array.isArray(res.unverified_waypoint_indices) ? res.unverified_waypoint_indices : local.unverifiedIndices,
      };
      this._renderValidationUI();
      this._renderPlanTable();
      this._renderPlanMap();
      return this.planValidation;
    } catch (_) {
      return local;
    }
  }

  _renderValidationUI() {
    const badge = document.getElementById("plan-validation-badge");
    const summaryEl = document.getElementById("plan-validation-summary");
    const frameEl = document.getElementById("plan-frame-badge");
    if (frameEl) frameEl.textContent = `FRAME: ${this.coordFrame} (m) | ${this.arenaWidthM}×${this.arenaHeightM}m`;

    const st = this.planValidation?.status || "UNVERIFIED";
    if (badge) {
      badge.textContent = st;
      badge.className = st === "INVALID" ? "tag-error" : (st === "VALID_DRAFT" ? "tag-connected" : "tag-unverified");
    }
    if (summaryEl) {
      if (this.planValidation.errors.length > 0) {
        summaryEl.textContent = this.planValidation.errors[0];
        summaryEl.style.color = "#fca5a5";
      } else if (this.planValidation.warnings.length > 0) {
        summaryEl.textContent = `${this.planValidation.warnings[0]} (Draft only — not FCU verified)`;
        summaryEl.style.color = "#fde68a";
      } else {
        summaryEl.textContent = "Draft validated against current map (Draft preview only — ROS/FCU execution separate).";
        summaryEl.style.color = "#86efac";
      }
    }
  }

  buildMissionPlanExportObject(validationObj = null) {
    const v = validationObj || this._validatePlanLocal();
    return {
      schema_version: "2.0",
      mission_plan_id: this.missionPlanId || "PLAN_DRAFT_001",
      mission_name: this.missionPlanName || "NIDAR_INDOOR_DRAFT",
      created_at: new Date().toISOString(),
      operating_profile: this.operatingProfile || "SIMULATION",
      coordinate_frame: this.coordFrame || "map",
      map_reference: {
        source: this.planMapSource,
        data_origin: this.planMapData?.dataOrigin || "UNVERIFIED",
        occupied_cell_count: (this.planMapData?.occupiedCells || []).length,
      },
      grid_config: {
        arena_width_meters: this.arenaWidthM,
        arena_height_meters: this.arenaHeightM,
        cell_size_meters: this.cellSizeM,
        grid_conflict_note: `GCS aligned at ${this.cellSizeM}m cells (${this.arenaWidthM}m x ${this.arenaHeightM}m); matches ROS corridor_classifier 1.0m grid.`,
      },
      home: {
        x: this.homeX,
        y: this.homeY,
        lat: this.homeLat,
        lon: this.homeLon,
        asl: this.homeAsl,
        frame: this.coordFrame,
      },
      waypoints: this.waypoints.map((w, idx) => {
        const xy = this._getWpXY(w);
        return {
          id: idx + 1,
          name: String(w.name || `WAYPOINT ${idx + 1}`),
          command: String(w.command || "WAYPOINT"),
          p1: Number(w.p1 || 0),
          p2: Number(w.p2 || 2),
          p3: Number(w.p3 || 0),
          p4: Number(w.p4 || 0),
          x: xy.x,
          y: xy.y,
          lat: Number.isFinite(Number(w.lat)) ? Number(w.lat) : xy.y,
          lon: Number.isFinite(Number(w.lon)) ? Number(w.lon) : xy.x,
          alt: Number(w.alt ?? 2.5),
          frame: String(w.frame || this.coordFrame),
        };
      }),
      search_regions: this.polygonVertices.length > 0 ? [{ type: "polygon", frame: this.coordFrame, vertices: this.polygonVertices }] : [],
      validation_status: v.status,
    };
  }

  importMissionPlanObject(loaded, options = {}) {
    if (!loaded || (typeof loaded !== "object" && !Array.isArray(loaded))) {
      return { ok: false, error: "Invalid JSON root; expected object or waypoint array." };
    }
    const rawWps = Array.isArray(loaded) ? loaded : loaded.waypoints;
    if (!Array.isArray(rawWps) || rawWps.length === 0) {
      return { ok: false, error: "Mission plan must contain a non-empty waypoints array." };
    }
    const maxWps = Math.max(1, Number(this.maxWaypoints || 200));
    if (rawWps.length > maxWps) {
      return { ok: false, error: `Mission plan exceeds maximum ${maxWps} waypoints.` };
    }
    if (!Array.isArray(loaded) && loaded.coordinate_frame && !["map", "Relative", "LOCAL_ENU", "local_enu"].includes(String(loaded.coordinate_frame))) {
      return { ok: false, error: `Incompatible coordinate frame: ${loaded.coordinate_frame}` };
    }
    for (let i = 0; i < rawWps.length; i++) {
      const w = rawWps[i];
      if (!w || typeof w !== "object") return { ok: false, error: `Waypoint at index ${i} is malformed.` };
      const hasXY = Number.isFinite(Number(w.x)) && Number.isFinite(Number(w.y));
      const hasLL = Number.isFinite(Number(w.lat)) && Number.isFinite(Number(w.lon));
      if (!hasXY && !hasLL) return { ok: false, error: `Waypoint #${i + 1} missing finite coordinates.` };
      if (w.alt !== undefined && !Number.isFinite(Number(w.alt))) return { ok: false, error: `Waypoint #${i + 1} has non-finite altitude.` };
    }
    if (options.requireConfirmIfDirty && this.hasUnsavedDraft && typeof window.confirm === "function") {
      if (!window.confirm("You have unsaved mission draft changes. Replace current draft with imported file?")) {
        return { ok: false, cancelled: true };
      }
    }

    if (!Array.isArray(loaded)) {
      if (loaded.mission_plan_id) this.missionPlanId = String(loaded.mission_plan_id);
      if (loaded.mission_name) this.missionPlanName = String(loaded.mission_name);
      if (loaded.home && typeof loaded.home === "object") {
        this.setHomeLocation(loaded.home.lat ?? 0, loaded.home.lon ?? 0, loaded.home.asl ?? 0, loaded.home.x ?? 0, loaded.home.y ?? 0);
      }
      if (Array.isArray(loaded.search_regions) && loaded.search_regions[0] && Array.isArray(loaded.search_regions[0].vertices)) {
        this.polygonVertices = loaded.search_regions[0].vertices
          .filter(v => v && Number.isFinite(Number(v.x)) && Number.isFinite(Number(v.y)))
          .map(v => ({ x: Number(v.x), y: Number(v.y) }));
      }
    }

    this.loadWaypoints(rawWps);
    this._markPlanDraftDirty(false);
    return { ok: true, validation: this.planValidation };
  }

  /* ========================================================================
     5. TABLE RENDERING WITH METRIC COORDS, TRUE AZIMUTH & XSS SAFETY
     ======================================================================== */
  _renderPlanTable() {
    const tbody = document.getElementById("plan-wp-tbody");
    if (!tbody) return;

    tbody.textContent = "";
    let totalDist = 0.0;
    const invalidSet = new Set(this.planValidation?.invalidIndices || []);
    const unverifiedSet = new Set(this.planValidation?.unverifiedIndices || []);

    this.waypoints.forEach((wp, idx) => {
      const isSelected = (idx === this.selectedWaypointIndex);
      const xy = this._getWpXY(wp);
      const prevXY = (idx > 0) ? this._getWpXY(this.waypoints[idx - 1]) : { x: this.homeX, y: this.homeY };
      const prevAlt = (idx > 0) ? Number(this.waypoints[idx - 1].alt ?? 0) : Number(this.homeAsl ?? 0);
      const curAlt = Number.isFinite(Number(wp.alt)) ? Number(wp.alt) : 0.0;

      const dx = xy.x - prevXY.x;
      const dy = xy.y - prevXY.y;
      const legDist = Math.hypot(dx, dy);
      totalDist += legDist;

      const azDeg = ((Math.atan2(dx, dy) * 180.0) / Math.PI + 360.0) % 360.0;
      const azText = Number.isFinite(azDeg) && legDist > 0.001 ? `${String(Math.round(azDeg) % 360).padStart(3, "0")}°` : "---";
      const gradPct = legDist > 0.01 ? (((curAlt - prevAlt) / legDist) * 100.0).toFixed(1) : "0.0";

      const displayName = String(wp.name || `WP ${wp.id}`);
      const tr = document.createElement("tr");
      if (isSelected) tr.classList.add("selected-wp-row");
      if (invalidSet.has(idx)) tr.classList.add("invalid-wp-row");
      else if (unverifiedSet.has(idx)) tr.classList.add("unverified-wp-row");

      const addCell = (text, color = "", bold = false) => {
        const td = document.createElement("td");
        if (color) td.style.color = color;
        if (bold) {
          const b = document.createElement("b");
          b.textContent = text;
          td.appendChild(b);
        } else {
          td.textContent = text;
        }
        tr.appendChild(td);
        return td;
      };

      // #
      addCell(String(wp.id), invalidSet.has(idx) ? "#f87171" : "", true);

      // Inline Name Input (XSS-safe value assignment)
      const nameTd = document.createElement("td");
      const nameInput = document.createElement("input");
      nameInput.type = "text";
      nameInput.className = "plan-wp-name-input";
      nameInput.value = displayName;
      nameInput.dataset.idx = String(idx);
      nameInput.title = "Click to rename waypoint";
      nameInput.addEventListener("click", (e) => e.stopPropagation());
      nameInput.addEventListener("input", (e) => {
        wp.name = e.target.value.trim() || `WAYPOINT ${wp.id}`;
        this._markPlanDraftDirty(true);
        this._syncEditPanel();
        this._renderPlanMap();
      });
      nameTd.appendChild(nameInput);
      tr.appendChild(nameTd);

      // Command
      const cmdTd = document.createElement("td");
      const cmdSpan = document.createElement("span");
      cmdSpan.style.color = invalidSet.has(idx) ? "#fca5a5" : "#60a5fa";
      cmdSpan.style.fontWeight = "bold";
      cmdSpan.textContent = String(wp.command || "WAYPOINT");
      cmdTd.appendChild(cmdSpan);
      tr.appendChild(cmdTd);

      addCell(Number.isFinite(xy.x) ? xy.x.toFixed(2) : "ERR");
      addCell(Number.isFinite(xy.y) ? xy.y.toFixed(2) : "ERR");

      const altTd = addCell(curAlt.toFixed(1), "#a7f3d0");
      altTd.style.fontWeight = "bold";

      addCell(String(wp.frame || this.coordFrame));
      addCell(this._cellLabel(xy.x, xy.y), invalidSet.has(idx) ? "#f87171" : "#93c5fd");

      // Actions cell
      const actTd = document.createElement("td");
      actTd.style.whiteSpace = "nowrap";
      const editBtn = document.createElement("button");
      editBtn.type = "button";
      editBtn.className = "mp-mini-btn";
      editBtn.style.color = "#38bdf8";
      editBtn.style.marginRight = "3px";
      editBtn.title = "Select and Edit Waypoint";
      editBtn.textContent = "✎";
      editBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        this.selectWaypoint(idx);
      });
      const delBtn = document.createElement("button");
      delBtn.type = "button";
      delBtn.className = "mp-mini-btn";
      delBtn.style.color = "#ef4444";
      delBtn.title = "Delete Waypoint";
      delBtn.textContent = "✕";
      delBtn.addEventListener("click", (e) => {
        e.stopPropagation();
        this.deleteWaypoint(idx);
      });
      actTd.appendChild(editBtn);
      actTd.appendChild(delBtn);
      tr.appendChild(actTd);

      addCell(`${gradPct}%`);
      addCell(`${legDist.toFixed(1)}m`);
      addCell(azText);

      tr.addEventListener("click", () => this.selectWaypoint(idx));
      tbody.appendChild(tr);
    });

    const distElem = document.getElementById("plan-total-dist");
    if (distElem) distElem.textContent = `${totalDist.toFixed(1)} m (${(totalDist / 1000).toFixed(4)} km)`;
  }

  /* ========================================================================
     6. INDOOR METRIC PLAN CANVAS RENDERING (OCCUPANCY GRID + PATH)
     ======================================================================== */
  _renderPlanMap() {
    const canvas = document.getElementById("plan-canvas");
    if (!canvas) return;

    const parent = canvas.parentElement;
    if (parent && parent.clientWidth > 0) {
      canvas.width = parent.clientWidth;
      canvas.height = Math.max(300, parent.clientHeight - 220);
    }

    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    const W = canvas.width;
    const H = canvas.height;

    ctx.clearRect(0, 0, W, H);

    // 6A. Unknown Indoor Environment Backdrop (No Sahara / Satellite fabrication)
    ctx.fillStyle = "#070c14";
    ctx.fillRect(0, 0, W, H);

    const proj = this._getProjection(W, H);
    const worldToPx = (wx, wy) => ({
      x: W / 2 + (wx - proj.centerX) * proj.pxPerM,
      y: H / 2 - (wy - proj.centerY) * proj.pxPerM,
    });

    // Arena Floor Boundary (0..arenaWidthM x 0..arenaHeightM)
    const originPx = worldToPx(0, this.arenaHeightM);
    const arenaPxW = this.arenaWidthM * proj.pxPerM;
    const arenaPxH = this.arenaHeightM * proj.pxPerM;

    ctx.fillStyle = "#0d1520";
    ctx.fillRect(originPx.x, originPx.y, arenaPxW, arenaPxH);

    // 6B. Render Occupancy Grid Cells (Metric [x_m, y_m] points matching map_renderer.js)
    const resM = Number(this.planMapData?.resolutionM || 0.1);
    const freeSizePx = Math.max(4, resM * 2.4 * proj.pxPerM);
    const occSizePx = Math.max(4, resM * 1.8 * proj.pxPerM);
    const useGridSource = (this.planMapSource === "IndoorSLAMGrid" || this.planMapSource === "HistoricalMap");

    if (useGridSource && this.planMapData) {
      ctx.fillStyle = "rgba(16, 185, 129, 0.20)";
      (this.planMapData.freeCells || []).forEach(c => {
        const fx = Array.isArray(c) ? Number(c[0]) : Number(c.x ?? 0);
        const fy = Array.isArray(c) ? Number(c[1]) : Number(c.y ?? 0);
        if (!Number.isFinite(fx) || !Number.isFinite(fy)) return;
        const p = worldToPx(fx, fy);
        ctx.fillRect(p.x - freeSizePx / 2, p.y - freeSizePx / 2, freeSizePx, freeSizePx);
      });

      (this.planMapData.occupiedCells || []).forEach(c => {
        const ox = Array.isArray(c) ? Number(c[0]) : Number(c.x ?? 0);
        const oy = Array.isArray(c) ? Number(c[1]) : Number(c.y ?? 0);
        if (!Number.isFinite(ox) || !Number.isFinite(oy)) return;
        const p = worldToPx(ox, oy);
        ctx.fillStyle = "rgba(239, 68, 68, 0.78)";
        ctx.fillRect(p.x - occSizePx / 2, p.y - occSizePx / 2, occSizePx, occSizePx);
        ctx.strokeStyle = "#f87171";
        ctx.lineWidth = 0.8;
        ctx.strokeRect(p.x - occSizePx / 2, p.y - occSizePx / 2, occSizePx, occSizePx);
      });
    }

    // 6C. Search Grid Sectors & Metric Axis Ticks
    if (this.showPlanGrid) {
      const sectorM = this.cellSizeM > 0 ? this.cellSizeM : 2.5;
      const cols = Math.max(1, Math.round(this.arenaWidthM / sectorM));
      const rows = Math.max(1, Math.round(this.arenaHeightM / sectorM));
      ctx.strokeStyle = "rgba(148, 163, 184, 0.22)";
      ctx.lineWidth = 1;

      for (let c = 0; c <= cols; c++) {
        const xM = Math.min(this.arenaWidthM, c * sectorM);
        const pTop = worldToPx(xM, this.arenaHeightM);
        const pBot = worldToPx(xM, 0);
        ctx.beginPath(); ctx.moveTo(pTop.x, pTop.y); ctx.lineTo(pBot.x, pBot.y); ctx.stroke();
        if (c < cols) {
          ctx.fillStyle = "rgba(148, 163, 184, 0.65)";
          ctx.font = "10px Consolas, monospace";
          ctx.textAlign = "center";
          ctx.fillText(`${(xM).toFixed(0)}m`, pBot.x, pBot.y + 12);
        }
      }
      for (let r = 0; r <= rows; r++) {
        const yM = Math.min(this.arenaHeightM, r * sectorM);
        const pLeft = worldToPx(0, yM);
        const pRight = worldToPx(this.arenaWidthM, yM);
        ctx.beginPath(); ctx.moveTo(pLeft.x, pLeft.y); ctx.lineTo(pRight.x, pRight.y); ctx.stroke();
        ctx.fillStyle = "rgba(148, 163, 184, 0.65)";
        ctx.font = "10px Consolas, monospace";
        ctx.textAlign = "right";
        ctx.fillText(`${yM.toFixed(0)}m`, pLeft.x - 4, pLeft.y + 3);
      }

      // Sector IDs (A1..H8)
      ctx.fillStyle = "rgba(148, 163, 184, 0.35)";
      ctx.font = "bold 9.5px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      for (let c = 0; c < cols; c++) {
        const colLbl = String.fromCharCode(65 + Math.min(25, c));
        for (let r = 0; r < rows; r++) {
          const mid = worldToPx((c + 0.5) * sectorM, (r + 0.5) * sectorM);
          ctx.fillText(`${colLbl}${r + 1}`, mid.x, mid.y);
        }
      }
    }

    // Arena Outer Border
    ctx.strokeStyle = "#3b82f6";
    ctx.lineWidth = 2;
    ctx.strokeRect(originPx.x, originPx.y, arenaPxW, arenaPxH);

    // 6C-LAUNCH. External Launch Area (2ft x 2ft) + Entry/Exit A1 Opening
    const pLaunchTL = worldToPx(0.1952, -0.2452);
    const pLaunchBR = worldToPx(0.8048, -0.8548);
    ctx.save();
    ctx.fillStyle = "rgba(34, 197, 94, 0.35)";
    ctx.strokeStyle = "#22c55e";
    ctx.lineWidth = 1.6;
    ctx.fillRect(pLaunchTL.x, pLaunchTL.y, pLaunchBR.x - pLaunchTL.x, pLaunchBR.y - pLaunchTL.y);
    ctx.strokeRect(pLaunchTL.x, pLaunchTL.y, pLaunchBR.x - pLaunchTL.x, pLaunchBR.y - pLaunchTL.y);
    ctx.fillStyle = "#86efac";
    ctx.font = "bold 10px Consolas, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText("LAUNCH AREA", pLaunchBR.x + 6, (pLaunchTL.y + pLaunchBR.y) / 2);

    const pEntryL = worldToPx(0.05, 0);
    const pEntryR = worldToPx(Math.min(this.arenaWidthM, 1.0) - 0.05, 0);
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(pEntryL.x, pEntryL.y);
    ctx.lineTo(pEntryR.x, pEntryR.y);
    ctx.stroke();
    ctx.restore();

    // 6C-REF. Annexure 5 Reference Maze Overlay (TRAINING_EVAL / SIMULATION only)
    const refChkPlan = document.getElementById("chk-ref-maze-overlay");
    const showPlanRef = refChkPlan ? refChkPlan.checked : true;
    const refArena = (this.operationMode !== "COMPETITION" && showPlanRef) ? this.planReferenceArena : null;
    if (refArena && Array.isArray(refArena.wall_segments)) {
      ctx.save();
      if (Array.isArray(refArena.rooms)) {
        for (const rm of refArena.rooms) {
          const b = rm.bounds_m;
          if (!b) continue;
          const rTL = worldToPx(b.min_x, b.max_y);
          const rBR = worldToPx(b.max_x, b.min_y);
          ctx.fillStyle = "rgba(74, 222, 128, 0.16)";
          ctx.fillRect(rTL.x, rTL.y, rBR.x - rTL.x, rBR.y - rTL.y);
          ctx.strokeStyle = "rgba(74, 222, 128, 0.35)";
          ctx.lineWidth = 1;
          ctx.strokeRect(rTL.x, rTL.y, rBR.x - rTL.x, rBR.y - rTL.y);
        }
      }

      ctx.lineCap = "square";
      ctx.strokeStyle = "rgba(2, 6, 23, 0.80)";
      ctx.lineWidth = Math.max(2.5, 0.15 * proj.pxPerM);
      for (const seg of refArena.wall_segments) {
        const p1 = worldToPx(seg.x1, seg.y1);
        const p2 = worldToPx(seg.x2, seg.y2);
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
      }

      ctx.strokeStyle = "rgba(226, 232, 240, 0.88)";
      ctx.lineWidth = Math.max(1.5, 0.09 * proj.pxPerM);
      for (const seg of refArena.wall_segments) {
        const p1 = worldToPx(seg.x1, seg.y1);
        const p2 = worldToPx(seg.x2, seg.y2);
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
      }

      if (Array.isArray(refArena.survivors)) {
        for (const s of refArena.survivors) {
          const sx = Number(s.x ?? s.x_m);
          const sy = Number(s.y ?? s.y_m);
          if (!Number.isFinite(sx) || !Number.isFinite(sy)) continue;
          const sp = worldToPx(sx, sy);
          ctx.fillStyle = "#b91c1c";
          ctx.beginPath();
          ctx.arc(sp.x, sp.y, Math.max(3, 0.13 * proj.pxPerM), 0, Math.PI * 2);
          ctx.fill();
          ctx.fillStyle = "#4ade80";
          ctx.font = "bold 10px Consolas, monospace";
          ctx.textAlign = "left";
          ctx.textBaseline = "middle";
          ctx.fillText(String(s.label || s.id || "S"), sp.x + 6, sp.y);
        }
      }
      ctx.restore();
    }

    // Watermark if no occupancy map or external tile source selected
    if (!useGridSource) {
      ctx.fillStyle = "rgba(248, 113, 113, 0.78)";
      ctx.font = "bold 12px 'Segoe UI', sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(`OFFLINE: ${this.planMapSource} TILE MAPS DISABLED IN GPS-DENIED INDOOR MODE`, W / 2, Math.max(24, originPx.y - 12));
    } else if (!this.planMapData?.occupiedCells?.length && !this.planMapData?.freeCells?.length) {
      ctx.fillStyle = "rgba(250, 204, 21, 0.45)";
      ctx.font = "bold 11px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.fillText("NO OCCUPANCY CELLS RECEIVED — OBSTACLE CLEARANCE UNVERIFIED", originPx.x + arenaPxW / 2, originPx.y + 18);
    }

    // 6D. Draft Search Region Polygon Overlay
    if (this.polygonVertices.length > 0) {
      ctx.save();
      ctx.fillStyle = "rgba(56, 189, 248, 0.14)";
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      this.polygonVertices.forEach((v, idx) => {
        const pv = worldToPx(v.x, v.y);
        if (idx === 0) ctx.moveTo(pv.x, pv.y);
        else ctx.lineTo(pv.x, pv.y);
      });
      if (this.polygonVertices.length >= 3) ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 6E. Metric Auto Survey Grid Overlay
    if (this.surveyGrid && this.surveyGrid.active) {
      this._drawSurveyGridOverlay(ctx, worldToPx);
    }

    // 6F. Survivor Markers on PLAN Map
    this.planSurvivors.forEach(s => {
      if (!Number.isFinite(Number(s.x)) || !Number.isFinite(Number(s.y))) return;
      const sp = worldToPx(Number(s.x), Number(s.y));
      const confirmed = String(s.status || "").toUpperCase() === "CONFIRMED";
      ctx.save();
      ctx.fillStyle = confirmed ? "#ef4444" : "#f59e0b";
      ctx.beginPath();
      ctx.arc(sp.x, sp.y, 6, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = confirmed ? "#fca5a5" : "#fde68a";
      ctx.font = "bold 9.5px Consolas, monospace";
      ctx.textAlign = "left";
      ctx.fillText(String(s.id), sp.x + 9, sp.y + 3);
      ctx.restore();
    });

    // 6G. Planned Path (Solid White Line, red dashed for invalid indices)
    const homePx = worldToPx(this.homeX, this.homeY);
    const invalidSet = new Set(this.planValidation?.invalidIndices || []);
    const pts = this.waypoints.map((wp, idx) => {
      const xy = this._getWpXY(wp);
      const px = worldToPx(xy.x, xy.y);
      return { x: px.x, y: px.y, wp, idx, isInvalid: invalidSet.has(idx) };
    });

    if (pts.length > 0) {
      ctx.save();
      ctx.strokeStyle = "rgba(0, 0, 0, 0.78)";
      ctx.lineWidth = 5.5;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(homePx.x, homePx.y);
      pts.forEach(p => ctx.lineTo(p.x, p.y));
      ctx.stroke();

      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 2.8;
      ctx.beginPath();
      ctx.moveTo(homePx.x, homePx.y);
      pts.forEach(p => ctx.lineTo(p.x, p.y));
      ctx.stroke();

      // Highlight invalid legs in dashed red
      pts.forEach((p, idx) => {
        if (!p.isInvalid) return;
        const prev = idx === 0 ? homePx : pts[idx - 1];
        ctx.strokeStyle = "#ef4444";
        ctx.lineWidth = 3;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        ctx.moveTo(prev.x, prev.y);
        ctx.lineTo(p.x, p.y);
        ctx.stroke();
        ctx.setLineDash([]);
      });
      ctx.restore();
    }

    // 6H. HOME Origin Marker
    ctx.save();
    ctx.fillStyle = "#f59e0b";
    ctx.beginPath();
    ctx.arc(homePx.x, homePx.y, 9, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fillStyle = "#000000";
    ctx.font = "bold 10px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("H", homePx.x, homePx.y);
    ctx.restore();

    // 6I. Drone Pose Marker (only when valid pose received)
    if (this.planDronePose) {
      const dp = worldToPx(this.planDronePose.x, this.planDronePose.y);
      ctx.save();
      ctx.translate(dp.x, dp.y);
      ctx.rotate(((90 - this.planDronePose.heading) * Math.PI) / 180);
      ctx.fillStyle = "#38bdf8";
      ctx.beginPath();
      ctx.moveTo(10, 0);
      ctx.lineTo(-7, -6);
      ctx.lineTo(-4, 0);
      ctx.lineTo(-7, 6);
      ctx.closePath();
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.restore();
    }

    // 6J. Waypoint Marker Pins
    pts.forEach((p, idx) => {
      const isSelected = (idx === this.selectedWaypointIndex);
      const wp = p.wp;
      const displayName = String(wp.name || `WP ${wp.id}`);

      ctx.save();
      if (p.isInvalid || isSelected) {
        ctx.strokeStyle = p.isInvalid ? "#ef4444" : "#38bdf8";
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.arc(p.x, p.y, 13.5, 0, Math.PI * 2);
        ctx.stroke();
      }

      ctx.fillStyle = p.isInvalid ? "#dc2626" : (isSelected ? "#0284c7" : "#22c55e");
      ctx.beginPath();
      ctx.arc(p.x, p.y, 9, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 2;
      ctx.stroke();

      ctx.fillStyle = "#ffffff";
      ctx.font = "bold 10px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(wp.id), p.x, p.y);

      ctx.font = "bold 10px 'Segoe UI', Arial, sans-serif";
      const tagW = Math.max(40, ctx.measureText(displayName).width + 12);
      const tagX = p.x - tagW / 2;
      const tagY = p.y - 28;
      ctx.fillStyle = p.isInvalid ? "rgba(127, 29, 29, 0.92)" : (isSelected ? "rgba(2, 132, 199, 0.9)" : "rgba(15, 23, 42, 0.85)");
      ctx.fillRect(tagX, tagY, tagW, 15);
      ctx.strokeStyle = p.isInvalid ? "#f87171" : (isSelected ? "#38bdf8" : "rgba(255, 255, 255, 0.25)");
      ctx.lineWidth = 1;
      ctx.strokeRect(tagX, tagY, tagW, 15);

      ctx.fillStyle = p.isInvalid ? "#fecaca" : (isSelected ? "#ffffff" : "#facc15");
      ctx.fillText(displayName, p.x, tagY + 8);
      ctx.restore();
    });

    // 6K. Metric Scale Bar (5.0 m) bottom-right of canvas
    const barM = this.arenaWidthM >= 10 ? 5.0 : 2.0;
    const barPx = barM * proj.pxPerM;
    const bx = W - barPx - 18;
    const by = H - 16;
    ctx.save();
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(bx, by - 4);
    ctx.lineTo(bx, by);
    ctx.lineTo(bx + barPx, by);
    ctx.lineTo(bx + barPx, by - 4);
    ctx.stroke();
    ctx.fillStyle = "#cbd5e1";
    ctx.font = "10px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.fillText(`${barM.toFixed(1)} m`, bx + barPx / 2, by - 6);
    ctx.restore();
  }

  _drawSurveyGridOverlay(ctx, worldToPx) {
    if (!this.surveyGrid) return;
    const width = Number(this.surveyGrid.width || this.arenaWidthM);
    const height = Number(this.surveyGrid.height || this.arenaHeightM);
    const ox = Number(this.surveyGrid.originX || 0);
    const oy = Number(this.surveyGrid.originY || 0);

    const p1 = worldToPx(ox, oy);
    const p2 = worldToPx(ox + width, oy);
    const p3 = worldToPx(ox + width, oy + height);
    const p4 = worldToPx(ox, oy + height);

    ctx.save();
    ctx.fillStyle = "rgba(101, 163, 13, 0.12)";
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.lineTo(p3.x, p3.y);
    ctx.lineTo(p4.x, p4.y);
    ctx.closePath();
    ctx.fill();

    ctx.strokeStyle = "#84cc16";
    ctx.lineWidth = 1.8;
    ctx.setLineDash([6, 4]);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = "#84cc16";
    ctx.font = "bold 10px Consolas, monospace";
    ctx.textAlign = "left";
    ctx.fillText(`⚡ AUTO SURVEY DRAFT: ${width}m × ${height}m (map)`, p4.x + 6, Math.min(p1.y, p3.y) + 14);
    ctx.restore();
  }

  /* ========================================================================
     7. METRIC PROJECTION HELPERS
     ======================================================================== */
  _getProjection(W, H) {
    const padRatio = 0.78;
    const basePxPerM = Math.min(
      (W * padRatio) / Math.max(1, this.arenaWidthM),
      (H * padRatio) / Math.max(1, this.arenaHeightM)
    );
    const pxPerM = Math.max(4.0, basePxPerM * (this.planZoom || 1.0));
    const centerX = this.arenaWidthM / 2 + (this.planPanXM || 0);
    const centerY = this.arenaHeightM / 2 + (this.planPanYM || 0);
    return { centerX, centerY, pxPerM };
  }

  _pixelToCoord(px, py, canvas) {
    const W = canvas.width;
    const H = canvas.height;
    const proj = this._getProjection(W, H);
    const x = proj.centerX + (px - W / 2) / proj.pxPerM;
    const y = proj.centerY - (py - H / 2) / proj.pxPerM;
    return { x, y, lat: y, lon: x };
  }

  _findWaypointAtPixel(px, py, canvas) {
    const W = canvas.width;
    const H = canvas.height;
    const proj = this._getProjection(W, H);
    for (let i = 0; i < this.waypoints.length; i++) {
      const xy = this._getWpXY(this.waypoints[i]);
      const cx = W / 2 + (xy.x - proj.centerX) * proj.pxPerM;
      const cy = H / 2 - (xy.y - proj.centerY) * proj.pxPerM;
      if (Math.hypot(px - cx, py - cy) <= 14) return i;
    }
    return -1;
  }

  _isHomeAtPixel(px, py, canvas) {
    const W = canvas.width;
    const H = canvas.height;
    const proj = this._getProjection(W, H);
    const cx = W / 2 + (this.homeX - proj.centerX) * proj.pxPerM;
    const cy = H / 2 - (this.homeY - proj.centerY) * proj.pxPerM;
    return Math.hypot(px - cx, py - cy) <= 14;
  }

  /* ========================================================================
     8. AUTO GRID & WAYPOINT LOADING
     ======================================================================== */
  applySurveyGrid(newWaypoints, gridConfig, replaceCurrent = true) {
    if (!Array.isArray(newWaypoints) || newWaypoints.length === 0) return;

    if (replaceCurrent) {
      this.waypoints = newWaypoints;
    } else {
      const startId = this.waypoints.length + 1;
      newWaypoints.forEach((wp, i) => {
        wp.id = startId + i;
        this.waypoints.push(wp);
      });
    }

    this.waypoints.forEach((w, i) => w.id = i + 1);
    this.surveyGrid = {
      active: true,
      width: gridConfig.width || this.arenaWidthM,
      height: gridConfig.height || this.arenaHeightM,
      spacing: gridConfig.spacing || 3,
      originX: Number(gridConfig.originX || 0),
      originY: Number(gridConfig.originY || 0),
    };

    this._markPlanDraftDirty(true);
    this.selectedWaypointIndex = 0;
    this._validatePlanLocal();
    this._renderPlanTable();
    this._renderPlanMap();
    this._syncEditPanel();
  }

  clearSurveyGrid() {
    this.surveyGrid = null;
    this._renderPlanMap();
  }

  loadWaypoints(wps) {
    if (Array.isArray(wps) && wps.length > 0) {
      this.waypoints = wps.map((wp, idx) => {
        const xy = this._getWpXY(wp);
        return {
          id: idx + 1,
          name: wp.name || `WAYPOINT ${idx + 1}`,
          command: wp.command || "WAYPOINT",
          p1: Number(wp.p1 || 0),
          p2: Number(wp.p2 || 2),
          p3: Number(wp.p3 || 0),
          p4: Number(wp.p4 || 0),
          x: xy.x,
          y: xy.y,
          lat: Number.isFinite(Number(wp.lat)) ? Number(wp.lat) : xy.y,
          lon: Number.isFinite(Number(wp.lon)) ? Number(wp.lon) : xy.x,
          alt: Number.isFinite(Number(wp.alt)) ? Number(wp.alt) : 2.5,
          frame: wp.frame || this.coordFrame,
        };
      });

      this.selectedWaypointIndex = 0;
      this._validatePlanLocal();
      this._renderPlanTable();
      this._renderPlanMap();
      this._syncEditPanel();
    }
  }

  /* ========================================================================
     9. CALIBRATE & ESC CALIBRATION HANDLERS
     ======================================================================== */
  _bindSetupView() {
    const cards = document.querySelectorAll(".setup-vehicle-card");
    cards.forEach(card => {
      card.addEventListener("click", () => {
        cards.forEach(c => c.classList.remove("active"));
        card.classList.add("active");
        const vehName = card.querySelector(".veh-title")?.textContent || "Vehicle";
        alert(`🚁 [TEAM HANTRAMANAV GCS] Selected Platform: ${vehName}`);
      });
    });
  }

  _bindEscCalibration() {
    const chkProps = document.getElementById("chk-esc-props-removed");
    const chkPower = document.getElementById("chk-esc-power-ready");
    const btnUnlock = document.getElementById("btn-esc-unlock");
    const btnStart = document.getElementById("btn-esc-start");
    const btnAbort = document.getElementById("btn-esc-abort");
    const statusBadge = document.getElementById("esc-status-badge");
    const msgEl = document.getElementById("esc-status-message");
    this.escProtocolCompatible = false;

    const resetEscUiControls = (statusText = "STANDBY", badgeColor = "#f39c12", infoMsg = "") => {
      if (btnStart) {
        btnStart.classList.add("hidden");
        btnStart.disabled = false;
        btnStart.textContent = "⚡ Start ESC Calibration";
      }
      if (btnAbort) btnAbort.classList.add("hidden");
      if (btnUnlock) {
        btnUnlock.classList.remove("hidden");
        const isSafe = !!(chkProps?.checked && chkPower?.checked) && this.escProtocolCompatible && !this.isHardwareLocked();
        btnUnlock.disabled = !isSafe;
        btnUnlock.style.opacity = isSafe ? "1.0" : "0.55";
        btnUnlock.style.cursor = isSafe ? "pointer" : "not-allowed";
      }
      if (statusBadge) {
        statusBadge.textContent = statusText;
        statusBadge.style.color = badgeColor;
        statusBadge.style.borderColor = badgeColor;
      }
      if (infoMsg && msgEl) msgEl.textContent = infoMsg;
    };
    this._resetEscUiControls = resetEscUiControls;

    const checkSafety = () => {
      if (!this.escProtocolCompatible) {
        if (btnUnlock) {
          btnUnlock.disabled = true;
          btnUnlock.style.opacity = "0.45";
          btnUnlock.style.cursor = "not-allowed";
          btnUnlock.textContent = "⛔ Disabled (DShot600)";
        }
        if (msgEl) {
          msgEl.textContent = "Legacy PWM 1000-2000 µs calibration is incompatible with configured T-Motor F55A Pro III (DShot600).";
        }
        return;
      }
      const isSafe = !!(chkProps?.checked && chkPower?.checked) && !this.isHardwareLocked();
      if (btnUnlock) {
        btnUnlock.disabled = !isSafe;
        btnUnlock.style.opacity = isSafe ? "1.0" : "0.6";
        btnUnlock.style.cursor = isSafe ? "pointer" : "not-allowed";
        if (isSafe) {
          btnUnlock.textContent = "🔓 Unlock ESC Calibration";
          if (msgEl) msgEl.textContent = "Safety verified! Click 'Unlock ESC Calibration' to prepare workflow.";
        } else {
          btnUnlock.textContent = "🔒 Unlock Calibration";
          if (msgEl) msgEl.textContent = "Check both safety confirmation boxes to unlock.";
        }
      }
    };

    if (chkProps) chkProps.addEventListener("change", checkSafety);
    if (chkPower) chkPower.addEventListener("change", checkSafety);
    checkSafety();

    if (btnUnlock) {
      btnUnlock.addEventListener("click", () => {
        if (!this.escProtocolCompatible || !chkProps?.checked || !chkPower?.checked) return;
        btnUnlock.classList.add("hidden");
        if (btnStart) {
          btnStart.classList.remove("hidden");
          btnStart.disabled = false;
          btnStart.textContent = "⚡ Start ESC Calibration";
        }
        if (btnAbort) btnAbort.classList.remove("hidden");
        if (statusBadge) {
          statusBadge.textContent = "ARMED / READY";
          statusBadge.style.color = "#39e75f";
          statusBadge.style.borderColor = "#39e75f";
        }
        if (msgEl) msgEl.textContent = "Ready to start! Click 'Start ESC Calibration Sequence'.";
      });
    }

    if (btnStart) {
      btnStart.addEventListener("click", () => {
        if (!this.escProtocolCompatible) {
          alert("⛔ PWM ESC calibration is disabled for DShot600 ESCs.");
          return;
        }
        if (!confirm("⚠️ FINAL SAFETY CONFIRMATION:\nAre all propellers physically REMOVED from the drone?")) {
          return;
        }

        btnStart.disabled = true;
        btnStart.textContent = "Calibrating ESCs...";
        if (statusBadge) {
          statusBadge.textContent = "CALIBRATING";
          statusBadge.style.color = "#f59e0b";
          statusBadge.style.borderColor = "#f59e0b";
        }

        this.ws.send("calibrate_esc", { confirm_props_removed: true });
      });
    }

    if (btnAbort) {
      btnAbort.addEventListener("click", () => {
        this.ws.send("disarm");
        if (chkProps) chkProps.checked = false;
        if (chkPower) chkPower.checked = false;
        resetEscUiControls("CANCELLED", "#f39c12", "ESC calibration aborted. System in safe standby.");
      });
    }
  }

  _handleEscStatus(data) {
    if (!data) return;
    const progBar = document.getElementById("esc-progress-bar");
    const progPct = document.getElementById("esc-progress-pct");
    const stepLabel = document.getElementById("esc-step-label");
    const msgEl = document.getElementById("esc-status-message");
    const statusBadge = document.getElementById("esc-status-badge");
    const btnStart = document.getElementById("btn-esc-start");

    const pct = data.progress || 0;
    if (progBar) progBar.style.width = `${pct}%`;
    if (progPct) progPct.textContent = `${pct}%`;
    if (data.step && stepLabel) stepLabel.textContent = `Step ${data.step} of 4`;
    if (data.message && msgEl) msgEl.textContent = data.message;

    if (data.pwm) {
      ["m1-pwm", "m2-pwm", "m3-pwm", "m4-pwm"].forEach(id => {
        const el = document.getElementById(id);
        if (el) el.textContent = `${data.pwm} µs`;
      });
    }

    if (data.status === "success") {
      if (statusBadge) {
        statusBadge.textContent = data.is_simulation ? "COMPLETED (SIMULATED ONLY)" : "SUCCESS (CALIBRATED)";
        statusBadge.style.color = "#22c55e";
        statusBadge.style.borderColor = "#22c55e";
      }
      if (btnStart) {
        btnStart.textContent = data.is_simulation ? "✅ Simulated Run Complete" : "✅ Calibration Complete";
        btnStart.disabled = false;
      }
    } else if (data.status === "error") {
      if (statusBadge) {
        statusBadge.textContent = "FAILED / BLOCKED";
        statusBadge.style.color = "#ef4444";
        statusBadge.style.borderColor = "#ef4444";
      }
      if (btnStart) {
        btnStart.disabled = false;
        btnStart.textContent = "⚡ Retry ESC Calibration";
      }
      if (msgEl && data.error) msgEl.textContent = `Error: ${data.error} (Recovered to standby)`;
    }
  }

  /* ========================================================================
     10. CONFIG & SIMULATION VIEWS
     ======================================================================== */
  _collectCurrentParameters() {
    const paramMap = {};
    if (window._mpFeatures && Array.isArray(window._mpFeatures.parameters)) {
      window._mpFeatures.parameters.forEach(p => {
        const numVal = Number(p.val);
        paramMap[p.name] = Number.isFinite(numVal) && String(p.val).trim() !== "" ? numVal : String(p.val);
      });
    } else {
      paramMap.EK3_SRC1_POSXY = 3;
      paramMap.EK3_SRC1_VELXY = 5;
      paramMap.FS_THR_ENABLE = 1;
      paramMap.FS_BATT_VOLT = 20.4;
      paramMap.WPNAV_SPEED = 70;
    }
    return paramMap;
  }

  _bindConfigView() {
    const refreshBtn = document.getElementById("btn-config-refresh");
    const writeBtn = document.getElementById("btn-config-write");
    const saveBtn = document.getElementById("btn-config-save");
    const writePidsBtn = document.getElementById("btn-config-write-pids");
    const applyLocalBtn = document.getElementById("btn-config-apply-local");
    const cancelBtn = document.getElementById("btn-config-cancel");

    if (refreshBtn) {
      refreshBtn.addEventListener("click", () => {
        if (window._mpFeatures && typeof window._mpFeatures.loadAuthoritativeConfig === "function") {
          window._mpFeatures.loadAuthoritativeConfig(true);
        }
        if (this.ws && typeof this.ws.send === "function") {
          this.ws.send("get_parameters");
        }
      });
    }
    if (applyLocalBtn) {
      applyLocalBtn.addEventListener("click", async () => {
        if (this._configSubmitInFlight) return;
        this._configSubmitInFlight = true;
        try {
          if (window._mpFeatures && typeof window._mpFeatures.applyDraftLocally === "function") {
            await window._mpFeatures.applyDraftLocally(false);
          }
        } finally {
          this._configSubmitInFlight = false;
        }
      });
    }
    if (cancelBtn) {
      cancelBtn.addEventListener("click", () => {
        if (window._mpFeatures && typeof window._mpFeatures.cancelDraft === "function") {
          window._mpFeatures.cancelDraft();
        }
      });
    }
    if (writeBtn) {
      writeBtn.addEventListener("click", () => {
        if (this.isHardwareLocked() || this.operatingProfile === "HARDWARE" || !this.hardwareAvailable) {
          alert("⛔ [HARDWARE LOCKED] Physical Pixhawk 6C / FCU parameter writes are disabled while hardware is unavailable.");
          return;
        }
        if (this._configSubmitInFlight) return;
        this._configSubmitInFlight = true;
        try {
          const params = this._collectCurrentParameters();
          this.ws.send("set_parameters", { parameters: params });
        } finally {
          setTimeout(() => { this._configSubmitInFlight = false; }, 250);
        }
      });
    }
    if (saveBtn) {
      saveBtn.addEventListener("click", () => {
        const exportObj = (window._mpFeatures && typeof window._mpFeatures.buildExportConfig === "function")
          ? window._mpFeatures.buildExportConfig()
          : this._collectCurrentParameters();
        const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(exportObj, null, 2));
        const a = document.createElement("a");
        a.href = dataStr;
        a.download = "TEAM_HANTRAMANAV_CONFIG_EXPORT.json";
        a.click();
      });
    }
    if (writePidsBtn) {
      writePidsBtn.addEventListener("click", () => {
        if (this.isHardwareLocked() || this.operatingProfile === "HARDWARE" || !this.hardwareAvailable) {
          alert("⛔ [HARDWARE LOCKED] Physical Pixhawk 6C PID writes are disabled while hardware is unavailable.");
          return;
        }
        if (this._configSubmitInFlight) return;
        this._configSubmitInFlight = true;
        try {
          const params = this._collectCurrentParameters();
          this.ws.send("set_parameters", { parameters: params });
        } finally {
          setTimeout(() => { this._configSubmitInFlight = false; }, 250);
        }
      });
    }
  }

  _bindSimulationView() {
    const simStart = document.getElementById("btn-sim-start");
    const simReset = document.getElementById("btn-sim-reset");
    const simVictim = document.getElementById("btn-sim-inject-victim");

    if (simStart) {
      simStart.addEventListener("click", () => {
        this.ws.send("start_mission");
        alert(`🎮 [TEAM HANTRAMANAV GCS] Launching Indoor Mission (${this.arenaWidthM}m x ${this.arenaHeightM}m arena, source: ${this.telemetrySource})!`);
      });
    }
    if (simReset) {
      simReset.addEventListener("click", () => {
        this.ws.send("reset");
        alert("🔄 [TEAM HANTRAMANAV GCS] Arena reset to initial staging coordinates.");
      });
    }
    if (simVictim) {
      simVictim.addEventListener("click", () => {
        const rx = 1.0 + Math.random() * Math.max(2.0, this.arenaWidthM - 2.0);
        const ry = 1.0 + Math.random() * Math.max(2.0, this.arenaHeightM - 2.0);
        this.ws.send("simulate_survivor", { x: rx, y: ry, conf: 0.96 });
      });
    }

    const applySrcBtn = document.getElementById("btn-telemetry-source-apply");
    const sitlConnBtn = document.getElementById("btn-sitl-connect");
    const sitlDiscBtn = document.getElementById("btn-sitl-disconnect");
    const selSrc = document.getElementById("select-telemetry-source");
    const epInp = document.getElementById("input-sitl-endpoint");
    const chkTx = document.getElementById("chk-sitl-transform-verified");

    const postSourceUpdate = (action = null) => {
      if (this.competitionLocked) {
        alert("⛔ Blocked: Cannot switch telemetry source during locked COMPETITION mission.");
        return;
      }
      const payload = {
        telemetry_source: selSrc ? selSrc.value : this.telemetrySource,
        endpoint: epInp ? epInp.value.trim() : "udpin:127.0.0.1:14550",
      };
      if (action) payload.action = action;
      if (typeof window.fetch === "function") {
        fetch("/api/telemetry/source", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        })
          .then(r => r.json())
          .then(res => {
            if (!res.ok && res.error) alert(`⛔ ${res.error}`);
            if (res.telemetry_source) this.setTelemetrySourceStatus(res);
          })
          .catch(() => {});
      } else {
        this.ws.send("set_telemetry_source", payload);
      }
    };

    if (applySrcBtn) applySrcBtn.addEventListener("click", () => postSourceUpdate(null));
    if (sitlConnBtn) sitlConnBtn.addEventListener("click", () => {
      if (selSrc) selSrc.value = "EXTERNAL_SITL";
      postSourceUpdate("connect");
    });
    if (sitlDiscBtn) sitlDiscBtn.addEventListener("click", () => postSourceUpdate("disconnect"));
  }

  setTelemetrySourceStatus(src) {
    if (!src || typeof src !== "object") return;
    this.telemetrySource = String(src.telemetry_source || "INTERNAL_SIMULATION").toUpperCase();
    this._updateHardwareCommandLocks();
  }

  _syncSimulationView() {
    // Ensure simulation components are properly laid out
    const simContainer = document.querySelector(".simulation-view-container");
    if (simContainer) {
      simContainer.scrollTop = 0;
    }
  }

  setConnectionState(connected) {
    this.isConnected = connected;
    if (this.btnConnect) {
      if (connected) {
        this.btnConnect.classList.remove("disconnected");
        this.btnConnect.classList.add("connected");
        if (this.connectLabel) this.connectLabel.textContent = "DISCONNECT";
      } else {
        this.btnConnect.classList.remove("connected");
        this.btnConnect.classList.add("disconnected");
        if (this.connectLabel) this.connectLabel.textContent = "CONNECT";
      }
    }
  }

  setSlamMode(mode, notify = true) {
    if (this.map) {
      this.map.layerMode = (mode === "SIMULATION") ? "slam" : "satellite";
    }
  }

  isHardwareLocked() {
    return this.operatingProfile === "HARDWARE" && !this.hardwareAvailable;
  }

  setHardwareStatus(profile, hardwareAvailable) {
    this.operatingProfile = String(profile || "SIMULATION").toUpperCase();
    this.hardwareAvailable = Boolean(hardwareAvailable);
    this._updateHardwareCommandLocks();
    const planProfileBadge = document.getElementById("plan-profile-badge");
    if (planProfileBadge) {
      planProfileBadge.textContent = this.operatingProfile;
      planProfileBadge.className = this.operatingProfile === "HARDWARE" ? "tag-connected" : "tag-sim";
    }
    const cfgProfileBadge = document.getElementById("config-profile-badge");
    if (cfgProfileBadge) {
      cfgProfileBadge.textContent = this.operatingProfile;
      cfgProfileBadge.className = this.operatingProfile === "HARDWARE" ? "tag-connected" : "tag-sim";
    }
    const pidBadge = document.getElementById("config-pid-status-badge");
    if (pidBadge) {
      if (!this.hardwareAvailable) {
        pidBadge.textContent = this.operatingProfile === "HARDWARE"
          ? "UNVERIFIED — HARDWARE DISCONNECTED (FCU WRITES LOCKED)"
          : "UNVERIFIED — SIMULATION MODE DEFAULTS ONLY (NOT LIVE PIXHAWK EEPROM)";
        pidBadge.className = "tag-unverified";
      } else {
        pidBadge.textContent = "LIVE HARDWARE SESSION";
        pidBadge.className = "tag-connected";
      }
    }
  }

  _updateHardwareCommandLocks() {
    const locked = this.isHardwareLocked();
    const isHwProfile = this.operatingProfile === "HARDWARE";

    // Disable real calibration & flight controls when HARDWARE mode has no connected FCU/RF
    const hwLockedIds = [
      "btn-arm", "btn-disarm", "btn-takeoff", "btn-land",
      "btn-auto", "btn-guided", "btn-loiter", "btn-rtl",
      "btn-start-mission", "btn-drop-payload", "btn-reboot-fcu",
      "btn-plan-write", "btn-plan-write-fast",
      "btn-config-write", "btn-config-write-pids",
      "btn-accel-next-step", "btn-compass-start", "btn-compass-done",
      "btn-radio-start-calib", "btn-esc-unlock", "btn-save-flight-modes",
    ];
    hwLockedIds.forEach(id => {
      const el = document.getElementById(id);
      if (!el) return;
      const alwaysNoHwWrite = (id === "btn-config-write" || id === "btn-config-write-pids") && !this.hardwareAvailable;
      const sitlReadOnlyFlight = (
        (this.telemetrySource === "EXTERNAL_SITL" || this.telemetrySource === "MOCK_ROS_INTERFACE")
        && [
          "btn-arm", "btn-disarm", "btn-takeoff", "btn-land",
          "btn-auto", "btn-guided", "btn-loiter", "btn-rtl",
          "btn-plan-write", "btn-plan-write-fast",
          "btn-drop-payload", "btn-reboot-fcu",
        ].includes(id)
      );
      if (locked || alwaysNoHwWrite || sitlReadOnlyFlight) {
        el.disabled = true;
        el.style.opacity = "0.45";
        el.style.cursor = "not-allowed";
        el.title = sitlReadOnlyFlight
          ? `Disabled: ${this.telemetrySource} receiver is strictly read-only`
          : "Disabled: Physical Pixhawk 6C / SiK RF hardware unavailable";
      } else if (id !== "btn-esc-unlock") {
        el.disabled = false;
        el.style.opacity = "1.0";
        el.style.cursor = "pointer";
      }
    });

    // Simulation-only triggers are always disabled in HARDWARE profile
    ["btn-sim-survivor", "btn-sim-start", "btn-sim-reset", "btn-sim-inject-victim"].forEach(id => {
      const el = document.getElementById(id);
      if (!el) return;
      el.disabled = isHwProfile;
      el.style.opacity = isHwProfile ? "0.40" : "1.0";
      el.style.cursor = isHwProfile ? "not-allowed" : "pointer";
    });
    if (this.btnAbort) {
      // Safety abort / emergency stop ALWAYS stays enabled regardless of locks
      this.btnAbort.disabled = false;
      this.btnAbort.style.opacity = "1.0";
      this.btnAbort.style.cursor = "pointer";
    }
    const compLockedIds = [
      "btn-plan-write", "btn-plan-write-fast", "btn-plan-add-below",
      "btn-plan-survey-modal", "btn-plan-polygon", "btn-plan-clear",
      "btn-sim-survivor", "btn-drop-payload", "btn-config-apply-local",
      "btn-reset", "btn-set-speed", "btn-set-alt",
    ];
    compLockedIds.forEach(id => {
      const el = document.getElementById(id);
      if (!el) return;
      if (this.competitionLocked) {
        el.disabled = true;
        el.style.opacity = "0.40";
        el.style.cursor = "not-allowed";
        el.title = "Blocked in COMPETITION mode after mission start (Rulebook v2.2 Sec 8.28)";
      }
    });
  }

  setCompetitionStatus(comp) {
    if (!comp || typeof comp !== "object") return;
    this.operationMode = String(comp.operation_mode || "TRAINING_EVAL").toUpperCase();
    this.competitionLocked = Boolean(comp.controls_locked);
    if (comp.grid_config) this.setPlanGridConfig(comp.grid_config);

    const modeSel = document.getElementById("select-competition-mode");
    if (modeSel && modeSel.value !== this.operationMode) {
      modeSel.value = this.operationMode;
    }
    if (modeSel) {
      modeSel.disabled = Boolean(comp.mission_active);
    }

    const lockBadge = document.getElementById("comp-lock-badge");
    if (lockBadge) {
      if (this.operationMode === "COMPETITION") {
        lockBadge.textContent = this.competitionLocked ? "COMP LOCKED" : "COMPETITION";
        lockBadge.className = this.competitionLocked ? "tag-error" : "tag-ok";
      } else {
        lockBadge.textContent = "TRAINING";
        lockBadge.className = "tag-unverified";
      }
    }

    this.planReferenceArena = (this.operationMode !== "COMPETITION" && comp.reference_arena && typeof comp.reference_arena === "object")
      ? comp.reference_arena
      : null;
    if (this.operationMode !== "COMPETITION" && comp.reference_maze_available && !this.planReferenceArena && typeof window.fetch === "function") {
      fetch("/api/competition/status?include_reference=true")
        .then(r => r.ok ? r.json() : null)
        .then(d => {
          if (d && d.operation_mode !== "COMPETITION" && d.reference_arena) {
            this.planReferenceArena = d.reference_arena;
            this._renderPlanMap();
          }
        })
        .catch(() => {});
    }

    const refLbl = document.getElementById("lbl-ref-maze-toggle");
    const refChk = document.getElementById("chk-ref-maze-overlay");
    if (refChk) {
      const allowRef = this.operationMode !== "COMPETITION" && Boolean(comp.reference_maze_available);
      refChk.disabled = !allowRef;
      if (!allowRef) refChk.checked = false;
      if (refLbl) refLbl.style.display = this.operationMode === "COMPETITION" ? "none" : "inline-flex";
    }
    this._renderPlanMap();

    const fmtSec = (secVal) => {
      const s = Math.max(0, Math.floor(Number(secVal || 0)));
      const m = Math.floor(s / 60);
      const r = s % 60;
      return `${String(m).padStart(2, "0")}:${String(r).padStart(2, "0")}`;
    };
    const tm = comp.timer || {};
    const setupEl = document.getElementById("timer-setup-clock");
    if (setupEl) setupEl.textContent = fmtSec(tm.setup_elapsed_s || 0);
    const flightEl = document.getElementById("timer-flight-clock");
    if (flightEl) flightEl.textContent = String(tm.flight_elapsed_str || "00:00");
    const fastEl = document.getElementById("timer-fast-clock");
    if (fastEl) {
      fastEl.textContent = tm.fast_bonus_eligible ? fmtSec(tm.fast_bonus_remaining_s || 900) : "EXPIRED";
    }

    const scoreEl = document.getElementById("comp-score-badge");
    if (scoreEl && comp.score) {
      const penNet = comp.penalties ? Number(comp.penalties.capped_penalty_marks || 0) : 0;
      scoreEl.textContent = `SCORE: ${comp.score.observable_net_marks ?? 0} / 600 (PEN: ${penNet})`;
    }
    const gridEl = document.getElementById("comp-grid-badge");
    if (gridEl && comp.competition_grid) {
      gridEl.textContent = `1m CELLS: ${comp.competition_grid.mapped_cells_count || 0}/${comp.competition_grid.total_cells || 225}`;
    }
    const camEl = document.getElementById("comp-camera-badge");
    if (camEl && comp.camera_status) {
      const cst = String(comp.camera_status.status || "UNCONFIRMED").toUpperCase();
      camEl.textContent = `CAM: ${cst}`;
      camEl.className = (cst === "LIVE" || cst === "SIMULATED") ? "tag-ok" : "tag-disconnected";
    }
    const evEl = document.getElementById("comp-evidence-badge");
    if (evEl) {
      evEl.textContent = comp.evidence_frozen ? "EVIDENCE: FROZEN" : "EVIDENCE: LIVE";
      evEl.className = comp.evidence_frozen ? "tag-sim" : "tag-pending";
    }
    this._updateHardwareCommandLocks();
  }
}

window.GCSControls = GCSControls;
