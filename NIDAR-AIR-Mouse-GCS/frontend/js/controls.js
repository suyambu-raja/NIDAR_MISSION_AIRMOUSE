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

    // Home Location State
    this.homeLat = 4.2501500;
    this.homeLon = 5.8998500;
    this.homeAsl = 0.00;

    // Waypoints for PLAN view with custom names
    this.waypoints = [
      { id: 1, name: "HOME", command: "TAKEOFF", p1: 0, p2: 0, p3: 0, p4: 0, lat: 4.2501500, lon: 5.8998500, alt: 2.5, frame: "Relative" },
      { id: 2, name: "WAYPOINT 1", command: "WAYPOINT", p1: 0, p2: 2, p3: 0, p4: 0, lat: 4.2503500, lon: 5.9001500, alt: 2.5, frame: "Relative" },
      { id: 3, name: "WAYPOINT 2", command: "WAYPOINT", p1: 0, p2: 2, p3: 0, p4: 0, lat: 4.2506500, lon: 5.9004500, alt: 2.5, frame: "Relative" },
      { id: 4, name: "WAYPOINT 3", command: "WAYPOINT", p1: 0, p2: 2, p3: 0, p4: 0, lat: 4.2509500, lon: 5.9008500, alt: 2.5, frame: "Relative" },
      { id: 5, name: "RETURN", command: "RETURN_TO_LAUNCH", p1: 0, p2: 0, p3: 0, p4: 0, lat: 4.2501500, lon: 5.8998500, alt: 2.5, frame: "Relative" }
    ];

    // Plan Interaction & Edit Mode State
    this.selectedWaypointIndex = 0;
    this.insertMode = "below"; // "below" or "above"
    this.surveyGrid = null; // Stores Auto Grid overlay configuration
    this.draggedWaypointIndex = null;
    this.planPanLat = 0;
    this.planPanLon = 0;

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
        this._renderPlanMap();
        this._renderPlanTable();
        this._syncEditPanel();
      }, 30);
    } else if (key === "data") {
      if (this.map) {
        setTimeout(() => this.map._resizeCanvas(), 50);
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
        this.ws.send("takeoff", { altitude: 2.5 });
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

    // 2C. Edit Mode Inspector Inputs
    const editName = document.getElementById("edit-wp-name");
    const editCmd = document.getElementById("edit-wp-command");
    const editLat = document.getElementById("edit-wp-lat");
    const editLon = document.getElementById("edit-wp-lon");
    const editAlt = document.getElementById("edit-wp-alt");
    const editFrame = document.getElementById("edit-wp-frame");

    const onInspectorChange = () => {
      const wp = this.waypoints[this.selectedWaypointIndex];
      if (!wp) return;
      if (editName) wp.name = editName.value.trim() || `WAYPOINT ${wp.id}`;
      if (editCmd) wp.command = editCmd.value;
      if (editLat && !isNaN(parseFloat(editLat.value))) wp.lat = parseFloat(editLat.value);
      if (editLon && !isNaN(parseFloat(editLon.value))) wp.lon = parseFloat(editLon.value);
      if (editAlt && !isNaN(parseFloat(editAlt.value))) wp.alt = parseFloat(editAlt.value);
      if (editFrame) wp.frame = editFrame.value;

      this._renderPlanTable();
      this._renderPlanMap();
    };

    [editName, editCmd, editLat, editLon, editAlt, editFrame].forEach(el => {
      if (el) {
        el.addEventListener("input", onInspectorChange);
        el.addEventListener("change", onInspectorChange);
      }
    });

    // Inspector Action Buttons
    const btnEditAbove = document.getElementById("btn-edit-add-above");
    const btnEditBelow = document.getElementById("btn-edit-add-below");
    const btnEditDelete = document.getElementById("btn-edit-delete-wp");

    if (btnEditAbove) {
      btnEditAbove.addEventListener("click", () => this.addWaypoint("above"));
    }
    if (btnEditBelow) {
      btnEditBelow.addEventListener("click", () => this.addWaypoint("below"));
    }
    if (btnEditDelete) {
      btnEditDelete.addEventListener("click", () => {
        if (this.selectedWaypointIndex !== null) {
          this.deleteWaypoint(this.selectedWaypointIndex);
        }
      });
    }

    // 2D. FCU Communication (Write / Read / Save / Load)
    if (writeBtn) {
      writeBtn.addEventListener("click", () => {
        this.ws.send("write_waypoints", { waypoints: this.waypoints });
        alert(`✅ [TEAM HANTRAMANAV GCS] Transmitted ${this.waypoints.length} Waypoints to FCU.`);
      });
    }

    if (readBtn) {
      readBtn.addEventListener("click", () => {
        this.ws.send("read_waypoints");
        alert("📡 [TEAM HANTRAMANAV GCS] Reading Waypoints from MAVLink FCU...");
      });
    }

    if (saveBtn) {
      saveBtn.addEventListener("click", () => {
        const payload = {
          home: { lat: this.homeLat, lon: this.homeLon, asl: this.homeAsl },
          waypoints: this.waypoints
        };
        const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(payload, null, 2));
        const a = document.createElement("a");
        a.href = dataStr;
        a.download = "TEAM_HANTRAMANAV_MISSION.waypoints";
        a.click();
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
          const reader = new FileReader();
          reader.onload = (event) => {
            try {
              const loaded = JSON.parse(event.target.result);
              if (Array.isArray(loaded)) {
                this.loadWaypoints(loaded);
                alert(`📁 Loaded ${loaded.length} waypoints successfully.`);
              } else if (loaded && loaded.waypoints) {
                if (loaded.home) {
                  this.setHomeLocation(loaded.home.lat, loaded.home.lon, loaded.home.asl);
                }
                this.loadWaypoints(loaded.waypoints);
                alert(`📁 Loaded mission with ${loaded.waypoints.length} waypoints.`);
              }
            } catch (err) {
              alert("Error parsing waypoint file: " + err.message);
            }
          };
          reader.readAsText(file);
        };
        input.click();
      });
    }

    if (writeFastBtn) {
      writeFastBtn.addEventListener("click", () => {
        this.ws.send("write_waypoints", { waypoints: this.waypoints });
        alert(`⚡ [TEAM HANTRAMANAV GCS] Fast Write: ${this.waypoints.length} Waypoints sent directly to FCU.`);
      });
    }

    // 2E. HOME Button & Navigation
    if (homeBtn) {
      homeBtn.addEventListener("click", () => {
        this.navigateToHomeLocation();
      });
    }

    // 2F. Interactive Plan Canvas Mouse Events (Selection, Dragging, Adding)
    const planCanvas = document.getElementById("plan-canvas");
    if (planCanvas) {
      planCanvas.addEventListener("mousedown", (e) => {
        const rect = planCanvas.getBoundingClientRect();
        const mouseX = e.clientX - rect.left;
        const mouseY = e.clientY - rect.top;

        // Check if user clicked on any existing waypoint marker
        const hitIdx = this._findWaypointAtPixel(mouseX, mouseY, planCanvas);
        if (hitIdx !== -1) {
          this.selectWaypoint(hitIdx);
          this.draggedWaypointIndex = hitIdx;
          return;
        }

        // Check if user clicked on Home marker
        if (this._isHomeAtPixel(mouseX, mouseY, planCanvas)) {
          alert(`🏠 [HOME LOCATION]\nLat: ${this.homeLat.toFixed(7)}\nLon: ${this.homeLon.toFixed(7)}\nAltitude: ${this.homeAsl}m`);
          return;
        }

        // Otherwise: Add a new waypoint at the clicked canvas coordinate
        const coord = this._pixelToCoord(mouseX, mouseY, planCanvas);
        const defAlt = parseFloat(document.getElementById("plan-default-alt")?.value || 2.5);
        const newId = this.waypoints.length + 1;

        this.waypoints.push({
          id: newId,
          name: `WAYPOINT ${newId}`,
          command: "WAYPOINT",
          p1: 0, p2: 2, p3: 0, p4: 0,
          lat: Number(coord.lat.toFixed(7)),
          lon: Number(coord.lon.toFixed(7)),
          alt: defAlt,
          frame: "Relative"
        });

        this.selectWaypoint(this.waypoints.length - 1);
        this._renderPlanTable();
        this._renderPlanMap();
      });

      planCanvas.addEventListener("mousemove", (e) => {
        if (this.draggedWaypointIndex === null) return;
        const rect = planCanvas.getBoundingClientRect();
        const mouseX = e.clientX - rect.left;
        const mouseY = e.clientY - rect.top;

        const coord = this._pixelToCoord(mouseX, mouseY, planCanvas);
        const wp = this.waypoints[this.draggedWaypointIndex];
        if (wp) {
          wp.lat = Number(coord.lat.toFixed(7));
          wp.lon = Number(coord.lon.toFixed(7));
          this._syncEditPanel();
          this._renderPlanTable();
          this._renderPlanMap();
        }
      });

      window.addEventListener("mouseup", () => {
        this.draggedWaypointIndex = null;
      });
    }

    // Home input field changes
    const homeLatEl = document.getElementById("home-lat");
    const homeLonEl = document.getElementById("home-lon");
    const homeAslEl = document.getElementById("home-asl");
    const updateHome = () => {
      const lat = parseFloat(homeLatEl?.value);
      const lon = parseFloat(homeLonEl?.value);
      const asl = parseFloat(homeAslEl?.value || 0.0);
      if (!isNaN(lat) && !isNaN(lon)) {
        this.homeLat = lat;
        this.homeLon = lon;
        this.homeAsl = asl;
        this._renderPlanMap();
      }
    };
    [homeLatEl, homeLonEl, homeAslEl].forEach(el => el && el.addEventListener("change", updateHome));
  }

  /* ========================================================================
     3. CONTEXTUAL ADD BELOW / ADD ABOVE LOGIC
     ======================================================================== */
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
    const defAlt = parseFloat(document.getElementById("plan-default-alt")?.value || 2.5);
    const selIdx = (this.selectedWaypointIndex !== null && this.selectedWaypointIndex >= 0 && this.selectedWaypointIndex < this.waypoints.length)
      ? this.selectedWaypointIndex
      : (this.waypoints.length > 0 ? this.waypoints.length - 1 : 0);

    const refWp = this.waypoints[selIdx] || { lat: this.homeLat, lon: this.homeLon, alt: defAlt };
    const insertIdx = (direction === "above") ? selIdx : selIdx + 1;

    // Geographic offset for newly inserted waypoint
    const offsetLat = (direction === "above") ? -0.00020 : 0.00020;
    const offsetLon = (direction === "above") ? -0.00020 : 0.00020;
    const newLat = Number((refWp.lat + offsetLat).toFixed(7));
    const newLon = Number((refWp.lon + offsetLon).toFixed(7));

    const newWp = {
      id: insertIdx + 1,
      name: `WAYPOINT ${insertIdx + 1}`,
      command: "WAYPOINT",
      p1: 0, p2: 2, p3: 0, p4: 0,
      lat: newLat,
      lon: newLon,
      alt: defAlt,
      frame: "Relative"
    };

    // Splice into sequence
    this.waypoints.splice(insertIdx, 0, newWp);
    // Re-index internal IDs while preserving custom names
    this.waypoints.forEach((w, i) => w.id = i + 1);

    this.selectWaypoint(insertIdx);
    this._renderPlanTable();
    this._renderPlanMap();
  }

  selectWaypoint(idx) {
    if (idx < 0 || idx >= this.waypoints.length) return;
    this.selectedWaypointIndex = idx;
    this._syncEditPanel();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  deleteWaypoint(idx) {
    if (this.waypoints.length <= 1) {
      alert("Mission must contain at least one waypoint.");
      return;
    }
    this.waypoints.splice(idx, 1);
    this.waypoints.forEach((w, i) => w.id = i + 1);

    if (this.selectedWaypointIndex >= this.waypoints.length) {
      this.selectedWaypointIndex = this.waypoints.length - 1;
    }
    this._syncEditPanel();
    this._renderPlanTable();
    this._renderPlanMap();
  }

  _syncEditPanel() {
    const wp = this.waypoints[this.selectedWaypointIndex];
    if (!wp) return;

    const titleEl = document.getElementById("edit-selected-title");
    const nameEl = document.getElementById("edit-wp-name");
    const cmdEl = document.getElementById("edit-wp-command");
    const latEl = document.getElementById("edit-wp-lat");
    const lonEl = document.getElementById("edit-wp-lon");
    const altEl = document.getElementById("edit-wp-alt");
    const frameEl = document.getElementById("edit-wp-frame");

    const displayName = wp.name || `WAYPOINT ${wp.id}`;
    if (titleEl) titleEl.textContent = `Selected: #${wp.id} [${displayName}]`;
    if (nameEl && document.activeElement !== nameEl) nameEl.value = displayName;
    if (cmdEl) cmdEl.value = wp.command;
    if (latEl && document.activeElement !== latEl) latEl.value = wp.lat.toFixed(7);
    if (lonEl && document.activeElement !== lonEl) lonEl.value = wp.lon.toFixed(7);
    if (altEl && document.activeElement !== altEl) altEl.value = wp.alt.toFixed(1);
    if (frameEl) frameEl.value = wp.frame;

    // Refresh button label according to current insert mode
    this.setInsertMode(this.insertMode);
  }

  /* ========================================================================
     4. HOME NAVIGATION & CENTERING
     ======================================================================== */
  navigateToHomeLocation() {
    const latVal = document.getElementById("home-lat")?.value?.trim();
    const lonVal = document.getElementById("home-lon")?.value?.trim();
    const lat = parseFloat(latVal);
    const lon = parseFloat(lonVal);

    if (!latVal || !lonVal || isNaN(lat) || isNaN(lon)) {
      alert("⚠️ Home position has not yet been configured.\nPlease set Home Latitude and Longitude in the sidebar.");
      return;
    }

    this.homeLat = lat;
    this.homeLon = lon;
    this.planPanLat = 0;
    this.planPanLon = 0;

    // Center and highlight
    this._renderPlanMap();
    alert(`🏠 [TEAM HANTRAMANAV GCS]\nPlan Map centered on HOME position:\nLat: ${this.homeLat.toFixed(7)}\nLon: ${this.homeLon.toFixed(7)}`);
  }

  setHomeLocation(lat, lon, asl = 0.0) {
    this.homeLat = Number(lat);
    this.homeLon = Number(lon);
    this.homeAsl = Number(asl);
    const latEl = document.getElementById("home-lat");
    const lonEl = document.getElementById("home-lon");
    const aslEl = document.getElementById("home-asl");
    if (latEl) latEl.value = this.homeLat.toFixed(7);
    if (lonEl) lonEl.value = this.homeLon.toFixed(7);
    if (aslEl) aslEl.value = this.homeAsl.toFixed(2);
    this._renderPlanMap();
  }

  /* ========================================================================
     5. TABLE RENDERING WITH INLINE NAME EDITING
     ======================================================================== */
  _renderPlanTable() {
    const tbody = document.getElementById("plan-wp-tbody");
    if (!tbody) return;

    tbody.innerHTML = "";
    let totalDist = 0.0;

    this.waypoints.forEach((wp, idx) => {
      const isSelected = (idx === this.selectedWaypointIndex);
      const prevWp = (idx > 0) ? this.waypoints[idx - 1] : { lat: this.homeLat, lon: this.homeLon };

      // Calculate approximate metric distance between successive points
      const dLat = (wp.lat - prevWp.lat) * 111139.0;
      const dLon = (wp.lon - prevWp.lon) * 111139.0 * Math.cos((wp.lat * Math.PI) / 180.0);
      const legDist = Math.hypot(dLat, dLon);
      totalDist += legDist;

      const displayName = wp.name || `WP ${wp.id}`;
      const tr = document.createElement("tr");
      if (isSelected) {
        tr.className = "selected-wp-row";
      }

      tr.innerHTML = `
        <td><b>${wp.id}</b></td>
        <td>
          <input type="text" class="plan-wp-name-input" value="${displayName}" data-idx="${idx}" title="Click to rename waypoint">
        </td>
        <td><span style="color:#60a5fa; font-weight:bold;">${wp.command}</span></td>
        <td>${wp.p1}</td>
        <td>${wp.p2}</td>
        <td>${wp.p3}</td>
        <td>${wp.p4}</td>
        <td>${wp.lat.toFixed(7)}</td>
        <td>${wp.lon.toFixed(7)}</td>
        <td style="color:#a7f3d0; font-weight:bold;">${wp.alt.toFixed(1)}</td>
        <td>${wp.frame}</td>
        <td style="white-space:nowrap;">
          <button class="mp-mini-btn" style="color:#38bdf8; margin-right:3px;" title="Select and Edit Waypoint" onclick="event.stopPropagation(); window._gcsControls.selectWaypoint(${idx})">✎</button>
          <button class="mp-mini-btn" style="color:#ef4444;" title="Delete Waypoint" onclick="event.stopPropagation(); window._gcsControls.deleteWaypoint(${idx})">✕</button>
        </td>
        <td>0.0</td>
        <td>0.0°</td>
        <td>${legDist.toFixed(1)}m</td>
        <td>045°</td>
      `;

      // Click row to select
      tr.addEventListener("click", () => {
        this.selectWaypoint(idx);
      });

      // Inline Name Input
      const nameInput = tr.querySelector(".plan-wp-name-input");
      if (nameInput) {
        nameInput.addEventListener("click", (e) => e.stopPropagation());
        nameInput.addEventListener("input", (e) => {
          wp.name = e.target.value.trim() || `WAYPOINT ${wp.id}`;
          this._syncEditPanel();
          this._renderPlanMap();
        });
      }

      tbody.appendChild(tr);
    });

    const distElem = document.getElementById("plan-total-dist");
    if (distElem) distElem.textContent = `${(totalDist / 1000).toFixed(4)} km`;
  }

  /* ========================================================================
     6. PLAN CANVAS RENDERING — SOLID WHITE PATH & DYNAMIC PROJECTION
     ======================================================================== */
  _renderPlanMap() {
    const canvas = document.getElementById("plan-canvas");
    if (!canvas) return;

    const parent = canvas.parentElement;
    if (parent) {
      canvas.width = parent.clientWidth;
      canvas.height = Math.max(300, parent.clientHeight - 220);
    }

    const ctx = canvas.getContext("2d");
    const W = canvas.width;
    const H = canvas.height;

    ctx.clearRect(0, 0, W, H);

    // 6A. Satellite Ocean & Coastline Backdrop
    const bgGrad = ctx.createLinearGradient(0, 0, W, H);
    bgGrad.addColorStop(0, "#081729");
    bgGrad.addColorStop(0.5, "#0e2947");
    bgGrad.addColorStop(1, "#14375e");
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, W, H);

    // Sahara Landmass on the right
    ctx.fillStyle = "#8a6642";
    ctx.beginPath();
    ctx.moveTo(W * 0.45, 0);
    ctx.lineTo(W, 0);
    ctx.lineTo(W, H);
    ctx.lineTo(W * 0.65, H);
    ctx.bezierCurveTo(W * 0.55, H * 0.7, W * 0.4, H * 0.5, W * 0.45, 0);
    ctx.fill();

    // Golden Desert Dunes
    ctx.fillStyle = "#c18c50";
    ctx.beginPath();
    ctx.moveTo(W * 0.48, 0);
    ctx.lineTo(W, 0);
    ctx.lineTo(W, H * 0.45);
    ctx.bezierCurveTo(W * 0.75, H * 0.35, W * 0.52, H * 0.25, W * 0.48, 0);
    ctx.fill();

    // Graticule grid
    ctx.strokeStyle = "rgba(255, 255, 255, 0.08)";
    ctx.lineWidth = 1;
    for (let x = 0; x < W; x += 100) {
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
    }
    for (let y = 0; y < H; y += 100) {
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
    }

    // 6B. Projection Calculation
    const proj = this._getProjection(W, H);
    const coordToPx = (lat, lon) => {
      const px = W / 2 + (lon - proj.centerLon) * proj.scaleX;
      const py = H / 2 - (lat - proj.centerLat) * proj.scaleY;
      return { x: px, y: py };
    };

    // 6C. Auto Grid Survey Overlay
    if (this.surveyGrid && this.surveyGrid.active) {
      this._drawSurveyGridOverlay(ctx, coordToPx);
    }

    // 6D. Planned Path: SOLID CONTINUOUS WHITE LINE
    const homePx = coordToPx(this.homeLat, this.homeLon);
    const pts = this.waypoints.map(wp => ({
      x: coordToPx(wp.lat, wp.lon).x,
      y: coordToPx(wp.lat, wp.lon).y,
      wp: wp
    }));

    if (pts.length > 0) {
      ctx.save();
      // Step 1: Dark casing outline behind white stroke for high contrast
      ctx.strokeStyle = "rgba(0, 0, 0, 0.75)";
      ctx.lineWidth = 5.5;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.moveTo(homePx.x, homePx.y);
      pts.forEach(p => ctx.lineTo(p.x, p.y));
      ctx.stroke();

      // Step 2: Continuous SOLID WHITE LINE
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 3.2;
      ctx.shadowColor = "rgba(255, 255, 255, 0.6)";
      ctx.shadowBlur = 4;
      ctx.beginPath();
      ctx.moveTo(homePx.x, homePx.y);
      pts.forEach(p => ctx.lineTo(p.x, p.y));
      ctx.stroke();
      ctx.restore();
    }

    // 6E. Draw HOME Marker Pin
    ctx.save();
    ctx.fillStyle = "#f59e0b";
    ctx.beginPath();
    ctx.arc(homePx.x, homePx.y, 10, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2.5;
    ctx.stroke();

    ctx.fillStyle = "#000000";
    ctx.font = "bold 11px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("H", homePx.x, homePx.y);

    // HOME Badge
    ctx.fillStyle = "rgba(0, 0, 0, 0.8)";
    ctx.fillRect(homePx.x - 24, homePx.y - 28, 48, 16);
    ctx.strokeStyle = "#f59e0b";
    ctx.lineWidth = 1;
    ctx.strokeRect(homePx.x - 24, homePx.y - 28, 48, 16);
    ctx.fillStyle = "#fbbf24";
    ctx.font = "bold 9.5px 'Segoe UI', sans-serif";
    ctx.fillText("🏠 HOME", homePx.x, homePx.y - 20);
    ctx.restore();

    // 6F. Draw Waypoint Marker Pins with Custom Names
    pts.forEach((p, idx) => {
      const isSelected = (idx === this.selectedWaypointIndex);
      const wp = p.wp;
      const displayName = wp.name || `WP ${wp.id}`;

      ctx.save();
      // Selection Glow Ring
      if (isSelected) {
        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.arc(p.x, p.y, 14, 0, Math.PI * 2);
        ctx.stroke();
      }

      // Pin Body
      ctx.fillStyle = isSelected ? "#0284c7" : "#22c55e";
      ctx.beginPath();
      ctx.arc(p.x, p.y, 9, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 2;
      ctx.stroke();

      // Waypoint ID Number inside pin
      ctx.fillStyle = "#ffffff";
      ctx.font = "bold 10px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(wp.id), p.x, p.y);

      // Waypoint Name & Command Badge Above Pin
      const tagText = `${displayName}`;
      ctx.font = "bold 10px 'Segoe UI', Arial, sans-serif";
      const textMetrics = ctx.measureText(tagText);
      const tagW = Math.max(40, textMetrics.width + 12);
      const tagH = 16;
      const tagX = p.x - tagW / 2;
      const tagY = p.y - 30;

      ctx.fillStyle = isSelected ? "rgba(2, 132, 199, 0.9)" : "rgba(15, 23, 42, 0.85)";
      ctx.fillRect(tagX, tagY, tagW, tagH);
      ctx.strokeStyle = isSelected ? "#38bdf8" : "rgba(255, 255, 255, 0.25)";
      ctx.lineWidth = 1;
      ctx.strokeRect(tagX, tagY, tagW, tagH);

      ctx.fillStyle = isSelected ? "#ffffff" : "#facc15";
      ctx.fillText(tagText, p.x, tagY + 11);
      ctx.restore();
    });
  }

  _drawSurveyGridOverlay(ctx, coordToPx) {
    if (!this.surveyGrid) return;
    const { width, height, originLat, originLon } = this.surveyGrid;
    const minLat = originLat || this.homeLat;
    const minLon = originLon || this.homeLon;
    const maxLat = minLat + (height * 0.00008);
    const maxLon = minLon + (width * 0.00008);

    const p1 = coordToPx(minLat, minLon);
    const p2 = coordToPx(minLat, maxLon);
    const p3 = coordToPx(maxLat, maxLon);
    const p4 = coordToPx(maxLat, minLon);

    ctx.save();
    // Shaded boundary area
    ctx.fillStyle = "rgba(101, 163, 13, 0.12)";
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.lineTo(p3.x, p3.y);
    ctx.lineTo(p4.x, p4.y);
    ctx.closePath();
    ctx.fill();

    // Dashed border
    ctx.strokeStyle = "#84cc16";
    ctx.lineWidth = 1.8;
    ctx.setLineDash([6, 4]);
    ctx.stroke();
    ctx.setLineDash([]);

    // Grid Tag
    ctx.fillStyle = "#84cc16";
    ctx.font = "bold 10px Consolas, monospace";
    ctx.fillText(`⚡ AUTO GRID: ${width}m x ${height}m`, p1.x + 8, Math.min(p1.y, p3.y) + 16);
    ctx.restore();
  }

  /* ========================================================================
     7. COORDINATE PROJECTION HELPERS
     ======================================================================== */
  _getProjection(W, H) {
    let minLat = this.homeLat;
    let maxLat = this.homeLat;
    let minLon = this.homeLon;
    let maxLon = this.homeLon;

    this.waypoints.forEach(wp => {
      minLat = Math.min(minLat, wp.lat);
      maxLat = Math.max(maxLat, wp.lat);
      minLon = Math.min(minLon, wp.lon);
      maxLon = Math.max(maxLon, wp.lon);
    });

    if (this.surveyGrid && this.surveyGrid.active) {
      const gH = (this.surveyGrid.height || 20) * 0.00008;
      const gW = (this.surveyGrid.width || 20) * 0.00008;
      maxLat = Math.max(maxLat, minLat + gH);
      maxLon = Math.max(maxLon, minLon + gW);
    }

    const spanLat = Math.max(0.0012, (maxLat - minLat) * 1.5);
    const spanLon = Math.max(0.0012, (maxLon - minLon) * 1.5);

    const centerLat = (minLat + maxLat) / 2 + this.planPanLat;
    const centerLon = (minLon + maxLon) / 2 + this.planPanLon;

    const scaleX = (W * 0.8) / spanLon;
    const scaleY = (H * 0.8) / spanLat;

    return { centerLat, centerLon, scaleX, scaleY };
  }

  _pixelToCoord(px, py, canvas) {
    const W = canvas.width;
    const H = canvas.height;
    const proj = this._getProjection(W, H);

    const lon = proj.centerLon + (px - W / 2) / proj.scaleX;
    const lat = proj.centerLat - (py - H / 2) / proj.scaleY;
    return { lat, lon };
  }

  _findWaypointAtPixel(px, py, canvas) {
    const W = canvas.width;
    const H = canvas.height;
    const proj = this._getProjection(W, H);

    for (let i = 0; i < this.waypoints.length; i++) {
      const wp = this.waypoints[i];
      const cx = W / 2 + (wp.lon - proj.centerLon) * proj.scaleX;
      const cy = H / 2 - (wp.lat - proj.centerLat) * proj.scaleY;
      const dist = Math.hypot(px - cx, py - cy);
      if (dist <= 14) return i;
    }
    return -1;
  }

  _isHomeAtPixel(px, py, canvas) {
    const W = canvas.width;
    const H = canvas.height;
    const proj = this._getProjection(W, H);
    const cx = W / 2 + (this.homeLon - proj.centerLon) * proj.scaleX;
    const cy = H / 2 - (this.homeLat - proj.centerLat) * proj.scaleY;
    return Math.hypot(px - cx, py - cy) <= 14;
  }

  /* ========================================================================
     8. AUTO GRID INTEGRATION
     ======================================================================== */
  applySurveyGrid(newWaypoints, gridConfig, replaceCurrent = true) {
    if (!Array.isArray(newWaypoints) || newWaypoints.length === 0) return;

    if (replaceCurrent) {
      this.waypoints = newWaypoints;
    } else {
      // Append without duplicate IDs
      const startId = this.waypoints.length + 1;
      newWaypoints.forEach((wp, i) => {
        wp.id = startId + i;
        this.waypoints.push(wp);
      });
    }

    this.waypoints.forEach((w, i) => w.id = i + 1);
    this.surveyGrid = {
      active: true,
      width: gridConfig.width || 20,
      height: gridConfig.height || 20,
      spacing: gridConfig.spacing || 3,
      originLat: this.homeLat,
      originLon: this.homeLon
    };

    this.selectedWaypointIndex = 0;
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
      this.waypoints = wps.map((wp, idx) => ({
        id: idx + 1,
        name: wp.name || `WAYPOINT ${idx + 1}`,
        command: wp.command || "WAYPOINT",
        p1: wp.p1 || 0,
        p2: wp.p2 || 2,
        p3: wp.p3 || 0,
        p4: wp.p4 || 0,
        lat: Number(wp.lat || (this.homeLat + 0.0001 * idx)),
        lon: Number(wp.lon || (this.homeLon + 0.0001 * idx)),
        alt: Number(wp.alt || 2.5),
        frame: wp.frame || "Relative"
      }));

      this.selectedWaypointIndex = 0;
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

    const checkSafety = () => {
      const isSafe = !!(chkProps?.checked && chkPower?.checked);
      if (btnUnlock) {
        btnUnlock.disabled = !isSafe;
        btnUnlock.style.opacity = isSafe ? "1.0" : "0.6";
        btnUnlock.style.cursor = isSafe ? "pointer" : "not-allowed";
        if (isSafe) {
          btnUnlock.textContent = "🔓 Unlock ESC Calibration";
          if (msgEl) msgEl.textContent = "Safety verified! Click 'Unlock ESC Calibration' to arm endpoint mode.";
        } else {
          btnUnlock.textContent = "🔒 Unlock Calibration";
          if (msgEl) msgEl.textContent = "Check both safety confirmation boxes to unlock.";
        }
      }
    };

    if (chkProps) chkProps.addEventListener("change", checkSafety);
    if (chkPower) chkPower.addEventListener("change", checkSafety);

    if (btnUnlock) {
      btnUnlock.addEventListener("click", () => {
        if (!chkProps?.checked || !chkPower?.checked) return;
        btnUnlock.classList.add("hidden");
        if (btnStart) btnStart.classList.remove("hidden");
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

        // Send safe MAVLink command via centralized backend WebSocket
        this.ws.send("calibrate_esc", { confirm_props_removed: true });
      });
    }

    if (btnAbort) {
      btnAbort.addEventListener("click", () => {
        this.ws.send("disarm");
        if (chkProps) chkProps.checked = false;
        if (chkPower) chkPower.checked = false;
        if (btnUnlock) {
          btnUnlock.classList.remove("hidden");
          btnUnlock.disabled = true;
          btnUnlock.textContent = "🔒 Unlock Calibration";
        }
        if (btnStart) { btnStart.classList.add("hidden"); btnStart.disabled = false; btnStart.textContent = "⚡ Start ESC Calibration"; }
        if (btnAbort) btnAbort.classList.add("hidden");
        if (statusBadge) {
          statusBadge.textContent = "STANDBY";
          statusBadge.style.color = "#f39c12";
          statusBadge.style.borderColor = "#f39c12";
        }
        if (msgEl) msgEl.textContent = "ESC calibration aborted. System in safe standby.";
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
        statusBadge.textContent = "SUCCESS (CALIBRATED)";
        statusBadge.style.color = "#22c55e";
        statusBadge.style.borderColor = "#22c55e";
      }
      if (btnStart) {
        btnStart.textContent = "✅ Calibration Complete";
        btnStart.disabled = true;
      }
      alert("✅ [TEAM HANTRAMANAV GCS] ESC Calibration Succeeded!\nAll 4 motor ESC endpoints memorized (1000 µs – 2000 µs).");
    } else if (data.status === "error") {
      if (statusBadge) {
        statusBadge.textContent = "ERROR / BLOCKED";
        statusBadge.style.color = "#ef4444";
        statusBadge.style.borderColor = "#ef4444";
      }
      alert(`⚠️ ESC Calibration Error: ${data.error || 'Failed'}`);
    }
  }

  /* ========================================================================
     10. CONFIG & SIMULATION VIEWS
     ======================================================================== */
  _bindConfigView() {
    const refreshBtn = document.querySelector("#view-config .config-param-actions button:nth-child(1)");
    const writeBtn = document.querySelector("#view-config .config-param-actions button:nth-child(2)");
    const saveBtn = document.querySelector("#view-config .config-param-actions button:nth-child(3)");

    if (refreshBtn) {
      refreshBtn.addEventListener("click", () => {
        this.ws.send("get_parameters");
      });
    }
    if (writeBtn) {
      writeBtn.addEventListener("click", () => {
        this.ws.send("set_parameters", {
          parameters: {
            EK3_SRC1_POSXY: 3,
            EK3_SRC1_VELXY: 5,
            FS_THR_ENABLE: 1,
            FS_BATT_VOLT: 14.8,
            WPNAV_SPEED: 70
          }
        });
        alert("✅ [TEAM HANTRAMANAV GCS] Parameters written to FCU EEPROM.");
      });
    }
    if (saveBtn) {
      saveBtn.addEventListener("click", () => {
        const params = {
          EK3_SRC1_POSXY: 3,
          EK3_SRC1_VELXY: 5,
          FS_THR_ENABLE: 1,
          FS_BATT_VOLT: 14.8,
          WPNAV_SPEED: 70
        };
        const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(params, null, 2));
        const a = document.createElement("a");
        a.href = dataStr;
        a.download = "TEAM_HANTRAMANAV_PARAMS.param";
        a.click();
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
        alert("🎮 [TEAM HANTRAMANAV GCS] Launching Indoor SITL Copter in 20m x 20m arena!");
      });
    }
    if (simReset) {
      simReset.addEventListener("click", () => {
        this.ws.send("reset");
        alert("🔄 [TEAM HANTRAMANAV GCS] SITL Arena reset to initial staging coordinates.");
      });
    }
    if (simVictim) {
      simVictim.addEventListener("click", () => {
        const rx = 2.0 + Math.random() * 16.0;
        const ry = 2.0 + Math.random() * 16.0;
        this.ws.send("simulate_survivor", { x: rx, y: ry, conf: 0.96 });
      });
    }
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
      "btn-accel-next-step", "btn-compass-start", "btn-compass-done",
      "btn-radio-start-calib", "btn-esc-unlock", "btn-save-flight-modes",
    ];
    hwLockedIds.forEach(id => {
      const el = document.getElementById(id);
      if (!el) return;
      if (locked) {
        el.disabled = true;
        el.style.opacity = "0.45";
        el.style.cursor = "not-allowed";
        el.title = "Disabled: Pixhawk 6C / SiK RF hardware disconnected";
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
  }
}

window.GCSControls = GCSControls;
