/**
 * TEAM HANTRAMANAV GCS — Advanced Mission Planner 1.3.8x Feature Pack.
 * 
 * Features:
 * 1. Web Speech API Voice Announcements (Mavlink Speech Callouts)
 * 2. Survey (Grid) Lawnmower Search Pattern Generator
 * 3. 6-Point Accelerometer Calibration Wizard
 * 4. Live 3D Magnetometer / Compass Calibration Sphere
 * 5. 8-Channel Live Radio Calibration with Animated PWM Bars
 * 6. 6-Position Flight Mode Switch Setup
 * 7. Searchable Parameter Table & Basic PID Tuning Deck
 * 8. Real-time Multi-Curve Telemetry Oscilloscope (Tuning Graph)
 * 9. Interactive Pre-Flight Inspection Checklist
 */

class MissionPlannerFeatureManager {
  constructor(wsClient) {
    this.ws = wsClient;
    this.voiceEnabled = true;
    this.calibStep = 0;
    this.compassCalibActive = false;
    this.compassSamples = 0;
    this.radioCalibActive = false;
    this.tuningData = [];
    this.tuningMaxPoints = 200;
    this.activeCategory = "standard";

    // Authoritative Hardware Baseline & NIDAR Config Parameters (synced with ConfigManager /api/config)
    this.activeConfigSnapshot = null;
    this.activeConfigParams = [];
    this.dirtyKeys = new Set();
    this._configApplyInFlight = false;
    this.parameters = [
      { name: "HW_COMPANION", val: "Raspberry Pi 5 8GB + AI HAT+ (Hailo-8L 13 TOPS)", unit: "-", desc: "Confirmed onboard AI compute baseline", cat: "standard", source_status: "ACTIVE_BASELINE", editable: false },
      { name: "HW_AUTOPILOT", val: "Holybro Pixhawk 6C + PM02", unit: "-", desc: "Flight controller hardware baseline (FCU EEPROM UNVERIFIED when disconnected)", cat: "standard", source_status: "UNVERIFIED", editable: false },
      { name: "BATT_TYPE", val: "6S 10000mAh LiPo", unit: "-", desc: "Confirmed battery chemistry & capacity", cat: "standard", source_status: "ACTIVE_CONFIG", editable: false },
      { name: "FS_BATT_WARN_V", val: "21.0", unit: "V", desc: "6S LiPo warning voltage threshold (3.5V/cell)", cat: "failsafe", source_status: "ACTIVE_CONFIG", config_key: "safety.battery_warning_percent", editable: true },
      { name: "FS_BATT_VOLT", val: "20.4", unit: "V", desc: "6S LiPo critical failsafe threshold triggering RTL (3.4V/cell)", cat: "failsafe", source_status: "UNVERIFIED", editable: true },
      { name: "BATT_CAPACITY", val: "10000", unit: "mAh", desc: "6S 10000mAh LiPo battery pack capacity", cat: "standard", source_status: "ACTIVE_CONFIG", editable: false },
      { name: "SIK_PORT_WIN", val: "COM3", unit: "-", desc: "Windows SiK RF 433 MHz serial port", cat: "standard", source_status: "ACTIVE_CONFIG", config_key: "communication.sik_port_windows", editable: true },
      { name: "SIK_PORT_LINUX", val: "/dev/ttyUSB0", unit: "-", desc: "Linux / Raspberry Pi SiK RF serial port", cat: "standard", source_status: "ACTIVE_CONFIG", config_key: "communication.sik_port_linux", editable: true },
      { name: "SIK_BAUD", val: "57600", unit: "bps", desc: "433 MHz 100mW SiK telemetry radio baud rate", cat: "standard", source_status: "ACTIVE_CONFIG", config_key: "communication.sik_baud", editable: true },
      { name: "ARENA_WIDTH_M", val: "15.0", unit: "m", desc: "Indoor mission arena X span (Rulebook v2.2 max 15m)", cat: "geofence", source_status: "ACTIVE_CONFIG", config_key: "map.grid_width_meters", editable: true },
      { name: "ARENA_HEIGHT_M", val: "15.0", unit: "m", desc: "Indoor mission arena Y span (Rulebook v2.2 max 15m)", cat: "geofence", source_status: "ACTIVE_CONFIG", config_key: "map.grid_height_meters", editable: true },
      { name: "GRID_CELL_SIZE_M", val: "1.0", unit: "m", desc: "Competition 1m grid cell size (aligned with ROS corridor_classifier)", cat: "geofence", source_status: "ACTIVE_CONFIG", config_key: "map.cell_size_meters", editable: true },
      { name: "DEFAULT_ALT_M", val: "1.25", unit: "m", desc: "Default indoor exploration altitude (within 8ft / 2.4384m ceiling)", cat: "standard", source_status: "ACTIVE_CONFIG", config_key: "mission.default_altitude_meters", editable: true },
      { name: "FENCE_MAXALT", val: "2.44", unit: "m", desc: "Indoor arena vertical clearance limit (8 ft = 2.4384m)", cat: "geofence", source_status: "ACTIVE_CONFIG", config_key: "safety.max_altitude_meters", editable: true },
      { name: "HLTH_STALE_SEC", val: "5.0", unit: "s", desc: "Hardware telemetry stale timeout threshold", cat: "advanced", source_status: "ACTIVE_CONFIG", config_key: "hardware_health.stale_timeout_sec", editable: true },
      { name: "SIM_SPEED_MULT", val: "1.0", unit: "x", desc: "SITL simulation speed multiplier", cat: "simulation", source_status: "SIMULATION_ONLY", config_key: "simulation.speed_multiplier", editable: true },
      { name: "SIM_NUM_SURV", val: "6", unit: "count", desc: "Max survivor targets in AirMouse v2.2 simulation arena", cat: "simulation", source_status: "SIMULATION_ONLY", config_key: "simulation.num_victims", editable: true },
      { name: "EK3_SRC1_POSXY", val: "3", unit: "-", desc: "FCU EKF3 position source (UNVERIFIED until Pixhawk connected)", cat: "advanced", source_status: "UNVERIFIED", editable: false },
      { name: "WPNAV_SPEED", val: "70", unit: "cm/s", desc: "Corridor autonomous velocity (UNVERIFIED until Pixhawk connected)", cat: "advanced", source_status: "UNVERIFIED", editable: false },
    ];
    this.activeConfigParams = JSON.parse(JSON.stringify(this.parameters));

    this._initSpeech();
    this._initTuningCanvas();
    this._initCompassSphere();
    this._initRadioCalibration();
    this._bindSurveyModal();
    this._bindSetupPanels();
    this._bindConfigTabs();
    this._bindPreflightChecklist();
    this._bindActionExtensions();
  }

  /* ========================================================================
     1. VOICE ANNOUNCEMENTS (SPEECH SYNTHESIS)
     ======================================================================== */
  _initSpeech() {
    this.synth = window.speechSynthesis || null;
    const voiceToggleBtn = document.getElementById("btn-voice-toggle");
    if (voiceToggleBtn) {
      voiceToggleBtn.addEventListener("click", () => {
        this.voiceEnabled = !this.voiceEnabled;
        voiceToggleBtn.textContent = this.voiceEnabled ? "🔊 Voice: ON" : "🔇 Voice: OFF";
        voiceToggleBtn.style.color = this.voiceEnabled ? "#39e75f" : "#9ca3af";
        this.speak(this.voiceEnabled ? "Voice callouts enabled" : "Voice callouts muted");
      });
    }
  }

  speak(text) {
    if (!this.voiceEnabled || !this.synth) return;
    try {
      this.synth.cancel(); // Don't queue up long speech delays
      const utter = new SpeechSynthesisUtterance(text);
      utter.rate = 1.05;
      utter.pitch = 1.0;
      utter.volume = 0.85;
      this.synth.speak(utter);
    } catch (e) {
      // Audio permission or unsupported browser
    }
  }

  /* ========================================================================
     2. SURVEY (GRID) AUTO WAYPOINT GENERATOR
     ======================================================================== */
  _bindSurveyModal() {
    const btnOpenSurvey = document.getElementById("btn-plan-survey-modal");
    const modal = document.getElementById("survey-modal");
    const btnCancel = document.getElementById("btn-survey-cancel");
    const btnClear = document.getElementById("btn-survey-clear");
    const btnGenerate = document.getElementById("btn-survey-generate");

    if (btnOpenSurvey && modal) {
      btnOpenSurvey.addEventListener("click", () => modal.classList.remove("hidden"));
    }
    if (btnCancel && modal) {
      btnCancel.addEventListener("click", () => modal.classList.add("hidden"));
    }
    if (btnClear) {
      btnClear.addEventListener("click", () => {
        if (window._gcsControls) {
          window._gcsControls.clearSurveyGrid();
        }
        if (modal) modal.classList.add("hidden");
        this.speak("Survey grid cleared");
      });
    }

    if (btnGenerate && modal) {
      btnGenerate.addEventListener("click", () => {
        const rawW = parseFloat(document.getElementById("survey-width")?.value || 20);
        const rawH = parseFloat(document.getElementById("survey-height")?.value || 20);
        const rawAlt = parseFloat(document.getElementById("survey-alt")?.value || 2.5);
        const rawSpacing = parseFloat(document.getElementById("survey-spacing")?.value || 3.0);
        const replaceCurrent = document.getElementById("survey-replace-mission")?.checked ?? true;

        const maxW = (window._gcsControls && window._gcsControls.arenaWidthM) ? window._gcsControls.arenaWidthM : 200.0;
        const maxH = (window._gcsControls && window._gcsControls.arenaHeightM) ? window._gcsControls.arenaHeightM : 200.0;
        const arenaW = Math.max(4.0, Math.min(maxW, Number.isFinite(rawW) ? rawW : 20.0));
        const arenaH = Math.max(4.0, Math.min(maxH, Number.isFinite(rawH) ? rawH : 20.0));
        const alt = Math.max(0.5, Math.min(20.0, Number.isFinite(rawAlt) ? rawAlt : 2.5));
        const spacing = Math.max(0.5, Math.min(25.0, Number.isFinite(rawSpacing) ? rawSpacing : 3.0));

        const homeX = (window._gcsControls && Number.isFinite(window._gcsControls.homeX)) ? window._gcsControls.homeX : 1.0;
        const homeY = (window._gcsControls && Number.isFinite(window._gcsControls.homeY)) ? window._gcsControls.homeY : 1.0;

        const newWaypoints = [];
        let id = 1;

        // Takeoff / Entry point inside arena meters
        const entryX = Number(Math.max(1.0, Math.min(arenaW - 1.0, homeX)).toFixed(2));
        const entryY = Number(Math.max(1.0, Math.min(arenaH - 1.0, homeY)).toFixed(2));
        newWaypoints.push({
          id: id++,
          name: "ENTRY",
          command: "TAKEOFF",
          p1: 0, p2: 2, p3: 0, p4: 0,
          x: entryX,
          y: entryY,
          lat: entryY,
          lon: entryX,
          alt: alt,
          frame: "map",
        });

        // Metric Serpentine Lawnmower Draft Pattern inside indoor arena (frame="map")
        let goingUp = true;
        let gridIdx = 1;
        const margin = Math.min(1.5, arenaW * 0.1, arenaH * 0.1);
        for (let x = margin; x <= arenaW - margin + 0.01; x += spacing) {
          const px = Number(Math.min(arenaW - margin, x).toFixed(2));
          const y1 = Number((goingUp ? margin : (arenaH - margin)).toFixed(2));
          const y2 = Number((goingUp ? (arenaH - margin) : margin).toFixed(2));

          newWaypoints.push({
            id: id++,
            name: `GRID ${gridIdx++}`,
            command: "WAYPOINT",
            p1: 0, p2: 2, p3: 0, p4: 0,
            x: px, y: y1, lat: y1, lon: px, alt: alt, frame: "map",
          });
          newWaypoints.push({
            id: id++,
            name: `GRID ${gridIdx++}`,
            command: "WAYPOINT",
            p1: 0, p2: 2, p3: 0, p4: 0,
            x: px, y: y2, lat: y2, lon: px, alt: alt, frame: "map",
          });
          goingUp = !goingUp;
        }

        // Return To Launch / Exit point
        newWaypoints.push({
          id: id++,
          name: "EXIT",
          command: "RETURN_TO_LAUNCH",
          p1: 0, p2: 0, p3: 0, p4: 0,
          x: entryX, y: entryY, lat: entryY, lon: entryX, alt: alt, frame: "map",
        });

        if (window._gcsControls) {
          window._gcsControls.applySurveyGrid(
            newWaypoints,
            { width: arenaW, height: arenaH, spacing: spacing, alt: alt, originX: 0, originY: 0 },
            replaceCurrent
          );
        }

        modal.classList.add("hidden");
        this.speak(`Generated metric search grid draft with ${newWaypoints.length} waypoints.`);
        alert(`🎯 [DRAFT SURVEY GRID — UNVERIFIED FOR FLIGHT]\nGenerated ${newWaypoints.length} metric waypoints (${arenaW}m × ${arenaH}m, frame=map).\nCheck occupancy map clearance before execution.`);
      });
    }
  }

  /* ========================================================================
     3. SETUP & CALIBRATE SUB-PANELS (ACCEL, COMPASS, RADIO, ESC, MODES)
     ======================================================================== */
  _bindSetupPanels() {
    const navItems = document.querySelectorAll(".setup-nav-item");
    const panels = {
      "install-firmware": document.getElementById("panel-install-firmware"),
      "accel-calib": document.getElementById("panel-accel-calib"),
      "compass-calib": document.getElementById("panel-compass-calib"),
      "radio-calib": document.getElementById("panel-radio-calib"),
      "esc-calib": document.getElementById("panel-esc-calib"),
      "flight-modes": document.getElementById("panel-flight-modes"),
      "failsafe": document.getElementById("panel-failsafe")
    };

    navItems.forEach(item => {
      item.addEventListener("click", () => {
        const sub = item.getAttribute("data-sub");
        navItems.forEach(i => i.classList.remove("active"));
        item.classList.add("active");

        Object.values(panels).forEach(p => { if (p) p.classList.add("hidden"); });
        if (panels[sub]) {
          panels[sub].classList.remove("hidden");
        } else if (panels["install-firmware"]) {
          panels["install-firmware"].classList.remove("hidden");
        }

        if (sub === "compass-calib") {
          this._startCompassSphereAnimation();
        } else if (sub === "radio-calib") {
          this._startRadioLiveLoop();
        }
      });
    });

    // 3A. Accelerometer 6-Point Calibration Wizard (State-Managed + Simulation Labelled)
    const btnNextAccel = document.getElementById("btn-accel-next-step");
    const btnCancelAccel = document.getElementById("btn-accel-cancel");
    const accelStepText = document.getElementById("accel-step-instruction");
    const accelProgBar = document.getElementById("accel-calib-progress");
    const accelStateBadge = document.getElementById("accel-calib-state-badge");

    const accelSteps = [
      "1/6: Place vehicle completely LEVEL on ground and click 'Done'.",
      "2/6: Place vehicle on its LEFT SIDE and click 'Done'.",
      "3/6: Place vehicle on its RIGHT SIDE and click 'Done'.",
      "4/6: Place vehicle NOSE DOWN (pointing straight down) and click 'Done'.",
      "5/6: Place vehicle NOSE UP (pointing straight up) and click 'Done'.",
      "6/6: Place vehicle ON ITS BACK (inverted) and click 'Done'."
    ];

    if (btnNextAccel) {
      btnNextAccel.addEventListener("click", async () => {
        if (window._gcsControls && window._gcsControls.isHardwareLocked()) {
          alert("⛔ [HARDWARE LOCKED] Physical Pixhawk 6C accelerometer calibration unavailable.");
          return;
        }
        if (this.calibStep === 0) {
          await this.postCalibrationAction("start", "ACCELEROMETER");
        }
        this.calibStep++;
        if (this.calibStep < accelSteps.length) {
          await this.postCalibrationAction("advance", "ACCELEROMETER");
          if (accelStepText) accelStepText.textContent = `[SIMULATED] ${accelSteps[this.calibStep]}`;
          if (accelProgBar) accelProgBar.style.width = `${((this.calibStep) / 6) * 100}%`;
          if (accelStateBadge) accelStateBadge.textContent = "WAITING_FOR_USER";
          this.speak(`Step ${this.calibStep + 1}`);
        } else {
          this.calibStep = 0;
          await this.postCalibrationAction("complete", "ACCELEROMETER", { result: { is_simulated: true } });
          if (accelProgBar) accelProgBar.style.width = "100%";
          if (accelStateBadge) {
            accelStateBadge.textContent = "COMPLETED (SIMULATED)";
            accelStateBadge.className = "tag-sim";
          }
          if (accelStepText) {
            accelStepText.textContent = "";
            const doneB = document.createElement("b");
            doneB.style.color = "#7dd3fc";
            doneB.textContent = "✅ [SIMULATED ONLY] Accelerometer Walkthrough Complete — Physical Pixhawk EEPROM UNVERIFIED";
            accelStepText.appendChild(doneB);
          }
          const ox = document.getElementById("accel-off-x");
          const oy = document.getElementById("accel-off-y");
          const oz = document.getElementById("accel-off-z");
          const ps = document.getElementById("accel-phys-status");
          if (ox) ox.textContent = "+0.02 [SIM]";
          if (oy) oy.textContent = "-0.01 [SIM]";
          if (oz) oz.textContent = "+9.81 [SIM]";
          if (ps) ps.textContent = "UNVERIFIED (SIM ONLY)";
          this.ws.send("calibrate_imu");
          this.speak("Simulated accelerometer walkthrough complete.");
        }
      });
    }

    if (btnCancelAccel) {
      btnCancelAccel.addEventListener("click", async () => {
        this.calibStep = 0;
        await this.postCalibrationAction("cancel", "ACCELEROMETER", { reason: "Cancelled by operator" });
        if (accelProgBar) accelProgBar.style.width = "0%";
        if (accelStepText) accelStepText.textContent = "Cancelled — ready to restart simulated walkthrough.";
        if (accelStateBadge) {
          accelStateBadge.textContent = "CANCELLED";
          accelStateBadge.className = "tag-unverified";
        }
      });
    }

    // 3B. Compass Calibration Controls
    const btnStartCompass = document.getElementById("btn-compass-start");
    const btnDoneCompass = document.getElementById("btn-compass-done");
    const btnCancelCompass = document.getElementById("btn-compass-cancel");
    const compBadge = document.getElementById("compass-calib-state-badge");
    if (btnStartCompass) {
      btnStartCompass.addEventListener("click", async () => {
        if (window._gcsControls && window._gcsControls.isHardwareLocked()) {
          alert("⛔ [HARDWARE LOCKED] Physical magnetometer unavailable.");
          return;
        }
        const ok = await this.postCalibrationAction("start", "COMPASS");
        if (ok === false) return;
        this.compassCalibActive = true;
        this.compassSamples = 0;
        if (compBadge) {
          compBadge.textContent = "IN_PROGRESS (SIMULATED)";
          compBadge.className = "tag-sim";
        }
        this.speak("Simulated compass calibration started.");
      });
    }
    if (btnDoneCompass) {
      btnDoneCompass.addEventListener("click", async () => {
        if (window._gcsControls && window._gcsControls.isHardwareLocked()) return;
        this.compassCalibActive = false;
        await this.postCalibrationAction("complete", "COMPASS", { result: { is_simulated: true } });
        this.ws.send("calibrate_compass");
        if (compBadge) {
          compBadge.textContent = "COMPLETED (SIMULATED)";
          compBadge.className = "tag-sim";
        }
        const offEl = document.getElementById("compass-offsets-val");
        const fitEl = document.getElementById("compass-fitness-val");
        if (offEl) offEl.textContent = "[SIMULATED] Virtual Sample Only (No Hardware Offsets)";
        if (fitEl) fitEl.textContent = "UNVERIFIED — Magnetometer alone is NOT reliable indoor heading proof";
        this.speak("Simulated compass walkthrough complete.");
      });
    }
    if (btnCancelCompass) {
      btnCancelCompass.addEventListener("click", async () => {
        this.compassCalibActive = false;
        this.compassSamples = 0;
        await this.postCalibrationAction("cancel", "COMPASS", { reason: "Cancelled by operator" });
        if (compBadge) {
          compBadge.textContent = "CANCELLED";
          compBadge.className = "tag-unverified";
        }
        const sampleEl = document.getElementById("compass-samples-count");
        const progEl = document.getElementById("compass-calib-prog");
        if (sampleEl) sampleEl.textContent = "0 samples";
        if (progEl) progEl.style.width = "0%";
      });
    }

    // 3C. Flight Modes Save
    const btnSaveModes = document.getElementById("btn-save-flight-modes");
    if (btnSaveModes) {
      btnSaveModes.addEventListener("click", () => {
        const modes = [];
        for (let i = 1; i <= 6; i++) {
          const sel = document.getElementById(`mode-sel-${i}`);
          modes.push(sel ? sel.value : "STABILIZE");
        }
        this.ws.send("save_flight_modes", { modes });
        this.speak("Flight modes saved to flight controller.");
        alert(`✅ [TEAM HANTRAMANAV GCS] Saved 6-Position Flight Modes to FCU:\n${modes.join(" -> ")}`);
      });
    }
  }

  /* ========================================================================
     4. LIVE 3D COMPASS SPHERE CANVAS ANIMATION
     ======================================================================== */
  _initCompassSphere() {
    this.compassCanvas = document.getElementById("compass-sphere-canvas");
    if (!this.compassCanvas) return;
    this.compassCtx = this.compassCanvas.getContext("2d");
  }

  _startCompassSphereAnimation() {
    if (this._compassSphereRunning) return;
    this._compassSphereRunning = true;

    let angle = 0;
    const render = () => {
      if (!this.compassCanvas) return;
      const ctx = this.compassCtx;
      const W = this.compassCanvas.width;
      const H = this.compassCanvas.height;
      const cx = W / 2;
      const cy = H / 2;
      const R = 85;

      ctx.clearRect(0, 0, W, H);

      // Background gradient
      const grad = ctx.createRadialGradient(cx, cy, 10, cx, cy, R);
      grad.addColorStop(0, "#081b2e");
      grad.addColorStop(1, "#030811");
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(cx, cy, R, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#1e3a8a";
      ctx.lineWidth = 2;
      ctx.stroke();

      // Sphere Latitude / Longitude lines
      angle += 0.02;
      ctx.strokeStyle = "rgba(59, 130, 246, 0.35)";
      ctx.lineWidth = 1;

      for (let r = 25; r < R; r += 25) {
        ctx.beginPath();
        ctx.ellipse(cx, cy, R, r * Math.abs(Math.sin(angle)), 0, 0, Math.PI * 2);
        ctx.stroke();
      }

      // Sampled Magnetometer Points (never synthesize fake samples when hardware disconnected)
      const hwLocked = window._gcsControls && window._gcsControls.isHardwareLocked();
      if (this.compassCalibActive && !hwLocked) {
        this.compassSamples = Math.min(1250, this.compassSamples + 4);
        const sampleEl = document.getElementById("compass-samples-count");
        const progEl = document.getElementById("compass-calib-prog");
        if (sampleEl) sampleEl.textContent = `${this.compassSamples} samples`;
        if (progEl) progEl.style.width = `${(this.compassSamples / 1250) * 100}%`;
      }

      // Draw point cloud dots
      const numDots = Math.min(180, Math.floor(this.compassSamples / 6));
      ctx.fillStyle = "#39e75f";
      for (let i = 0; i < numDots; i++) {
        const theta = (i * 0.35) + angle;
        const phi = (i * 0.18);
        const px = cx + R * 0.85 * Math.sin(phi) * Math.cos(theta);
        const py = cy + R * 0.85 * Math.cos(phi);
        ctx.fillRect(px, py, 2.5, 2.5);
      }

      // Center crosshair
      ctx.strokeStyle = "#ffffff";
      ctx.beginPath();
      ctx.moveTo(cx - 8, cy); ctx.lineTo(cx + 8, cy);
      ctx.moveTo(cx, cy - 8); ctx.lineTo(cx, cy + 8);
      ctx.stroke();

      requestAnimationFrame(render);
    };
    render();
  }

  /* ========================================================================
     5. 8-CHANNEL LIVE RADIO CALIBRATION LOOP
     ======================================================================== */
  async loadCalibrationStatus() {
    if (typeof window.fetch !== "function") return null;
    try {
      const headers = {};
      if (this.ws && this.ws.authToken) headers["X-GCS-Token"] = this.ws.authToken;
      const resp = await fetch("/api/calibration/status", { headers });
      if (!resp.ok) return null;
      const snap = await resp.json();
      this.updateCalibrationSnapshot(snap);
      return snap;
    } catch (_) {
      return null;
    }
  }

  async postCalibrationAction(operation, calibrationType, extra = {}) {
    if (typeof window.fetch !== "function") return true;
    try {
      const headers = { "Content-Type": "application/json" };
      if (this.ws && this.ws.authToken) headers["X-GCS-Token"] = this.ws.authToken;
      const resp = await fetch("/api/calibration/action", {
        method: "POST",
        headers,
        body: JSON.stringify({ operation, calibration_type: calibrationType, ...extra }),
      });
      const data = await resp.json();
      if (data && data.snapshot) this.updateCalibrationSnapshot(data.snapshot);
      if (!resp.ok || data.ok === false) {
        if (data && data.error) alert(`⚠️ Calibration Rejected: ${data.error}`);
        return false;
      }
      return true;
    } catch (_) {
      return true;
    }
  }

  updateCalibrationSnapshot(snap) {
    if (!snap || typeof snap !== "object") return;
    const profBadge = document.getElementById("calib-profile-badge");
    const activeEl = document.getElementById("calib-active-state");
    const lastEl = document.getElementById("calib-last-result");
    if (profBadge) {
      profBadge.textContent = String(snap.operating_profile || "SIMULATION");
      profBadge.className = snap.is_simulation ? "tag-sim" : "tag-unverified";
    }
    if (activeEl) {
      activeEl.textContent = snap.active_session_type ? `Active Session: ${snap.active_session_type}` : "Session: IDLE";
    }
    if (lastEl && snap.physical_calibrated) {
      const anyHw = Object.values(snap.physical_calibrated).some(Boolean);
      lastEl.textContent = anyHw ? "Physical Hardware Calibration: VERIFIED" : "Physical Hardware Calibration: UNVERIFIED (Sim runs do not certify HW)";
    }
    if (snap.esc_compatibility && window._gcsControls) {
      window._gcsControls.escProtocolCompatible = Boolean(snap.esc_compatibility.pwm_endpoint_calib_applicable);
      const escAudit = document.getElementById("esc-protocol-audit-box");
      if (escAudit && snap.esc_compatibility.explanation) {
        escAudit.textContent = String(snap.esc_compatibility.explanation);
      }
      if (typeof window._gcsControls._resetEscUiControls === "function") {
        const escSess = snap.sessions?.ESC || {};
        window._gcsControls._resetEscUiControls(
          escSess.status || (window._gcsControls.escProtocolCompatible ? "STANDBY" : "BLOCKED (DSHOT600)"),
          window._gcsControls.escProtocolCompatible ? "#f39c12" : "#ef4444"
        );
      }
    }
    const sessions = snap.sessions || {};
    const badgeMap = {
      ACCELEROMETER: "accel-calib-state-badge",
      COMPASS: "compass-calib-state-badge",
      RADIO: "radio-calib-state-badge",
    };
    Object.keys(badgeMap).forEach(ct => {
      const el = document.getElementById(badgeMap[ct]);
      const sess = sessions[ct];
      if (!el || !sess) return;
      const suffix = (sess.status === "COMPLETED" && sess.is_simulated) ? " (SIMULATED)" : "";
      el.textContent = `${String(sess.status || "NOT_STARTED")}${suffix}`;
      el.className = sess.status === "FAILED" || sess.status === "BLOCKED" || sess.status === "TIMEOUT"
        ? "tag-disconnected"
        : (sess.is_simulated ? "tag-sim" : "tag-unverified");
    });
  }

  _initRadioCalibration() {
    const btnCalibRadio = document.getElementById("btn-radio-start-calib");
    const btnCancelRadio = document.getElementById("btn-radio-cancel");
    const radioBadge = document.getElementById("radio-calib-state-badge");

    if (btnCalibRadio) {
      btnCalibRadio.addEventListener("click", async () => {
        if (window._gcsControls && window._gcsControls.isHardwareLocked()) {
          alert("⛔ [HARDWARE LOCKED] Physical RC receiver unavailable.");
          return;
        }
        if (!this.radioCalibActive) {
          const ok = await this.postCalibrationAction("start", "RADIO");
          if (ok === false) return;
          this.radioCalibActive = true;
          btnCalibRadio.textContent = "Complete Simulated RC";
          if (radioBadge) { radioBadge.textContent = "IN_PROGRESS (SIMULATED)"; radioBadge.className = "tag-sim"; }
          this.speak("Simulated RC channel sweep started.");
        } else {
          this.radioCalibActive = false;
          btnCalibRadio.textContent = "Calibrate Radio";
          await this.postCalibrationAction("complete", "RADIO", { result: { is_simulated: true } });
          if (radioBadge) { radioBadge.textContent = "COMPLETED (SIMULATED)"; radioBadge.className = "tag-sim"; }
          this.ws.send("calibrate_radio");
          this.speak("Simulated radio calibration complete. Physical values not written.");
        }
      });
    }
    if (btnCancelRadio) {
      btnCancelRadio.addEventListener("click", async () => {
        this.radioCalibActive = false;
        if (btnCalibRadio) btnCalibRadio.textContent = "Calibrate Radio";
        await this.postCalibrationAction("cancel", "RADIO", { reason: "Cancelled by operator" });
        if (radioBadge) { radioBadge.textContent = "CANCELLED"; radioBadge.className = "tag-unverified"; }
      });
    }
  }

  _startRadioLiveLoop() {
    if (this._radioLoopActive) return;
    this._radioLoopActive = true;

    const channels = [
      { id: "rc-ch1", name: "Roll", base: 1500, range: 450 },
      { id: "rc-ch2", name: "Pitch", base: 1500, range: 450 },
      { id: "rc-ch3", name: "Throttle", base: 1000, range: 900 },
      { id: "rc-ch4", name: "Yaw", base: 1500, range: 450 },
      { id: "rc-ch5", name: "FlightMode", base: 1495, range: 10 },
      { id: "rc-ch6", name: "Aux1", base: 1500, range: 400 },
      { id: "rc-ch7", name: "Payload", base: 1000, range: 950 },
      { id: "rc-ch8", name: "E-Stop", base: 1000, range: 1000 }
    ];

    setInterval(() => {
      const hwLocked = window._gcsControls && window._gcsControls.isHardwareLocked();
      const now = Date.now() / 1000;
      channels.forEach((ch, idx) => {
        if (hwLocked) {
          const bar = document.getElementById(`${ch.id}-bar`);
          const readout = document.getElementById(`${ch.id}-val`);
          if (bar) bar.style.width = "0%";
          if (readout) readout.textContent = "NO SIGNAL";
          return;
        }
        let val = ch.base;
        if (this.radioCalibActive) {
          val = Math.round(ch.base + Math.sin(now * (1.2 + idx * 0.3)) * (ch.range * 0.8));
        } else if (idx === 0 || idx === 1 || idx === 3) {
          val = 1500 + Math.round(Math.sin(now * 0.8) * 15);
        } else if (idx === 2) {
          val = window._gcsControls?.simTelemetry?._armed ? 1550 : 1000;
        }

        const bar = document.getElementById(`${ch.id}-bar`);
        const readout = document.getElementById(`${ch.id}-val`);
        if (bar) {
          const pct = Math.max(0, Math.min(100, ((val - 1000) / 1000) * 100));
          bar.style.width = `${pct}%`;
        }
        if (readout) readout.textContent = `${val} µs`;
      });
    }, 100);
  }

  /* ========================================================================
     6. CONFIG/TUNING VIEW TABS & PARAMETER SEARCH
     ======================================================================== */
  _bindConfigTabs() {
    const configNavs = document.querySelectorAll(".config-sidebar .setup-nav-item");
    const searchBox = document.getElementById("param-search-input");

    configNavs.forEach(item => {
      item.addEventListener("click", () => {
        configNavs.forEach(i => i.classList.remove("active"));
        item.classList.add("active");
        const category = item.getAttribute("data-cat") || "all";
        this.activeCategory = category;
        this._renderParamTable(category, searchBox?.value || "");

        // Switch to PID Tuning view if selected
        const pidCard = document.getElementById("config-pid-tuning-card");
        const paramTableWrap = document.getElementById("config-param-table-wrap");
        if (category === "pid") {
          if (pidCard) pidCard.classList.remove("hidden");
          if (paramTableWrap) paramTableWrap.classList.add("hidden");
        } else {
          if (pidCard) pidCard.classList.add("hidden");
          if (paramTableWrap) paramTableWrap.classList.remove("hidden");
        }
      });
    });

    if (searchBox) {
      searchBox.addEventListener("input", (e) => {
        this._renderParamTable(this.activeCategory || "all", e.target.value);
      });
    }

    document.querySelectorAll("#config-pid-tuning-card .pid-slider").forEach(slider => {
      slider.addEventListener("input", (e) => {
        const valSpan = e.target.parentElement?.querySelector("span");
        if (valSpan) valSpan.textContent = String(e.target.value);
      });
    });

    this._renderParamTable("standard", "");
    this.loadAuthoritativeConfig(false);
  }

  async loadAuthoritativeConfig(forceNotify = false) {
    if (typeof window.fetch !== "function") return null;
    try {
      const headers = {};
      if (this.ws && this.ws.authToken) headers["X-GCS-Token"] = this.ws.authToken;
      const resp = await fetch("/api/config", { headers });
      if (!resp.ok) return null;
      const data = await resp.json();
      this.activeConfigSnapshot = data;
      if (Array.isArray(data.parameters_catalog) && data.parameters_catalog.length > 0) {
        this.parameters = data.parameters_catalog.map(p => ({
          name: String(p.name),
          val: String(p.val),
          unit: String(p.unit || "-"),
          cat: String(p.cat || "standard"),
          source_status: String(p.source || p.source_status || "ACTIVE_CONFIG"),
          config_key: p.key || p.config_key || null,
          editable: p.editable !== false,
          desc: String(p.desc || ""),
        }));
        this.activeConfigParams = JSON.parse(JSON.stringify(this.parameters));
        this.dirtyKeys.clear();
      }
      const hwSumEl = document.getElementById("config-hw-summary");
      if (hwSumEl && data.sections) {
        const c = data.sections.hardware_compute || {};
        const fc = data.sections.flight_controller || {};
        const pw = data.sections.power_6s || {};
        const rf = data.sections.sik_radio || {};
        hwSumEl.textContent = `Baseline: ${c.platform || "Raspberry Pi 5"} ${c.ram_gb || 8}GB + ${c.npu_chip || "Hailo-8L"} (${c.npu_tops || 13} TOPS) | ${fc.model || "Pixhawk 6C"} | ${pw.battery_cells || 6}S ${pw.battery_capacity_mah || 10000}mAh LiPo | SiK ${rf.serial_port || "COM3"}`;
      }
      this._updateConfigStatusUI(
        forceNotify ? "Authoritative configuration reloaded from server ConfigManager." : null,
        false
      );
      const searchBox = document.getElementById("param-search-input");
      this._renderParamTable(this.activeCategory || "standard", searchBox?.value || "");
      return data;
    } catch (_) {
      return null;
    }
  }

  _updateConfigStatusUI(msg = null, isError = false) {
    const draftBadge = document.getElementById("config-draft-badge");
    const msgEl = document.getElementById("config-validation-msg");
    if (draftBadge) {
      const dirty = this.dirtyKeys.size > 0;
      draftBadge.textContent = dirty ? `DRAFT UNSAVED (${this.dirtyKeys.size})` : "ACTIVE CONFIG MATCHED";
      draftBadge.className = dirty ? "plan-badge-dirty" : "plan-badge-clean";
    }
    if (msgEl && msg !== null) {
      msgEl.textContent = msg;
      msgEl.className = `config-validation-msg ${isError ? "msg-error" : "msg-ok"}`;
    }
  }

  _coerceConfigValue(rawVal, refVal) {
    const trimmed = String(rawVal ?? "").trim();
    if (trimmed === "true") return true;
    if (trimmed === "false") return false;
    if (typeof refVal === "number" || (/^-?\d+(\.\d+)?$/.test(trimmed) && String(refVal).indexOf(":") === -1)) {
      const n = Number(trimmed);
      if (Number.isFinite(n)) return n;
    }
    return trimmed;
  }

  buildDraftUpdatesPayload() {
    const updates = {};
    this.parameters.forEach(p => {
      if (!p.config_key || !this.dirtyKeys.has(p.name)) return;
      const orig = this.activeConfigParams.find(o => o.name === p.name);
      updates[p.config_key] = this._coerceConfigValue(p.val, orig ? orig.val : undefined);
    });
    return updates;
  }

  cancelDraft() {
    if (Array.isArray(this.activeConfigParams) && this.activeConfigParams.length > 0) {
      this.parameters = JSON.parse(JSON.stringify(this.activeConfigParams));
    }
    this.dirtyKeys.clear();
    const searchBox = document.getElementById("param-search-input");
    this._renderParamTable(this.activeCategory || "standard", searchBox?.value || "");
    this._updateConfigStatusUI("Draft edits cancelled; active configuration preserved unchanged.", false);
  }

  async applyDraftLocally(saveToFile = false) {
    if (this._configApplyInFlight) return { ok: false, error: "Request already in flight." };
    const updates = this.buildDraftUpdatesPayload();
    if (Object.keys(updates).length === 0) {
      this._updateConfigStatusUI("No draft changes to validate or apply.", false);
      return { ok: true, valid: true };
    }
    if (typeof window.fetch !== "function") {
      return { ok: false, error: "Fetch API unavailable." };
    }
    this._configApplyInFlight = true;
    try {
      const headers = { "Content-Type": "application/json" };
      if (this.ws && this.ws.authToken) headers["X-GCS-Token"] = this.ws.authToken;
      const resp = await fetch("/api/config/validate", {
        method: "POST",
        headers,
        body: JSON.stringify({ updates, apply_local: true, save_to_file: Boolean(saveToFile) }),
      });
      const data = await resp.json();
      if (!resp.ok || !data.valid) {
        const errText = Array.isArray(data.errors) && data.errors.length > 0
          ? data.errors.join(" | ")
          : (data.error || "Configuration validation rejected.");
        this._updateConfigStatusUI(`Validation Error: ${errText}`, true);
        return { ok: false, valid: false, errors: data.errors || [errText] };
      }
      if (Array.isArray(data.config_view?.parameters_catalog)) {
        this.parameters = data.config_view.parameters_catalog.map(p => ({
          name: String(p.name),
          val: String(p.val),
          unit: String(p.unit || "-"),
          cat: String(p.cat || "standard"),
          source_status: String(p.source || p.source_status || "ACTIVE_CONFIG"),
          config_key: p.key || p.config_key || null,
          editable: p.editable !== false,
          desc: String(p.desc || ""),
        }));
      }
      this.activeConfigParams = JSON.parse(JSON.stringify(this.parameters));
      this.dirtyKeys.clear();
      if (window._gcsControls && data.config_view?.sections?.mission_grid) {
        window._gcsControls.setPlanGridConfig(data.config_view.sections.mission_grid);
      }
      const searchBox = document.getElementById("param-search-input");
      this._renderParamTable(this.activeCategory || "standard", searchBox?.value || "");
      this._updateConfigStatusUI("Validated and applied locally to active GCS runtime configuration.", false);
      return { ok: true, valid: true, data };
    } catch (err) {
      this._updateConfigStatusUI(`Validation failed: ${err.message}`, true);
      return { ok: false, error: err.message };
    } finally {
      this._configApplyInFlight = false;
    }
  }

  buildExportConfig() {
    const out = {};
    this.parameters.forEach(p => {
      out[p.name] = {
        value: p.val,
        unit: p.unit || "-",
        category: p.cat || "standard",
        source_status: p.source_status || "UNVERIFIED",
        dirty: this.dirtyKeys.has(p.name),
      };
    });
    return {
      exported_at: new Date().toISOString(),
      operating_profile: window._gcsControls?.operatingProfile || "SIMULATION",
      fcu_verified: Boolean(window._gcsControls?.hardwareAvailable),
      parameters: out,
    };
  }

  _renderParamTable(cat = "all", query = "") {
    const tbody = document.getElementById("config-param-tbody");
    if (!tbody) return;

    tbody.textContent = "";
    const q = String(query || "").toLowerCase().trim();

    const filtered = this.parameters.filter(p => {
      const matchCat = cat === "all" || p.cat === cat;
      const matchQuery = !q || p.name.toLowerCase().includes(q) || String(p.desc || "").toLowerCase().includes(q);
      return matchCat && matchQuery;
    });

    filtered.forEach(p => {
      const tr = document.createElement("tr");
      if (this.dirtyKeys.has(p.name)) {
        tr.classList.add("param-row-dirty");
      }

      const nameTd = document.createElement("td");
      nameTd.style.color = "#60a5fa";
      nameTd.style.fontWeight = "bold";
      nameTd.textContent = String(p.name);

      const valTd = document.createElement("td");
      const valInput = document.createElement("input");
      valInput.type = "text";
      valInput.className = "param-input";
      valInput.value = String(p.val);
      if (p.editable === false) {
        valInput.disabled = true;
        valInput.title = "Read-only hardware baseline or unverified autopilot parameter";
      } else {
        valInput.addEventListener("change", () => this.updateParam(p.name, valInput.value));
      }
      valTd.appendChild(valInput);

      const unitTd = document.createElement("td");
      unitTd.textContent = String(p.unit || "-");

      const catTd = document.createElement("td");
      const catBadge = document.createElement("span");
      catBadge.className = "mp-param-badge";
      catBadge.textContent = String(p.cat || "standard").toUpperCase();
      catTd.appendChild(catBadge);

      const srcTd = document.createElement("td");
      const srcBadge = document.createElement("span");
      const rawSrc = String(p.source_status || "UNVERIFIED");
      srcBadge.className = rawSrc === "UNVERIFIED" ? "tag-unverified" : (rawSrc === "SIMULATION_ONLY" ? "tag-sim" : "tag-connected");
      srcBadge.textContent = this.dirtyKeys.has(p.name) ? "DRAFT_EDITED" : rawSrc;
      srcTd.appendChild(srcBadge);

      const descTd = document.createElement("td");
      descTd.style.textAlign = "left";
      descTd.style.color = "#9ca3af";
      descTd.style.fontSize = "11px";
      descTd.textContent = String(p.desc || "");

      tr.appendChild(nameTd);
      tr.appendChild(valTd);
      tr.appendChild(unitTd);
      tr.appendChild(catTd);
      tr.appendChild(srcTd);
      tr.appendChild(descTd);
      tbody.appendChild(tr);
    });
  }

  updateParam(name, newVal) {
    const p = this.parameters.find(item => item.name === name);
    if (!p) return;
    p.val = newVal;
    const orig = this.activeConfigParams.find(item => item.name === name);
    if (orig && String(orig.val) === String(newVal)) {
      this.dirtyKeys.delete(name);
    } else {
      this.dirtyKeys.add(name);
    }
    this._updateConfigStatusUI(null, false);
  }

  /* ========================================================================
     7. REAL-TIME OSCILLOSCOPE (TUNING GRAPH DRAWER)
     ======================================================================== */
  _initTuningCanvas() {
    this.tuningCanvas = document.getElementById("tuning-canvas");
    if (!this.tuningCanvas) return;
    this.tuningCtx = this.tuningCanvas.getContext("2d");

    const renderGraph = () => {
      const ctx = this.tuningCtx;
      const W = this.tuningCanvas.width;
      const H = this.tuningCanvas.height;

      ctx.clearRect(0, 0, W, H);

      // Oscilloscope background grid
      ctx.strokeStyle = "#161616";
      ctx.lineWidth = 1;
      for (let x = 0; x < W; x += 40) {
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
      }
      for (let y = 0; y < H; y += 25) {
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
      }

      // Center reference zero line
      ctx.strokeStyle = "#282828";
      ctx.beginPath(); ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke();

      if (this.tuningData.length > 1) {
        const dx = W / this.tuningMaxPoints;

        // 1. Pitch Curve (Red)
        ctx.strokeStyle = "#ef4444";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        this.tuningData.forEach((pt, i) => {
          const px = i * dx;
          const py = (H / 2) - (pt.pitch * 3.5);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();

        // 2. Roll Curve (Green)
        ctx.strokeStyle = "#22c55e";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        this.tuningData.forEach((pt, i) => {
          const px = i * dx;
          const py = (H / 2) - (pt.roll * 3.5);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();

        // 3. Altitude Curve (Cyan)
        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        this.tuningData.forEach((pt, i) => {
          const px = i * dx;
          const py = H - 15 - (pt.alt * 25);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
      }

      requestAnimationFrame(renderGraph);
    };
    renderGraph();
  }

  recordTelemetrySample(telem) {
    this.tuningData.push({
      pitch: telem.pitch || 0,
      roll: telem.roll || 0,
      alt: telem.altitude || 0
    });
    if (this.tuningData.length > this.tuningMaxPoints) {
      this.tuningData.shift();
    }
  }

  /* ========================================================================
     8. INTERACTIVE PREFLIGHT CHECKLIST
     ======================================================================== */
  _bindPreflightChecklist() {
    const chks = document.querySelectorAll(".preflight-checkbox");
    const statusBanner = document.getElementById("preflight-overall-status");

    chks.forEach(chk => {
      chk.addEventListener("change", () => {
        const checkedCount = Array.from(chks).filter(c => c.checked).length;
        const hwLocked = window._gcsControls && window._gcsControls.isHardwareLocked();
        if (statusBanner && !hwLocked) {
          // Visual operator inspection note only; never bypasses backend physical_ready verification
          if (window._gcsControls?.operatingProfile === "SIMULATION") {
            statusBanner.textContent = `🎮 SIMULATION PREFLIGHT CHECKLIST (${checkedCount}/${chks.length} reviewed) — Physical Flight: UNVERIFIED`;
          }
        }
      });
    });
  }

  /* ========================================================================
     9. MISSION PLANNER ACTION EXTENSIONS
     ======================================================================== */
  _bindActionExtensions() {
    const btnLoiter = document.getElementById("btn-loiter");
    const btnReboot = document.getElementById("btn-reboot-fcu");
    const btnPayload = document.getElementById("btn-drop-payload");
    const btnSetSpeed = document.getElementById("btn-set-speed");
    const btnSetAlt = document.getElementById("btn-set-alt");

    if (btnLoiter) {
      btnLoiter.addEventListener("click", () => {
        this.ws.send("set_mode", { mode: "LOITER" });
        this.speak("Loiter Mode");
      });
    }

    if (btnReboot) {
      btnReboot.addEventListener("click", () => {
        if (confirm("Reboot Flight Controller? Motors must be stopped.")) {
          this.ws.send("reboot_autopilot");
          this.speak("Rebooting autopilot.");
        }
      });
    }

    if (btnPayload) {
      btnPayload.addEventListener("click", () => {
        this.ws.send("drop_payload", { pin: 9, pwm: 1900 });
        this.speak("Survivor rescue payload deployed.");
        alert("🎁 [TEAM HANTRAMANAV GCS] Payload Dropped! First-aid supply beacon deployed over survivor zone.");
      });
    }

    if (btnSetSpeed) {
      btnSetSpeed.addEventListener("click", () => {
        const spd = prompt("Enter Exploration Cruising Speed (m/s):", "0.7");
        if (spd) {
          this.ws.send("set_speed", { speed: parseFloat(spd) });
          this.speak(`Speed set to ${spd} meters per second.`);
        }
      });
    }

    if (btnSetAlt) {
      btnSetAlt.addEventListener("click", () => {
        const alt = prompt("Enter Return-To-Launch Altitude (m):", "2.5");
        if (alt) {
          this.ws.send("set_return_alt", { alt: parseFloat(alt) });
          this.speak(`Return altitude set to ${alt} meters.`);
        }
      });
    }
  }
}

window.MissionPlannerFeatureManager = MissionPlannerFeatureManager;
