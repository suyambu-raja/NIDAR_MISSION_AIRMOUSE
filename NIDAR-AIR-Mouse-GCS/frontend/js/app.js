/**
 * Master Application Bootstrapper for Mission Planner 1.3.83 GCS.
 * Coordinates WebSocket telemetry, Primary Flight Display (PFD) HUD,
 * satellite map, dual cameras, survivor tracking, and controls.
 */
document.addEventListener("DOMContentLoaded", () => {
  console.log("[MissionPlanner] Initializing Mission Planner 1.3.83 Dashboard...");

  // 1. Initialize Subsystem Controllers
  const wsClient = new GCSWebSocketClient();
  const mapRenderer = new GCSMapRenderer("map-canvas", "map-coord-readout");
  const telemetryView = new GCSTelemetryView();
  const cameraView = new GCSCameraView();
  const survivorManager = new GCSSurvivorManager(mapRenderer);
  const radioView = new GCSRadioView();
  const eventLog = new GCSEventLog("event-terminal", "btn-clear-log");
  const historyManager = typeof GCSHistoryManager === "function" ? new GCSHistoryManager() : null;
  window._gcsHistory = historyManager;
  const replayManager = typeof GCSReplayManager === "function" ? new GCSReplayManager(mapRenderer) : null;
  window._gcsReplay = replayManager;
  const controls = new GCSControls(wsClient, mapRenderer, survivorManager);
  window._gcsControls = controls;

  // 2. Initialize Mission Planner Feature Pack (Audio, Tuning, Calibration)
  const mpFeatures = new MissionPlannerFeatureManager(wsClient);
  window._mpFeatures = mpFeatures;

  // UI Badges & Elements
  const missionBadge = document.getElementById("mission-badge");
  const radioBadge = document.getElementById("radio-badge");
  const flightModeBadge = document.getElementById("flight-mode-badge");

  let lastArmed = null;
  let lastFlightMode = null;

  // Telemetry Packets (10 Hz)
  wsClient.on("telemetry", (telem) => {
    mapRenderer.updateDronePose(telem.x, telem.y, telem.heading, telem);
    controls.updatePlanDronePose(telem.x, telem.y, telem.heading);
    telemetryView.updateTelemetry(telem);
    cameraView.updateHudTelemetry(telem.velocity, telem.altitude);
    mpFeatures.recordTelemetrySample(telem);

    // Audio status callouts for Armed state
    if (telem.armed !== undefined && telem.armed !== lastArmed) {
      if (lastArmed !== null) {
        mpFeatures.speak(telem.armed ? "Armed" : "Disarmed");
      }
      lastArmed = telem.armed;
    }

    // Audio status callouts for Flight Mode
    if (telem.flight_mode && telem.flight_mode !== lastFlightMode) {
      if (lastFlightMode !== null) {
        mpFeatures.speak(`Flight mode: ${telem.flight_mode}`);
      }
      lastFlightMode = telem.flight_mode;
    }
  });

  // 2D Dynamic SLAM & Search Grid Map Updates (5 Hz)
  wsClient.on("map_update", (mapData) => {
    mapRenderer.updateMapData(mapData);
    controls.updatePlanMapData(mapData);
    if (mapData.slam_mode) {
      controls.setSlamMode(mapData.slam_mode, false);
    }
  });

  // Planned Path & Frontiers
  wsClient.on("path_update", (pathData) => {
    if (pathData && pathData.path) {
      mapRenderer.updatePlannedPath(pathData.path);
    }
    if (pathData && pathData.frontiers) {
      mapRenderer.updateFrontiers(pathData.frontiers);
    }
  });

  // Waypoints Readback from Drone
  wsClient.on("waypoints", (wpData) => {
    if (wpData && wpData.waypoints && window._gcsControls) {
      window._gcsControls.loadWaypoints(wpData.waypoints);
    }
  });

  // Failsafe Path Updates
  wsClient.on("failsafe_path_update", (data) => {
    if (data && data.path) {
      mapRenderer.updateFailsafePath(data.path);
    }
  });

  // Corridor Topology Regions
  wsClient.on("map_regions", (data) => {
    if (data && data.regions) {
      mapRenderer.updateCorridors(data.regions);
    }
  });

  // Read-only onboard ROS 2 mission state
  wsClient.on("ros_mission_status", (rosSt) => {
    if (!rosSt || !rosSt.state) return;
    if (missionBadge) {
      const prefix = rosSt.is_mock ? "MOCK ROS: " : "ROS: ";
      missionBadge.textContent = `${prefix}${String(rosSt.state)}`;
      missionBadge.style.color = rosSt.failsafe_active ? "#ef4444" : "#38bdf8";
    }
  });

  // Authoritative Grid Configuration
  wsClient.on("grid_config", (gcfg) => {
    mapRenderer.updateGridConfig(gcfg);
    controls.setPlanGridConfig(gcfg);
  });

  // Rulebook v2.2 Competition Status, Timers, 1m Grid, Camera Freshness & Score
  wsClient.on("competition_status", (comp) => {
    controls.setCompetitionStatus(comp);
    mapRenderer.setCompetitionContext(comp);
  });

  // UI Event Bindings for Rulebook Operation Mode & Reference Overlay Toggle
  const compModeSel = document.getElementById("select-competition-mode");
  if (compModeSel) {
    compModeSel.addEventListener("change", (e) => {
      wsClient.send("set_competition_mode", { operation_mode: e.target.value });
    });
  }
  const refOverlayChk = document.getElementById("chk-ref-maze-overlay");
  if (refOverlayChk) {
    mapRenderer.showReferenceOverlay = Boolean(refOverlayChk.checked);
    refOverlayChk.addEventListener("change", (e) => {
      if (mapRenderer.competitionLocked) {
        e.target.checked = false;
        mapRenderer.showReferenceOverlay = false;
        if (typeof controls._renderPlanMap === "function") controls._renderPlanMap();
        return;
      }
      mapRenderer.showReferenceOverlay = Boolean(e.target.checked);
      if (mapRenderer.showReferenceOverlay && !mapRenderer.referenceArena && typeof window.fetch === "function") {
        fetch("/api/competition/status?include_reference=true")
          .then(r => r.ok ? r.json() : null)
          .then(d => {
            if (d) {
              controls.setCompetitionStatus(d);
              mapRenderer.setCompetitionContext(d);
            }
          })
          .catch(() => {});
      }
      if (typeof controls._renderPlanMap === "function") controls._renderPlanMap();
    });
  }

  // Failsafe Status Updates
  wsClient.on("failsafe_status", (fs) => {
    telemetryView.updateFailsafe(fs);
  });

  // PreFlight Readiness Evaluator Updates (1 Hz)
  wsClient.on("preflight_readiness", (pf) => {
    telemetryView.updatePreflightReadiness(pf);
  });

  // Calibration State Machine Snapshot Updates
  wsClient.on("calibration_status", (cal) => {
    if (mpFeatures && typeof mpFeatures.updateCalibrationSnapshot === "function") {
      mpFeatures.updateCalibrationSnapshot(cal.snapshot || cal);
    }
  });

  // Autonomous Survivor Detections
  wsClient.on("survivor_detected", (surv) => {
    survivorManager.addOrUpdateSurvivor(surv);
    mapRenderer.addSurvivor(surv);
    controls.updatePlanSurvivor(surv);
    mpFeatures.speak("Warning: Autonomous survivor detected");
  });
  wsClient.on("survivor_update", (surv) => {
    survivorManager.addOrUpdateSurvivor(surv);
    mapRenderer.addSurvivor(surv);
    controls.updatePlanSurvivor(surv);
  });

  // Parameters Sync from FCU
  wsClient.on("parameters", (paramData) => {
    if (paramData && paramData.parameters && typeof paramData.parameters === "object" && window._mpFeatures) {
      const pObj = paramData.parameters;
      Object.keys(pObj).forEach(k => {
        window._mpFeatures.updateParam(k, String(pObj[k]));
      });
      window._mpFeatures._renderParamTable(window._mpFeatures.activeCategory || "standard");
    }
  });

  // Dual Video Frames (12 FPS) & Freshness Status
  wsClient.on("camera_frame", (framePayload) => {
    cameraView.updateFrame(framePayload);
  });
  wsClient.on("camera_status", (camStatus) => {
    cameraView.updateStatus(camStatus);
  });

  // RF Radio Link Diagnostics (1 Hz)
  wsClient.on("radio_status", (rf) => {
    radioView.updateRadio(rf);
    controls.setConnectionState(rf.connected);
  });

  // Hardware & System Health (RPi5, Hailo-8L, MLX90640, Pixhawk 6C, Optional Sensors)
  wsClient.on("system_health", (health) => {
    telemetryView.updateSystemHealth(health);
    controls.setHardwareStatus(health.profile, health.hardware_available);
  });

  // Simulation Telemetry Source & External SITL Receiver Status
  wsClient.on("telemetry_source_status", (src) => {
    telemetryView.updateTelemetrySourceStatus(src);
    controls.setTelemetrySourceStatus(src);
  });

  // Companion RPi 5 / Host CPU, RAM, Temp, Storage Metrics
  wsClient.on("resource_status", (res) => {
    telemetryView.updateResourceStatus(res);
  });

  // Prioritized Safety Alerts & RF Command ACKs
  wsClient.on("safety_alert", (alert) => {
    eventLog.appendEvent({
      level: alert.level || "CRITICAL",
      category: alert.category || "SAFETY",
      message: alert.message || "Critical safety alert",
    });
  });

  wsClient.on("command_ack", (ack) => {
    eventLog.appendEvent({
      level: ack.accepted ? "SUCCESS" : "ERROR",
      category: "COMM",
      message: `RF ${ack.cmd_id} (${ack.action}): ${ack.status}${ack.rtt_ms !== undefined && ack.rtt_ms !== null ? ` (${ack.rtt_ms}ms)` : ""}`,
    });
  });

  // Mission State & Elapsed Clock (1 Hz)
  wsClient.on("mission_status", (status) => {
    if (status.slam_mode) {
      controls.setSlamMode(status.slam_mode, false);
    }

    if (missionBadge && status.state) {
      missionBadge.textContent = status.state;
      missionBadge.style.color = status.state === "READY" || status.state === "MISSION_COMPLETE" ? "#2ecc71" : "#f1c40f";
    }

    if (status.elapsed_time) {
      telemetryView.setClock(status.elapsed_time);
    }

    if (historyManager && (status.state === "MISSION_COMPLETE" || status.state === "ABORTED")) {
      historyManager.loadMissions(0);
    }
  });

  // System Events Log
  wsClient.on("event_log", (evt) => {
    eventLog.appendEvent(evt);
  });

  // Backend Validation / Security Errors
  wsClient.on("error", (err) => {
    if (err && typeof err === "object") {
      eventLog.appendEvent({
        level: "ERROR",
        category: err.code || "SECURITY",
        message: err.message || "Request rejected",
      });
    }
  });

  wsClient.on("command_blocked", (blk) => {
    if (blk && blk.reason) {
      eventLog.appendEvent({
        level: "ERROR",
        category: "SAFETY",
        message: blk.reason,
      });
    }
  });

  // WebSocket Connection Lifecycle
  wsClient.on("_status", (status) => {
    controls.setConnectionState(status.connected);
    if (status.connected) {
      eventLog.appendEvent({ level: "SUCCESS", category: "LINK", message: "MAVLink & GCS WebSocket link established" });
    } else {
      eventLog.appendEvent({ level: "WARNING", category: "LINK", message: "GCS link disconnected - attempting reconnect..." });
    }
  });

  // Initiate WebSocket Connection
  wsClient.connect();
  console.log("[MissionPlanner] Dashboard successfully mounted.");
});
