/**
 * Authentic Mission Planner 1.3.83 Primary Flight Display (PFD) HUD & Telemetry Controller.
 * Replicates the exact aviation artificial horizon, pitch ladder, compass tape,
 * airspeed/altimeter tapes, and the 6 color-coded Quick Tab telemetry cards.
 */
class GCSTelemetryView {
  constructor() {
    this.canvas = document.getElementById("attitude-canvas");
    this.ctx = this.canvas ? this.canvas.getContext("2d") : null;

    // Kinematics State
    this.roll = 0.0;
    this.pitch = 0.0;
    this.heading = 0.0;
    this.altitude = 0.0;
    this.velocity = 0.0;
    this.climbRate = 0.0;
    this.armed = false;
    this.flightMode = "DISARMED";
    this.batteryV = 22.2;
    this.batteryPct = 100.0;
    this.elapsedTime = "00:00:00";
    this.operatingProfile = "SIMULATION";
    this.telemetrySource = "INTERNAL_SIMULATION";

    this._initCanvas();
    this.drawAttitude();
  }

  _fmtNum(val, decimals = 2) {
    if (val === null || val === undefined || val === false) return null;
    const n = Number(val);
    return Number.isFinite(n) ? n.toFixed(decimals) : null;
  }

  _initCanvas() {
    if (!this.canvas) return;
    const parent = this.canvas.parentElement;
    if (parent) {
      this.canvas.width = parent.clientWidth || 370;
      this.canvas.height = parent.clientHeight || 260;
    }
    window.addEventListener("resize", () => {
      if (this.canvas && parent) {
        this.canvas.width = parent.clientWidth || 370;
        this.canvas.height = parent.clientHeight || 260;
        this.drawAttitude();
      }
    });
  }

  updateTelemetry(telem) {
    if (!telem || typeof telem !== "object") return;
    const altVal = this._fmtNum(telem.altitude, 2);
    const spdVal = this._fmtNum(telem.velocity, 2);
    const hdgVal = this._fmtNum(telem.heading, 2);
    const rollVal = this._fmtNum(telem.roll, 2);
    const pitchVal = this._fmtNum(telem.pitch, 2);
    const climbVal = this._fmtNum(telem.vertical_speed !== undefined ? telem.vertical_speed : telem.climb_rate, 2);

    this.altitude = altVal !== null ? Number(altVal) : 0.0;
    this.velocity = spdVal !== null ? Number(spdVal) : 0.0;
    this.heading = hdgVal !== null ? Number(hdgVal) : 0.0;
    this.roll = rollVal !== null ? Number(rollVal) : 0.0;
    this.pitch = pitchVal !== null ? Number(pitchVal) : 0.0;
    this.climbRate = climbVal !== null ? Number(climbVal) : 0.0;
    this.armed = Boolean(telem.armed);
    this.telemetrySource = String(telem.telemetry_source || "INTERNAL_SIMULATION").toUpperCase();
    this.flightMode = telem.flight_mode || (this.armed ? "GUIDED_NOGPS" : "DISARMED");
    const hasBattV = telem.battery_v !== undefined && telem.battery_v !== null && Number.isFinite(Number(telem.battery_v));
    const hasBattPct = telem.battery_pct !== undefined && telem.battery_pct !== null && Number.isFinite(Number(telem.battery_pct));
    this.batteryV = hasBattV ? Number(telem.battery_v) : null;
    this.batteryPct = hasBattPct ? Number(telem.battery_pct) : null;

    // Update Quick Tab 6 Digital Readouts (preserve unavailable fields as '--' instead of 0.00)
    const setElem = (id, val) => {
      const el = document.getElementById(id);
      if (el) el.textContent = val;
    };

    setElem("val-altitude", altVal !== null ? altVal : "--");
    setElem("val-speed", spdVal !== null ? spdVal : "--");
    setElem("val-dist-wp", (telem.dist_to_wp !== undefined && telem.dist_to_wp !== null) ? Number(telem.dist_to_wp).toFixed(2) : "0.00");
    setElem("val-heading", hdgVal !== null ? hdgVal : "--");
    setElem("val-vert-speed", climbVal !== null ? climbVal : "--");
    setElem("val-dist-mav", (telem.dist_to_mav !== undefined && telem.dist_to_mav !== null) ? Number(telem.dist_to_mav).toFixed(2) : "0.00");

    // Footer readouts
    const hasXY = telem.x !== null && telem.x !== undefined && telem.y !== null && telem.y !== undefined && Number.isFinite(Number(telem.x)) && Number.isFinite(Number(telem.y)) && telem.localization_verified !== false;
    setElem("val-pose", hasXY ? `(${Number(telem.x).toFixed(2)}, ${Number(telem.y).toFixed(2)})` : "(UNVERIFIED)");
    setElem("val-grid", hasXY ? (telem.grid_cell || "A1") : "UNVERIFIED");
    setElem(
      "battery-text",
      this.batteryV !== null && this.batteryPct !== null
        ? `${Math.round(this.batteryPct)}% (${this.batteryV.toFixed(1)}V)`
        : (this.batteryV !== null ? `--% (${this.batteryV.toFixed(1)}V)` : "UNAVAILABLE")
    );

    const srcBadge = document.getElementById("telemetry-source-badge");
    const mavMeta = document.getElementById("telemetry-mavlink-meta");
    if (srcBadge) {
      if (this.telemetrySource === "EXTERNAL_SITL") {
        const mst = String(telem.mavlink_status || "DISCONNECTED").toUpperCase();
        srcBadge.textContent = mst === "CONNECTED" ? "EXTERNAL SITL — SIMULATED" : (mst === "STALE" ? "STALE TELEMETRY" : mst);
        srcBadge.className = mst === "CONNECTED" ? "tag-sim" : (mst === "STALE" ? "tag-stale" : "tag-disconnected");
      } else if (this.telemetrySource === "MOCK_ROS_INTERFACE") {
        srcBadge.textContent = "MOCK ROS DATA — SIMULATED";
        srcBadge.className = "tag-sim";
      } else if (this.telemetrySource === "PHYSICAL_HARDWARE") {
        srcBadge.textContent = "PHYSICAL HARDWARE";
        srcBadge.className = "tag-ok";
      } else {
        srcBadge.textContent = "INTERNAL SIMULATION";
        srcBadge.className = "tag-sim";
      }
    }
    if (mavMeta) {
      if (this.telemetrySource === "EXTERNAL_SITL") {
        const sid = telem.mav_sysid !== null && telem.mav_sysid !== undefined ? telem.mav_sysid : "--";
        const cid = telem.mav_compid !== null && telem.mav_compid !== undefined ? telem.mav_compid : "--";
        const est = String(telem.estimator_status || "UNVERIFIED");
        const hbStr = (telem.heartbeat_age_s !== null && telem.heartbeat_age_s !== undefined) ? `${telem.heartbeat_age_s}s` : "NEVER";
        mavMeta.textContent = `Sys/Comp: ${sid}/${cid} | EKF: ${est} | HB: ${hbStr} | SIM ARMED != PHYSICAL`;
      } else if (this.telemetrySource === "MOCK_ROS_INTERFACE") {
        mavMeta.textContent = `MOCK ROS 2 | Frame: ${telem.coord_frame || "map"} | Loc: ${telem.localization_verified === false ? "UNVERIFIED" : "VALID"} | Physical != Verified`;
      } else {
        mavMeta.textContent = `Source: ${this.telemetrySource} | Frame: ${telem.coord_frame || "map"} | SIM != PHYSICAL`;
      }
    }

    // Flight mode badges
    const modeBadge = document.getElementById("flight-mode-badge");
    if (modeBadge) {
      const fmText = this.armed ? `${telem.flight_mode || "ARMED"} (SIM)` : (telem.flight_mode || "DISARMED");
      modeBadge.textContent = fmText;
      modeBadge.style.color = this.armed ? "#2ecc71" : "#e74c3c";
    }

    // Battery bar in Gauges Tab & PreFlight PM02 tag
    const battFill = document.getElementById("battery-bar-fill");
    const battReadout = document.getElementById("battery-dial-readout");
    if (battFill) battFill.style.width = `${this.batteryPct !== null ? Math.min(100, Math.max(0, this.batteryPct)) : 0}%`;
    if (battReadout) battReadout.textContent = this.batteryV !== null ? `${this.batteryV.toFixed(1)}V` : "--.-V";
    const battHealthEl = document.getElementById("health-battery");
    if (battHealthEl) {
      if (this.batteryV !== null && this.batteryPct !== null) {
        const prefix = this.operatingProfile === "SIMULATION" ? "SIM " : "";
        battHealthEl.textContent = `${prefix}${this.batteryV.toFixed(1)}V (${Math.round(this.batteryPct)}%)`;
        battHealthEl.className = this.batteryV < 20.4 && this.batteryV > 5.0 ? "tag-crit" : (this.operatingProfile === "SIMULATION" ? "tag-sim" : "tag-ok");
      } else {
        battHealthEl.textContent = "UNAVAILABLE";
        battHealthEl.className = "tag-disconnected";
      }
    }

    // Compass needle in Gauges Tab
    const compassNeedle = document.getElementById("compass-needle");
    const headingReadout = document.getElementById("gauge-heading-text");
    if (compassNeedle) compassNeedle.style.transform = `rotate(${-this.heading}deg)`;
    if (headingReadout) headingReadout.textContent = `${String(Math.round(this.heading)).padStart(3, "0")}°`;

    // Render Mission Planner PFD HUD
    this.drawAttitude();
  }

  setClock(clockStr) {
    this.elapsedTime = clockStr;
    const el = document.getElementById("pfd-overlay-clock");
    if (el) el.textContent = clockStr;
  }

  updateFailsafe(fs) {
    if (!fs || typeof fs !== "object") return;
    const badgeEl = document.getElementById("failsafe-overall-badge");
    const listEl = document.getElementById("failsafe-alerts-list");
    const calibSumEl = document.getElementById("calib-failsafe-summary");
    const sev = String(fs.overall_severity || (fs.active ? (fs.severity || "WARNING") : "NOMINAL")).toUpperCase();

    if (badgeEl) {
      badgeEl.textContent = sev;
      badgeEl.className = (sev === "CRITICAL" || sev === "ERROR")
        ? "tag-disconnected"
        : (sev === "WARNING" ? "tag-unverified" : "tag-ok");
    }
    if (calibSumEl) {
      calibSumEl.textContent = `${sev} (${Number(fs.active_count || 0)} active)`;
      calibSumEl.style.color = (sev === "CRITICAL" || sev === "ERROR") ? "#f87171" : (sev === "WARNING" ? "#facc15" : "#4ade80");
    }
    if (!listEl) return;
    listEl.textContent = "";

    const active = Array.isArray(fs.active_failsafes)
      ? fs.active_failsafes
      : (fs.failsafes && typeof fs.failsafes === "object"
        ? Object.values(fs.failsafes).filter(item => item && item.active)
        : (fs.message ? [fs] : []));

    if (active.length === 0) {
      const emptyDiv = document.createElement("div");
      emptyDiv.className = "failsafe-row";
      emptyDiv.textContent = `[${fs.operating_profile || this.operatingProfile || "SIMULATION"}] No active failsafe conditions.`;
      listEl.appendChild(emptyDiv);
      return;
    }

    active.forEach(item => {
      const row = document.createElement("div");
      row.className = "failsafe-row";

      const left = document.createElement("span");
      const itemSev = String(item.severity || "WARNING").toUpperCase();
      const src = String(item.source || "SYSTEM");
      const tsStr = String(item.time_str || (item.timestamp ? new Date(Number(item.timestamp) * 1000).toLocaleTimeString() : "--:--:--"));
      left.textContent = `[${itemSev}] [${src}] ${String(item.message || item.failsafe_type || "Failsafe active")}`;
      left.style.color = itemSev === "CRITICAL" ? "#fca5a5" : (itemSev === "ERROR" ? "#f87171" : "#fde68a");

      const right = document.createElement("span");
      right.textContent = tsStr;
      right.style.color = "#94a3b8";

      row.appendChild(left);
      row.appendChild(right);
      listEl.appendChild(row);
    });
  }

  updatePreflightReadiness(pf) {
    if (!pf || typeof pf !== "object") return;
    const banner = document.getElementById("preflight-overall-status");
    const physBadge = document.getElementById("preflight-physical-badge");
    const simBadge = document.getElementById("preflight-sim-badge");
    const calBadge = document.getElementById("preflight-calib-badge");
    const planBadge = document.getElementById("preflight-plan-badge");
    const lockBadge = document.getElementById("preflight-interlock-badge");
    const checksList = document.getElementById("preflight-checks-list");

    const physStatus = String(pf.physical_status || (pf.physical_ready ? "READY" : "NOT READY")).toUpperCase();
    if (banner && pf.overall_banner) {
      banner.textContent = String(pf.overall_banner);
      banner.style.borderColor = pf.physical_ready ? "#2ecc71" : (pf.is_simulation ? "#f59e0b" : "#ef4444");
      banner.style.color = pf.physical_ready ? "#39e75f" : (pf.is_simulation ? "#facc15" : "#fca5a5");
    }
    if (physBadge) {
      physBadge.textContent = `PHYSICAL: ${physStatus}`;
      physBadge.className = pf.physical_ready ? "tag-ok" : (physStatus === "UNVERIFIED" ? "tag-unverified" : "tag-disconnected");
    }
    if (simBadge) {
      if (pf.is_simulation) {
        simBadge.textContent = pf.simulation_ready ? "SIM: NOMINAL" : "SIM: INCOMPLETE";
        simBadge.className = "tag-sim";
      } else {
        simBadge.textContent = "SIM: DISABLED (HW)";
        simBadge.className = "tag-pending";
      }
    }
    if (calBadge) {
      const calSum = pf.calibration_summary || {};
      const allPhysCal = calSum.physical_calibrated && Object.values(calSum.physical_calibrated).some(Boolean);
      calBadge.textContent = `CALIB: ${allPhysCal ? "HW VERIFIED" : "UNVERIFIED"}`;
      calBadge.className = allPhysCal ? "tag-ok" : "tag-unverified";
    }
    if (planBadge && Array.isArray(pf.checks)) {
      const planChk = pf.checks.find(c => c.key === "mission_draft");
      const pst = planChk ? String(planChk.status || "UNVERIFIED") : "UNVERIFIED";
      planBadge.textContent = `PLAN: ${pst}`;
      planBadge.className = pst === "PASS" ? "tag-ok" : (pst === "FAIL" ? "tag-disconnected" : "tag-unverified");
    }
    if (lockBadge) {
      lockBadge.textContent = pf.physical_commands_enabled ? "CMDS: UNLOCKED" : "CMDS: PHYSICAL LOCKED";
      lockBadge.className = pf.physical_commands_enabled ? "tag-unverified" : "tag-ok";
    }

    if (checksList && Array.isArray(pf.checks)) {
      checksList.textContent = "";
      pf.checks.forEach(c => {
        const row = document.createElement("div");
        row.className = "preflight-check-row";

        const lbl = document.createElement("span");
        const reqTag = c.mandatory ? "[REQ]" : "[OPT]";
        lbl.textContent = `${reqTag} ${String(c.label || c.key)}: ${String(c.summary || "")}`;

        const st = String(c.status || "UNVERIFIED").toUpperCase();
        const tag = document.createElement("span");
        tag.textContent = st;
        tag.className = st === "PASS"
          ? "tag-ok"
          : (st === "FAIL" ? "tag-disconnected" : (st === "WARNING" || st === "UNVERIFIED" ? "tag-unverified" : "tag-pending"));

        row.appendChild(lbl);
        row.appendChild(tag);
        checksList.appendChild(row);
      });
    }
  }

  _applyStatusTag(id, statusVal) {
    const el = document.getElementById(id);
    if (!el) return;
    const s = String(statusVal || "UNVERIFIED").toUpperCase();
    el.textContent = s;
    if (s === "HEALTHY" || s === "CONNECTED" || s === "LIVE" || s === "ACTIVE") {
      el.className = "tag-ok";
    } else if (s === "SIMULATED" || s === "RUNNING") {
      el.className = "tag-sim";
    } else if (s === "STALE") {
      el.className = "tag-stale";
    } else if (s === "DEGRADED") {
      el.className = "tag-degraded";
    } else if (s === "UNVERIFIED" || s === "UNCONFIRMED") {
      el.className = "tag-unverified";
    } else if (s === "DISCONNECTED" || s === "NO_SIGNAL" || s === "DISABLED" || s === "CRITICAL" || s === "ERROR") {
      el.className = "tag-disconnected";
    } else {
      el.className = "tag-pending";
    }
  }

  updateSystemHealth(health) {
    if (!health) return;
    const profile = String(health.profile || "SIMULATION").toUpperCase();
    this.operatingProfile = profile;
    const hwAvail = Boolean(health.hardware_available);

    const modeBadge = document.getElementById("profile-mode-badge");
    if (modeBadge) {
      if (profile === "SIMULATION") {
        modeBadge.textContent = "SIMULATION";
        modeBadge.className = "mp-mode-pill mode-sim";
      } else if (hwAvail) {
        modeBadge.textContent = "HARDWARE LIVE";
        modeBadge.className = "mp-mode-pill mode-hw";
      } else {
        modeBadge.textContent = "HARDWARE (NO LINK)";
        modeBadge.className = "mp-mode-pill mode-hw-disconnected";
      }
    }

    const banner = document.getElementById("preflight-overall-status");
    if (banner) {
      if (profile === "SIMULATION") {
        banner.textContent = "🎮 SIMULATION PROFILE ACTIVE — VIRTUAL SENSORS & RF";
        banner.style.borderColor = "#f59e0b";
        banner.style.color = "#facc15";
      } else if (hwAvail) {
        banner.textContent = "✅ HARDWARE PROFILE CONNECTED — VERIFY UNCONFIRMED SENSORS";
        banner.style.borderColor = "#2ecc71";
        banner.style.color = "#39e75f";
      } else {
        banner.textContent = "⛔ HARDWARE PROFILE: PIXHAWK 6C / SiK RF DISCONNECTED — CONTROLS LOCKED";
        banner.style.borderColor = "#ef4444";
        banner.style.color = "#fca5a5";
      }
    }

    this._applyStatusTag("health-hailo", health.ai_accelerator_status);
    this._applyStatusTag("health-mlx90640", health.thermal_array_status || health.thermal_camera_status);
    this._applyStatusTag("health-pixhawk", health.flight_controller_status);
    this._applyStatusTag("health-imu", health.flight_controller_status === "CONNECTED" ? "CALIBRATED" : health.flight_controller_status);

    const opt = health.optional_sensors || {};
    this._applyStatusTag("health-lidar", opt.lidar || health.lidar_status);
    this._applyStatusTag("health-rgb", opt.rgb_camera || health.rgb_camera_status);
    this._applyStatusTag("health-stereo", opt.stereo_camera || health.stereo_camera_status);
    this._applyStatusTag("health-flow", opt.optical_flow || health.optical_flow_status);
    this._applyStatusTag("health-range", opt.downward_rangefinder || health.rangefinder_status);

    // Detailed Hailo, MLX90640, and Freshness strips (strictly textContent)
    const hailoDetail = document.getElementById("hw-hailo-detail");
    if (hailoDetail && health.hailo_status && typeof health.hailo_status === "object") {
      const hs = health.hailo_status;
      const rt = hs.runtime_available ? "HailoRT YES" : "HailoRT MISSING";
      const hef = hs.model_artifact_available ? "HEF READY" : "HEF MISSING";
      const fpsStr = hs.fps !== null && hs.fps !== undefined ? `${hs.fps} FPS` : "N/A";
      const latStr = hs.latency_ms !== null && hs.latency_ms !== undefined ? `${hs.latency_ms}ms` : "N/A";
      const errSuffix = hs.error_status ? ` | ${hs.error_status}` : "";
      hailoDetail.textContent = `Backend: ${hs.active_backend || "UNAVAILABLE"} | ${rt} | ${hef} | ${fpsStr} (${latStr})${errSuffix}`;
    }

    const mlxDetail = document.getElementById("hw-mlx-detail");
    if (mlxDetail && health.thermal_status_detail && typeof health.thermal_status_detail === "object") {
      const td = health.thermal_status_detail;
      if (td.min_temp_c !== null && td.min_temp_c !== undefined && td.max_temp_c !== null && td.max_temp_c !== undefined) {
        const amb = td.ambient_temp_c !== null && td.ambient_temp_c !== undefined ? `${td.ambient_temp_c}°C` : "N/A";
        mlxDetail.textContent = `MLX90640 32×24 [${td.status}]: ${td.min_temp_c}..${td.max_temp_c}°C (Amb: ${amb}) | Heat Candidates: ${td.candidate_count || 0} (Unconfirmed) | ${td.freshness || "NO_DATA"}`;
      } else {
        mlxDetail.textContent = `MLX90640 32×24 [${td.status || "DISCONNECTED"}]: ${td.error_reason || "Temperature matrix UNAVAILABLE"}`;
      }
    }

    const freshDetail = document.getElementById("hw-freshness-detail");
    if (freshDetail) {
      const tTelem = health.last_telemetry_time ? new Date(Number(health.last_telemetry_time) * 1000).toLocaleTimeString() : "NEVER";
      const subs = health.subsystems || {};
      const staleNames = Object.keys(subs).filter(k => subs[k] && subs[k].health_status === "STALE");
      const staleNote = staleNames.length > 0 ? ` | STALE: ${staleNames.join(", ")}` : "";
      freshDetail.textContent = `Profile: ${profile} | HW Avail: ${hwAvail ? "YES" : "NO"} | Last Telem: ${tTelem}${staleNote}`;
    }

    if (health.resource_summary && typeof health.resource_summary === "object" && Object.keys(health.resource_summary).length > 0) {
      this.updateResourceStatus(health.resource_summary);
    }

    const rbEl = document.getElementById("health-rulebook-comp");
    const rbDet = document.getElementById("hw-rulebook-detail");
    if (rbEl && health.subsystems && health.subsystems.preflight_rulebook) {
      rbEl.textContent = String(health.subsystems.preflight_rulebook.status || "UNVERIFIED");
    }
    if (rbDet && health.rulebook_compliance) {
      const rc = health.rulebook_compliance;
      rbDet.textContent = `AUW: ${rc.measured_auw_kg ?? "UNVERIFIED"} / ${rc.max_auw_kg || 10}kg | Guards: ${rc.propeller_guards_verified ? "VERIFIED" : "UNVERIFIED"} | GNSS: OFF`;
    }

    // Never display simulated hardware readings when HARDWARE mode is disconnected
    if (profile === "HARDWARE" && !hwAvail) {
      const battText = document.getElementById("battery-text");
      const battDial = document.getElementById("battery-dial-readout");
      const battFill = document.getElementById("battery-bar-fill");
      const battHealth = document.getElementById("health-battery");
      if (battText) battText.textContent = "--% (--.-V)";
      if (battDial) battDial.textContent = "--.-V";
      if (battFill) battFill.style.width = "0%";
      if (battHealth) {
        battHealth.textContent = "DISCONNECTED";
        battHealth.className = "tag-disconnected";
      }
    }
  }

  updateTelemetrySourceStatus(src) {
    if (!src || typeof src !== "object") return;
    const tsrc = String(src.telemetry_source || "INTERNAL_SIMULATION").toUpperCase();
    this.telemetrySource = tsrc;
    const badgeText = String(src.display_badge || tsrc);
    const sitl = src.sitl || {};
    const ros = src.ros || {};
    const connSt = String(sitl.connection_state || "DISCONNECTED").toUpperCase();
    const rosConnSt = String(ros.connection_state || "DISCONNECTED").toUpperCase();

    const applyPill = (el) => {
      if (!el) return;
      el.textContent = badgeText;
      if (badgeText.includes("STALE")) el.className = "tag-stale";
      else if (badgeText.includes("DISCONNECTED") || badgeText.includes("ERROR")) el.className = "tag-disconnected";
      else if (badgeText.includes("INTERNAL") || badgeText.includes("EXTERNAL SITL") || badgeText.includes("MOCK ROS")) el.className = "tag-sim";
      else el.className = "tag-ok";
    };
    applyPill(document.getElementById("telemetry-source-badge"));
    applyPill(document.getElementById("sitl-source-badge"));
    applyPill(document.getElementById("config-telemetry-source-badge"));

    const setTxt = (id, v) => {
      const el = document.getElementById(id);
      if (el) el.textContent = v;
    };
    if (tsrc === "MOCK_ROS_INTERFACE") {
      setTxt("sitl-conn-status", `MOCK ROS (${rosConnSt})`);
      setTxt("sitl-last-hb", ros.last_message_type ? String(ros.last_message_type) : "NONE");
      setTxt("sitl-last-pkt", (ros.packet_age_s !== null && ros.packet_age_s !== undefined) ? `${ros.packet_age_s}s ago (RX:${ros.packets_received || 0} / REJ:${ros.packets_rejected || 0})` : `NEVER (RX:${ros.packets_received || 0})`);
      setTxt("sitl-ids", `Schema: ${ros.schema_version || "nidar.ros2.v1"}`);
      const regs = ros.latest_regions || {};
      setTxt("sitl-ekf-status", `Regions R:${regs.rooms_count || 0} C:${regs.corridors_count || 0} J:${regs.junctions_count || 0}`);
      setTxt("sitl-tx-count", `${Number(ros.outbound_tx_count || 0)} (MOCK READ-ONLY)`);
    } else {
      setTxt("sitl-conn-status", tsrc === "EXTERNAL_SITL" ? connSt : "STANDBY (INTERNAL SIM)");
      setTxt("sitl-last-hb", (sitl.heartbeat_age_s !== null && sitl.heartbeat_age_s !== undefined) ? `${sitl.heartbeat_age_s}s ago` : "NEVER");
      setTxt("sitl-last-pkt", (sitl.packet_age_s !== null && sitl.packet_age_s !== undefined) ? `${sitl.packet_age_s}s ago (RX:${sitl.packets_received || 0})` : `NEVER (RX:${sitl.packets_received || 0})`);
      setTxt("sitl-ids", (sitl.mav_sysid !== null && sitl.mav_sysid !== undefined) ? `${sitl.mav_sysid} / ${sitl.mav_compid ?? "--"}` : "-- / --");
      setTxt("sitl-ekf-status", `${sitl.estimator_status || "UNVERIFIED"} | Sys:${sitl.system_status || "UNAVAILABLE"}`);
      setTxt("sitl-tx-count", `${Number(sitl.outbound_tx_count || 0)} (READ-ONLY)`);
    }

    const sel = document.getElementById("select-telemetry-source");
    if (sel && (tsrc === "INTERNAL_SIMULATION" || tsrc === "EXTERNAL_SITL" || tsrc === "MOCK_ROS_INTERFACE")) {
      sel.value = tsrc;
    }
    const epEl = document.getElementById("input-sitl-endpoint");
    if (epEl && src.endpoint && document.activeElement !== epEl) {
      epEl.value = String(src.endpoint);
    }
    const chkTx = document.getElementById("chk-sitl-transform-verified");
    if (chkTx) {
      chkTx.checked = Boolean(sitl.frame_transform && sitl.frame_transform.verified);
    }
    const logEl = document.getElementById("sitl-statustext-log");
    if (logEl && Array.isArray(sitl.status_texts)) {
      logEl.textContent = "";
      sitl.status_texts.slice(-6).forEach(item => {
        const line = document.createElement("div");
        line.textContent = `[MAV:${item.severity ?? 6}] ${String(item.text || "")}`;
        logEl.appendChild(line);
      });
    }
  }

  updateResourceStatus(res) {
    if (!res) return;
    const cpu = res.cpu_pct !== undefined ? `${Number(res.cpu_pct).toFixed(0)}%` : "--%";
    const ram = res.ram_pct !== undefined ? `${Number(res.ram_pct).toFixed(0)}%` : "--%";
    const ramMb = res.ram_used_mb ? `${Math.round(res.ram_used_mb)}/${Math.round(res.ram_total_mb || 0)}MB` : "";
    const temp = res.temperature_c !== null && res.temperature_c !== undefined ? `${Number(res.temperature_c).toFixed(1)}°C` : "N/A";
    const status = String(res.status || "NOMINAL").toUpperCase();

    const rpiTag = document.getElementById("health-rpi5");
    if (rpiTag) {
      const srcLabel = res.is_raspberry_pi ? "RPi 5" : (res.data_source || res.platform || "DEV HOST");
      rpiTag.textContent = `${srcLabel}: ${status}`;
      rpiTag.className = status === "CRITICAL" ? "tag-crit" : (status === "WARNING" ? "tag-unverified" : (res.is_raspberry_pi ? "tag-ok" : "tag-unverified"));
    }
    const hostMetaEl = document.getElementById("hw-host-meta");
    if (hostMetaEl) {
      const up = res.uptime_sec !== null && res.uptime_sec !== undefined ? `${Math.round(Number(res.uptime_sec))}s` : "N/A";
      const arch = res.architecture || res.arch || "--";
      const osPlat = res.os_platform || res.platform || "--";
      const warnTxt = Array.isArray(res.warnings) && res.warnings.length > 0 ? ` | Warn: ${res.warnings[0]}` : "";
      hostMetaEl.textContent = `Source: ${res.data_source || "UNKNOWN"} | ${osPlat} (${arch}) | Up: ${up}${warnTxt}`;
    }
    const cpuEl = document.getElementById("hw-cpu-pct");
    const ramEl = document.getElementById("hw-ram-pct");
    const tempEl = document.getElementById("hw-cpu-temp");
    if (cpuEl) cpuEl.textContent = cpu;
    if (ramEl) ramEl.textContent = ramMb ? `${ram} (${ramMb})` : ram;
    if (tempEl) tempEl.textContent = temp;

    const footerEl = document.getElementById("footer-resource-badge");
    if (footerEl) {
      footerEl.textContent = `${cpu} / ${ram}`;
      footerEl.style.color = status === "CRITICAL" ? "#ef4444" : (status === "WARNING" ? "#facc15" : "#38bdf8");
    }
  }

  updateAutonomy(auto) {
    // Handled in app.js
  }

  /**
   * Renders the authentic Mission Planner Primary Flight Display (PFD) HUD.
   */
  drawAttitude() {
    if (!this.ctx || !this.canvas) return;
    const ctx = this.ctx;
    const W = this.canvas.width;
    const H = this.canvas.height;
    const cx = W / 2;
    const cy = H / 2;

    ctx.clearRect(0, 0, W, H);

    // 1. SKY & GROUND RECTANGLE TRANSFORMED BY ROLL & PITCH
    ctx.save();
    ctx.beginPath();
    ctx.rect(0, 0, W, H);
    ctx.clip();

    ctx.translate(cx, cy);
    ctx.rotate((-this.roll * Math.PI) / 180.0);

    // Pitch pixels (approx 2.4 px per degree of pitch)
    const pitchOffset = Math.max(-H * 1.5, Math.min(H * 1.5, this.pitch * 2.4));

    // Sky: Realistic Aviator Blue
    const skyGrad = ctx.createLinearGradient(0, -H * 2, 0, pitchOffset);
    skyGrad.addColorStop(0, "#1266a8");
    skyGrad.addColorStop(1, "#2189d9");
    ctx.fillStyle = skyGrad;
    ctx.fillRect(-W * 2, -H * 2, W * 4, H * 2 + pitchOffset);

    // Ground: Realistic Earth Olive/Brown
    const gndGrad = ctx.createLinearGradient(0, pitchOffset, 0, H * 2);
    gndGrad.addColorStop(0, "#5b8422");
    gndGrad.addColorStop(1, "#446417");
    ctx.fillStyle = gndGrad;
    ctx.fillRect(-W * 2, pitchOffset, W * 4, H * 2);

    // Horizon Line (Crisp White)
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(-W * 2, pitchOffset);
    ctx.lineTo(W * 2, pitchOffset);
    ctx.stroke();

    // 2. PITCH LADDER RUNGS (-20, -10, 0, 10, 20)
    ctx.lineWidth = 1.8;
    ctx.font = "bold 11px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";

    for (let deg = -30; deg <= 30; deg += 5) {
      if (deg === 0) continue;
      const yPos = pitchOffset - deg * 2.4;
      if (yPos < -H || yPos > H) continue;

      const isMajor = deg % 10 === 0;
      const rungWidth = isMajor ? 54 : 26;

      ctx.strokeStyle = "rgba(255, 255, 255, 0.85)";
      ctx.beginPath();

      if (deg > 0) {
        // Positive pitch: solid line with down-tick at ends
        ctx.moveTo(-rungWidth / 2, yPos);
        ctx.lineTo(rungWidth / 2, yPos);
        ctx.moveTo(-rungWidth / 2, yPos);
        ctx.lineTo(-rungWidth / 2, yPos + 4);
        ctx.moveTo(rungWidth / 2, yPos);
        ctx.lineTo(rungWidth / 2, yPos + 4);
      } else {
        // Negative pitch: dashed lines
        ctx.setLineDash([4, 4]);
        ctx.moveTo(-rungWidth / 2, yPos);
        ctx.lineTo(rungWidth / 2, yPos);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.beginPath();
        ctx.moveTo(-rungWidth / 2, yPos);
        ctx.lineTo(-rungWidth / 2, yPos - 4);
        ctx.moveTo(rungWidth / 2, yPos);
        ctx.lineTo(rungWidth / 2, yPos - 4);
      }
      ctx.stroke();

      // Degree labels beside major rungs
      if (isMajor) {
        ctx.fillStyle = "#ffffff";
        ctx.fillText(String(Math.abs(deg)), -rungWidth / 2 - 14, yPos);
        ctx.fillText(String(Math.abs(deg)), rungWidth / 2 + 14, yPos);
      }
    }

    ctx.restore();

    // 3. ROLL ANGLE INDICATOR ARC AT TOP
    ctx.save();
    ctx.translate(cx, cy);
    const arcRadius = Math.min(cx, cy) - 25;
    ctx.strokeStyle = "rgba(255, 255, 255, 0.75)";
    ctx.lineWidth = 1.5;

    // Arc
    ctx.beginPath();
    ctx.arc(0, 0, arcRadius, (-140 * Math.PI) / 180, (-40 * Math.PI) / 180);
    ctx.stroke();

    // Roll tick marks at -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 deg
    const rollTicks = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60];
    for (const ang of rollTicks) {
      const rad = ((ang - 90) * Math.PI) / 180;
      const isMajor = ang % 30 === 0 || ang === 0;
      const len = isMajor ? 8 : 4;
      const x1 = Math.cos(rad) * arcRadius;
      const y1 = Math.sin(rad) * arcRadius;
      const x2 = Math.cos(rad) * (arcRadius + len);
      const y2 = Math.sin(rad) * (arcRadius + len);

      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();
    }

    // Roll Pointer Triangle (rotates with aircraft roll)
    ctx.rotate((-this.roll * Math.PI) / 180.0);
    ctx.fillStyle = "#f39c12";
    ctx.beginPath();
    ctx.moveTo(0, -arcRadius + 2);
    ctx.lineTo(-6, -arcRadius + 12);
    ctx.lineTo(6, -arcRadius + 12);
    ctx.closePath();
    ctx.fill();

    ctx.restore();

    // 4. CENTER AIRCRAFT WATERLINE CROSSHAIR (ORANGE / RED)
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = "#e74c3c";
    ctx.fillStyle = "#e74c3c";
    ctx.lineWidth = 3.0;

    // Left wing
    ctx.beginPath();
    ctx.moveTo(-45, 0);
    ctx.lineTo(-14, 0);
    ctx.lineTo(-14, 8);
    ctx.stroke();

    // Right wing
    ctx.beginPath();
    ctx.moveTo(45, 0);
    ctx.lineTo(14, 0);
    ctx.lineTo(14, 8);
    ctx.stroke();

    // Center dot / pip
    ctx.beginPath();
    ctx.arc(0, 0, 3, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // 5. TOP COMPASS HEADING TAPE
    this._drawHeadingTape(ctx, W);

    // 6. LEFT AIRSPEED TAPE & RIGHT ALTITUDE TAPE
    this._drawAirspeedTape(ctx, H);
    this._drawAltitudeTape(ctx, W, H);

    // 7. CENTER STATUS TEXT: "DISARMED" (RED) / "ARMED" (GREEN)
    ctx.save();
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.font = "900 24px 'Segoe UI', Arial, sans-serif";
    ctx.shadowColor = "#000000";
    ctx.shadowBlur = 6;
    ctx.shadowOffsetX = 0;
    ctx.shadowOffsetY = 2;

    if (!this.armed) {
      ctx.fillStyle = "#ff2222";
      ctx.fillText("DISARMED", cx, cy - 25);
    } else {
      ctx.fillStyle = "#00ff00";
      ctx.fillText("ARMED", cx, cy - 25);
    }
    ctx.restore();

    // 8. HUD FLIGHT OVERLAY TEXTS (EXACT MISSION PLANNER HUD FOOTER)
    ctx.save();
    ctx.font = "bold 10.5px Consolas, monospace";
    ctx.shadowColor = "#000000";
    ctx.shadowBlur = 4;

    // Bottom Left
    ctx.textAlign = "left";
    ctx.fillStyle = "#ffffff";
    ctx.fillText("AS 0.0m/s", 8, H - 38);
    ctx.fillText(`GS ${this.velocity.toFixed(1)}m/s`, 8, H - 24);

    // Bottom Center (Flight Status Line 1)
    ctx.textAlign = "center";
    if (!this.armed) {
      ctx.fillStyle = "#ff3333";
      ctx.fillText("Not Ready to Arm", cx, H - 34);
    } else {
      ctx.fillStyle = "#00ff66";
      ctx.fillText(`ARMED - ${this.flightMode}`, cx, H - 34);
    }

    // Bottom Center (Flight Status Line 2: Battery & Sensors)
    ctx.fillStyle = "#ffea00";
    const bvStr = (this.batteryV !== null && this.batteryV !== undefined && Number.isFinite(Number(this.batteryV)))
      ? `${Number(this.batteryV).toFixed(1)}V`
      : "--.-V";
    const bpStr = (this.batteryPct !== null && this.batteryPct !== undefined && Number.isFinite(Number(this.batteryPct)))
      ? `${Math.round(Number(this.batteryPct))}%`
      : "--%";
    const batStr = `Bat ${bvStr} ${bpStr}`;
    ctx.fillText(`${batStr}  EKF  GPS: ${this.telemetrySource === "EXTERNAL_SITL" ? "SITL" : "No GPS"}`, cx, H - 18);

    // Bottom Right
    ctx.textAlign = "right";
    ctx.fillStyle = "#ffffff";
    ctx.fillText("Unknown", W - 8, H - 38);
    ctx.fillText("0m>0", W - 8, H - 24);

    ctx.restore();
  }

  _drawHeadingTape(ctx, W) {
    ctx.save();
    const tapeY = 0;
    const tapeH = 22;

    // Background translucent bar
    ctx.fillStyle = "rgba(0, 0, 0, 0.55)";
    ctx.fillRect(0, tapeY, W, tapeH);

    ctx.strokeStyle = "rgba(255, 255, 255, 0.4)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, tapeH);
    ctx.lineTo(W, tapeH);
    ctx.stroke();

    // Center Index Arrow (Red)
    ctx.fillStyle = "#e74c3c";
    ctx.beginPath();
    ctx.moveTo(W / 2 - 5, 0);
    ctx.lineTo(W / 2 + 5, 0);
    ctx.lineTo(W / 2, 8);
    ctx.closePath();
    ctx.fill();

    // Heading labels (every 15 deg)
    ctx.font = "bold 9.5px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";

    const pxPerDeg = 2.8;
    const centerHdg = (this.heading % 360 + 360) % 360;

    for (let deg = -180; deg <= 540; deg += 5) {
      const normDeg = (deg % 360 + 360) % 360;
      const diff = deg - centerHdg;
      const x = W / 2 + diff * pxPerDeg;

      if (x < -20 || x > W + 20) continue;

      const is15 = normDeg % 15 === 0;
      const tickH = is15 ? 6 : 3;

      ctx.strokeStyle = "#ffffff";
      ctx.beginPath();
      ctx.moveTo(x, tapeH - tickH);
      ctx.lineTo(x, tapeH);
      ctx.stroke();

      if (is15) {
        let label = String(normDeg).padStart(3, "0");
        if (normDeg === 0) label = "N";
        else if (normDeg === 45) label = "NE";
        else if (normDeg === 90) label = "E";
        else if (normDeg === 135) label = "SE";
        else if (normDeg === 180) label = "S";
        else if (normDeg === 225) label = "SW";
        else if (normDeg === 270) label = "W";
        else if (normDeg === 315) label = "NW";

        ctx.fillStyle = normDeg % 90 === 0 ? "#f1c40f" : "#ffffff";
        ctx.fillText(label, x, 10);
      }
    }

    ctx.restore();
  }

  _drawAirspeedTape(ctx, H) {
    ctx.save();
    const tapeW = 34;
    const startY = 30;
    const endY = H - 46;
    const tapeH = endY - startY;
    const cy = startY + tapeH / 2;

    ctx.fillStyle = "rgba(0, 0, 0, 0.4)";
    ctx.fillRect(0, startY, tapeW, tapeH);

    ctx.strokeStyle = "rgba(255, 255, 255, 0.3)";
    ctx.strokeRect(0, startY, tapeW, tapeH);

    // Ticks: 10, 5, 0, -5, -10
    ctx.font = "bold 9px Consolas, monospace";
    ctx.fillStyle = "#ffffff";
    ctx.textAlign = "left";

    const marks = [10, 5, 0, -5, -10];
    for (const m of marks) {
      const y = cy - (m - this.velocity) * 4.5;
      if (y >= startY && y <= endY) {
        ctx.strokeStyle = "rgba(255, 255, 255, 0.6)";
        ctx.beginPath();
        ctx.moveTo(tapeW - 8, y);
        ctx.lineTo(tapeW, y);
        ctx.stroke();

        ctx.fillText(String(m), 4, y + 3);
      }
    }

    // Current Speed Readout Box
    ctx.fillStyle = "#000000";
    ctx.strokeStyle = "#39e75f";
    ctx.lineWidth = 1.5;
    ctx.fillRect(1, cy - 9, tapeW + 8, 18);
    ctx.strokeRect(1, cy - 9, tapeW + 8, 18);

    ctx.fillStyle = "#39e75f";
    ctx.font = "bold 10px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.fillText(`${this.velocity.toFixed(0)}m/s`, tapeW / 2 + 4, cy + 4);

    ctx.restore();
  }

  _drawAltitudeTape(ctx, W, H) {
    ctx.save();
    const tapeW = 34;
    const startX = W - tapeW;
    const startY = 30;
    const endY = H - 46;
    const tapeH = endY - startY;
    const cy = startY + tapeH / 2;

    ctx.fillStyle = "rgba(0, 0, 0, 0.4)";
    ctx.fillRect(startX, startY, tapeW, tapeH);

    ctx.strokeStyle = "rgba(255, 255, 255, 0.3)";
    ctx.strokeRect(startX, startY, tapeW, tapeH);

    // Ticks: 10, 5, 0, -5, -10
    ctx.font = "bold 9px Consolas, monospace";
    ctx.fillStyle = "#ffffff";
    ctx.textAlign = "right";

    const marks = [10, 5, 0, -5, -10];
    for (const m of marks) {
      const y = cy - (m - this.altitude) * 4.5;
      if (y >= startY && y <= endY) {
        ctx.strokeStyle = "rgba(255, 255, 255, 0.6)";
        ctx.beginPath();
        ctx.moveTo(startX, y);
        ctx.lineTo(startX + 8, y);
        ctx.stroke();

        ctx.fillText(String(m), W - 4, y + 3);
      }
    }

    // Current Altitude Readout Box
    ctx.fillStyle = "#000000";
    ctx.strokeStyle = "#00e5ff";
    ctx.lineWidth = 1.5;
    ctx.fillRect(startX - 8, cy - 9, tapeW + 7, 18);
    ctx.strokeRect(startX - 8, cy - 9, tapeW + 7, 18);

    ctx.fillStyle = "#00e5ff";
    ctx.font = "bold 10px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.fillText(`${this.altitude.toFixed(0)}m`, startX + tapeW / 2 - 4, cy + 4);

    ctx.restore();
  }
}

window.GCSTelemetryView = GCSTelemetryView;
