/**
 * Authentic Mission Planner 1.3.83 Satellite & 2D SLAM Rescue Map Canvas Renderer.
 * Supports:
 * - High-Fidelity Satellite Earth Landscape & Bathymetry Backdrop (exact match to screenshot)
 * - 2D SLAM Occupancy Grid (20m x 20m arena, 5cm/pixel resolution, walls, free cells)
 * - Heading Vectors: Current Heading (Red), Direct to WP (Orange), Target Heading (Green), GPS Track (Black)
 * - Interactive Pan, Drag, Zoom Slider synchronization (1.0x to 25.0x)
 * - Survivor Rescue Pins (S01-S06), Planned A* Path, Frontiers, and Corridors
 */
class GCSMapRenderer {
  constructor(canvasId = "map-canvas", readoutId = "map-coord-readout") {
    this.canvas = document.getElementById(canvasId);
    this.ctx = this.canvas ? this.canvas.getContext("2d") : null;
    this.readout = document.getElementById(readoutId);

    // Map Dimensions (NIDAR AirMouse Rulebook v2.2: max 15m x 15m, 1m cells, proposed A1-O15)
    this.arenaWidth = 15.0;
    this.arenaHeight = 15.0;
    this.cellSize = 1.0;
    this.originX = 0.0;
    this.originY = 0.0;
    this.numCols = 15;
    this.numRows = 15;
    this.rowLetters = "ABCDEFGHIJKLMNO";
    this.launchZoneBounds = { min_x: 0.1952, min_y: -0.8548, max_x: 0.8048, max_y: -0.2452, center_x: 0.5, center_y: -0.55 };
    this.entryExitPoint = { x: 0.5, y: 0.0 };
    this.referenceArena = null;
    this.showReferenceOverlay = true;
    this.competitionLocked = false;
    this._hasInitialFit = false;

    // View Transformation (Zoom & Pan)
    this.zoomLevel = 4.0;
    this.scale = 35.0; // pixels per meter
    this.offsetX = 200.0;
    this.offsetY = 180.0;

    // View Layer Mode: "satellite", "slam", or "hybrid"
    this.layerMode = "slam";

    // Drone State
    this.droneX = 0.5;
    this.droneY = -0.55;
    this.droneYaw = 0.0; // degrees
    this.poseVerified = true;
    this.targetYaw = 0.0;
    this.wpX = 0.5;
    this.wpY = 0.5;
    this.trail = [];

    // SLAM & Autonomous Overlays
    this.survivors = new Map();
    this.occupiedCells = [];
    this.freeCells = [];
    this.plannedPath = [];
    this.failsafePath = [];
    this.frontiers = [];
    this.corridors = [];

    // Toggles
    this.followDrone = false;
    this.showGrid = true;
    this.showTrail = true;
    this.showPath = true;

    // Mouse Interaction
    this.isDragging = false;
    this.lastMouseX = 0;
    this.lastMouseY = 0;

    // Isolated Historical Replay Presentation State (never mutates live data)
    this.replayMode = false;
    this.replayState = null;

    this._initEvents();
    this._initSatelliteTexture();
    this._resizeCanvas();
    this.fitToView();
    this._startRenderLoop();
  }

  _initEvents() {
    if (!this.canvas) return;

    window.addEventListener("resize", () => {
      this._resizeCanvas();
    });

    const parent = this.canvas.parentElement;
    if (parent && window.ResizeObserver) {
      new ResizeObserver(() => this._resizeCanvas()).observe(parent);
    }

    // Pan via Drag
    this.canvas.addEventListener("mousedown", (e) => {
      this.isDragging = true;
      this.lastMouseX = e.clientX;
      this.lastMouseY = e.clientY;
    });

    window.addEventListener("mousemove", (e) => {
      if (!this.isDragging) return;
      const dx = e.clientX - this.lastMouseX;
      const dy = e.clientY - this.lastMouseY;
      this.offsetX += dx;
      this.offsetY += dy;
      this.lastMouseX = e.clientX;
      this.lastMouseY = e.clientY;
      this.followDrone = false;
      const chk = document.getElementById("chk-follow-drone");
      if (chk) chk.checked = false;
    });

    window.addEventListener("mouseup", () => {
      this.isDragging = false;
    });

    // Zoom via Mouse Wheel
    this.canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      const zoomFactor = e.deltaY < 0 ? 1.15 : 0.87;
      this.setZoom(this.zoomLevel * zoomFactor, e.clientX, e.clientY);
    });

    // Zoom Slider UI Control in Top Right
    const zoomRange = document.getElementById("mp-zoom-range");
    const zoomInBtn = document.getElementById("btn-map-zoom-in");
    const zoomOutBtn = document.getElementById("btn-map-zoom-out");

    if (zoomRange) {
      zoomRange.addEventListener("input", (e) => {
        this.setZoom(parseFloat(e.target.value));
      });
    }
    if (zoomInBtn) {
      zoomInBtn.addEventListener("click", () => {
        this.setZoom(this.zoomLevel * 1.25);
      });
    }
    if (zoomOutBtn) {
      zoomOutBtn.addEventListener("click", () => {
        this.setZoom(this.zoomLevel * 0.8);
      });
    }

    // Layer Buttons
    const btnSat = document.getElementById("btn-layer-sat");
    const btnSlam = document.getElementById("btn-layer-slam");
    const btnHybrid = document.getElementById("btn-layer-hybrid");
    const setLayer = (mode, btn) => {
      this.layerMode = mode;
      [btnSat, btnSlam, btnHybrid].forEach(b => b && b.classList.remove("active"));
      if (btn) btn.classList.add("active");
    };

    if (btnSat) btnSat.addEventListener("click", () => setLayer("satellite", btnSat));
    if (btnSlam) btnSlam.addEventListener("click", () => setLayer("slam", btnSlam));
    if (btnHybrid) btnHybrid.addEventListener("click", () => setLayer("hybrid", btnHybrid));

    // Fit View Button
    const fitBtn = document.getElementById("btn-map-fit");
    if (fitBtn) fitBtn.addEventListener("click", () => this.fitToView());

    // Auto Pan Checkbox
    const chkAutoPan = document.getElementById("chk-follow-drone");
    if (chkAutoPan) {
      chkAutoPan.addEventListener("change", (e) => {
        this.followDrone = e.target.checked;
      });
    }
  }

  _resizeCanvas() {
    if (!this.canvas) return;
    const parent = this.canvas.parentElement;
    if (parent) {
      this.canvas.width = parent.clientWidth;
      this.canvas.height = parent.clientHeight;
      if (!this._hasInitialFit && this.canvas.width > 50 && this.canvas.height > 50 && !this.followDrone) {
        this.fitToView();
        this._hasInitialFit = true;
      }
    }
  }

  setZoom(val, pivotX = null, pivotY = null) {
    const clamped = Math.max(1.0, Math.min(25.0, val));
    const factor = clamped / this.zoomLevel;
    this.zoomLevel = clamped;
    this.scale = 35.0 * (this.zoomLevel / 4.0);

    const zoomRange = document.getElementById("mp-zoom-range");
    const zoomVal = document.getElementById("mp-zoom-val");
    if (zoomRange) zoomRange.value = this.zoomLevel.toFixed(1);
    if (zoomVal) zoomVal.textContent = this.zoomLevel.toFixed(1);

    if (pivotX !== null && pivotY !== null && this.canvas) {
      const rect = this.canvas.getBoundingClientRect();
      const cx = pivotX - rect.left;
      const cy = pivotY - rect.top;
      this.offsetX = cx - (cx - this.offsetX) * factor;
      this.offsetY = cy - (cy - this.offsetY) * factor;
    }
  }

  fitToView() {
    if (!this.canvas) return;
    const W = Math.max(200, this.canvas.width || 800);
    const H = Math.max(200, this.canvas.height || 600);
    const totalW = this.arenaWidth + 1.4;
    const totalH = this.arenaHeight + 2.6;
    const targetScale = Math.max(8.0, Math.min(W / totalW, H / totalH));
    this.scale = targetScale;
    this.zoomLevel = Math.max(1.0, Math.min(25.0, (targetScale / 35.0) * 4.0));
    const cx = this.arenaWidth * 0.5;
    const cy = (this.arenaHeight - 1.6) * 0.5;
    this.offsetX = W / 2 - (cx * this.scale);
    this.offsetY = H / 2 + (cy * this.scale);
    const zoomRange = document.getElementById("mp-zoom-range");
    const zoomVal = document.getElementById("mp-zoom-val");
    if (zoomRange) zoomRange.value = this.zoomLevel.toFixed(1);
    if (zoomVal) zoomVal.textContent = this.zoomLevel.toFixed(1);
  }

  updateDronePose(x, y, yaw, telem = null) {
    const validXY = (
      x !== null && x !== undefined && y !== null && y !== undefined
      && Number.isFinite(Number(x)) && Number.isFinite(Number(y))
      && !(telem && telem.localization_verified === false)
    );
    if (!validXY) {
      this.poseVerified = false;
      if (yaw !== null && yaw !== undefined && Number.isFinite(Number(yaw))) {
        this.droneYaw = Number(yaw);
      }
      this._updateCoordReadout();
      return;
    }
    this.poseVerified = true;
    this.droneX = Number(x);
    this.droneY = Number(y);
    this.droneYaw = Number.isFinite(Number(yaw)) ? Number(yaw) : this.droneYaw;

    // Append to black flight track (downsample)
    if (this.trail.length === 0) {
      this.trail.push({ x: this.droneX, y: this.droneY });
    } else {
      const last = this.trail[this.trail.length - 1];
      const dist = Math.hypot(this.droneX - last.x, this.droneY - last.y);
      if (dist >= 0.15) {
        this.trail.push({ x: this.droneX, y: this.droneY });
        if (this.trail.length > 500) this.trail.shift();
      }
    }

    if (this.followDrone && this.canvas) {
      this.offsetX = this.canvas.width / 2 - (this.droneX * this.scale);
      this.offsetY = this.canvas.height / 2 + (this.droneY * this.scale);
    }

    this._updateCoordReadout();
  }

  updateMapData(mapData) {
    if (mapData.occupied_cells) this.occupiedCells = mapData.occupied_cells;
    if (mapData.free_cells) this.freeCells = mapData.free_cells;
  }

  updatePlannedPath(path) {
    this.plannedPath = path || [];
    if (this.plannedPath.length > 0) {
      const target = this.plannedPath[this.plannedPath.length - 1];
      this.wpX = target[0];
      this.wpY = target[1];
    }
  }

  updateFrontiers(frontiers) {
    this.frontiers = frontiers || [];
  }

  updateFailsafePath(path) {
    this.failsafePath = path || [];
  }

  updateCorridors(corridors) {
    this.corridors = corridors || [];
  }

  updateGridConfig(cfg) {
    if (!cfg || typeof cfg !== "object") return;
    if (Number.isFinite(Number(cfg.grid_width_meters)) && Number(cfg.grid_width_meters) > 0) {
      this.arenaWidth = Number(cfg.grid_width_meters);
    }
    if (Number.isFinite(Number(cfg.grid_height_meters)) && Number(cfg.grid_height_meters) > 0) {
      this.arenaHeight = Number(cfg.grid_height_meters);
    }
    if (Number.isFinite(Number(cfg.cell_size_meters)) && Number(cfg.cell_size_meters) >= 0.1) {
      this.cellSize = Number(cfg.cell_size_meters);
    }
    if (Number.isFinite(Number(cfg.origin_x))) this.originX = Number(cfg.origin_x);
    if (Number.isFinite(Number(cfg.origin_y))) this.originY = Number(cfg.origin_y);
    if (cfg.launch_zone_bounds && typeof cfg.launch_zone_bounds === "object") {
      this.launchZoneBounds = cfg.launch_zone_bounds;
    }
    if (cfg.entry_exit_point && typeof cfg.entry_exit_point === "object") {
      this.entryExitPoint = cfg.entry_exit_point;
    }
    this.numCols = Math.max(1, Math.ceil(this.arenaWidth / this.cellSize));
    this.numRows = Math.max(1, Math.ceil(this.arenaHeight / this.cellSize));
    const letters = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    this.rowLetters = letters.slice(0, Math.min(26, Math.max(8, this.numCols)));
    this._updateCoordReadout();
  }

  setCompetitionContext(compStatus) {
    if (!compStatus || typeof compStatus !== "object") return;
    const opMode = String(compStatus.operation_mode || "TRAINING_EVAL").toUpperCase();
    this.competitionLocked = (opMode === "COMPETITION");
    if (this.competitionLocked) {
      this.referenceArena = null;
      this.showReferenceOverlay = false;
    } else {
      const refChk = document.getElementById("chk-ref-maze-overlay");
      if (refChk) this.showReferenceOverlay = Boolean(refChk.checked);
      if (compStatus.reference_arena && typeof compStatus.reference_arena === "object") {
        this.referenceArena = compStatus.reference_arena;
      }
    }
  }

  addSurvivor(surv) {
    if (!surv || !surv.id) return;
    const rawX = surv.local_x !== undefined && surv.local_x !== null ? surv.local_x : surv.x;
    const rawY = surv.local_y !== undefined && surv.local_y !== null ? surv.local_y : surv.y;
    const hasCoords = rawX !== null && rawX !== undefined && rawY !== null && rawY !== undefined
      && Number.isFinite(Number(rawX)) && Number.isFinite(Number(rawY));
    const norm = {
      ...surv,
      x: hasCoords ? Number(rawX) : null,
      y: hasCoords ? Number(rawY) : null,
      hasCoords,
    };
    this.survivors.set(String(surv.id), norm);
  }

  clearSurvivors() {
    this.survivors.clear();
  }

  focusOnSurvivor(x, y) {
    if (x === null || x === undefined || y === null || y === undefined) return false;
    const nx = Number(x);
    const ny = Number(y);
    if (!Number.isFinite(nx) || !Number.isFinite(ny)) return false;
    this.followDrone = false;
    const chk = document.getElementById("chk-follow-drone");
    if (chk) chk.checked = false;
    if (this.canvas) {
      this.offsetX = this.canvas.width / 2 - (nx * this.scale);
      this.offsetY = this.canvas.height / 2 + (ny * this.scale);
    }
    return true;
  }

  _updateCoordReadout() {
    if (!this.readout) return;
    if (this.poseVerified === false) {
      this.readout.textContent = "X: UNVERIFIED | Y: UNVERIFIED | Grid: UNVERIFIED (No verified map transform)";
      return;
    }
    const relX = this.droneX - (this.originX || 0);
    const relY = this.droneY - (this.originY || 0);
    let gridCell = "OUT_OF_BOUNDS";
    const lz = this.launchZoneBounds;
    if (lz && this.droneX >= lz.min_x && this.droneX <= lz.max_x && this.droneY >= lz.min_y && this.droneY <= lz.max_y && (relX < 0 || relY < 0)) {
      gridCell = "LAUNCH_ZONE";
    } else if (relX >= 0 && relX <= this.arenaWidth && relY >= 0 && relY <= this.arenaHeight) {
      const colIdx = Math.max(0, Math.min(this.numCols - 1, Math.floor(Math.min(relX, this.arenaWidth - 1e-6) / this.cellSize)));
      const rowIdx = Math.max(0, Math.min(this.numRows - 1, Math.floor(Math.min(relY, this.arenaHeight - 1e-6) / this.cellSize)));
      const colChar = this.rowLetters[colIdx] || `C${colIdx + 1}`;
      gridCell = `${colChar}${rowIdx + 1}`;
    }
    this.readout.textContent = `X: ${this.droneX.toFixed(2)}m | Y: ${this.droneY.toFixed(2)}m | Grid: ${gridCell} (frame: map)`;
  }

  _initSatelliteTexture() {
    // Generate an authentic procedural satellite earth background (ocean bathymetry + West Africa coastline)
    this.satCanvas = document.createElement("canvas");
    this.satCanvas.width = 1600;
    this.satCanvas.height = 1000;
    const sCtx = this.satCanvas.getContext("2d");

    // Deep Atlantic Ocean with Bathymetry Rifts
    const oceanGrad = sCtx.createRadialGradient(400, 500, 100, 800, 500, 1000);
    oceanGrad.addColorStop(0, "#193f6b");
    oceanGrad.addColorStop(0.5, "#102d4f");
    oceanGrad.addColorStop(1, "#071629");
    sCtx.fillStyle = oceanGrad;
    sCtx.fillRect(0, 0, 1600, 1000);

    // Oceanic Ridge Lines (Mid-Atlantic Ridge lines like in screenshot)
    sCtx.strokeStyle = "rgba(40, 85, 135, 0.4)";
    sCtx.lineWidth = 4;
    sCtx.beginPath();
    sCtx.moveTo(350, 0);
    sCtx.bezierCurveTo(420, 300, 310, 600, 480, 1000);
    sCtx.stroke();

    sCtx.strokeStyle = "rgba(30, 70, 115, 0.3)";
    sCtx.lineWidth = 8;
    sCtx.stroke();

    // Continent Landmass: West Africa / Sahara (matching screenshot)
    sCtx.fillStyle = "#8a6642";
    sCtx.beginPath();
    sCtx.moveTo(850, 0);
    sCtx.lineTo(1600, 0);
    sCtx.lineTo(1600, 1000);
    sCtx.lineTo(1200, 1000);
    sCtx.bezierCurveTo(1100, 750, 950, 600, 920, 520); // Gulf of Guinea
    sCtx.bezierCurveTo(800, 500, 750, 400, 820, 300); // Ivory Coast / Liberia
    sCtx.bezierCurveTo(880, 200, 810, 100, 850, 0);   // Mauritania
    sCtx.closePath();
    sCtx.fill();

    // Sahara Desert Sands (Golden Sand Gradient)
    const desertGrad = sCtx.createLinearGradient(800, 50, 1500, 450);
    desertGrad.addColorStop(0, "#d8a467");
    desertGrad.addColorStop(0.5, "#c18c50");
    desertGrad.addColorStop(1, "#8e6538");
    sCtx.fillStyle = desertGrad;
    sCtx.beginPath();
    sCtx.moveTo(850, 0);
    sCtx.lineTo(1600, 0);
    sCtx.lineTo(1600, 450);
    sCtx.bezierCurveTo(1300, 420, 1050, 350, 820, 300);
    sCtx.bezierCurveTo(880, 200, 810, 100, 850, 0);
    sCtx.closePath();
    sCtx.fill();

    // Green Coastal Belt (Tropical Rain forest coast)
    sCtx.fillStyle = "#4a6730";
    sCtx.beginPath();
    sCtx.moveTo(820, 300);
    sCtx.bezierCurveTo(850, 350, 900, 480, 920, 520);
    sCtx.bezierCurveTo(1050, 560, 1150, 700, 1200, 1000);
    sCtx.lineTo(1120, 1000);
    sCtx.bezierCurveTo(1000, 750, 860, 600, 840, 520);
    sCtx.bezierCurveTo(740, 450, 780, 350, 820, 300);
    sCtx.closePath();
    sCtx.fill();

    // Subtle Satellite Grid Lines (Latitude / Longitude Graticule)
    sCtx.strokeStyle = "rgba(255, 255, 255, 0.08)";
    sCtx.lineWidth = 1;
    for (let x = 0; x < 1600; x += 120) {
      sCtx.beginPath();
      sCtx.moveTo(x, 0);
      sCtx.lineTo(x, 1000);
      sCtx.stroke();
    }
    for (let y = 0; y < 1000; y += 120) {
      sCtx.beginPath();
      sCtx.moveTo(0, y);
      sCtx.lineTo(1600, y);
      sCtx.stroke();
    }
  }

  _startRenderLoop() {
    const render = () => {
      this._draw();
      requestAnimationFrame(render);
    };
    requestAnimationFrame(render);
  }

  enterReplayMode(snap) {
    this.replayMode = true;
    this.updateReplaySnapshot(snap);
  }

  updateReplaySnapshot(snap) {
    if (!snap || typeof snap !== "object") return;
    this.replayState = snap;
    const pose = snap.display_pose;
    if (pose && Number.isFinite(Number(pose.x)) && Number.isFinite(Number(pose.y)) && this.followDrone && this.canvas) {
      this.offsetX = this.canvas.width / 2 - (Number(pose.x) * this.scale);
      this.offsetY = this.canvas.height / 2 + (Number(pose.y) * this.scale);
    }
  }

  exitReplayMode() {
    this.replayMode = false;
    this.replayState = null;
  }

  _draw() {
    if (!this.ctx || !this.canvas) return;
    if (this.replayMode && this.replayState) {
      this._drawReplayCanvas(this.ctx, this.canvas.width, this.canvas.height);
      return;
    }
    const ctx = this.ctx;
    const W = this.canvas.width;
    const H = this.canvas.height;

    ctx.clearRect(0, 0, W, H);

    // 1. SATELLITE BASEMAP (WHEN IN SATELLITE OR HYBRID MODE)
    if (this.layerMode === "satellite" || this.layerMode === "hybrid") {
      if (this.satCanvas) {
        // Tile / Pan the satellite background with offsets
        const sx = (-this.offsetX * 0.4) % this.satCanvas.width;
        const sy = (-this.offsetY * 0.4) % this.satCanvas.height;

        ctx.drawImage(this.satCanvas, sx, sy, W, H, 0, 0, W, H);
      }
    } else {
      // SLAM Mode dark background
      ctx.fillStyle = "#070c14";
      ctx.fillRect(0, 0, W, H);
    }

    // 2. WORLD SPACE TRANSFORM
    ctx.save();
    ctx.translate(this.offsetX, this.offsetY);
    ctx.scale(this.scale, this.scale);

    // 3. SEARCH ARENA GRID + ANNEXURE 5 TRAINING REFERENCE OVERLAY
    if (this.showGrid) {
      this._drawArenaGrid(ctx);
    }
    if (!this.competitionLocked && this.showReferenceOverlay && this.referenceArena) {
      this._drawReferenceOverlay(ctx);
    }

    // 4. INDOOR SLAM ARENA OCCUPANCY GRID + REGIONS + LAUNCH ZONE
    if (this.layerMode === "slam" || this.layerMode === "hybrid") {
      this._drawSlamGrid(ctx);
    }
    this._drawCorridorRegions(ctx);
    this._drawLaunchAndEntryZone(ctx);

    // 5. BLACK GPS FLIGHT TRACK (EXACT MATCH TO SCREENSHOT)
    this._drawGpsTrack(ctx);

    // 5B. CONTINUOUS WHITE PLANNED MISSION PATH (HOME -> WP1 -> WP2 -> WP3)
    this._drawPlannedPath(ctx);

    // 6. MISSION HEADING VECTORS (EXACT MATCH TO SCREENSHOT)
    this._drawMissionVectors(ctx);

    // 7. SURVIVOR PINS
    this._drawSurvivors(ctx);

    // 8. RED DRONE AIRCRAFT CROSSHAIR SYMBOL
    this._drawDrone(ctx);

    ctx.restore();
  }

  _drawSlamGrid(ctx) {
    // Explored Free Space (ENU +Y Up -> canvas -y)
    if (this.freeCells.length > 0) {
      ctx.fillStyle = "rgba(14, 165, 233, 0.08)";
      for (const pt of this.freeCells) {
        ctx.fillRect(pt[0] - 0.1, -pt[1] - 0.1, 0.2, 0.2);
      }
    }

    // Occupied Walls (LiDAR Obstacles)
    if (this.occupiedCells.length > 0) {
      ctx.fillStyle = "#ffffff";
      ctx.shadowColor = "#00e5ff";
      ctx.shadowBlur = 4;
      for (const pt of this.occupiedCells) {
        ctx.fillRect(pt[0] - 0.08, -pt[1] - 0.08, 0.16, 0.16);
      }
      ctx.shadowBlur = 0;
    }
  }

  _drawCorridorRegions(ctx) {
    if (!Array.isArray(this.corridors) || this.corridors.length === 0) return;
    const styleMap = {
      ROOM: { fill: "rgba(34, 197, 94, 0.14)", stroke: "#22c55e" },
      CORRIDOR: { fill: "rgba(56, 189, 248, 0.12)", stroke: "#38bdf8" },
      JUNCTION: { fill: "rgba(245, 158, 11, 0.14)", stroke: "#f59e0b" },
      OPENING: { fill: "rgba(168, 85, 247, 0.16)", stroke: "#a855f7" },
      ENTRY_EXIT: { fill: "rgba(168, 85, 247, 0.18)", stroke: "#a855f7" },
      UNKNOWN: { fill: "rgba(148, 163, 184, 0.10)", stroke: "#94a3b8" },
    };
    ctx.save();
    for (const reg of this.corridors) {
      if (!reg || typeof reg !== "object") continue;
      const cls = String(reg.classification || reg.type || "UNKNOWN").toUpperCase();
      const st = styleMap[cls] || styleMap.UNKNOWN;
      const b = reg.bounds;
      if (b && Number.isFinite(Number(b.min_x)) && Number.isFinite(Number(b.max_x)) && Number.isFinite(Number(b.min_y)) && Number.isFinite(Number(b.max_y))) {
        const rw = Number(b.max_x) - Number(b.min_x);
        const rh = Number(b.max_y) - Number(b.min_y);
        if (rw > 0 && rh > 0) {
          ctx.fillStyle = st.fill;
          ctx.strokeStyle = st.stroke;
          ctx.lineWidth = 0.04;
          ctx.fillRect(Number(b.min_x), -Number(b.max_y), rw, rh);
          ctx.strokeRect(Number(b.min_x), -Number(b.max_y), rw, rh);
        }
      }
      if (Array.isArray(reg.centroid) && reg.centroid.length >= 2 && Number.isFinite(Number(reg.centroid[0])) && Number.isFinite(Number(reg.centroid[1]))) {
        ctx.fillStyle = st.stroke;
        ctx.font = "bold 0.24px Consolas, monospace";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(String(reg.label || cls).slice(0, 18), Number(reg.centroid[0]), -Number(reg.centroid[1]));
      }
    }
    ctx.restore();
  }

  _drawLaunchAndEntryZone(ctx) {
    const lz = this.launchZoneBounds;
    if (lz) {
      ctx.save();
      ctx.fillStyle = "rgba(34, 197, 94, 0.35)";
      ctx.strokeStyle = "#22c55e";
      ctx.lineWidth = 0.07;
      const w = lz.max_x - lz.min_x;
      const h = lz.max_y - lz.min_y;
      ctx.fillRect(lz.min_x, -lz.max_y, w, h);
      ctx.strokeRect(lz.min_x, -lz.max_y, w, h);
      ctx.fillStyle = "#86efac";
      ctx.font = "bold 0.28px Consolas, monospace";
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText("LAUNCH AREA (2x2ft)", lz.max_x + 0.18, -lz.center_y);

      // GCS / Jury schematic zone below Launch Area (Annexure 5 Figure 2)
      const gj = (!this.competitionLocked && this.referenceArena && this.referenceArena.gcs_jury_zone)
        ? this.referenceArena.gcs_jury_zone
        : { label: "GCS / Jury", center_x_m: 0.85, center_y_m: -1.42 };
      const gx = Number(gj.center_x_m ?? 0.85);
      const gy = Number(gj.center_y_m ?? -1.42);
      const gw = 1.9;
      const gh = 0.56;
      ctx.fillStyle = "rgba(15, 23, 42, 0.85)";
      ctx.strokeStyle = "#94a3b8";
      ctx.lineWidth = 0.05;
      ctx.fillRect(gx - gw / 2, -gy - gh / 2, gw, gh);
      ctx.strokeRect(gx - gw / 2, -gy - gh / 2, gw, gh);
      ctx.fillStyle = "#e2e8f0";
      ctx.font = "bold 0.26px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(String(gj.label || "GCS / Jury"), gx, -gy);
      ctx.restore();
    }
    const ee = this.entryExitPoint;
    if (ee) {
      ctx.save();
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 0.1;
      ctx.beginPath();
      ctx.moveTo(0.05, 0.0);
      ctx.lineTo(this.cellSize - 0.05, 0.0);
      ctx.stroke();
      ctx.fillStyle = "#38bdf8";
      ctx.font = "bold 0.24px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText("ENTRY/EXIT A1", this.cellSize * 0.5, -0.24);
      ctx.restore();
    }
  }

  _drawReferenceOverlay(ctx) {
    const ref = this.referenceArena;
    if (!ref || !Array.isArray(ref.wall_segments)) return;
    ctx.save();

    // 1. Subtle North/East boundary halo for Annexure 5 15m x 15m arena
    const ah = Number(ref.arena_dimensions?.height_m || this.arenaHeight || 15);

    // 2. Mint-green 2m x 2m Survivor Rooms (S1..S6 matching Annexure 5 Fig. 2)
    if (Array.isArray(ref.rooms)) {
      for (const rm of ref.rooms) {
        const b = rm.bounds_m;
        if (!b) continue;
        const rw = b.max_x - b.min_x;
        const rh = b.max_y - b.min_y;
        ctx.fillStyle = "rgba(74, 222, 128, 0.18)";
        ctx.fillRect(b.min_x, -b.max_y, rw, rh);
        ctx.strokeStyle = "rgba(74, 222, 128, 0.36)";
        ctx.lineWidth = 0.03;
        ctx.strokeRect(b.min_x, -b.max_y, rw, rh);
      }
    }

    // 3. 99 Reference Maze Walls (dark casing + crisp architectural wall stroke)
    ctx.lineCap = "square";
    ctx.strokeStyle = "rgba(2, 6, 23, 0.78)";
    ctx.lineWidth = 0.16;
    for (const seg of ref.wall_segments) {
      ctx.beginPath();
      ctx.moveTo(seg.x1, -seg.y1);
      ctx.lineTo(seg.x2, -seg.y2);
      ctx.stroke();
    }

    ctx.strokeStyle = "rgba(226, 232, 240, 0.88)";
    ctx.lineWidth = 0.10;
    for (const seg of ref.wall_segments) {
      ctx.beginPath();
      ctx.moveTo(seg.x1, -seg.y1);
      ctx.lineTo(seg.x2, -seg.y2);
      ctx.stroke();
    }

    // 4. Training-only Reference Survivor Fixtures (subtle markers + S1..S6 labels)
    if (Array.isArray(ref.survivors)) {
      for (const s of ref.survivors) {
        const sx = Number(s.x ?? s.x_m);
        const sy = Number(s.y ?? s.y_m);
        if (!Number.isFinite(sx) || !Number.isFinite(sy)) continue;
        ctx.fillStyle = "#b91c1c";
        ctx.beginPath();
        ctx.arc(sx, -sy, 0.13, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#fecaca";
        ctx.lineWidth = 0.03;
        ctx.stroke();

        ctx.fillStyle = "#4ade80";
        ctx.font = "bold 0.34px Consolas, monospace";
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(String(s.label || s.id || "S"), sx + 0.20, -sy);
      }
    }

    // 5. Training Reference Caption above North Perimeter
    ctx.fillStyle = "rgba(74, 222, 128, 0.85)";
    ctx.font = "bold 0.28px Consolas, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("ANNEXURE 5 REFERENCE ARENA (TRAINING / SIMULATION OVERLAY)", 0.1, -ah - 0.18);

    ctx.restore();
  }

  _drawArenaGrid(ctx, overrideCfg = null) {
    const arenaW = (overrideCfg && Number(overrideCfg.grid_width_meters) > 0) ? Number(overrideCfg.grid_width_meters) : this.arenaWidth;
    const arenaH = (overrideCfg && Number(overrideCfg.grid_height_meters) > 0) ? Number(overrideCfg.grid_height_meters) : this.arenaHeight;
    const cellSz = (overrideCfg && Number(overrideCfg.cell_size_meters) > 0) ? Number(overrideCfg.cell_size_meters) : this.cellSize;
    const nCols = Math.max(1, Math.ceil(arenaW / cellSz));
    const nRows = Math.max(1, Math.ceil(arenaH / cellSz));
    const letters = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";

    ctx.strokeStyle = (!this.competitionLocked && this.showReferenceOverlay && this.referenceArena)
      ? "rgba(56, 189, 248, 0.14)"
      : "rgba(56, 189, 248, 0.25)";
    ctx.lineWidth = 0.04;

    for (let c = 0; c <= nCols; c++) {
      const x = c * cellSz;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, -arenaH);
      ctx.stroke();
    }

    for (let r = 0; r <= nRows; r++) {
      const y = -r * cellSz;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(arenaW, y);
      ctx.stroke();
    }

    ctx.font = cellSz <= 1.2 ? "bold 0.26px Consolas, monospace" : "bold 0.45px Consolas, monospace";
    ctx.fillStyle = (!this.competitionLocked && this.showReferenceOverlay && this.referenceArena)
      ? "rgba(148, 163, 184, 0.34)"
      : "rgba(148, 163, 184, 0.48)";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";

    for (let r = 0; r < nRows; r++) {
      for (let c = 0; c < nCols; c++) {
        const colChar = letters[c] || `C${c + 1}`;
        const text = `${colChar}${r + 1}`;
        ctx.fillText(text, c * cellSz + cellSz / 2, -(r * cellSz + cellSz / 2));
      }
    }
  }

  _drawGpsTrack(ctx) {
    if (this.trail.length < 2) return;
    // Mission Planner Black Flight Track (ENU +Y Up -> canvas -y)
    ctx.strokeStyle = "#000000";
    ctx.lineWidth = 0.12;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    ctx.moveTo(this.trail[0].x, -this.trail[0].y);
    for (let i = 1; i < this.trail.length; i++) {
      ctx.lineTo(this.trail[i].x, -this.trail[i].y);
    }
    ctx.stroke();
  }

  _drawPlannedPath(ctx) {
    let pts = [];
    if (this.plannedPath && this.plannedPath.length > 0) {
      pts = this.plannedPath.map(p => ({ x: p[0], y: p[1] }));
    } else if (window._gcsControls && window._gcsControls.waypoints && window._gcsControls.waypoints.length > 0) {
      const ctrl = window._gcsControls;
      const hx = Number.isFinite(Number(ctrl.homeX)) ? Number(ctrl.homeX) : 0.5;
      const hy = Number.isFinite(Number(ctrl.homeY)) ? Number(ctrl.homeY) : -0.55;
      pts.push({ x: hx, y: hy, name: "HOME" });
      ctrl.waypoints.forEach(wp => {
        const xy = typeof ctrl._getWpXY === "function"
          ? ctrl._getWpXY(wp)
          : { x: Number(wp.x_m ?? wp.x ?? hx), y: Number(wp.y_m ?? wp.y ?? hy) };
        if (Number.isFinite(xy.x) && Number.isFinite(xy.y)) {
          pts.push({ x: xy.x, y: xy.y, name: wp.name, id: wp.id });
        }
      });
    }

    if (pts.length < 2) return;

    // Draw solid continuous WHITE path (HOME -> WP1 -> WP2 -> WP3)
    ctx.save();
    // High-contrast dark casing outline behind white stroke
    ctx.strokeStyle = "rgba(0, 0, 0, 0.85)";
    ctx.lineWidth = 0.16;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(pts[0].x, -pts[0].y);
    for (let i = 1; i < pts.length; i++) {
      ctx.lineTo(pts[i].x, -pts[i].y);
    }
    ctx.stroke();

    // Foreground Solid WHITE line
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 0.09;
    ctx.shadowColor = "rgba(255, 255, 255, 0.7)";
    ctx.shadowBlur = 3;
    ctx.beginPath();
    ctx.moveTo(pts[0].x, -pts[0].y);
    for (let i = 1; i < pts.length; i++) {
      ctx.lineTo(pts[i].x, -pts[i].y);
    }
    ctx.stroke();

    // Separate waypoint markers along the white path
    pts.forEach((pt, i) => {
      ctx.fillStyle = (i === 0) ? "#f59e0b" : "#22c55e";
      ctx.beginPath();
      ctx.arc(pt.x, -pt.y, 0.24, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 0.04;
      ctx.stroke();
    });
    ctx.restore();
  }

  _drawMissionVectors(ctx) {
    const x = this.droneX;
    const y = this.droneY;
    const radCurrent = (this.droneYaw * Math.PI) / 180.0;
    const radTarget = (this.targetYaw * Math.PI) / 180.0;

    // 1. RED CURRENT HEADING VECTOR (Solid Red)
    ctx.strokeStyle = "#ff3333";
    ctx.lineWidth = 0.08;
    ctx.beginPath();
    ctx.moveTo(x, -y);
    ctx.lineTo(x + Math.cos(radCurrent) * 3.5, -(y + Math.sin(radCurrent) * 3.5));
    ctx.stroke();

    // 2. GREEN TARGET HEADING VECTOR (Solid Green)
    ctx.strokeStyle = "#33ff33";
    ctx.lineWidth = 0.06;
    ctx.beginPath();
    ctx.moveTo(x, -y);
    ctx.lineTo(x + Math.cos(radTarget) * 2.8, -(y + Math.sin(radTarget) * 2.8));
    ctx.stroke();

    // 3. ORANGE DIRECT TO WAYPOINT LINE (Dashed Orange)
    ctx.strokeStyle = "#ff9900";
    ctx.lineWidth = 0.07;
    ctx.setLineDash([0.3, 0.2]);
    ctx.beginPath();
    ctx.moveTo(x, -y);
    ctx.lineTo(this.wpX, -this.wpY);
    ctx.stroke();
    ctx.setLineDash([]);

    // Waypoint Marker (Red Crosshair Target)
    ctx.strokeStyle = "#ff3333";
    ctx.lineWidth = 0.08;
    const r = 0.4;
    const wy = -this.wpY;
    ctx.beginPath();
    ctx.arc(this.wpX, wy, r, 0, Math.PI * 2);
    ctx.moveTo(this.wpX - r * 1.5, wy);
    ctx.lineTo(this.wpX + r * 1.5, wy);
    ctx.moveTo(this.wpX, wy - r * 1.5);
    ctx.lineTo(this.wpX, wy + r * 1.5);
    ctx.stroke();
  }

  _drawSurvivors(ctx) {
    for (const surv of this.survivors.values()) {
      const sx = surv.x !== undefined && surv.x !== null ? surv.x : surv.local_x;
      const sy = surv.y !== undefined && surv.y !== null ? surv.y : surv.local_y;
      if (sx === null || sx === undefined || sy === null || sy === undefined || !Number.isFinite(Number(sx)) || !Number.isFinite(Number(sy))) {
        continue;
      }
      const nx = Number(sx);
      const ny = -Number(sy);
      const st = String(surv.status || "CONFIRMED").toUpperCase();
      const isUnconfirmed = (st === "UNCONFIRMED") || (surv.confirmed_human === false);
      const isLost = (st === "LOST");

      // Outer ring (amber dashed for unconfirmed thermal candidates, muted for LOST, red for confirmed/tracking)
      ctx.save();
      ctx.strokeStyle = isUnconfirmed ? "rgba(245, 158, 11, 0.9)" : (isLost ? "rgba(148, 163, 184, 0.8)" : "rgba(239, 68, 68, 0.85)");
      ctx.lineWidth = 0.06;
      if (isUnconfirmed || isLost) {
        ctx.setLineDash([0.15, 0.1]);
      }
      ctx.beginPath();
      ctx.arc(nx, ny, 0.5, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();

      // Pin body
      ctx.fillStyle = isUnconfirmed ? "#d97706" : (isLost ? "#64748b" : "#dc2626");
      ctx.beginPath();
      ctx.arc(nx, ny, 0.25, 0, Math.PI * 2);
      ctx.fill();

      // Survivor ID & Unconfirmed Tag
      ctx.fillStyle = isUnconfirmed ? "#fde68a" : "#ffffff";
      ctx.font = "bold 0.4px 'Segoe UI', Arial, sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "bottom";
      const label = isUnconfirmed ? `${surv.id || "HEAT"}?` : (surv.id || "S?");
      ctx.fillText(label, nx, ny - 0.4);
    }
  }

  _drawDrone(ctx) {
    ctx.save();
    ctx.translate(this.droneX, -this.droneY);
    ctx.rotate(-(this.droneYaw * Math.PI) / 180.0);

    // Aircraft crosshair symbol (Mission Planner Red Quadcopter / Plane icon)
    ctx.strokeStyle = "#ff2222";
    ctx.fillStyle = "#ff2222";
    ctx.lineWidth = 0.09;

    // Center circular fuselage
    ctx.beginPath();
    ctx.arc(0, 0, 0.35, 0, Math.PI * 2);
    ctx.stroke();

    // Quad arms & motors
    const armLen = 0.6;
    ctx.beginPath();
    ctx.moveTo(-armLen, -armLen);
    ctx.lineTo(armLen, armLen);
    ctx.moveTo(-armLen, armLen);
    ctx.lineTo(armLen, -armLen);
    ctx.stroke();

    // Motor pods
    const motorRadius = 0.12;
    for (const dx of [-armLen, armLen]) {
      for (const dy of [-armLen, armLen]) {
        ctx.beginPath();
        ctx.arc(dx, dy, motorRadius, 0, Math.PI * 2);
        ctx.stroke();
      }
    }

    // Directional Heading Nose
    ctx.fillStyle = "#ffff00";
    ctx.beginPath();
    ctx.moveTo(armLen + 0.25, 0);
    ctx.lineTo(armLen - 0.1, -0.18);
    ctx.lineTo(armLen - 0.1, 0.18);
    ctx.closePath();
    ctx.fill();

    ctx.restore();
  }

  _drawReplayCanvas(ctx, W, H) {
    const st = this.replayState;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = "#070c14";
    ctx.fillRect(0, 0, W, H);

    ctx.save();
    ctx.translate(this.offsetX, this.offsetY);
    ctx.scale(this.scale, this.scale);

    // Recorded Occupancy Map Snapshot (or FINAL MAP fallback)
    const mapObj = st.occupancy_map || st.final_map_fallback;
    if (mapObj) {
      const free = mapObj.free_cells || [];
      const occ = mapObj.occupied_cells || [];
      if (free.length > 0) {
        ctx.fillStyle = "rgba(14, 165, 233, 0.10)";
        for (const pt of free) {
          if (Array.isArray(pt) && pt.length >= 2) ctx.fillRect(pt[0] - 0.1, -pt[1] - 0.1, 0.2, 0.2);
        }
      }
      if (occ.length > 0) {
        ctx.fillStyle = "#e2e8f0";
        for (const pt of occ) {
          if (Array.isArray(pt) && pt.length >= 2) ctx.fillRect(pt[0] - 0.08, -pt[1] - 0.08, 0.16, 0.16);
        }
      }
    }

    if (this.showGrid) {
      this._drawArenaGrid(ctx, st.grid_metadata || null);
    }

    // Recorded Drone Trajectory
    const traj = Array.isArray(st.trajectory_points) ? st.trajectory_points : [];
    if (traj.length > 1) {
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 0.08;
      ctx.beginPath();
      ctx.moveTo(traj[0][0], -traj[0][1]);
      for (let i = 1; i < traj.length; i++) {
        ctx.lineTo(traj[i][0], -traj[i][1]);
      }
      ctx.stroke();
    }

    // Home marker at trajectory start if recorded
    if (traj.length > 0) {
      ctx.fillStyle = "#f59e0b";
      ctx.beginPath();
      ctx.arc(traj[0][0], -traj[0][1], 0.28, 0, Math.PI * 2);
      ctx.fill();
    }

    // Recorded Survivors (respecting first_seen_ts filter from backend)
    const survs = Array.isArray(st.survivors) ? st.survivors : [];
    for (const s of survs) {
      const sx = s.local_x !== undefined && s.local_x !== null ? s.local_x : s.x_m;
      const sy = s.local_y !== undefined && s.local_y !== null ? s.local_y : s.y_m;
      if (sx === null || sx === undefined || sy === null || sy === undefined || !Number.isFinite(Number(sx)) || !Number.isFinite(Number(sy))) {
        continue;
      }
      const isUnc = s.confirmed_human === false || String(s.status || "").toUpperCase() === "UNCONFIRMED";
      ctx.fillStyle = isUnc ? "#d97706" : "#dc2626";
      ctx.beginPath();
      ctx.arc(Number(sx), -Number(sy), 0.3, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#ffffff";
      ctx.font = "bold 0.4px 'Segoe UI', Arial, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(String(s.survivor_id || s.id || "S?"), Number(sx), -Number(sy) - 0.42);
    }

    // Historical Drone Pose
    const pose = st.display_pose;
    if (pose && Number.isFinite(Number(pose.x)) && Number.isFinite(Number(pose.y))) {
      ctx.save();
      ctx.translate(Number(pose.x), -Number(pose.y));
      ctx.rotate(-((Number(pose.heading || 0)) * Math.PI) / 180.0);
      ctx.strokeStyle = pose.interpolated ? "#facc15" : "#39e75f";
      ctx.lineWidth = 0.1;
      ctx.beginPath();
      ctx.arc(0, 0, 0.36, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = "#ffff00";
      ctx.beginPath();
      ctx.moveTo(0.65, 0);
      ctx.lineTo(0.2, -0.2);
      ctx.lineTo(0.2, 0.2);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }

    ctx.restore();
  }
}

window.GCSMapRenderer = GCSMapRenderer;
