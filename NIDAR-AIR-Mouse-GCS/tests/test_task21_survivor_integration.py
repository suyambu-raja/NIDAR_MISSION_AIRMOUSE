import csv
import io
import json
import math
import os
import sqlite3
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import aiohttp
from aiohttp import test_utils
import pytest

GCS_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(GCS_ROOT))

from backend.schemas import SurvivorPayload
from backend.server import GCSServer
from backend.sik_rf_link import (
    BaseSerialTransport,
    CompactRFCodec,
    GroundSerialToWebSocketBridge,
    SerialTransportConfig,
    create_virtual_serial_pair,
)
from backend.survivor_engine import SurvivorEngine
from communication.ros2_bridge import ROS2BridgeNode
from communication.ros2_integration_manager import ROS2IntegrationManager
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import MissionLogger
from mapping.grid_manager import GridManager


def _make_server(tmp_path: Path, *, profile: str = "SIMULATION") -> GCSServer:
    cfg_path = tmp_path / "config.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = profile
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.server.auth_token = ""
    cfg.storage.db_path = str(tmp_path / "task21_missions.db")
    cfg.storage.export_dir = str(tmp_path / "exports")
    cfg.storage.backup_dir = str(tmp_path / "backups")
    mgr.save_config(cfg)
    mgr.config = cfg
    return GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)


def test_task21_authoritative_id_preservation_and_no_spatial_merge():
    """Distinct authoritative onboard IDs at identical coordinates must stay separate."""
    gm = GridManager(grid_width_meters=20.0, grid_height_meters=20.0, cell_size_meters=2.5)
    engine = SurvivorEngine(grid_manager=gm)
    engine.duplicate_distance_threshold_m = 1.5

    t0 = 1_700_000_100.0
    ok1, p1, is_new1, err1 = engine.ingest_observation(
        {
            "id": "S12",
            "local_x": 3.75,
            "local_y": 6.25,
            "confidence": 0.91,
            "source": "FUSED_AI",
            "status": "CONFIRMED",
            "coord_frame": "map",
            "obs_timestamp": t0,
        },
        operating_profile="HARDWARE",
        source_channel="ROS2",
        now_epoch=t0,
    )
    ok2, p2, is_new2, err2 = engine.ingest_observation(
        {
            "id": "S14",
            "local_x": 3.75,
            "local_y": 6.25,
            "confidence": 0.87,
            "source": "RGB",
            "status": "CONFIRMED",
            "coord_frame": "map",
            "obs_timestamp": t0 + 1.0,
        },
        operating_profile="HARDWARE",
        source_channel="ROS2",
        now_epoch=t0 + 1.0,
    )

    assert ok1 and is_new1 and err1 is None and p1 is not None
    assert ok2 and is_new2 and err2 is None and p2 is not None
    assert p1.id == "S12"
    assert p2.id == "S14"
    assert p1.grid_cell == "B3"
    assert engine.confirmed_survivor_count == 2
    assert set(engine.survivors.keys()) == {"S12", "S14"}


def test_task21_out_of_order_and_invalid_state_transitions_and_stale_rejection():
    """Out-of-order older packets, invalid transitions, LOST!=rescued, and stale non-confirmed packets."""
    gm = GridManager(grid_width_meters=20.0, grid_height_meters=20.0, cell_size_meters=2.5)
    engine = SurvivorEngine(grid_manager=gm)
    base_ts = 1_700_000_500.0

    # DETECTED -> VERIFYING -> CONFIRMED -> TRACKING -> LOST -> REACQUIRED
    for idx, st in enumerate(["DETECTED", "VERIFYING", "CONFIRMED", "TRACKING", "LOST", "REACQUIRED"]):
        ok, payload, _, err = engine.ingest_observation(
            {
                "id": "S07",
                "local_x": 11.2,
                "local_y": 8.4,
                "confidence": 0.88,
                "source": "FUSED_AI",
                "status": st,
                "coord_frame": "map",
                "obs_timestamp": base_ts + idx * 2.0,
            },
            operating_profile="HARDWARE",
            source_channel="ROS2",
            now_epoch=base_ts + idx * 2.0,
        )
        assert ok, f"Transition to {st} unexpectedly failed: {err}"
        assert payload is not None
        assert payload.status == st
        if st == "LOST":
            assert payload.confirmed_human is True
            assert "RESCUED" not in payload.status

    # Older out-of-order observation must never overwrite newer REACQUIRED state
    ok_old, p_old, _, err_old = engine.ingest_observation(
        {
            "id": "S07",
            "local_x": 1.0,
            "local_y": 1.0,
            "confidence": 0.50,
            "source": "RGB",
            "status": "LOST",
            "coord_frame": "map",
            "obs_timestamp": base_ts + 1.0,
        },
        operating_profile="HARDWARE",
        source_channel="SIK_RF",
        now_epoch=base_ts + 20.0,
    )
    assert not ok_old
    assert p_old is not None and p_old.status == "REACQUIRED"
    assert math.isclose(p_old.local_x, 11.2, rel_tol=1e-4)
    assert "out-of-order" in (err_old or "").lower()

    # Invalid backward transition (REACQUIRED -> DETECTED) must fail cleanly
    ok_bad_tx, p_bad_tx, _, err_tx = engine.ingest_observation(
        {
            "id": "S07",
            "local_x": 11.2,
            "local_y": 8.4,
            "confidence": 0.9,
            "source": "RGB",
            "status": "DETECTED",
            "coord_frame": "map",
            "obs_timestamp": base_ts + 30.0,
        },
        operating_profile="HARDWARE",
        source_channel="ROS2",
        now_epoch=base_ts + 30.0,
    )
    assert not ok_bad_tx
    assert p_bad_tx is not None and p_bad_tx.status == "REACQUIRED"
    assert "transition" in (err_tx or "").lower()

    # Stale non-confirmed observation (> 60s old) must be rejected
    ok_stale, _, _, err_stale = engine.ingest_observation(
        {
            "id": "S88",
            "local_x": 5.0,
            "local_y": 5.0,
            "confidence": 0.72,
            "source": "RGB",
            "status": "DETECTED",
            "coord_frame": "map",
            "obs_timestamp": base_ts - 120.0,
        },
        operating_profile="HARDWARE",
        source_channel="ROS2",
        now_epoch=base_ts,
    )
    assert not ok_stale
    assert "stale" in (err_stale or "").lower()


def test_task21_thermal_only_observations_never_promote_confirmed_in_hardware():
    """MLX90640 thermal-only detections remain UNCONFIRMED and cannot falsely confirm human survivors."""
    gm = GridManager(grid_width_meters=20.0, grid_height_meters=20.0, cell_size_meters=2.5)
    engine = SurvivorEngine(grid_manager=gm)
    t0 = 1_700_001_000.0

    # Valid thermal heat hotspot candidate -> UNCONFIRMED bucket only
    ok_heat, p_heat, _, err_heat = engine.ingest_observation(
        {
            "id": "H01",
            "local_x": 6.2,
            "local_y": 9.1,
            "confidence": 0.78,
            "source": "MLX90640",
            "status": "UNCONFIRMED",
            "coord_frame": "map",
            "obs_timestamp": t0,
            "uncertainty_m": 1.25,
        },
        operating_profile="HARDWARE",
        source_channel="ROS2",
        now_epoch=t0,
    )
    assert ok_heat and err_heat is None and p_heat is not None
    assert p_heat.status == "UNCONFIRMED"
    assert p_heat.confirmed_human is False
    assert engine.confirmed_survivor_count == 0
    assert engine.unconfirmed_count == 1

    # Attempt to claim CONFIRMED from thermal-only observation in HARDWARE must be rejected
    ok_claim, _, _, err_claim = engine.ingest_observation(
        {
            "id": "H02",
            "local_x": 8.0,
            "local_y": 8.0,
            "confidence": 0.95,
            "source": "THERMAL",
            "status": "CONFIRMED",
            "coord_frame": "map",
            "obs_timestamp": t0 + 1.0,
        },
        operating_profile="HARDWARE",
        source_channel="ROS2",
        now_epoch=t0 + 1.0,
    )
    assert not ok_claim
    assert "thermal-only" in (err_claim or "").lower()
    assert engine.confirmed_survivor_count == 0


def test_task21_invalid_payloads_and_simulation_isolation():
    """Malformed coordinates, bad coord_frame, out-of-range confidence, and sim-in-hardware rejected."""
    gm = GridManager(grid_width_meters=20.0, grid_height_meters=20.0, cell_size_meters=2.5)
    engine = SurvivorEngine(grid_manager=gm)
    now_ts = 1_700_002_000.0

    bad_cases = [
        {"id": "S99", "local_x": float("nan"), "local_y": 2.0, "confidence": 0.9, "coord_frame": "map"},
        {"id": "S99", "local_x": 2.0, "local_y": None, "confidence": 0.9, "coord_frame": "map"},
        {"id": "S99", "local_x": 2.0, "local_y": 2.0, "confidence": 1.4, "coord_frame": "map"},
        {"id": "S99", "local_x": 2.0, "local_y": 2.0, "confidence": 0.9, "coord_frame": "image_pixel"},
        {"id": "S99", "local_x": 2.0, "local_y": 2.0, "confidence": 0.9, "coord_frame": "map", "is_simulation": True},
    ]
    for bad in bad_cases:
        bad.setdefault("obs_timestamp", now_ts)
        ok, _, _, err = engine.ingest_observation(
            bad,
            operating_profile="HARDWARE",
            source_channel="ROS2",
            now_epoch=now_ts,
        )
        assert not ok, f"Expected rejection for {bad}"
        assert err

    assert engine.confirmed_survivor_count == 0
    assert engine.unconfirmed_count == 0


@pytest.mark.asyncio
async def test_task21_unified_ros2_and_sik_rf_ingestion_without_bypass(tmp_path):
    """Both ROS2 bridge payloads and SiK RF 'S' frames must flow through SurvivorEngine & deduplicate."""
    server = _make_server(tmp_path, profile="HARDWARE")
    await server._ensure_active_mission(mission_name="Task21 RF+ROS2", initial_status="ACTIVE")
    bridge_ros = ROS2BridgeNode(grid_mgr=server.grid_mgr)
    now_ts = time.time()

    # 1) ROS2 SurvivorArray conversion -> server.ingest_hardware_survivor -> SurvivorEngine
    ros_msg = SimpleNamespace(
        detections=[
            SimpleNamespace(
                survivor_id=12,
                position=SimpleNamespace(x=3.75, y=6.25),
                confidence=0.92,
                detection_source="FUSED",
                grid_box="B3",
            )
        ]
    )
    ros_payloads = bridge_ros.convert_confirmed_survivors(ros_msg)
    assert len(ros_payloads) == 1
    assert ros_payloads[0]["id"] == "S12"
    ros_payloads[0]["is_simulation"] = False
    ros_payloads[0]["obs_timestamp"] = now_ts

    accepted = server.ingest_hardware_survivor(ros_payloads[0])
    assert accepted is True
    assert server.survivor_engine.confirmed_survivor_count == 1

    # 2) Virtual serial RF frame must be rejected in HARDWARE profile (isolation)
    ground_t, air_t, _ = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    sim_rf_bridge = GroundSerialToWebSocketBridge(
        ground_t,
        survivor_callback=server._on_rf_survivor_frame,
    )
    sim_rf_frame = CompactRFCodec.encode_frame(
        seq=1,
        msg_type="S",
        payload={
            "id": "S99",
            "x": 1.0,
            "y": 1.0,
            "gc": "A1",
            "c": 0.90,
            "src": "FUSED_AI",
            "st": "CONFIRMED",
            "t": round(now_ts + 0.5, 3),
        },
    )
    air_t.write(sim_rf_frame)
    await sim_rf_bridge.poll_once()
    assert "S99" not in server.survivor_engine.survivors

    # 3) Hardware serial SiK RF frame ('S') updates existing S12 cleanly without duplicating
    class _StubHardwareSerialTransport(BaseSerialTransport):
        def __init__(self) -> None:
            super().__init__(SerialTransportConfig(is_virtual=False))
            self.is_virtual = False
            self._buf = bytearray()
            self._open = True

        @property
        def is_open(self) -> bool:
            return self._open

        def open(self) -> bool:
            self._open = True
            return True

        def close(self) -> None:
            self._open = False

        def write(self, data: bytes) -> int:
            return len(data)

        def feed_rx(self, data: bytes) -> None:
            self._buf.extend(data)

        def read(self, max_bytes: int = 4096) -> bytes:
            out = bytes(self._buf[:max_bytes])
            del self._buf[:max_bytes]
            return out

    hw_transport = _StubHardwareSerialTransport()
    rf_bridge = GroundSerialToWebSocketBridge(
        hw_transport,
        survivor_callback=server._on_rf_survivor_frame,
    )
    rf_frame = CompactRFCodec.encode_frame(
        seq=1,
        msg_type="S",
        payload={
            "id": "S12",
            "x": 3.80,
            "y": 6.30,
            "gc": "B3",
            "c": 0.96,
            "src": "FUSED_AI",
            "st": "TRACKING",
            "t": round(now_ts + 1.5, 3),
        },
    )
    hw_transport.feed_rx(rf_frame)
    await rf_bridge.poll_once()
    import asyncio
    await asyncio.sleep(0.05)

    assert server.survivor_engine.confirmed_survivor_count == 1
    s12 = server.survivor_engine.survivors["S12"]
    assert s12.status == "TRACKING"
    assert math.isclose(s12.confidence, 0.96, rel_tol=1e-4)
    assert s12.grid_cell == "B3"

    # 4) Distinct thermal hotspot over SiK RF lands in unconfirmed_observations, NOT confirmed_survivor_count
    rf_heat = CompactRFCodec.encode_frame(
        seq=2,
        msg_type="S",
        payload={
            "id": "H03",
            "x": 14.0,
            "y": 4.0,
            "c": 0.74,
            "src": "MLX90640",
            "st": "UNCONFIRMED",
            "t": round(now_ts + 2.0, 3),
        },
    )
    hw_transport.feed_rx(rf_heat)
    await rf_bridge.poll_once()
    await asyncio.sleep(0.05)

    assert server.survivor_engine.confirmed_survivor_count == 1
    assert server.survivor_engine.unconfirmed_count == 1

    # Verify mission DB & report agree strictly with SurvivorEngine
    mid = server.current_mission_id
    assert mid is not None
    await server.mission_db.async_call(server.mission_db.finalize_mission_summary, mid, final_status="ACTIVE")
    report = server.generate_mission_report()
    assert report["survivors_found"] == 1
    assert report["unconfirmed_count"] == 1
    assert len(report["survivors"]) == 1
    assert len(report["unconfirmed_observations"]) == 1

    server.mission_db.close()


@pytest.mark.asyncio
async def test_task21_sqlite_restart_recovery_export_and_profile_reset(tmp_path):
    """Confirmed vs unconfirmed counts persist across restart & export consistently; profile switch clears sim state."""
    server1 = _make_server(tmp_path, profile="SIMULATION")
    await server1._ensure_active_mission(mission_name="Task21 Persistence", initial_status="ACTIVE")
    mid1 = server1.current_mission_id

    # Inject 1 confirmed survivor and 1 unconfirmed thermal candidate in SIMULATION
    ok_c = server1.ingest_survivor_observation(
        {
            "id": "S01",
            "local_x": 3.75,
            "local_y": 6.25,
            "confidence": 0.93,
            "source": "FUSED_AI",
            "status": "CONFIRMED",
            "coord_frame": "map",
            "is_simulation": True,
            "obs_timestamp": time.time(),
        },
        source_channel="SIMULATION",
    )
    ok_u = server1.ingest_survivor_observation(
        {
            "id": "H01",
            "local_x": 9.0,
            "local_y": 11.0,
            "confidence": 0.68,
            "source": "MLX90640",
            "status": "UNCONFIRMED",
            "coord_frame": "map",
            "is_simulation": True,
            "obs_timestamp": time.time(),
        },
        source_channel="SIMULATION",
    )
    assert ok_c and ok_u
    assert server1.survivor_engine.confirmed_survivor_count == 1
    assert server1.survivor_engine.unconfirmed_count == 1

    import asyncio
    await asyncio.sleep(0.05)

    await server1.mission_db.async_call(server1.mission_db.finalize_mission_summary, mid1, final_status="MISSION_COMPLETE")
    # Also mark completed in missions table cleanly
    await server1.mission_db.async_call(server1.mission_db.update_mission_status, mid1, "MISSION_COMPLETE")

    # Profile switch -> clears live in-memory simulated survivor state without erasing SQLite history
    await server1.switch_profile("HARDWARE")
    assert server1.operating_profile == "HARDWARE"
    assert server1.survivor_engine.confirmed_survivor_count == 0
    assert server1.survivor_engine.unconfirmed_count == 0
    server1.mission_db.close()

    # Re-open from disk and check DB + LogExporter consistency
    db_reopened = MissionLogger(db_path=str(tmp_path / "task21_missions.db"))
    surv_bundle = db_reopened.get_mission_survivors(mid1)
    assert surv_bundle["confirmed_count"] == 1
    assert surv_bundle["unconfirmed_count"] == 1
    assert len(surv_bundle["survivors"]) == 1
    assert surv_bundle["survivors"][0]["survivor_id"] == "S01"
    # Rulebook v2.2 1m grid: (3.75, 6.25) -> D7 (updated from legacy 2.5m B3)
    assert surv_bundle["survivors"][0]["grid_cell"] == "D7"
    assert len(surv_bundle["unconfirmed_observations"]) == 1
    assert surv_bundle["unconfirmed_observations"][0]["survivor_id"] == "H01"

    bundle = LogExporter.build_mission_json_bundle(db_reopened, mid1)
    assert bundle["mission"]["survivor_count"] == 1
    assert len(bundle["survivors"]) == 1
    assert len(bundle["unconfirmed_observations"]) == 1

    csv_text = LogExporter.build_mission_csv(db_reopened, mid1)
    rows = list(csv.reader(io.StringIO(csv_text)))
    first_cols = {r[0] for r in rows if r}
    assert "# SURVIVOR RECORDS" in first_cols
    assert "S01" in first_cols
    assert "H01" in first_cols
    s01_rows = [r for r in rows if r and r[0] == "S01"]
    h01_rows = [r for r in rows if r and r[0] == "H01"]
    assert s01_rows and s01_rows[0][1] == "True"
    assert h01_rows and h01_rows[0][1] == "False"

    html_doc = LogExporter.build_printable_summary_html(db_reopened, mid1)
    assert "S01" in html_doc and "H01" in html_doc

    # Verify HTTP endpoints (/api/mission_report and /api/missions/{id}) on fresh server in HARDWARE mode
    server2 = _make_server(tmp_path, profile="HARDWARE")
    app = server2.app
    async with test_utils.TestClient(test_utils.TestServer(app)) as client:
        r_rep = await client.get("/api/mission_report")
        assert r_rep.status == 200
        rep_json = await r_rep.json()
        assert rep_json["survivors_found"] == 0
        assert rep_json["grid_config"]["cell_size_meters"] == 1.0

        r_hist = await client.get(f"/api/missions/{mid1}")
        assert r_hist.status == 200
        hist_json = await r_hist.json()
        assert hist_json["confirmed_count"] == 1
        assert hist_json["unconfirmed_count"] == 1
        assert len(hist_json["survivors"]) == 1
        assert len(hist_json["unconfirmed_observations"]) == 1

    db_reopened.close()
    server2.mission_db.close()


def test_task21_frontend_js_grid_alignment_xss_and_focus_in_node():
    """Verify real map_renderer.js, survivor_manager.js, and history_manager.js behavior in Node.js."""
    node_script = r"""
const fs = require("fs");
const path = require("path");
const vm = require("vm");
const assert = require("assert");

const jsDir = path.join(process.env.GCS_ROOT, "frontend", "js");
const mapJs = fs.readFileSync(path.join(jsDir, "map_renderer.js"), "utf8");
const survJs = fs.readFileSync(path.join(jsDir, "survivor_manager.js"), "utf8");
const histJs = fs.readFileSync(path.join(jsDir, "history_manager.js"), "utf8");

function makeMockCtx() {
  const texts = [];
  const base = {
    fillStyle: "", strokeStyle: "", lineWidth: 1, font: "", textAlign: "", textBaseline: "",
    _texts: texts,
    fillText(txt) { texts.push(txt); },
    createRadialGradient() { return { addColorStop() {} }; },
    createLinearGradient() { return { addColorStop() {} }; },
    measureText(s) { return { width: String(s || "").length * 6 }; }
  };
  return new Proxy(base, {
    get(target, prop) {
      if (prop in target) return target[prop];
      return () => {};
    }
  });
}

function makeElement(tag) {
  const el = {
    tagName: tag.toUpperCase(),
    className: "",
    id: "",
    textContent: "",
    style: {},
    dataset: {},
    children: [],
    parentNode: null,
    classList: {
      add() {},
      remove() {},
      contains() { return false; }
    },
    addEventListener(evt, fn) { this["_on_" + evt] = fn; },
    appendChild(child) {
      child.parentNode = this;
      this.children.push(child);
      return child;
    },
    prepend(child) {
      child.parentNode = this;
      this.children.unshift(child);
      return child;
    },
    querySelector(sel) {
      const cls = sel.startsWith(".") ? sel.slice(1) : sel;
      return this.children.find((c) => String(c.className || "").split(/\s+/).includes(cls)) || null;
    },
    remove() {
      if (this.parentNode) {
        this.parentNode.children = this.parentNode.children.filter((c) => c !== this);
        this.parentNode = null;
      }
    },
    set innerHTML(v) {
      if (v === "") this.children = [];
      this._innerHTML = v;
    },
    get innerHTML() { return this._innerHTML || ""; }
  };
  if (tag.toUpperCase() === "CANVAS") {
    el.width = 800;
    el.height = 800;
    el.getContext = () => makeMockCtx();
  }
  return el;
}

const byId = {
  "map-canvas": Object.assign(makeElement("canvas"), {
    width: 800,
    height: 800,
    parentElement: { clientWidth: 800, clientHeight: 800 },
    getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 800 }; }
  }),
  "map-coord-readout": makeElement("div"),
  "survivor-cards-container": makeElement("div"),
  "survivor-summary-count": makeElement("span"),
  "survivor-toast": makeElement("div"),
  "toast-details": makeElement("div"),
  "btn-toast-dismiss": makeElement("button"),
  "history-missions-tbody": makeElement("tbody"),
  "history-state-banner": makeElement("div"),
  "history-detail-panel": makeElement("div"),
  "history-detail-title": makeElement("div"),
  "history-detail-summary": makeElement("div"),
  "history-detail-survivors": makeElement("div"),
  "history-detail-events": makeElement("div")
};

const sandbox = {
  window: { addEventListener() {}, requestAnimationFrame() {}, GCS_MAP: null },
  document: {
    getElementById(id) { return byId[id] || null; },
    createElement(tag) { return makeElement(tag); },
    createTextNode(txt) { return { nodeType: 3, textContent: String(txt || "") }; },
    querySelector() { return null; },
    querySelectorAll() { return []; }
  },
  requestAnimationFrame: () => 1,
  cancelAnimationFrame: () => {},
  console,
  Math,
  Date,
  setTimeout: () => 1,
  clearTimeout: () => {}
};
sandbox.window.document = sandbox.document;
vm.createContext(sandbox);
const [GCSMapRenderer, GCSSurvivorManager, GCSHistoryManager] = vm.runInContext(
  mapJs + "\n" + survJs + "\n" + histJs + "\n[GCSMapRenderer, GCSSurvivorManager, GCSHistoryManager];",
  sandbox
);

const mr = new GCSMapRenderer("map-canvas", "map-coord-readout");
mr.updateGridConfig({ grid_width_meters: 20, grid_height_meters: 20, cell_size_meters: 2.5, origin_x: 0, origin_y: 0 });
// Coordinate (3.75, 6.25) -> col B (index 1), row 3 (index 2) => B3 matching GridManager!
mr.droneX = 3.75;
mr.droneY = 6.25;
mr._updateCoordReadout();
assert.strictEqual(byId["map-coord-readout"].textContent.includes("B3"), true, "Expected B3 in readout, got " + byId["map-coord-readout"].textContent);

// focusOnSurvivor returns true for valid numeric coordinates and false for null coordinates
assert.strictEqual(mr.focusOnSurvivor(3.75, 6.25), true);
assert.strictEqual(mr.focusOnSurvivor(null, null), false);

// XSS-safe rendering + confirmed/unconfirmed separation in GCSSurvivorManager
const sm = new GCSSurvivorManager(mr);
sm.addOrUpdateSurvivor({
  id: "S12<img src=x onerror=alert(1)>",
  local_x: 3.75,
  local_y: 6.25,
  grid_cell: "B3",
  confidence: 0.94,
  source: "FUSED_AI",
  status: "LOST",
  coord_frame: "map",
  first_seen_str: "10:00:00",
  last_seen_str: "10:01:00",
  confirmed_human: true
});
sm.addOrUpdateSurvivor({
  id: "H01",
  local_x: null,
  local_y: null,
  grid_cell: "UNAVAILABLE",
  confidence: 0.71,
  source: "MLX90640",
  status: "UNCONFIRMED",
  confirmed_human: false
});
assert.strictEqual(byId["survivor-summary-count"].textContent, "SURVIVORS: 1 / 6 | HEAT CAND: 1");
assert.strictEqual(byId["survivor-cards-container"].children.length, 2);
// Ensure raw textContent holds XSS string literally without executing HTML injection
assert.strictEqual(byId["survivor-cards-container"].innerHTML, "");

// Verify canvas grid rendering & survivor markers execute cleanly with aligned labels (col A-H, row 1-8)
mr.addSurvivor({ id: "S12", local_x: 3.75, local_y: 6.25, status: "LOST", confirmed_human: true });
mr.addSurvivor({ id: "H01", local_x: null, local_y: null, status: "UNCONFIRMED", confirmed_human: false });
mr._drawArenaGrid(mr.ctx);
mr._drawSurvivors(mr.ctx);
assert.strictEqual(mr.ctx._texts.includes("B3"), true);
assert.strictEqual(mr.ctx._texts.includes("H8"), true);
assert.strictEqual(mr.ctx._texts.includes("S12"), true);
assert.strictEqual(mr.ctx._texts.some((t) => String(t).includes("H01")), false);

// Safe rendering in GCSHistoryManager detail panel
const hm = new GCSHistoryManager();
hm.renderMissionDetail({
  mission: {
    mission_id: "MSN-1",
    mission_name: "<script>alert(1)</script>",
    operating_profile: "HARDWARE",
    status: "MISSION_COMPLETE",
    start_timestamp: 1700000000,
    end_timestamp: 1700000042,
    duration_sec: 42,
    survivor_count: 1,
    unconfirmed_count: 1
  },
  survivors: [{ survivor_id: "S12", grid_cell: "B3", x_m: 3.75, y_m: 6.25, confidence: 0.94, source: "FUSED_AI", status: "CONFIRMED", confirmed_human: true }],
  unconfirmed_observations: [{ survivor_id: "H01", grid_cell: "D5", x_m: 8.5, y_m: 11.2, confidence: 0.72, source: "MLX90640", status: "UNCONFIRMED", confirmed_human: false }],
  summary: { final_status: "MISSION_COMPLETE" },
  events: [],
  failsafes: []
});
assert.strictEqual(byId["history-detail-survivors"].children.length, 2);
assert.strictEqual(byId["history-detail-survivors"].children[1].textContent.includes("[UNCONFIRMED]"), true);
console.log("NODE_FRONTEND_OK");
"""
    proc = subprocess.run(
        ["node", "-"],
        input=node_script,
        env={**os.environ, "GCS_ROOT": str(GCS_ROOT)},
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"Node frontend test failed:\nSTDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
    assert "NODE_FRONTEND_OK" in proc.stdout


@pytest.mark.asyncio
async def test_task21_websocket_command_with_ros2_manager_attached(tmp_path):
    """
    Regression test for Task 21.1 WebSocket TypeError:
    ROS2IntegrationManager._hook_server_commands must accept `ws=ws` passed by
    GCSServer._websocket_handler so live WS survivor commands succeed end-to-end.
    """
    import asyncio

    server = _make_server(tmp_path, profile="SIMULATION")
    ros_mgr = ROS2IntegrationManager(server.queue, server=server)
    ros_mgr.start()
    await server.start_server()
    try:
        ws_url = f"http://127.0.0.1:{server.port}/ws"
        seen = {}
        errors = []
        async with aiohttp.ClientSession() as sess:
            async with sess.ws_connect(ws_url) as ws:
                await ws.send_json(
                    {
                        "type": "command",
                        "action": "simulate_survivor",
                        "params": {"x": 3.75, "y": 6.25},
                    }
                )
                # Duplicate proximity injection should NOT create a second survivor
                await ws.send_json(
                    {
                        "type": "command",
                        "action": "simulate_survivor",
                        "params": {"x": 3.85, "y": 6.30},
                    }
                )
                # Unknown action must return structured error without crashing WS
                await ws.send_json({"type": "command", "action": "nonexistent_cmd", "params": {}})

                deadline = time.monotonic() + 4.0
                required = {"grid_config", "survivor_detected", "telemetry", "system_health"}
                while time.monotonic() < deadline and not (required.issubset(seen.keys()) and errors):
                    msg = await asyncio.wait_for(ws.receive(), timeout=2.0)
                    assert msg.type not in (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED), (
                        f"WebSocket closed unexpectedly with {msg.data}"
                    )
                    if msg.type == aiohttp.WSMsgType.TEXT:
                        data = msg.json()
                        mtype = data.get("type")
                        if mtype == "error":
                            errors.append(data)
                        elif mtype:
                            seen.setdefault(mtype, data)

        assert {"grid_config", "survivor_detected", "telemetry", "system_health"}.issubset(seen.keys())
        assert seen["grid_config"]["cell_size_meters"] == 1.0
        assert seen["survivor_detected"]["id"] == "S01"
        assert seen["survivor_detected"]["grid_cell"] == "D7"
        assert any(e.get("code") == "UNKNOWN_ACTION" for e in errors)
        assert not any(ev.get("code") == "HTTP_INTERNAL_ERROR" for ev in server.security_events)

        assert server.survivor_engine.confirmed_survivor_count == 1
        mid = server.current_mission_id
        assert mid is not None
        surv_rows = server.mission_db.get_mission_survivors(mid)
        assert surv_rows["confirmed_count"] == 1
        assert len(surv_rows["survivors"]) == 1
        assert surv_rows["survivors"][0]["survivor_id"] == "S01"

        rep = server.generate_mission_report()
        assert rep["survivors_found"] == 1
        bundle = LogExporter.build_mission_json_bundle(server.mission_db, mid)
        assert bundle["mission"]["survivor_count"] == 1
    finally:
        ros_mgr.stop()
        await server.stop_server()
