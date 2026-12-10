"""
Configurable System Resource Monitor for Raspberry Pi 5 (8GB ARM64) & GCS Host.
Monitors CPU utilization, RAM usage, SoC temperature, and storage capacity with
configurable warning/critical thresholds and graceful cross-platform fallbacks.
"""
import os
from pathlib import Path
import platform
import shutil
import time
from typing import Dict, Any, List, Optional

from config.config_manager import ResourceMonitorConfig

try:
    import psutil
    PSUTIL_AVAILABLE = True
except ImportError:
    psutil = None
    PSUTIL_AVAILABLE = False


class ResourceMonitor:
    """Collects CPU, RAM, temperature, and storage metrics without GPU/NVIDIA dependencies."""

    def __init__(self, config: Optional[ResourceMonitorConfig] = None):
        self.config = config or ResourceMonitorConfig()
        self._last_poll_time: float = 0.0
        self._last_snapshot: Optional[Dict[str, Any]] = None

    def _read_cpu_pct(self) -> float:
        if PSUTIL_AVAILABLE and psutil is not None:
            try:
                return round(float(psutil.cpu_percent(interval=None)), 1)
            except Exception:
                pass
        if hasattr(os, "getloadavg"):
            try:
                load1 = os.getloadavg()[0]
                cpus = os.cpu_count() or 1
                return round(min(100.0, (load1 / cpus) * 100.0), 1)
            except Exception:
                pass
        return 0.0

    def _read_ram_metrics(self) -> Dict[str, float]:
        if PSUTIL_AVAILABLE and psutil is not None:
            try:
                vm = psutil.virtual_memory()
                return {
                    "ram_used_mb": round(vm.used / (1024 * 1024), 1),
                    "ram_total_mb": round(vm.total / (1024 * 1024), 1),
                    "ram_pct": round(float(vm.percent), 1),
                }
            except Exception:
                pass

        meminfo = Path("/proc/meminfo")
        if meminfo.exists():
            try:
                vals: Dict[str, int] = {}
                for line in meminfo.read_text(encoding="utf-8", errors="ignore").splitlines():
                    parts = line.split(":")
                    if len(parts) == 2:
                        num = parts[1].strip().split()[0]
                        vals[parts[0]] = int(num)
                total_kb = vals.get("MemTotal", 0)
                avail_kb = vals.get("MemAvailable", vals.get("MemFree", 0))
                used_kb = max(0, total_kb - avail_kb)
                pct = (used_kb / total_kb * 100.0) if total_kb > 0 else 0.0
                return {
                    "ram_used_mb": round(used_kb / 1024.0, 1),
                    "ram_total_mb": round(total_kb / 1024.0, 1),
                    "ram_pct": round(pct, 1),
                }
            except Exception:
                pass

        return {"ram_used_mb": 0.0, "ram_total_mb": 0.0, "ram_pct": 0.0}

    def _read_temperature_c(self) -> Optional[float]:
        tz = Path(self.config.thermal_zone_path)
        if tz.exists():
            try:
                raw = tz.read_text(encoding="utf-8", errors="ignore").strip()
                val = float(raw)
                return round(val / 1000.0 if val > 200.0 else val, 1)
            except Exception:
                pass

        if PSUTIL_AVAILABLE and psutil is not None and hasattr(psutil, "sensors_temperatures"):
            try:
                temps = psutil.sensors_temperatures() or {}
                for entries in temps.values():
                    if entries:
                        return round(float(entries[0].current), 1)
            except Exception:
                pass
        return None

    def _read_storage_metrics(self) -> Dict[str, Any]:
        target = Path(self.config.storage_path)
        if not target.exists():
            target = Path(__file__).resolve().anchor or Path(".")
        try:
            usage = shutil.disk_usage(str(target))
            pct = (usage.used / usage.total * 100.0) if usage.total > 0 else 0.0
            return {
                "storage_path": str(target),
                "storage_used_gb": round(usage.used / (1024 ** 3), 2),
                "storage_total_gb": round(usage.total / (1024 ** 3), 2),
                "storage_pct": round(pct, 1),
            }
        except Exception:
            return {
                "storage_path": str(target),
                "storage_used_gb": 0.0,
                "storage_total_gb": 0.0,
                "storage_pct": 0.0,
            }

    def _read_uptime_sec(self) -> Optional[float]:
        if PSUTIL_AVAILABLE and psutil is not None:
            try:
                boot = psutil.boot_time()
                return round(max(0.0, time.time() - float(boot)), 1)
            except Exception:
                pass
        uptime_proc = Path("/proc/uptime")
        if uptime_proc.exists():
            try:
                first = uptime_proc.read_text(encoding="utf-8", errors="ignore").strip().split()[0]
                return round(max(0.0, float(first)), 1)
            except Exception:
                pass
        return None

    @staticmethod
    def _detect_raspberry_pi() -> Dict[str, Any]:
        sys_name = platform.system()
        arch = platform.machine()
        model_name = ""
        is_rpi = False
        if sys_name == "Linux":
            for model_path in (
                Path("/proc/device-tree/model"),
                Path("/sys/firmware/devicetree/base/model"),
            ):
                if model_path.exists():
                    try:
                        model_name = model_path.read_text(encoding="utf-8", errors="ignore").rstrip("\x00").strip()
                        if "raspberry pi" in model_name.lower():
                            is_rpi = True
                        break
                    except Exception:
                        pass
        data_source = "RASPBERRY_PI_ONBOARD" if is_rpi else f"DEV_HOST_{(sys_name or 'UNKNOWN').upper()}"
        return {
            "is_raspberry_pi": is_rpi,
            "board_model": model_name or f"{sys_name} {arch}",
            "data_source": data_source,
        }

    def evaluate_alerts(self, metrics: Dict[str, Any]) -> Dict[str, Any]:
        """Evaluates configured warning/critical thresholds on collected metrics."""
        alerts: List[Dict[str, str]] = []
        severity = "NOMINAL"

        def _check(metric_key: str, label: str, warn: float, crit: float, unit: str):
            nonlocal severity
            val = metrics.get(metric_key)
            if val is None:
                return
            if val >= crit:
                severity = "CRITICAL"
                alerts.append({"metric": metric_key, "level": "CRITICAL", "message": f"{label} critical: {val}{unit} >= {crit}{unit}"})
            elif val >= warn:
                if severity != "CRITICAL":
                    severity = "WARNING"
                alerts.append({"metric": metric_key, "level": "WARNING", "message": f"{label} high: {val}{unit} >= {warn}{unit}"})

        _check("cpu_pct", "CPU", self.config.cpu_warning_pct, self.config.cpu_critical_pct, "%")
        _check("ram_pct", "RAM", self.config.ram_warning_pct, self.config.ram_critical_pct, "%")
        _check("temperature_c", "Temperature", self.config.temp_warning_c, self.config.temp_critical_c, "C")
        _check("storage_pct", "Storage", self.config.storage_warning_pct, self.config.storage_critical_pct, "%")

        return {"status": severity, "alerts": alerts}

    def sample(self, force: bool = False) -> Dict[str, Any]:
        """Samples CPU, RAM, temperature, and storage metrics (respecting poll_interval_sec)."""
        now = time.time()
        if (
            not force
            and self._last_snapshot is not None
            and (now - self._last_poll_time) < self.config.poll_interval_sec
        ):
            return self._last_snapshot

        ram = self._read_ram_metrics()
        storage = self._read_storage_metrics()
        host_info = self._detect_raspberry_pi()
        metrics: Dict[str, Any] = {
            "type": "resource_status",
            "timestamp": round(now, 3),
            "enabled": self.config.enabled,
            "platform": platform.system(),
            "os_name": platform.system(),
            "os_release": platform.release(),
            "os_platform": platform.platform(),
            "arch": platform.machine(),
            "architecture": platform.machine(),
            "uptime_sec": self._read_uptime_sec(),
            **host_info,
            "cpu_pct": self._read_cpu_pct(),
            **ram,
            "temperature_c": self._read_temperature_c(),
            **storage,
        }
        alert_eval = self.evaluate_alerts(metrics)
        metrics.update(alert_eval)
        metrics["warnings"] = [a["message"] for a in alert_eval.get("alerts", [])]
        self._last_poll_time = now
        self._last_snapshot = metrics
        return metrics

