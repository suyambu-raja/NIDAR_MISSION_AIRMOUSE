/**
 * System Event Log Terminal Controller for NIDAR AirMouse GCS.
 */
class GCSEventLog {
  constructor(terminalId = "event-terminal", clearBtnId = "btn-clear-log") {
    this.terminal = document.getElementById(terminalId);
    this.clearBtn = document.getElementById(clearBtnId);
    this.maxEntries = 300;

    if (this.clearBtn) {
      this.clearBtn.addEventListener("click", () => this.clear());
    }
  }

  appendEvent(evt) {
    if (!this.terminal || !evt || typeof evt !== "object") return;

    const allowedLevels = new Set(["INFO", "SUCCESS", "WARNING", "ERROR", "CRITICAL"]);
    const rawLevel = String(evt.level || "INFO").toUpperCase().trim();
    const safeLevel = allowedLevels.has(rawLevel) ? rawLevel : "INFO";

    const row = document.createElement("div");
    row.className = "log-entry";

    const timeSpan = document.createElement("span");
    timeSpan.className = "log-time";
    timeSpan.textContent = `[${String(evt.timestamp || "--:--:--")}]`;

    const levelSpan = document.createElement("span");
    levelSpan.className = `log-level-${safeLevel}`;
    levelSpan.textContent = `[${safeLevel}]`;

    const catSpan = document.createElement("span");
    catSpan.className = "log-category";
    catSpan.textContent = `[${String(evt.category || "SYSTEM")}]`;

    const msgSpan = document.createElement("span");
    msgSpan.className = "log-msg";
    msgSpan.textContent = String(evt.message || "");

    row.appendChild(timeSpan);
    row.appendChild(document.createTextNode(" "));
    row.appendChild(levelSpan);
    row.appendChild(document.createTextNode(" "));
    row.appendChild(catSpan);
    row.appendChild(document.createTextNode(" "));
    row.appendChild(msgSpan);

    this.terminal.appendChild(row);

    // Limit buffer
    while (this.terminal.childElementCount > this.maxEntries) {
      this.terminal.removeChild(this.terminal.firstElementChild);
    }

    // Auto-scroll
    this.terminal.scrollTop = this.terminal.scrollHeight;
  }

  clear() {
    if (this.terminal) {
      this.terminal.textContent = "";
    }
  }
}

window.GCSEventLog = GCSEventLog;
