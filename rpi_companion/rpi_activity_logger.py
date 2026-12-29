#!/usr/bin/env python3
"""Thread-safe Raspberry Pi 5 activity, LoRa & command logger (JSONL + CSV + self-contained HTML viewer)."""

from collections import deque
import csv
from datetime import datetime, timedelta, timezone
import json
import os
import shutil
import struct
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

_IST_TZ = timezone(timedelta(hours=5, minutes=30))

_MAV_MSG_NAMES: Dict[int, str] = {
    0: "HEARTBEAT",
    11: "SET_MODE",
    20: "PARAM_REQUEST_READ",
    21: "PARAM_REQUEST_LIST",
    22: "PARAM_VALUE",
    23: "PARAM_SET",
    66: "REQUEST_DATA_STREAM",
    69: "MANUAL_CONTROL",
    75: "COMMAND_INT",
    76: "COMMAND_LONG",
    77: "COMMAND_ACK",
    84: "SET_POSITION_TARGET_LOCAL_NED",
    86: "SET_POSITION_TARGET_GLOBAL_INT",
    176: "DO_SET_MODE",
    251: "NAMED_VALUE_FLOAT",
    253: "STATUSTEXT",
}

_MAV_CMD_NAMES: Dict[int, str] = {
    20: "NAV_RETURN_TO_LAUNCH",
    21: "NAV_LAND",
    22: "NAV_TAKEOFF",
    176: "MAV_CMD_DO_SET_MODE",
    185: "MAV_CMD_DO_FLIGHTTERMINATION",
    206: "MAV_CMD_DO_SET_CAM_TRIGG_DIST",
    400: "MAV_CMD_COMPONENT_ARM_DISARM",
    511: "MAV_CMD_SET_MESSAGE_INTERVAL",
    519: "MAV_CMD_REQUEST_MESSAGE",
    2000: "MAV_CMD_IMAGE_START_CAPTURE",
}

_KILL_CMD_NAMES: Dict[int, str] = {
    0x01: "HEARTBEAT_ARMED",
    0x02: "KILL_TRIGGER",
    0x03: "ARM_RESET",
}


def kill_cmd_name(cmd: int) -> str:
    """Return human-readable label for a LoRa KillFrame command byte."""
    return _KILL_CMD_NAMES.get(int(cmd), f"CMD_0x{int(cmd):02X}")


def summarize_mavlink_packet(raw: bytes) -> Dict[str, Any]:
    """Decode key routing/command fields from a MAVLink v1/v2 packet without external deps."""
    if not raw or len(raw) < 8:
        return {"valid": False, "len": len(raw) if raw else 0}
    stx = raw[0]
    if stx == 0xFE and len(raw) >= 8:
        plen = raw[1]
        if len(raw) < plen + 8:
            return {"valid": False, "len": len(raw)}
        sys_id = raw[3]
        comp_id = raw[4]
        msg_id = raw[5]
        payload = raw[6:6 + plen]
        ver = 1
    elif stx == 0xFD and len(raw) >= 12:
        plen = raw[1]
        incompat = raw[2]
        flen = 12 + plen + (13 if (incompat & 0x01) else 0)
        if len(raw) < flen:
            return {"valid": False, "len": len(raw)}
        sys_id = raw[5]
        comp_id = raw[6]
        msg_id = raw[7] | (raw[8] << 8) | (raw[9] << 16)
        payload = raw[10:10 + plen]
        ver = 2
    else:
        return {"valid": False, "len": len(raw)}

    info: Dict[str, Any] = {
        "valid": True,
        "mav_ver": ver,
        "sys_id": sys_id,
        "comp_id": comp_id,
        "msg_id": msg_id,
        "msg_name": _MAV_MSG_NAMES.get(msg_id, f"MSG_{msg_id}"),
        "len": len(raw),
    }
    if msg_id == 76 and len(payload) >= 30:  # COMMAND_LONG
        p = payload.ljust(33, b"\x00")
        p1, p2, _p3, _p4, _p5, _p6, _p7, cmd_id, t_sys, t_comp, conf = struct.unpack("<fffffffHBBB", p[:33])
        info.update({
            "cmd_id": cmd_id,
            "cmd_name": _MAV_CMD_NAMES.get(cmd_id, f"MAV_CMD_{cmd_id}"),
            "target_sys": t_sys,
            "target_comp": t_comp,
            "param1": round(p1, 4),
            "param2": round(p2, 4),
            "confirmation": conf,
        })
    elif msg_id == 11 and len(payload) >= 5:  # SET_MODE
        p = payload.ljust(6, b"\x00")
        c_mode, t_sys, b_mode = struct.unpack("<IBB", p[:6])
        info.update({
            "cmd_name": "SET_MODE",
            "target_sys": t_sys,
            "base_mode": b_mode,
            "custom_mode": c_mode,
        })
    elif msg_id == 253 and len(payload) >= 2:  # STATUSTEXT
        sev = payload[0]
        txt = payload[1:51].split(b"\x00", 1)[0].decode("ascii", errors="ignore")
        info.update({"severity": sev, "text": txt})
    return info


_HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ISDC 2027 RPi 5 Activity &amp; LoRa Log Viewer</title>
<style>
  :root {
    --bg: #0b111a; --panel: #131c29; --panel-2: #192436; --border: #26354d;
    --text: #e6edf7; --muted: #8ea3bf; --accent: #38bdf8;
    --rx: #22c55e; --tx: #f59e0b; --int: #818cf8; --danger: #ef4444; --warn: #eab308;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif; background: var(--bg); color: var(--text); }
  header { padding: 16px 20px; background: var(--panel); border-bottom: 1px solid var(--border); display: flex; flex-wrap: wrap; gap: 12px; align-items: center; justify-content: space-between; }
  h1 { margin: 0; font-size: 18px; font-weight: 600; }
  .meta { color: var(--muted); font-size: 12px; margin-top: 4px; }
  .chips { display: flex; flex-wrap: wrap; gap: 8px; }
  .chip { padding: 4px 10px; border-radius: 999px; font-size: 12px; border: 1px solid var(--border); background: var(--panel-2); color: var(--muted); }
  .chip.on { border-color: rgba(34, 197, 94, 0.5); color: #86efac; background: rgba(34, 197, 94, 0.12); }
  .controls { padding: 12px 20px; background: var(--panel); border-bottom: 1px solid var(--border); display: flex; flex-wrap: wrap; gap: 10px; align-items: center; }
  input[type="search"], select { background: var(--bg); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 7px 10px; font-size: 13px; }
  input[type="search"] { min-width: 240px; flex: 1; max-width: 420px; }
  .btn { background: var(--panel-2); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 6px 10px; font-size: 12px; cursor: pointer; }
  .btn.active { border-color: var(--accent); color: var(--accent); background: rgba(56, 189, 248, 0.12); }
  .stats { font-size: 12px; color: var(--muted); margin-left: auto; }
  .wrap { padding: 14px 20px 32px; overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
  th, td { text-align: left; padding: 8px 10px; border-bottom: 1px solid var(--border); vertical-align: top; }
  th { color: var(--muted); font-weight: 600; background: var(--panel); position: sticky; top: 0; }
  tr:hover td { background: rgba(255, 255, 255, 0.025); }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 12px; }
  .badge { display: inline-block; padding: 2px 7px; border-radius: 4px; font-size: 11px; font-weight: 600; }
  .dir-RX { background: rgba(34, 197, 94, 0.16); color: #86efac; }
  .dir-TX { background: rgba(245, 158, 11, 0.18); color: #fcd34d; }
  .dir-INTERNAL { background: rgba(129, 140, 248, 0.18); color: #c7d2fe; }
  .cat { background: var(--panel-2); color: var(--accent); border: 1px solid var(--border); }
  .kill { background: rgba(239, 68, 68, 0.2); color: #fca5a5; }
  details summary { cursor: pointer; color: var(--muted); }
  pre { margin: 6px 0 0; padding: 8px; border-radius: 6px; background: var(--bg); border: 1px solid var(--border); max-width: 520px; overflow-x: auto; white-space: pre-wrap; word-break: break-word; }
</style>
</head>
<body>
<header>
  <div>
    <h1>ISDC 2027 RPi 5 Activity &amp; LoRa Log</h1>
    <div class="meta" id="metaLine">Loading...</div>
  </div>
  <div class="chips" id="featureChips"></div>
</header>
<div class="controls">
  <input id="searchBox" type="search" placeholder="Search summary, event, LoRa payload, command...">
  <select id="catFilter"><option value="ALL">All Categories</option></select>
  <select id="dirFilter">
    <option value="ALL">All Directions</option>
    <option value="RX">RX (Incoming)</option>
    <option value="TX">TX (Outgoing)</option>
    <option value="INTERNAL">INTERNAL</option>
  </select>
  <button class="btn" id="reverseBtn" type="button">Newest First</button>
  <span class="stats" id="statsLine"></span>
</div>
<div class="wrap">
  <table>
    <thead>
      <tr>
        <th>Time (IST)</th>
        <th>Elapsed</th>
        <th>Dir</th>
        <th>Category</th>
        <th>Source</th>
        <th>Event</th>
        <th>Summary</th>
        <th>LoRa / Kill</th>
        <th>Details</th>
      </tr>
    </thead>
    <tbody id="tbody"></tbody>
  </table>
</div>
<script id="log-payload" type="application/json">__PAYLOAD_JSON__</script>
<script>
(function() {
  const payload = JSON.parse(document.getElementById("log-payload").textContent || "{}");
  const events = payload.events || [];
  const features = payload.connected_features || {};
  const meta = payload.meta || {};
  let newestFirst = true;

  document.getElementById("metaLine").textContent =
    `Session: ${meta.session_tag || "-"} | Total logged: ${meta.total_events || events.length} | Showing: ${events.length} | Updated: ${meta.updated_ist || "-"}`;

  const chipsEl = document.getElementById("featureChips");
  Object.keys(features).sort().forEach((k) => {
    const f = features[k] || {};
    const span = document.createElement("span");
    span.className = "chip" + (f.connected ? " on" : "");
    span.textContent = f.connected ? `${k}: ON${f.detail ? " (" + f.detail + ")" : ""}` : `${k}: OFF`;
    chipsEl.appendChild(span);
  });

  const catSel = document.getElementById("catFilter");
  Array.from(new Set(events.map((e) => e.category).filter(Boolean))).sort().forEach((c) => {
    const opt = document.createElement("option");
    opt.value = c;
    opt.textContent = c;
    catSel.appendChild(opt);
  });

  const searchBox = document.getElementById("searchBox");
  const dirSel = document.getElementById("dirFilter");
  const reverseBtn = document.getElementById("reverseBtn");
  const tbody = document.getElementById("tbody");
  const statsLine = document.getElementById("statsLine");

  function esc(s) {
    return String(s == null ? "" : s)
      .replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;");
  }

  function render() {
    const q = searchBox.value.trim().toLowerCase();
    const cat = catSel.value;
    const dir = dirSel.value;
    let rows = events.filter((e) => {
      if (cat !== "ALL" && e.category !== cat) return false;
      if (dir !== "ALL" && e.direction !== dir) return false;
      if (!q) return true;
      return JSON.stringify(e).toLowerCase().includes(q);
    });
    if (newestFirst) rows = rows.slice().reverse();
    statsLine.textContent = `${rows.length} matching row(s)`;

    const htmlRows = rows.slice(0, 1000).map((e) => {
      const loraBits = [];
      if (e.lora_rf_chip) loraBits.push(e.lora_rf_chip);
      if (e.lora_freq_mhz != null && e.lora_freq_mhz !== "") loraBits.push(`${e.lora_freq_mhz}MHz`);
      if (e.lora_rssi_dbm != null && e.lora_rssi_dbm !== "") loraBits.push(`RSSI ${e.lora_rssi_dbm}`);
      if (e.lora_snr_db != null && e.lora_snr_db !== "") loraBits.push(`SNR ${e.lora_snr_db}`);
      if (e.kill_state) loraBits.push(e.kill_state);
      const isKill = String(e.kill_state || "").includes("TRIGGERED") || String(e.event || "").includes("KILL");
      const details = e.data && Object.keys(e.data).length
        ? `<details><summary>JSON</summary><pre class="mono">${esc(JSON.stringify(e.data, null, 2))}</pre></details>`
        : "";
      return `<tr>
        <td class="mono">${esc(e.ist_time)}</td>
        <td class="mono">${Number(e.elapsed_s || 0).toFixed(2)}s</td>
        <td><span class="badge dir-${esc(e.direction)}">${esc(e.direction)}</span></td>
        <td><span class="badge cat">${esc(e.category)}</span></td>
        <td class="mono">${esc(e.source)}</td>
        <td class="mono">${esc(e.event)}</td>
        <td>${esc(e.summary)}</td>
        <td class="mono">${isKill ? '<span class="badge kill">' + esc(loraBits.join(" | ")) + '</span>' : esc(loraBits.join(" | "))}</td>
        <td>${details}</td>
      </tr>`;
    }).join("");
    tbody.innerHTML = htmlRows || '<tr><td colspan="9" style="color:var(--muted)">No matching events.</td></tr>';
  }

  searchBox.addEventListener("input", render);
  catSel.addEventListener("change", render);
  dirSel.addEventListener("change", render);
  reverseBtn.addEventListener("click", () => {
    newestFirst = !newestFirst;
    reverseBtn.textContent = newestFirst ? "Newest First" : "Oldest First";
    render();
  });
  render();
})();
</script>
</body>
</html>
"""


class RpiActivityLogger:
    """Thread-safe structured RPi activity, LoRa RF/USB, and command logger (JSONL + CSV + HTML)."""

    CSV_HEADER = [
        "ist_date",
        "ist_time",
        "elapsed_s",
        "category",
        "direction",
        "source",
        "event",
        "summary",
        "lora_rf_chip",
        "lora_freq_mhz",
        "lora_rssi_dbm",
        "lora_snr_db",
        "kill_state",
        "kill_stage",
        "command",
        "details_json",
    ]

    def __init__(
        self,
        out_dir: Optional[str] = None,
        html_refresh_s: float = 3.0,
        max_html_events: int = 2000,
        min_free_mb: int = 128,
        max_file_mb: int = 50,
    ) -> None:
        base_dir = out_dir or os.path.join(
            os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..")),
            "evidence_out",
        )
        self.logs_dir = os.path.join(base_dir, "Logs")
        self.html_refresh_s = max(0.5, float(html_refresh_s))
        self.min_free_bytes = max(16, int(min_free_mb)) * 1024 * 1024
        self.max_file_bytes = max(1, int(max_file_mb)) * 1024 * 1024
        self._lock = threading.RLock()
        self._t0 = time.monotonic()
        self._session_tag = ""
        self._part_idx = 0
        self.jsonl_path: Optional[str] = None
        self.csv_path: Optional[str] = None
        self.html_path: Optional[str] = None
        self._jsonl_fp: Optional[Any] = None
        self._csv_fp: Optional[Any] = None
        self._csv_writer: Optional[Any] = None
        self._html_events: Deque[Dict[str, Any]] = deque(maxlen=max(100, int(max_html_events)))
        self._total_events = 0
        self._dirty_html = False
        self._last_html_write = 0.0
        self._last_space_check = 0.0
        self._disk_low = False
        self._closed = False
        self._time_offset_s = 0.0
        self._throttle_at: Dict[str, float] = {}
        self._features: Dict[str, Dict[str, Any]] = {}

    def set_time_offset(self, offset_s: Optional[float]) -> None:
        """Apply Pixhawk GPS/UNIX time offset (seconds) when available."""
        if offset_s is not None:
            with self._lock:
                self._time_offset_s = float(offset_s)

    def _ist_now(self) -> datetime:
        return datetime.fromtimestamp(time.time() + self._time_offset_s, tz=_IST_TZ)

    def _has_disk_space(self, now: float) -> bool:
        if (now - self._last_space_check) < 20.0:
            return not self._disk_low
        self._last_space_check = now
        try:
            os.makedirs(self.logs_dir, exist_ok=True)
            free_b = shutil.disk_usage(self.logs_dir).free
            self._disk_low = free_b < self.min_free_bytes
            return not self._disk_low
        except OSError:
            return False

    def _ensure_open(self, now: float) -> bool:
        if self._closed:
            return False
        if not self._has_disk_space(now):
            return False
        if self._jsonl_fp is not None and self.jsonl_path is not None:
            try:
                if os.path.getsize(self.jsonl_path) >= self.max_file_bytes:
                    self._close_handles()
                else:
                    return True
            except OSError:
                return True
        if self._jsonl_fp is not None:
            return True

        os.makedirs(self.logs_dir, exist_ok=True)
        base_tag = self._ist_now().strftime("%Y-%m-%d_%H-%M-%S_IST")
        self._part_idx += 1
        tag = base_tag if self._part_idx == 1 else f"{base_tag}_p{self._part_idx}"
        self._session_tag = tag
        self.jsonl_path = os.path.join(self.logs_dir, f"Rpi_Activity_{tag}.jsonl")
        self.csv_path = os.path.join(self.logs_dir, f"Rpi_Activity_{tag}.csv")
        self.html_path = os.path.join(self.logs_dir, f"Rpi_Activity_{tag}.html")
        self._jsonl_fp = open(self.jsonl_path, "a", encoding="utf-8", buffering=1)
        need_hdr = (not os.path.exists(self.csv_path)) or os.path.getsize(self.csv_path) == 0
        self._csv_fp = open(self.csv_path, "a", newline="", encoding="utf-8", buffering=1)
        self._csv_writer = csv.writer(self._csv_fp)
        if need_hdr:
            self._csv_writer.writerow(self.CSV_HEADER)
            self._csv_fp.flush()
        return True

    def set_feature_connected(self, feature: str, connected: bool, detail: str = "") -> Optional[bool]:
        """Track connected state for a subsystem; returns True on state transition."""
        with self._lock:
            prev = self._features.get(feature)
            prev_conn = bool(prev and prev.get("connected"))
            self._features[feature] = {
                "connected": bool(connected),
                "detail": detail if connected else "",
                "updated_ist": self._ist_now().strftime("%H:%M:%S"),
            }
            if prev is None:
                return True if connected else False
            return prev_conn != bool(connected)

    def is_feature_connected(self, feature: str) -> bool:
        """Return True when the named hardware/subsystem is currently marked connected."""
        with self._lock:
            info = self._features.get(feature)
            return bool(info and info.get("connected"))

    def log(
        self,
        category: str,
        direction: str,
        source: str,
        event: str,
        summary: str,
        *,
        data: Optional[Dict[str, Any]] = None,
        lora_rf_chip: str = "",
        lora_freq_mhz: Optional[float] = None,
        lora_rssi_dbm: Optional[int] = None,
        lora_snr_db: Optional[float] = None,
        kill_state: str = "",
        kill_stage: str = "",
        command: str = "",
        now: Optional[float] = None,
    ) -> None:
        """Append one structured activity record to JSONL, CSV, and buffered HTML viewer."""
        cur_now = time.monotonic() if now is None else float(now)
        with self._lock:
            if not self._ensure_open(cur_now):
                return
            assert self._jsonl_fp is not None and self._csv_fp is not None and self._csv_writer is not None
            dt = self._ist_now()
            ist_date = dt.strftime("%Y-%m-%d")
            ist_time = dt.strftime("%H:%M:%S.%f")[:-3]
            elapsed_s = round(max(0.0, cur_now - self._t0), 3)
            payload_data = dict(data) if data else {}
            freq_val = round(float(lora_freq_mhz), 3) if lora_freq_mhz is not None else None
            rssi_val = int(lora_rssi_dbm) if lora_rssi_dbm is not None else None
            snr_val = round(float(lora_snr_db), 2) if lora_snr_db is not None else None

            record: Dict[str, Any] = {
                "timestamp_iso": dt.isoformat(timespec="milliseconds"),
                "ist_date": ist_date,
                "ist_time": ist_time,
                "elapsed_s": elapsed_s,
                "category": str(category).upper(),
                "direction": str(direction).upper(),
                "source": str(source),
                "event": str(event),
                "summary": str(summary),
                "lora_rf_chip": str(lora_rf_chip or ""),
                "lora_freq_mhz": freq_val,
                "lora_rssi_dbm": rssi_val,
                "lora_snr_db": snr_val,
                "kill_state": str(kill_state or ""),
                "kill_stage": str(kill_stage or ""),
                "command": str(command or ""),
                "data": payload_data,
            }

            self._jsonl_fp.write(json.dumps(record, separators=(",", ":"), ensure_ascii=False) + "\n")
            self._jsonl_fp.flush()

            details_str = json.dumps(payload_data, separators=(",", ":"), ensure_ascii=False) if payload_data else ""
            self._csv_writer.writerow([
                ist_date,
                ist_time,
                f"{elapsed_s:.3f}",
                record["category"],
                record["direction"],
                record["source"],
                record["event"],
                record["summary"],
                record["lora_rf_chip"],
                f"{freq_val:.3f}" if freq_val is not None else "",
                str(rssi_val) if rssi_val is not None else "",
                f"{snr_val:.2f}" if snr_val is not None else "",
                record["kill_state"],
                record["kill_stage"],
                record["command"],
                details_str,
            ])
            self._csv_fp.flush()

            self._html_events.append(record)
            self._total_events += 1
            self._dirty_html = True
            if (cur_now - self._last_html_write) >= self.html_refresh_s:
                self._flush_html_unlocked(cur_now)

    def log_if_connected(
        self,
        feature: str,
        category: str,
        direction: str,
        source: str,
        event: str,
        summary: str,
        **kwargs: Any,
    ) -> bool:
        """Log an event only if the given hardware/feature is currently connected."""
        with self._lock:
            if not self.is_feature_connected(feature):
                return False
            self.log(category, direction, source, event, summary, **kwargs)
            return True

    def log_throttled(
        self,
        throttle_key: str,
        interval_s: float,
        category: str,
        direction: str,
        source: str,
        event: str,
        summary: str,
        *,
        require_feature: Optional[str] = None,
        now: Optional[float] = None,
        **kwargs: Any,
    ) -> bool:
        """Log periodic snapshot at most once per interval_s (optionally gated on connected feature)."""
        cur_now = time.monotonic() if now is None else float(now)
        with self._lock:
            if require_feature and not self.is_feature_connected(require_feature):
                return False
            last = self._throttle_at.get(throttle_key)
            if last is not None and (cur_now - last) < max(0.1, float(interval_s)):
                return False
            self._throttle_at[throttle_key] = cur_now
            self.log(category, direction, source, event, summary, now=cur_now, **kwargs)
            return True

    def _flush_html_unlocked(self, now: Optional[float] = None) -> None:
        if not self.html_path or not self._dirty_html:
            return
        cur_now = time.monotonic() if now is None else float(now)
        payload = {
            "meta": {
                "session_tag": self._session_tag,
                "total_events": self._total_events,
                "updated_ist": self._ist_now().strftime("%Y-%m-%d %H:%M:%S IST"),
            },
            "connected_features": self._features,
            "events": list(self._html_events),
        }
        safe_json = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")
        doc = _HTML_TEMPLATE.replace("__PAYLOAD_JSON__", safe_json)
        tmp_path = f"{self.html_path}.tmp"
        try:
            with open(tmp_path, "w", encoding="utf-8") as hf:
                hf.write(doc)
            os.replace(tmp_path, self.html_path)
            self._dirty_html = False
            self._last_html_write = cur_now
        except OSError:
            try:
                if os.path.exists(tmp_path):
                    os.remove(tmp_path)
            except OSError:
                pass

    def flush_html(self) -> None:
        """Force an immediate refresh of the self-contained HTML log viewer."""
        with self._lock:
            self._flush_html_unlocked()

    def _close_handles(self) -> None:
        for fp in (self._jsonl_fp, self._csv_fp):
            if fp is not None:
                try:
                    fp.flush()
                    fp.close()
                except OSError:
                    pass
        self._jsonl_fp = None
        self._csv_fp = None
        self._csv_writer = None

    def close(self) -> None:
        """Flush final HTML viewer snapshot and close JSONL/CSV handles."""
        with self._lock:
            self._flush_html_unlocked()
            self._close_handles()
            self._closed = True


__all__ = ["RpiActivityLogger", "kill_cmd_name", "summarize_mavlink_packet"]
