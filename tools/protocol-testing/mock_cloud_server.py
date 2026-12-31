"""Temporary contract-compliant HTTP server for Tokos IoT development.

Implements contracts/protocols/cloud-edge/lan-http.md on port 8080 so esp32-main
can publish telemetry/events/progress, long-poll for signed commands, download
.gcode files, and send acks—plus serves a mobile-friendly operator dashboard on GET /.

Run from the repo root:
    python3 tools/protocol-testing/mock_cloud_server.py
    python3 tools/protocol-testing/mock_cloud_server.py --port 8080 --device-key tokos-dev-key
"""
from __future__ import annotations

import argparse
import hashlib
import hmac
import json
import os
import sys
import threading
import time
import urllib.parse
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
SCHEMAS_DIR = os.path.join(ROOT, "contracts", "schemas")
DEFAULT_GCODE_PATH = os.path.join(ROOT, "simulation", "scenarios", "warmup_and_square.gcode")

MAX_BODY_BYTES = 4096
MAX_GCODE_UPLOAD_BYTES = 512 * 1024
MAX_WAIT_SECONDS = 20

VALID_LEVELS = {"H", "N", "L", "U"}
VALID_SHAPES = {"S", "M", "U"}
VALID_CAM_STATES = {"not_fitted", "ok", "lost"}
VALID_HEALTH = {"HEALTHY", "MIN_D", "MAX_D", "UNHEALTHY"}
VALID_STATUSES = {
    "OFF", "H_CHECK", "IDLE", "INIT", "PRINTING", "PAUSED",
    "FAULT", "COMPLETED", "FAILED", "CANCELED", "OFFLINE", "UNKNOWN",
}
VALID_COMMANDS = {
    "PRINT_START", "STOP", "PAUSE", "RESUME",
    "FULLCHECK", "SHAPE_CHECK", "ACK_TERMINAL", "SET_CONFIG",
}
VALID_ACK_KINDS = {"ACCEPTED", "REJECTED", "DONE", "FAILED"}
VALID_REJECT_REASONS = {
    "STATE_CONFLICT", "EXPIRED", "DUPLICATE", "BAD_SIGNATURE",
    "UNSUPPORTED", "NOT_ALLOWED", "BUSY", "MALFORMED",
}
VALID_FAULT_SOURCES = {
    "thermal_hotend", "thermal_bed", "fan", "motion", "uno_link",
    "cam_link", "network", "power", "safety_chain", "vision",
}
VALID_SEVERITIES = {"INFO", "WARNING", "RECOVERABLE", "CRITICAL"}


def now_ms() -> int:
    return int(time.time() * 1000)


def canonical_mac(secret: str, envelope: dict[str, Any]) -> str:
    """HMAC-SHA256 over canonical JSON of every field except 'mac'."""
    unsigned = {k: v for k, v in envelope.items() if k != "mac"}
    raw = json.dumps(unsigned, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hmac.new(secret.encode("utf-8"), raw, hashlib.sha256).hexdigest()


def is_uuid(val: Any) -> bool:
    if not isinstance(val, str):
        return False
    try:
        uuid.UUID(val)
        return True
    except ValueError:
        return False


def is_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def is_num(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool)


def validate_envelope(doc: Any, expected_type: str | None = None) -> str | None:
    if not isinstance(doc, dict):
        return "body must be a JSON object"
    allowed = {
        "schema_version", "device_id", "msg_id", "seq", "ts",
        "time_synced", "type", "ttl_ms", "payload", "mac",
    }
    extra = set(doc.keys()) - allowed
    if extra:
        return f"unexpected envelope keys: {sorted(extra)}"
    required = {"schema_version", "device_id", "msg_id", "seq", "ts", "time_synced", "type", "payload"}
    missing = required - set(doc.keys())
    if missing:
        return f"missing envelope keys: {sorted(missing)}"
    if doc["schema_version"] != 1:
        return "schema_version must be 1"
    if not isinstance(doc["device_id"], str) or not (1 <= len(doc["device_id"]) <= 64):
        return "invalid device_id"
    if not is_uuid(doc["msg_id"]):
        return "msg_id must be a UUID"
    if not is_int(doc["seq"]) or doc["seq"] < 0:
        return "seq must be a non-negative integer"
    if not is_int(doc["ts"]):
        return "ts must be an integer timestamp in ms"
    if not isinstance(doc["time_synced"], bool):
        return "time_synced must be boolean"
    if expected_type and doc["type"] != expected_type:
        return f"type must be {expected_type!r}"
    if "ttl_ms" in doc and (not is_int(doc["ttl_ms"]) or doc["ttl_ms"] < 1):
        return "ttl_ms must be >= 1"
    if not isinstance(doc["payload"], dict):
        return "payload must be an object"
    if "mac" in doc:
        mac = doc["mac"]
        if not isinstance(mac, str) or len(mac) != 64 or any(c not in "0123456789abcdef" for c in mac):
            return "mac must be 64 lowercase hex chars"
    return None


def validate_thermal_obj(obj: Any, name: str) -> str | None:
    if not isinstance(obj, dict):
        return f"{name} must be an object"
    extra = set(obj.keys()) - {"level", "temp_c", "target_c"}
    if extra:
        return f"{name} has unexpected keys: {sorted(extra)}"
    if "level" not in obj or obj["level"] not in VALID_LEVELS:
        return f"{name}.level must be one of {sorted(VALID_LEVELS)}"
    if "temp_c" not in obj or (obj["temp_c"] is not None and not is_num(obj["temp_c"])):
        return f"{name}.temp_c must be number or null"
    if "target_c" in obj and obj["target_c"] is not None and not is_num(obj["target_c"]):
        return f"{name}.target_c must be number or null"
    return None


def validate_telemetry(doc: Any) -> str | None:
    err = validate_envelope(doc, "telemetry")
    if err:
        return err
    p = doc["payload"]
    allowed = {"flags", "hotend", "bed", "fan", "ambient_c", "cam_state", "uptime_s", "wifi_rssi_dbm", "job", "health"}
    extra = set(p.keys()) - allowed
    if extra:
        return f"telemetry payload has unexpected keys: {sorted(extra)}"
    for req in ("flags", "hotend", "bed", "fan", "uptime_s"):
        if req not in p:
            return f"telemetry payload missing {req}"
    if not is_int(p["flags"]) or not (0 <= p["flags"] <= 65535):
        return "flags must be 0..65535"
    if not is_int(p["uptime_s"]) or p["uptime_s"] < 0:
        return "uptime_s must be >= 0"
    for zone in ("hotend", "bed"):
        zerr = validate_thermal_obj(p[zone], zone)
        if zerr:
            return zerr
    fan = p["fan"]
    if not isinstance(fan, dict):
        return "fan must be an object"
    if set(fan.keys()) - {"level", "rpm", "commanded_pwm"}:
        return "fan has unexpected keys"
    if fan.get("level") not in VALID_LEVELS:
        return "fan.level invalid"
    if "rpm" not in fan or (fan["rpm"] is not None and (not is_num(fan["rpm"]) or fan["rpm"] < 0)):
        return "fan.rpm must be >= 0 or null"
    if "commanded_pwm" in fan and fan["commanded_pwm"] is not None:
        if not is_num(fan["commanded_pwm"]) or not (0 <= fan["commanded_pwm"] <= 1):
            return "fan.commanded_pwm must be 0..1 or null"
    if "cam_state" in p and p["cam_state"] not in VALID_CAM_STATES:
        return "cam_state invalid"
    if "health" in p:
        if not isinstance(p["health"], dict) or set(p["health"].keys()) - {"hotend", "bed", "fan"}:
            return "health object invalid"
        for k, v in p["health"].items():
            if v not in VALID_HEALTH:
                return f"health.{k} invalid"
    if "job" in p:
        job = p["job"]
        if not isinstance(job, dict) or set(job.keys()) != {"job_id", "lines_acked", "lines_total"}:
            return "job object invalid"
        if not is_uuid(job["job_id"]) or not is_int(job["lines_acked"]) or job["lines_acked"] < 0:
            return "job fields invalid"
        if not is_int(job["lines_total"]) or job["lines_total"] < 1:
            return "job.lines_total must be >= 1"
    return None


def validate_event(doc: Any) -> str | None:
    if not isinstance(doc, dict):
        return "body must be a JSON object"
    msg_type = doc.get("type")
    if msg_type not in ("fault", "event"):
        return "type must be 'fault' or 'event'"
    err = validate_envelope(doc, msg_type)
    if err:
        return err
    p = doc["payload"]
    if msg_type == "fault":
        allowed = {"fault_id", "source", "severity", "health_state", "code", "message", "active", "latched", "job_id", "flags"}
        if set(p.keys()) - allowed:
            return "fault payload has unexpected keys"
        for req in ("fault_id", "source", "severity", "code", "active"):
            if req not in p:
                return f"fault payload missing {req}"
        if not is_uuid(p["fault_id"]):
            return "fault_id must be UUID"
        if p["source"] not in VALID_FAULT_SOURCES:
            return "invalid fault source"
        if p["severity"] not in VALID_SEVERITIES:
            return "invalid fault severity"
        if not isinstance(p["code"], str) or not (1 <= len(p["code"]) <= 48):
            return "invalid fault code"
        if not isinstance(p["active"], bool):
            return "active must be boolean"
    return None


def validate_ack(doc: Any) -> str | None:
    err = validate_envelope(doc, "ack")
    if err:
        return err
    if "mac" not in doc:
        return "ack envelope requires mac"
    p = doc["payload"]
    allowed = {"command_id", "kind", "reason", "status", "flags", "result"}
    if set(p.keys()) - allowed:
        return "ack payload has unexpected keys"
    for req in ("command_id", "kind", "status"):
        if req not in p:
            return f"ack payload missing {req}"
    if not is_uuid(p["command_id"]):
        return "command_id must be UUID"
    if p["kind"] not in VALID_ACK_KINDS:
        return "invalid ack kind"
    if p["status"] not in VALID_STATUSES:
        return "invalid printer status"
    if p["kind"] in ("REJECTED", "FAILED"):
        if p.get("reason") not in VALID_REJECT_REASONS:
            return "REJECTED/FAILED ack requires valid reason"
    if "result" in p:
        res = p["result"]
        if not isinstance(res, dict):
            return "result must be an object"
        if set(res.keys()) - {"hotend", "bed", "fan", "shape", "confidence", "sampled_at"}:
            return "result has unexpected keys"
        for k in ("hotend", "bed", "fan"):
            if k in res and res[k] not in VALID_LEVELS:
                return f"result.{k} invalid"
        if "shape" in res and res["shape"] not in VALID_SHAPES:
            return "result.shape invalid"
    return None


def _clean_gcode_stats(raw_text: str) -> tuple[str, int, str]:
    cleaned_lines: list[str] = []
    for raw in raw_text.splitlines():
        line = raw.split(";", 1)[0].strip()
        if line:
            cleaned_lines.append(line)
    normalized = "\n".join(cleaned_lines) + ("\n" if cleaned_lines else "")
    sha = hashlib.sha256(normalized.encode("utf-8")).hexdigest()
    return normalized, len(cleaned_lines), sha


OPERATOR_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tokos Edge Print Console</title>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; background:#0f172a; color:#f8fafc; margin:0; padding:16px; }
  .wrap { max-width:540px; margin:0 auto; }
  h1 { font-size:1.35rem; margin:0 0 12px; display:flex; justify-content:space-between; align-items:center; }
  .badge { padding:4px 10px; border-radius:999px; font-size:0.85rem; background:#1e293b; border:1px solid #334155; }
  .card { background:#1e293b; border:1px solid #334155; border-radius:12px; padding:14px; margin-bottom:14px; }
  .grid { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; text-align:center; }
  .metric { background:#0f172a; border-radius:8px; padding:10px 6px; }
  .metric .lbl { font-size:0.75rem; color:#94a3b8; }
  .metric .val { font-size:1.1rem; font-weight:700; margin-top:4px; }
  .btns { display:grid; grid-template-columns:repeat(2,1fr); gap:8px; margin-top:10px; }
  button, select, input[type=file] { width:100%; box-sizing:border-box; padding:11px; border-radius:8px; border:1px solid #475569; background:#0f172a; color:#f8fafc; font-size:0.95rem; }
  button { cursor:pointer; font-weight:600; background:#2563eb; border-color:#2563eb; }
  button.sec { background:#334155; border-color:#475569; }
  button.warn { background:#d97706; border-color:#d97706; }
  button.danger { background:#dc2626; border-color:#dc2626; grid-column:span 2; }
  .bar { height:10px; background:#0f172a; border-radius:999px; overflow:hidden; margin-top:8px; }
  .bar > div { height:100%; background:#22c55e; width:0%; transition:width 0.3s; }
  .muted { color:#94a3b8; font-size:0.82rem; }
</style>
</head>
<body>
<div class="wrap">
  <h1>Tokos Printer <span class="badge" id="st">IDLE</span></h1>
  <div class="card">
    <div class="grid">
      <div class="metric"><div class="lbl">Hotend</div><div class="val" id="hot">--</div></div>
      <div class="metric"><div class="lbl">Bed</div><div class="val" id="bed">--</div></div>
      <div class="metric"><div class="lbl">Fan</div><div class="val" id="fan">--</div></div>
    </div>
    <div class="bar"><div id="progBar"></div></div>
    <div class="muted" id="progTxt" style="margin-top:6px;">Job progress: idle</div>
  </div>
  <div class="card">
    <div class="muted" style="margin-bottom:6px;">1. Select or Upload G-code</div>
    <select id="fileSel" style="margin-bottom:8px;"></select>
    <div style="display:grid;grid-template-columns:2fr 1fr;gap:8px;margin-bottom:10px;">
      <input type="file" id="fileUp" accept=".gcode,.gco,.g,text/plain">
      <button class="sec" onclick="uploadGcode()">Upload</button>
    </div>
    <div class="btns">
      <button onclick="startPrint()">Start Print</button>
      <button class="sec" onclick="sendCmd('FULLCHECK')">Full Check</button>
      <button class="warn" onclick="sendCmd('PAUSE')">Pause</button>
      <button class="sec" onclick="sendCmd('RESUME')">Resume</button>
      <button class="sec" onclick="sendCmd('ACK_TERMINAL')">Reset Terminal</button>
      <button class="sec" onclick="sendCmd('SHAPE_CHECK')">Shape Check</button>
      <button class="danger" onclick="sendCmd('STOP')">EMERGENCY STOP</button>
    </div>
    <div class="muted" id="msg" style="margin-top:10px;">Ready</div>
  </div>
</div>
<script>
const DEV = 'tokos-printer-01';
function statusFromFlags(f) {
  if ((f & 1) === 0) return 'OFF';
  if (f & (64 | 2048)) return 'FAULT';
  if (f & 256) return 'FAILED';
  if (f & 128) return 'COMPLETED';
  if (f & 512) return 'CANCELED';
  if (f & 32) return 'PAUSED';
  if (f & 16) return 'PRINTING';
  if (f & 8) return 'INIT';
  if (f & 2) return 'H_CHECK';
  if (f & 4) return 'IDLE';
  return 'UNKNOWN';
}
async function refreshFiles() {
  const r = await fetch('/_operator/files');
  const d = await r.json();
  const sel = document.getElementById('fileSel');
  const prev = sel.value;
  sel.innerHTML = '';
  for (const f of d.files) {
    const opt = document.createElement('option');
    opt.value = f.file_id;
    opt.textContent = `${f.name} (${f.lines_total} lines)`;
    sel.appendChild(opt);
  }
  if (prev) sel.value = prev;
}
async function uploadGcode() {
  const inp = document.getElementById('fileUp');
  if (!inp.files.length) return;
  const file = inp.files[0];
  const txt = await file.text();
  const r = await fetch('/_operator/upload?name=' + encodeURIComponent(file.name), {
    method: 'POST', headers: {'Content-Type': 'text/plain'}, body: txt
  });
  const d = await r.json();
  document.getElementById('msg').textContent = r.ok ? `Uploaded ${d.file.name} (${d.file.lines_total} lines)` : d.message;
  await refreshFiles();
  if (r.ok) document.getElementById('fileSel').value = d.file.file_id;
}
async function startPrint() {
  const fileId = document.getElementById('fileSel').value;
  if (!fileId) return;
  const r = await fetch('/_operator/start_print', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({device_id: DEV, file_id: fileId})
  });
  const d = await r.json();
  document.getElementById('msg').textContent = r.ok ? `Queued PRINT_START (${d.lines_total} lines)` : d.message;
}
async function sendCmd(command) {
  const r = await fetch('/_operator/commands', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({device_id: DEV, command})
  });
  const d = await r.json();
  document.getElementById('msg').textContent = r.ok ? `Queued ${command} (seq=${d.queued.seq})` : d.message;
}
async function pollState() {
  try {
    const r = await fetch('/_operator/state');
    const d = await r.json();
    const dev = d.devices[DEV];
    if (!dev || !dev.latest_telemetry) return;
    const p = dev.latest_telemetry.payload;
    document.getElementById('st').textContent = statusFromFlags(p.flags);
    document.getElementById('hot').textContent = `${p.hotend.temp_c === null ? '--' : p.hotend.temp_c.toFixed(1)} / ${p.hotend.target_c.toFixed(0)}°C`;
    document.getElementById('bed').textContent = `${p.bed.temp_c === null ? '--' : p.bed.temp_c.toFixed(1)} / ${p.bed.target_c.toFixed(0)}°C`;
    document.getElementById('fan').textContent = `${p.fan.rpm === null ? '--' : Math.round(p.fan.rpm) + ' rpm'}`;
    const prog = dev.progress;
    if (prog && prog.lines_total > 0) {
      const pct = Math.min(100, Math.round((prog.lines_acked * 100) / prog.lines_total));
      document.getElementById('progTxt').textContent = `Job: ${prog.lines_acked} / ${prog.lines_total} lines (${pct}%)`;
      document.getElementById('progBar').style.width = pct + '%';
    }
  } catch (e) {}
}
refreshFiles();
setInterval(pollState, 1500);
pollState();
</script>
</body>
</html>
"""


class MockCloudState:
    """Thread-safe in-memory store for devices, G-code files, deduplication, and command queues."""

    def __init__(self, device_key: str, verify_mac: bool = False) -> None:
        self.device_key = device_key
        self.verify_mac = verify_mac
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.seen: dict[str, dict[str, dict[int, dict[str, Any]]]] = {}
        self.commands: dict[str, list[dict[str, Any]]] = {}
        self.next_cmd_seq: dict[str, int] = {}
        self.devices: dict[str, dict[str, Any]] = {}
        self.gcode_files: dict[str, dict[str, Any]] = {}

        if os.path.exists(DEFAULT_GCODE_PATH):
            with open(DEFAULT_GCODE_PATH, encoding="utf-8") as fh:
                self.store_gcode("warmup_and_square.gcode", fh.read(), file_id="demo-square")

    def store_gcode(self, name: str, raw_text: str, file_id: str | None = None) -> dict[str, Any]:
        normalized, lines_total, sha = _clean_gcode_stats(raw_text)
        if lines_total < 1:
            raise ValueError("G-code file has no executable lines")
        fid = file_id or uuid.uuid4().hex[:12]
        entry = {
            "file_id": fid,
            "name": os.path.basename(name) or f"{fid}.gcode",
            "content": normalized,
            "size_bytes": len(normalized.encode("utf-8")),
            "lines_total": lines_total,
            "sha256": sha,
        }
        with self.lock:
            self.gcode_files[fid] = entry
        return {k: v for k, v in entry.items() if k != "content"}

    def _device(self, device_id: str) -> dict[str, Any]:
        if device_id not in self.devices:
            self.devices[device_id] = {
                "device_id": device_id,
                "last_seen_ms": None,
                "telemetry_count": 0,
                "latest_telemetry": None,
                "progress": None,
                "faults": [],
                "acks": [],
            }
        return self.devices[device_id]

    def check_dedup(self, device_id: str, direction: str, seq: int) -> dict[str, Any] | None:
        return self.seen.get(device_id, {}).get(direction, {}).get(seq)

    def record_dedup(self, device_id: str, direction: str, seq: int, resp: dict[str, Any]) -> None:
        self.seen.setdefault(device_id, {}).setdefault(direction, {})[seq] = resp

    def ingest_telemetry(self, doc: dict[str, Any], client_ip: str | None = None) -> dict[str, Any]:
        device_id = doc["device_id"]
        seq = doc["seq"]
        with self.lock:
            cached = self.check_dedup(device_id, "telemetry", seq)
            if cached is not None:
                return cached
            ts = now_ms()
            dev = self._device(device_id)
            dev["last_seen_ms"] = ts
            dev["telemetry_count"] += 1
            dev["latest_telemetry"] = doc
            if client_ip:
                dev["device_ip"] = client_ip
            resp = {"ack_seq": seq, "server_time": ts}
            self.record_dedup(device_id, "telemetry", seq, resp)
            return resp

    def ingest_progress(self, doc: dict[str, Any]) -> dict[str, Any]:
        device_id = doc["device_id"]
        seq = doc["seq"]
        with self.lock:
            cached = self.check_dedup(device_id, "progress", seq)
            if cached is not None:
                return cached
            dev = self._device(device_id)
            dev["last_seen_ms"] = now_ms()
            dev["progress"] = doc["payload"]
            resp = {"ack_seq": seq}
            self.record_dedup(device_id, "progress", seq, resp)
            return resp

    def ingest_event(self, doc: dict[str, Any]) -> dict[str, Any]:
        device_id = doc["device_id"]
        seq = doc["seq"]
        with self.lock:
            cached = self.check_dedup(device_id, "events", seq)
            if cached is not None:
                return cached
            dev = self._device(device_id)
            dev["last_seen_ms"] = now_ms()
            if doc["type"] == "fault":
                dev["faults"].append(doc["payload"])
            resp = {"ack_seq": seq}
            self.record_dedup(device_id, "events", seq, resp)
            return resp

    def ingest_ack(self, doc: dict[str, Any]) -> dict[str, Any]:
        device_id = doc["device_id"]
        seq = doc["seq"]
        with self.lock:
            cached = self.check_dedup(device_id, "acks", seq)
            if cached is not None:
                return cached
            dev = self._device(device_id)
            dev["last_seen_ms"] = now_ms()
            dev["acks"].append(doc["payload"])
            resp = {"ack_seq": seq}
            self.record_dedup(device_id, "acks", seq, resp)
            return resp

    def check_printer_accepts_requests(self, device_id: str, allow_recovery: bool = False) -> str | None:
        with self.lock:
            dev = self.devices.get(device_id)
            if not dev or not dev.get("latest_telemetry"):
                return "Printer has not completed startup registration yet"
            flags = int(dev["latest_telemetry"]["payload"].get("flags", 0))
            if (flags & (64 | 2048)) and not allow_recovery:
                return "Printer is UNHEALTHY / FAULT (UNO H_CHECK failed)"
            if (flags & 2) and not allow_recovery:
                return "Printer is still running startup H_CHECK"
            return None

    def push_command_to_device(self, device_id: str, env: dict[str, Any]) -> None:
        with self.lock:
            dev = self.devices.get(device_id)
            dev_ip = dev.get("device_ip") if dev else None
        if not dev_ip:
            return
        def _send():
            import urllib.request
            url = f"http://{dev_ip}:8081/command"
            req = urllib.request.Request(
                url,
                data=json.dumps(env).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            try:
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    print(f"[cloud->esp32] Pushed {env['payload']['command']} seq={env['seq']} to {url} ({r.status})")
            except Exception as exc:
                print(f"[cloud->esp32] Push to {url} failed: {exc}")
        threading.Thread(target=_send, daemon=True).start()

    def enqueue_command(
        self,
        device_id: str,
        command: str,
        job_id: str | None = None,
        params: dict[str, Any] | None = None,
        ttl_ms: int = 30000,
    ) -> dict[str, Any]:
        if command not in VALID_COMMANDS:
            raise ValueError(f"Unsupported command {command!r}")
        with self.cond:
            seq = self.next_cmd_seq.get(device_id, 0) + 1
            self.next_cmd_seq[device_id] = seq
            payload: dict[str, Any] = {
                "command_id": str(uuid.uuid4()),
                "command": command,
            }
            if job_id is not None:
                payload["job_id"] = job_id
            if params is not None:
                payload["params"] = params
            env: dict[str, Any] = {
                "schema_version": 1,
                "device_id": device_id,
                "msg_id": str(uuid.uuid4()),
                "seq": seq,
                "ts": now_ms(),
                "time_synced": True,
                "type": "command",
                "ttl_ms": ttl_ms,
                "payload": payload,
            }
            env["mac"] = canonical_mac(self.device_key, env)
            self.commands.setdefault(device_id, []).append(env)
            self.cond.notify_all()
        self.push_command_to_device(device_id, env)
        return env

    def poll_commands(self, device_id: str, after_seq: int, wait_s: float) -> list[dict[str, Any]]:
        wait_s = max(0.0, min(float(MAX_WAIT_SECONDS), wait_s))
        deadline = time.monotonic() + wait_s
        with self.cond:
            self._device(device_id)["last_seen_ms"] = now_ms()
            while True:
                pending = [c for c in self.commands.get(device_id, []) if c["seq"] > after_seq]
                if pending:
                    return pending[:2]
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return []
                self.cond.wait(timeout=remaining)


class MockCloudHandler(BaseHTTPRequestHandler):
    server_version = "TokosMockCloud/0.2"

    @property
    def state(self) -> MockCloudState:
        return self.server.state  # type: ignore[attr-defined]

    @property
    def quiet(self) -> bool:
        return self.server.quiet  # type: ignore[attr-defined]

    def log_message(self, fmt: str, *args: Any) -> None:
        if False:
            sys.stdout.write(f"[http] {self.address_string()} - {fmt % args}\n")
            sys.stdout.flush()

    def _send_bytes(self, code: int, content_type: str, raw: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("X-Server-Time", str(now_ms()))
        self.end_headers()
        self.wfile.write(raw)

    def _send_json(self, code: int, body: dict[str, Any]) -> None:
        self._send_bytes(code, "application/json", json.dumps(body).encode("utf-8"))

    def _read_json_body(self) -> tuple[dict[str, Any] | None, int | None, str | None]:
        length_hdr = self.headers.get("Content-Length")
        if length_hdr is None:
            return None, 400, "Missing Content-Length header"
        try:
            length = int(length_hdr)
        except ValueError:
            return None, 400, "Invalid Content-Length header"
        if length < 0 or length > MAX_BODY_BYTES:
            return None, 413, f"Payload exceeds {MAX_BODY_BYTES} byte limit"
        raw = self.rfile.read(length)
        try:
            doc = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            return None, 400, f"Invalid JSON: {exc}"
        if not isinstance(doc, dict):
            return None, 400, "JSON root must be an object"
        return doc, None, None

    def _check_device_auth(self) -> tuple[str | None, bool]:
        device_id = self.headers.get("X-Device-Id", "").strip()
        auth = self.headers.get("Authorization", "").strip()
        if not device_id or not (1 <= len(device_id) <= 64):
            self._send_json(401, {"code": "NOT_AUTHENTICATED", "message": "Missing or invalid X-Device-Id"})
            return None, False
        expected = f"Bearer {self.state.device_key}"
        if not hmac.compare_digest(auth, expected):
            self._send_json(401, {"code": "NOT_AUTHENTICATED", "message": "Invalid device bearer token"})
            return None, False
        return device_id, True

    def do_GET(self) -> None:
        parsed = urllib.parse.urlsplit(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/":
            self._send_bytes(200, "text/html; charset=utf-8", OPERATOR_HTML.encode("utf-8"))
            return

        if path == "/healthz":
            self._send_json(200, {"ok": True, "server_time": now_ms()})
            return

        if path == "/_operator/state":
            with self.state.lock:
                self._send_json(200, {"devices": self.state.devices, "commands": self.state.commands})
            return

        if path == "/_operator/files":
            with self.state.lock:
                files = [{k: v for k, v in f.items() if k != "content"} for f in self.state.gcode_files.values()]
            self._send_json(200, {"files": files})
            return

        if path.startswith("/files/"):
            fid = path[len("/files/"):].removesuffix(".gcode")
            with self.state.lock:
                entry = self.state.gcode_files.get(fid)
            if not entry:
                self._send_json(404, {"code": "NOT_FOUND", "message": f"Unknown gcode file {fid}"})
                return
            self._send_bytes(200, "text/plain; charset=utf-8", entry["content"].encode("utf-8"))
            return

        if path == "/device/v1/commands":
            device_id, ok = self._check_device_auth()
            if not ok or device_id is None:
                return
            try:
                after_seq = int(qs.get("after", ["0"])[0])
                wait_s = float(qs.get("wait", ["0"])[0])
            except ValueError:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": "after and wait must be numeric"})
                return
            if after_seq < 0 or wait_s < 0:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": "after and wait must be >= 0"})
                return
            cmds = self.state.poll_commands(device_id, after_seq, wait_s)
            if cmds:
                names = [c['payload']['command'] for c in cmds]
                print(f"[cloud->esp32] Delivered {names} to {device_id}")
            self._send_json(200, {"commands": cmds})
            return

        self._send_json(404, {"code": "NOT_FOUND", "message": f"Unknown route {path}"})

    def do_POST(self) -> None:
        parsed = urllib.parse.urlsplit(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/_operator/upload":
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": "Invalid Content-Length"})
                return
            if length <= 0 or length > MAX_GCODE_UPLOAD_BYTES:
                self._send_json(413, {"code": "FILE_TOO_LARGE", "message": "G-code file must be 1B..512KB"})
                return
            raw_text = self.rfile.read(length).decode("utf-8", errors="replace")
            fname = qs.get("name", ["uploaded.gcode"])[0]
            try:
                meta = self.state.store_gcode(fname, raw_text)
            except ValueError as exc:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": str(exc)})
                return
            self._send_json(201, {"file": meta})
            return

        if path == "/_operator/start_print":
            doc, err_code, err_msg = self._read_json_body()
            if err_code or doc is None:
                self._send_json(err_code or 400, {"code": "MALFORMED_REQUEST", "message": err_msg or "Bad request"})
                return
            device_id = str(doc.get("device_id", "tokos-printer-01"))
            file_id = str(doc.get("file_id", "demo-square"))
            block_reason = self.state.check_printer_accepts_requests(device_id, allow_recovery=False)
            if block_reason:
                print(f"[server] Rejected PRINT_START: {block_reason}")
                self._send_json(409, {"code": "STATE_CONFLICT", "message": block_reason})
                return
            with self.state.lock:
                entry = self.state.gcode_files.get(file_id)
            if not entry:
                self._send_json(404, {"code": "NOT_FOUND", "message": f"Unknown file_id {file_id}"})
                return
            host_hdr = self.headers.get("Host", "")
            if not host_hdr or host_hdr.startswith("127.0.0.1") or host_hdr.startswith("localhost"):
                import socket
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                try:
                    s.connect(("8.8.8.8", 80))
                    lan_ip = s.getsockname()[0]
                except Exception:
                    lan_ip = "127.0.0.1"
                finally:
                    s.close()
                host_hdr = f"{lan_ip}:{self.server.server_address[1]}"
            file_url = f"http://{host_hdr}/files/{file_id}.gcode"
            job_id = str(uuid.uuid4())
            env = self.state.enqueue_command(
                device_id=device_id,
                command="PRINT_START",
                job_id=job_id,
                params={
                    "file_url": file_url,
                    "size_bytes": entry["size_bytes"],
                    "sha256": entry["sha256"],
                    "chunk_bytes": 512,
                    "lines_total": entry["lines_total"],
                },
            )
            print(f"[phone->cloud] Queued PRINT_START ({entry['lines_total']} lines) -> {file_url}")
            self._send_json(201, {"queued": env, "file_url": file_url, "lines_total": entry["lines_total"]})
            return

        if path == "/_operator/commands":
            doc, err_code, err_msg = self._read_json_body()
            if err_code or doc is None:
                self._send_json(err_code or 400, {"code": "MALFORMED_REQUEST", "message": err_msg or "Bad request"})
                return
            device_id = doc.get("device_id", "tokos-printer-01")
            command = doc.get("command")
            if not isinstance(device_id, str) or not isinstance(command, str):
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": "device_id and command required"})
                return
            block_reason = self.state.check_printer_accepts_requests(
                device_id, allow_recovery=(command in ("ACK_TERMINAL", "STOP", "FULLCHECK"))
            )
            if block_reason:
                print(f"[server] Rejected {command}: {block_reason}")
                self._send_json(409, {"code": "STATE_CONFLICT", "message": block_reason})
                return
            try:
                env = self.state.enqueue_command(
                    device_id=device_id,
                    command=command,
                    job_id=doc.get("job_id"),
                    params=doc.get("params"),
                    ttl_ms=int(doc.get("ttl_ms", 30000)),
                )
            except ValueError as exc:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": str(exc)})
                return
            print(f"[phone->cloud] Queued {command} seq={env['seq']}")
            self._send_json(201, {"queued": env})
            return

        device_id, ok = self._check_device_auth()
        if not ok or device_id is None:
            return

        doc, err_code, err_msg = self._read_json_body()
        if err_code or doc is None:
            code_name = "FILE_TOO_LARGE" if err_code == 413 else "MALFORMED_REQUEST"
            self._send_json(err_code or 400, {"code": code_name, "message": err_msg or "Bad request"})
            return

        if doc.get("device_id") != device_id:
            self._send_json(400, {"code": "MALFORMED_REQUEST", "message": "Header X-Device-Id does not match body device_id"})
            return

        if self.state.verify_mac and "mac" in doc:
            expected_mac = canonical_mac(self.state.device_key, doc)
            if not hmac.compare_digest(doc["mac"], expected_mac):
                self._send_json(401, {"code": "NOT_AUTHENTICATED", "message": "Invalid envelope HMAC"})
                return

        if path == "/device/v1/telemetry":
            verr = validate_telemetry(doc)
            if verr:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": verr})
                return
            resp = self.state.ingest_telemetry(doc, client_ip=self.client_address[0])
            if True:
                p = doc["payload"]
                print(
                    f"[esp32->cloud] {device_id} seq={doc['seq']} flags=0x{p['flags']:04x} "
                    f"hotend={'--' if p['hotend']['temp_c'] is None else str(p['hotend']['temp_c']) + 'C'}({p['hotend']['level']}) "
                    f"bed={'--' if p['bed']['temp_c'] is None else str(p['bed']['temp_c']) + 'C'}({p['bed']['level']}) "
                    f"fan={'--' if p['fan']['rpm'] is None else str(p['fan']['rpm']) + 'rpm'}({p['fan']['level']})"
                )
            self._send_json(200, resp)
            return

        if path == "/device/v1/progress":
            verr = validate_envelope(doc, "progress")
            if verr:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": verr})
                return
            resp = self.state.ingest_progress(doc)
            if not self.quiet:
                p = doc["payload"]
                print(f"[progress] {device_id} seq={doc['seq']} lines={p.get('lines_acked')}/{p.get('lines_total')}")
            self._send_json(200, resp)
            return

        if path == "/device/v1/events":
            verr = validate_event(doc)
            if verr:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": verr})
                return
            resp = self.state.ingest_event(doc)
            if not self.quiet:
                p = doc["payload"]
                print(f"[event] {device_id} seq={doc['seq']} type={doc['type']} payload={json.dumps(p)}")
            self._send_json(200, resp)
            return

        if path == "/device/v1/acks":
            verr = validate_ack(doc)
            if verr:
                self._send_json(400, {"code": "MALFORMED_REQUEST", "message": verr})
                return
            resp = self.state.ingest_ack(doc)
            if not self.quiet:
                p = doc["payload"]
                print(f"[ack] {device_id} seq={doc['seq']} cmd={p['command_id']} kind={p['kind']} status={p['status']}")
            self._send_json(200, resp)
            return

        self._send_json(404, {"code": "NOT_FOUND", "message": f"Unknown route {path}"})


def operator_cli(state: MockCloudState, default_device: str, port: int, shutdown_fn) -> None:
    print("Operator commands (type 'help' for list):")
    while True:
        try:
            raw = input("tokos-cloud> ").strip()
        except (EOFError, KeyboardInterrupt):
            shutdown_fn()
            return
        if not raw:
            continue
        parts = raw.split()
        cmd = parts[0].lower()
        if cmd in ("quit", "exit", "q"):
            shutdown_fn()
            return
        if cmd == "help":
            print(
                "  demo                      queue PRINT_START for warmup_and_square.gcode\n"
                "  fullcheck                 queue FULLCHECK\n"
                "  shape                     queue SHAPE_CHECK\n"
                "  pause                     queue PAUSE\n"
                "  resume                    queue RESUME\n"
                "  stop                      queue STOP\n"
                "  ack_terminal              queue ACK_TERMINAL\n"
                "  status                    show connected devices & latest telemetry\n"
                "  quit                      stop server"
            )
            continue
        if cmd == "status":
            with state.lock:
                print(json.dumps(state.devices, indent=2))
            continue
        if cmd == "demo":
            with state.lock:
                entry = state.gcode_files.get("demo-square")
            if entry:
                env = state.enqueue_command(
                    default_device,
                    "PRINT_START",
                    job_id=str(uuid.uuid4()),
                    params={
                        "file_url": f"http://127.0.0.1:{port}/files/demo-square.gcode",
                        "size_bytes": entry["size_bytes"],
                        "sha256": entry["sha256"],
                        "chunk_bytes": 512,
                        "lines_total": entry["lines_total"],
                    },
                )
                print(f"Queued demo PRINT_START seq={env['seq']} ({entry['lines_total']} lines)")
            continue

        mapping = {
            "fullcheck": "FULLCHECK",
            "shape": "SHAPE_CHECK",
            "pause": "PAUSE",
            "resume": "RESUME",
            "stop": "STOP",
            "ack_terminal": "ACK_TERMINAL",
        }
        if cmd in mapping:
            env = state.enqueue_command(default_device, mapping[cmd])
            print(f"Queued seq={env['seq']} {mapping[cmd]} id={env['payload']['command_id']}")
        else:
            print("Unknown command. Type 'help'.")


def main() -> None:
    parser = argparse.ArgumentParser(description="Tokos temporary contract-compliant HTTP server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="Port (default 8080)")
    parser.add_argument("--device-key", default=os.environ.get("TOKOS_DEVICE_KEY", "tokos-dev-key"), help="Bearer token")
    parser.add_argument("--device-id", default="tokos-printer-01", help="Default device ID for CLI commands")
    parser.add_argument("--verify-mac", action="store_true", help="Verify HMAC-SHA256 on inbound signed envelopes")
    parser.add_argument("--no-cli", action="store_true", help="Disable interactive stdin prompt")
    args = parser.parse_args()

    state = MockCloudState(device_key=args.device_key, verify_mac=args.verify_mac)
    httpd = ThreadingHTTPServer((args.host, args.port), MockCloudHandler)
    httpd.state = state  # type: ignore[attr-defined]
    httpd.quiet = False  # type: ignore[attr-defined]

    print(f"Tokos mock HTTP server + Phone Console listening on http://{args.host}:{args.port}")
    print(f"Device auth: X-Device-Id: {args.device_id} | Authorization: Bearer {args.device_key}")

    if not args.no_cli and sys.stdin.isatty():
        t = threading.Thread(target=operator_cli, args=(state, args.device_id, args.port, httpd.shutdown), daemon=True)
        t.start()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        print("Server stopped.")


if __name__ == "__main__":
    main()
