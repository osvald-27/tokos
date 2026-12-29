"""Temporary contract-compliant HTTP server for Tokos IoT development.

Implements contracts/protocols/cloud-edge/lan-http.md on port 8080 so esp32-main
can publish telemetry/events, long-poll for signed commands, and send acks before
apps/cloud-server is built.

Run from the repo root:
    python3 tools/protocol-testing/mock_cloud_server.py
    python3 tools/protocol-testing/mock_cloud_server.py --port 8080 --device-key dev-secret-key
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

MAX_BODY_BYTES = 4096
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

class MockCloudState:
    """Thread-safe in-memory store for devices, deduplication, and command queues."""

    def __init__(self, device_key: str, verify_mac: bool = False) -> None:
        self.device_key = device_key
        self.verify_mac = verify_mac
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        # device_id -> {direction -> {seq: response_dict}}
        self.seen: dict[str, dict[str, dict[int, dict[str, Any]]]] = {}
        # device_id -> list of command envelopes (ordered by cmd_seq = envelope["seq"])
        self.commands: dict[str, list[dict[str, Any]]] = {}
        self.next_cmd_seq: dict[str, int] = {}
        self.devices: dict[str, dict[str, Any]] = {}

    def _device(self, device_id: str) -> dict[str, Any]:
        if device_id not in self.devices:
            self.devices[device_id] = {
                "device_id": device_id,
                "last_seen_ms": None,
                "telemetry_count": 0,
                "latest_telemetry": None,
                "faults": [],
                "acks": [],
            }
        return self.devices[device_id]

    def check_dedup(self, device_id: str, direction: str, seq: int) -> dict[str, Any] | None:
        return self.seen.get(device_id, {}).get(direction, {}).get(seq)

    def record_dedup(self, device_id: str, direction: str, seq: int, resp: dict[str, Any]) -> None:
        self.seen.setdefault(device_id, {}).setdefault(direction, {})[seq] = resp

    def ingest_telemetry(self, doc: dict[str, Any]) -> dict[str, Any]:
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
            resp = {"ack_seq": seq, "server_time": ts}
            self.record_dedup(device_id, "telemetry", seq, resp)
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
            return env

    def poll_commands(self, device_id: str, after_seq: int, wait_s: float) -> list[dict[str, Any]]:
        wait_s = max(0.0, min(float(MAX_WAIT_SECONDS), wait_s))
        deadline = time.monotonic() + wait_s
        with self.cond:
            self._device(device_id)["last_seen_ms"] = now_ms()
            while True:
                pending = [c for c in self.commands.get(device_id, []) if c["seq"] > after_seq]
                if pending:
                    return pending
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return []
                self.cond.wait(timeout=remaining)

class MockCloudHandler(BaseHTTPRequestHandler):
    server_version = "TokosMockCloud/0.1"

    @property
    def state(self) -> MockCloudState:
        return self.server.state  # type: ignore[attr-defined]

    @property
    def quiet(self) -> bool:
        return self.server.quiet  # type: ignore[attr-defined]

    def log_message(self, fmt: str, *args: Any) -> None:
        if not self.quiet:
            sys.stdout.write(f"[http] {self.address_string()} - {fmt % args}\n")
            sys.stdout.flush()

    def _send_json(self, code: int, body: dict[str, Any]) -> None:
        raw = json.dumps(body).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("X-Server-Time", str(now_ms()))
        self.end_headers()
        self.wfile.write(raw)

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

        if path == "/healthz":
            self._send_json(200, {"ok": True, "server_time": now_ms()})
            return

        if path == "/_operator/state":
            with self.state.lock:
                self._send_json(200, {"devices": self.state.devices, "commands": self.state.commands})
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
            self._send_json(200, {"commands": cmds})
            return

        self._send_json(404, {"code": "NOT_FOUND", "message": f"Unknown route {path}"})

    def do_POST(self) -> None:
        parsed = urllib.parse.urlsplit(self.path)
        path = parsed.path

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
            resp = self.state.ingest_telemetry(doc)
            if not self.quiet:
                p = doc["payload"]
                print(
                    f"[telemetry] {device_id} seq={doc['seq']} flags=0x{p['flags']:04x} "
                    f"hotend={p['hotend']['temp_c']}C({p['hotend']['level']}) "
                    f"bed={p['bed']['temp_c']}C({p['bed']['level']}) "
                    f"fan={p['fan']['rpm']}rpm({p['fan']['level']}) cam={p.get('cam_state', 'n/a')}"
                )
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


def operator_cli(state: MockCloudState, default_device: str, shutdown_fn) -> None:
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
                "  fullcheck                 queue FULLCHECK\n"
                "  shape                     queue SHAPE_CHECK\n"
                "  pause                     queue PAUSE\n"
                "  resume                    queue RESUME\n"
                "  stop                      queue STOP\n"
                "  ack_terminal              queue ACK_TERMINAL\n"
                "  start <url> <lines>       queue PRINT_START (dummy sha256/size for local test)\n"
                "  status                    show connected devices & latest telemetry\n"
                "  quit                      stop server"
            )
            continue
        if cmd == "status":
            with state.lock:
                print(json.dumps(state.devices, indent=2))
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
        elif cmd == "start" and len(parts) >= 3:
            env = state.enqueue_command(
                default_device,
                "PRINT_START",
                job_id=str(uuid.uuid4()),
                params={
                    "file_url": parts[1],
                    "size_bytes": 1024,
                    "sha256": "0" * 64,
                    "chunk_bytes": 512,
                    "lines_total": int(parts[2]),
                },
            )
            print(f"Queued seq={env['seq']} PRINT_START id={env['payload']['command_id']}")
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

    print(f"Tokos mock HTTP server listening on http://{args.host}:{args.port}")
    print(f"Device auth: X-Device-Id: {args.device_id} | Authorization: Bearer {args.device_key}")

    if not args.no_cli and sys.stdin.isatty():
        t = threading.Thread(target=operator_cli, args=(state, args.device_id, httpd.shutdown), daemon=True)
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
