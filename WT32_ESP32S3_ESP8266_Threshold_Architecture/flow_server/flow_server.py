#!/usr/bin/env python3
"""
Flow Server - PC side HTTP receiver
-----------------------------------
- Binds HTTP 0.0.0.0:5000
      * Accepts POST /api/flow  with JSON body
          { slave_id, flow_rate, volume, utc, seq, timestamp }
        exactly as sent by flow_client.py's HttpForwarder
- Prints every received sample to console
- Auto-detects the server's own LAN IP and prints the exact URL
  clients should POST to (handy when the PC is on DHCP)
- HTTP dashboard on :8080 (auto-refresh 2 s) + /data JSON
- No UDP, no CSV, no persistence
"""

import json
import socket
import threading
from datetime import datetime, timezone, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ---------------------------------------------------------------------------
API_PORT       = 5000      # flow_client.py POSTs here
DASHBOARD_PORT = 8080      # browser opens this
IST            = timezone(timedelta(hours=5, minutes=30))

# ---------------------------------------------------------------------------
# Shared state (thread-safe)
# ---------------------------------------------------------------------------
lock  = threading.Lock()
slots = {}   # slave_id -> dict


def ist_str(utc_epoch):
    if utc_epoch < 1_600_000_000:
        return "--:--:--"
    return datetime.fromtimestamp(utc_epoch, IST).strftime("%H:%M:%S")


def update_slot(slave_id, flow, volume, utc, seq, timestamp, src_ip):
    with lock:
        slots[slave_id] = {
            "id":      slave_id,
            "flow":    flow,
            "volume":  volume,
            "utc":     utc,
            "seq":     seq,
            "timestamp": timestamp,
            "src":     src_ip,
        }


# ---------------------------------------------------------------------------
# LAN IP detection (UDP trick: no packets actually leave the machine)
# ---------------------------------------------------------------------------
def detect_lan_ip():
    """
    Return the machine's primary LAN IPv4 address.
    Uses a UDP socket connect() to a public address — this sets the
    OS routing decision without sending a single byte. Works fine
    with DHCP and behind NAT.
    """
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


# ---------------------------------------------------------------------------
# HTTP API handler  ->  POST /api/flow
# ---------------------------------------------------------------------------
class QuietDisconnectHandler(BaseHTTPRequestHandler):
    """Suppress normal client disconnects such as Windows error 10053."""

    def handle(self):
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError,
                ConnectionAbortedError, TimeoutError):
            pass


class ApiHandler(QuietDisconnectHandler):
    server_version = "FlowApi/1.0"
    protocol_version = "HTTP/1.0"

    # ---- helpers --------------------------------------------------------
    def _send_json(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            length = 0
        if length <= 0:
            return None
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return None

    # ---- routes ---------------------------------------------------------
    def do_POST(self):
        if self.path.rstrip("/") != "/api/flow":
            self._send_json(404, {"ok": False, "error": "not found"})
            return

        payload = self._read_json()
        if not isinstance(payload, dict):
            self._send_json(400, {"ok": False, "error": "invalid JSON"})
            return

        try:
            sid    = int(payload["slave_id"]) & 0xFF
            flow   = float(payload["flow_rate"])
            volume = float(payload["volume"])
            utc    = int(payload.get("utc", 0)) & 0xFFFFFFFF
            seq    = int(payload.get("seq", 0)) & 0xFFFFFFFF
            if "timestamp" not in payload:
                raise ValueError("missing client timestamp")
            timestamp = str(payload["timestamp"]).strip()
            if not timestamp:
                raise ValueError("empty client timestamp")
        except (KeyError, TypeError, ValueError) as e:
            self._send_json(400, {"ok": False, "error": f"bad fields: {e}"})
            return

        src_ip = self.client_address[0]
        update_slot(sid, flow, volume, utc, seq, timestamp, src_ip)

        tag = "  (WT32)" if sid == 4 else ""
        print(f"[EVENT timestamp={timestamp}] HTTP id={sid}  "
              f"flow={flow:6.2f}  vol={volume:7.2f}  "
              f"seq={seq:6d}  from {src_ip}{tag}", flush=True)

        self._send_json(200, {"ok": True, "seq": seq})

    def do_GET(self):
        if self.path.rstrip("/") == "/api/flow":
            with lock:
                rows = [
                    {
                        "slave_id":  s["id"],
                        "flow_rate": s["flow"],
                        "volume":    s["volume"],
                        "utc":       s["utc"],
                        "timestamp": s["timestamp"],
                        "seq":       s["seq"],
                        "source":    s["src"],
                    }
                    for s in sorted(slots.values(), key=lambda x: x["id"])
                ]
            self._send_json(200, {"ok": True, "items": rows})
        else:
            self._send_json(404, {"ok": False, "error": "not found"})

    def log_message(self, fmt, *args):
        pass


# ---------------------------------------------------------------------------
# HTTP dashboard  ->  :8080
# ---------------------------------------------------------------------------
PAGE_CSS = """
body{font-family:system-ui,Arial;margin:24px;background:#f4f6f8}
h1{margin-top:0}
table{border-collapse:collapse;width:100%;background:#fff;
      box-shadow:0 1px 3px rgba(0,0,0,.1)}
th,td{padding:8px 12px;border-bottom:1px solid #e6e6e6;text-align:left}
th{background:#2c3e50;color:#fff}
tr:hover{background:#f0f7ff}
.stale{color:#a00;font-weight:bold}
.ok{color:#080}
.wt32{background:#fff8e1}
code{background:#eef;padding:1px 5px;border-radius:3px}
"""


def render_html(lan_ip):
    with lock:
        rows = sorted(slots.values(), key=lambda s: s["id"])

    h  = "<!doctype html><html><head><meta charset='utf-8'>"
    h += "<meta http-equiv='refresh' content='2'>"
    h += "<title>Flow Server (HTTP)</title>"
    h += f"<style>{PAGE_CSS}</style></head><body>"
    h += "<h1>Flow Server (HTTP)</h1>"
    h += (f"<p>Client POST URL: "
          f"<code>http://{lan_ip}:{API_PORT}/api/flow</code></p>")
    h += ("<table><tr><th>Flowmeter</th><th>Flow (m³/h)</th>"
          "<th>Volume (m³)</th><th>Client timestamp</th><th>Seq</th>"
          "<th>Source</th></tr>")

    for s in rows:
        cls   = "wt32" if s["id"] == 4 else ""
        tag   = " (WT32)" if s["id"] == 4 else ""
        h += f"<tr class='{cls}'>"
        h += f"<td><b>{s['id']}</b>{tag}</td>"
        h += f"<td>{s['flow']:.2f}</td>"
        h += f"<td>{s['volume']:.2f}</td>"
        h += f"<td>{s['timestamp']}</td>"
        h += f"<td>{s['seq']}</td>"
        h += f"<td>{s['src']}</td>"
        h += "</tr>"

    h += "</table></body></html>"
    return h


def render_json():
    with lock:
        rows = [
            {
                "id":     s["id"],
                "flow":   s["flow"],
                "volume": s["volume"],
                "utc":    s["utc"],
                "timestamp": s["timestamp"],
                "seq":    s["seq"],
                "source": s["src"],
            }
            for s in sorted(slots.values(), key=lambda x: x["id"])
        ]
    return json.dumps(rows, indent=2).encode("utf-8")


class DashboardHandler(QuietDisconnectHandler):
    # injected by main() before the server starts
    lan_ip = "127.0.0.1"

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = render_html(self.lan_ip).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/data":
            body = render_json()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, fmt, *args):
        pass


# ---------------------------------------------------------------------------
class ReliableThreadingHTTPServer(ThreadingHTTPServer):
    """Keep the API responsive under concurrent WT32 replay and live client
    requests, and allow immediate restart after a process restart."""
    allow_reuse_address = True
    daemon_threads = True
    request_queue_size = 64


def main():
    lan_ip = detect_lan_ip()
    client_url = f"http://{lan_ip}:{API_PORT}/api/flow"
    dash_url   = f"http://{lan_ip}:{DASHBOARD_PORT}/"

    print("=" * 62)
    print("  Flow Server (HTTP only)")
    print("=" * 62)
    print(f"  Detected LAN IP : {lan_ip}")
    print(f"  API listening   : http://0.0.0.0:{API_PORT}/api/flow   (POST)")
    print(f"  Dashboard       : http://0.0.0.0:{DASHBOARD_PORT}/")
    print("-" * 62)
    print("  Put THIS in flow_client.py  →  HTTP URL field:")
    print(f"      {client_url}")
    print("  Open this in a browser on the LAN:")
    print(f"      {dash_url}")
    print("=" * 62)
    print("  (If the IP looks wrong, run `ipconfig` and use the")
    print("   IPv4 of the adapter connected to the flowmeter LAN.)")
    print("  Press Ctrl-C to quit.")
    print()

    # Inject IP into the dashboard handler class
    DashboardHandler.lan_ip = lan_ip

    # --- HTTP API on :5000 ---
    api = ReliableThreadingHTTPServer(("0.0.0.0", API_PORT), ApiHandler)
    threading.Thread(target=api.serve_forever, daemon=True).start()

    # --- Dashboard on :8080 ---
    httpd = ReliableThreadingHTTPServer(("0.0.0.0", DASHBOARD_PORT), DashboardHandler)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
        httpd.shutdown()
        api.shutdown()


# ---------------------------------------------------------------------------
if __name__ == "__main__":
    main()
