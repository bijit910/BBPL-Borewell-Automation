#!/usr/bin/env python3
"""
PC Flowmeter Simulator - WT32-ETH01 client + Web server forwarder
-----------------------------------------------------------------
Sends UDP packets to the WT32-ETH01 web server at a fixed interval,
AND posts the same data as JSON to a Flask/PHP based HTTP server.
GUI lets the operator pick the flowmeter number (slave_id).

Packet layout (17 bytes, little-endian, packed):
    uint8   slave_id
    float32 flow_rate   (m^3/h)
    float32 volume      (m^3)
    uint32  utc_epoch       (authoritative client event timestamp)
    uint32  seq
"""

import socket
import struct
import threading
import time
import queue
import tkinter as tk
from tkinter import ttk, messagebox
from datetime import datetime, timezone
import random
import json
import urllib.request
import urllib.error

# ---------------------------------------------------------------------------
DEFAULT_SERVER_IP   = "192.168.0.171" # <-- WT32-ETH01 IP
DEFAULT_SERVER_PORT = 4210
DEFAULT_INTERVAL_S  = 2.0

# HTTP forwarder defaults --------------------------------------------------
DEFAULT_HTTP_URL    = "http://192.168.0.242:5000/api/flow" # Flask or PHP endpoint
DEFAULT_HTTP_ENABLE = True
DEFAULT_HTTP_TIMEOUT= 3.0     # seconds

# Threshold-safe random generation ----------------------------------------
# A flowmeter remains on the same side of the 25 m3/h boundary for at least
# ten seconds. Five copies of this client can be run with IDs 1..5; the
# Waveshare board combines their states into the threshold output code.
FLOW_THRESHOLD = 25.0
MIN_THRESHOLD_HOLD_S = 10.0
THRESHOLD_CHANGE_PROBABILITY = 0.35

PACKET_FORMAT = "<BffII"
PACKET_SIZE   = struct.calcsize(PACKET_FORMAT)   # 17


class ThresholdSafeGenerator:
    """Generate random flow while enforcing a minimum threshold dwell time."""

    def __init__(self, seed):
        self.rng = random.Random(seed)
        self.is_high = False
        self.state_started = time.monotonic()

    def next_value(self):
        now = time.monotonic()
        held_for = now - self.state_started

        if (held_for >= MIN_THRESHOLD_HOLD_S and
                self.rng.random() < THRESHOLD_CHANGE_PROBABILITY):
            self.is_high = not self.is_high
            self.state_started = now

        if self.is_high:
            return self.rng.uniform(FLOW_THRESHOLD + 0.1, 50.0)
        return self.rng.uniform(0.0, FLOW_THRESHOLD - 0.1)


# ---------------------------------------------------------------------------
class FlowSender:
    def __init__(self, server_ip, server_port):
        self.addr = (server_ip, server_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

    def send(self, slave_id, flow, volume):
        utc = int(time.time())
        if utc < 1_600_000_000:
            utc = 0
        self._seq = getattr(self, "_seq", 0) + 1
        pkt = struct.pack(PACKET_FORMAT,
                          slave_id & 0xFF,
                          float(flow),
                          float(volume),
                          utc & 0xFFFFFFFF,
                          self._seq & 0xFFFFFFFF)
        self.sock.sendto(pkt, self.addr)
        return self._seq, utc

    def close(self):
        try: self.sock.close()
        except Exception: pass


# ---------------------------------------------------------------------------
class HttpForwarder:
    """Posts the same flow sample as JSON to a Flask/PHP endpoint."""

    def __init__(self, url, timeout=3.0):
        self.url = url
        self.timeout = timeout

    def send(self, slave_id, flow, volume, seq, utc):
        payload = {
            "slave_id": int(slave_id),
            "flow_rate": round(float(flow), 4),   # m^3/h
            "volume":    round(float(volume), 4), # m^3
            "utc":       int(utc),
            "seq":       int(seq),
            # The event timestamp is generated once by this client and is
            # identical to the timestamp carried in the UDP packet.
            "timestamp": int(utc),
        }
        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            self.url,
            data=data,
            headers={
                "Content-Type": "application/json",
                "Accept":       "application/json",
                "User-Agent":   "FlowSim/1.0",
            },
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            # read a bit so the connection is closed cleanly
            body = resp.read(256)
            return resp.status, body


# ---------------------------------------------------------------------------
class App:
    def __init__(self, root):
        self.root = root
        self.root.title("Flowmeter Simulator - WT32 Client + HTTP Forwarder")
        self.root.geometry("560x560")
        self.root.resizable(False, False)

        self.sender = None
        self.forwarder = None
        self.thread = None
        self.http_thread = None
        self.http_queue = None
        self.stop_evt = threading.Event()
        self.running = False

        self._build_ui()

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        pad = {"padx": 8, "pady": 4}

        # ------------- UDP (ESP32) configuration
        frm = ttk.LabelFrame(self.root, text="UDP target (WT32-ETH01)")
        frm.pack(fill="x", **pad)

        ttk.Label(frm, text="ESP32 IP:").grid(row=0, column=0, sticky="e", **pad)
        self.ent_ip = ttk.Entry(frm, width=18)
        self.ent_ip.insert(0, DEFAULT_SERVER_IP)
        self.ent_ip.grid(row=0, column=1, sticky="w", **pad)

        ttk.Label(frm, text="Port:").grid(row=0, column=2, sticky="e", **pad)
        self.ent_port = ttk.Entry(frm, width=8)
        self.ent_port.insert(0, str(DEFAULT_SERVER_PORT))
        self.ent_port.grid(row=0, column=3, sticky="w", **pad)

        ttk.Label(frm, text="Flowmeter No. (1-255):").grid(
            row=1, column=0, sticky="e", **pad)
        self.ent_id = ttk.Entry(frm, width=8)
        self.ent_id.insert(0, "1")
        self.ent_id.grid(row=1, column=1, sticky="w", **pad)

        ttk.Label(frm, text="Interval (s):").grid(row=1, column=2, sticky="e", **pad)
        self.ent_interval = ttk.Entry(frm, width=8)
        self.ent_interval.insert(0, str(DEFAULT_INTERVAL_S))
        self.ent_interval.grid(row=1, column=3, sticky="w", **pad)

        # ------------- HTTP (Flask/PHP) configuration
        hfrm = ttk.LabelFrame(self.root, text="HTTP target (Flask / PHP server)")
        hfrm.pack(fill="x", **pad)

        self.var_http_enable = tk.BooleanVar(value=DEFAULT_HTTP_ENABLE)
        self.chk_http = ttk.Checkbutton(hfrm, text="Forward to HTTP server",
                                        variable=self.var_http_enable)
        self.chk_http.grid(row=0, column=0, columnspan=3, sticky="w", **pad)

        ttk.Label(hfrm, text="URL:").grid(row=1, column=0, sticky="e", **pad)
        self.ent_http_url = ttk.Entry(hfrm, width=48)
        self.ent_http_url.insert(0, DEFAULT_HTTP_URL)
        self.ent_http_url.grid(row=1, column=1, columnspan=3, sticky="w", **pad)

        ttk.Label(hfrm, text="Timeout (s):").grid(row=2, column=0, sticky="e", **pad)
        self.ent_http_timeout = ttk.Entry(hfrm, width=8)
        self.ent_http_timeout.insert(0, str(DEFAULT_HTTP_TIMEOUT))
        self.ent_http_timeout.grid(row=2, column=1, sticky="w", **pad)

        # ------------- control buttons
        btn_frm = ttk.Frame(self.root)
        btn_frm.pack(fill="x", **pad)

        self.btn_start = ttk.Button(btn_frm, text="Start",
                                    command=self.on_start)
        self.btn_start.pack(side="left", padx=8, pady=6)

        self.btn_stop = ttk.Button(btn_frm, text="Stop",
                                   command=self.on_stop, state="disabled")
        self.btn_stop.pack(side="left", padx=8, pady=6)

        self.lbl_status = ttk.Label(btn_frm, text="Idle", foreground="gray")
        self.lbl_status.pack(side="right", padx=12)

        # ------------- log
        log_frm = ttk.LabelFrame(self.root, text="Log")
        log_frm.pack(fill="both", expand=True, **pad)

        self.txt = tk.Text(log_frm, height=16, width=68, state="disabled",
                           font=("Consolas", 9))
        self.txt.pack(side="left", fill="both", expand=True)
        sb = ttk.Scrollbar(log_frm, command=self.txt.yview)
        sb.pack(side="right", fill="y")
        self.txt.config(yscrollcommand=sb.set)

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _append_log(self, line):
        self.txt.config(state="normal")
        self.txt.insert("end", line + "\n")
        self.txt.see("end")
        self.txt.config(state="disabled")

    def log(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        line = f"[{ts}] {msg}"
        try:
            self.root.after(0, self._append_log, line)
        except tk.TclError:
            pass

    # --------------------------------------------------------------- actions
    def on_start(self):
        # ---- validate inputs
        try:
            sid = int(self.ent_id.get().strip())
            if not (1 <= sid <= 255):
                raise ValueError("Flowmeter number must be 1..255")
            port = int(self.ent_port.get().strip())
            interval = float(self.ent_interval.get().strip())
            if interval < 0.2:
                raise ValueError("Interval must be >= 0.2 s")
            ip = self.ent_ip.get().strip()
            if not ip:
                raise ValueError("ESP32 IP is empty")

            http_enable = bool(self.var_http_enable.get())
            http_url = self.ent_http_url.get().strip()
            http_timeout = float(self.ent_http_timeout.get().strip() or "3.0")
            if http_enable:
                if not http_url:
                    raise ValueError("HTTP URL is empty")
                if not (http_url.startswith("http://") or
                        http_url.startswith("https://")):
                    raise ValueError("HTTP URL must start with http:// or https://")
        except ValueError as e:
            messagebox.showerror("Invalid input", str(e))
            return

        # ---- build senders
        self.sender = FlowSender(ip, port)
        self.forwarder = HttpForwarder(http_url, http_timeout) if http_enable else None
        self.http_queue = queue.Queue(maxsize=256) if self.forwarder else None

        self.stop_evt.clear()
        self.running = True

        # ---- disable UI
        self.btn_start.config(state="disabled")
        self.btn_stop.config(state="normal")
        for w in (self.ent_id, self.ent_ip, self.ent_port, self.ent_interval,
                  self.ent_http_url, self.ent_http_timeout):
            w.config(state="disabled")
        self.chk_http.config(state="disabled")
        self.lbl_status.config(text="Running", foreground="green")

        self.log(f"UDP  → {ip}:{port} as flowmeter #{sid}, every {interval}s")
        if self.forwarder:
            self.log(f"HTTP → POST {http_url}  (timeout {http_timeout}s)")
        else:
            self.log("HTTP forwarding disabled")

        self.thread = threading.Thread(
            target=self._loop, args=(sid, interval), daemon=True)
        self.thread.start()

        if self.forwarder:
            self.http_thread = threading.Thread(
                target=self._http_loop,
                args=(self.http_queue, self.forwarder),
                daemon=True)
            self.http_thread.start()

    def on_stop(self):
        self._stop("Stopped by user")

    def _stop(self, reason):
        if not self.running:
            return
        self.running = False
        self.stop_evt.set()

        q = self.http_queue
        self.http_queue = None
        if q is not None:
            try:
                q.put_nowait(None)
            except queue.Full:
                pass

        if self.sender:
            self.sender.close()
            self.sender = None
        self.forwarder = None

        self.btn_start.config(state="normal")
        self.btn_stop.config(state="disabled")
        for w in (self.ent_id, self.ent_ip, self.ent_port, self.ent_interval,
                  self.ent_http_url, self.ent_http_timeout):
            w.config(state="normal")
        self.chk_http.config(state="normal")
        self.lbl_status.config(text="Idle", foreground="gray")
        self.log(reason)

    def _http_loop(self, work_queue, forwarder):
        """Post HTTP samples independently so a slow Flask server cannot
        stop or delay UDP transmission to the WT32."""
        while not self.stop_evt.is_set() or not work_queue.empty():
            try:
                item = work_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            if item is None:
                work_queue.task_done()
                break

            sid, flow, volume, seq, utc = item
            try:
                status, _ = forwarder.send(sid, flow, volume, seq, utc)
                self.log(f"HTTP seq={seq} → {status}")
            except urllib.error.HTTPError as e:
                self.log(f"HTTP error: {e.code} {e.reason}")
            except urllib.error.URLError as e:
                self.log(f"HTTP unreachable: {e.reason}")
            except Exception as e:
                self.log(f"HTTP TX error: {e}")
            finally:
                work_queue.task_done()

    # ------------------------------------------------------------------ loop
    def _loop(self, sid, interval):
        generator = ThresholdSafeGenerator(sid * 7919)
        previous_state = generator.is_high
        while not self.stop_evt.is_set():
            flow = generator.next_value()
            if generator.is_high != previous_state:
                state = "HIGH (>25)" if generator.is_high else "NORMAL (<=25)"
                self.log(f"FM{sid} threshold state changed to {state}")
                previous_state = generator.is_high
            # Use the generator's RNG for volume as well; the old standalone
            # rng variable was removed when threshold-safe generation was added.
            volume = generator.rng.uniform(0.0, 399.9)

            # ---- UDP to ESP32 ----
            seq = utc = None
            try:
                seq, utc = self.sender.send(sid, flow, volume)
                self.log(f"UDP  seq={seq} flow={flow:6.2f} m³/h  "
                         f"vol={volume:7.2f} m³  utc={utc}")
            except Exception as e:
                self.log(f"UDP TX error: {e}")

            # ---- Queue HTTP independently from UDP ----
            if self.forwarder and seq is not None and self.http_queue is not None:
                try:
                    self.http_queue.put_nowait((sid, flow, volume, seq, utc))
                except queue.Full:
                    self.log("HTTP queue full; UDP sample was still sent")

            # ---- sleep in small chunks so Stop is responsive ----
            t0 = time.monotonic()
            while time.monotonic() - t0 < interval:
                if self.stop_evt.is_set():
                    return
                time.sleep(0.05)

    def on_close(self):
        self._stop("Closing")
        self.root.destroy()


# ---------------------------------------------------------------------------
def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
