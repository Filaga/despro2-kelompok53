#!/usr/bin/env python3
"""
Base Station Posko Komando — Kelompok 53 (DTE FTUI)
Zero-dependency Python 3 server (Win32 Serial via ctypes + SQLite + SSE + Localhost Web UI).
"""

import ctypes
import ctypes.wintypes as wintypes
import csv
import io
import json
import os
import queue
import sqlite3
import sys
import threading
import time
import winreg
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DB_PATH = os.path.join(BASE_DIR, "posko_telemetry.db")
INDEX_HTML_PATH = os.path.join(BASE_DIR, "index.html")
DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8080

# ---------------------------------------------------------------------------
# Native Windows Serial Port Reader (Zero external dependencies!)
# ---------------------------------------------------------------------------
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
kernel32.CreateFileW.restype = wintypes.HANDLE
kernel32.CreateFileW.argtypes = [
    wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
    wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
]
kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
kernel32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
kernel32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
kernel32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
kernel32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
kernel32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
kernel32.ReadFile.argtypes = [
    wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
]


def list_com_ports():
    ports = []
    try:
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
        i = 0
        while True:
            try:
                name, val, _ = winreg.EnumValue(key, i)
                ports.append({"port": val, "device": name})
                i += 1
            except OSError:
                break
        winreg.CloseKey(key)
    except OSError:
        pass
    ports.sort(key=lambda x: (len(x["port"]), x["port"]))
    return ports


class Win32Serial:
    def __init__(self, port: str, baudrate: int = 115200):
        device_path = f"\\\\.\\{port}"
        self.handle = kernel32.CreateFileW(
            device_path,
            GENERIC_READ | GENERIC_WRITE,
            0,
            None,
            OPEN_EXISTING,
            0,
            None,
        )
        if self.handle == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError(f"Gagal membuka {port} (WinError {err}). Pastikan Serial Monitor Arduino IDE sudah ditutup!")

        try:
            kernel32.SetupComm(self.handle, 4096, 4096)
            dcb = DCB()
            dcb.DCBlength = ctypes.sizeof(DCB)
            if not kernel32.GetCommState(self.handle, ctypes.byref(dcb)):
                raise OSError("GetCommState gagal")

            dcb.BaudRate = baudrate
            dcb.ByteSize = 8
            dcb.Parity = 0      # NOPARITY
            dcb.StopBits = 0    # ONESTOPBIT
            # fBinary=1 (0x0001) + DTR_CONTROL_ENABLE (0x0010) + RTS_CONTROL_ENABLE (0x1000)
            # DTR=1 + RTS=1 aman untuk auto-reset ESP32 & wajib agar USB CDC ESP32-S3 kirim data!
            dcb.fFlags = 0x1011
            if not kernel32.SetCommState(self.handle, ctypes.byref(dcb)):
                raise OSError("SetCommState gagal")

            timeouts = COMMTIMEOUTS()
            timeouts.ReadIntervalTimeout = 50
            timeouts.ReadTotalTimeoutMultiplier = 0
            timeouts.ReadTotalTimeoutConstant = 200
            timeouts.WriteTotalTimeoutMultiplier = 0
            timeouts.WriteTotalTimeoutConstant = 200
            if not kernel32.SetCommTimeouts(self.handle, ctypes.byref(timeouts)):
                raise OSError("SetCommTimeouts gagal")

            kernel32.PurgeComm(self.handle, PURGE_RXCLEAR | PURGE_TXCLEAR)
        except Exception:
            self.close()
            raise

    def read(self, size: int = 256) -> bytes:
        buf = ctypes.create_string_buffer(size)
        bytes_read = wintypes.DWORD(0)
        ok = kernel32.ReadFile(self.handle, buf, size, ctypes.byref(bytes_read), None)
        if not ok:
            err = ctypes.get_last_error()
            raise OSError(f"ReadFile error (WinError {err})")
        return buf.raw[: bytes_read.value]

    def close(self):
        if getattr(self, "handle", None) and self.handle != INVALID_HANDLE_VALUE:
            kernel32.CloseHandle(self.handle)
            self.handle = INVALID_HANDLE_VALUE


# ---------------------------------------------------------------------------
# SQLite Database + Live Event Broker
# ---------------------------------------------------------------------------
db_lock = threading.Lock()


def init_db():
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS telemetry (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                timestamp TEXT NOT NULL,
                node TEXT NOT NULL,
                mac TEXT,
                seq INTEGER,
                lat REAL,
                lng REAL,
                sat INTEGER,
                danger INTEGER,
                label TEXT,
                conf REAL,
                rssi INTEGER,
                raw TEXT
            )
            """
        )
        conn.commit()
        conn.close()


def insert_telemetry(rec: dict) -> dict:
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        cur = conn.execute(
            """
            INSERT INTO telemetry (timestamp, node, mac, seq, lat, lng, sat, danger, label, conf, rssi, raw)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                rec["timestamp"], rec["node"], rec.get("mac", ""),
                rec.get("seq", 0), rec.get("lat", 0.0), rec.get("lng", 0.0),
                rec.get("sat", 0), rec.get("danger", 0), rec.get("label", "AMAN"),
                rec.get("conf", 0.0), rec.get("rssi", -50), rec.get("raw", ""),
            ),
        )
        rec["id"] = cur.lastrowid
        conn.commit()
        conn.close()
    return rec


def fetch_history(limit: int = 150) -> list:
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.row_factory = sqlite3.Row
        rows = conn.execute(
            "SELECT * FROM telemetry ORDER BY id DESC LIMIT ?", (limit,)
        ).fetchall()
        conn.close()
    return [dict(r) for r in rows]


def clear_history():
    with db_lock:
        conn = sqlite3.connect(DB_PATH)
        conn.execute("DELETE FROM telemetry")
        conn.commit()
        conn.close()


# ---------------------------------------------------------------------------
# Serial Bridge State & SSE Broadcaster
# ---------------------------------------------------------------------------
class PoskoState:
    def __init__(self):
        self.lock = threading.Lock()
        self.serial_obj = None
        self.serial_thread = None
        self.stop_event = threading.Event()
        self.connected = False
        self.port = None
        self.baud = 115200
        self.last_error = None
        self.base_mac = None
        self.latest = None
        self.total_packets = 0
        self.danger_packets = 0
        self.sim_seq = 0
        self.clients = []

    def subscribe(self):
        q = queue.Queue(maxsize=100)
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def broadcast(self, event_name: str, payload: dict):
        msg = f"event: {event_name}\ndata: {json.dumps(payload)}\n\n"
        with self.lock:
            dead = []
            for q in self.clients:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                self.clients.remove(q)

    def record_telemetry(self, data: dict):
        is_danger = 1 if int(data.get("danger", 0)) else 0
        # Hanya catat, simpan SQLite, dan tampilkan paket saat STATUS BAHAYA (Flood / Earthquake)
        if not is_danger:
            return None

        rec = {
            "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "node": str(data.get("node", "N53-01")),
            "mac": str(data.get("mac", "")),
            "seq": int(data.get("seq", 0)),
            "lat": float(data.get("lat", -6.21914)),
            "lng": float(data.get("lng", 106.95242)),
            "sat": int(data.get("sat", 8)),
            "danger": 1,
            "label": str(data.get("label", "Flood")),
            "conf": float(data.get("conf", 0.0)),
            "rssi": int(data.get("rssi", -50)),
            "raw": str(data.get("raw", "")),
        }
        if not rec["raw"]:
            rec["raw"] = (
                f"{rec['node']}|SEQ:{rec['seq']:04d}|LAT:{rec['lat']:.5f}|"
                f"LON:{rec['lng']:.5f}|HZD:{rec['danger']}|LBL:{rec['label']}|CONF:{rec['conf']:.2f}"
            )
        rec = insert_telemetry(rec)
        with self.lock:
            self.latest = rec
            self.total_packets += 1
            if rec["danger"]:
                self.danger_packets += 1
        self.broadcast("telemetry", rec)
        return rec

    def get_status(self) -> dict:
        with self.lock:
            return {
                "connected": self.connected,
                "port": self.port,
                "baud": self.baud,
                "last_error": self.last_error,
                "base_mac": self.base_mac,
                "latest": self.latest,
                "total_packets": self.total_packets,
                "danger_packets": self.danger_packets,
            }

    def connect(self, port: str, baud: int = 115200):
        self.disconnect()
        ser = Win32Serial(port, baud)
        with self.lock:
            self.serial_obj = ser
            self.port = port
            self.baud = baud
            self.connected = True
            self.last_error = None
            self.stop_event.clear()

        t = threading.Thread(target=self._reader_loop, daemon=True)
        self.serial_thread = t
        t.start()
        self.broadcast("status", self.get_status())

    def disconnect(self):
        self.stop_event.set()
        with self.lock:
            ser = self.serial_obj
            self.serial_obj = None
            self.connected = False
        if ser:
            try:
                ser.close()
            except Exception:
                pass
        if self.serial_thread and self.serial_thread.is_alive():
            self.serial_thread.join(timeout=1.5)
        self.serial_thread = None
        self.broadcast("status", self.get_status())

    def _reader_loop(self):
        buf = bytearray()
        while not self.stop_event.is_set():
            ser = self.serial_obj
            if not ser:
                break
            try:
                chunk = ser.read(256)
                if not chunk:
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    line_bytes, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = line_bytes.decode("utf-8", errors="ignore").strip()
                    if line:
                        self._handle_serial_line(line)
            except Exception as e:
                with self.lock:
                    self.last_error = str(e)
                    self.connected = False
                self.broadcast("status", self.get_status())
                break

        with self.lock:
            if self.serial_obj:
                try:
                    self.serial_obj.close()
                except Exception:
                    pass
                self.serial_obj = None
            self.connected = False
        self.broadcast("status", self.get_status())

    def _handle_serial_line(self, line: str):
        print(f"[SERIAL] {line}", flush=True)
        if line.startswith("TELEMETRY:"):
            raw_json = line[len("TELEMETRY:"):].strip()
            try:
                data = json.loads(raw_json)
                self.record_telemetry(data)
            except json.JSONDecodeError as e:
                print(f"[WARN] JSON parse error: {e}", flush=True)
        elif line.startswith("BASE_READY:"):
            try:
                info = json.loads(line[len("BASE_READY:"):].strip())
                with self.lock:
                    self.base_mac = info.get("mac")
                self.broadcast("status", self.get_status())
            except json.JSONDecodeError:
                pass


state = PoskoState()


# ---------------------------------------------------------------------------
# HTTP Server (Static UI + REST API + SSE)
# ---------------------------------------------------------------------------
class PoskoHTTPHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        # Quiet routine HTTP logs
        pass

    def _send_json(self, obj, status=200):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self):
        length = int(self.headers.get("Content-Length", 0))
        if length <= 0:
            return {}
        raw = self.rfile.read(length).decode("utf-8", errors="ignore")
        try:
            return json.loads(raw)
        except json.JSONDecodeError:
            return {}

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path

        if path == "/" or path == "/index.html":
            try:
                with open(INDEX_HTML_PATH, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.end_headers()
                self.wfile.write(content)
            except FileNotFoundError:
                self.send_error(404, "index.html tidak ditemukan")
            return

        if path == "/api/ports":
            self._send_json({"ports": list_com_ports()})
            return

        if path == "/api/status":
            self._send_json(state.get_status())
            return

        if path == "/api/history":
            self._send_json({"items": fetch_history(150)})
            return

        if path == "/api/export.csv":
            rows = list(reversed(fetch_history(2000)))
            out = io.StringIO()
            writer = csv.writer(out)
            writer.writerow(["id", "timestamp", "node", "mac", "seq", "lat", "lng", "sat", "danger", "label", "conf", "rssi", "raw"])
            for r in rows:
                writer.writerow([
                    r["id"], r["timestamp"], r["node"], r["mac"], r["seq"],
                    r["lat"], r["lng"], r["sat"], r["danger"], r["label"],
                    r["conf"], r["rssi"], r["raw"],
                ])
            data = out.getvalue().encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", "attachment; filename=posko_telemetry_kel53.csv")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return

        if path == "/api/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

            q = state.subscribe()
            try:
                init_msg = f"event: status\ndata: {json.dumps(state.get_status())}\n\n"
                self.wfile.write(init_msg.encode("utf-8"))
                self.wfile.flush()
                while True:
                    try:
                        msg = q.get(timeout=15)
                        self.wfile.write(msg.encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                state.unsubscribe(q)
            return

        self.send_error(404, "Endpoint tidak ditemukan")

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path
        body = self._read_json_body()

        if path == "/api/connect":
            port = str(body.get("port", "")).strip()
            baud = int(body.get("baud", 115200))
            if not port:
                self._send_json({"ok": False, "error": "Pilih COM port terlebih dahulu"}, status=400)
                return
            try:
                state.connect(port, baud)
                self._send_json({"ok": True, "status": state.get_status()})
            except Exception as e:
                self._send_json({"ok": False, "error": str(e)}, status=500)
            return

        if path == "/api/disconnect":
            state.disconnect()
            self._send_json({"ok": True, "status": state.get_status()})
            return

        if path == "/api/simulate":
            label = str(body.get("label", "Flood"))
            danger = 0 if label.upper() == "AMAN" else 1
            default_conf = 0.0 if danger == 0 else (0.91 if label.lower() == "flood" else 0.93)
            conf = float(body.get("conf", default_conf))
            state.sim_seq += 1
            rec = state.record_telemetry({
                "node": "N53-01",
                "mac": "A4:CF:12:53:01:01",
                "seq": state.sim_seq,
                "lat": -6.21914,
                "lng": 106.95242,
                "sat": 8,
                "danger": danger,
                "label": label,
                "conf": conf,
                "rssi": -68,
            })
            self._send_json({"ok": True, "record": rec})
            return

        if path == "/api/clear":
            clear_history()
            with state.lock:
                state.latest = None
                state.total_packets = 0
                state.danger_packets = 0
            state.broadcast("cleared", {})
            state.broadcast("status", state.get_status())
            self._send_json({"ok": True})
            return

        self.send_error(404, "Endpoint tidak ditemukan")


def main():
    init_db()
    history = fetch_history(1)
    if history:
        state.latest = history[0]

    port = int(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_PORT
    server = ThreadingHTTPServer((DEFAULT_HOST, port), PoskoHTTPHandler)
    print("=" * 64)
    print("  POSKO KOMANDO BASE STATION — KELOMPOK 53 (DTE FTUI)")
    print(f"  Buka browser: http://localhost:{port}")
    print("  Tekan Ctrl+C untuk berhenti.")
    print("=" * 64, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nMenutup server Posko...")
    finally:
        state.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
