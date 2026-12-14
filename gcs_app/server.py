#!/usr/bin/env python3
"""
AeroLink-24 Tactical Ground Control Station Backend
Bridges ESP32-S3 USB Serial (COM12) <-> WebSocket Browser HUD at 20 Hz.
"""

import asyncio
from contextlib import asynccontextmanager
import json
import math
import threading
import time
from collections import deque
from pathlib import Path
from typing import Optional, Set

import serial
import serial.tools.list_ports
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

STATIC_DIR = Path(__file__).parent / "static"


class SerialGCSBridge:
    def __init__(self, default_port: str = "COM12", baud: int = 115200):
        self.port_name: str = default_port
        self.baud: int = baud
        self.ser: Optional[serial.Serial] = None
        self.connected: bool = False
        self.running: bool = True
        self.lock = threading.Lock()

        self.latest_telem: dict = {}
        self.logs: deque = deque(maxlen=80)
        self.scan_results: dict = {}
        self.scanning: bool = False

        # Rolling throughput tracking (tx/ack counter deltas over ~1s)
        self._samples: deque = deque(maxlen=60)  # (t, tx, ack, hw_ack)
        self.throughput = {
            "tx_hz": 0.0,
            "ack_hz": 0.0,
            "up_bps": 0,
            "down_bps": 0,
            "total_bps": 0,
        }

        # Dead-reckoning GPS for bench simulation (when fc.fix == 0)
        self.home_lat = 37.9838100
        self.home_lon = 23.7275390
        self.dr_lat = self.home_lat
        self.dr_lon = self.home_lon
        self._last_dr_t = time.time()

        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._clients: Set[WebSocket] = set()
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)

    def start(self, loop: asyncio.AbstractEventLoop):
        self._loop = loop
        self.connect(self.port_name)
        self._thread.start()

    def stop(self):
        self.running = False
        self.disconnect()

    def list_ports(self):
        ports = []
        for p in serial.tools.list_ports.comports():
            ports.append({
                "device": p.device,
                "description": p.description,
                "hwid": p.hwid,
            })
        return ports

    def add_log(self, msg: str, level: str = "info"):
        entry = {"ts": time.strftime("%H:%M:%S"), "level": level, "msg": msg}
        self.logs.append(entry)
        self._broadcast({"type": "log", "data": entry})

    def connect(self, port: str) -> bool:
        self.disconnect()
        with self.lock:
            self.port_name = port
            try:
                s = serial.Serial()
                s.port = port
                s.baudrate = self.baud
                s.timeout = 0.15
                s.dtr = False
                s.rts = False
                s.open()
                self.ser = s
                self.connected = True
                self._samples.clear()
                time.sleep(0.15)
                s.reset_input_buffer()
                s.write(b"JSON on\n")
                s.flush()
                self.add_log(f"Connected to ESP32-S3 GCS on {port} @ {self.baud} baud", "ok")
                return True
            except Exception as e:
                self.ser = None
                self.connected = False
                self.add_log(f"Failed to open {port}: {e}", "err")
                return False

    def disconnect(self):
        with self.lock:
            if self.ser:
                try:
                    self.ser.write(b"JSON off\n")
                    self.ser.flush()
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None
            self.connected = False

    def send_command(self, cmd: str, log_it: bool = True):
        cmd_clean = cmd.strip()
        if not cmd_clean:
            return
        with self.lock:
            if not self.ser or not self.connected:
                return
            try:
                if cmd_clean.upper() == "SCAN":
                    self.scanning = True
                    self.scan_results = {}
                self.ser.write((cmd_clean + "\n").encode("utf-8"))
                self.ser.flush()
                if log_it:
                    self.add_log(f"TX CMD > {cmd_clean}", "cmd")
            except Exception as e:
                self.add_log(f"Serial write error: {e}", "err")
                self.connected = False

    def reset_home(self, lat: Optional[float] = None, lon: Optional[float] = None):
        if lat is not None and lon is not None:
            self.home_lat = lat
            self.home_lon = lon
        self.dr_lat = self.home_lat
        self.dr_lon = self.home_lon
        self.add_log(f"Home position set to {self.home_lat:.5f}, {self.home_lon:.5f}", "ok")

    def _broadcast(self, payload: dict):
        if not self._loop or not self._clients:
            return
        msg = json.dumps(payload)
        for ws in list(self._clients):
            asyncio.run_coroutine_threadsafe(self._safe_send(ws, msg), self._loop)

    async def _safe_send(self, ws: WebSocket, msg: str):
        try:
            await ws.send_text(msg)
        except Exception:
            self._clients.discard(ws)

    def _update_throughput(self, now: float, tx: int, ack: int, hw_ack: int):
        # Reset window if ESP32 rebooted or stats reset
        if self._samples and tx < self._samples[-1][1]:
            self._samples.clear()
        self._samples.append((now, tx, ack, hw_ack))
        # Find sample ~1.0 s ago
        ref = self._samples[0]
        for s in self._samples:
            if now - s[0] >= 0.8:
                ref = s
            else:
                break
        dt = now - ref[0]
        if dt >= 0.25:
            d_tx = max(0, tx - ref[1])
            d_ack = max(0, ack - ref[2])
            tx_hz = d_tx / dt
            ack_hz = d_ack / dt
            up_bps = int(round(tx_hz * 32))
            down_bps = int(round(ack_hz * 32))
            self.throughput = {
                "tx_hz": round(tx_hz, 1),
                "ack_hz": round(ack_hz, 1),
                "up_bps": up_bps,
                "down_bps": down_bps,
                "total_bps": up_bps + down_bps,
            }

    def _update_dead_reckoning(self, now: float, fc: dict):
        dt = min(0.25, max(0.0, now - self._last_dr_t))
        self._last_dr_t = now
        if fc.get("fix", 0) >= 2:
            # Real GPS lock from STM32
            self.dr_lat = fc.get("lat", self.dr_lat)
            self.dr_lon = fc.get("lon", self.dr_lon)
            fc["gps_source"] = "LIVE_GPS"
            return

        # Integrate dead-reckoning from live RF airspeed + heading when simulated sensors active
        ias = float(fc.get("ias", 0.0))
        yaw_deg = float(fc.get("yaw", 0.0))
        if ias > 0.2 and fc.get("armed", 0) == 1:
            hdg_rad = math.radians(yaw_deg)
            north_m = ias * math.cos(hdg_rad) * dt
            east_m = ias * math.sin(hdg_rad) * dt
            self.dr_lat += north_m / 111320.0
            cos_lat = max(0.1, math.cos(math.radians(self.dr_lat)))
            self.dr_lon += east_m / (111320.0 * cos_lat)
        fc["lat"] = round(self.dr_lat, 7)
        fc["lon"] = round(self.dr_lon, 7)
        fc["gs"] = round(ias, 2)
        fc["gps_source"] = "DR_SIM"

    def _parse_line(self, line: str):
        now = time.time()
        if line.startswith("{") and line.endswith("}"):
            try:
                data = json.loads(line)
            except json.JSONDecodeError:
                return
            self._update_throughput(
                now,
                int(data.get("tx", 0)),
                int(data.get("ack", 0)),
                int(data.get("hw_ack", 0)),
            )
            fc = data.get("fc", {})
            self._update_dead_reckoning(now, fc)
            data["throughput"] = self.throughput
            data["serial_connected"] = self.connected
            data["port"] = self.port_name
            data["home"] = {"lat": self.home_lat, "lon": self.home_lon}
            data["host_ts"] = now
            self.latest_telem = data
            self._broadcast({"type": "telemetry", "data": data})
            return

        # Handle 2.4 GHz SCAN output lines
        if self.scanning:
            parts = line.split()
            if len(parts) >= 3 and parts[0].isdigit() and parts[1].isdigit() and parts[2].isdigit():
                ch = int(parts[0])
                hits = int(parts[2])
                self.scan_results[ch] = hits
                return
            if "Quietest channel detected" in line:
                self.scanning = False
                self._broadcast({"type": "scan", "data": self.scan_results})
                self.add_log(line, "ok")
                # Re-enable JSON stream after SCAN finishes
                self.send_command("JSON on", log_it=False)
                return

        # General console message
        lvl = "warn" if ("WARN" in line or "FAILSAFE" in line or "timed out" in line) else (
            "err" if "ERROR" in line else "info"
        )
        self.add_log(line, lvl)

    def _reader_loop(self):
        last_heartbeat = 0.0
        while self.running:
            if not self.connected or not self.ser:
                now = time.time()
                if now - last_heartbeat >= 1.0:
                    last_heartbeat = now
                    self._broadcast({
                        "type": "status",
                        "data": {
                            "serial_connected": False,
                            "port": self.port_name,
                            "ports": self.list_ports(),
                        },
                    })
                time.sleep(0.2)
                continue

            try:
                raw = self.ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="ignore").strip()
                    if line:
                        self._parse_line(line)
            except Exception as e:
                self.add_log(f"Serial read error: {e}", "err")
                self.disconnect()
                time.sleep(0.5)


bridge = SerialGCSBridge(default_port="COM12", baud=115200)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    bridge.start(asyncio.get_running_loop())
    try:
        yield
    finally:
        bridge.stop()


app = FastAPI(title="AeroLink-24 Tactical GCS", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")


@app.get("/")
async def serve_index():
    return FileResponse(str(STATIC_DIR / "index.html"))


@app.get("/api/ports")
async def api_ports():
    return {
        "connected": bridge.connected,
        "port": bridge.port_name,
        "ports": bridge.list_ports(),
    }


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    bridge._clients.add(ws)
    # Send initial state snapshot
    await ws.send_text(json.dumps({
        "type": "init",
        "data": {
            "serial_connected": bridge.connected,
            "port": bridge.port_name,
            "ports": bridge.list_ports(),
            "home": {"lat": bridge.home_lat, "lon": bridge.home_lon},
            "logs": list(bridge.logs),
            "telem": bridge.latest_telem,
        },
    }))
    try:
        while True:
            text = await ws.receive_text()
            msg = json.loads(text)
            action = msg.get("action")

            if action == "set_controls":
                r = int(msg.get("r", 0))
                p = int(msg.get("p", 0))
                y = int(msg.get("y", 0))
                t = int(msg.get("t", 0))
                f = int(msg.get("f", 0))
                bridge.send_command(f"SET {r} {p} {y} {t} {f}", log_it=False)
            elif action == "cmd":
                cmd = str(msg.get("cmd", ""))
                bridge.send_command(cmd, log_it=True)
            elif action == "connect":
                port = str(msg.get("port", "COM12"))
                ok = bridge.connect(port)
                await ws.send_text(json.dumps({
                    "type": "status",
                    "data": {
                        "serial_connected": ok,
                        "port": bridge.port_name,
                        "ports": bridge.list_ports(),
                    },
                }))
            elif action == "disconnect":
                bridge.disconnect()
                await ws.send_text(json.dumps({
                    "type": "status",
                    "data": {
                        "serial_connected": False,
                        "port": bridge.port_name,
                        "ports": bridge.list_ports(),
                    },
                }))
            elif action == "refresh_ports":
                await ws.send_text(json.dumps({
                    "type": "ports",
                    "data": bridge.list_ports(),
                }))
            elif action == "reset_home":
                bridge.reset_home(msg.get("lat"), msg.get("lon"))
    except WebSocketDisconnect:
        bridge._clients.discard(ws)
    except Exception:
        bridge._clients.discard(ws)


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8080, log_level="warning")
