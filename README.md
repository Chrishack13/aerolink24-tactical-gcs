# AeroLink-24 Tactical GCS — Fixed-Wing UAV Ground Control Station & Bidirectional RF Stack

![Platform](https://img.shields.io/badge/MCU-ESP32--S3%20%E2%86%94%20STM32F446RET6-10f5a0?style=for-the-badge)
![RF Link](https://img.shields.io/badge/RF-nRF24L01%2B%20PA%2BLNA%20%7C%2050Hz%20HW%20ACK-38bdf8?style=for-the-badge)
![GCS HUD](https://img.shields.io/badge/GCS-Three.js%203D%20%7C%20PFD%20%7C%20Leaflet%20Map-f59e0b?style=for-the-badge)
![Backend](https://img.shields.io/badge/Bridge-FastAPI%20%2B%20WebSockets-6366f1?style=for-the-badge)

**AeroLink-24 Tactical GCS** is an end-to-end fixed-wing UAV communication and mission control platform pairing a **military-inspired browser Ground Control Station** (3D fixed-wing attitude digital twin, Primary Flight Display / artificial horizon, tactical moving map, virtual flight stick, live RF throughput & spectrum analyzer) with a **deterministic 50 Hz bidirectional RF protocol** running across an **ESP32-S3-N16R8** ground controller and a **WeAct Studio STM32F446RET6** flight controller.

Designed cleanly from day one so the binary telemetry/control protocol and tactical GCS stay **100% radio- and sensor-agnostic** — ready to transition seamlessly from bench simulation on nRF24L01+ to physical IMU/Baro/GPS/servo flight hardware and long-range **868 MHz / 2.4 GHz LoRa (Ebyte E22 SX1262 / SX1280)** links.

---

## System Architecture

```mermaid
flowchart LR
    subgraph PC["Ground Control Station (Browser + FastAPI)"]
        UI["Tactical HUD<br/>3D UAV · PFD · Map · Stick"]
        WS["FastAPI + WebSocket Bridge<br/>20 Hz JSON + Throughput + DR"]
        UI <-->|"WebSocket (20 Hz)"| WS
    end

    subgraph GCS["Ground Controller (ESP32-S3-N16R8)"]
        ESP["AeroLink-24 PTX Master<br/>50 Hz Control Loop · CLI · Scanner"]
        RF1["nRF24L01+ PA+LNA<br/>FSPI @ 4 MHz"]
        ESP <--> RF1
    end

    subgraph UAV["Fixed-Wing Flight Controller (STM32F446RET6 @ 168 MHz)"]
        RF2["nRF24L01+ PA+LNA<br/>SPI1 @ 4 MHz + EXTI1 IRQ"]
        STM["AeroLink-24 PRX + Safety Core<br/>43 kHz Loop · Arm Interlock · 500 ms Failsafe"]
        SENS["Sensor & Actuator Layer<br/>(Bench Sim -> IMU / Baro / GPS / PWM)"]
        RF2 <--> STM <--> SENS
    end

    WS <-->|"USB-OTG CDC (115200)"| ESP
    RF1 == "2.476 GHz · 250 kbps · 32B Uplink + 32B HW ACK Telemetry" ==> RF2
```

---

## Key Capabilities

### 1. Tactical Military Ground Control Station (`gcs_app/`)
- **Primary Flight Display (Digital Artificial Horizon)**: 60 fps HTML5 Canvas HUD with rotating sky/ground pitch ladder, bank angle arc, fixed bore-sight reticle, scrolling **Airspeed (IAS)** tape, scrolling **Altitude (ALT)** tape, scrolling **Compass Heading** tape, and `ARMED` / `FAILSAFE` / `NO RF LINK` annunciators.
- **3D Fixed-Wing UAV Attitude Digital Twin (Three.js WebGL)**:
  - Custom procedural fixed-wing UAV model (slender fuselage, EO/IR chin turret, high-aspect swept wings, V-tail, spinning 3-blade rear pusher propeller, glowing internal avionics status core).
  - Live 3D roll/pitch/yaw orientation driven by STM32 telemetry over RF, plus **real-time animated ailerons, flaps, and V-tail ruddervators** driven by closed-loop STM32 actuator echo.
  - Interactive orbit/zoom camera and **`3D VIEW` / `X-RAY`** wireframe diagnostic toggle.
- **Tactical Moving Map (Leaflet)**:
  - Switchable **Dark Tactical** (CartoDB Dark Matter) and **Satellite Imagery** (Esri World Imagery) layers.
  - Rotating fixed-wing aircraft icon, live flight trail polyline, Home (`H`) marker, auto-follow toggle, and **click-to-drop numbered tactical Waypoints** with live distance calculations.
  - Seamless transition from bench dead-reckoning (`DR SIM`, integrated from real RF airspeed & heading) to `LIVE GPS` as soon as a GPS fix (`fix >= 2`) arrives from the STM32.
- **Interactive Pilot Flight Console (Proof-of-Concept Live RF Control)**:
  - Draggable **2-Axis Virtual Stick** (Roll/Pitch) with spring-return toggle and real-time **green STM32 echo dot** showing closed-loop surface confirmation.
  - Vertical **Throttle Lever** (`0–100%` + instant `CUT`), **Rudder (Yaw)** slider, **Flaps** selector (`0% / 25% / 50% / 100%`), guarded **`ARM / DISARM`** switch, **Flight Mode** buttons (`MANUAL`, `STABILIZE`, `FBW`, `RTH`), **`SWEEP`** auto-test, **`CENTER`**, and **`PING`**.
  - Full **Keyboard Flight Controls**: `W/S` pitch, `A/D` roll, `Q/E` rudder, `↑/↓` throttle.
- **RF Throughput, Spectrum & Airframe Health**:
  - Live rolling chart of **Uplink `B/s`**, **Downlink `B/s`**, and **LQI `%`**, plus packet rate (`Hz`), RTT latency (`ms`), and CRC error counters.
  - Over-the-air **PA Power Level switcher** (`MIN / LOW / HIGH / MAX`) updating both ESP32-S3 and STM32 synchronously.
  - Built-in **2.4 GHz ISM Band Scanner** (`Ch 0–83`, 2400–2483 MHz) with live interference bar visualization.
  - Power & Health cards (Battery voltage, current, watts, temperature, STM32 loop kHz, uptime) and live color-coded mission console.

### 2. AeroLink-24 Bidirectional RF Protocol (`lib/DroneProtocol/drone_protocol.h`)
- **Zero-Turnaround Hardware Auto-ACK Telemetry**: Eliminates half-duplex TX/RX switching races using nRF24L01+ Enhanced ShockBurst Dynamic ACK Payloads (32 bytes up + 32 bytes down inside every 20 ms frame).
- **Double Data Integrity**: nRF24 hardware 16-bit CRC **+** software **CRC-16/CCITT-FALSE** + magic headers (`0xA5`/`0x5A`) + version nibble + sequence counters.
- **3 Multiplexed Downlink Telemetry Pages**:
  - `Page 0 (FLIGHT)` — Attitude, airspeed, altitude, battery/current, FC LQI, flight mode, status flags, loop rate.
  - `Page 1 (NAV)` — GPS coordinates, groundspeed, vario, temperature, satellites/fix, RX/error/failsafe counters, PA & RF channel.
  - `Page 2 (ACTUATORS)` — Exact applied control surface feedback (`roll/pitch/yaw/throttle/flaps/aux1/aux2`) & reliable command echo.
- **Flight Safety & Reliability**:
  - Boots **DISARMED** with throttle forced to `0`.
  - **Arming Throttle Interlock**: Rejects arming when throttle > 5%.
  - **500 ms Link-Loss Failsafe**: Cuts throttle, neutralizes surfaces, fast-blinks onboard `PB2` LED, and cleanly recovers when link returns.
  - **Deduplicated Reliable Command Channel** (`cmd_seq` + retry until FC ack) and 2-second **SPI Radio Watchdog** on both MCUs.

---

## Verified Live Hardware Benchmarks

Measured end-to-end across **ESP32-S3-N16R8 ↔ nRF24L01+ PA+LNA ↔ STM32F446RET6** (`PA_LOW`, 250 kbps, Channel 76 / 2476 MHz):

| Metric | Measured Live Result |
| :--- | :--- |
| **Bidirectional Packet Rate** | **49.6 Hz up / 49.6 Hz down** (50 Hz target) |
| **Sustained Payload Throughput** | **3,176 B/s** (1,588 B/s uplink + 1,588 B/s downlink) |
| **Link Quality (GCS / FC LQI)** | **100% / 100%** |
| **Hardware ACK Payload Delivery** | **100.0%** (`164/164` packets, `0` CRC errors) |
| **Round-Trip Latency (RTT)** | **~6.5 – 7.5 ms** (well inside 20 ms frame window) |
| **STM32F446RET6 Main Loop Rate** | **~42,900 Hz** (168 MHz Cortex-M4, 4.0% RAM / 9.1% Flash) |
| **Automated Verification Suite** | **7 / 7 PASS** ([`tools/link_test.py`](tools/link_test.py)) |

---

## Repository Structure

```text
aerolink24-tactical-gcs/
├── platformio.ini                   # Dual-MCU PlatformIO config (gcs_esp32s3 & fc_stm32f446re)
├── start_gcs.bat                    # One-click Windows launcher for the Tactical GCS
├── WIRING.md                        # Pin-by-pin wiring tables, capacitor polarity & DFU guide
├── docs/
│   └── PROTOCOL.md                  # Full binary packet layout, CRC-16, failsafe & WebSocket spec
├── lib/
│   └── DroneProtocol/
│       └── drone_protocol.h         # Shared 32-byte packed binary protocol header (ESP32 + STM32)
├── src/
│   ├── gcs/main.cpp                 # ESP32-S3 Ground Controller (50 Hz PTX, 20 Hz JSON, CLI, scanner)
│   └── fc/main.cpp                  # STM32F446RET6 Flight Controller (168 MHz, PRX, ACK telemetry, failsafe)
├── gcs_app/
│   ├── requirements.txt             # Python dependencies (FastAPI, Uvicorn, WebSockets, PySerial)
│   ├── server.py                    # FastAPI + WebSocket <-> ESP32-S3 USB Serial telemetry bridge
│   └── static/
│       ├── index.html               # Tactical GCS layout
│       ├── styles.css               # Military dark obsidian HUD theme
│       └── app.js                   # Three.js 3D UAV, Canvas PFD, Leaflet Map, Stick & Throughput graphs
└── tools/
    └── link_test.py                 # Automated 7-check end-to-end RF verification script
```

---

## Quick Start

### 1. Hardware Wiring
Follow [`WIRING.md`](WIRING.md) for the exact pinout on **ESP32-S3-N16R8 CAM** (`FSPI: GPIO 10–14, 21`) and **WeAct STM32F446RET6** (`SPI1: PA4–PA7, PB0–PB1`).
> **Important**: Power nRF24L01+ PA+LNA strictly from **3.3V** (never 5V), attach **both SMA antennas** before powering on, and place a **10 µF – 100 µF decoupling capacitor** across each radio's `VCC`/`GND`.

### 2. Build & Flash Both MCUs (PlatformIO)
```bash
# Flash ESP32-S3 Ground Controller (connected to USB OTG port)
pio run -e gcs_esp32s3 -t upload

# Build STM32F446RET6 Flight Controller
pio run -e fc_stm32f446re

# Flash STM32F446RET6 via USB DFU (hold BOOT0 while plugging USB-C)
STM32_Programmer_CLI -c port=USB1 -w .pio/build/fc_stm32f446re/firmware.elf -v -s
```

### 3. Launch the Tactical Ground Control Station
```bash
pip install -r gcs_app/requirements.txt
python gcs_app/server.py
```
Or double-click **`start_gcs.bat`** on Windows, then open **`http://127.0.0.1:8080`** in your browser!

### 4. Run Automated Hardware Verification
```bash
python tools/link_test.py --gcs COM12 --fc COM8
```

---

## Roadmap (Next Phases)
- [ ] **Real Flight Sensors (STM32)**: Wire IMU (I2C1 `PB6/PB7`), Barometer, Airspeed Pitot, and UART GPS (`PA2/PA3` or `PA9/PA10`) — clear `ST_SIM_SENSORS` flag for live telemetry in the existing GCS UI.
- [ ] **Fixed-Wing Actuators**: Drive Aileron, Elevator, Rudder, Flap servos & ESC throttle via STM32 hardware PWM timers (`PA0/PA1/PA8/PB8/PB9/PC6/PC7`) + stabilization/FBW PID loops.
- [ ] **Hardware Radio Abstraction & Long-Range LoRa**: Drop-in `RadioDriver` layer for **Ebyte E22 868 MHz (SX1262)** / **2.4 GHz LoRa (SX1280)** with FHSS, per-aircraft Bind ID, and Dynamic TX Power.
- [ ] **Physical Ground Controller**: Connect analog gimbals, switches, and telemetry OLED directly to the ESP32-S3 ADC1/GPIO pins alongside the PC GCS HUD.
