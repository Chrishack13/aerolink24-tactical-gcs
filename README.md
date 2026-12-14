# AeroLink-24 — Robust Bidirectional nRF24L01+ Communication Protocol

A robust, low-latency, bidirectional 2.4 GHz RF communication stack built with **nRF24L01+ PA+LNA** modules between an **ESP32-S3-N16R8** (Controller / Ground Node) and a **WeAct Studio STM32F446RET6** (Remote / Flight Controller Node), designed as a clean, reusable foundation for robotics and fixed-wing UAV control.

---

## Architecture & Protocol Highlights

Both microcontrollers share a single compile-time-verified packed binary protocol header ([`lib/DroneProtocol/drone_protocol.h`](lib/DroneProtocol/drone_protocol.h)):

- **Hardware Auto-ACK Bidirectional Transport (Enhanced ShockBurst)**:
  - **Controller (ESP32-S3, PTX)** transmits 32-byte uplink control frames at a deterministic **50 Hz** (every 20 ms).
  - **Remote Node (STM32F446RET6, PRX)** continuously pre-loads fresh 32-byte telemetry packets into the nRF24 hardware TX FIFO (`writeAckPayload`). Every received uplink frame automatically triggers a hardware ACK carrying the 32-byte telemetry payload back — zero software TX/RX switching lag and zero bus collisions.
- **Physical Layer**: `250 kbps` (`RF24_250KBPS` — best nRF24 receiver sensitivity at `-94 dBm`), legal ISM Channel 76 (`2476 MHz`, above Wi-Fi Ch 1–11), 5-byte high-entropy pipe address, hardware 16-bit CRC + `ARD=7 (2000 µs)` / `ARC=3`.
- **Double Data Integrity**: nRF24 hardware CRC-16 + application-layer **CRC-16/CCITT-FALSE**, magic bytes (`0xA5`/`0x5A`), protocol version nibble, and monotonic sequence tracking.
- **3 Multiplexed Downlink Telemetry Pages (32 bytes each)**:
  - **Page 0 (`FLIGHT`)**: Roll/pitch/yaw (0.01°), airspeed, altitude, battery voltage/current, remote RX LQI, active mode, status flags, uptime, MCU loop rate.
  - **Page 1 (`NAV`)**: GPS lat/lon (`1e-7` deg), groundspeed, vario, temperature, satellites/fix, RX OK/CRC-error/failsafe counters, active PA level & RF channel.
  - **Page 2 (`ACTUATORS`)**: Echoes exact applied control channels (`roll`, `pitch`, `yaw`, `throttle`, `flaps`, `aux1`, `aux2`) and command echo token for closed-loop verification.
- **Reliable Command Channel**: Deduplicated `cmd_seq` command delivery (`SET_PA_LEVEL`, `PING_ECHO`, `RESET_STATS`, `SET_HOME`, `CALIB_SENSORS`) with automatic retry until acknowledged.
- **Safety & Watchdogs**:
  - Boots disarmed with throttle cut (`0`).
  - Arming throttle interlock (refuses to arm above 5% throttle).
  - Automatic **500 ms link-loss failsafe** (cuts throttle, neutralizes outputs, fast-blinks onboard LED, auto-recovers cleanly on link restoration).
  - Hardware SPI watchdog on both MCUs that automatically re-initializes the radio on disconnect.

---

## Project Structure

```text
├── platformio.ini                   # Dual-MCU PlatformIO environments (gcs_esp32s3 & fc_stm32f446re)
├── lib/
│   └── DroneProtocol/
│       └── drone_protocol.h         # Shared 32-byte binary packets, CRC-16, enums & helpers
├── src/
│   ├── gcs/main.cpp                 # ESP32-S3 Controller (PTX + interactive serial CLI + channel scanner)
│   └── fc/main.cpp                  # STM32F446RET6 Remote Node (PRX + ACK telemetry + failsafe + 168 MHz USB-CDC)
├── tools/
│   └── link_test.py                 # Automated 7-check end-to-end RF verification script
└── WIRING.md                        # Pin-by-pin wiring guide, capacitor & RF safety notes
```

---

## Hardware & Wiring

See [`WIRING.md`](WIRING.md) for the complete pin-by-pin wiring tables, nRF24L01+ 2×4 header layout, decoupling capacitor instructions, and STM32 USB DFU entry steps.

- **Controller**: ESP32-S3-WROOM-1-N16R8 (44-pin CAM dev board, USB OTG port) + nRF24L01+ PA+LNA on hardware FSPI (`SCK=12, MISO=13, MOSI=11, CSN=10, CE=14, IRQ=21`).
- **Remote Node**: WeAct Studio STM32F446RET6 CoreBoard (8 MHz HSE → 168 MHz SYSCLK + 48 MHz USB CDC) + nRF24L01+ PA+LNA on hardware SPI1 (`SCK=PA5, MISO=PA6, MOSI=PA7, CSN=PA4, CE=PB0, IRQ=PB1`).

---

## Building, Flashing & Testing (PlatformIO)

```bash
# Build & flash ESP32-S3 Controller (via USB OTG port)
pio run -e gcs_esp32s3 -t upload

# Build STM32F446RET6 Remote Node
pio run -e fc_stm32f446re

# Flash STM32F446RET6 in USB DFU mode (hold BOOT0 while plugging USB-C)
STM32_Programmer_CLI -c port=USB1 -w .pio/build/fc_stm32f446re/firmware.elf -v -s

# Run automated 7-check bidirectional verification
python tools/link_test.py --gcs COM12 --fc COM8
```

### Interactive Serial Commands (ESP32-S3 @ 115200 baud)
- `STATUS` — Full GCS + Remote telemetry & link quality snapshot
- `SET <r> <p> <y> <t> <f> [a1] [a2]` — Command control channels
- `ARM` / `DISARM` / `CENTER` / `MODE <0..4>` — Arming & flight mode controls
- `SWEEP` — Automated multi-step channel sweep test
- `PING <int>` — Round-trip reliable command echo check
- `PA <0..3>` — Synchronously change PA level (`MIN`/`LOW`/`HIGH`/`MAX`) on both radios over RF
- `SCAN` — 2.4 GHz ISM band channel interference scanner (Ch 0–83)
- `JSON on|off` — Toggle 5 Hz structured JSON telemetry stream
- `RADIO` / `DIAG` — Hardware register dump & low-level SPI diagnostics
