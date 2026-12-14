# AeroLink-24 Protocol & Telemetry Specification (v1)

This document specifies the exact wire format of **AeroLink-24** (`lib/DroneProtocol/drone_protocol.h`) and the GCS WebSocket JSON schema (`gcs_app/server.py`).

---

## 1. RF Physical & Link Layer

| Parameter | Value | Rationale |
| :--- | :--- | :--- |
| Modulation / Rate | GFSK `250 kbps` (`RF24_250KBPS`) | Best nRF24L01+ sensitivity (`-94 dBm`) for maximum range |
| Default Channel | CH `76` (`2476 MHz`) | Legal 2.4 GHz ISM band, sits above Wi-Fi Ch 1–11 |
| Pipe Address | `0xE7, 0xD3, 0xF0, 0x35, 0xC9` | 5-byte high-entropy address (avoids preamble aliasing) |
| Hardware CRC | 16-bit (`RF24_CRC_16`) | Silicon-level RF noise rejection |
| Software CRC | `CRC-16/CCITT-FALSE` (poly `0x1021`, init `0xFFFF`) | Detects SPI bus EMI/glitches & validates full payload integrity |
| Retry Timing | `ARD = 7 (2000 µs)`, `ARC = 3` | Clean margin for 32-byte ACK payload (~1.45 ms on-air @ 250 kbps) |
| Control Loop Rate | `50 Hz` (`20 ms` period) | Deterministic PTX master clock matching standard RC servo frames |
| Failsafe Timeout | `500 ms` (25 missed frames) | Immediate throttle cut & surface neutralization on link loss |

---

## 2. Binary Frame Layouts (Little-Endian, Packed, Exactly 32 Bytes)

### UplinkFrame (GCS → Drone FC, 32 Bytes)

| Offset | Size | Field | Range / Description |
| :---: | :---: | :--- | :--- |
| `0` | 1 | `magic` | `0xA5` |
| `1` | 1 | `ver_type` | High nibble: version (`1`), Low nibble: frame type (`0`) |
| `2` | 2 | `seq` | Monotonic `uint16` sequence counter |
| `4` | 2 | `roll` | `int16` `-1000..+1000` (ailerons: `-` left, `+` right) |
| `6` | 2 | `pitch` | `int16` `-1000..+1000` (elevator: `-` down, `+` up) |
| `8` | 2 | `yaw` | `int16` `-1000..+1000` (rudder: `-` left, `+` right) |
| `10` | 2 | `throttle` | `uint16` `0..1000` (ESC motor throttle) |
| `12` | 2 | `flaps` | `uint16` `0..1000` (flap deflection) |
| `14` | 2 | `aux1` | `int16` `-1000..+1000` (trim / gear / aux) |
| `16` | 2 | `aux2` | `int16` `-1000..+1000` (payload / gimbal / aux) |
| `18` | 1 | `flight_mode` | `0=DISARMED`, `1=MANUAL`, `2=STABILIZE`, `3=FBW`, `4=RTH` |
| `19` | 1 | `flags` | Bit 0: `ARM_REQ`, Bit 1: `FAILSAFE_TEST`, Bit 2: `REQ_ACTUATORS`, Bit 3: `CALIB_REQ` |
| `20` | 1 | `cmd_id` | `0=NONE`, `1=SET_PA_LEVEL`, `2=PING_ECHO`, `3=RESET_STATS`, `4=SET_HOME`, `5=CALIB_SENSORS` |
| `21` | 1 | `cmd_seq` | Increments per new command (deduplicated on FC) |
| `22` | 2 | `cmd_param` | `int16` command parameter |
| `24` | 4 | `gcs_time_ms` | GCS `millis()` timestamp |
| `28` | 2 | `reserved` | Reserved (`0`) |
| `30` | 2 | `crc16` | `CRC-16/CCITT-FALSE` over bytes `[0..29]` |

### DownlinkFrame (Drone FC → GCS via Hardware ACK Payload, 32 Bytes)

| Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| `0` | 1 | `magic` | `0x5A` |
| `1` | 1 | `ver_page` | High nibble: version (`1`), Low nibble: `TelemPage` (`0=FLIGHT`, `1=NAV`, `2=ACTUATORS`) |
| `2` | 2 | `ack_seq` | Echoes last valid `UplinkFrame.seq` received by FC |
| `4` | 1 | `last_cmd_seq` | Last processed `cmd_seq` |
| `5` | 1 | `last_cmd_status` | `0=OK`, `1=REJECTED`, `2=INVALID` |
| `6` | 24 | `payload` | Multiplexed 24-byte page union (see below) |
| `30` | 2 | `crc16` | `CRC-16/CCITT-FALSE` over bytes `[0..29]` |

#### Multiplexed Downlink Payload Pages (24 Bytes Each)
- **Page 0 — `TelemFlightPayload` (~35–40 Hz)**:
  `roll_cdeg`, `pitch_cdeg`, `yaw_cdeg` (`int16` × 3, 0.01°), `airspeed_cms` (`uint16`), `altitude_cm` (`int32`), `vbat_mv` (`uint16`), `current_ca` (`uint16`), `rx_lqi` (`uint8`), `flight_mode` (`uint8`, `0xFF=FAILSAFE`), `status_flags` (`uint16`), `uptime_s` (`uint16`), `loop_hz` (`uint16`).
- **Page 1 — `TelemNavPayload` (~5 Hz)**:
  `lat_e7` (`int32`), `lon_e7` (`int32`), `groundspeed_cms` (`uint16`), `vario_cms` (`int16`), `temp_cdeg` (`int16`), `gps_sats` (`uint8`), `gps_fix` (`uint8`), `rx_ok_count` (`uint16`), `rx_err_count` (`uint16`), `failsafe_count` (`uint16`), `pa_level` (`uint8`), `rf_channel` (`uint8`).
- **Page 2 — `TelemActuatorPayload` (~5–25 Hz)**:
  `applied_roll`, `applied_pitch`, `applied_yaw` (`int16` × 3), `applied_throttle`, `applied_flaps` (`uint16` × 2), `applied_aux1`, `applied_aux2`, `last_cmd_echo` (`int16` × 3), `fc_time_ms` (`uint32`), `last_rx_age_ms` (`uint32`).

---

## 3. Safety State Machine (STM32F446RET6)

```mermaid
stateDiagram-v2
    [*] --> FAILSAFE: Boot (throttle=0, surfaces=0)
    FAILSAFE --> DISARMED: Valid CRC uplink received
    DISARMED --> ARMED: ARM_REQ=1 AND mode!=DISARMED AND throttle<=50
    DISARMED --> DISARMED: ARM_REQ=1 AND throttle>50 (ST_THROTTLE_LOCKED)
    ARMED --> DISARMED: ARM_REQ=0 OR mode==DISARMED
    ARMED --> FAILSAFE: No valid uplink > 500 ms (throttle=0, surfaces=0)
    DISARMED --> FAILSAFE: No valid uplink > 500 ms
```

---

## 4. GCS WebSocket API (`ws://127.0.0.1:8080/ws`)

### Client → Server Actions
- `{"action": "set_controls", "r": 0, "p": 0, "y": 0, "t": 0, "f": 0}`
- `{"action": "cmd", "cmd": "ARM" | "DISARM" | "CENTER" | "SWEEP" | "SCAN" | "MODE 1..4" | "PA 0..3" | "PING <n>" | "RESETSTATS"}`
- `{"action": "connect", "port": "COM12"}` / `{"action": "disconnect"}` / `{"action": "refresh_ports"}`
- `{"action": "reset_home", "lat": 37.98381, "lon": 23.72754}`

### Server → Client Messages
- `{"type": "telemetry", "data": { ... }}` — 20 Hz live snapshot including `linked`, `lqi`, `fc_lqi`, `rtt_us`, `throughput` (`tx_hz`, `ack_hz`, `up_bps`, `down_bps`, `total_bps`), `cmd`, and `fc` telemetry fields.
- `{"type": "scan", "data": {"0": 2, ..., "76": 0}}` — 2.4 GHz channel occupancy hits (out of 40 samples).
- `{"type": "log", "data": {"ts": "HH:MM:SS", "level": "info|ok|cmd|warn|err", "msg": "..."}}`
