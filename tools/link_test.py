#!/usr/bin/env python3
"""
AeroLink-24 End-to-End Bidirectional RF Link Verification Tool

Connects to the ESP32-S3 GCS (and optionally the STM32F446RET6 FC) over USB serial,
verifies:
  1. Both nRF24L01+ radios are initialized and healthy over SPI
  2. Live 50 Hz bidirectional RF link with hardware ACK telemetry (LQI & RTT)
  3. Ping-Echo reliable command round-trip verification
  4. Arming safety interlock (rejects arming at high throttle, arms cleanly at throttle=0)
  5. Fixed-wing control surface command -> Drone echo verification (roll, pitch, yaw, throttle, flaps)
  6. Clean disarm & center
"""

import argparse
import json
import sys
import time

try:
    import serial
except ImportError:
    print("ERROR: pyserial is required. Install with: pip install pyserial")
    sys.exit(1)


def send_cmd(ser: serial.Serial, cmd: str):
    ser.write((cmd.strip() + "\n").encode("utf-8"))
    ser.flush()


def read_json_sample(ser: serial.Serial, timeout_s: float = 2.5):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if line.startswith("{") and line.endswith("}"):
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                pass
    return None


def wait_for_condition(ser: serial.Serial, predicate, timeout_s: float = 4.0):
    deadline = time.time() + timeout_s
    last = None
    while time.time() < deadline:
        sample = read_json_sample(ser, timeout_s=0.6)
        if sample:
            last = sample
            if predicate(sample):
                return True, sample
    return False, last


def main():
    parser = argparse.ArgumentParser(description="AeroLink-24 Two-Way RF Verification")
    parser.add_argument("--gcs", required=True, help="GCS ESP32-S3 COM port (e.g. COM5)")
    parser.add_argument("--fc", default=None, help="Optional FC STM32 COM port (e.g. COM6)")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    print(f"[TEST] Opening GCS on {args.gcs} @ {args.baud}...")
    gcs = serial.Serial()
    gcs.port = args.gcs
    gcs.baudrate = args.baud
    gcs.timeout = 0.5
    gcs.dtr = False
    gcs.rts = False
    gcs.open()
    fc = None
    if args.fc:
        print(f"[TEST] Opening FC  on {args.fc} @ {args.baud}...")
        fc = serial.Serial()
        fc.port = args.fc
        fc.baudrate = args.baud
        fc.timeout = 0.5
        fc.dtr = True
        fc.rts = False
        fc.open()

    time.sleep(0.5)
    gcs.reset_input_buffer()
    if fc:
        fc.reset_input_buffer()

    passed = 0
    failed = 0

    def check(name: str, ok: bool, detail: str):
        nonlocal passed, failed
        tag = "PASS" if ok else "FAIL"
        print(f"  [{tag}] {name}: {detail}")
        if ok:
            passed += 1
        else:
            failed += 1

    try:
        # Enable 5 Hz JSON stream on GCS
        send_cmd(gcs, "JSON on")
        time.sleep(0.3)

        # 1. Radio HW & Live Link
        ok, s = wait_for_condition(
            gcs, lambda d: d.get("radio_ok") == 1 and d.get("linked") == 1 and d.get("lqi", 0) >= 80, 5.0
        )
        if s:
            check(
                "RF Link & Telemetry ACK",
                ok,
                f"radio_ok={s.get('radio_ok')} linked={s.get('linked')} gcs_lqi={s.get('lqi')}% "
                f"fc_lqi={s.get('fc_lqi')}% rtt={s.get('rtt_us')}us",
            )
        else:
            check("RF Link & Telemetry ACK", False, "No JSON telemetry received from GCS")
            sys.exit(2)

        # 2. Reliable Command Channel (PING ECHO)
        token = 4242
        send_cmd(gcs, f"PING {token}")
        ok, s = wait_for_condition(
            gcs, lambda d: d.get("fc", {}).get("ping_echo") == token, 3.0
        )
        check(
            "Reliable CMD Ping-Echo",
            ok,
            f"sent={token}, echoed={s.get('fc', {}).get('ping_echo') if s else None}",
        )

        # 3. Arming Safety Interlock (must NOT arm with high throttle)
        send_cmd(gcs, "DISARM")
        time.sleep(0.2)
        send_cmd(gcs, "SET 0 0 0 600 0")
        time.sleep(0.2)
        send_cmd(gcs, "ARM")
        time.sleep(0.6)
        ok_blocked, s = wait_for_condition(
            gcs, lambda d: d.get("fc", {}).get("armed") == 0 and d.get("fc", {}).get("app_t") == 0, 2.0
        )
        check(
            "Arming Throttle Interlock",
            ok_blocked,
            f"armed={s.get('fc', {}).get('armed') if s else '?'} applied_throttle={s.get('fc', {}).get('app_t') if s else '?'}",
        )

        # 4. Arm cleanly at throttle=0 and verify fixed-wing surface commands + telemetry feedback
        send_cmd(gcs, "CENTER")
        time.sleep(0.2)
        send_cmd(gcs, "ARM")
        ok_arm, s = wait_for_condition(gcs, lambda d: d.get("fc", {}).get("armed") == 1, 3.0)
        check(
            "Clean Arm at Zero Throttle",
            ok_arm,
            f"fc_mode={s.get('fc', {}).get('mode') if s else '?'} armed={s.get('fc', {}).get('armed') if s else '?'}",
        )

        # Send Roll=+450, Pitch=-300, Yaw=+200, Throttle=350, Flaps=500
        send_cmd(gcs, "SET 450 -300 200 350 500")
        ok_surf, s = wait_for_condition(
            gcs,
            lambda d: (
                d.get("fc", {}).get("app_r") == 450
                and d.get("fc", {}).get("app_p") == -300
                and d.get("fc", {}).get("app_y") == 200
                and d.get("fc", {}).get("app_t") == 350
                and d.get("fc", {}).get("app_f") == 500
            ),
            3.0,
        )
        fc_d = s.get("fc", {}) if s else {}
        check(
            "Fixed-Wing Surface Control & Echo",
            ok_surf,
            f"applied R={fc_d.get('app_r')} P={fc_d.get('app_p')} Y={fc_d.get('app_y')} "
            f"T={fc_d.get('app_t')} F={fc_d.get('app_f')} | att=({fc_d.get('roll')}, {fc_d.get('pitch')}) deg",
        )

        # 5. Clean Disarm & Center
        send_cmd(gcs, "DISARM")
        send_cmd(gcs, "CENTER")
        ok_disarm, s = wait_for_condition(
            gcs, lambda d: d.get("fc", {}).get("armed") == 0 and d.get("fc", {}).get("app_t") == 0, 3.0
        )
        check(
            "Clean Disarm & Throttle Cut",
            ok_disarm,
            f"fc_mode={s.get('fc', {}).get('mode') if s else '?'} applied_t={s.get('fc', {}).get('app_t') if s else '?'}",
        )

        # Optional FC serial check
        if fc:
            send_cmd(fc, "STATUS")
            time.sleep(0.4)
            fc_out = fc.read_all().decode("utf-8", errors="ignore").strip()
            check("FC USB-C Serial Telemetry", "AEROLINK-24 FC STATUS" in fc_out, f"received {len(fc_out)} bytes")

        send_cmd(gcs, "JSON off")
    finally:
        gcs.close()
        if fc:
            fc.close()

    print(f"\n[SUMMARY] {passed} passed, {failed} failed.")
    sys.exit(0 if failed == 0 else 1)


if __name__ == "__main__":
    main()
