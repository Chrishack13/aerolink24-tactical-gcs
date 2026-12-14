# AeroLink-24 Wiring Guide

## Hardware Safety Checklist (Read First!)
1. **3.3V ONLY for nRF24L01+ PA+LNA**: Connect `VCC` **strictly to `3V3`**, NEVER to `5V`. Connecting `5V` destroys the nRF24L01+ instantly.
2. **Screw BOTH SMA antennas on BEFORE applying power**: Never power on an nRF24L01+ PA+LNA without its antenna attached (reflected RF power can damage the amplifier).
3. **Decoupling Capacitors (Required for PA+LNA stability)**: Place one **10 µF – 100 µF electrolytic capacitor** directly across `VCC` and `GND` on **each** nRF24 module (as close to the module pins as possible):
   - **Stripe / `-` (shorter leg)** → `GND` (Pin 1)
   - **`+` (longer leg)** → `VCC` 3.3V (Pin 2)
4. **Bench Spacing**: Keep the two antennas **~0.5 m to 1 m apart** during desk testing. Both firmwares boot in `PA_LOW` (bench-safe) and can be stepped up to `PA_MAX` over serial for range testing.
5. **No Camera Ribbon Needed**: Leave the camera FPC ribbon unplugged on the ESP32-S3-CAM board.

---

## nRF24L01+ PA+LNA 8-Pin Header Pinout
Looking at the **top (component/shield side)** of the nRF24 module — Pin 1 has the **square solder pad**:

```text
  Pin 1 [Square]: GND   |  Pin 2: VCC (3.3V ONLY!)
  Pin 3:          CE    |  Pin 4: CSN
  Pin 5:          SCK   |  Pin 6: MOSI
  Pin 7:          MISO  |  Pin 8: IRQ
```

---

## 1. Ground Control Station: ESP32-S3-WROOM-1-N16R8 CAM ↔ nRF24 #1

| nRF24 Pin | Signal | ESP32-S3-N16R8 Pin | Notes |
| :---: | :---: | :---: | :--- |
| 1 | **GND** | **GND** | Also connect capacitor `-` (striped leg) |
| 2 | **VCC** | **3V3** | **3.3V ONLY!** Also connect capacitor `+` leg |
| 3 | **CE** | **GPIO 14** | Clean GPIO (no strapping/pull-up conflict) |
| 4 | **CSN** | **GPIO 10** | Native FSPI CS0 |
| 5 | **SCK** | **GPIO 12** | Native FSPI CLK |
| 6 | **MOSI** | **GPIO 11** | Native FSPI MOSI |
| 7 | **MISO** | **GPIO 13** | Native FSPI MISO |
| 8 | **IRQ** | **GPIO 21** | Optional (diagnostic input) |

> **USB Connection for ESP32-S3-CAM**: If your board has two USB-C ports (`UART` and `USB`), plug the USB-C cable into the **`UART`** port (or either port — we will auto-detect which one you plugged in).

---

## 2. Flight Controller: WeAct Studio STM32F446RET6 CoreBoard ↔ nRF24 #2

| nRF24 Pin | Signal | STM32F446RET6 Pin | Notes |
| :---: | :---: | :---: | :--- |
| 1 | **GND** | **GND** | Also connect capacitor `-` (striped leg) |
| 2 | **VCC** | **3V3** | **3.3V ONLY!** Also connect capacitor `+` leg |
| 3 | **CE** | **PB0** | Clean GPIO adjacent to SPI1 pins |
| 4 | **CSN** | **PA4** | Hardware SPI1 NSS |
| 5 | **SCK** | **PA5** | Hardware SPI1 SCK |
| 6 | **MOSI** | **PA7** | Hardware SPI1 MOSI |
| 7 | **MISO** | **PA6** | Hardware SPI1 MISO |
| 8 | **IRQ** | **PB1** | Recommended (drives EXTI1 RX interrupt) |

> **Reserved for Future Drone Expansion (kept 100% free!)**:
> - `PB6 / PB7` (I2C1) → IMU & Barometer
> - `PA2 / PA3` & `PA9 / PA10` (USART2 / USART1) → GPS / Telemetry
> - `PC8–PC12, PD2` (SDIO) → Onboard MicroSD Blackbox Logger
> - `PA0, PA1, PA8, PB8, PB9, PC6, PC7` → Fixed-Wing Servos (Ailerons, Elevator, Rudder, Flaps) & ESC PWM
> - `PA11 / PA12` → Native USB-C (DFU Flashing + Live Debug Serial)

---

## How to Enter Flashing Mode on WeAct STM32F446RET6 (USB DFU)
When we are ready to flash the STM32 over its USB-C cable (no ST-Link needed):
1. Plug the WeAct STM32F446RET6 into the PC via USB-C.
2. **Hold** the `BOOT0` button.
3. **Press and release** the `NRST` button while still holding `BOOT0`.
4. **Release** `BOOT0`.
5. The board now appears in Windows as **STM32 BOOTLOADER** (DFU mode) and we can flash it immediately.
