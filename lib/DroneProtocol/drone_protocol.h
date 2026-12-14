#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/**
 * AeroLink-24: Bidirectional Fixed-Wing RF Link Protocol for nRF24L01+ PA+LNA
 *
 * Transport Architecture:
 *  - Physical Layer : 250 kbps (best sensitivity / max range), 16-bit HW CRC
 *  - RF Channel     : Channel 76 (2476 MHz — legal ISM band, above Wi-Fi Ch 1-11)
 *  - Link Topology  : GCS (ESP32-S3) = PTX @ 50 Hz; Drone FC (STM32F446RE) = PRX
 *  - Downlink       : Hardware Auto-ACK Payloads (zero software TX/RX turnaround lag)
 *  - Integrity      : Double CRC (nRF24 HW CRC-16 + App CRC-16/CCITT-FALSE) + Magic + Seq
 *  - Safety         : Arming throttle interlock + 500 ms link-loss failsafe state machine
 */

namespace AeroLink {

// ============================================================================
// RF Link Configuration Constants
// ============================================================================
static constexpr uint8_t  PROTOCOL_VERSION       = 1;
static constexpr uint8_t  UPLINK_MAGIC           = 0xA5;
static constexpr uint8_t  DOWNLINK_MAGIC         = 0x5A;

// High-entropy 5-byte RF address (avoids 0x00/0xFF/0xAA/0x55 preamble aliasing)
static constexpr uint8_t  RF_PIPE_ADDR[5]        = { 0xE7, 0xD3, 0xF0, 0x35, 0xC9 };
static constexpr uint8_t  RF_DEFAULT_CHANNEL     = 76;    // 2476 MHz (ISM legal, above Wi-Fi Ch 11)
static constexpr uint8_t  RF_MIN_LEGAL_CHANNEL   = 0;     // 2400 MHz
static constexpr uint8_t  RF_MAX_LEGAL_CHANNEL   = 83;    // 2483 MHz

// Timing & Safety Constants
static constexpr uint32_t UPLINK_PERIOD_MS       = 20;    // 50 Hz control loop
static constexpr uint32_t FAILSAFE_TIMEOUT_MS    = 500;   // 25 missed packets -> FAILSAFE
static constexpr uint16_t ARM_MAX_THROTTLE       = 50;    // Must be <= 5% throttle to arm

// nRF24L01+ Datasheet §7.4.2: At 250 kbps with 32-byte ACK payload (~1.45 ms on-air),
// ARD=7 (2000 us) gives clean margin so attempt #1 succeeds with zero spurious retries.
static constexpr uint8_t  RF_RETRY_DELAY_ARD     = 7;     // (7+1)*250 us = 2000 us
static constexpr uint8_t  RF_RETRY_COUNT_ARC     = 3;     // Up to 3 hardware retries per frame

// ============================================================================
// Enumerations
// ============================================================================
enum FlightMode : uint8_t {
    MODE_DISARMED  = 0,
    MODE_MANUAL    = 1,
    MODE_STABILIZE = 2,
    MODE_FBW       = 3,   // Fly-By-Wire
    MODE_RTH       = 4,   // Return-To-Home
    MODE_FAILSAFE  = 0xFF // Active only on Drone when link is lost
};

enum UplinkFlags : uint8_t {
    UL_FLAG_ARM_REQ       = (1u << 0),
    UL_FLAG_FAILSAFE_TEST = (1u << 1),
    UL_FLAG_REQ_ACTUATORS = (1u << 2),
    UL_FLAG_CALIB_REQ     = (1u << 3)
};

enum CommandId : uint8_t {
    CMD_NONE          = 0,
    CMD_SET_PA_LEVEL  = 1, // param: 0=MIN, 1=LOW, 2=HIGH, 3=MAX
    CMD_PING_ECHO     = 2, // param: arbitrary int16 token echoed in Page 2
    CMD_RESET_STATS   = 3, // param: 0
    CMD_SET_HOME      = 4, // param: 0
    CMD_CALIB_SENSORS = 5  // param: 0
};

enum CmdStatus : uint8_t {
    CMD_STATUS_OK       = 0,
    CMD_STATUS_REJECTED = 1,
    CMD_STATUS_INVALID  = 2
};

enum TelemPage : uint8_t {
    TELEM_PAGE_FLIGHT    = 0, // Attitude, airspeed, altitude, battery, LQI, mode
    TELEM_PAGE_NAV       = 1, // GPS, vario, temp, link counters, radio config
    TELEM_PAGE_ACTUATORS = 2  // Applied control surface feedback & ping echo
};

enum StatusFlags : uint16_t {
    ST_ARMED            = (1u << 0),
    ST_FAILSAFE         = (1u << 1),
    ST_RADIO_OK         = (1u << 2),
    ST_SIM_SENSORS      = (1u << 3), // 1 = synthetic placeholder telemetry; 0 = live sensors
    ST_THROTTLE_LOCKED  = (1u << 4), // Arm rejected because throttle was too high
    ST_GPS_LOCK         = (1u << 5),
    ST_IMU_OK           = (1u << 6),
    ST_BARO_OK          = (1u << 7)
};

// ============================================================================
// Packed Binary Packets (Exactly 32 Bytes Each)
// ============================================================================
#pragma pack(push, 1)

struct UplinkFrame {
    uint8_t  magic;        // 0xA5
    uint8_t  ver_type;     // High nibble: PROTOCOL_VERSION, Low nibble: frame type (0 = RC)
    uint16_t seq;          // Monotonic sequence number

    // Fixed-wing control surface commands
    int16_t  roll;         // -1000 .. +1000 (Ailerons: negative=left, positive=right)
    int16_t  pitch;        // -1000 .. +1000 (Elevator: negative=nose down, positive=nose up)
    int16_t  yaw;          // -1000 .. +1000 (Rudder: negative=left, positive=right)
    uint16_t throttle;     //     0 ..  1000 (Motor ESC)
    uint16_t flaps;        //     0 ..  1000 (Flap deflection)
    int16_t  aux1;         // -1000 .. +1000 (Aux 1 / Trim / Gear)
    int16_t  aux2;         // -1000 .. +1000 (Aux 2 / Gimbal / Payload)

    // Mode, flags & reliable command channel
    uint8_t  flight_mode;  // FlightMode
    uint8_t  flags;        // UplinkFlags bitmask
    uint8_t  cmd_id;       // CommandId
    uint8_t  cmd_seq;      // Increments on new command (deduplicates retries)
    int16_t  cmd_param;    // Command argument

    uint32_t gcs_time_ms;  // GCS millisecond clock
    uint16_t reserved;     // Future use (0)
    uint16_t crc16;        // CRC-16/CCITT-FALSE over bytes [0..29]
};

struct TelemFlightPayload {
    int16_t  roll_cdeg;      // Roll angle in 0.01 deg
    int16_t  pitch_cdeg;     // Pitch angle in 0.01 deg
    int16_t  yaw_cdeg;       // Heading / Yaw in 0.01 deg
    uint16_t airspeed_cms;   // Airspeed in cm/s
    int32_t  altitude_cm;    // Relative altitude in cm
    uint16_t vbat_mv;        // Battery voltage in mV
    uint16_t current_ca;     // Current draw in 0.01 A
    uint8_t  rx_lqi;         // Link Quality Indicator (0..100%)
    uint8_t  flight_mode;    // Active FlightMode (or MODE_FAILSAFE)
    uint16_t status_flags;   // StatusFlags bitmask
    uint16_t uptime_s;       // FC uptime in seconds
    uint16_t loop_hz;        // FC control loop rate in Hz
};

struct TelemNavPayload {
    int32_t  lat_e7;           // Latitude * 1e7
    int32_t  lon_e7;           // Longitude * 1e7
    uint16_t groundspeed_cms;  // Ground speed in cm/s
    int16_t  vario_cms;        // Vertical speed in cm/s
    int16_t  temp_cdeg;        // Temperature in 0.01 C
    uint8_t  gps_sats;         // Satellite count
    uint8_t  gps_fix;          // 0=none, 2=2D, 3=3D
    uint16_t rx_ok_count;      // Total valid uplink frames received (wraps)
    uint16_t rx_err_count;     // Total invalid/CRC-failed frames received
    uint16_t failsafe_count;   // Number of failsafe entries since boot
    uint8_t  pa_level;         // Current RF PA level (0..3)
    uint8_t  rf_channel;       // Current RF channel (0..83)
};

struct TelemActuatorPayload {
    int16_t  applied_roll;      // Applied roll (-1000..+1000)
    int16_t  applied_pitch;     // Applied pitch (-1000..+1000)
    int16_t  applied_yaw;       // Applied yaw (-1000..+1000)
    uint16_t applied_throttle;  // Applied throttle (0..1000)
    uint16_t applied_flaps;     // Applied flaps (0..1000)
    int16_t  applied_aux1;      // Applied aux1 (-1000..+1000)
    int16_t  applied_aux2;      // Applied aux2 (-1000..+1000)
    int16_t  last_cmd_echo;     // Echoed cmd_param (e.g., PING token)
    uint32_t fc_time_ms;        // FC millis()
    uint32_t last_rx_age_ms;    // ms since last valid uplink
};

struct DownlinkFrame {
    uint8_t  magic;            // 0x5A
    uint8_t  ver_page;         // High nibble: PROTOCOL_VERSION, Low nibble: TelemPage
    uint16_t ack_seq;          // Last valid UplinkFrame.seq received by FC
    uint8_t  last_cmd_seq;     // Last processed cmd_seq
    uint8_t  last_cmd_status;  // CmdStatus

    union {
        TelemFlightPayload   flight;
        TelemNavPayload      nav;
        TelemActuatorPayload actuators;
        uint8_t              raw[24];
    } payload;

    uint16_t crc16;            // CRC-16/CCITT-FALSE over bytes [0..29]
};

#pragma pack(pop)

// Compile-time size verification (nRF24L01+ hardware max payload = 32 bytes)
static_assert(sizeof(UplinkFrame) == 32,          "UplinkFrame must be exactly 32 bytes");
static_assert(sizeof(DownlinkFrame) == 32,        "DownlinkFrame must be exactly 32 bytes");
static_assert(sizeof(TelemFlightPayload) == 24,   "TelemFlightPayload must be 24 bytes");
static_assert(sizeof(TelemNavPayload) == 24,      "TelemNavPayload must be 24 bytes");
static_assert(sizeof(TelemActuatorPayload) == 24, "TelemActuatorPayload must be 24 bytes");

// ============================================================================
// CRC-16/CCITT-FALSE (Poly 0x1021, Init 0xFFFF)
// ============================================================================
inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

inline uint8_t makeVerNibble(uint8_t lowNibble) {
    return static_cast<uint8_t>(((PROTOCOL_VERSION & 0x0F) << 4) | (lowNibble & 0x0F));
}

inline uint8_t getVersion(uint8_t verField) {
    return static_cast<uint8_t>((verField >> 4) & 0x0F);
}

inline uint8_t getLowNibble(uint8_t verField) {
    return static_cast<uint8_t>(verField & 0x0F);
}

inline void finalizeUplink(UplinkFrame& f) {
    f.magic    = UPLINK_MAGIC;
    f.ver_type = makeVerNibble(0);
    f.crc16    = crc16_ccitt(reinterpret_cast<const uint8_t*>(&f), sizeof(UplinkFrame) - 2);
}

inline bool validateUplink(const UplinkFrame& f) {
    if (f.magic != UPLINK_MAGIC) return false;
    if (getVersion(f.ver_type) != PROTOCOL_VERSION) return false;
    uint16_t expected = crc16_ccitt(reinterpret_cast<const uint8_t*>(&f), sizeof(UplinkFrame) - 2);
    return f.crc16 == expected;
}

inline void finalizeDownlink(DownlinkFrame& f, TelemPage page) {
    f.magic    = DOWNLINK_MAGIC;
    f.ver_page = makeVerNibble(static_cast<uint8_t>(page));
    f.crc16    = crc16_ccitt(reinterpret_cast<const uint8_t*>(&f), sizeof(DownlinkFrame) - 2);
}

inline bool validateDownlink(const DownlinkFrame& f) {
    if (f.magic != DOWNLINK_MAGIC) return false;
    if (getVersion(f.ver_page) != PROTOCOL_VERSION) return false;
    uint16_t expected = crc16_ccitt(reinterpret_cast<const uint8_t*>(&f), sizeof(DownlinkFrame) - 2);
    return f.crc16 == expected;
}

inline int16_t clampS1000(int32_t v) {
    if (v < -1000) return -1000;
    if (v >  1000) return  1000;
    return static_cast<int16_t>(v);
}

inline uint16_t clampU1000(int32_t v) {
    if (v < 0)    return 0;
    if (v > 1000) return 1000;
    return static_cast<uint16_t>(v);
}

inline const char* flightModeName(uint8_t mode) {
    switch (mode) {
        case MODE_DISARMED:  return "DISARMED";
        case MODE_MANUAL:    return "MANUAL";
        case MODE_STABILIZE: return "STABILIZE";
        case MODE_FBW:       return "FBW";
        case MODE_RTH:       return "RTH";
        case MODE_FAILSAFE:  return "FAILSAFE";
        default:             return "UNKNOWN";
    }
}

inline const char* paLevelName(uint8_t level) {
    switch (level) {
        case 0: return "MIN";
        case 1: return "LOW";
        case 2: return "HIGH";
        case 3: return "MAX";
        default: return "?";
    }
}

} // namespace AeroLink
