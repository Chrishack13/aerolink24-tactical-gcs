#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <drone_protocol.h>

using namespace AeroLink;

// ============================================================================
// ESP32-S3-WROOM-1-N16R8 CAM Pin Mapping (Hardware FSPI / SPI2)
// ============================================================================
static constexpr uint8_t PIN_SPI_SCK  = 12;
static constexpr uint8_t PIN_SPI_MISO = 13;
static constexpr uint8_t PIN_SPI_MOSI = 11;
static constexpr uint8_t PIN_RF_CSN   = 10;
static constexpr uint8_t PIN_RF_CE    = 14;
static constexpr uint8_t PIN_RF_IRQ   = 21; // Optional IRQ input

static constexpr uint32_t RF_SPI_HZ   = 4000000; // 4 MHz: rock-solid on jumper wires

// ============================================================================
// Radio & State
// ============================================================================
RF24 radio(PIN_RF_CE, PIN_RF_CSN, RF_SPI_HZ);

static bool     g_radioOk        = false;
static uint8_t  g_paLevel        = RF24_PA_LOW; // Bench-safe default for PA+LNA
static uint8_t  g_rfChannel      = RF_DEFAULT_CHANNEL;
static uint16_t g_txSeq          = 0;

// Commanded fixed-wing control inputs
struct ControlInputs {
    int16_t  roll        = 0;
    int16_t  pitch       = 0;
    int16_t  yaw         = 0;
    uint16_t throttle    = 0;
    uint16_t flaps       = 0;
    int16_t  aux1        = 0;
    int16_t  aux2        = 0;
    uint8_t  flight_mode = MODE_DISARMED;
    bool     arm_req     = false;
    bool     req_act     = false;
};
static ControlInputs g_cmd;

// Reliable command state
static uint8_t  g_cmdId          = CMD_NONE;
static uint8_t  g_cmdSeq         = 0;
static int16_t  g_cmdParam       = 0;
static bool     g_cmdPending     = false;
static uint32_t g_cmdSentAtMs    = 0;
static uint8_t  g_pendingLocalPa = RF24_PA_LOW;
static bool     g_applyLocalPa   = false;

// Latest received telemetry from Drone FC
static TelemFlightPayload   g_telemFlight    = {};
static TelemNavPayload      g_telemNav       = {};
static TelemActuatorPayload g_telemAct       = {};
static bool                 g_hasFlight      = false;
static bool                 g_hasNav         = false;
static bool                 g_hasAct         = false;
static uint16_t             g_lastAckSeq     = 0;
static uint8_t              g_lastCmdAckSeq  = 0;
static uint8_t              g_lastCmdStatus  = 0;
static uint32_t             g_lastRxMs       = 0;

// Link statistics (50-packet sliding window = 1 second @ 50 Hz)
static constexpr uint8_t LQI_WIN = 50;
static uint8_t  g_lqiRing[LQI_WIN] = {0};
static uint8_t  g_lqiIdx           = 0;
static uint8_t  g_lqiHits          = 0;
static uint32_t g_txTotal          = 0;
static uint32_t g_ackHwOk          = 0;
static uint32_t g_ackTelemOk       = 0;
static uint32_t g_ackCrcErr        = 0;
static uint32_t g_lastRttUs        = 0;
static uint32_t g_avgRttUs         = 0;

// Telemetry output mode
static bool     g_jsonStream       = false;
static bool     g_humanStream      = true;
static uint32_t g_lastLogMs        = 0;
static uint32_t g_lastTxMs         = 0;
static uint32_t g_lastHealthMs     = 0;

// Automated surface sweep state
struct SweepState {
    bool     active    = false;
    uint8_t  step      = 0;
    uint32_t stepAtMs  = 0;
};
static SweepState g_sweep;

// Serial input buffer
static char   g_rxLine[160];
static size_t g_rxPos = 0;

// ============================================================================
// Radio Setup & Helpers
// ============================================================================
static rf24_pa_dbm_e toRf24Pa(uint8_t lvl) {
    switch (lvl) {
        case 0: return RF24_PA_MIN;
        case 1: return RF24_PA_LOW;
        case 2: return RF24_PA_HIGH;
        default: return RF24_PA_MAX;
    }
}

static bool initRadio() {
    if (!radio.begin(&SPI, PIN_RF_CE, PIN_RF_CSN)) {
        g_radioOk = false;
        return false;
    }

    radio.setAddressWidth(5);
    radio.setChannel(g_rfChannel);
    radio.setDataRate(RF24_250KBPS);
    radio.setCRCLength(RF24_CRC_16);
    radio.setPALevel(toRf24Pa(g_paLevel));
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    radio.setRetries(RF_RETRY_DELAY_ARD, RF_RETRY_COUNT_ARC);

    radio.openWritingPipe(RF_PIPE_ADDR);
    radio.stopListening();
    radio.flush_tx();
    radio.flush_rx();

    g_radioOk = radio.isChipConnected();
    return g_radioOk;
}

static void recordLqiSample(bool ok) {
    g_lqiHits -= g_lqiRing[g_lqiIdx];
    g_lqiRing[g_lqiIdx] = ok ? 1 : 0;
    g_lqiHits += g_lqiRing[g_lqiIdx];
    g_lqiIdx = (g_lqiIdx + 1) % LQI_WIN;
}

static uint8_t currentLqiPct() {
    return static_cast<uint8_t>((g_lqiHits * 100u) / LQI_WIN);
}

static void queueCommand(CommandId id, int16_t param) {
    g_cmdId       = static_cast<uint8_t>(id);
    g_cmdSeq      = static_cast<uint8_t>(g_cmdSeq + 1);
    if (g_cmdSeq == 0) g_cmdSeq = 1;
    g_cmdParam    = param;
    g_cmdPending  = true;
    g_cmdSentAtMs = millis();
}

// ============================================================================
// 2.4 GHz ISM Channel Scanner
// ============================================================================
static void runChannelScan() {
    Serial.println(F("[GCS] Scanning 2.4 GHz ISM channels 0..83 (2400..2483 MHz)..."));
    radio.stopListening();
    radio.setAutoAck(false);

    uint8_t hits[RF_MAX_LEGAL_CHANNEL + 1] = {0};
    constexpr uint8_t SAMPLES = 40;

    for (uint8_t s = 0; s < SAMPLES; ++s) {
        for (uint8_t ch = RF_MIN_LEGAL_CHANNEL; ch <= RF_MAX_LEGAL_CHANNEL; ++ch) {
            radio.setChannel(ch);
            radio.startListening();
            delayMicroseconds(180);
            radio.stopListening();
            if (radio.testCarrier() || radio.testRPD()) {
                hits[ch]++;
            }
        }
    }

    Serial.println(F("CH  MHz  Hits (out of 40)"));
    uint8_t bestCh = g_rfChannel;
    uint8_t bestHits = 255;
    for (uint8_t ch = RF_MIN_LEGAL_CHANNEL; ch <= RF_MAX_LEGAL_CHANNEL; ++ch) {
        if (hits[ch] < bestHits) {
            bestHits = hits[ch];
            bestCh = ch;
        }
        if (hits[ch] > 0 || ch == g_rfChannel || ch == 76) {
            Serial.printf("%2u  %4u  %2u%s\n", ch, 2400u + ch, hits[ch],
                          (ch == g_rfChannel) ? "  <-- ACTIVE" : "");
        }
    }
    Serial.printf("[GCS] Quietest channel detected: CH %u (%u MHz, %u hits). Restoring CH %u.\n",
                  bestCh, 2400u + bestCh, bestHits, g_rfChannel);

    initRadio();
}

// ============================================================================
// Automated Fixed-Wing Surface Sweep Test
// ============================================================================
static void updateSweep() {
    if (!g_sweep.active) return;

    uint32_t now = millis();
    if (now - g_sweep.stepAtMs < 600) return;

    g_sweep.stepAtMs = now;
    g_cmd.req_act = true;

    switch (g_sweep.step) {
        case 0:
            g_cmd.roll = 500; g_cmd.pitch = 0; g_cmd.yaw = 0; g_cmd.flaps = 0;
            Serial.println(F("[SWEEP] Step 1/5: Roll RIGHT (+500)"));
            break;
        case 1:
            g_cmd.roll = -500; g_cmd.pitch = 350; g_cmd.yaw = 0; g_cmd.flaps = 0;
            Serial.println(F("[SWEEP] Step 2/5: Roll LEFT (-500), Pitch UP (+350)"));
            break;
        case 2:
            g_cmd.roll = 0; g_cmd.pitch = -350; g_cmd.yaw = 400; g_cmd.flaps = 500;
            Serial.println(F("[SWEEP] Step 3/5: Pitch DOWN (-350), Yaw RIGHT (+400), Flaps 50% (500)"));
            break;
        case 3:
            g_cmd.roll = 250; g_cmd.pitch = 150; g_cmd.yaw = -400; g_cmd.flaps = 1000;
            Serial.println(F("[SWEEP] Step 4/5: Combined + Flaps FULL (1000)"));
            break;
        case 4:
            g_cmd.roll = 0; g_cmd.pitch = 0; g_cmd.yaw = 0; g_cmd.flaps = 0; g_cmd.throttle = 0;
            g_cmd.req_act = false;
            g_sweep.active = false;
            Serial.println(F("[SWEEP] Step 5/5: Centered all surfaces. Sweep complete."));
            return;
    }
    g_sweep.step++;
}

// ============================================================================
// 50 Hz Uplink TX & Downlink ACK Telemetry RX
// ============================================================================
static void sendUplinkFrame() {
    if (!g_radioOk) return;

    UplinkFrame ul = {};
    ul.seq         = ++g_txSeq;
    ul.roll        = g_cmd.roll;
    ul.pitch       = g_cmd.pitch;
    ul.yaw         = g_cmd.yaw;
    ul.throttle    = g_cmd.throttle;
    ul.flaps       = g_cmd.flaps;
    ul.aux1        = g_cmd.aux1;
    ul.aux2        = g_cmd.aux2;
    ul.flight_mode = g_cmd.flight_mode;
    ul.flags       = (g_cmd.arm_req ? UL_FLAG_ARM_REQ : 0)
                   | (g_cmd.req_act ? UL_FLAG_REQ_ACTUATORS : 0);
    ul.cmd_id      = g_cmdPending ? g_cmdId : CMD_NONE;
    ul.cmd_seq     = g_cmdSeq;
    ul.cmd_param   = g_cmdParam;
    ul.gcs_time_ms = millis();
    ul.reserved    = 0;
    finalizeUplink(ul);

    g_txTotal++;
    uint32_t t0 = micros();
    bool acked = radio.write(&ul, sizeof(ul));
    g_lastRttUs = micros() - t0;

    if (acked) {
        g_ackHwOk++;
        if (g_avgRttUs == 0) g_avgRttUs = g_lastRttUs;
        else g_avgRttUs = (g_avgRttUs * 7u + g_lastRttUs) / 8u;

        bool validTelem = false;
        while (radio.isAckPayloadAvailable()) {
            uint8_t len = radio.getDynamicPayloadSize();
            if (len == sizeof(DownlinkFrame)) {
                DownlinkFrame dl = {};
                radio.read(&dl, sizeof(dl));
                if (validateDownlink(dl)) {
                    validTelem = true;
                    g_ackTelemOk++;
                    g_lastRxMs      = millis();
                    g_lastAckSeq    = dl.ack_seq;
                    g_lastCmdAckSeq = dl.last_cmd_seq;
                    g_lastCmdStatus = dl.last_cmd_status;

                    uint8_t page = getLowNibble(dl.ver_page);
                    if (page == TELEM_PAGE_FLIGHT) {
                        g_telemFlight = dl.payload.flight;
                        g_hasFlight   = true;
                    } else if (page == TELEM_PAGE_NAV) {
                        g_telemNav = dl.payload.nav;
                        g_hasNav   = true;
                    } else if (page == TELEM_PAGE_ACTUATORS) {
                        g_telemAct = dl.payload.actuators;
                        g_hasAct   = true;
                    }

                    // Check if pending command was acknowledged by Drone
                    if (g_cmdPending && dl.last_cmd_seq == g_cmdSeq) {
                        g_cmdPending = false;
                        Serial.printf("[GCS] CMD %u (seq=%u, param=%d) ACKED by FC (status=%u)\n",
                                      g_cmdId, g_cmdSeq, g_cmdParam, dl.last_cmd_status);
                        if (g_applyLocalPa) {
                            g_paLevel = g_pendingLocalPa;
                            radio.setPALevel(toRf24Pa(g_paLevel));
                            g_applyLocalPa = false;
                            Serial.printf("[GCS] Local PA level set to %s\n", paLevelName(g_paLevel));
                        }
                    }
                } else {
                    g_ackCrcErr++;
                }
            } else {
                // Drain unexpected payload size
                uint8_t junk[32];
                radio.read(junk, len > 32 ? 32 : len);
                g_ackCrcErr++;
            }
        }
        recordLqiSample(validTelem);
    } else {
        recordLqiSample(false);
    }

    // Command retry timeout (1.5 s)
    if (g_cmdPending && (millis() - g_cmdSentAtMs > 1500)) {
        Serial.printf("[GCS] CMD %u (seq=%u) timed out without FC ack\n", g_cmdId, g_cmdSeq);
        g_cmdPending = false;
        if (g_applyLocalPa) {
            g_paLevel = g_pendingLocalPa;
            radio.setPALevel(toRf24Pa(g_paLevel));
            g_applyLocalPa = false;
            Serial.printf("[GCS] Applied local PA level %s anyway\n", paLevelName(g_paLevel));
        }
    }
}

// ============================================================================
// Telemetry Reporting (Human & JSON)
// ============================================================================
static void printJsonTelemetry() {
    bool linked = (g_lastRxMs > 0) && ((millis() - g_lastRxMs) < FAILSAFE_TIMEOUT_MS);
    Serial.printf(
        "{\"role\":\"GCS\",\"radio_ok\":%u,\"linked\":%u,\"lqi\":%u,\"fc_lqi\":%u,"
        "\"rtt_us\":%lu,\"tx\":%lu,\"hw_ack\":%lu,\"ack\":%lu,\"crc_err\":%lu,\"ch\":%u,\"pa\":\"%s\","
        "\"cmd\":{\"r\":%d,\"p\":%d,\"y\":%d,\"t\":%u,\"f\":%u,\"mode\":\"%s\",\"arm\":%u},"
        "\"fc\":{\"mode\":\"%s\",\"armed\":%u,\"fs\":%u,\"sim\":%u,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
        "\"ias\":%.2f,\"alt\":%.2f,\"vbat\":%.2f,\"cur\":%.2f,\"vario\":%.2f,\"temp\":%.2f,"
        "\"lat\":%.7f,\"lon\":%.7f,\"gs\":%.2f,\"sats\":%u,\"fix\":%u,"
        "\"rx_ok\":%u,\"rx_err\":%u,\"fs_cnt\":%u,\"fc_pa\":\"%s\",\"uptime\":%u,"
        "\"loop_hz\":%u,\"ack_seq\":%u,"
        "\"app_r\":%d,\"app_p\":%d,\"app_y\":%d,\"app_t\":%u,\"app_f\":%u,\"ping_echo\":%d}}\n",
        g_radioOk ? 1 : 0,
        linked ? 1 : 0,
        currentLqiPct(),
        g_hasFlight ? g_telemFlight.rx_lqi : 0,
        static_cast<unsigned long>(g_avgRttUs),
        static_cast<unsigned long>(g_txTotal),
        static_cast<unsigned long>(g_ackHwOk),
        static_cast<unsigned long>(g_ackTelemOk),
        static_cast<unsigned long>(g_ackCrcErr),
        g_rfChannel,
        paLevelName(g_paLevel),
        g_cmd.roll, g_cmd.pitch, g_cmd.yaw, g_cmd.throttle, g_cmd.flaps,
        flightModeName(g_cmd.flight_mode), g_cmd.arm_req ? 1 : 0,
        g_hasFlight ? flightModeName(g_telemFlight.flight_mode) : "NONE",
        (g_hasFlight && (g_telemFlight.status_flags & ST_ARMED)) ? 1 : 0,
        (g_hasFlight && (g_telemFlight.status_flags & ST_FAILSAFE)) ? 1 : 0,
        (g_hasFlight && (g_telemFlight.status_flags & ST_SIM_SENSORS)) ? 1 : 0,
        g_hasFlight ? (g_telemFlight.roll_cdeg / 100.0f) : 0.0f,
        g_hasFlight ? (g_telemFlight.pitch_cdeg / 100.0f) : 0.0f,
        g_hasFlight ? (g_telemFlight.yaw_cdeg / 100.0f) : 0.0f,
        g_hasFlight ? (g_telemFlight.airspeed_cms / 100.0f) : 0.0f,
        g_hasFlight ? (g_telemFlight.altitude_cm / 100.0f) : 0.0f,
        g_hasFlight ? (g_telemFlight.vbat_mv / 1000.0f) : 0.0f,
        g_hasFlight ? (g_telemFlight.current_ca / 100.0f) : 0.0f,
        g_hasNav ? (g_telemNav.vario_cms / 100.0f) : 0.0f,
        g_hasNav ? (g_telemNav.temp_cdeg / 100.0f) : 0.0f,
        g_hasNav ? (g_telemNav.lat_e7 / 1e7) : 37.9838100,
        g_hasNav ? (g_telemNav.lon_e7 / 1e7) : 23.7275390,
        g_hasNav ? (g_telemNav.groundspeed_cms / 100.0f) : 0.0f,
        g_hasNav ? g_telemNav.gps_sats : 0,
        g_hasNav ? g_telemNav.gps_fix : 0,
        g_hasNav ? g_telemNav.rx_ok_count : 0,
        g_hasNav ? g_telemNav.rx_err_count : 0,
        g_hasNav ? g_telemNav.failsafe_count : 0,
        g_hasNav ? paLevelName(g_telemNav.pa_level) : "LOW",
        g_hasFlight ? g_telemFlight.uptime_s : 0,
        g_hasFlight ? g_telemFlight.loop_hz : 0,
        g_lastAckSeq,
        g_hasAct ? g_telemAct.applied_roll : 0,
        g_hasAct ? g_telemAct.applied_pitch : 0,
        g_hasAct ? g_telemAct.applied_yaw : 0,
        g_hasAct ? g_telemAct.applied_throttle : 0,
        g_hasAct ? g_telemAct.applied_flaps : 0,
        g_hasAct ? g_telemAct.last_cmd_echo : 0
    );
}

static void printStatus() {
    bool linked = (g_lastRxMs > 0) && ((millis() - g_lastRxMs) < FAILSAFE_TIMEOUT_MS);
    Serial.println(F("==================== AEROLINK-24 GCS STATUS ===================="));
    Serial.printf("Radio HW : %s | CH %u (%u MHz) | PA: %s | 250 kbps | CRC-16\n",
                  g_radioOk ? "OK" : "NOT DETECTED", g_rfChannel, 2400u + g_rfChannel, paLevelName(g_paLevel));
    Serial.printf("RF Link  : %s | GCS LQI: %u%% | FC LQI: %u%% | RTT: %lu us\n",
                  linked ? "CONNECTED" : "NO LINK",
                  currentLqiPct(),
                  g_hasFlight ? g_telemFlight.rx_lqi : 0,
                  static_cast<unsigned long>(g_avgRttUs));
    Serial.printf("Counters : TX=%lu | HW_ACK=%lu | TELEM_OK=%lu | CRC_ERR=%lu\n",
                  static_cast<unsigned long>(g_txTotal),
                  static_cast<unsigned long>(g_ackHwOk),
                  static_cast<unsigned long>(g_ackTelemOk),
                  static_cast<unsigned long>(g_ackCrcErr));
    Serial.printf("Uplink   : R=%d P=%d Y=%d T=%u FLAP=%u | Mode=%s | ArmReq=%u\n",
                  g_cmd.roll, g_cmd.pitch, g_cmd.yaw, g_cmd.throttle, g_cmd.flaps,
                  flightModeName(g_cmd.flight_mode), g_cmd.arm_req ? 1 : 0);
    if (g_hasFlight) {
        Serial.printf("FC Flight: Mode=%s | Armed=%u | Failsafe=%u | SimSensors=%u | Loop=%u Hz\n",
                      flightModeName(g_telemFlight.flight_mode),
                      (g_telemFlight.status_flags & ST_ARMED) ? 1 : 0,
                      (g_telemFlight.status_flags & ST_FAILSAFE) ? 1 : 0,
                      (g_telemFlight.status_flags & ST_SIM_SENSORS) ? 1 : 0,
                      g_telemFlight.loop_hz);
        Serial.printf("FC Attit : Roll=%.2f deg | Pitch=%.2f deg | Yaw=%.2f deg | IAS=%.1f m/s | Alt=%.1f m | Vbat=%.2f V\n",
                      g_telemFlight.roll_cdeg / 100.0f,
                      g_telemFlight.pitch_cdeg / 100.0f,
                      g_telemFlight.yaw_cdeg / 100.0f,
                      g_telemFlight.airspeed_cms / 100.0f,
                      g_telemFlight.altitude_cm / 100.0f,
                      g_telemFlight.vbat_mv / 1000.0f);
    }
    if (g_hasAct) {
        Serial.printf("FC Echo  : Applied R=%d P=%d Y=%d T=%u FLAP=%u | PingEcho=%d | FcMs=%lu\n",
                      g_telemAct.applied_roll, g_telemAct.applied_pitch, g_telemAct.applied_yaw,
                      g_telemAct.applied_throttle, g_telemAct.applied_flaps,
                      g_telemAct.last_cmd_echo, static_cast<unsigned long>(g_telemAct.fc_time_ms));
    }
    if (g_hasNav) {
        Serial.printf("FC Diag  : RxOK=%u | RxErr=%u | Failsafes=%u | FcPA=%s | Temp=%.1f C\n",
                      g_telemNav.rx_ok_count, g_telemNav.rx_err_count, g_telemNav.failsafe_count,
                      paLevelName(g_telemNav.pa_level), g_telemNav.temp_cdeg / 100.0f);
    }
    Serial.println(F("================================================================"));
}

static void printHelp() {
    Serial.println(F("AeroLink-24 GCS Commands:"));
    Serial.println(F("  SET <r> <p> <y> <t> <f> [a1] [a2]  Set surfaces (r/p/y:-1000..1000, t/f:0..1000)"));
    Serial.println(F("  CENTER                             Neutralize all surfaces & throttle=0"));
    Serial.println(F("  ARM / DISARM                       Arm (requires throttle<=50) or Disarm"));
    Serial.println(F("  MODE <0..4>                        0=DISARMED 1=MANUAL 2=STABILIZE 3=FBW 4=RTH"));
    Serial.println(F("  PA <0..3>                          Set PA level (0=MIN 1=LOW 2=HIGH 3=MAX) on both"));
    Serial.println(F("  PING <int>                         Send ping token over RF and verify echo"));
    Serial.println(F("  SWEEP                              Run automated fixed-wing surface sweep test"));
    Serial.println(F("  SCAN                               Scan 2.4 GHz ISM channels 0..83"));
    Serial.println(F("  STATUS                             Print detailed GCS + Drone status"));
    Serial.println(F("  JSON on|off                        Toggle 5 Hz JSON telemetry stream"));
    Serial.println(F("  STREAM on|off                      Toggle 1 Hz human status line"));
    Serial.println(F("  RADIO                              Dump nRF24L01+ hardware registers"));
    Serial.println(F("  RESETSTATS                         Reset counters on GCS and Drone"));
}

// ============================================================================
// Serial Command Parser
// ============================================================================
static void runHardwareDiag() {
    Serial.println(F("========== ESP32-S3 nRF24 LOW-LEVEL SPI DIAGNOSTIC =========="));
    SPI.end();

    const uint8_t pins[] = { PIN_RF_CSN, PIN_SPI_MOSI, PIN_SPI_SCK, PIN_SPI_MISO, PIN_RF_CE, PIN_RF_IRQ };
    const char*   names[] = { "CSN(10)", "MOSI(11)", "SCK(12)", "MISO(13)", "CE(14)", "IRQ(21)" };
    Serial.println(F("1) Pin electrical test (PULLUP / PULLDOWN):"));
    for (int i = 0; i < 6; ++i) {
        pinMode(pins[i], INPUT_PULLUP);
        delayMicroseconds(100);
        int pu = digitalRead(pins[i]);
        pinMode(pins[i], INPUT_PULLDOWN);
        delayMicroseconds(100);
        int pd = digitalRead(pins[i]);
        Serial.printf("   %-9s: PU=%d PD=%d %s\n", names[i], pu, pd,
                      (pu == 0 && pd == 0) ? "<-- STUCK LOW!" :
                      (pu == 1 && pd == 1) ? "<-- PULLED HIGH" : "(OK/hi-Z)");
    }

    auto bitbangTest = [](const char* label, uint8_t sck, uint8_t mosi, uint8_t miso, uint8_t csn, uint8_t ce) {
        pinMode(ce, OUTPUT);   digitalWrite(ce, LOW);
        pinMode(csn, OUTPUT);  digitalWrite(csn, HIGH);
        pinMode(sck, OUTPUT);  digitalWrite(sck, LOW);
        pinMode(mosi, OUTPUT); digitalWrite(mosi, LOW);
        pinMode(miso, INPUT);
        delay(5);

        auto xfer = [&](uint8_t out) -> uint8_t {
            uint8_t in = 0;
            for (int b = 7; b >= 0; --b) {
                digitalWrite(mosi, (out >> b) & 1);
                delayMicroseconds(5);
                digitalWrite(sck, HIGH);
                delayMicroseconds(5);
                if (digitalRead(miso)) in |= (1u << b);
                digitalWrite(sck, LOW);
                delayMicroseconds(5);
            }
            return in;
        };

        // Read STATUS (NOP = 0xFF) & CONFIG (reg 0x00) & SETUP_AW (reg 0x03) & RX_ADDR_P0 (reg 0x0A, 5 bytes)
        digitalWrite(csn, LOW);  delayMicroseconds(5);
        uint8_t st1 = xfer(0x00); // R_REGISTER CONFIG
        uint8_t cfg = xfer(0xFF);
        digitalWrite(csn, HIGH); delayMicroseconds(20);

        digitalWrite(csn, LOW);  delayMicroseconds(5);
        (void)xfer(0x03); // R_REGISTER SETUP_AW
        uint8_t aw  = xfer(0xFF);
        digitalWrite(csn, HIGH); delayMicroseconds(20);

        uint8_t addr[5] = {0};
        digitalWrite(csn, LOW);  delayMicroseconds(5);
        (void)xfer(0x0A); // R_REGISTER RX_ADDR_P0
        for (int i = 0; i < 5; ++i) addr[i] = xfer(0xFF);
        digitalWrite(csn, HIGH);

        Serial.printf("   [%s] STATUS=0x%02X CONFIG=0x%02X AW=0x%02X RX_P0=%02X%02X%02X%02X%02X\n",
                      label, st1, cfg, aw, addr[0], addr[1], addr[2], addr[3], addr[4]);
    };

    Serial.println(F("2) Slow bit-bang SPI register probe (100 kHz):"));
    bitbangTest("NORMAL (MOSI=11 MISO=13)", PIN_SPI_SCK, PIN_SPI_MOSI, PIN_SPI_MISO, PIN_RF_CSN, PIN_RF_CE);
    bitbangTest("SWAPPED (MOSI=13 MISO=11)", PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_RF_CSN, PIN_RF_CE);

    Serial.println(F("3) Brute-force SPI permutation probe across {10,11,12,13,14,21}:"));
    const uint8_t cand[6] = { 10, 11, 12, 13, 14, 21 };
    int hits = 0;
    for (int iCsn = 0; iCsn < 6; ++iCsn) {
        for (int iSck = 0; iSck < 6; ++iSck) {
            if (iSck == iCsn) continue;
            for (int iMosi = 0; iMosi < 6; ++iMosi) {
                if (iMosi == iCsn || iMosi == iSck) continue;
                for (int iMiso = 0; iMiso < 6; ++iMiso) {
                    if (iMiso == iCsn || iMiso == iSck || iMiso == iMosi) continue;
                    // Quick bit-bang read of STATUS (0xFF NOP) and SETUP_AW (0x03) and RX_ADDR_P0 (0x0A)
                    uint8_t csn = cand[iCsn], sck = cand[iSck], mosi = cand[iMosi], miso = cand[iMiso];
                    for (int k = 0; k < 6; ++k) pinMode(cand[k], INPUT);
                    pinMode(csn, OUTPUT);  digitalWrite(csn, HIGH);
                    pinMode(sck, OUTPUT);  digitalWrite(sck, LOW);
                    pinMode(mosi, OUTPUT); digitalWrite(mosi, LOW);
                    pinMode(miso, INPUT);
                    delayMicroseconds(20);

                    auto xfer = [&](uint8_t out) -> uint8_t {
                        uint8_t in = 0;
                        for (int b = 7; b >= 0; --b) {
                            digitalWrite(mosi, (out >> b) & 1);
                            delayMicroseconds(2);
                            digitalWrite(sck, HIGH);
                            delayMicroseconds(2);
                            if (digitalRead(miso)) in |= (1u << b);
                            digitalWrite(sck, LOW);
                            delayMicroseconds(2);
                        }
                        return in;
                    };

                    digitalWrite(csn, LOW); delayMicroseconds(3);
                    uint8_t st = xfer(0x03); // R_REGISTER SETUP_AW
                    uint8_t aw = xfer(0xFF);
                    digitalWrite(csn, HIGH); delayMicroseconds(10);

                    if ((st == 0x0E || st == 0x00 || (st & 0x80) == 0) && (aw == 0x03) && (st != 0x00)) {
                        uint8_t addr[5] = {0};
                        digitalWrite(csn, LOW); delayMicroseconds(3);
                        (void)xfer(0x0A);
                        for (int i = 0; i < 5; ++i) addr[i] = xfer(0xFF);
                        digitalWrite(csn, HIGH);
                        Serial.printf("   >>> FOUND! CSN=%u SCK=%u MOSI=%u MISO=%u | ST=0x%02X AW=0x%02X P0=%02X%02X%02X%02X%02X\n",
                                      csn, sck, mosi, miso, st, aw, addr[0], addr[1], addr[2], addr[3], addr[4]);
                        hits++;
                    }
                }
            }
        }
    }
    if (hits == 0) {
        Serial.println(F("   No valid nRF24 SPI response found in any permutation of {10,11,12,13,14,21}."));
    }

    // Restore hardware SPI & re-init radio
    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);
    initRadio();
    Serial.printf("4) After HW SPI restore: isChipConnected=%d\n", radio.isChipConnected());
    Serial.println(F("============================================================="));
}

static void handleSerialCommand(char* line) {
    // Trim leading whitespace
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    // Upper-case command verb only
    char verb[24] = {0};
    size_t vi = 0;
    char* p = line;
    while (*p && *p != ' ' && *p != '\t' && vi < sizeof(verb) - 1) {
        verb[vi++] = static_cast<char>(toupper(static_cast<unsigned char>(*p++)));
    }
    while (*p == ' ' || *p == '\t') p++;

    if (strcmp(verb, "HELP") == 0) {
        printHelp();
    } else if (strcmp(verb, "STATUS") == 0) {
        printStatus();
    } else if (strcmp(verb, "DIAG") == 0) {
        runHardwareDiag();
    } else if (strcmp(verb, "RADIO") == 0) {
        Serial.printf("[GCS] isChipConnected=%d\n", radio.isChipConnected());
        radio.printPrettyDetails();
    } else if (strcmp(verb, "CENTER") == 0) {
        g_sweep.active = false;
        g_cmd.roll = g_cmd.pitch = g_cmd.yaw = g_cmd.aux1 = g_cmd.aux2 = 0;
        g_cmd.throttle = g_cmd.flaps = 0;
        Serial.println(F("[GCS] Surfaces centered, throttle=0"));
    } else if (strcmp(verb, "ARM") == 0) {
        g_cmd.arm_req = true;
        if (g_cmd.flight_mode == MODE_DISARMED) g_cmd.flight_mode = MODE_MANUAL;
        Serial.println(F("[GCS] ARM requested (FC enforces throttle <= 50 interlock)"));
    } else if (strcmp(verb, "DISARM") == 0) {
        g_cmd.arm_req = false;
        g_cmd.throttle = 0;
        g_cmd.flight_mode = MODE_DISARMED;
        Serial.println(F("[GCS] DISARM sent"));
    } else if (strcmp(verb, "MODE") == 0) {
        int m = atoi(p);
        if (m >= 0 && m <= 4) {
            g_cmd.flight_mode = static_cast<uint8_t>(m);
            if (m == MODE_DISARMED) g_cmd.arm_req = false;
            Serial.printf("[GCS] Flight mode set to %s\n", flightModeName(g_cmd.flight_mode));
        } else {
            Serial.println(F("[GCS] Invalid mode (use 0..4)"));
        }
    } else if (strcmp(verb, "SET") == 0) {
        int r = 0, pi = 0, y = 0, t = 0, f = 0, a1 = 0, a2 = 0;
        int n = sscanf(p, "%d %d %d %d %d %d %d", &r, &pi, &y, &t, &f, &a1, &a2);
        if (n >= 5) {
            g_sweep.active = false;
            g_cmd.roll     = clampS1000(r);
            g_cmd.pitch    = clampS1000(pi);
            g_cmd.yaw      = clampS1000(y);
            g_cmd.throttle = clampU1000(t);
            g_cmd.flaps    = clampU1000(f);
            if (n >= 6) g_cmd.aux1 = clampS1000(a1);
            if (n >= 7) g_cmd.aux2 = clampS1000(a2);
            g_cmd.req_act  = true;
            if (!g_jsonStream) {
                Serial.printf("[GCS] SET R=%d P=%d Y=%d T=%u F=%u\n",
                              g_cmd.roll, g_cmd.pitch, g_cmd.yaw, g_cmd.throttle, g_cmd.flaps);
            }
        } else {
            Serial.println(F("[GCS] Usage: SET <roll> <pitch> <yaw> <throttle> <flaps> [aux1] [aux2]"));
        }
    } else if (strcmp(verb, "PA") == 0) {
        int lvl = atoi(p);
        if (lvl >= 0 && lvl <= 3) {
            g_pendingLocalPa = static_cast<uint8_t>(lvl);
            g_applyLocalPa   = true;
            queueCommand(CMD_SET_PA_LEVEL, static_cast<int16_t>(lvl));
            Serial.printf("[GCS] Requesting PA=%s on FC & GCS...\n", paLevelName(lvl));
        } else {
            Serial.println(F("[GCS] Invalid PA level (use 0=MIN, 1=LOW, 2=HIGH, 3=MAX)"));
        }
    } else if (strcmp(verb, "PING") == 0) {
        int token = (*p != '\0') ? atoi(p) : static_cast<int>(millis() & 0x7FFF);
        g_cmd.req_act = true;
        queueCommand(CMD_PING_ECHO, static_cast<int16_t>(token));
        Serial.printf("[GCS] PING token=%d queued...\n", token);
    } else if (strcmp(verb, "SWEEP") == 0) {
        g_sweep.active   = true;
        g_sweep.step     = 0;
        g_sweep.stepAtMs = 0;
        Serial.println(F("[GCS] Starting automated fixed-wing surface sweep..."));
    } else if (strcmp(verb, "SCAN") == 0) {
        runChannelScan();
    } else if (strcmp(verb, "JSON") == 0) {
        if (strncasecmp(p, "on", 2) == 0 || *p == '1') {
            g_jsonStream  = true;
            g_humanStream = false;
            Serial.println(F("[GCS] JSON stream ON (5 Hz)"));
        } else {
            g_jsonStream  = false;
            g_humanStream = true;
            Serial.println(F("[GCS] JSON stream OFF"));
        }
    } else if (strcmp(verb, "STREAM") == 0) {
        g_humanStream = (strncasecmp(p, "on", 2) == 0 || *p == '1');
        Serial.printf("[GCS] Human stream %s\n", g_humanStream ? "ON" : "OFF");
    } else if (strcmp(verb, "RESETSTATS") == 0) {
        g_txTotal = g_ackHwOk = g_ackTelemOk = g_ackCrcErr = 0;
        memset(g_lqiRing, 0, sizeof(g_lqiRing));
        g_lqiHits = 0;
        queueCommand(CMD_RESET_STATS, 0);
        Serial.println(F("[GCS] Stats reset"));
    } else {
        Serial.printf("[GCS] Unknown command '%s'. Type HELP.\n", verb);
    }
}

static void pollSerial() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (g_rxPos > 0) {
                g_rxLine[g_rxPos] = '\0';
                handleSerialCommand(g_rxLine);
                g_rxPos = 0;
            }
        } else if (g_rxPos < sizeof(g_rxLine) - 1) {
            g_rxLine[g_rxPos++] = c;
        }
    }
}

// ============================================================================
// Arduino Entry Points
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(400);

    Serial.println();
    Serial.println(F("================================================================"));
    Serial.println(F("  AeroLink-24 Ground Control Station (ESP32-S3-N16R8)"));
    Serial.println(F("  Protocol v1 | 50 Hz PTX + HW ACK Telemetry | 250 kbps CRC-16"));
    Serial.println(F("================================================================"));

    pinMode(PIN_RF_IRQ, INPUT_PULLUP);
    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);

    if (initRadio()) {
        Serial.printf("[GCS] nRF24L01+ initialized OK on CH %u (%u MHz), PA=%s\n",
                      g_rfChannel, 2400u + g_rfChannel, paLevelName(g_paLevel));
    } else {
        Serial.println(F("[GCS] ERROR: nRF24L01+ NOT detected! Check 3.3V power & SPI wiring."));
    }
    Serial.println(F("[GCS] Type HELP for interactive commands."));
}

void loop() {
    pollSerial();
    updateSweep();

    uint32_t now = millis();

    // 50 Hz deterministic uplink transmission
    if (now - g_lastTxMs >= UPLINK_PERIOD_MS) {
        g_lastTxMs = now;
        sendUplinkFrame();
    }

    // Periodic radio watchdog (every 2 seconds)
    if (now - g_lastHealthMs >= 2000) {
        g_lastHealthMs = now;
        if (!radio.isChipConnected()) {
            g_radioOk = false;
            Serial.println(F("[GCS] WARN: Radio SPI lost — attempting re-init..."));
            if (initRadio()) {
                Serial.println(F("[GCS] Radio recovered OK!"));
            }
        }
    }

    // Periodic telemetry output (20 Hz JSON for smooth 3D HUD/PFD, 1 Hz human CLI)
    if (g_jsonStream && (now - g_lastLogMs >= 50)) {
        g_lastLogMs = now;
        printJsonTelemetry();
    } else if (g_humanStream && (now - g_lastLogMs >= 1000)) {
        g_lastLogMs = now;
        bool linked = (g_lastRxMs > 0) && ((now - g_lastRxMs) < FAILSAFE_TIMEOUT_MS);
        Serial.printf("[GCS] %s | LQI=%3u%% (FC=%3u%%) | RTT=%4luus | TX=%lu ACK=%lu | FC_Mode=%-9s | App(R=%d P=%d Y=%d T=%u F=%u) | Vbat=%.2fV\n",
                      linked ? "LINK_OK" : "NO_LINK",
                      currentLqiPct(),
                      g_hasFlight ? g_telemFlight.rx_lqi : 0,
                      static_cast<unsigned long>(g_avgRttUs),
                      static_cast<unsigned long>(g_txTotal),
                      static_cast<unsigned long>(g_ackTelemOk),
                      g_hasFlight ? flightModeName(g_telemFlight.flight_mode) : "NONE",
                      g_hasAct ? g_telemAct.applied_roll : 0,
                      g_hasAct ? g_telemAct.applied_pitch : 0,
                      g_hasAct ? g_telemAct.applied_yaw : 0,
                      g_hasAct ? g_telemAct.applied_throttle : 0,
                      g_hasAct ? g_telemAct.applied_flaps : 0,
                      g_hasFlight ? (g_telemFlight.vbat_mv / 1000.0f) : 0.0f);
    }
}
