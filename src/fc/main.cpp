#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <math.h>
#include <drone_protocol.h>

using namespace AeroLink;

// ============================================================================
// WeAct Studio STM32F446RET6 CoreBoard Pin Mapping (Hardware SPI1)
// ============================================================================
static constexpr uint8_t PIN_RF_CSN     = PA4;
static constexpr uint8_t PIN_RF_CE      = PB0;
static constexpr uint8_t PIN_RF_IRQ     = PB1;  // EXTI1 active-low IRQ (optional)
static constexpr uint8_t PIN_USER_LED   = PB2;  // WeAct F446 onboard blue LED (active HIGH)
static constexpr uint8_t PIN_USER_KEY   = PC13; // WeAct F446 onboard KEY button (active LOW)

static constexpr uint32_t RF_SPI_HZ     = 4000000; // 4 MHz: rock-solid on jumper wires

// ============================================================================
// Clock Config Override for WeAct STM32F446RET6 (8 MHz HSE -> 168 MHz + 48 MHz USB)
// ============================================================================
extern "C" void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    // 8 MHz HSE -> PLLM=8 (1 MHz) -> PLLN=336 (336 MHz) -> PLLP=2 (168 MHz SYSCLK), PLLQ=7 (48.0 MHz USB)
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 8;
    RCC_OscInitStruct.PLL.PLLN       = 336;
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ       = 7;
    RCC_OscInitStruct.PLL.PLLR       = 2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;  // 168 MHz
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;    // 42 MHz
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;    // 84 MHz

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

// ============================================================================
// Radio & Flight Controller State
// ============================================================================
RF24 radio(PIN_RF_CE, PIN_RF_CSN, RF_SPI_HZ);
static volatile bool g_irqFired = false;

static bool     g_radioOk         = false;
static uint8_t  g_paLevel         = RF24_PA_LOW; // Bench-safe default for PA+LNA
static uint8_t  g_rfChannel       = RF_DEFAULT_CHANNEL;

// Active flight state
static bool     g_armed           = false;
static bool     g_failsafe        = true; // Boot in safe/no-link state until GCS connects
static bool     g_throttleLocked  = false;
static uint8_t  g_activeMode      = MODE_DISARMED;

// Applied actuator outputs (ready to feed fixed-wing servo/ESC PWM mixer)
struct ActuatorOutputs {
    int16_t  roll     = 0;
    int16_t  pitch    = 0;
    int16_t  yaw      = 0;
    uint16_t throttle = 0;
    uint16_t flaps    = 0;
    int16_t  aux1     = 0;
    int16_t  aux2     = 0;
};
static ActuatorOutputs g_act;

// Sensor telemetry model (marked ST_SIM_SENSORS until physical IMU/Baro/GPS are attached)
struct SensorSnapshot {
    float    roll_deg       = 0.0f;
    float    pitch_deg      = 0.0f;
    float    yaw_deg        = 0.0f;
    float    airspeed_ms    = 0.0f;
    float    altitude_m     = 0.0f;
    uint16_t vbat_mv        = 11850; // Simulated 3S LiPo nominal
    uint16_t current_ca     = 85;    // 0.85 A idle
    int32_t  lat_e7         = 379838100; // Placeholder home coordinates
    int32_t  lon_e7         = 237275390;
    float    vario_ms       = 0.0f;
    float    temp_c         = 28.5f;
};
static SensorSnapshot g_sens;

// Link & protocol tracking
static uint16_t g_lastValidSeq    = 0;
static bool     g_hasReceivedAny  = false;
static uint32_t g_lastValidRxMs   = 0;
static uint16_t g_rxOkCount       = 0;
static uint16_t g_rxCrcErrCount   = 0;
static uint16_t g_failsafeCount   = 0;
static uint8_t  g_lastCmdSeq      = 0;
static uint8_t  g_lastCmdStatus   = CMD_STATUS_OK;
static int16_t  g_lastCmdEcho     = 0;
static uint32_t g_ackTickCounter  = 0;
static bool     g_forceActPage    = false;

// RX LQI estimation (packets received over last 1 second vs expected 50 Hz)
static uint32_t g_lqiWinStartMs   = 0;
static uint16_t g_lqiWinRxCount   = 0;
static uint8_t  g_rxLqiPct        = 0;

// Loop rate monitor
static uint32_t g_loopCount       = 0;
static uint32_t g_loopRateMs      = 0;
static uint16_t g_loopHz          = 0;

// Housekeeping timers
static uint32_t g_lastLogMs       = 0;
static uint32_t g_lastHealthMs    = 0;
static uint32_t g_lastAckRefresh  = 0;
static uint32_t g_lastSensorMs    = 0;
static uint32_t g_lastLedMs       = 0;
static bool     g_ledState        = false;
static bool     g_jsonStream      = false;

// Serial input buffer
static char     g_rxLine[96];
static size_t   g_rxPos = 0;

// ============================================================================
// ISR & Radio Helpers
// ============================================================================
static void onRadioIrq() {
    g_irqFired = true;
}

static rf24_pa_dbm_e toRf24Pa(uint8_t lvl) {
    switch (lvl) {
        case 0: return RF24_PA_MIN;
        case 1: return RF24_PA_LOW;
        case 2: return RF24_PA_HIGH;
        default: return RF24_PA_MAX;
    }
}

static uint16_t buildStatusFlags() {
    uint16_t f = 0;
    if (g_armed)          f |= ST_ARMED;
    if (g_failsafe)       f |= ST_FAILSAFE;
    if (g_radioOk)        f |= ST_RADIO_OK;
    f |= ST_SIM_SENSORS; // Clear once physical IMU/Baro/GPS drivers are added
    if (g_throttleLocked) f |= ST_THROTTLE_LOCKED;
    return f;
}

static void loadNextAckPayload() {
    if (!g_radioOk) return;

    DownlinkFrame dl = {};
    dl.ack_seq         = g_lastValidSeq;
    dl.last_cmd_seq    = g_lastCmdSeq;
    dl.last_cmd_status = g_lastCmdStatus;

    // Multiplex telemetry pages:
    //  - If GCS requested actuator echo, alternate FLIGHT & ACTUATORS at 25 Hz each!
    //  - Otherwise: 70% FLIGHT, 15% NAV, 15% ACTUATORS
    TelemPage page = TELEM_PAGE_FLIGHT;
    uint32_t slot = g_ackTickCounter++ % 10u;

    if (g_forceActPage && (slot % 2u == 1u)) {
        page = TELEM_PAGE_ACTUATORS;
    } else if (slot == 4u) {
        page = TELEM_PAGE_NAV;
    } else if (slot == 9u) {
        page = TELEM_PAGE_ACTUATORS;
    } else {
        page = TELEM_PAGE_FLIGHT;
    }

    if (page == TELEM_PAGE_FLIGHT) {
        dl.payload.flight.roll_cdeg     = static_cast<int16_t>(g_sens.roll_deg * 100.0f);
        dl.payload.flight.pitch_cdeg    = static_cast<int16_t>(g_sens.pitch_deg * 100.0f);
        dl.payload.flight.yaw_cdeg      = static_cast<int16_t>(g_sens.yaw_deg * 100.0f);
        dl.payload.flight.airspeed_cms  = static_cast<uint16_t>(g_sens.airspeed_ms * 100.0f);
        dl.payload.flight.altitude_cm   = static_cast<int32_t>(g_sens.altitude_m * 100.0f);
        dl.payload.flight.vbat_mv       = g_sens.vbat_mv;
        dl.payload.flight.current_ca    = g_sens.current_ca;
        dl.payload.flight.rx_lqi        = g_rxLqiPct;
        dl.payload.flight.flight_mode   = g_failsafe ? MODE_FAILSAFE : g_activeMode;
        dl.payload.flight.status_flags  = buildStatusFlags();
        dl.payload.flight.uptime_s      = static_cast<uint16_t>(millis() / 1000u);
        dl.payload.flight.loop_hz       = g_loopHz;
    } else if (page == TELEM_PAGE_NAV) {
        dl.payload.nav.lat_e7           = g_sens.lat_e7;
        dl.payload.nav.lon_e7           = g_sens.lon_e7;
        dl.payload.nav.groundspeed_cms  = static_cast<uint16_t>(g_sens.airspeed_ms * 100.0f);
        dl.payload.nav.vario_cms        = static_cast<int16_t>(g_sens.vario_ms * 100.0f);
        dl.payload.nav.temp_cdeg        = static_cast<int16_t>(g_sens.temp_c * 100.0f);
        dl.payload.nav.gps_sats         = 0;
        dl.payload.nav.gps_fix          = 0;
        dl.payload.nav.rx_ok_count      = g_rxOkCount;
        dl.payload.nav.rx_err_count     = g_rxCrcErrCount;
        dl.payload.nav.failsafe_count   = g_failsafeCount;
        dl.payload.nav.pa_level         = g_paLevel;
        dl.payload.nav.rf_channel       = g_rfChannel;
    } else {
        dl.payload.actuators.applied_roll     = g_act.roll;
        dl.payload.actuators.applied_pitch    = g_act.pitch;
        dl.payload.actuators.applied_yaw      = g_act.yaw;
        dl.payload.actuators.applied_throttle = g_act.throttle;
        dl.payload.actuators.applied_flaps    = g_act.flaps;
        dl.payload.actuators.applied_aux1     = g_act.aux1;
        dl.payload.actuators.applied_aux2     = g_act.aux2;
        dl.payload.actuators.last_cmd_echo    = g_lastCmdEcho;
        dl.payload.actuators.fc_time_ms       = millis();
        dl.payload.actuators.last_rx_age_ms   = g_hasReceivedAny ? (millis() - g_lastValidRxMs) : 0xFFFFFFFFu;
    }

    finalizeDownlink(dl, page);

    // Stage next ACK payload WITHOUT flushing an in-flight ACK transmission!
    // Only flush if TX FIFO is full (2) and no packet arrived recently (>10 ms).
    if (radio.isFifo(true) == 2) {
        if (!g_hasReceivedAny || (millis() - g_lastValidRxMs > 10)) {
            radio.flush_tx();
        } else {
            return; // Wait for hardware to pop current in-flight ACK slot
        }
    }
    radio.writeAckPayload(1, &dl, sizeof(dl));
}

static bool initRadio() {
    if (!radio.begin()) {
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

    // Enable RX_DR IRQ on PIN_RF_IRQ (mask TX_DS and MAX_RT)
    radio.maskIRQ(true, true, false);

    radio.openReadingPipe(1, RF_PIPE_ADDR);
    radio.startListening();
    radio.flush_rx();
    radio.flush_tx();

    g_radioOk = radio.isChipConnected();
    if (g_radioOk) {
        loadNextAckPayload();
    }
    return g_radioOk;
}

// ============================================================================
// Failsafe & Flight Control Processing
// ============================================================================
static void applyFailsafeOutputs() {
    g_armed        = false;
    g_activeMode   = MODE_FAILSAFE;
    g_act.roll     = 0;
    g_act.pitch    = 0;
    g_act.yaw      = 0;
    g_act.throttle = 0;
    g_act.flaps    = 0;
    g_act.aux1     = 0;
    g_act.aux2     = 0;
}

static void processCommand(uint8_t cmdId, uint8_t cmdSeq, int16_t param) {
    if (cmdId == CMD_NONE || cmdSeq == g_lastCmdSeq) return;

    g_lastCmdSeq = cmdSeq;
    g_lastCmdStatus = CMD_STATUS_OK;

    switch (cmdId) {
        case CMD_SET_PA_LEVEL:
            if (param >= 0 && param <= 3) {
                g_paLevel = static_cast<uint8_t>(param);
                radio.setPALevel(toRf24Pa(g_paLevel));
                g_lastCmdEcho = param;
                Serial.printf("[FC] CMD SET_PA_LEVEL -> %s\n", paLevelName(g_paLevel));
            } else {
                g_lastCmdStatus = CMD_STATUS_INVALID;
            }
            break;

        case CMD_PING_ECHO:
            g_lastCmdEcho = param;
            g_forceActPage = true;
            Serial.printf("[FC] CMD PING_ECHO -> %d\n", param);
            break;

        case CMD_RESET_STATS:
            g_rxOkCount = g_rxCrcErrCount = g_failsafeCount = 0;
            g_lastCmdEcho = 0;
            Serial.println(F("[FC] CMD RESET_STATS executed"));
            break;

        case CMD_SET_HOME:
            g_sens.altitude_m = 0.0f;
            g_lastCmdEcho = 1;
            Serial.println(F("[FC] CMD SET_HOME executed"));
            break;

        case CMD_CALIB_SENSORS:
            g_sens.roll_deg = g_sens.pitch_deg = 0.0f;
            g_lastCmdEcho = 1;
            Serial.println(F("[FC] CMD CALIB_SENSORS executed"));
            break;

        default:
            g_lastCmdStatus = CMD_STATUS_INVALID;
            break;
    }
}

static void handleValidUplink(const UplinkFrame& ul) {
    uint32_t now = millis();
    bool wasFailsafe = g_failsafe;

    g_hasReceivedAny = true;
    g_lastValidRxMs  = now;
    g_lastValidSeq   = ul.seq;
    g_rxOkCount++;
    g_lqiWinRxCount++;
    g_failsafe       = false;
    g_forceActPage   = (ul.flags & UL_FLAG_REQ_ACTUATORS) != 0;

    if (wasFailsafe) {
        Serial.println(F("[FC] RF LINK ACQUIRED — exiting failsafe"));
    }

    // Arming interlock logic
    bool armRequested = (ul.flags & UL_FLAG_ARM_REQ) != 0 && (ul.flight_mode != MODE_DISARMED);
    if (!armRequested) {
        g_armed          = false;
        g_throttleLocked = false;
    } else if (!g_armed) {
        if (ul.throttle <= ARM_MAX_THROTTLE) {
            g_armed          = true;
            g_throttleLocked = false;
            Serial.println(F("[FC] ARMED!"));
        } else {
            g_throttleLocked = true;
        }
    }

    g_activeMode = g_armed ? ul.flight_mode : MODE_DISARMED;

    // Apply surfaces (control surfaces move for bench check even when disarmed; throttle gated by ARMED!)
    g_act.roll     = clampS1000(ul.roll);
    g_act.pitch    = clampS1000(ul.pitch);
    g_act.yaw      = clampS1000(ul.yaw);
    g_act.flaps    = clampU1000(ul.flaps);
    g_act.aux1     = clampS1000(ul.aux1);
    g_act.aux2     = clampS1000(ul.aux2);
    g_act.throttle = g_armed ? clampU1000(ul.throttle) : 0;

    // Process reliable command channel
    processCommand(ul.cmd_id, ul.cmd_seq, ul.cmd_param);

    // Immediately stage next ACK payload with fresh telemetry
    loadNextAckPayload();
}

static void pollRadioRx() {
    if (!g_radioOk) return;

    g_irqFired = false;
    uint8_t pipe = 0;
    while (radio.available(&pipe)) {
        uint8_t len = radio.getDynamicPayloadSize();
        if (len == sizeof(UplinkFrame)) {
            UplinkFrame ul = {};
            radio.read(&ul, sizeof(ul));
            if (validateUplink(ul)) {
                handleValidUplink(ul);
            } else {
                g_rxCrcErrCount++;
                loadNextAckPayload();
            }
        } else {
            uint8_t junk[32];
            radio.read(junk, len > 32 ? 32 : len);
            g_rxCrcErrCount++;
        }
    }
}

// ============================================================================
// Synthetic Sensor Telemetry Update (Drop-in placeholder for IMU/Baro/GPS)
// ============================================================================
static void updateSensors(float dt) {
    // Gently respond to commanded roll/pitch/throttle so telemetry visibly tracks control inputs
    float targetRoll  = (g_act.roll / 1000.0f) * 45.0f;
    float targetPitch = (g_act.pitch / 1000.0f) * 30.0f;
    g_sens.roll_deg  += (targetRoll - g_sens.roll_deg) * (dt * 4.0f);
    g_sens.pitch_deg += (targetPitch - g_sens.pitch_deg) * (dt * 4.0f);
    g_sens.yaw_deg   += (g_act.yaw / 1000.0f) * 40.0f * dt;
    if (g_sens.yaw_deg >= 360.0f) g_sens.yaw_deg -= 360.0f;
    if (g_sens.yaw_deg < 0.0f)    g_sens.yaw_deg += 360.0f;

    float targetIas   = g_armed ? (12.0f + (g_act.throttle / 1000.0f) * 18.0f) : 0.0f;
    g_sens.airspeed_ms += (targetIas - g_sens.airspeed_ms) * (dt * 2.0f);
    g_sens.vario_ms    = g_sens.airspeed_ms * sinf(g_sens.pitch_deg * 0.01745329f);
    g_sens.altitude_m += g_sens.vario_ms * dt;
    if (g_sens.altitude_m < 0.0f) g_sens.altitude_m = 0.0f;

    g_sens.current_ca = static_cast<uint16_t>(85u + (g_act.throttle * 2u));
    g_sens.vbat_mv    = static_cast<uint16_t>(11850u - (g_act.throttle / 2u));
}

// ============================================================================
// Onboard LED Status Indicator (PB2)
// ============================================================================
static void updateStatusLed(uint32_t now) {
    uint32_t periodMs = 500;
    if (!g_radioOk) {
        periodMs = 1000; // Slow error blink: radio SPI not detected
    } else if (g_failsafe) {
        periodMs = 100;  // Fast 5 Hz blink: FAILSAFE / NO LINK
    } else if (g_armed) {
        periodMs = 250;  // Medium blink: ARMED & linked
    } else {
        // Solid ON when linked & disarmed
        digitalWrite(PIN_USER_LED, HIGH);
        return;
    }

    if (now - g_lastLedMs >= periodMs) {
        g_lastLedMs = now;
        g_ledState = !g_ledState;
        digitalWrite(PIN_USER_LED, g_ledState ? HIGH : LOW);
    }
}

// ============================================================================
// USB-C Serial Diagnostics
// ============================================================================
static void printStatus() {
    Serial.println(F("==================== AEROLINK-24 FC STATUS ===================="));
    Serial.printf("MCU      : STM32F446RET6 @ %lu MHz | Loop: %u Hz\n",
                  static_cast<unsigned long>(F_CPU / 1000000UL), g_loopHz);
    Serial.printf("Radio HW : %s | CH %u (%u MHz) | PA: %s | 250 kbps | CRC-16\n",
                  g_radioOk ? "OK" : "NOT DETECTED", g_rfChannel, 2400u + g_rfChannel, paLevelName(g_paLevel));
    Serial.printf("State    : Mode=%s | Armed=%u | Failsafe=%u | LQI=%u%%\n",
                  flightModeName(g_failsafe ? MODE_FAILSAFE : g_activeMode),
                  g_armed ? 1 : 0, g_failsafe ? 1 : 0, g_rxLqiPct);
    Serial.printf("Actuators: R=%d P=%d Y=%d T=%u FLAP=%u A1=%d A2=%d\n",
                  g_act.roll, g_act.pitch, g_act.yaw, g_act.throttle, g_act.flaps, g_act.aux1, g_act.aux2);
    Serial.printf("Counters : RxOK=%u | RxCrcErr=%u | Failsafes=%u | LastSeq=%u | PingEcho=%d\n",
                  g_rxOkCount, g_rxCrcErrCount, g_failsafeCount, g_lastValidSeq, g_lastCmdEcho);
    Serial.println(F("==============================================================="));
}

static void handleSerialCommand(char* line) {
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    if (strncasecmp(line, "STATUS", 6) == 0) {
        printStatus();
    } else if (strncasecmp(line, "RADIO", 5) == 0) {
        Serial.printf("[FC] isChipConnected=%d\n", radio.isChipConnected());
        radio.printPrettyDetails();
    } else if (strncasecmp(line, "JSON on", 7) == 0) {
        g_jsonStream = true;
        Serial.println(F("[FC] JSON stream ON"));
    } else if (strncasecmp(line, "JSON off", 8) == 0) {
        g_jsonStream = false;
        Serial.println(F("[FC] JSON stream OFF"));
    } else if (strncasecmp(line, "HELP", 4) == 0) {
        Serial.println(F("FC Commands: STATUS | RADIO | JSON on | JSON off | HELP"));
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
    pinMode(PIN_USER_LED, OUTPUT);
    pinMode(PIN_USER_KEY, INPUT_PULLUP);
    pinMode(PIN_RF_IRQ, INPUT_PULLUP);
    digitalWrite(PIN_USER_LED, HIGH);

    Serial.begin(115200);
    // Short wait for USB-C CDC enumeration without blocking battery-powered boot
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0 < 1500)) {
        delay(10);
    }

    Serial.println();
    Serial.println(F("==============================================================="));
    Serial.println(F("  AeroLink-24 Fixed-Wing Flight Controller (STM32F446RET6)"));
    Serial.println(F("  Protocol v1 | PRX + HW ACK Telemetry | 500 ms Failsafe"));
    Serial.println(F("==============================================================="));

    applyFailsafeOutputs();

    SPI.setMOSI(PA7);
    SPI.setMISO(PA6);
    SPI.setSCLK(PA5);
    SPI.begin();

    if (initRadio()) {
        attachInterrupt(digitalPinToInterrupt(PIN_RF_IRQ), onRadioIrq, FALLING);
        Serial.printf("[FC] nRF24L01+ initialized OK on CH %u (%u MHz), PA=%s\n",
                      g_rfChannel, 2400u + g_rfChannel, paLevelName(g_paLevel));
    } else {
        Serial.println(F("[FC] ERROR: nRF24L01+ NOT detected! Check 3.3V power & SPI1 wiring."));
    }

    g_lqiWinStartMs = millis();
    g_loopRateMs    = millis();
    g_lastSensorMs  = millis();
}

void loop() {
    g_loopCount++;
    pollRadioRx();
    pollSerial();

    uint32_t now = millis();

    // Link-loss failsafe watchdog (500 ms)
    if (!g_failsafe && g_hasReceivedAny && (now - g_lastValidRxMs > FAILSAFE_TIMEOUT_MS)) {
        g_failsafe = true;
        g_failsafeCount++;
        applyFailsafeOutputs();
        loadNextAckPayload();
        Serial.printf("[FC] *** FAILSAFE TRIGGERED (link lost > %lu ms, count=%u) ***\n",
                      static_cast<unsigned long>(FAILSAFE_TIMEOUT_MS), g_failsafeCount);
    }

    // 50 Hz sensor update & idle ACK payload refresh
    if (now - g_lastSensorMs >= 20) {
        float dt = (now - g_lastSensorMs) / 1000.0f;
        g_lastSensorMs = now;
        updateSensors(dt);
    }

    // Keep ACK payload fresh while waiting for first/reconnecting packet
    if (g_radioOk && g_failsafe && (now - g_lastAckRefresh >= 100)) {
        g_lastAckRefresh = now;
        loadNextAckPayload();
    }

    // Compute RX LQI and loop rate every 1 second
    if (now - g_lqiWinStartMs >= 1000) {
        uint32_t elapsed = now - g_lqiWinStartMs;
        g_lqiWinStartMs  = now;
        uint32_t expected = (elapsed / UPLINK_PERIOD_MS);
        if (expected == 0) expected = 1;
        uint32_t pct = (static_cast<uint32_t>(g_lqiWinRxCount) * 100u) / expected;
        g_rxLqiPct      = (pct > 100u) ? 100u : static_cast<uint8_t>(pct);
        g_lqiWinRxCount = 0;

        g_loopHz     = (g_loopCount > 65535u) ? 65535u : static_cast<uint16_t>(g_loopCount);
        g_loopCount  = 0;
    }

    // Radio hardware watchdog (every 2 seconds)
    if (now - g_lastHealthMs >= 2000) {
        g_lastHealthMs = now;
        if (!g_radioOk || !radio.isChipConnected()) {
            g_radioOk = false;
            Serial.println(F("[FC] WARN: Radio SPI lost — attempting re-init..."));
            if (initRadio()) {
                Serial.println(F("[FC] Radio recovered OK!"));
            }
        }
    }

    updateStatusLed(now);

    // Periodic USB-C telemetry / status line
    if (now - g_lastLogMs >= 1000) {
        g_lastLogMs = now;
        if (g_jsonStream) {
            Serial.printf(
                "{\"role\":\"FC\",\"radio_ok\":%u,\"failsafe\":%u,\"armed\":%u,\"mode\":\"%s\","
                "\"lqi\":%u,\"rx_ok\":%u,\"rx_err\":%u,\"r\":%d,\"p\":%d,\"y\":%d,\"t\":%u,\"f\":%u,\"ping\":%d}\n",
                g_radioOk ? 1 : 0, g_failsafe ? 1 : 0, g_armed ? 1 : 0,
                flightModeName(g_failsafe ? MODE_FAILSAFE : g_activeMode),
                g_rxLqiPct, g_rxOkCount, g_rxCrcErrCount,
                g_act.roll, g_act.pitch, g_act.yaw, g_act.throttle, g_act.flaps, g_lastCmdEcho
            );
        } else {
            Serial.printf("[FC] %s | Mode=%-9s | LQI=%3u%% | RxOK=%u Err=%u | Act(R=%d P=%d Y=%d T=%u F=%u) | Ping=%d\n",
                          g_radioOk ? (g_failsafe ? "FAILSAFE" : "LINK_OK ") : "NO_RADIO",
                          flightModeName(g_failsafe ? MODE_FAILSAFE : g_activeMode),
                          g_rxLqiPct, g_rxOkCount, g_rxCrcErrCount,
                          g_act.roll, g_act.pitch, g_act.yaw, g_act.throttle, g_act.flaps,
                          g_lastCmdEcho);
        }
    }
}
