// ============================================================================================
// UTSM vehicle board — combined firmware 1.5
//
//   1.5.0 (3 Nov 2026): GPS at 10 fixes per second (was the module's default 1), and SD logs
//   that start at Start run and stop at Stop — one file pair per run.
//   1.5.2: same firmware; new webapp.h (a Hold with no target = keep the speed you're at).
//   1.5.0 + CAN (8 Nov 2026): 1.5.0 exactly, plus the CAN team's 0x204 reading from the motor
//   controller (motor current, input-current estimate, pedal duty, stop reason) to the phone and the
//   SD log. RPM (0x203) as in 1.5.0. GPS, SD, LoRa: unchanged.
//   TMP116 I2C integration: reads real TMP116 on ESP32 SDA=GPIO21/SCL=GPIO22;
//   adds Serial m diagnostic, Wi-Fi JSON field and main SD CSV column. No LoRa protocol change.
//
//   Wi-Fi phone dashboard (+ burn/coast plan.h) · IMU · GPS / PPS / UTC · INA226 joulemeter
//   · CAN motor RPM (STM32, ID 0x203) · LoRa telemetry to the ground station · SD log
//
// Merged 19 Oct 2026 from the CAN-team sketch (utsm_wifi_telemetry 1.3 + CAN) and the LoRa-team
// sketch (transmit.ino). Both started from the same 1.3 base, so everything they shared is kept
// once; each team's own section is kept as they wrote it. Each bus can be switched off in the
// FEATURE SWITCHES block without touching anything else.
//
// Sketch folder:  utsm_wifi_telemetry/
//                   utsm_wifi_telemetry.ino   (this file)
//                   webapp.h                  (the phone dashboard, gzipped)
//                   plan.h                    (optional — burn/coast plan from the planner app)
//
// Libraries: RadioLib 7.1.2, Adafruit LSM6DS, Adafruit BusIO, Adafruit Unified Sensor,
//            TinyGPSPlus. Board: ESP32 Dev Module, Arduino-ESP32 core 2.0.x.
// ============================================================================================

#include <WiFi.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_LSM6DSOX.h>
#include <TinyGPS++.h>
#include <stdarg.h>
#include <stddef.h>
#include <math.h>
#include <esp_system.h>
#include <esp_attr.h>

// ============================================================================================
// FEATURE SWITCHES
// ============================================================================================
#define HAVE_JOULEMETER 1     // INA226 on powertrain's board, battery voltage over I2C
#define HAVE_CAN        1     // motor RPM from the STM32 over CAN (TWAI)
#define HAVE_LORA       1     // SX1262 telemetry to the ground-station receiver
#define SD_LOGGING      1     // CSV logs on the SD card
#define HAVE_TMP116     1     // 1 = read actual TMP116 on the ESP32 I2C bus (NOT via CAN)
#define SD_LOG_RUNS     1     // 1 = log only from Start run to Stop, a new file pair per run (1.5.0)
                              // 0 = one file pair from power-on to power-off (1.4.3 behaviour)

// SD CARD. This board's card chip select is GPIO5 (confirmed by standalone SD test).
// At power-on the board mounts the card,
// and with SD_LOG_RUNS 1 it then waits: Start run opens data_NN.csv + imu_NN.csv, Stop closes
// them. The phone's Board tab says "SD ready" / "SD logging · data_NN.csv". If no card answered
// at power-on, Start run tries again, so a card put in late is still used.
//   · If the board resets in the middle of a run (brownout, crash), it carries the run on into a
//     new file after the reset. Power off, or the reset button, ends the run.
//   · NOTE: SD and LoRa CS share GPIO5 on this schematic. Firmware sequencing alone does not
//     electrically isolate the two devices; test with LoRa physically disconnected for SD-only use.
// 1.4.0–1.4.2 had SD_LOGGING 0 by default; that is why the phone said "no SD card" while the
// card itself was fine.

// GPS RATE (1.5.0). At power-on the board finds the module's serial speed, then asks it for
// GPS_RATE_HZ fixes per second: only the two sentences it uses (GGA + RMC), at GPS_BAUD_FAST,
// because 9600 baud can't carry 10 fixes a second. Nothing is saved in the module, so a full
// power-off puts it back to its own defaults (9600, 1 Hz) and this runs again at the next boot.
// If the module doesn't take the commands (the board's TX line GPIO17 must reach the module's
// RXD — on Rev A that is the hot-wire), it stays at 1 Hz and the Board tab says so. Serial 'g'
// shows the GPS state; 'G' puts the module back to factory settings (do that before flashing
// firmware older than 1.5 if the module has a backup battery).
#define GPS_RATE_HZ     10        // 1, 2, 4, 5 or 10. 1 = leave the module exactly as it is.
#define GPS_BAUD_FAST   115200    // 38400, 57600 or 115200

#if HAVE_CAN
#include <driver/twai.h>
#endif
#if HAVE_LORA
#include <RadioLib.h>  // Arduino Library Manager: version 7.1.2
#endif

#if defined(__has_include)
#if __has_include("webapp.h")
#include "webapp.h"
#define HAVE_WEBAPP 1
#endif
// PLAN CHANGE: the burn / coast strategy. plan.h is made by the planner app and sits beside this file
// and webapp.h. It holds PLAN_ID, PLAN_NAME and PLAN_JSON. The board only STORES and SERVES the plan
// (the phone reads /plan.json and does all the matching), so a new strategy is a new plan.h and a
// re-upload; webapp.h does not change. With no plan.h the board behaves exactly as before.
#if __has_include("plan.h")
#include "plan.h"
#define HAVE_PLAN 1
#endif
#endif

#ifdef HAVE_PLAN
#define PLAN_ID_STR PLAN_ID
#else
#define PLAN_ID_STR "none"
#endif

#define FW_NAME      "utsm_wifi_telemetry 1.5.0+CAN"
#define AP_SSID      "UTSM-Telemetry"
#define AP_PASS      "utsm2027"
#define SAMPLE_HZ    10
#define MAX_SSE      4
#define IMU_HZ       100   // IMU CHANGE: log rate, 50 or 100 samples per second (see the IMU block further down)

#define CAPTIVE_PORTAL 0

static_assert(IMU_HZ == 50 || IMU_HZ == 100, "IMU_HZ must be 50 or 100");
static_assert(GPS_RATE_HZ == 1 || GPS_RATE_HZ == 2 || GPS_RATE_HZ == 4 || GPS_RATE_HZ == 5 || GPS_RATE_HZ == 10,
              "GPS_RATE_HZ must be 1, 2, 4, 5 or 10 (the ATGM336H's allowed fix intervals)");
static_assert(GPS_BAUD_FAST == 38400 || GPS_BAUD_FAST == 57600 || GPS_BAUD_FAST == 115200,
              "GPS_BAUD_FAST must be 38400, 57600 or 115200");
static_assert(GPS_RATE_HZ <= SAMPLE_HZ, "more GPS fixes than samples would be thrown away");

// ============================================================================================
// PINS
// ============================================================================================
static const int PIN_GPS_RX = 16, PIN_GPS_TX = 17;
static const int PIN_PPS     = 4;

// Shared SPI bus (LoRa + SD)
static const int PIN_SPI_SCK  = 18;
static const int PIN_SPI_MISO = 19;
static const int PIN_SPI_MOSI = 23;

// LoRa (Core1262 / SX1262)
static const int      PIN_LORA_CS   = 5;
static const int      PIN_LORA_RST  = 14;
static const int      PIN_LORA_DIO1 = 12;   // GPIO12 is a boot strapping pin — see the pinout doc
static const int      PIN_LORA_BUSY = 25;
static const uint32_t PIN_LORA_RXEN = 13;
static const uint32_t PIN_LORA_TXEN = 15;

// SD card chip select (see SD CARD above)
static const int PIN_SD_CS   = 5;

static const int PIN_I2C_SDA = 21;
static const int PIN_I2C_SCL = 22;

// Measured TMP116 I2C address is 0x48 (ADD0 at GND on this board).
// The register addresses and device ID below are fixed by the TI TMP116 datasheet.
#define TMP116_ADDR       0x48
#define TMP116_TEMP_REG   0x00
#define TMP116_ID_REG     0x0F
#define TMP116_DEVICE_ID  0x1116
#define TMP116_POLL_MS    500
#define TMP116_RETRY_MS   5000
#define TMP116_FRESH_MS   3000

// CAN — as the CAN team set them. NOTE: the 8 Sep schematic reads the other way round
// (CAN_RX = GPIO32, CAN_TX = GPIO33). If 'k' shows 0x203 frames = 0 on the car, swap these two.
static const int PIN_CAN_TX  = 32;
static const int PIN_CAN_RX  = 33;

// ============================================================================================
// LORA SETTINGS — THESE MUST MATCH THE RECEIVER BOARD
// ============================================================================================
#define LORA_FREQ_HZ       915000000UL
#define LORA_TX_HZ         5
#define LORA_SYNC_WORD     0xA7
#define LORA_TX_POWER_DBM  17
#define LORA_SF            7
#define LORA_BW_HZ         250000L
#define LORA_CR_DENOM      5

// RPM OVER LORA. 1 = packet version 2 (82 bytes): the version-1 layout unchanged, with motor RPM
// appended at byte 80. The receiver must be updated to accept it — until then it may drop every
// packet (most receivers check the length or the version). Set 0 to send the old version-1
// packet (80 bytes, no RPM) that the current receiver understands.
#define LORA_SEND_RPM      1
#define LORA_PKT_VERSION   (LORA_SEND_RPM ? 2 : 1)

static_assert(LORA_TX_HZ > 0 && LORA_TX_HZ <= SAMPLE_HZ, "LORA_TX_HZ must be 1..SAMPLE_HZ");

// Waveshare-linked ws_dev example uses TCXO_CTRL_1_7V (5 ms startup).
static const float LORA_TCXO_VOLTAGE   = 1.7f;
static const bool  LORA_DIO2_RF_SWITCH = false;
static const bool  LORA_USE_LDO        = false;
static const uint32_t LORA_TX_TIMEOUT_MS = 1000;

// ============================================================================================
// CAN SETTINGS
// ============================================================================================
#define CAN_RPM_ID      0x203
#define CAN_CURRENT_ID  0x204   // STM32: motor/input current, duty, stop reason (CAN team, 1.5.3)
#define CAN_FRESH_MS    500     // Omit RPM if no 0x203 frame arrived in the last 500 ms
#define CAN_CURRENT_FRESH_MS 500  // Omit 0x204 values when older than 500 ms (it is sent every 100 ms)
#define CAN_LISTEN_ONLY 0       // 0 = Normal mode (ACKs STM32 frames), 1 = Passive listen-only
                                // On the car, with other nodes to ACK, 1 means this board can
                                // never disturb the motor bus. 0 is needed on a 2-node bench.

// ============================================================================================
// I2C / INA226
// ============================================================================================
#define I2C_HZ          100000
#define I2C_TIMEOUT_MS  20

#define INA226_ADDR     0x40
#define JM_HAVE_CURRENT 0
#define JM_R_SHUNT      0.002f
#define JM_I_MAX        40.0f
#define JM_V_MAX        36.0f

#define INA_REG_CONFIG  0x00
#define INA_REG_SHUNT   0x01
#define INA_REG_BUS     0x02
#define INA_REG_CAL     0x05
#define INA_REG_MANUF   0xFE
#define INA_REG_DIE     0xFF

#if JM_HAVE_CURRENT
#define JM_CONFIG     0x4527
#else
#define JM_CONFIG     0x4526
#endif

// ============================================================================================
// IMU SETTINGS.  Search this file for "IMU CHANGE" to find every place that may need editing.
// ============================================================================================
#define IMU_ADDR           0x6A   // IMU CHANGE: 0x6B if SDO is high
#define IMU_QUEUE_LEN      256
#define IMU_FRESH_MS       250
#define IMU_REG_OUT        0x22
#define ACC_MPS2_PER_LSB   (0.000122f * 9.80665f)   // IMU CHANGE: must match the accel range in setup()
#define GYR_DPS_PER_LSB    0.00875f   // IMU CHANGE: must match the gyro range in setup()
#define IMU_ODR            (IMU_HZ > 52 ? LSM6DS_RATE_104_HZ : LSM6DS_RATE_52_HZ)

#define UTC_MAX_AGE_US     5000000LL
#define PPS_MIN_PERIOD_US  900000LL
#define UTC_SECOND_OFFSET  0

struct ImuRaw { int64_t us; int16_t v[6]; };

static inline bool isNan(float v) { return v != v; }

static void appendf(char *buf, size_t sz, size_t *n, const char *fmt, ...)
  __attribute__((format(printf, 4, 5)));
static void appendf(char *buf, size_t sz, size_t *n, const char *fmt, ...) {
  if (sz == 0 || *n >= sz - 1) return;
  va_list ap;
  va_start(ap, fmt);
  int w = vsnprintf(buf + *n, sz - *n, fmt, ap);
  va_end(ap);
  if (w < 0) return;
  *n += (size_t)w;
  if (*n > sz - 1) *n = sz - 1;
}

// Forward declarations — every function used before its definition, so the sketch does not
// depend on the IDE's automatic prototype generation.
int  sseCount();
void cfgSave();
String helloJson();
bool jmBegin();
void i2cScan();
void tmp116Poll(bool force = false);
void tmp116Dump();
bool canBegin();
void canPoll();
void canHealth();
void canDump();
bool loraBegin();
void loraPoll();
void loraSendTelemetry(uint16_t packetSeq);
void loraDump();
void sendText(WiFiClient &c, const char *status, const char *type, const String &body);
void gpsPump();
void sdRunStart(const char *why);
void sdRunStop();

Adafruit_LSM6DSOX imu;
TinyGPSPlus       gps;
HardwareSerial    GPSSerial(2);
WiFiServer        server(80);
DNSServer         dns;
Preferences       prefs;
File              logFile;
File              imuFile;

#if HAVE_LORA
Module radioModule(PIN_LORA_CS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY, SPI);
SX1262 radio(&radioModule);
#endif

WiFiClient sse[MAX_SSE];
bool       imuOk = false, sdOk = false, imuLogOk = false;

// What the SD card is doing, for the phone and serial 'd'. sdOk stays the "write to it" flag.
// READY = card mounted, waiting for Start run (SD_LOG_RUNS 1).
enum SdState : uint8_t { SD_ST_OFF, SD_ST_NOCARD, SD_ST_NOFILE, SD_ST_LOGGING, SD_ST_WRITEERR, SD_ST_READY };
static SdState  sdState = SD_ST_OFF;
static char     sdName[24] = "";          // the file being written, or the last one written
static uint32_t sdRows = 0, sdWriteFails __attribute__((unused)) = 0;
static uint8_t  sdFailRun __attribute__((unused)) = 0;
static const char *sdStateStr() {
  switch (sdState) {
    case SD_ST_NOCARD:   return "nocard";
    case SD_ST_NOFILE:   return "nofile";
    case SD_ST_LOGGING:  return "logging";
    case SD_ST_WRITEERR: return "writeerr";
    case SD_ST_READY:    return "ready";
    default:             return "off";
  }
}

// GPS fix rate, measured (new fixes per second over 5 s windows).
// TMP116 shares the I2C bus with IMU / INA226. Keep the latest valid reading.
static bool     tmp116Ok = false, tmp116HaveSample = false;
static float    tmp116TempC = 0.0f;
static uint32_t tmp116LastGoodMs = 0, tmp116LastPollMs = 0, tmp116LastProbeMs = 0;
static uint8_t  tmp116ConsecutiveErrors = 0;

static uint32_t gpsRateT0 = 0, gpsRateN0 = 0;
static float    gpsHz = 0;

// GPS link and rate (1.5.0)
static uint32_t gpsBaud = 0;              // the speed the module was heard at; 0 = never heard
static float    gpsOutHz = 0;             // RMC sentences per second the module is sending (with or without a fix)
static uint32_t gpsRmcN = 0, gpsRmcT0 = 0, gpsRmcN0 = 0;
static uint32_t gpsFixN = 0;              // one per new position fix (RMC with a fix) — "fn" in the packet
static uint32_t gpsFixMs = 0;             // millis() when the newest fix arrived
static bool     gpsFixReady = false;      // a fix arrived that no sample has carried yet
static const char *gpsCfg = "starting";   // ok | rate1 | nobaud | norate | silent | default (for the phone)
static char     gpsMsg[96] = "";
TinyGPSCustom   gpsRmcGN, gpsRmcGP;       // count RMC sentences even without a fix

// Run state that survives a crash or brownout reset (not a power-off), so a reset mid-race does
// not quietly end the SD log. RTC memory is left alone by the bootloader on those resets.
struct RunMem { uint32_t magic, armed, inv; };
RTC_NOINIT_ATTR static RunMem runMem;
static const uint32_t RUNMEM_MAGIC = 0x55545352;    // "UTSR"
static bool     runResumed = false;
static const char *runResumeWhy = "";
uint16_t   seq = 0;
uint32_t   lastSample = 0;
bool       runArmed = false;
uint32_t   runArmT = 0;
uint32_t   bootId = 0;

// LoRa state (counters stay at 0 when HAVE_LORA is 0)
bool     loraOk = false;
uint32_t lastLoraTx = 0, loraPackets = 0, loraBusySkips = 0, loraErrors = 0;
bool     loraTxActive = false;
uint32_t loraTxStarted = 0;

float accOff[3] = { 0, 0, 0 };

struct Cfg { float bandLo, bandHi, budgetWh, eventKm, leaveM, returnM, minLapS; };
Cfg cfg = { NAN, NAN, NAN, 16.09f, 40, 25, 20 };

void cfgLoad() {
  prefs.begin("utsm", true);
  cfg.bandLo   = prefs.getFloat("bandLo",   NAN);
  cfg.bandHi   = prefs.getFloat("bandHi",   NAN);
  cfg.budgetWh = prefs.getFloat("budgetWh", NAN);
  cfg.eventKm  = prefs.getFloat("eventKm",  16.09f);
  cfg.leaveM   = prefs.getFloat("leaveM",   40);
  cfg.returnM  = prefs.getFloat("returnM",  25);
  cfg.minLapS  = prefs.getFloat("minLapS",  20);
  prefs.end();
}
void cfgSave() {
  prefs.begin("utsm", false);
  prefs.putFloat("bandLo", cfg.bandLo);     prefs.putFloat("bandHi", cfg.bandHi);
  prefs.putFloat("budgetWh", cfg.budgetWh); prefs.putFloat("eventKm", cfg.eventKm);
  prefs.putFloat("leaveM", cfg.leaveM);     prefs.putFloat("returnM", cfg.returnM);
  prefs.putFloat("minLapS", cfg.minLapS);
  prefs.end();
}

uint32_t bootIdAdvance() {
  if (!prefs.begin("utsm", false)) return 0;
  uint32_t id = prefs.getUInt("bootId", 0) + 1;
  size_t w = prefs.putUInt("bootId", id);
  prefs.end();
  return w ? id : 0;
}

#if SD_LOGGING
static void boardIdStr(char *out, size_t sz) {
  uint64_t mac = ESP.getEfuseMac();
  snprintf(out, sz, "%02X%02X%02X%02X%02X%02X",
           (unsigned)(mac & 0xFF), (unsigned)((mac >> 8) & 0xFF),
           (unsigned)((mac >> 16) & 0xFF), (unsigned)((mac >> 24) & 0xFF),
           (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));
}
#endif

// ============================================================================================
// CAN BUS (TWAI) — Receives 16-bit Big-Endian Motor RPM from STM32 on ID 0x203 at 500 kbps
// (CAN team's code, unchanged except: the bus-off recovery in canHealth() is new, and the
//  self-test below stays commented out — loop() no longer calls it.)
// ============================================================================================
// (unused-attribute only silences warnings when HAVE_CAN is 0)
static bool     canOk       = false;
static uint16_t canRpm      __attribute__((unused)) = 0;
static uint32_t canLastMs   = 0;
static uint32_t canFrames   __attribute__((unused)) = 0;
static uint32_t canOtherIds __attribute__((unused)) = 0;
static uint32_t canBusOffs  __attribute__((unused)) = 0;

// CAN 0x204: current telemetry sent by the motor-control STM32 (CAN team, 1.5.3).
// The STM32 reports 0.01 A per count, as signed 16-bit big-endian integers.
static float    canMotorA         __attribute__((unused)) = 0.0f;
static float    canInputA         __attribute__((unused)) = 0.0f; // Estimated by STM32 from motor current and duty
static uint8_t  canDutyPct        __attribute__((unused)) = 0;
static uint8_t  canStopReason     __attribute__((unused)) = 0;
static bool     canCurrentSeen    = false;
static uint32_t canCurrentLastMs  = 0;
static uint32_t canCurrentFrames  __attribute__((unused)) = 0;

// Interpret two bytes as a signed 16-bit *big-endian* value.
// Using int32_t for the arithmetic also correctly handles negative currents.
__attribute__((unused)) static int32_t decodeSigned16BE(uint8_t highByte, uint8_t lowByte) {
  uint16_t bits = ((uint16_t)highByte << 8) | (uint16_t)lowByte;
  return (bits & 0x8000U) ? ((int32_t)bits - 65536) : (int32_t)bits;
}

bool canBegin() {
#if HAVE_CAN
  twai_mode_t mode = CAN_LISTEN_ONLY ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, mode);
  g_config.rx_queue_len = 32;

  // Matches STM32 FDCAN1 500 kbps bit timing
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) return false;
  if (twai_start() != ESP_OK) {
    twai_driver_uninstall();
    return false;
  }
  return true;
#else
  return false;
#endif
}

void canPoll() {
#if HAVE_CAN
  if (!canOk) return;
  twai_message_t msg;
  // Each successful receive removes one complete frame from the driver queue.
  while (twai_receive(&msg, 0) == ESP_OK) {
    // Both messages sent by the STM32 are standard (11-bit) data frames.
    if (msg.extd || msg.rtr) {
      canOtherIds++;
      continue;
    }

    if (msg.identifier == CAN_RPM_ID && msg.data_length_code >= 2) {
      // 0x203: two bytes, unsigned, big-endian RPM (CAN_SendRPM() in main.c).
      canRpm    = (uint16_t)(((uint16_t)msg.data[0] << 8) | (uint16_t)msg.data[1]);
      canLastMs = millis();
      canFrames++;

    } else if (msg.identifier == CAN_CURRENT_ID && msg.data_length_code == 8) {
      // 0x204 as defined by STM32 CAN_SendCurrent():
      // Bytes 0-1 = motor current (signed big-endian, hundredths of A)
      // Bytes 2-3 = estimated input current (same encoding)
      // Byte 4 = pedal duty percentage, byte 5 = stop reason
      // Bytes 6-7 are reserved for VM; the STM32 does NOT send bus voltage yet.
      int32_t motorCentiamps = decodeSigned16BE(msg.data[0], msg.data[1]);
      int32_t inputCentiamps = decodeSigned16BE(msg.data[2], msg.data[3]);
      canMotorA = motorCentiamps / 100.0f;
      canInputA = inputCentiamps / 100.0f;
      canDutyPct = msg.data[4];
      canStopReason = msg.data[5];
      canCurrentSeen = true;
      canCurrentLastMs = millis();
      canCurrentFrames++;

    } else {
      // Unknown CAN ID or incorrect payload length; do not decode it.
      canOtherIds++;
    }
  }
#endif
}

// NEW: in normal (ACK-ing) mode the controller can go bus-off after repeated errors, and then it
// silently receives nothing until restarted. RPM correctly goes absent when that happens; this
// brings the tap back instead of leaving it dead for the rest of the session.
void canHealth() {
#if HAVE_CAN
  if (!canOk) return;
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck < 500) return;
  lastCheck = millis();
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  if (st.state == TWAI_STATE_BUS_OFF) { canBusOffs++; twai_initiate_recovery(); }
  else if (st.state == TWAI_STATE_STOPPED) twai_start();   // recovery finished — restart
#endif
}

static inline bool canHaveRpm() {
  return canOk && canLastMs != 0 && (uint32_t)(millis() - canLastMs) <= CAN_FRESH_MS;
}

static inline bool canHaveCurrent() {
  return canOk && canCurrentSeen &&
         (uint32_t)(millis() - canCurrentLastMs) <= CAN_CURRENT_FRESH_MS;
}

void canDump() {
#if HAVE_CAN
  Serial.printf("CAN: driver=%s  pin_tx=%d  pin_rx=%d  mode=%s  bus-off recoveries=%lu\n",
                canOk ? "running (500 kbps)" : "not started",
                PIN_CAN_TX, PIN_CAN_RX,
                CAN_LISTEN_ONLY ? "listen-only" : "normal (ACK enabled)",
                (unsigned long)canBusOffs);
  Serial.printf("     0x%03X frames=%lu  other_frames=%lu\n",
                CAN_RPM_ID, (unsigned long)canFrames, (unsigned long)canOtherIds);
  if (canHaveRpm()) {
    Serial.printf("     RPM = %u (age %lu ms)\n",
                  (unsigned)canRpm, (unsigned long)(millis() - canLastMs));
  } else if (canLastMs != 0) {
    Serial.printf("     RPM = stale (last value %u seen %lu ms ago)\n",
                  (unsigned)canRpm, (unsigned long)(millis() - canLastMs));
  } else {
    Serial.println(F("     RPM = (no 0x203 frames received yet)"));
  }

  // Press 'k' in Serial Monitor to inspect incoming 0x204 messages too.
  Serial.printf("     0x%03X current_frames=%lu\n",
                CAN_CURRENT_ID, (unsigned long)canCurrentFrames);
  if (canHaveCurrent()) {
    Serial.printf("     motor current = %.2f A | input current estimate = %.2f A\n",
                  canMotorA, canInputA);
    Serial.printf("     duty = %u%% | stop_reason = %u (%s) | age = %lu ms\n",
                  (unsigned)canDutyPct, (unsigned)canStopReason,
                  canStopReason == 0 ? "none" : canStopReason == 1 ? "DRV8353 nFAULT"
                  : canStopReason == 2 ? "pedal out of range" : "unknown",
                  (unsigned long)(millis() - canCurrentLastMs));
  } else if (canCurrentSeen) {
    Serial.printf("     current = stale (last frame %lu ms ago)\n",
                  (unsigned long)(millis() - canCurrentLastMs));
  } else {
    Serial.println(F("     current = (no 0x204 frames received yet)"));
  }
#else
  Serial.println(F("CAN: compiled out (HAVE_CAN 0)"));
#endif
}
/* Testing CANBUS with test input 1500 RPM (only in selftest mode) — CAN team's bench self-test,
   kept as they left it. To use it, uncomment, and call canHeartbeat() from loop().
void canHeartbeat() {
#if HAVE_CAN
  static uint32_t lastCheckMs = 0;
  if (millis() - lastCheckMs < 2000) return;
  lastCheckMs = millis();

  if (!canOk) {
    Serial.println(F("[CAN STATUS] Driver FAILED to initialize."));
    return;
  }

  // 1. Transmit a self-test 0x203 frame (simulated 1500 RPM)
  twai_message_t tx_msg = {};
  tx_msg.identifier = CAN_RPM_ID; // 0x203
  tx_msg.self = 1;                // Request loopback reception
  tx_msg.ss = 1;                  // Single-shot so a bit error doesn't lock up the queue
  tx_msg.data_length_code = 2;
  uint16_t testRpm = 1500;
  tx_msg.data[0] = (uint8_t)(testRpm >> 8);
  tx_msg.data[1] = (uint8_t)(testRpm & 0xFF);

  esp_err_t txResult = twai_transmit(&tx_msg, pdMS_TO_TICKS(10));
  delay(5);  // Wait for frame to finish clocking through transceiver
  canPoll(); // Read back the received frame

  // 2. Query status AFTER transmission to see bus/bit error counters
  twai_status_info_t status;
  twai_get_status_info(&status);

  const char *stateStr = (status.state == TWAI_STATE_RUNNING)    ? "RUNNING" :
                         (status.state == TWAI_STATE_BUS_OFF)    ? "BUS_OFF" :
                         (status.state == TWAI_STATE_RECOVERING) ? "RECOVERING" : "STOPPED";

  Serial.printf("[CAN CHECK] Driver: %s | Loopback: %s | 0x203 Frames: %lu | RPM: %u | BusErr: %lu | TxErr: %lu\n",
                stateStr,
                (txResult == ESP_OK && canHaveRpm()) ? "CONNECTED" : "NO TRANSCEIVER/TERM",
                (unsigned long)canFrames,
                (unsigned)canRpm,
                (unsigned long)status.bus_error_count,
                (unsigned long)status.tx_error_counter);
#endif
}*/


// ============================================================================================
// I2C & INA226 JOULEMETER
// ============================================================================================
static SemaphoreHandle_t i2cMux = NULL;

static bool i2cLock() {
  return i2cMux != NULL && xSemaphoreTake(i2cMux, pdMS_TO_TICKS(60)) == pdTRUE;
}
static void i2cUnlock() { xSemaphoreGive(i2cMux); }

bool i2cRead16(uint8_t addr, uint8_t reg, uint16_t *out) {
  if (!i2cLock()) return false;
  bool ok = false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission() == 0 &&
      Wire.requestFrom((uint8_t)addr, (uint8_t)2) == 2 &&
      Wire.available() >= 2) {
    uint16_t hi = (uint8_t)Wire.read();
    uint16_t lo = (uint8_t)Wire.read();
    *out = (uint16_t)((hi << 8) | lo);
    ok = true;
  }
  i2cUnlock();
  return ok;
}

bool i2cWrite16(uint8_t addr, uint8_t reg, uint16_t val) {
  if (!i2cLock()) return false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  bool ok = Wire.endTransmission() == 0;
  i2cUnlock();
  return ok;
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
  if (!i2cLock()) return false;
  bool ok = false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission() == 0 &&
      Wire.requestFrom((uint8_t)addr, (uint8_t)n) == n &&
      (size_t)Wire.available() >= n) {
    for (size_t k = 0; k < n; k++) buf[k] = (uint8_t)Wire.read();
    ok = true;
  }
  i2cUnlock();
  return ok;
}

// ============================================================================================
// TMP116: fixed device address 0x48 (confirmed by real I2C read).
// Datasheet: temperature register 0x00, device-ID register 0x0F = 0x1116.
// Continuous conversions are provided by the sensor; no configuration writes needed.
// ============================================================================================
static float tmp116DecodeC(uint16_t raw) {
  // Two's-complement 16-bit reading, 1 LSB = 1/128 degree C.
  const int32_t signedRaw = (raw & 0x8000U) ? (int32_t)raw - 65536 : (int32_t)raw;
  return signedRaw / 128.0f;
}

static bool tmp116ReadReg16(uint8_t reg, uint16_t *out) {
  if (!i2cLock()) return false;          // Share I2C safely with the IMU task.
  bool ok = false;
  Wire.beginTransmission(TMP116_ADDR);
  Wire.write(reg);                     // Select the register inside TMP116.
  if (Wire.endTransmission(false) == 0) {   // Repeated START, no STOP yet.
    if (Wire.requestFrom((uint8_t)TMP116_ADDR, (uint8_t)2, (uint8_t)true) == 2 &&
        Wire.available() >= 2) {
      uint16_t hi = (uint8_t)Wire.read();
      uint16_t lo = (uint8_t)Wire.read();
      *out = (uint16_t)((hi << 8) | lo); // TMP116 sends the high byte first.
      ok = true;
    }
  }
  i2cUnlock();
  return ok;
}

static bool tmp116Begin() {
#if HAVE_TMP116
  uint16_t id = 0;
  tmp116Ok = tmp116ReadReg16(TMP116_ID_REG, &id) && id == TMP116_DEVICE_ID;
  if (tmp116Ok) {
    tmp116ConsecutiveErrors = 0;
    Serial.printf("TMP116: detected at 0x%02X (ID 0x%04X)\n", TMP116_ADDR, id);
  }
  return tmp116Ok;
#else
  return false;
#endif
}

static bool tmp116Fresh() {
#if HAVE_TMP116
  return tmp116Ok && tmp116HaveSample &&
         (uint32_t)(millis() - tmp116LastGoodMs) <= TMP116_FRESH_MS;
#else
  return false;
#endif
}

void tmp116Poll(bool force) {
#if HAVE_TMP116
  const uint32_t now = millis();
  if (!tmp116Ok) {
    // Retry at the known address if the sensor was missing or unplugged.
    if (!force && tmp116LastProbeMs &&
        (uint32_t)(now - tmp116LastProbeMs) < TMP116_RETRY_MS) return;
    tmp116LastProbeMs = now;
    if (!tmp116Begin()) return;
  }
  if (!force && tmp116LastPollMs &&
      (uint32_t)(now - tmp116LastPollMs) < TMP116_POLL_MS) return;
  tmp116LastPollMs = now;

  uint16_t raw = 0;
  if (!tmp116ReadReg16(TMP116_TEMP_REG, &raw)) {
    if (++tmp116ConsecutiveErrors >= 3) {
      tmp116Ok = false;
      tmp116HaveSample = false;
      Serial.println(F("TMP116: lost I2C communication; retrying detection"));
    }
    return;
  }
  tmp116ConsecutiveErrors = 0;
  if (raw == 0x8000U) return;  // Power-up value: no conversion finished yet.

  const float c = tmp116DecodeC(raw);
  if (c < -55.0f || c > 125.0f) return;  // Ignore readings outside rated range.
  tmp116TempC = c;
  tmp116HaveSample = true;
  tmp116LastGoodMs = now;
#else
  (void)force;
#endif
}

void tmp116Dump() {
#if HAVE_TMP116
  tmp116Poll(true);  // 'm' attempts a real I2C read, immediately.
  if (!tmp116Ok) {
    Serial.println(F("TMP116: no sensor responding at I2C address 0x48"));
  } else if (!tmp116Fresh()) {
    Serial.println(F("TMP116: detected, waiting for a valid temperature reading"));
  } else {
    Serial.printf("TMP116: %.2f C (I2C 0x%02X; last valid reading %lu ms ago)\n",
                  tmp116TempC, TMP116_ADDR,
                  (unsigned long)(millis() - tmp116LastGoodMs));
  }
#else
  Serial.println(F("TMP116: disabled (HAVE_TMP116 0)"));
#endif
}

void i2cBusClear() {
  if (!i2cLock()) return;
  Wire.end();
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT);
  digitalWrite(PIN_I2C_SCL, HIGH);
  for (int k = 0; k < 9; k++) {
    digitalWrite(PIN_I2C_SCL, LOW);  delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(5);
    if (digitalRead(PIN_I2C_SDA) == HIGH) break;
  }

  pinMode(PIN_I2C_SDA, OUTPUT);
  digitalWrite(PIN_I2C_SDA, LOW);   delayMicroseconds(5);
  digitalWrite(PIN_I2C_SCL, HIGH);  delayMicroseconds(5);
  digitalWrite(PIN_I2C_SDA, HIGH);  delayMicroseconds(5);
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, INPUT_PULLUP);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  i2cUnlock();
}

void i2cScan() {
  Serial.println(F("I2C scan 0x08-0x77:"));
  int found = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (!i2cLock()) { Serial.println(F("  bus busy - try again")); return; }
    Wire.beginTransmission(a);
    bool hit = Wire.endTransmission() == 0;
    i2cUnlock();
    if (hit) {
      Serial.printf("  0x%02X", a);
      if (a == 0x6A || a == 0x6B)      Serial.print(F("   LSM6DSOX (IMU)"));
      else if (a == TMP116_ADDR)       Serial.print(F("   TMP116 address (send m to verify ID)"));
      else if (a >= 0x40 && a <= 0x4F) Serial.print(F("   INA226 address range"));
      Serial.println();
      found++;
    }
    delay(2);
  }
  if (!found) Serial.println(F("  nothing answered - check GND, pull-ups, power"));
}

static bool     jmOk      = false;
static uint8_t  jmFail    __attribute__((unused)) = 0;
static uint32_t jmRetryAt __attribute__((unused)) = 0;
static uint32_t jmMisses  = 0;

struct Jm { bool haveV, haveI; float v, i; } jm;

bool jmBegin() {
  uint16_t id;
  if (!i2cRead16(INA226_ADDR, INA_REG_MANUF, &id)) return false;
  if (id != 0x5449) return false;
  if (!i2cRead16(INA226_ADDR, INA_REG_DIE, &id)) return false;
  if ((id >> 4) != 0x226) return false;

  if (!i2cWrite16(INA226_ADDR, INA_REG_CONFIG, 0x8000)) return false;
  delay(2);
  if (!i2cWrite16(INA226_ADDR, INA_REG_CONFIG, JM_CONFIG)) return false;

#if JM_HAVE_CURRENT
  float currentLsb = JM_I_MAX / 32768.0f;
  float cal        = 0.00512f / (currentLsb * JM_R_SHUNT);
  if (cal >= 1.0f && cal <= 65535.0f) i2cWrite16(INA226_ADDR, INA_REG_CAL, (uint16_t)cal);
#endif

  return true;
}

void jmRead() {
  jm.haveV = jm.haveI = false;

#if HAVE_JOULEMETER
  if (!jmOk) {
    if ((int32_t)(millis() - jmRetryAt) < 0) return;
    jmRetryAt = millis() + 1000;
    jmOk = jmBegin();
    if (!jmOk) return;
    Serial.println(F("JM: INA226 back"));
    jmFail = 0;
  }

  uint16_t rawBus;
  bool okBus = i2cRead16(INA226_ADDR, INA_REG_BUS, &rawBus);

#if JM_HAVE_CURRENT
  uint16_t rawSh;
  bool okSh = i2cRead16(INA226_ADDR, INA_REG_SHUNT, &rawSh);
#endif

  bool alive = okBus && rawBus <= 0x7FFF;

  if (!alive) {
    jmMisses++;
    if (++jmFail >= 2) {
      Serial.printf("JM: no answer, clearing bus (misses=%lu)\n",
                    (unsigned long)jmMisses);
      i2cBusClear();
      jmOk = false;
      jmRetryAt = millis() + 1000;
    }
    return;
  }
  jmFail = 0;

  {
    float v = rawBus * 0.00125f;
    if (v <= JM_V_MAX * 1.05f) { jm.v = v; jm.haveV = true; }
  }

#if JM_HAVE_CURRENT
  if (okSh) {
    int16_t s = (int16_t)rawSh;
    if (s > -32760 && s < 32760) {
      float amps = (s * 0.0000025f) / JM_R_SHUNT;
      if (fabsf(amps) <= JM_I_MAX * 1.25f) { jm.i = amps; jm.haveI = true; }
    }
  }
#endif

  if (!jm.haveV) jmMisses++;
#endif
}

// ============================================================================================
// PPS / UTC
// ============================================================================================
static portMUX_TYPE ppsMux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t  ppsEdgeUs   = 0;
static volatile uint32_t ppsCount    = 0;
static volatile uint32_t ppsRejected = 0;

void IRAM_ATTR ppsIsr() {
  int64_t t = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&ppsMux);
  if (ppsCount != 0 && t - ppsEdgeUs < PPS_MIN_PERIOD_US) ppsRejected = ppsRejected + 1;
  else { ppsEdgeUs = t; ppsCount = ppsCount + 1; }
  portEXIT_CRITICAL_ISR(&ppsMux);
}

static void ppsSnapshot(int64_t *edgeUs, uint32_t *count, uint32_t *rejected) {
  portENTER_CRITICAL(&ppsMux);
  *edgeUs = ppsEdgeUs; *count = ppsCount; *rejected = ppsRejected;
  portEXIT_CRITICAL(&ppsMux);
}

static int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= (m <= 2);
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}
static void civilFromDays(int64_t z, int *y, unsigned *m, unsigned *d) {
  z += 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = (unsigned)(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  *d = doy - (153 * mp + 2) / 5 + 1;
  *m = mp < 10 ? mp + 3 : mp - 9;
  *y = (int)yoe + (int)(era * 400) + (*m <= 2 ? 1 : 0);
}

static void utcIso(int64_t ms, char *out, size_t sz) {
  int64_t s = ms / 1000;
  int milli = (int)(ms % 1000);
  int y; unsigned mo, d;
  civilFromDays(s / 86400, &y, &mo, &d);
  int rem = (int)(s % 86400);
  snprintf(out, sz, "%04d-%02u-%02uT%02d:%02d:%02d.%03dZ",
           y, mo, d, rem / 3600, (rem % 3600) / 60, rem % 60, milli);
}

static bool     utcOk       = false;
static int64_t  utcAnchorUs = 0;
static int64_t  utcAnchorMs = 0;
static bool     utcHaveLast = false;
static int64_t  utcLastSec  = 0;
static uint32_t utcLastCnt  = 0;
static uint32_t utcRejects  = 0;
static int32_t  utcDelayMs  = -1;

void utcPoll() {
  if (!gps.date.isUpdated()) return;
  const int64_t nowUs = esp_timer_get_time();

  const int      yr = gps.date.year();
  const unsigned mo = gps.date.month(), dy = gps.date.day();
  const unsigned hh = gps.time.hour(), mi = gps.time.minute(), ss = gps.time.second();
  const unsigned cs = gps.time.centisecond();

  if (!gps.location.isValid() || gps.location.age() > 1000) return;

  if (cs != 0) return;

  if (yr < 2024 || yr > 2099 || mo < 1 || mo > 12 || dy < 1 || dy > 31 ||
      hh > 23 || mi > 59 || ss > 59) { utcRejects++; return; }

  int64_t edgeUs; uint32_t cnt, rej;
  ppsSnapshot(&edgeUs, &cnt, &rej);
  const int64_t sinceEdge = nowUs - edgeUs;
  if (cnt == 0 || sinceEdge < 0 || sinceEdge > 900000) { utcRejects++; return; }
  if (utcHaveLast && cnt == utcLastCnt) return;

  const int64_t sec = daysFromCivil(yr, mo, dy) * 86400LL +
                      (int64_t)hh * 3600 + (int64_t)mi * 60 + (int64_t)ss +
                      UTC_SECOND_OFFSET;

  bool consistent = utcHaveLast && (int64_t)(uint32_t)(cnt - utcLastCnt) == (sec - utcLastSec);
  if (utcHaveLast && !consistent) { utcRejects++; utcOk = false; }

  utcHaveLast = true; utcLastSec = sec; utcLastCnt = cnt;
  utcDelayMs  = (int32_t)(sinceEdge / 1000);
  if (consistent) {
    utcAnchorUs = edgeUs;
    utcAnchorMs = sec * 1000;
    utcOk = true;
  }
}

bool utcMsAt(int64_t us, int64_t *ms) {
  if (!utcOk) return false;
  int64_t d = us - utcAnchorUs;
  if (d > UTC_MAX_AGE_US || d < -UTC_MAX_AGE_US) return false;
  *ms = utcAnchorMs + (d >= 0 ? d + 500 : d - 500) / 1000;
  return true;
}

static uint32_t imuCount = 0;
static volatile uint32_t imuDrops = 0, imuMisses = 0;

void utcDump() {
  int64_t edgeUs, now = esp_timer_get_time(); uint32_t cnt, rej;
  ppsSnapshot(&edgeUs, &cnt, &rej);
  if (cnt) Serial.printf("PPS : %lu edges, %lu rejected as noise, newest %.3f s ago\n",
                         (unsigned long)cnt, (unsigned long)rej, (now - edgeUs) / 1e6);
  else     Serial.printf("PPS : no edges yet (%lu rejected) - needs a GPS fix, and GPIO%d wired\n",
                         (unsigned long)rej, PIN_PPS);
  Serial.printf("UTC : %s, %lu candidate anchors refused, last NMEA-after-edge delay %ld ms\n",
                utcOk ? "locked" : "NOT locked", (unsigned long)utcRejects, (long)utcDelayMs);
  int64_t ms;
  if (utcMsAt(now, &ms)) {
    char s[32]; utcIso(ms, s, sizeof s);
    Serial.printf("      now = %s   <- compare with a network-synced clock\n", s);
  } else Serial.println(F("      now = (no UTC)"));
  Serial.printf("GPS : %.1f new fixes/s measured (%d asked; 'g' for more)  speed %s\n", gpsHz, GPS_RATE_HZ,
                gps.speed.isValid() ? (String(gps.speed.kmph(), 2) + " km/h").c_str() : "no fix");
  Serial.printf("BOOT: id %lu\n", (unsigned long)bootId);
  Serial.printf("IMU : %lu samples, %.1f Hz average, %lu missed reads, %lu dropped (queue full)\n",
                (unsigned long)imuCount, now > 0 ? imuCount / (now / 1e6) : 0.0,
                (unsigned long)imuMisses, (unsigned long)imuDrops);
}

// ============================================================================================
// IMU
// ============================================================================================
static QueueHandle_t imuQ = NULL;
static volatile bool imuPaused = false;
static ImuRaw imuLatest;
static bool   imuHaveLatest = false;

static void imuUnits(const ImuRaw &s, float *out) {
  for (int k = 0; k < 3; k++) {
    out[k]     = s.v[3 + k] * ACC_MPS2_PER_LSB;
    out[3 + k] = s.v[k]     * GYR_DPS_PER_LSB;
  }
}

void imuPollOnce(int64_t t) {
  static int64_t lastUs = 0;
  static uint8_t fail = 0;
  static int64_t clearAt = 0;
  if (imuPaused) return;
  if (lastUs != 0 && t - lastUs < (1000000LL / IMU_HZ) / 2) return;
  lastUs = t;

  uint8_t b[12];
  ImuRaw s;
  bool good = i2cReadBytes(IMU_ADDR, IMU_REG_OUT, b, sizeof b);
  if (good) {
    for (int k = 0; k < 6; k++)
      s.v[k] = (int16_t)(((uint16_t)b[2 * k + 1] << 8) | b[2 * k]);
    s.us = t;
    if (s.v[3] == 0 && s.v[4] == 0 && s.v[5] == 0) good = false;
  }
  if (!good) {
    imuMisses = imuMisses + 1;
    if (++fail >= 20 && t >= clearAt) {
      i2cBusClear();
      fail = 0;
      clearAt = t + 1000000;
    }
    return;
  }
  fail = 0;
  if (xQueueSend(imuQ, &s, 0) != pdTRUE) imuDrops = imuDrops + 1;
}

void imuTask(void *) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / IMU_HZ);
  for (;;) {
    vTaskDelayUntil(&last, period);
    imuPollOnce(esp_timer_get_time());
  }
}

bool imuSelfCheck() {
  delay(60);
  sensors_event_t a, g, t;
  if (!i2cLock()) return false;
  imu.getEvent(&a, &g, &t);
  i2cUnlock();
  uint8_t b[12];
  if (!i2cReadBytes(IMU_ADDR, IMU_REG_OUT, b, sizeof b)) {
    Serial.println(F("IMU: raw burst read failed"));
    return false;
  }
  ImuRaw s;
  for (int k = 0; k < 6; k++) s.v[k] = (int16_t)(((uint16_t)b[2 * k + 1] << 8) | b[2 * k]);
  float u[6];
  imuUnits(s, u);
  float d = fmaxf(fabsf(u[0] - a.acceleration.x),
            fmaxf(fabsf(u[1] - a.acceleration.y), fabsf(u[2] - a.acceleration.z)));
  Serial.printf("IMU: raw decode vs driver, worst accel difference %.3f m/s^2\n", d);
  if (!(d < 1.5f)) {
    Serial.println(F("IMU: raw decode DISAGREES with the driver — IMU switched off, "
                     "accel/gyro will be OMITTED. Check IMU_REG_OUT and the scale constants."));
    return false;
  }
  return true;
}

// ============================================================================================
// HTTP — dashboard page, plan, commands, live feed
// ============================================================================================
void sendGzipPage(WiFiClient &c) {
#ifndef HAVE_WEBAPP
  sendText(c, "200 OK", "text/html",
           "<!doctype html><meta name=viewport content='width=device-width'>"
           "<h3>UTSM telemetry</h3>"
           "<p>The dashboard is not in this build: webapp.h was missing from the "
           "sketch folder when it was compiled.</p>"
           "<p>The live data feed is still running at <a href='/events'>/events</a>.</p>");
  return;
#else
  c.print(F("HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=utf-8\r\n"
            "Content-Encoding: gzip\r\n"
            "Cache-Control: no-cache\r\n"
            "Connection: close\r\nContent-Length: "));
  c.print(INDEX_HTML_GZ_LEN);
  c.print(F("\r\n\r\n"));

  const size_t CH = 1024;
  const uint32_t t0 = millis();
  for (size_t i = 0; i < INDEX_HTML_GZ_LEN && c.connected() && millis() - t0 < 5000; i += CH) {
    size_t n = min(CH, (size_t)(INDEX_HTML_GZ_LEN - i));
    if (c.write(INDEX_HTML_GZ + i, n) != n) break;
    gpsPump();                // 10 fixes a second keep coming while a phone loads the page
    delay(0);
  }
#endif
}

void sendPlan(WiFiClient &c) {
#ifndef HAVE_PLAN
  sendText(c, "404 Not Found", "text/plain", "no plan in this firmware");
#else
  const size_t total = sizeof(PLAN_JSON) - 1;
  c.print(F("HTTP/1.1 200 OK\r\n"
            "Content-Type: application/json\r\n"
            "Cache-Control: no-cache\r\n"
            "Connection: close\r\nContent-Length: "));
  c.print((unsigned)total);
  c.print(F("\r\n\r\n"));

  const size_t CH = 1024;
  const uint32_t t0 = millis();
  for (size_t i = 0; i < total && c.connected() && millis() - t0 < 3000; i += CH) {
    size_t n = min(CH, (size_t)(total - i));
    if (c.write((const uint8_t *)PLAN_JSON + i, n) != n) break;
    gpsPump();
    delay(0);
  }
#endif
}

void sendText(WiFiClient &c, const char *status, const char *type, const String &body) {
  c.printf("HTTP/1.1 %s\r\nContent-Type: %s\r\nCache-Control: no-cache\r\n"
           "Connection: close\r\nContent-Length: %u\r\n\r\n",
           status, type, (unsigned)body.length());
  c.print(body);
}

String helloJson() {
  String s = "{\"hello\":1,\"name\":\"" AP_SSID "\",\"fw\":\"" FW_NAME "\"";
  s += ",\"chip\":\"ESP32-D0WD-V3\"";
  s += ",\"hz\":" + String(SAMPLE_HZ);
  s += ",\"imuHz\":" + String(IMU_HZ);
  if (bootId) s += ",\"boot\":" + String((unsigned long)bootId);
#ifdef HAVE_PLAN
  s += ",\"plan\":\"" PLAN_ID "\"";
#else
  s += ",\"plan\":null";
#endif
  s += ",\"heap\":" + String((unsigned)ESP.getFreeHeap());
  s += ",\"clients\":" + String(sseCount());
  s += sdOk   ? ",\"sd\":\"logging\"" : ",\"sd\":null";       // kept for older dashboards
  s += ",\"sdState\":\"" + String(sdStateStr()) + "\"";
  s += SD_LOG_RUNS ? ",\"sdMode\":\"runs\"" : ",\"sdMode\":\"boot\"";
  if (sdName[0]) s += ",\"sdFile\":\"" + String(sdName) + "\"";
  s += ",\"sdRows\":" + String((unsigned long)sdRows);
  s += ",\"gpsHz\":" + String(gpsHz, 1);
  s += ",\"gpsSet\":" + String(GPS_RATE_HZ);
  s += ",\"gpsOut\":" + String(gpsOutHz, 1);
  s += ",\"gpsBaud\":" + String((unsigned long)gpsBaud);
  s += ",\"gpsCfg\":\"" + String(gpsCfg) + "\"";
  if (gpsMsg[0]) s += ",\"gpsMsg\":\"" + String(gpsMsg) + "\"";
  if (runArmed && runResumed) s += ",\"resumed\":\"" + String(runResumeWhy) + "\"";
  s += jmOk   ? ",\"jm\":\"ina226\""  : ",\"jm\":null";
  s += canOk  ? ",\"can\":\"0x203_0x204\"" : ",\"can\":null";
  s += loraOk ? ",\"lora\":\"tx\""    : ",\"lora\":null";
#if HAVE_TMP116
  s += tmp116Ok ? ",\"tmp116\":\"i2c\"" : ",\"tmp116\":null";
  if (tmp116Ok) s += ",\"tmp116Addr\":" + String((unsigned)TMP116_ADDR);
#endif
  s += ",\"jmMiss\":" + String((unsigned long)jmMisses);
  s += ",\"loraTx\":" + String((unsigned long)loraPackets);
  s += ",\"loraBusy\":" + String((unsigned long)loraBusySkips);
  s += ",\"loraErr\":" + String((unsigned long)loraErrors);
#if HAVE_LORA
  s += ",\"loraVer\":" + String(LORA_PKT_VERSION);
#endif
  s += ",\"cfg\":{";
  auto f = [](float v) { return isNan(v) ? String("null") : String(v, 2); };
  s += "\"bandLo\":"  + f(cfg.bandLo)   + ",\"bandHi\":"  + f(cfg.bandHi);
  s += ",\"budgetWh\":" + f(cfg.budgetWh) + ",\"eventKm\":" + f(cfg.eventKm);
  s += ",\"leaveM\":" + f(cfg.leaveM)   + ",\"returnM\":" + f(cfg.returnM);
  s += ",\"minLapS\":" + f(cfg.minLapS) + "}}";
  return s;
}

int sseCount() { int n = 0; for (int i = 0; i < MAX_SSE; i++) if (sse[i] && sse[i].connected()) n++; return n; }

void addSse(WiFiClient &c) {
  for (int i = 0; i < MAX_SSE; i++) {
    if (!sse[i] || !sse[i].connected()) {
      sse[i] = c;
      sse[i].print(F("HTTP/1.1 200 OK\r\n"
                     "Content-Type: text/event-stream\r\n"
                     "Cache-Control: no-cache\r\n"
                     "Connection: keep-alive\r\n"
                     "Access-Control-Allow-Origin: *\r\n"
                     "X-Accel-Buffering: no\r\n\r\n"));
      sse[i].print("retry: 1500\ndata: " + helloJson() + "\n\n");
      return;
    }
  }
  sendText(c, "503 Service Unavailable", "text/plain", "too many viewers");
  c.stop();
}

void sseBroadcast(const char *json) {
  for (int i = 0; i < MAX_SSE; i++) {
    if (sse[i] && sse[i].connected()) { sse[i].print("data: "); sse[i].print(json); sse[i].print("\n\n"); }
    else if (sse[i]) { sse[i].stop(); }
  }
}

String qparam(const String &q, const String &key) {
  int i = q.indexOf(key + "=");
  while (i > 0 && q[i - 1] != '&' && q[i - 1] != '?') i = q.indexOf(key + "=", i + 1);
  if (i < 0) return "";
  int s = i + key.length() + 1, e = q.indexOf('&', s);
  return q.substring(s, e < 0 ? q.length() : e);
}
float qfloat(const String &q, const String &key, float dflt) {
  String v = qparam(q, key);
  if (v.length() == 0) return dflt;
  if (v == "null" || v == "NaN") return NAN;
  return v.toFloat();
}

void handleCmd(WiFiClient &c, const String &q) {
  String r = qparam(q, "run");
  if (r == "start") {
    // A second Start while armed (another phone, a double tap) starts a fresh run and file.
    if (runArmed) sdRunStop();
    runArmed = true; runArmT = millis(); runResumed = false;
    runMem.magic = RUNMEM_MAGIC; runMem.armed = 1; runMem.inv = ~1u;
    sdRunStart("");
  } else if (r == "stop") {
    if (runArmed) sdRunStop();
    runArmed = false; runResumed = false;
    runMem.magic = RUNMEM_MAGIC; runMem.armed = 0; runMem.inv = ~0u;
  }
  if (qparam(q, "set").length()) {
    cfg.bandLo   = qfloat(q, "bandLo",   cfg.bandLo);
    cfg.bandHi   = qfloat(q, "bandHi",   cfg.bandHi);
    cfg.budgetWh = qfloat(q, "budgetWh", cfg.budgetWh);
    cfg.eventKm  = qfloat(q, "eventKm",  cfg.eventKm);
    cfg.leaveM   = qfloat(q, "leaveM",   cfg.leaveM);
    cfg.returnM  = qfloat(q, "returnM",  cfg.returnM);
    cfg.minLapS  = qfloat(q, "minLapS",  cfg.minLapS);
    cfgSave();
  }
  sendText(c, "200 OK", "application/json", helloJson());
}

void handleHttp() {
  WiFiClient c = server.available();
  if (!c) return;

  uint32_t t0 = millis();
  String line;
  while (c.connected() && millis() - t0 < 400) {
    if (!c.available()) { gpsPump(); delay(1); continue; }
    char ch = c.read();
    if (ch == '\n') break;
    if (ch != '\r' && line.length() < 220) line += ch;
  }
  while (c.available() && millis() - t0 < 500) c.read();

  int sp1 = line.indexOf(' '), sp2 = line.indexOf(' ', sp1 + 1);
  if (sp1 < 0 || sp2 < 0) { c.stop(); return; }
  String url = line.substring(sp1 + 1, sp2);
  String path = url, query = "";
  int qm = url.indexOf('?');
  if (qm >= 0) { path = url.substring(0, qm); query = url.substring(qm + 1); }

  if (path == "/events") { addSse(c); return; }
  if (path == "/cmd")    { handleCmd(c, query); c.stop(); return; }
  if (path == "/plan.json") { sendPlan(c); c.stop(); return; }
  if (path == "/" || path == "/index.html") { sendGzipPage(c); c.stop(); return; }

#if CAPTIVE_PORTAL
  c.print(F("HTTP/1.1 302 Found\r\nLocation: http://192.168.4.1/\r\n"
            "Connection: close\r\nContent-Length: 0\r\n\r\n"));
#else
  if (path.indexOf("hotspot-detect") >= 0 || path.indexOf("ncsi") >= 0 ||
      path.indexOf("connecttest") >= 0)
    sendText(c, "200 OK", "text/html",
             "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  else if (path.indexOf("generate_204") >= 0 || path.indexOf("gen_204") >= 0)
    c.print(F("HTTP/1.1 204 No Content\r\nContent-Length: 0\r\n"
              "Connection: close\r\n\r\n"));
  else
    sendText(c, "404 Not Found", "text/plain", "not found");
#endif
  c.stop();
}

int staRssi() {
  wifi_sta_list_t sta;
  if (esp_wifi_ap_get_sta_list(&sta) != ESP_OK || sta.num == 0) return 0;
  return sta.sta[0].rssi;
}

struct Sample { bool have; float ax, ay, az, gx, gy, gz; } smp;

void readImu() {
  smp.have = false;
  if (!imuHaveLatest) return;
  if (esp_timer_get_time() - imuLatest.us > (int64_t)IMU_FRESH_MS * 1000) return;
  float u[6];
  imuUnits(imuLatest, u);
  smp.ax = u[0]; smp.ay = u[1]; smp.az = u[2];
  smp.gx = u[3]; smp.gy = u[4]; smp.gz = u[5];
  smp.have = true;
}

// ============================================================================================
// LORA (LoRa team's code). Version 1 is transmit.ino's format, byte for byte. Version 2
// (LORA_SEND_RPM 1) keeps every version-1 field at the same offset and appends RPM at byte 80,
// so a receiver only has to accept 82 bytes / version 2 and read two more bytes.
// Same airtime: at SF7 / 250 kHz / CR 4/5, 80 and 82 bytes both come to 24 payload symbol
// blocks (~72 ms on air).
// ============================================================================================
#if HAVE_LORA
enum : uint16_t {
  LORA_F_IMU      = 1u << 0,
  LORA_F_GPS_POS  = 1u << 1,
  LORA_F_ALT      = 1u << 2,
  LORA_F_SPEED    = 1u << 3,
  LORA_F_SATS     = 1u << 4,
  LORA_F_HDOP     = 1u << 5,
  LORA_F_VOLTS    = 1u << 6,
  LORA_F_AMPS     = 1u << 7,
  LORA_F_RUN      = 1u << 8,
  LORA_F_UTC      = 1u << 9,
  LORA_F_RPM      = 1u << 10    // version 2 only: rpm field is a real reading
};

struct __attribute__((packed)) LoraTelemetry {
  uint16_t magic;
  uint8_t  version;
  uint16_t flags;
  uint16_t seq;
  uint32_t millis32;
  float    ax, ay, az;
  float    gx, gy, gz;
  int32_t  latE7, lonE7;
  float    altM;
  float    speedKmh;
  uint8_t  sats;
  float    hdop;
  float    volts, amps;
  uint32_t armT;
  uint32_t bootId;
  int64_t  utcMs;
#if LORA_SEND_RPM
  uint16_t rpm;       // v2: motor RPM exactly as the STM32 sends it on 0x203. Valid only with LORA_F_RPM
#endif
};

static_assert(sizeof(LoraTelemetry) < 255, "LoRa packet too large");
static_assert(sizeof(LoraTelemetry) == (LORA_SEND_RPM ? 82 : 80),
              "LoRa air format changed — the receiver must change with it");
#if LORA_SEND_RPM
static_assert(offsetof(LoraTelemetry, rpm) == 80, "RPM must sit after every version-1 field");
#endif
#endif

bool loraBegin() {
#if HAVE_LORA
  pinMode(PIN_LORA_CS, OUTPUT);
  digitalWrite(PIN_LORA_CS, HIGH);
  pinMode(PIN_LORA_DIO1, INPUT);

  int16_t state = radio.begin(LORA_FREQ_HZ / 1000000.0f,
                              LORA_BW_HZ / 1000.0f, LORA_SF,
                              LORA_CR_DENOM, LORA_SYNC_WORD,
                              LORA_TX_POWER_DBM, 8,
                              LORA_TCXO_VOLTAGE, LORA_USE_LDO);
  if (state == RADIOLIB_ERR_NONE)
    state = radio.setDio2AsRfSwitch(LORA_DIO2_RF_SWITCH);
  if (state == RADIOLIB_ERR_NONE) {
    radio.setRfSwitchPins(PIN_LORA_RXEN, PIN_LORA_TXEN);
    state = radio.explicitHeader();
  }
  if (state == RADIOLIB_ERR_NONE) state = radio.setCRC(2);
  if (state == RADIOLIB_ERR_NONE) state = radio.invertIQ(false);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa: SX1262 initialization failed, RadioLib code %d\n", (int)state);
    return false;
  }
  loraTxActive = false;
  Serial.printf("LoRa: SX1262 TX ready %.3f MHz, SF%d, BW %ld, CR 4/%d, %d dBm, packet v%d, %u bytes\n",
                LORA_FREQ_HZ / 1000000.0, LORA_SF, (long)LORA_BW_HZ,
                LORA_CR_DENOM, LORA_TX_POWER_DBM, LORA_PKT_VERSION, (unsigned)sizeof(LoraTelemetry));
#if LORA_SEND_RPM
  Serial.println(F("LoRa: packet v2 carries motor RPM — the receiver must be updated to accept v2 / 82 bytes"));
#endif
  return true;
#else
  return false;
#endif
}

// Service async transmission every loop; no sensor sampling or SPI in an ISR.
void loraPoll() {
#if HAVE_LORA
  if (!loraOk || !loraTxActive) return;
  const bool completed = digitalRead(PIN_LORA_DIO1) == HIGH;
  if (!completed && millis() - loraTxStarted < LORA_TX_TIMEOUT_MS) return;
  const int16_t state = radio.finishTransmit();
  loraTxActive = false;
  if (completed && state == RADIOLIB_ERR_NONE) {
    ++loraPackets;  // Radio TxDone, not an acknowledgment from the receiver.
  } else {
    ++loraErrors;
    Serial.printf("LoRa: TX %s, cleanup code %d\n",
                  completed ? "cleanup failed" : "timed out", (int)state);
  }
  if (state != RADIOLIB_ERR_NONE) loraOk = false;
#endif
}

void loraSendTelemetry(uint16_t packetSeq) {
#if HAVE_LORA
  if (!loraOk) return;
  uint32_t now = millis();
  // 30 ms slack: samples follow GPS fixes now, so they are ~100 ms apart, not exactly 100.
  if (now - lastLoraTx < (1000UL / LORA_TX_HZ) - 30) return;
  if (loraTxActive) { loraBusySkips++; return; }
  lastLoraTx = now;

  LoraTelemetry p = {};
  p.magic    = 0x5554;
  p.version  = LORA_PKT_VERSION;
  p.seq      = packetSeq;
  p.millis32 = now;
  p.bootId   = bootId;

  if (smp.have) {
    p.flags |= LORA_F_IMU;
    p.ax = smp.ax; p.ay = smp.ay; p.az = smp.az;
    p.gx = smp.gx; p.gy = smp.gy; p.gz = smp.gz;
  }
  if (gps.location.isValid() && gps.location.age() < 3000) {
    p.flags |= LORA_F_GPS_POS;
    p.latE7 = (int32_t)llround(gps.location.lat() * 10000000.0);
    p.lonE7 = (int32_t)llround(gps.location.lng() * 10000000.0);
  }
  if (gps.altitude.isValid() && gps.altitude.age() < 3000) {
    p.flags |= LORA_F_ALT;
    p.altM = gps.altitude.meters();
  }
  if (gps.speed.isValid() && gps.speed.age() < 3000) {
    p.flags |= LORA_F_SPEED;
    p.speedKmh = gps.speed.kmph();
  }
  if (gps.satellites.isValid()) {
    p.flags |= LORA_F_SATS;
    uint32_t satCount = gps.satellites.value();
    if (satCount > 255) satCount = 255;
    p.sats = (uint8_t)satCount;
  }
  if (gps.hdop.isValid()) {
    p.flags |= LORA_F_HDOP;
    p.hdop = gps.hdop.hdop();
  }
#if HAVE_JOULEMETER
  if (jm.haveV) { p.flags |= LORA_F_VOLTS; p.volts = jm.v; }
  if (jm.haveI) { p.flags |= LORA_F_AMPS;  p.amps  = jm.i; }
#endif
  if (runArmed) { p.flags |= LORA_F_RUN; p.armT = runArmT; }
  int64_t utc;
  if (utcMsAt(esp_timer_get_time(), &utc)) { p.flags |= LORA_F_UTC; p.utcMs = utc; }
#if LORA_SEND_RPM && HAVE_CAN
  // Same freshness rule as the phone packet: no 0x203 frame in CAN_FRESH_MS = no flag, not 0.
  if (canHaveRpm()) { p.flags |= LORA_F_RPM; p.rpm = canRpm; }
#endif

  // RadioLib copies the payload into the radio FIFO before returning.
  // DIO1 reports TxDone; loraPoll() releases the RF switch and counts it.
  const int16_t state = radio.startTransmit((const uint8_t *)&p, sizeof(p));
  if (state == RADIOLIB_ERR_NONE) {
    loraTxActive = true;
    loraTxStarted = millis();
  } else {
    ++loraErrors;
    const int16_t cleanup = radio.finishTransmit();
    if (cleanup != RADIOLIB_ERR_NONE) loraOk = false;
    Serial.printf("LoRa: start TX failed, RadioLib code %d\n", (int)state);
  }
#else
  (void)packetSeq;
#endif
}

void loraDump() {
#if HAVE_LORA
  Serial.printf("LoRa: %s  sent=%lu  skipped(busy)=%lu  errors=%lu  rate=%d Hz  %.3f MHz SF%d  packet v%d (%u bytes%s)\n",
                loraOk ? "running" : "STOPPED (init failed or a TX error - reboot to retry)",
                (unsigned long)loraPackets, (unsigned long)loraBusySkips,
                (unsigned long)loraErrors, LORA_TX_HZ, LORA_FREQ_HZ / 1000000.0, LORA_SF,
                LORA_PKT_VERSION, (unsigned)sizeof(LoraTelemetry), LORA_SEND_RPM ? ", with RPM" : "");
#else
  Serial.println(F("LoRa: compiled out (HAVE_LORA 0)"));
#endif
}

// ============================================================================================
// PACKET, LOGS
// ============================================================================================
void buildPacket(char *buf, size_t sz, uint16_t packetSeq) {
  size_t n = 0;
  appendf(buf, sz, &n, "{\"t\":%lu,\"seq\":%u", (unsigned long)millis(), (unsigned)packetSeq);

  if (smp.have)
    appendf(buf, sz, &n,
      ",\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f",
      smp.ax, smp.ay, smp.az, smp.gx, smp.gy, smp.gz);

  if (gps.location.isValid() && gps.location.age() < 3000) {
    appendf(buf, sz, &n, ",\"lat\":%.6f,\"lon\":%.6f",
            gps.location.lat(), gps.location.lng());
    // fn = which fix this is (counts up by one per new fix), fa = how old it is in ms. The phone
    // uses them to tell a new fix from a repeated one and to time it exactly, at any GPS rate.
    appendf(buf, sz, &n, ",\"fn\":%lu,\"fa\":%lu", (unsigned long)gpsFixN, (unsigned long)gps.location.age());
  }
  if (gps.altitude.isValid()  && gps.altitude.age()  < 3000)
    appendf(buf, sz, &n, ",\"alt\":%.1f", gps.altitude.meters());
  if (gps.speed.isValid()     && gps.speed.age()     < 3000)
    appendf(buf, sz, &n, ",\"spd\":%.2f", gps.speed.kmph());
  if (gps.satellites.isValid())
    appendf(buf, sz, &n, ",\"sats\":%d", (int)gps.satellites.value());
  if (gps.hdop.isValid())
    appendf(buf, sz, &n, ",\"hdop\":%.1f", gps.hdop.hdop());

#if HAVE_JOULEMETER
  if (jm.haveV) appendf(buf, sz, &n, ",\"v\":%.3f", jm.v);
  if (jm.haveI) appendf(buf, sz, &n, ",\"i\":%.3f", jm.i);
#endif

#if HAVE_CAN
  // Omit stale CAN measurements instead of reporting last-known values as live.
  if (canHaveRpm()) appendf(buf, sz, &n, ",\"rpm\":%u", (unsigned)canRpm);
  if (canHaveCurrent()) {
    appendf(buf, sz, &n, ",\"motor_a\":%.2f,\"input_a_est\":%.2f",
            canMotorA, canInputA);
    appendf(buf, sz, &n, ",\"duty_pct\":%u,\"stop_reason\":%u",
            (unsigned)canDutyPct, (unsigned)canStopReason);
  }
#endif

#if HAVE_TMP116
  // Real TMP116 measurement, not a simulated or CAN-derived value.
  if (tmp116Fresh()) {
    appendf(buf, sz, &n, ",\"tmp116_temp_c\":%.4f", tmp116TempC);
    appendf(buf, sz, &n, ",\"tmp116_age_ms\":%lu",
            (unsigned long)(millis() - tmp116LastGoodMs));
  }
#endif

  if (sdState == SD_ST_WRITEERR) appendf(buf, sz, &n, ",\"sdErr\":1");
#if SD_LOGGING
  // The SD state changes at Start / Stop, long after the hello frame, so it rides in every packet.
  appendf(buf, sz, &n, ",\"sdSt\":\"%s\"", sdStateStr());
  if (sdState == SD_ST_LOGGING && sdName[0]) appendf(buf, sz, &n, ",\"sdF\":\"%s\"", sdName);
#endif
  appendf(buf, sz, &n, ",\"run\":%d", runArmed ? 1 : 0);
  if (runArmed) appendf(buf, sz, &n, ",\"armT\":%lu", (unsigned long)runArmT);
  int r = staRssi();
  if (r) appendf(buf, sz, &n, ",\"rssi\":%d", r);
  appendf(buf, sz, &n, "}");
}

void logRow() {
#if SD_LOGGING
  if (!sdOk || !logFile) return;
  char row[352];
  size_t n = 0;
  const int64_t nowUs = esp_timer_get_time();
  appendf(row, sizeof row, &n, "%lu,", (unsigned long)(uint32_t)(nowUs / 1000));

  if (smp.have)
    appendf(row, sizeof row, &n, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,",
            smp.ax, smp.ay, smp.az, smp.gx, smp.gy, smp.gz);
  else
    appendf(row, sizeof row, &n, ",,,,,,");

  if (gps.location.isValid())
    appendf(row, sizeof row, &n, "%.6f,%.6f,", gps.location.lat(), gps.location.lng());
  else
    appendf(row, sizeof row, &n, "0.000000,0.000000,");

  if (gps.altitude.isValid()) appendf(row, sizeof row, &n, "%.1f,", gps.altitude.meters());
  else                        appendf(row, sizeof row, &n, ",");

  if (gps.speed.isValid())    appendf(row, sizeof row, &n, "%.2f,", gps.speed.kmph());
  else                        appendf(row, sizeof row, &n, ",");

  if (gps.satellites.isValid()) appendf(row, sizeof row, &n, "%d,", (int)gps.satellites.value());
  else                          appendf(row, sizeof row, &n, ",");

  if (jm.haveV) appendf(row, sizeof row, &n, "%.3f,", jm.v);
  else          appendf(row, sizeof row, &n, ",");

  if (jm.haveI) appendf(row, sizeof row, &n, "%.3f,", jm.i);
  else          appendf(row, sizeof row, &n, ",");

  // CAN Motor RPM column: writes empty field if no recent 0x203 message
  if (canHaveRpm()) appendf(row, sizeof row, &n, "%u,", (unsigned)canRpm);
  else              appendf(row, sizeof row, &n, ",");

  // CAN 0x204: four columns (motor A, estimated input A, duty %, stop reason).
  // Leave all four empty when the current frame is absent or stale.
  if (canHaveCurrent())
    appendf(row, sizeof row, &n, "%.2f,%.2f,%u,%u,", canMotorA, canInputA,
            (unsigned)canDutyPct, (unsigned)canStopReason);
  else
    appendf(row, sizeof row, &n, ",,,,");

  int64_t utcMs;
  if (utcMsAt(nowUs, &utcMs)) appendf(row, sizeof row, &n, "%lld,", (long long)utcMs);
  else                        appendf(row, sizeof row, &n, ",");

  if (bootId) appendf(row, sizeof row, &n, "%lu", (unsigned long)bootId);

  // GpsFix counts up by one per new fix, so a reader can tell new fixes from repeated ones at
  // any GPS rate; GpsAge_ms is how old the position in this row is.
  if (gps.location.isValid() && gps.location.age() < 3000)
    appendf(row, sizeof row, &n, ",%lu,%lu", (unsigned long)gpsFixN, (unsigned long)gps.location.age());
  else
    appendf(row, sizeof row, &n, ",,");

  // Append a new column at the end to preserve the original CSV column positions.
  if (tmp116Fresh()) appendf(row, sizeof row, &n, ",%.4f", tmp116TempC);
  else               appendf(row, sizeof row, &n, ",");

  if (logFile.println(row) == 0) {
    sdWriteFails++;
    if (++sdFailRun >= 5) {                    // card pulled out, full, or failing: stop trying
      sdState = SD_ST_WRITEERR; sdOk = false; imuLogOk = false;
      Serial.println(F("SD  : writes failing (card removed or full?) — logging stopped. Reboot with a good card."));
      return;
    }
  } else { sdFailRun = 0; sdRows++; }
  static uint32_t lastFlush = 0;
  if (millis() - lastFlush > 2000) { logFile.flush(); lastFlush = millis(); }
#endif
}

void imuLogRow(const ImuRaw &s) {
#if SD_LOGGING
  if (!imuLogOk || !imuFile) return;
  float u[6];
  imuUnits(s, u);
  char row[128];
  size_t n = 0;
  appendf(row, sizeof row, &n, "%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,",
          (unsigned long)(uint32_t)(s.us / 1000), u[0], u[1], u[2], u[3], u[4], u[5]);
  int64_t utcMs;
  if (utcMsAt(s.us, &utcMs)) appendf(row, sizeof row, &n, "%lld,", (long long)utcMs);
  else                       appendf(row, sizeof row, &n, ",");
  if (bootId) appendf(row, sizeof row, &n, "%lu", (unsigned long)bootId);
  imuFile.println(row);
  static uint32_t lastFlush = 0;
  if (millis() - lastFlush > 2000) { imuFile.flush(); lastFlush = millis(); }
#else
  (void)s;
#endif
}

void imuDrain() {
  if (!imuQ) return;
  ImuRaw s;
  while (xQueueReceive(imuQ, &s, 0) == pdTRUE) {
    imuLatest = s;
    imuHaveLatest = true;
    imuCount++;
    imuLogRow(s);
  }
}

// ---- SD card: mount at power-on; with SD_LOG_RUNS 1, a file pair per run ---------------------
static int sdNext __attribute__((unused)) = -1;     // next data_NN number to try; -1 = search from 00
__attribute__((unused)) static bool sdMount() {
#if SD_LOGGING
  if (!SD.begin(PIN_SD_CS, SPI) || SD.cardType() == CARD_NONE) {
    SD.end();
    sdState = SD_ST_NOCARD;
    return false;
  }
  SD.mkdir("/Elec_Test");
  sdState = SD_ST_READY;
  sdNext = -1;
  return true;
#else
  return false;
#endif
}

// Opens the next free data_NN.csv / imu_NN.csv and writes their headers. `why` goes into the
// first line (e.g. "resumed after a brownout reset").
__attribute__((unused)) static bool sdOpenFiles(const char *why) {
#if SD_LOGGING
  char path[32], ipath[32];
  // The search starts where the last one ended, so Start run stays quick on a card with many runs.
  int i = sdNext < 0 ? 0 : sdNext;
  for (; i < 1000; i++) {
    snprintf(path,  sizeof path,  "/Elec_Test/data_%02d.csv", i);
    snprintf(ipath, sizeof ipath, "/Elec_Test/imu_%02d.csv",  i);
    if (!SD.exists(path) && !SD.exists(ipath)) break;
  }
  sdNext = i + 1;
  logFile = SD.open(path, FILE_WRITE);
  if (!logFile) {
    sdState = SD_ST_NOFILE;
    Serial.println(F("SD  : card found, but no log file could be opened (full? write-protected?)"));
    return false;
  }
  sdOk = true; sdState = SD_ST_LOGGING; sdRows = 0; sdFailRun = 0;
  snprintf(sdName, sizeof sdName, "%s", path + 11);    // after "/Elec_Test/"

  char board[16];
  boardIdStr(board, sizeof board);
  logFile.printf("# " FW_NAME " · board=%s", board);
  if (bootId) logFile.printf(" · boot_id=%lu", (unsigned long)bootId);
  else        logFile.print(" · boot_id=unknown");
  logFile.printf(" · sample_hz=%d · gps_hz=%.1f · gps_set=%d · imu_hz=%d · imu_file=%s · accel_range=4g · gyro_range=250dps"
                 " · cal_applied=0 · accel_offset_mps2=%.4f,%.4f,%.4f"
                 " · utc=gps_pps(offset_s=%d)"
                 " · jm=%s · jm_current=%d · can=%s",
                 SAMPLE_HZ, gpsOutHz, GPS_RATE_HZ, IMU_HZ, ipath + 11, accOff[0], accOff[1], accOff[2],
                 UTC_SECOND_OFFSET, jmOk ? "ina226" : "none", JM_HAVE_CURRENT,
                 canOk ? "0x203_0x204_500k" : "none");
#if JM_HAVE_CURRENT
  logFile.printf(" · r_shunt_ohm=%.5f", JM_R_SHUNT);
#endif
  logFile.printf(" · plan=%s · log=%s", PLAN_ID_STR, SD_LOG_RUNS ? "per_run" : "from_boot");
  if (why && why[0]) logFile.printf(" · %s", why);
  logFile.print("\n");
  logFile.println(F("Millis,AccelX_mps2,AccelY_mps2,AccelZ_mps2,GyroX_dps,GyroY_dps,GyroZ_dps,"
                    "Latitude,Longitude,Altitude_m,Speed_kmh,Satellites,Volts_V,Amps_A,Motor_RPM,"
                    "MotorCurrent_A,InputCurrentEstimate_A,Duty_pct,StopReason,UtcMs,BootId,"
                    "GpsFix,GpsAge_ms,TMP116_Temp_C"));
  logFile.flush();
  Serial.printf("SD  : logging to %s (card %llu MB)\n", path, (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));

  imuFile = SD.open(ipath, FILE_WRITE);
  if (!imuFile) { Serial.println(F("SD  : could not open the IMU log (10 Hz log still runs)")); return true; }
  imuLogOk = true;
  imuFile.printf("# " FW_NAME " imu · board=%s", board);
  if (bootId) imuFile.printf(" · boot_id=%lu", (unsigned long)bootId);
  else        imuFile.print(" · boot_id=unknown");
  imuFile.printf(" · imu_hz=%d · accel_range=4g · gyro_range=250dps · cal_applied=0"
                 " · accel_offset_mps2=%.4f,%.4f,%.4f · stamp=read_start(leads_conversion_0_to_%dms)"
                 " · utc=gps_pps(offset_s=%d) · plan=%s\n",
                 IMU_HZ, accOff[0], accOff[1], accOff[2], 1000 / (IMU_HZ > 52 ? 104 : 52) + 1,
                 UTC_SECOND_OFFSET, PLAN_ID_STR);
  imuFile.println(F("Millis,AccelX_mps2,AccelY_mps2,AccelZ_mps2,GyroX_dps,GyroY_dps,GyroZ_dps,UtcMs,BootId"));
  imuFile.flush();
  Serial.printf("SD  : IMU log %s\n", ipath);
  return true;
#else
  (void)why;
  return false;
#endif
}

__attribute__((unused)) static void sdCloseFiles() {
#if SD_LOGGING
  if (logFile) { logFile.flush(); logFile.close(); }
  if (imuFile) { imuFile.flush(); imuFile.close(); }
  sdOk = false; imuLogOk = false;
  if (sdState == SD_ST_LOGGING) sdState = SD_ST_READY;
#endif
}

// Start run. With SD_LOG_RUNS 1 this opens the run's files — after trying the card again if it
// was missing or failing, so a card put in (or swapped) after power-on is still used.
void sdRunStart(const char *why) {
#if SD_LOGGING
#if SD_LOG_RUNS
  if (sdState == SD_ST_NOCARD || sdState == SD_ST_NOFILE || sdState == SD_ST_WRITEERR) {
    sdCloseFiles();
    SD.end();
    if (sdMount()) Serial.println(F("SD  : card found at Start run"));
  }
  if (sdState == SD_ST_READY) sdOpenFiles(why);
#endif
  if (sdOk && logFile) {
    logFile.printf("# RUN START millis=%lu%s%s\n", (unsigned long)runArmT,
                   (why && why[0]) ? " · " : "", why ? why : "");
    logFile.flush();
  }
#else
  (void)why;
#endif
}

void sdRunStop() {
#if SD_LOGGING
  if (sdOk && logFile) { logFile.printf("# RUN STOP millis=%lu\n", (unsigned long)millis()); logFile.flush(); }
#if SD_LOG_RUNS
  if (sdOk) Serial.printf("SD  : run saved to %s (%lu rows)\n", sdName, (unsigned long)sdRows);
  sdCloseFiles();
#endif
#endif
}

// Power-on: find the card. With SD_LOG_RUNS 0, start logging straight away (the 1.4.3 way).
void openLog() {
#if SD_LOGGING
  if (!sdMount()) {
    Serial.printf("SD  : no card found (CS = GPIO%d) — live telemetry still runs; Start run will look again.\n", PIN_SD_CS);
#if HAVE_LORA
    Serial.println(F("      If this PCB wires the card's CS to GPIO5 with LoRa's, it can't be used here: remove it."));
#endif
    return;
  }
#if SD_LOG_RUNS
  Serial.printf("SD  : card ready (%llu MB) — logs from Start run to Stop, a new file each run\n",
                (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
#else
  sdOpenFiles("");
#endif
#endif
}

// ---- GPS (1.5.0) --------------------------------------------------------------------------
// Every byte from the module goes through gpsPump(). A finished RMC sentence is counted (the
// module's output rate, fix or not); an RMC that carried a fix is a NEW FIX: gpsFixN counts up
// and the next sample goes out as soon as it is due, so each packet carries the newest fix.
void gpsPump() {
  while (GPSSerial.available()) {
    if (!gps.encode(GPSSerial.read())) continue;
    const bool rmc = gpsRmcGN.isUpdated() || gpsRmcGP.isUpdated();
    if (!rmc) continue;
    gpsRmcGN.value(); gpsRmcGP.value();                // clear the flags
    gpsRmcN++;
    // RMC with a fix commits speed, so its age is ~0 ms exactly when this sentence completes.
    if (gps.speed.isValid() && gps.speed.age() <= 2) {
      gpsFixN++; gpsFixMs = millis(); gpsFixReady = true;
    }
  }
}

// A sample goes out on a timer (SAMPLE_HZ), and also as soon as a new GPS fix arrives if the last
// sample is at least half a period old — so with the GPS at 10 fixes a second, every packet carries
// a brand-new fix instead of one up to 100 ms stale. While fixes are arriving that fast, the timer
// waits a third of a period longer, as a fallback only ("that fast" = the last fix is under 1.5
// periods old; without a fix the samples keep their plain 10 Hz timing).
bool sampleDue(uint32_t now, uint32_t last, bool fixReady, uint32_t lastFixMs) {
  const uint32_t period = 1000 / SAMPLE_HZ;
  if (fixReady && now - last >= period / 2) return true;
  const bool fixesFlowing = lastFixMs != 0 && now - lastFixMs <= period * 3 / 2;
  return now - last >= period + (fixesFlowing ? period / 3 : 0);
}

// Fixes per second (new positions) over 5 s, and RMC sentences per second over 2 s.
void gpsRateTick() {
  uint32_t now = millis();
  if (now - gpsRateT0 >= 5000) {
    gpsHz = (gpsFixN - gpsRateN0) * 1000.0f / (float)(now - gpsRateT0);
    gpsRateT0 = now; gpsRateN0 = gpsFixN;
  }
  if (now - gpsRmcT0 >= 2000) {
    gpsOutHz = (gpsRmcN - gpsRmcN0) * 1000.0f / (float)(now - gpsRmcT0);
    gpsRmcT0 = now; gpsRmcN0 = gpsRmcN;
  }
}

static void gpsSend(const char *body) {          // "PCAS02,100" → "$PCAS02,100*1E\r\n"
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
  char line[64];
  snprintf(line, sizeof line, "$%s*%02X\r\n", body, cs);
  GPSSerial.print(line);
  GPSSerial.flush();
}

// Listens at `baud` for up to `ms`: true once two sentences with good checksums have arrived.
static bool gpsListen(uint32_t baud, uint32_t ms) {
  GPSSerial.updateBaudRate(baud);
  delay(15);
  while (GPSSerial.available()) GPSSerial.read();     // bytes that arrived at the old speed
  const uint32_t ok0 = gps.passedChecksum(), t0 = millis();
  while (millis() - t0 < ms) {
    gpsPump();
    if (gps.passedChecksum() - ok0 >= 2) return true;
    delay(2);
  }
  return false;
}

// RMC sentences per second over `ms` — the module's real output rate.
static float gpsMeasureOut(uint32_t ms) {
  const uint32_t n0 = gpsRmcN, t0 = millis();
  while (millis() - t0 < ms) { gpsPump(); delay(2); }
  return (gpsRmcN - n0) * 1000.0f / (float)(millis() - t0);
}

__attribute__((unused)) static uint8_t gpsBaudCode(uint32_t b) {
  return b == 4800 ? 0 : b == 9600 ? 1 : b == 19200 ? 2 : b == 38400 ? 3 : b == 57600 ? 4 : 5;
}

// Finds the module and sets it to GPS_RATE_HZ. Takes 1–4 s at power-on.
void gpsBegin() {
  gpsRmcGN.begin(gps, "GNRMC", 2);
  gpsRmcGP.begin(gps, "GPRMC", 2);
  GPSSerial.setRxBufferSize(2048);   // > 1 s of 10 Hz NMEA, for when a page load holds up loop()
  GPSSerial.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

  // 1. Which speed is it talking at? 9600 from power-on; the fast speed if it kept the setting
  //    through a reset (backup battery) or if someone saved it in the module.
  const uint32_t tryBaud[] = { GPS_BAUD_FAST, 9600, GPS_BAUD_FAST, 57600, 38400 };
  const uint16_t tryMs[]   = { 700,           2300, 1200,          1200,  1200  };
  gpsBaud = 0;
  for (size_t i = 0; i < sizeof tryBaud / sizeof tryBaud[0] && !gpsBaud; i++)
    if (gpsListen(tryBaud[i], tryMs[i])) gpsBaud = tryBaud[i];
  if (!gpsBaud) {
    GPSSerial.updateBaudRate(9600);
    gpsCfg = "silent";
    snprintf(gpsMsg, sizeof gpsMsg, "no NMEA at any speed: check the module's power and its TXD to GPIO%d", PIN_GPS_RX);
    Serial.printf("GPS : %s\n", gpsMsg);
    return;
  }

#if GPS_RATE_HZ == 1
  gpsOutHz = gpsMeasureOut(1500);
  gpsCfg = "rate1";
  snprintf(gpsMsg, sizeof gpsMsg, "left as found: %lu baud, %.1f fixes/s (GPS_RATE_HZ 1)", (unsigned long)gpsBaud, gpsOutHz);
#else
  // 2. Only GGA + RMC (all TinyGPS++ reads), so 10 fixes a second fit down the wire.
  gpsSend("PCAS03,1,0,0,0,1,0,0,0");
  delay(80);
  // 3. Faster serial, if it isn't already.
  if (gpsBaud != GPS_BAUD_FAST) {
    char cmd[16];
    snprintf(cmd, sizeof cmd, "PCAS01,%u", (unsigned)gpsBaudCode(GPS_BAUD_FAST));
    gpsSend(cmd);
    delay(120);
    // At 1 fix a second the first sentences at the new speed can take up to ~1.5 s to appear.
    if (gpsListen(GPS_BAUD_FAST, 2600)) gpsBaud = GPS_BAUD_FAST;
    else {
      // It didn't follow: the commands are not reaching it. Stay where it was — but if it is
      // not at the old speed either, look for it everywhere again rather than go deaf.
      if (!gpsListen(gpsBaud, 2600)) {
        const uint32_t again[] = { GPS_BAUD_FAST, 9600, 57600, 38400 };
        gpsBaud = 0;
        for (size_t i = 0; i < 4 && !gpsBaud; i++) if (gpsListen(again[i], 2300)) gpsBaud = again[i];
        if (!gpsBaud) GPSSerial.updateBaudRate(9600);
      }
      gpsOutHz = gpsMeasureOut(1200);
      gpsCfg = "nobaud";
      snprintf(gpsMsg, sizeof gpsMsg, "module ignored the speed change: is GPIO%d wired to its RXD? Staying at %.0f fix/s",
               PIN_GPS_TX, gpsOutHz);
      Serial.printf("GPS : %s\n", gpsMsg);
      return;
    }
  }
  // 4. The fix interval. Sent twice if the first one doesn't take.
  char cmd[16];
  snprintf(cmd, sizeof cmd, "PCAS02,%u", (unsigned)(1000 / GPS_RATE_HZ));
  for (int attempt = 0; attempt < 2; attempt++) {
    gpsSend(cmd);
    delay(150);
    gpsOutHz = gpsMeasureOut(1200);
    if (gpsOutHz >= GPS_RATE_HZ * 0.7f) break;
  }
  if (gpsOutHz >= GPS_RATE_HZ * 0.7f) {
    gpsCfg = "ok";
    snprintf(gpsMsg, sizeof gpsMsg, "%d fixes/s asked, %.1f measured, %lu baud", GPS_RATE_HZ, gpsOutHz, (unsigned long)gpsBaud);
  } else {
    gpsCfg = "norate";
    snprintf(gpsMsg, sizeof gpsMsg, "asked for %d fixes/s, module sends %.1f (%lu baud)", GPS_RATE_HZ, gpsOutHz, (unsigned long)gpsBaud);
  }
#endif
  Serial.printf("GPS : %s\n", gpsMsg);
  gpsRmcT0 = millis(); gpsRmcN0 = gpsRmcN;
}

// Serial 'G': the module's own factory settings (9600 baud, 1 Hz, all sentences). It also forgets
// the satellites it knew, so the next fix takes 30–60 s. Use before going back to old firmware.
void gpsFactory() {
  if (!gpsBaud) { Serial.println(F("GPS : module not heard — nothing sent")); return; }
  gpsSend("PCAS10,3");
  delay(300);
  gpsBaud = gpsListen(9600, 2500) ? 9600 : 0;
  gpsCfg = "default";
  snprintf(gpsMsg, sizeof gpsMsg, "factory settings restored (%s)", gpsBaud ? "heard at 9600" : "not heard yet");
  Serial.printf("GPS : %s. Reboot to apply GPS_RATE_HZ %d again.\n", gpsMsg, GPS_RATE_HZ);
}

void gpsDump() {
  Serial.printf("GPS : %s — %s\n", gpsCfg, gpsMsg);
  Serial.printf("      %lu baud · module sends %.1f RMC/s · %.1f new fixes/s · fix #%lu",
                (unsigned long)gpsBaud, gpsOutHz, gpsHz, (unsigned long)gpsFixN);
  if (gps.location.isValid()) Serial.printf(" (%lu ms old)", (unsigned long)gps.location.age());
  Serial.printf("\n      sentences ok %lu, bad checksum %lu\n",
                (unsigned long)gps.passedChecksum(), (unsigned long)gps.failedChecksum());
}

void sdDump() {
#if SD_LOGGING
  Serial.printf("SD  : %s", sdStateStr());
  if (sdName[0]) Serial.printf("  %s=%s", sdState == SD_ST_LOGGING ? "file" : "last file", sdName);
  Serial.printf("  rows=%lu  write-fails=%lu  CS=GPIO%d  mode=%s\n", (unsigned long)sdRows, (unsigned long)sdWriteFails,
                PIN_SD_CS, SD_LOG_RUNS ? "a file per run (Start run to Stop)" : "one file from power-on");
  if (sdState == SD_ST_NOCARD) Serial.println(F("      no card answered. Insert it: Start run looks again (or reset the board)."));
  if (sdState == SD_ST_READY)  Serial.println(F("      card ready — press Start run on the phone to start a log."));
#else
  Serial.println(F("SD  : compiled out (SD_LOGGING 0)"));
#endif
}

void flipTest() {
  if (!imuOk) { Serial.println(F("no IMU")); return; }
  imuPaused = true;
  float up[3], down[3];
  auto grab = [&](float *o) {
    double s[3] = { 0, 0, 0 };
    for (int i = 0; i < 200; i++) {
      sensors_event_t a, g, t;
      if (i2cLock()) { imu.getEvent(&a, &g, &t); i2cUnlock(); }
      if (i >= 5) { s[0] += a.acceleration.x; s[1] += a.acceleration.y; s[2] += a.acceleration.z; }
      delay(10);
    }
    for (int k = 0; k < 3; k++) o[k] = s[k] / 195.0;
  };
  Serial.println(F("Flip test: hold UPRIGHT and still, then press Enter."));
  while (Serial.read() != '\n') delay(10);
  grab(up);
  Serial.println(F("Now INVERT the board, hold still, press Enter."));
  while (Serial.read() != '\n') delay(10);
  grab(down);
  Serial.println(F("Paste these into accOff[]:"));
  for (int k = 0; k < 3; k++)
    Serial.printf("  ACC_OFF_%c = %.4f   (gravity %.4f)\n",
                  'X' + k, (up[k] + down[k]) / 2.0f, (up[k] - down[k]) / 2.0f);
  imuPaused = false;
}

void jmDump() {
  Serial.printf("JM: %s  misses=%lu  bus ceiling=%.1f V\n",
                jmOk ? "ok" : "absent", (unsigned long)jmMisses, JM_V_MAX);
  jmRead();
  if (jm.haveV) Serial.printf("  V = %.3f V\n", jm.v);
  else          Serial.println(F("  V = (no reading)"));
#if JM_HAVE_CURRENT
  Serial.printf("  shunt R = %.5f ohm, range +/-%.1f A\n",
                JM_R_SHUNT, 0.08192f / JM_R_SHUNT);
  if (jm.haveI) Serial.printf("  I = %.3f A\n", jm.i);
  else          Serial.println(F("  I = (no reading)"));
  if (jm.haveV && jm.haveI) Serial.printf("  P = %.2f W  (computed, not sent)\n", jm.v * jm.i);
#else
  Serial.println(F("  I = not measured (JM_HAVE_CURRENT 0 - no shunt wired)"));
  Serial.println(F("  P = no data, and correctly so: power needs both"));
#endif
}

// ============================================================================================
// SETUP / LOOP
// ============================================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F("\nUTSM vehicle board — " FW_NAME " (Wi-Fi + CAN + LoRa)"));

  i2cMux = xSemaphoreCreateMutex();
  imuQ   = xQueueCreate(IMU_QUEUE_LEN, sizeof(ImuRaw));

  // Every SPI chip select is parked high before the bus starts, so no device is selected by a
  // floating pin while another is being talked to.
  pinMode(PIN_LORA_CS, OUTPUT); digitalWrite(PIN_LORA_CS, HIGH);
  pinMode(PIN_SD_CS, OUTPUT);   digitalWrite(PIN_SD_CS, HIGH);
#if !HAVE_LORA
  pinMode(PIN_LORA_RST, OUTPUT); digitalWrite(PIN_LORA_RST, LOW);   // radio held in reset, off the bus
#endif
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  if (imu.begin_I2C()) {
    imu.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
    imu.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS);
    imu.setAccelDataRate(IMU_ODR);
    imu.setGyroDataRate(IMU_ODR);
    imuOk = true;
    Serial.println(F("IMU: LSM6DSOX ok"));
  } else {
    Serial.println(F("IMU: not found — accel/gyro fields will be OMITTED, not zeroed"));
  }

  // Adafruit's begin_I2C() calls Wire.begin() itself and can reset the speed, so set it again.
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  if (imuOk && !imuSelfCheck()) imuOk = false;

#if HAVE_TMP116
  // Probe TMP116 on the same I2C bus as the IMU. No separate Arduino library needed.
  // No sensor writes: keep its default continuous-conversion setting.
  tmp116LastProbeMs = millis();
  if (tmp116Begin()) tmp116Poll(true);
  else Serial.println(F("TMP116: not found at I2C 0x48; 'm' retries, 's' scans"));
#endif

#if HAVE_JOULEMETER
  jmOk = jmBegin();
  if (jmOk) {
#if JM_HAVE_CURRENT
    Serial.printf("JM : INA226 at 0x%02X, volts + amps, R=%.5f ohm, range +/-%.1f A\n",
                  INA226_ADDR, JM_R_SHUNT, 0.08192f / JM_R_SHUNT);
    if (JM_I_MAX > 0.08192f / JM_R_SHUNT)
      Serial.println(F("JM : WARNING expected peak exceeds the shunt range — "
                       "current will blank at full scale, fit a smaller shunt"));
#else
    Serial.printf("JM : INA226 at 0x%02X, VOLTS ONLY (bus-only mode). "
                  "Current is not measured, so no amps are sent.\n", INA226_ADDR);
#endif
  } else {
    Serial.println(F("JM : no INA226 — v/i will be OMITTED, not zeroed. "
                     "Send 's' to scan the bus."));
  }
#endif

#if HAVE_CAN
  canOk = canBegin();
  if (canOk) {
    Serial.printf("CAN: TWAI started at 500 kbps (TX=GPIO%d, RX=GPIO%d, %s), listening for 0x%03X (RPM) and 0x%03X (current)\n",
                  PIN_CAN_TX, PIN_CAN_RX, CAN_LISTEN_ONLY ? "listen-only" : "normal/ACK", CAN_RPM_ID, CAN_CURRENT_ID);
  } else {
    Serial.println(F("CAN: TWAI init failed — rpm and current will be OMITTED, not zeroed."));
  }
#endif

  gpsBegin();

  pinMode(PIN_PPS, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(PIN_PPS), ppsIsr, RISING);

  bootId = bootIdAdvance();
  if (bootId) Serial.printf("BOOT: id %lu\n", (unsigned long)bootId);
  else        Serial.println(F("BOOT: counter could not be saved — BootId will be left EMPTY, not reused"));

  cfgLoad();
  openLog();
#if !SD_LOGGING
  Serial.println(F("SD  : logging off (SD_LOGGING 0)"));
#endif

  // A reset in the middle of a run (brownout, crash, watchdog) carries the run on: the phone sees
  // the run still armed, and the SD log continues in a new file. Power-on and the reset button
  // (both read as power-on) end it.
  {
    const esp_reset_reason_t why = esp_reset_reason();
    const bool midRunReset = why == ESP_RST_BROWNOUT || why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
                             why == ESP_RST_TASK_WDT || why == ESP_RST_WDT || why == ESP_RST_SW;
    const bool wasArmed = runMem.magic == RUNMEM_MAGIC && runMem.armed == 1 && runMem.inv == ~1u;
    if (midRunReset && wasArmed) {
      runResumeWhy = why == ESP_RST_BROWNOUT ? "brownout" : why == ESP_RST_PANIC ? "crash"
                   : why == ESP_RST_SW ? "software reset" : "watchdog";
      runArmed = true; runArmT = millis(); runResumed = true;
      char note[48];
      snprintf(note, sizeof note, "resumed after a %s reset", runResumeWhy);
      Serial.printf("RUN : %s — run carried on\n", note);
      sdRunStart(note);
    } else {
      runMem.magic = RUNMEM_MAGIC; runMem.armed = 0; runMem.inv = ~0u;
    }
  }

#if HAVE_LORA
  loraOk = loraBegin();
  if (!loraOk) Serial.println(F("LoRa: disabled — Wi-Fi, CAN and the sensors keep running"));
#endif

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, strlen(AP_PASS) >= 8 ? AP_PASS : NULL);
  IPAddress ip = WiFi.softAPIP();
#if CAPTIVE_PORTAL
  dns.start(53, "*", ip);
#endif
  server.begin();
  server.setNoDelay(true);

  Serial.printf("AP  : %s  (password %s)\n", AP_SSID, strlen(AP_PASS) >= 8 ? AP_PASS : "<open>");
  Serial.printf("Open: http://%s/\n", ip.toString().c_str());
#ifndef HAVE_WEBAPP
  Serial.println(F("WEB : webapp.h was not found at build time - the page will be a placeholder. "
                   "Copy webapp.h into the sketch folder and rebuild."));
#endif
#ifdef HAVE_PLAN
  Serial.printf("PLAN: \"%s\"  id %s  (%u bytes, served at /plan.json)\n", PLAN_NAME, PLAN_ID,
                (unsigned)(sizeof(PLAN_JSON) - 1));
#else
  Serial.println(F("PLAN: none - no plan.h was in the sketch folder at build time, so the dashboard "
                   "uses the speed band / joulemeter cue. Add plan.h from the planner and rebuild."));
#endif
  Serial.println(F("Serial: 'c' flip test · 's' I2C scan · 'j' joulemeter · 'k' CAN status (RPM 0x203, current 0x204) · "
                   "'l' LoRa status · 'd' SD card · 'g' GPS · 'G' GPS factory reset · 'u' UTC/PPS/IMU check · "
                   "'m' TMP116 real temperature."));

  if (imuOk) {
    xTaskCreatePinnedToCore(imuTask, "imu", 6144, NULL, 2, NULL, 1);
    Serial.printf("IMU : %d Hz task running\n", IMU_HZ);
  }
}

void loop() {
  loraPoll();
#if CAPTIVE_PORTAL
  dns.processNextRequest();
#endif
  handleHttp();

  gpsPump();
  gpsRateTick();
  utcPoll();
  imuDrain();
  canPoll();
  canHealth();
  tmp116Poll();     // nonblocking, 500 ms real I2C read cadence; returns quickly between reads

  if (Serial.available()) {
    int ch = Serial.peek();
    if      (ch == 'c') { Serial.read(); flipTest(); }
    else if (ch == 's') { Serial.read(); i2cScan(); }
    else if (ch == 'j') { Serial.read(); jmDump(); }
    else if (ch == 'k') { Serial.read(); canDump(); }
    else if (ch == 'm') { Serial.read(); tmp116Dump(); }
    else if (ch == 'l') { Serial.read(); loraDump(); }
    else if (ch == 'u') { Serial.read(); utcDump(); }
    else if (ch == 'd') { Serial.read(); sdDump(); }
    else if (ch == 'g') { Serial.read(); gpsDump(); }
    else if (ch == 'G') { Serial.read(); gpsFactory(); }
    else                  Serial.read();
  }

  uint32_t now = millis();
  if (sampleDue(now, lastSample, gpsFixReady, gpsFixMs)) {
    lastSample = now;
    gpsFixReady = false;
    readImu();
    jmRead();

    // One sequence number per sample, shared by the Wi-Fi packet and the LoRa packet, so the
    // pit wall and the phone can be lined up against each other.
    uint16_t packetSeq = seq++;

    char buf[640];
    buildPacket(buf, sizeof buf, packetSeq);
    sseBroadcast(buf);
    loraSendTelemetry(packetSeq);
    logRow();
  }
}
