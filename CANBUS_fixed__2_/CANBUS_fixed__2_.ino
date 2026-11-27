// UTSM telemetry: ESP32 Dev Module, Arduino-ESP32 3.0.4 verified.
// Keep webapp.h beside this sketch; plan.h is optional.
// Libraries: RadioLib 7.x, Adafruit LSM6DS/BusIO/Unified Sensor, TinyGPSPlus.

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
#include <lwip/sockets.h>
#include <errno.h>
#include <esp_idf_version.h>
#include <sdkconfig.h>

// FEATURE SWITCHES
#define HAVE_JOULEMETER 1     // INA226 on powertrain's board, battery voltage over I2C
#define HAVE_CAN        1     // motor RPM from the STM32 over CAN (TWAI)
#define HAVE_LORA       1     // SX1262 telemetry to the ground-station receiver
#define SD_LOGGING      1     // CSV logs on the SD card
#define HAVE_TMP116     1     // 1 = read actual TMP116 on the ESP32 I2C bus (NOT via CAN)
#define SD_LOG_RUNS    1     // 1 = one data CSV per run; 0 = one data CSV per boot
#define REQUIRE_WEBAPP  1     // 1 = refuse to build if webapp.h is not beside this .ino (no silent
                              //     placeholder dashboard); 0 = build anyway with the placeholder page

// SD and LoRa share CS GPIO5; software cannot isolate them electrically.
// Disconnect LoRa for SD-only testing.

// GPS uses GGA/RMC at GPS_BAUD_FAST for 10 Hz; configuration is not saved permanently.
// GPIO17 must reach GPS RXD. Serial g reports status; G restores factory settings.
#define GPS_RATE_HZ     10        // 1, 2, 4, 5 or 10. 1 = leave the module exactly as it is.
#define GPS_BAUD_FAST   115200    // 38400, 57600 or 115200
#define GPS_STALE_MS    3000      // position / altitude / speed older than this is omitted (phone, LoRa
                                  // and SD alike) — TinyGPS++ keeps the last fix "valid" forever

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
// Optional planner-generated plan.h: PLAN_ID, PLAN_NAME, PLAN_JSON; interpreted by the phone.
#if __has_include("plan.h")
#include "plan.h"
#define HAVE_PLAN 1
#endif
#endif

#if REQUIRE_WEBAPP && !defined(HAVE_WEBAPP)
#error "webapp.h is not in this sketch's folder, so the phone would get a placeholder page instead of the dashboard. Copy webapp.h (and plan.h) next to this .ino, or set REQUIRE_WEBAPP 0."
#endif

#ifdef HAVE_PLAN
#define PLAN_ID_STR PLAN_ID
#else
#define PLAN_ID_STR "none"
#endif

#define FW_NAME      "utsm_wifi_telemetry 1.5.0+CAN-fix5+TMP116"
#define AP_SSID      "UTSM-Telemetry"
#define AP_PASS      "utsm2027"
#define SAMPLE_HZ    10
#define MAX_SSE      4
#define IMU_HZ       100   // IMU CHANGE: sample rate, 50 or 100 per second (data.csv still logs at SAMPLE_HZ) (see the IMU block further down)

#define CAPTIVE_PORTAL 0

static_assert(IMU_HZ == 50 || IMU_HZ == 100, "IMU_HZ must be 50 or 100");
static_assert(GPS_RATE_HZ == 1 || GPS_RATE_HZ == 2 || GPS_RATE_HZ == 4 || GPS_RATE_HZ == 5 || GPS_RATE_HZ == 10,
              "GPS_RATE_HZ must be 1, 2, 4, 5 or 10 (the ATGM336H's allowed fix intervals)");
static_assert(GPS_BAUD_FAST == 38400 || GPS_BAUD_FAST == 57600 || GPS_BAUD_FAST == 115200,
              "GPS_BAUD_FAST must be 38400, 57600 or 115200");
static_assert(GPS_RATE_HZ <= SAMPLE_HZ, "more GPS fixes than samples would be thrown away");

// PINS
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

// CAN pins: UNCONFIRMED which way round. 0 = TX GPIO32 / RX GPIO33 (CAN team's sketch),
// 1 = TX GPIO33 / RX GPIO32 (8 Sep schematic). Confirm with a meter, not by trying both on the
// car. In listen-only, 0 frames can also mean no other powered board is ACKing the STM32.
#define CAN_PINS_SWAPPED 0
static const int PIN_CAN_TX  = CAN_PINS_SWAPPED ? 33 : 32;
static const int PIN_CAN_RX  = CAN_PINS_SWAPPED ? 32 : 33;

// LORA SETTINGS — THESE MUST MATCH THE RECEIVER BOARD
#define LORA_FREQ_HZ       915000000UL
#define LORA_TX_HZ         5
#define LORA_SYNC_WORD     0xA7
#define LORA_TX_POWER_DBM  17
#define LORA_SF            7
#define LORA_BW_HZ         250000L
#define LORA_CR_DENOM      5

// Version 2 appends RPM at byte 80 (82 bytes total); the receiver must support it.
// Set 0 for the legacy 80-byte version-1 packet.
#define LORA_SEND_RPM      1
#define LORA_PKT_VERSION   (LORA_SEND_RPM ? 2 : 1)

static_assert(LORA_TX_HZ > 0 && LORA_TX_HZ <= SAMPLE_HZ, "LORA_TX_HZ must be 1..SAMPLE_HZ");

// Waveshare-linked ws_dev example uses TCXO_CTRL_1_7V (5 ms startup).
static const float LORA_TCXO_VOLTAGE   = 1.7f;
static const bool  LORA_DIO2_RF_SWITCH = false;
static const bool  LORA_USE_LDO        = false;
static const uint32_t LORA_TX_TIMEOUT_MS = 1000;

// CAN SETTINGS
#define CAN_RPM_ID      0x203
#define CAN_CURRENT_ID  0x204   // STM32: motor/input current, duty, stop reason (CAN team, 1.5.3)
#define CAN_FRESH_MS    500     // Omit RPM if no 0x203 frame arrived in the last 500 ms
#define CAN_CURRENT_FRESH_MS 500  // Omit 0x204 values when older than 500 ms (it is sent every 100 ms)
#define CAN_LISTEN_ONLY 1       // 1 = controller listen-only; correct wiring is still required.
                                // Needs another powered board on the bus to ACK the STM32.
                                // 0 only for a 2-node bench (STM32 + this board).

// ESP32 listen-only can emit dominant error bits without this driver workaround.
#if HAVE_CAN && CAN_LISTEN_ONLY && !CONFIG_TWAI_ERRATA_FIX_LISTEN_ONLY_DOM
#error "CAN listen-only requires an ESP32 core built with CONFIG_TWAI_ERRATA_FIX_LISTEN_ONLY_DOM=1."
#endif

// I2C / INA226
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

// IMU SETTINGS.  Search this file for "IMU CHANGE" to find every place that may need editing.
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

// One snapshot feeds phone, SD and LoRa. False have-flags mean absent/stale, not zero.
// New channels need snapTake(), output formatters, and the matching CSV/protocol layout.
struct Snap {
  uint16_t seq;
  uint32_t ms;                          // millis() when the sample was taken
  int64_t  us;                          // esp_timer_get_time() at the same moment
  bool haveImu;  float ax, ay, az, gx, gy, gz;
  bool havePos;  double lat, lon; uint32_t fixN, fixAgeMs;
  bool haveAlt;  double altM;
  bool haveSpd;  double kmh;
  bool haveSats; uint32_t sats;
  bool haveHdop; double hdop;
  bool haveV;    float volts;
  bool haveI;    float amps;
  bool haveRpm;  uint16_t rpm;
  bool haveCur;  float motorA, inputA; uint8_t dutyPct, stopReason;
  bool havePwr;  float powerW;                      // Volts_V * duty-scaled CAN motor current
  bool haveTemp; float tempC; uint32_t tempAgeMs;   // TMP116
  bool haveUtc;  int64_t utcMs;
  
};

static inline bool isNan(float v) { return v != v; }

// TinyGPS++ retains valid values after the receiver stops sending.
// Explicit template declaration prevents Arduino from generating an untyped prototype.
template <typename T> static bool gpsFresh(T &value);
template <typename T> static bool gpsFresh(T &value) {
  return value.isValid() && value.age() < GPS_STALE_MS;
}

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

int  sseCount();
void cfgSave();
const char *helloJson(int pendingClients = 0);
bool jmBegin();
void i2cScan();
void tmp116Poll(bool force = false);
void tmp116Dump();
bool canBegin();
void canPinsIdle();
void canPoll();
void canHealth();
void canDump();
bool loraBegin();
void loraPoll();
void loraSendTelemetry(const Snap &s);
void buildPacket(char *buf, size_t sz, const Snap &s);
void logRow(const Snap &s);
void loraDump();
void loraRetry();
void runResumeSettle();
void sendText(WiFiClient &c, const char *status, const char *type, const char *body);
void gpsPump();
void serviceIo();
void sdRunStart(const char *why);
void sdRunStop();

Adafruit_LSM6DSOX imu;
TinyGPSPlus       gps;
HardwareSerial    GPSSerial(2);
WiFiServer        server(80);
DNSServer         dns;
Preferences       prefs;
File              logFile;

#if HAVE_LORA
Module radioModule(PIN_LORA_CS, PIN_LORA_DIO1, PIN_LORA_RST, PIN_LORA_BUSY, SPI);
SX1262 radio(&radioModule);
#endif

WiFiClient sse[MAX_SSE];
bool       imuOk = false, sdOk = false;

// What the SD card is doing, for the phone and serial 'd'. sdOk stays the "write to it" flag.
// READY = card mounted, waiting for Start run (SD_LOG_RUNS 1).
enum SdState : uint8_t { SD_ST_OFF, SD_ST_NOCARD, SD_ST_NOFILE, SD_ST_LOGGING, SD_ST_WRITEERR, SD_ST_READY };
static SdState  sdState = SD_ST_OFF;
static char     sdName[24] = "";          // the file being written, or the last one written
static uint32_t sdRows = 0, sdWriteFails __attribute__((unused)) = 0;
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

// RTC run state survives crashes/brownouts; repeated quick resets stop automatic resumption.
struct RunMem { uint32_t magic, armed, inv, resumes; };
RTC_NOINIT_ATTR static RunMem runMem;
static const uint32_t RUNMEM_MAGIC = 0x55545352;    // "UTSR"
#define RUN_MAX_QUICK_RESUMES 3
static void runMemSet(bool armed) {       // what a reset should find: armed or not, no resumes yet
  runMem.magic = RUNMEM_MAGIC; runMem.armed = armed ? 1 : 0;
  runMem.inv = armed ? ~1u : ~0u; runMem.resumes = 0;
}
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
// Retry only radios that worked this boot; cap failures because begin() can block.
#define  LORA_REINIT_TRIES 3
bool     loraEverOk = false;
uint32_t loraRetryAt = 0, loraReinits = 0;
uint8_t  loraReinitFails = 0;
static uint8_t loraTxFails = 0;
static const uint8_t LORA_TX_FAIL_LIMIT = 3;

float accOff[3] = { 0, 0, 0 };

// Settings are stored in NVS and interpreted by the phone. NaN means unset (JSON null).
struct CfgItem { const char *key; float dflt; float val; };
static CfgItem cfgItems[] = {
  { "bandLo",   NAN,    NAN    },
  { "bandHi",   NAN,    NAN    },
  { "budgetWh", NAN,    NAN    },
  { "eventKm",  16.09f, 16.09f },
  { "leaveM",   40,     40     },
  { "returnM",  25,     25     },
  { "minLapS",  20,     20     },
};

void cfgLoad() {
  prefs.begin("utsm", true);
  for (CfgItem &it : cfgItems) it.val = prefs.getFloat(it.key, it.dflt);
  prefs.end();
}
void cfgSave() {
  prefs.begin("utsm", false);
  for (const CfgItem &it : cfgItems) prefs.putFloat(it.key, it.val);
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

// CAN BUS (TWAI) — Receives 16-bit Big-Endian Motor RPM from STM32 on ID 0x203 at 500 kbps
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
__attribute__((unused)) static int32_t decodeSigned16BE(uint8_t highByte, uint8_t lowByte) {
  uint16_t bits = ((uint16_t)highByte << 8) | (uint16_t)lowByte;
  return (bits & 0x8000U) ? ((int32_t)bits - 65536) : (int32_t)bits;
}

// Weak pull-ups avoid driving the transceiver's RXD while the pin mapping is unconfirmed.
// Hardware must hold TXD recessive during reset/ROM boot, before setup() can run.
void canPinsIdle() {
  pinMode(PIN_CAN_TX, INPUT_PULLUP);
  pinMode(PIN_CAN_RX, INPUT_PULLUP);
}

bool canBegin() {
  canPinsIdle();
#if HAVE_CAN
  twai_mode_t mode = CAN_LISTEN_ONLY ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, mode);
  g_config.rx_queue_len = 64;   // ~1 s of 0x203 + 0x204 (60 frames/s) if loop() is held up
  g_config.tx_queue_len = 0;    // No application transmissions; listen-only also suppresses ACK/errors

  // Matches STM32 FDCAN1 500 kbps bit timing
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  // Standard IDs 0x200–0x207 (0x203, 0x204). Single filter, standard frame: bits 31–21 = ID,
  // bit 20 = RTR, bits 15–0 = data bytes 0–1; a mask bit of 1 = don't care. Other boards'
  // standard traffic outside that range is rejected. Matching extended frames can still enter
  // the queue and are discarded by canPoll(), along with remote frames.
  twai_filter_config_t f_config = { .acceptance_code = 0x40000000, .acceptance_mask = 0x00FFFFFF,
                                    .single_filter = true };

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    canPinsIdle();
    return false;
  }
  if (twai_start() != ESP_OK) {
    twai_driver_uninstall();
    canPinsIdle();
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
  // A shared bus can refill the queue continuously; let GPS/LoRa/HTTP run after one batch.
  for (unsigned received = 0; received < 64 && twai_receive(&msg, 0) == ESP_OK; ++received) {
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

    } else if (msg.identifier == CAN_CURRENT_ID && msg.data_length_code >= 6) {
      // 0x204 as defined by STM32 CAN_SendCurrent():
      // Bytes 0-1 = motor current (signed big-endian, hundredths of A)
      // Bytes 2-3 = estimated input current (same encoding)
      // Byte 4 = pedal duty percentage, byte 5 = stop reason
      // Bytes 6-7 are reserved for VM; the STM32 does NOT send bus voltage yet. Only bytes 0-5
      // are read, so a 6-byte frame is accepted as well as an 8-byte one.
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

// Restart after bus-off recovery in normal mode.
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
  // The controller's own view of the bus. With 0x203 frames = 0: bus errors (or, in normal mode,
  // rx_err climbing) mean wrong bit rate, swapped TX/RX, or missing termination; all zero means
  // nothing is reaching the pins, or (listen-only) no other powered board is ACKing the STM32.
  // rx_missed counts frames lost because loop() fell behind; tx/rx_err stay frozen in listen-only.
  twai_status_info_t st;
  if (canOk && twai_get_status_info(&st) == ESP_OK) {
    const char *stName = st.state == TWAI_STATE_RUNNING    ? "running"
                       : st.state == TWAI_STATE_BUS_OFF    ? "BUS-OFF"
                       : st.state == TWAI_STATE_RECOVERING ? "recovering" : "stopped";
    Serial.printf("     controller=%s  tx_err=%lu  rx_err=%lu  bus_errors=%lu  rx_missed=%lu  queued=%lu\n",
                  stName, (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter,
                  (unsigned long)st.bus_error_count, (unsigned long)st.rx_missed_count,
                  (unsigned long)st.msgs_to_rx);
#if ESP_IDF_VERSION_MAJOR >= 5
    Serial.printf("     rx_overrun=%lu (lost in the controller's hardware FIFO)\n",
                  (unsigned long)st.rx_overrun_count);
#endif
  }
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

// I2C & INA226 JOULEMETER
static SemaphoreHandle_t i2cMux = NULL;

static bool i2cLock() {
  return i2cMux != NULL && xSemaphoreTake(i2cMux, pdMS_TO_TICKS(60)) == pdTRUE;
}
static void i2cUnlock() { xSemaphoreGive(i2cMux); }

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

bool i2cRead16(uint8_t addr, uint8_t reg, uint16_t *out) {     // big-endian register (INA226)
  uint8_t b[2];
  if (!i2cReadBytes(addr, reg, b, sizeof b)) return false;
  *out = (uint16_t)((b[0] << 8) | b[1]);
  return true;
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

// TMP116: address 0x48, continuous conversion; temperature 0x00, device ID 0x0F = 0x1116.
static bool     tmp116Ok __attribute__((unused)) = false, tmp116HaveSample __attribute__((unused)) = false;
static float    tmp116TempC __attribute__((unused)) = 0.0f;
static uint32_t tmp116LastGoodMs __attribute__((unused)) = 0, tmp116LastPollMs __attribute__((unused)) = 0,
                tmp116LastProbeMs __attribute__((unused)) = 0;
static uint8_t  tmp116ConsecutiveErrors __attribute__((unused)) = 0;

__attribute__((unused)) static float tmp116DecodeC(uint16_t raw) {
  // Two's-complement 16-bit reading, 1 LSB = 1/128 degree C.
  const int32_t signedRaw = (raw & 0x8000U) ? (int32_t)raw - 65536 : (int32_t)raw;
  return signedRaw / 128.0f;
}

__attribute__((unused)) static bool tmp116Begin() {
#if HAVE_TMP116
  uint16_t id = 0;
  tmp116Ok = i2cRead16(TMP116_ADDR, TMP116_ID_REG, &id) && id == TMP116_DEVICE_ID;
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
  if (!i2cRead16(TMP116_ADDR, TMP116_TEMP_REG, &raw)) {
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

// PPS / UTC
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
    char s[64]; utcIso(ms, s, sizeof s);   // 24 chars used; sized for the compiler's worst case
    Serial.printf("      now = %s   <- compare with a network-synced clock\n", s);
  } else Serial.println(F("      now = (no UTC)"));
  Serial.printf("GPS : %.1f new fixes/s measured (%d asked; 'g' for more)  speed %s\n", gpsHz, GPS_RATE_HZ,
                gps.speed.isValid() ? (String(gps.speed.kmph(), 2) + " km/h").c_str() : "no fix");
  Serial.printf("BOOT: id %lu\n", (unsigned long)bootId);
  Serial.printf("IMU : %lu samples, %.1f Hz average, %lu missed reads, %lu dropped (queue full)\n",
                (unsigned long)imuCount, now > 0 ? imuCount / (now / 1e6) : 0.0,
                (unsigned long)imuMisses, (unsigned long)imuDrops);
}

// IMU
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

// One burst read from OUTX_L_G: 12 bytes, little-endian — v[0..2] gyro, v[3..5] accel.
static bool imuReadRaw(ImuRaw &s) {
  uint8_t b[12];
  if (!i2cReadBytes(IMU_ADDR, IMU_REG_OUT, b, sizeof b)) return false;
  for (int k = 0; k < 6; k++) s.v[k] = (int16_t)(((uint16_t)b[2 * k + 1] << 8) | b[2 * k]);
  return true;
}

void imuPollOnce(int64_t t) {
  static int64_t lastUs = 0;
  static uint8_t fail = 0;
  static int64_t clearAt = 0;
  if (imuPaused) return;
  if (lastUs != 0 && t - lastUs < (1000000LL / IMU_HZ) / 2) return;
  lastUs = t;

  ImuRaw s;
  s.us = t;
  // An all-zero accelerometer is a failed read, not a reading (gravity is never zero).
  const bool good = imuReadRaw(s) && !(s.v[3] == 0 && s.v[4] == 0 && s.v[5] == 0);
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
  ImuRaw s;
  if (!imuReadRaw(s)) {
    Serial.println(F("IMU: raw burst read failed"));
    return false;
  }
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

// HTTP — dashboard page, plan, commands, live feed
// A single deadline covers headers and body. No WiFiClient writes: those can wait inside
// the core for seconds without servicing sensors. Partial sends resume at the next byte.
static bool httpWrite(WiFiClient &c, const uint8_t *data, size_t len, uint32_t started) {
  while (len && millis() - started < 5000) {
    const int fd = c.fd();
    if (fd < 0) break;
    const int sent = send(fd, data, min(len, (size_t)1024), MSG_DONTWAIT);
    if (sent > 0) { data += sent; len -= sent; }
    else if (sent == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) break;
    if (!len) return true;
    serviceIo();
    delay(1);
  }
  c.stop();
  return false;
}

static void httpResponse(WiFiClient &c, const char *status, const char *type,
                         const uint8_t *body, size_t len, const char *extra = "") {
  char header[320];
  const int n = snprintf(header, sizeof header,
      "HTTP/1.1 %s\r\nContent-Type: %s\r\nCache-Control: no-cache\r\n"
      "Connection: close\r\nContent-Length: %u\r\n%s\r\n", status, type, (unsigned)len, extra);
  const uint32_t started = millis();
  if (n <= 0 || n >= (int)sizeof header) { c.stop(); return; }
  if (httpWrite(c, (const uint8_t *)header, n, started) && len)
    httpWrite(c, body, len, started);
}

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
  httpResponse(c, "200 OK", "text/html; charset=utf-8", INDEX_HTML_GZ,
               INDEX_HTML_GZ_LEN, "Content-Encoding: gzip\r\n");
#endif
}

void sendPlan(WiFiClient &c) {
#ifndef HAVE_PLAN
  sendText(c, "404 Not Found", "text/plain", "no plan in this firmware");
#else
  httpResponse(c, "200 OK", "application/json", (const uint8_t *)PLAN_JSON, sizeof(PLAN_JSON) - 1);
#endif
}

void sendText(WiFiClient &c, const char *status, const char *type, const char *body) {
  httpResponse(c, status, type, (const uint8_t *)body, strlen(body));
}

// Board status + settings: the first event on /events and the reply to /cmd. Built in a static
// buffer (no String heap churn), so it is valid until the next call.
const char *helloJson(int pendingClients) {
  static char s[1536];
  size_t n = 0;
  appendf(s, sizeof s, &n, "{\"hello\":1,\"name\":\"" AP_SSID "\",\"fw\":\"" FW_NAME "\""
          ",\"chip\":\"ESP32-D0WD-V3\",\"hz\":%d,\"imuHz\":%d", SAMPLE_HZ, IMU_HZ);
  if (bootId) appendf(s, sizeof s, &n, ",\"boot\":%lu", (unsigned long)bootId);
#ifdef HAVE_PLAN
  appendf(s, sizeof s, &n, ",\"plan\":\"%s\"", PLAN_ID);
#else
  appendf(s, sizeof s, &n, ",\"plan\":null");
#endif
  appendf(s, sizeof s, &n, ",\"heap\":%u,\"clients\":%d,\"sd\":%s,\"sdState\":\"%s\",\"sdMode\":\"%s\"",
          (unsigned)ESP.getFreeHeap(), sseCount() + pendingClients,
          sdOk ? "\"logging\"" : "null",                       // "sd" kept for older dashboards
          sdStateStr(), SD_LOG_RUNS ? "runs" : "boot");
  if (sdName[0]) appendf(s, sizeof s, &n, ",\"sdFile\":\"%s\"", sdName);
  appendf(s, sizeof s, &n, ",\"sdRows\":%lu,\"gpsHz\":%.1f,\"gpsSet\":%d,\"gpsOut\":%.1f,"
          "\"gpsBaud\":%lu,\"gpsCfg\":\"%s\"", (unsigned long)sdRows, gpsHz, GPS_RATE_HZ,
          gpsOutHz, (unsigned long)gpsBaud, gpsCfg);
  if (gpsMsg[0]) appendf(s, sizeof s, &n, ",\"gpsMsg\":\"%s\"", gpsMsg);
  if (runArmed && runResumed) appendf(s, sizeof s, &n, ",\"resumed\":\"%s\"", runResumeWhy);
  appendf(s, sizeof s, &n, ",\"jm\":%s,\"can\":%s,\"lora\":%s", jmOk ? "\"ina226\"" : "null",
          canOk ? "\"0x203_0x204\"" : "null", loraOk ? "\"tx\"" : "null");
#if HAVE_TMP116
  if (tmp116Ok) appendf(s, sizeof s, &n, ",\"tmp116\":\"i2c\",\"tmp116Addr\":%u", (unsigned)TMP116_ADDR);
  else          appendf(s, sizeof s, &n, ",\"tmp116\":null");
#endif
  appendf(s, sizeof s, &n, ",\"jmMiss\":%lu,\"loraTx\":%lu,\"loraBusy\":%lu,\"loraErr\":%lu",
          (unsigned long)jmMisses, (unsigned long)loraPackets, (unsigned long)loraBusySkips,
          (unsigned long)loraErrors);
#if HAVE_LORA
  appendf(s, sizeof s, &n, ",\"loraVer\":%d", LORA_PKT_VERSION);
#endif
  appendf(s, sizeof s, &n, ",\"cfg\":{");
  for (size_t k = 0; k < sizeof cfgItems / sizeof cfgItems[0]; k++) {
    const CfgItem &it = cfgItems[k];
    if (isNan(it.val)) appendf(s, sizeof s, &n, "%s\"%s\":null", k ? "," : "", it.key);
    else               appendf(s, sizeof s, &n, "%s\"%s\":%.2f", k ? "," : "", it.key, it.val);
  }
  appendf(s, sizeof s, &n, "}}");
  return s;
}

int sseCount() {
  int n = 0;
  for (WiFiClient &c : sse) if (c.connected()) n++;
  return n;
}

void addSse(WiFiClient &c) {
  static const char head[] = "HTTP/1.1 200 OK\r\n"
                             "Content-Type: text/event-stream\r\n"
                             "Cache-Control: no-cache\r\n"
                             "Connection: keep-alive\r\n"
                             "Access-Control-Allow-Origin: *\r\n"
                             "X-Accel-Buffering: no\r\n\r\nretry: 1500\ndata: ";
  for (int i = 0; i < MAX_SSE; i++) {
    if (sse[i].connected()) continue;
    const char *hello = helloJson(1);
    const uint32_t t0 = millis();
    // Publish the socket only after the whole greeting, so serviceIo cannot interleave events.
    if (httpWrite(c, (const uint8_t *)head, sizeof head - 1, t0) &&
        httpWrite(c, (const uint8_t *)hello, strlen(hello), t0) &&
        httpWrite(c, (const uint8_t *)"\n\n", 2, t0)) sse[i] = c;
    return;
  }
  sendText(c, "503 Service Unavailable", "text/plain", "too many viewers");
  c.stop();
}

// Send each event once without blocking; drop stalled clients so sensors keep running.
void sseBroadcast(const char *json) {
  static char frame[704];
  const int len = snprintf(frame, sizeof frame, "data: %s\n\n", json);
  if (len <= 0 || len >= (int)sizeof frame) return;
  for (int i = 0; i < MAX_SSE; i++) {
    const int fd = sse[i].fd();
    if (fd < 0) continue;                                   // empty slot
    if (!sse[i].connected()) { sse[i].stop(); continue; }   // phone closed it: release the socket
    if (send(fd, frame, len, MSG_DONTWAIT) != len)
      sse[i].stop();   // send buffer full (phone gone) or a partial event: the stream is no good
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
  const String r = qparam(q, "run");
  if (r == "start" && !runArmed) {
    // A Start while already armed is ignored. The dashboard only sends Start when it thinks the
    // board is idle, so a second one is a double tap or a phone that hasn't caught up yet, and
    // restarting would reset the run clock and split the log mid-race. New run = Stop, then Start.
    runArmed = true; runArmT = millis(); runResumed = false;
    runMemSet(true);
    sdRunStart("");
  } else if (r == "stop") {
    if (runArmed) sdRunStop();
    runArmed = false; runResumed = false;
    runMemSet(false);
  }
  if (qparam(q, "set").length()) {
    for (CfgItem &it : cfgItems) it.val = qfloat(q, it.key, it.val);
    cfgSave();
  }
  sendText(c, "200 OK", "application/json", helloJson());
}

void handleHttp() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  WiFiClient c = server.accept();          // core 3.x renamed available() to accept()
#else
  WiFiClient c = server.available();
#endif
  if (!c) return;

  uint32_t t0 = millis();
  String line;
  while (c.connected() && millis() - t0 < 400) {
    if (!c.available()) { serviceIo(); delay(1); continue; }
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
  httpResponse(c, "302 Found", "text/plain", nullptr, 0, "Location: http://192.168.4.1/\r\n");
#else
  if (path.indexOf("hotspot-detect") >= 0 || path.indexOf("ncsi") >= 0 ||
      path.indexOf("connecttest") >= 0)
    sendText(c, "200 OK", "text/html",
             "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  else if (path.indexOf("generate_204") >= 0 || path.indexOf("gen_204") >= 0)
    httpResponse(c, "204 No Content", "text/plain", nullptr, 0);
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

// Helper to calculate power using CANBUS current and I2C voltage
static bool calcPowerW(bool haveV, float volts, bool haveI, float amps,
                       bool haveCur, float motorA, uint8_t dutyPct, float *outW) {
  if (!haveV) return false;
  if (haveI) {
    *outW = volts * amps;
    if (*outW == 0.0f) *outW = 0.0f; // Clear IEEE-754 negative zero (-0.00)
    return true;
  }
  if (haveCur && dutyPct <= 100U) {
    *outW = volts * motorA * ((float)dutyPct / 100.0f);
    if (*outW == 0.0f) *outW = 0.0f;
    return true;
  }
  return false;
}

// Reads every source once for this sample (see struct Snap). Freshness rules live here only:
// IMU within IMU_FRESH_MS, GPS within GPS_STALE_MS, CAN within CAN_FRESH_MS / CAN_CURRENT_FRESH_MS.
static void snapTake(Snap &s, uint16_t seq) {
  s = Snap();                                       // every flag false
  s.seq = seq;
  s.us  = esp_timer_get_time();
  s.ms  = (uint32_t)(s.us / 1000);                  // the same clock millis() reads

  if (imuHaveLatest && s.us - imuLatest.us <= (int64_t)IMU_FRESH_MS * 1000) {
    float u[6];
    imuUnits(imuLatest, u);
    s.haveImu = true;
    s.ax = u[0]; s.ay = u[1]; s.az = u[2];
    s.gx = u[3]; s.gy = u[4]; s.gz = u[5];
  }

  if ((s.havePos = gpsFresh(gps.location))) {
    s.lat = gps.location.lat(); s.lon = gps.location.lng();
    s.fixN = gpsFixN; s.fixAgeMs = gps.location.age();
  }
  if ((s.haveAlt  = gpsFresh(gps.altitude)))   s.altM = gps.altitude.meters();
  if ((s.haveSpd  = gpsFresh(gps.speed)))      s.kmh  = gps.speed.kmph();
  if ((s.haveSats = gpsFresh(gps.satellites))) s.sats = gps.satellites.value();
  if ((s.haveHdop = gpsFresh(gps.hdop)))       s.hdop = gps.hdop.hdop();

  jmRead();
  s.haveV = jm.haveV; s.volts = jm.v;
  s.haveI = jm.haveI; s.amps  = jm.i;

  if ((s.haveRpm = canHaveRpm())) s.rpm = canRpm;
  if ((s.haveCur = canHaveCurrent())) {
    s.motorA = canMotorA; s.inputA = canInputA;
    s.dutyPct = canDutyPct; s.stopReason = canStopReason;
  }
  s.havePwr = calcPowerW(s.haveV, s.volts, s.haveI, s.amps,
                         s.haveCur, s.motorA, s.dutyPct, &s.powerW);

  if ((s.haveTemp = tmp116Fresh())) {
    s.tempC = tmp116TempC; s.tempAgeMs = s.ms - tmp116LastGoodMs;
  }

  s.haveUtc = utcMsAt(s.us, &s.utcMs);
}

// LORA: v2 preserves the v1 layout and appends RPM at byte 80 (82 bytes total).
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

// Cleanup success does not mean the transmission succeeded. Recover after repeated TX
// failures too; an error during cleanup requires immediate reinitialization.
static void loraTxFailed(bool cleanupFailed) {
#if HAVE_LORA
  ++loraErrors;
  if (++loraTxFails >= LORA_TX_FAIL_LIMIT || cleanupFailed) {
    loraOk = false;
    loraRetryAt = millis() + 2000;
  }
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
    loraTxFails = 0;
  } else {
    loraTxFailed(state != RADIOLIB_ERR_NONE);
    Serial.printf("LoRa: TX %s, cleanup code %d\n",
                  completed ? "cleanup failed" : "timed out", (int)state);
  }
#endif
}

// Brings the radio back after an error took it down (see LORA_REINIT_TRIES).
void loraRetry() {
#if HAVE_LORA
  if (loraOk || !loraEverOk || loraReinitFails >= LORA_REINIT_TRIES) return;
  if ((int32_t)(millis() - loraRetryAt) < 0) return;
  loraTxActive = false;
  loraOk = loraBegin();
  if (loraOk) {
    loraTxFails = 0;
    loraReinits++; loraReinitFails = 0;
    Serial.printf("LoRa: radio re-initialised after an error (%lu so far)\n", (unsigned long)loraReinits);
  } else if (++loraReinitFails >= LORA_REINIT_TRIES) {
    Serial.printf("LoRa: %d re-inits failed — off until reboot\n", LORA_REINIT_TRIES);
  } else {
    loraRetryAt = millis() + 10000;
  }
#endif
}

void loraSendTelemetry(const Snap &s) {
#if HAVE_LORA
  if (!loraOk) return;
  // 30 ms slack: samples follow GPS fixes now, so they are ~100 ms apart, not exactly 100.
  if (s.ms - lastLoraTx < (1000UL / LORA_TX_HZ) - 30) return;
  if (loraTxActive) { loraBusySkips++; return; }
  lastLoraTx = s.ms;

  LoraTelemetry p = {};
  p.magic    = 0x5554;
  p.version  = LORA_PKT_VERSION;
  p.seq      = s.seq;
  p.millis32 = s.ms;
  p.bootId   = bootId;

  // A flag bit says the field is a real reading; without it the field is 0 and must be ignored.
  if (s.haveImu) {
    p.flags |= LORA_F_IMU;
    p.ax = s.ax; p.ay = s.ay; p.az = s.az;
    p.gx = s.gx; p.gy = s.gy; p.gz = s.gz;
  }
  if (s.havePos) {
    p.flags |= LORA_F_GPS_POS;
    p.latE7 = (int32_t)llround(s.lat * 10000000.0);
    p.lonE7 = (int32_t)llround(s.lon * 10000000.0);
  }
  if (s.haveAlt)  { p.flags |= LORA_F_ALT;   p.altM     = (float)s.altM; }
  if (s.haveSpd)  { p.flags |= LORA_F_SPEED; p.speedKmh = (float)s.kmh; }
  if (s.haveSats) { p.flags |= LORA_F_SATS;  p.sats     = (uint8_t)(s.sats > 255 ? 255 : s.sats); }
  if (s.haveHdop) { p.flags |= LORA_F_HDOP;  p.hdop     = (float)s.hdop; }
  if (s.haveV)    { p.flags |= LORA_F_VOLTS; p.volts    = s.volts; }
  if (s.haveI)    { p.flags |= LORA_F_AMPS;  p.amps     = s.amps; }
  if (runArmed)   { p.flags |= LORA_F_RUN;   p.armT     = runArmT; }
  if (s.haveUtc)  { p.flags |= LORA_F_UTC;   p.utcMs    = s.utcMs; }
#if LORA_SEND_RPM
  if (s.haveRpm)  { p.flags |= LORA_F_RPM;   p.rpm      = s.rpm; }
#endif

  // RadioLib copies the payload into the radio FIFO before returning.
  // DIO1 reports TxDone; loraPoll() releases the RF switch and counts it.
  const int16_t state = radio.startTransmit((const uint8_t *)&p, sizeof(p));
  if (state == RADIOLIB_ERR_NONE) {
    loraTxActive = true;
    loraTxStarted = millis();
  } else {
    const int16_t cleanup = radio.finishTransmit();
    loraTxFailed(cleanup != RADIOLIB_ERR_NONE);
    Serial.printf("LoRa: start TX failed, RadioLib code %d\n", (int)state);
  }
#else
  (void)s;
#endif
}

void loraDump() {
#if HAVE_LORA
  const char *how = loraOk ? "running"
                  : !loraEverOk ? "STOPPED (init failed at power-on - reboot to retry)"
                  : loraReinitFails >= LORA_REINIT_TRIES ? "STOPPED (re-init failed - reboot to retry)"
                  : "STOPPED (TX error - re-init pending)";
  Serial.printf("LoRa: %s  sent=%lu  skipped(busy)=%lu  errors=%lu  re-inits=%lu  rate=%d Hz  %.3f MHz SF%d  packet v%d (%u bytes%s)\n",
                how, (unsigned long)loraPackets, (unsigned long)loraBusySkips,
                (unsigned long)loraErrors, (unsigned long)loraReinits, LORA_TX_HZ, LORA_FREQ_HZ / 1000000.0, LORA_SF,
                LORA_PKT_VERSION, (unsigned)sizeof(LoraTelemetry), LORA_SEND_RPM ? ", with RPM" : "");
#else
  Serial.println(F("LoRa: compiled out (HAVE_LORA 0)"));
#endif
}

// PACKET, LOGS
// The phone packet: absent values are left out of the JSON, never sent as 0.
void buildPacket(char *buf, size_t sz, const Snap &s) {
  size_t n = 0;
  appendf(buf, sz, &n, "{\"t\":%lu,\"seq\":%u", (unsigned long)s.ms, (unsigned)s.seq);

  if (s.haveImu)
    appendf(buf, sz, &n,
      ",\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f",
      s.ax, s.ay, s.az, s.gx, s.gy, s.gz);

  if (s.havePos) {
    appendf(buf, sz, &n, ",\"lat\":%.6f,\"lon\":%.6f", s.lat, s.lon);
    // fn = which fix this is (counts up by one per new fix), fa = how old it is in ms. The phone
    // uses them to tell a new fix from a repeated one and to time it exactly, at any GPS rate.
    appendf(buf, sz, &n, ",\"fn\":%lu,\"fa\":%lu", (unsigned long)s.fixN, (unsigned long)s.fixAgeMs);
  }
  if (s.haveAlt)  appendf(buf, sz, &n, ",\"alt\":%.1f", s.altM);
  if (s.haveSpd)  appendf(buf, sz, &n, ",\"spd\":%.2f", s.kmh);
  if (s.haveSats) appendf(buf, sz, &n, ",\"sats\":%d", (int)s.sats);
  if (s.haveHdop) appendf(buf, sz, &n, ",\"hdop\":%.1f", s.hdop);

  if (s.haveV) appendf(buf, sz, &n, ",\"v\":%.3f", s.volts);
  if (s.haveI) appendf(buf, sz, &n, ",\"i\":%.3f", s.amps);

  if (s.haveRpm) appendf(buf, sz, &n, ",\"rpm\":%u", (unsigned)s.rpm);
  if (s.haveCur)
    appendf(buf, sz, &n, ",\"motor_a\":%.2f,\"input_a_est\":%.2f,\"duty_pct\":%u,\"stop_reason\":%u",
            s.motorA, s.inputA, (unsigned)s.dutyPct, (unsigned)s.stopReason);
  if (s.havePwr)
    appendf(buf, sz, &n, ",\"power_w\":%.2f", s.powerW);
  if (s.haveTemp)
    appendf(buf, sz, &n, ",\"tmp116_temp_c\":%.4f,\"tmp116_age_ms\":%lu",
            s.tempC, (unsigned long)s.tempAgeMs);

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

#if SD_LOGGING
// Stop after a short write to avoid appending to a partial CSV row.
static bool sdWriteRow(File &file, char *row, size_t len, size_t capacity) {
  if (len + 2 <= capacity) {
    row[len] = '\r'; row[len + 1] = '\n';
    if (file.write((const uint8_t *)row, len + 2) == len + 2) return true;
  }
  sdWriteFails++;
  sdState = SD_ST_WRITEERR; sdOk = false;
  Serial.println(F("SD  : incomplete row — logging stopped. Stop, check the card, then Start to retry."));
  return false;
}

static void sdFlushDue() {
  static uint32_t lastFlush = 0;
  if (!sdOk || millis() - lastFlush < 2000) return;
  lastFlush = millis();
  if (logFile) logFile.flush();
}
#endif

// One data_NN.csv row, columns in the order of the header written by sdOpenFiles(). An absent
// value is an empty cell, never 0 (the SD dashboard reads an empty cell as "no reading").
void logRow(const Snap &s) {
#if SD_LOGGING
  if (!sdOk || !logFile) return;
  char row[384];
  size_t n = 0;
  appendf(row, sizeof row, &n, "%lu,", (unsigned long)s.ms);                      // Millis

  if (s.haveImu) appendf(row, sizeof row, &n, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,",
                         s.ax, s.ay, s.az, s.gx, s.gy, s.gz);                    // Accel, Gyro
  else           appendf(row, sizeof row, &n, ",,,,,,");

  if (s.havePos) appendf(row, sizeof row, &n, "%.6f,%.6f,", s.lat, s.lon);        // Lat, Lon
  else           appendf(row, sizeof row, &n, ",,");
  if (s.haveAlt) appendf(row, sizeof row, &n, "%.1f,", s.altM);                   // Altitude_m
  else           appendf(row, sizeof row, &n, ",");
  if (s.haveSpd) appendf(row, sizeof row, &n, "%.2f,", s.kmh);                    // Speed_kmh
  else           appendf(row, sizeof row, &n, ",");
  if (s.haveSats) appendf(row, sizeof row, &n, "%d,", (int)s.sats);               // Satellites
  else            appendf(row, sizeof row, &n, ",");

  if (s.haveV) appendf(row, sizeof row, &n, "%.3f,", s.volts);                    // Volts_V
  else         appendf(row, sizeof row, &n, ",");
  if (s.haveI) appendf(row, sizeof row, &n, "%.3f,", s.amps);                     // Amps_A
  else         appendf(row, sizeof row, &n, ",");

  if (s.haveRpm) appendf(row, sizeof row, &n, "%u,", (unsigned)s.rpm);            // Motor_RPM
  else           appendf(row, sizeof row, &n, ",");
  if (s.haveCur) appendf(row, sizeof row, &n, "%.2f,%.2f,%u,%u,", s.motorA, s.inputA,
                         (unsigned)s.dutyPct, (unsigned)s.stopReason);           // 0x204 x4
  else           appendf(row, sizeof row, &n, ",,,,");

  if (s.haveUtc) appendf(row, sizeof row, &n, "%lld,", (long long)s.utcMs);       // UtcMs
  else           appendf(row, sizeof row, &n, ",");
  if (bootId) appendf(row, sizeof row, &n, "%lu", (unsigned long)bootId);         // BootId

  if (s.havePos) appendf(row, sizeof row, &n, ",%lu,%lu", (unsigned long)s.fixN, (unsigned long)s.fixAgeMs);
  else           appendf(row, sizeof row, &n, ",,");

  // TMP116 is the last column, so every older column keeps its position.
  if (s.haveTemp) appendf(row, sizeof row, &n, ",%.4f", s.tempC);                 // TMP116_Temp_C
  else            appendf(row, sizeof row, &n, ",");

  // Power new last column
  if (s.havePwr)  appendf(row, sizeof row, &n, ",%.2f", s.powerW);                // Power_W
  else            appendf(row, sizeof row, &n, ",");

  if (sdWriteRow(logFile, row, n, sizeof row)) sdRows++;
#else
  (void)s;
#endif
}

void imuDrain() {
  if (!imuQ) return;
  ImuRaw s;
  const int64_t started = esp_timer_get_time();
  // Bound queue draining so other sensors and networking get a turn.
  for (unsigned rows = 0; rows < 8 && esp_timer_get_time() - started < 4000 &&
       xQueueReceive(imuQ, &s, 0) == pdTRUE; rows++) {
    imuLatest = s;
    imuHaveLatest = true;
    imuCount++;
  }
}

// SD card
static int sdNext __attribute__((unused)) = -1;     // next data_NN number to try; -1 = search from 00
__attribute__((unused)) static bool sdMount() {
#if SD_LOGGING
  if (!SD.begin(PIN_SD_CS, SPI, 4000000) || SD.cardType() == CARD_NONE) {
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

// Preserve existing logs by choosing the next unused data filename.
__attribute__((unused)) static bool sdOpenFiles(const char *why) {
#if SD_LOGGING
  char path[32];
  // The search starts where the last one ended, so Start run stays quick on a card with many runs.
  int i = sdNext < 0 ? 0 : sdNext;
  for (; i < 1000; i++) {
    snprintf(path,  sizeof path,  "/Elec_Test/data_%02d.csv", i);
    if (!SD.exists(path)) break;
  }
  if (i >= 1000) {
    // Every name is taken. Opening `path` now would truncate data_999.csv (FILE_WRITE is "w").
    sdState = SD_ST_NOFILE;
    Serial.println(F("SD  : data_000 to data_999 all exist — copy the logs off and clear /Elec_Test"));
    return false;
  }
  sdNext = i + 1;
  logFile = SD.open(path, FILE_WRITE);
  if (!logFile) {
    sdState = SD_ST_NOFILE;
    Serial.println(F("SD  : card found, but no log file could be opened (full? write-protected?)"));
    return false;
  }
  sdOk = true; sdState = SD_ST_LOGGING; sdRows = 0;
  snprintf(sdName, sizeof sdName, "%s", path + 11);    // after "/Elec_Test/"

  char board[16];
  boardIdStr(board, sizeof board);
  logFile.printf("# " FW_NAME " · board=%s", board);
  if (bootId) logFile.printf(" · boot_id=%lu", (unsigned long)bootId);
  else        logFile.print(" · boot_id=unknown");
  logFile.printf(" · sample_hz=%d · gps_hz=%.1f · gps_set=%d · imu_hz=%d · accel_range=4g · gyro_range=250dps"
                 " · cal_applied=0 · accel_offset_mps2=%.4f,%.4f,%.4f"
                 " · utc=gps_pps(offset_s=%d)"
                 " · jm=%s · jm_current=%d · can=%s",
                 SAMPLE_HZ, gpsOutHz, GPS_RATE_HZ, IMU_HZ, accOff[0], accOff[1], accOff[2],
                 UTC_SECOND_OFFSET, jmOk ? "ina226" : "none", JM_HAVE_CURRENT,
                 canOk ? "0x203_0x204_500k" : "none");
#if JM_HAVE_CURRENT
  logFile.printf(" · r_shunt_ohm=%.5f", JM_R_SHUNT);
#endif
  logFile.printf(" · plan=%s · log=%s", PLAN_ID_STR, SD_LOG_RUNS ? "per_run" : "from_boot");
  if (why && why[0]) logFile.printf(" · %s", why);
  logFile.print("\n");
  // Column names — must stay in the same order as the cells logRow() writes.
  logFile.println(F("Millis,AccelX_mps2,AccelY_mps2,AccelZ_mps2,GyroX_dps,GyroY_dps,GyroZ_dps,"
                    "Latitude,Longitude,Altitude_m,Speed_kmh,Satellites,Volts_V,Amps_A,Motor_RPM,"
                    "MotorCurrent_A,InputCurrentEstimate_A,Duty_pct,StopReason,UtcMs,BootId,"
                    "GpsFix,GpsAge_ms,TMP116_Temp_C,Power_W"));
  logFile.flush();
  Serial.printf("SD  : logging to %s (card %llu MB)\n", path, (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));

  return true;
#else
  (void)why;
  return false;
#endif
}

__attribute__((unused)) static void sdCloseFiles() {
#if SD_LOGGING
  if (logFile) { logFile.flush(); logFile.close(); }
  sdOk = false;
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

// Mount SD at boot; start logging immediately when SD_LOG_RUNS is 0.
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

// GPS: count RMC sentences and schedule samples from new fixes.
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

// Prefer fresh GPS fixes once half a sample period has elapsed.
// Allow 1/3-period timer slack while fixes arrive; otherwise use fixed-rate sampling.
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
  // It pauses the IMU and waits on the keyboard, so never in the middle of a run.
  if (runArmed) { Serial.println(F("Flip test: stop the run first (it pauses IMU sampling)")); return; }
  imuPaused = true;
  float up[3], down[3];
  auto grab = [&](float *o) {
    double s[3] = { 0, 0, 0 };
    int used = 0;
    for (int i = 0; i < 200; i++) {
      sensors_event_t a, g, t;
      const bool got = i2cLock();
      if (got) { imu.getEvent(&a, &g, &t); i2cUnlock(); }
      if (got && i >= 5) { s[0] += a.acceleration.x; s[1] += a.acceleration.y; s[2] += a.acceleration.z; used++; }
      delay(10);
    }
    for (int k = 0; k < 3; k++) o[k] = used ? s[k] / used : NAN;
  };
  Serial.println(F("Flip test: hold UPRIGHT and still, then press Enter."));
  while (Serial.read() != '\n') { serviceIo(); delay(10); }
  grab(up);
  Serial.println(F("Now INVERT the board, hold still, press Enter."));
  while (Serial.read() != '\n') { serviceIo(); delay(10); }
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
  Serial.println(F("  I = not measured on INA226 (JM_HAVE_CURRENT 0 - using CAN 0x204)"));
  float powerW = 0.0f;
  if (calcPowerW(jm.haveV, jm.v, jm.haveI, jm.i,
                 canHaveCurrent(), canMotorA, canDutyPct, &powerW))
    Serial.printf("  P = %.2f W  (V=%.3f V * Imotor=%.2f A * duty=%u%%)\n",
                  powerW, jm.v, canMotorA, (unsigned)canDutyPct);
  else
    Serial.println(F("  P = no data (waiting for both INA226 voltage and fresh CAN 0x204)"));
#endif
}

struct SerialCmd { char key; void (*run)(); const char *help; };
static const SerialCmd serialCmds[] = {
  { 'c', flipTest,   "flip test" },
  { 's', i2cScan,    "I2C scan" },
  { 'j', jmDump,     "joulemeter" },
  { 'k', canDump,    "CAN status (RPM 0x203, current 0x204)" },
  { 'm', tmp116Dump, "TMP116 real temperature" },
  { 'l', loraDump,   "LoRa status" },
  { 'd', sdDump,     "SD card" },
  { 'g', gpsDump,    "GPS" },
  { 'G', gpsFactory, "GPS factory reset" },
  { 'u', utcDump,    "UTC/PPS/IMU check" },
};

// SETUP / LOOP
void setup() {
  canPinsIdle();  // Before serial delays and sensor setup, even when HAVE_CAN is 0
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

// Resume runs after crashes/brownouts; power-on and reset-button boots end the run.
  {
    const esp_reset_reason_t why = esp_reset_reason();
    const bool midRunReset = why == ESP_RST_BROWNOUT || why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
                             why == ESP_RST_TASK_WDT || why == ESP_RST_WDT || why == ESP_RST_SW;
    const bool wasArmed = runMem.magic == RUNMEM_MAGIC && runMem.armed == 1 && runMem.inv == ~1u;
    const bool crashLoop = wasArmed && runMem.resumes >= RUN_MAX_QUICK_RESUMES;
    if (midRunReset && wasArmed && !crashLoop) {
      runMem.resumes++;
      runResumeWhy = why == ESP_RST_BROWNOUT ? "brownout" : why == ESP_RST_PANIC ? "crash"
                   : why == ESP_RST_SW ? "software reset" : "watchdog";
      runArmed = true; runArmT = millis(); runResumed = true;
      char note[48];
      snprintf(note, sizeof note, "resumed after a %s reset", runResumeWhy);
      Serial.printf("RUN : %s — run carried on\n", note);
      sdRunStart(note);
    } else {
      if (midRunReset && crashLoop)
        Serial.printf("RUN : %d resets within a minute of each other — run NOT carried on (crash loop?)\n",
                      RUN_MAX_QUICK_RESUMES + 1);
      runMemSet(false);
    }
  }

#if HAVE_LORA
  loraOk = loraBegin();
  loraEverOk = loraOk;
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
  Serial.print(F("Serial:"));
  for (size_t k = 0; k < sizeof serialCmds / sizeof serialCmds[0]; k++)
    Serial.printf("%s '%c' %s", k ? " ·" : "", serialCmds[k].key, serialCmds[k].help);
  Serial.println(".");

  if (imuOk) {
    xTaskCreatePinnedToCore(imuTask, "imu", 6144, NULL, 2, NULL, 1);
    Serial.printf("IMU : %d Hz task running\n", IMU_HZ);
  }
}

// A resumed run that has kept going for a minute is not a crash loop: clear the count.
void runResumeSettle() {
  if (runMem.resumes != 0 && millis() > 60000) runMem.resumes = 0;
}

// One 10 Hz sample: phone packet, LoRa packet and SD row, all with the same sequence number.
void sampleTick() {
  const uint32_t now = millis();
  if (!sampleDue(now, lastSample, gpsFixReady, gpsFixMs)) return;
  lastSample = now;
  gpsFixReady = false;

  Snap s;
  snapTake(s, seq++);

  char buf[640];
  buildPacket(buf, sizeof buf, s);
  sseBroadcast(buf);
  loraSendTelemetry(s);
  logRow(s);
}

// Service sensors, telemetry and logs during loop() and HTTP waits.
void serviceIo() {
  loraPoll();
  gpsPump();
  utcPoll();
  imuDrain();
  canPoll();
  tmp116Poll();     // non-blocking: one real I2C read every 500 ms, returns at once in between
  sampleTick();
#if SD_LOGGING
  sdFlushDue();
#endif
}

void loop() {
#if CAPTIVE_PORTAL
  dns.processNextRequest();
#endif
  handleHttp();

  serviceIo();
  gpsRateTick();
  canHealth();
  loraRetry();
  runResumeSettle();

  if (Serial.available()) {
    const int ch = Serial.read();
    for (const SerialCmd &cmd : serialCmds)
      if (cmd.key == ch) { cmd.run(); break; }
  }
}