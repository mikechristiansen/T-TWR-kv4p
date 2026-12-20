#ifndef TTWR_GATE
#define TTWR_GATE -1
#endif
// Bring-up bisect: with -DTTWR_GATE=n, setup() parks at gate n printing "gate n".
#define TTWR_GATE_POINT(n) do { if (TTWR_GATE == (n)) { for (;;) { Serial.printf("gate %d\n", (n)); esp_task_wdt_reset(); delay(500); } } } while (0)

/*
T-TWR Rev2.1 board layer for the kv4p/PgPilot firmware.
Pin map from LilyGO T-TWR lib utilities.h and schematic T-TWR-Plus_Rev2.1.pdf.
Only compiled when BOARD_TTWR_REV21 is defined.
*/
#pragma once

// GPS is unused for now: its power rail (ALDO4) stays off and the UI hides the GPS fields.
// Build with -DTTWR_GPS_ENABLE=1 to bring it back.
#ifndef TTWR_GPS_ENABLE
#define TTWR_GPS_ENABLE 0
#endif
#ifdef BOARD_TTWR_REV21

#include <Arduino.h>
#include <Wire.h>

#define XPOWERS_CHIP_AXP2101
#include <XPowersLib.h>

// ---- Radio (SA868) ----
// kv4p naming is from the ESP32's point of view: RXD = pin the ESP receives on.
// LilyGO's own firmware puts the radio on UART1 and the GPS on UART2; do the same.
#define RadioSerial Serial1
#define TTWR_PIN_RF_RXD      48   // ESP RX <- SA868 TXD
#define TTWR_PIN_RF_TXD      39   // ESP TX -> SA868 RXD
#define TTWR_PIN_PTT         41   // active low, same as kv4p
#define TTWR_PIN_PD          40   // high = module on
#define TTWR_PIN_SQ           2   // Rev2.1: LOW when receiving a signal (carrier detect)
// ---- Audio ----
#define TTWR_PIN_AUDIO_IN     1   // SA868 AF_OUT -> ADC1_CH0 via AC-coupled offset circuit (~1/2 rail bias in hardware)
#define TTWR_PIN_AUDIO_OUT   18   // ESP -> 1.5k + 10nF low-pass (~10 kHz) -> radio MIC_IN. Use PWM/PDM, not DAC.
#define TTWR_PIN_MIC_CH_SEL  17   // LOW (default): onboard mic -> radio. HIGH: ESP audio -> radio, mic -> ESP ADC (GPIO15)
#define TTWR_PIN_ESP_MIC_ADC 15   // onboard mic (valid only when MIC_CH_SEL is HIGH)
#define TTWR_PIN_SPK_PWM     45   // ESP tone/audio to speaker amp (only when PMU ALDO3 = AudioSwitchEn is on)
// ---- UI / peripherals ----
#define TTWR_PIN_PTT_BUTTON   3
#define TTWR_PIN_BTN_DOWN     0   // BOOT button
#define TTWR_PIN_ENC_A       47
#define TTWR_PIN_ENC_B       46
#define TTWR_PIN_ENC_OK      21
#define TTWR_PIN_PIXELS      42
#define TTWR_PIN_I2C_SDA      8
#define TTWR_PIN_I2C_SCL      9
#define TTWR_PIN_PMU_IRQ      4
#define TTWR_PIN_GNSS_RX      5   // ESP RX (L76K TX)
#define TTWR_PIN_GNSS_TX      6
#define TTWR_PIN_GNSS_PPS     7
#define TTWR_OLED_ADDR_VHF 0x3C   // schematic: strap resistors R51/R52 encode the band
#define TTWR_OLED_ADDR_UHF 0x3D

// SA868 has no H/L pin on Rev2.1 (R6 NC): TX power is the FIRST field of
// AT+DMOSETGROUP (0 = high, 1 = low; the SA818's bandwidth field is absent).
// The firmware advertises HAS_HL so the app shows a power control, and applies it
// through sa818GroupLead() in the .ino instead of a pin.

enum TtwrBand : uint8_t { TTWR_BAND_UNKNOWN = 0, TTWR_BAND_VHF, TTWR_BAND_UHF };

static XPowersAXP2101 ttwrPmu;
static bool ttwrPmuOk = false;
static TtwrBand ttwrBand = TTWR_BAND_UNKNOWN;

static inline bool ttwrI2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}


// ---- Bring-up diagnostics, readable by the OLED task while setup() is still running ----
static volatile uint8_t  ttwrStage = 0;          // setup() progress
static volatile uint8_t  ttwrLoopStage = 0;       // last loop() step started (0 = loop never ran)
static volatile uint16_t ttwrDiagHs = 0;
static volatile uint8_t  ttwrDiagFound = 0, ttwrDiagLost = 0, ttwrDiagErr = 0, ttwrDiagProbes = 0;         // radio handshakes attempted
static volatile uint16_t diagRadioRxBytes = 0;   // bytes ever received from the radio UART
static volatile uint8_t  diagRadioLast[6] = {};  // last of them
static inline void diagNoteRadioByte(uint8_t c) {
  diagRadioRxBytes = diagRadioRxBytes + 1;
  for (int i = 0; i < 5; i++) diagRadioLast[i] = diagRadioLast[i + 1];
  diagRadioLast[5] = c;
}

// ---- Recovery: hold the BOOT/DOWN button (GPIO0) ~3 s at any time to reboot into the
// ROM download mode, without needing to replug or reach a reset button. Runs in its own
// task, started first thing in setup(), so it works even if later init hangs or USB dies.
#include <soc/rtc_cntl_reg.h>
#include <esp_system.h>
static void ttwrRecoveryTask(void *) {
  pinMode(0, INPUT_PULLUP);
  uint32_t heldMs = 0;
  for (;;) {
    heldMs = (digitalRead(0) == LOW) ? heldMs + 50 : 0;
    if (heldMs >= 3000) {
      REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
      esp_restart();
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}
static inline void ttwrRecoveryBegin() {
#ifndef TTWR_ENABLE_RECOVERY
  return;   // off by default: a terminal asserting DTR can look like a held BOOT button. Use the console `dl` command.
#endif
  xTaskCreate(ttwrRecoveryTask, "ttwrRecov", 2048, nullptr, 1, nullptr);
}

// Call first in setup(), before earlyRadioPinsSetup(). Does not touch audio.
static inline void ttwrBoardInit() {
  // Keep the radio off the air and in RX until the firmware takes over.
  pinMode(TTWR_PIN_PTT, OUTPUT);
  digitalWrite(TTWR_PIN_PTT, HIGH);
  // Route ESP audio to the radio mic; the onboard mic goes to the ESP ADC.
  pinMode(TTWR_PIN_MIC_CH_SEL, OUTPUT);
  digitalWrite(TTWR_PIN_MIC_CH_SEL, HIGH);
  TTWR_GATE_POINT(10);

  Wire.begin(TTWR_PIN_I2C_SDA, TTWR_PIN_I2C_SCL);
  TTWR_GATE_POINT(11);
  ttwrPmuOk = ttwrPmu.begin(Wire, AXP2101_SLAVE_ADDRESS, TTWR_PIN_I2C_SDA, TTWR_PIN_I2C_SCL);
  TTWR_GATE_POINT(12);
  if (ttwrPmuOk) {
    ttwrPmu.enableBattDetection();
    ttwrPmu.enableVbusVoltageMeasure();
    ttwrPmu.enableBattVoltageMeasure();
    ttwrPmu.enableSystemVoltageMeasure();
#if TTWR_GPS_ENABLE
    ttwrPmu.setALDO4Voltage(3300);  // GPS
    ttwrPmu.enableALDO4();
#else
    ttwrPmu.disableALDO4();         // GPS unused: keep its rail off to save current
#endif
    ttwrPmu.disableALDO3();         // speaker amp stays under radio control
    ttwrPmu.disableDLDO1();         // radio flash/downloader port: not used
    ttwrPmu.setChargingLedMode(XPOWERS_CHG_LED_OFF);
    ttwrPmu.disableIRQ(XPOWERS_AXP2101_ALL_IRQ);
    ttwrPmu.clearIrqStatus();
    ttwrPmu.enableIRQ(XPOWERS_AXP2101_PKEY_POSITIVE_IRQ | XPOWERS_AXP2101_PKEY_NEGATIVE_IRQ);  // PWR button edges (read in the UI task)
    pinMode(TTWR_PIN_PMU_IRQ, INPUT_PULLUP);
  }
  TTWR_GATE_POINT(13);
  // OLED strap tells us which SA868 is fitted.
  if (ttwrI2cProbe(TTWR_OLED_ADDR_UHF)) ttwrBand = TTWR_BAND_UHF;
  else if (ttwrI2cProbe(TTWR_OLED_ADDR_VHF)) ttwrBand = TTWR_BAND_VHF;
  TTWR_GATE_POINT(14);
}

// ---- Audio routing: standalone (no host app) vs host (app connected) ----
// Standalone: onboard mic -> radio (MIC_CH_SEL low, mic LDO on) and radio audio -> speaker
//   amp (PMU ALDO3 off, so the radio's own AudioON/squelch controls the amp).
// Host:       ESP audio -> radio (MIC_CH_SEL high) and the speaker is kept silent:
//   ALDO3 on hands the amp to the ESP, whose speaker pin (GPIO45) idles low.
// The PMU is on I2C, which the UI task owns after setup, so the main loop only posts a
// request (ttwrRequestRoute) and the UI task applies it (ttwrRouteApply).
static volatile int8_t ttwrRouteWanted = -1;   // -1 none, 0 host, 1 standalone
static volatile int8_t ttwrRouteDone = -1;
static volatile int8_t ttwrRouteOverride = -1;  // console: -1 auto, 0 host, 1 standalone
static volatile int8_t ttwrAldo3Force = -1;     // console: request ALDO3 0/1 (UI task applies)
static volatile int ttwrBattMvShared = -1;
static volatile bool ttwrChargingShared = false;

static inline void ttwrRequestRoute(bool standalone) { ttwrRouteWanted = standalone ? 1 : 0; }
static inline bool ttwrRouteIsStandalone() { return ttwrRouteDone == 1; }

static inline void ttwrRouteApply() {   // UI task only
  if (ttwrAldo3Force >= 0) {
    if (ttwrPmuOk) { if (ttwrAldo3Force) { ttwrPmu.setALDO3Voltage(3300); ttwrPmu.enableALDO3(); } else ttwrPmu.disableALDO3(); }
    ttwrAldo3Force = -1;
  }
  int8_t want = ttwrRouteWanted;
  if (want < 0 || want == ttwrRouteDone) return;
  if (want == 1) {
    digitalWrite(TTWR_PIN_MIC_CH_SEL, LOW);
    pinMode(TTWR_PIN_SPK_PWM, INPUT);
    if (ttwrPmuOk) {
      ttwrPmu.setBLDO1Voltage(2000);
      ttwrPmu.enableBLDO1();        // onboard mic supply
      ttwrPmu.disableALDO3();       // radio -> speaker
    }
  } else {
    // Silence the speaker first, then hand the amp to the ESP.
    pinMode(TTWR_PIN_SPK_PWM, OUTPUT);
    digitalWrite(TTWR_PIN_SPK_PWM, LOW);
    if (ttwrPmuOk) {
      ttwrPmu.setALDO3Voltage(3300);
      ttwrPmu.enableALDO3();
      ttwrPmu.disableBLDO1();
    }
    digitalWrite(TTWR_PIN_MIC_CH_SEL, HIGH);
  }
  ttwrRouteDone = want;
}

static inline int ttwrBatteryMilliVolts() { return ttwrPmuOk ? ttwrPmu.getBattVoltage() : -1; }
static inline int ttwrBatteryPercent()    { return (ttwrPmuOk && ttwrPmu.isBatteryConnect()) ? ttwrPmu.getBatteryPercent() : -1; }
static inline bool ttwrIsCharging()       { return ttwrPmuOk && ttwrPmu.isCharging(); }

#endif  // BOARD_TTWR_REV21
