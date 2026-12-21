/*
T-TWR Rev2.1 status UI: OLED, battery (AXP2101) and GPS, all in one low-priority
task on core 0, so slow I2C transfers never stall the audio loop on core 1.
The main loop only publishes a small state snapshot (ttwrUiPublish).
I2C (Wire) is used by this task alone after setup.
*/
#pragma once
#ifdef BOARD_TTWR_REV21

#include <Arduino.h>
#include <U8g2lib.h>
#include <TinyGPSPlus.h>
#include "boardTtwr.h"

// Set -DKV4P_OLED_SH1106 if the panel turns out to be an SH1106 (2 px offset / garbage columns).
#ifdef KV4P_OLED_SH1106
static U8G2_SH1106_128X64_NONAME_F_HW_I2C ttwrOled(U8G2_R0, U8X8_PIN_NONE);
#else
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C ttwrOled(U8G2_R0, U8X8_PIN_NONE);
#endif

enum TtwrUiMode : uint8_t { UI_STOPPED = 0, UI_RX, UI_TX };
enum TtwrUiLink : uint8_t { UI_LINK_NONE = 0, UI_LINK_USB, UI_LINK_BLE, UI_LINK_BOTH };

struct TtwrUiSnapshot {
  TtwrUiMode mode = UI_STOPPED;
  bool squelchOpen = false;     // signal present (audio flowing)
  bool radioOk = false;
  bool configValid = false;
  float freqRx = 0;
  float freqTx = 0;
  uint8_t ctcssRx = 0;
  uint8_t rssi = 0;             // 0..255
  uint8_t txLevel = 0;          // 0..255 while keyed
  bool highPower = true;
  bool uhf = false;
  bool physPtt = false;
  TtwrUiLink link = UI_LINK_NONE;
  int memoryId = -1;
  uint8_t volume = 0;
  uint8_t squelch = 0;
  uint8_t ctcssTx = 0;
  bool localTx = false;         // standalone TX from the front panel
  bool keyLock = false;         // front-panel controls locked (PTT still works)
  bool bleOff = false;          // BLE switched off from the front panel (PWR hold)
  bool remote = false;          // a host app is connected: local tuning is locked
  bool overlay = false;         // show the local-control line (recent front-panel input)
  char overlayText[22] = {};
  // Radio-not-found diagnostics (bring-up)
  uint16_t diagHandshakes = 0;
  uint16_t diagRxBytes = 0;     // bytes ever seen from the radio UART
  uint8_t diagLast[6] = {};     // last bytes seen
  uint8_t diagPd = 0, diagRxLevel = 0;
};

static TtwrUiSnapshot ttwrUiShared;
static portMUX_TYPE ttwrUiMux = portMUX_INITIALIZER_UNLOCKED;
static TinyGPSPlus ttwrGps;
static TaskHandle_t ttwrUiTask = nullptr;

static inline void ttwrUiPublish(const TtwrUiSnapshot &s) {
  portENTER_CRITICAL(&ttwrUiMux);
  ttwrUiShared = s;
  portEXIT_CRITICAL(&ttwrUiMux);
}

// All on-screen text is upper case.
static void ttwrDraw(int x, int y, const char *str) {
  char b[40]; size_t i = 0;
  for (; str[i] && i < sizeof(b) - 1; i++) b[i] = (char)toupper((unsigned char)str[i]);
  b[i] = 0;
  ttwrOled.drawStr(x, y, b);
}

static void ttwrUiDrawBar(int x, int y, int w, int h, int value, int maxValue) {
  ttwrOled.drawFrame(x, y, w, h);
  int fill = (int)((long)(w - 2) * constrain(value, 0, maxValue) / maxValue);
  if (fill > 0) ttwrOled.drawBox(x + 1, y + 1, fill, h - 2);
}

static void ttwrUiRender(const TtwrUiSnapshot &s, int battPct, bool charging, bool gpsFix, int sats) {
  ttwrOled.clearBuffer();
  // Status line
  ttwrOled.setFont(u8g2_font_6x10_tf);
  const char *link = s.link == UI_LINK_BOTH ? "USB+BLE" : s.link == UI_LINK_USB ? "USB" : s.link == UI_LINK_BLE ? "BLE" : "--";
  ttwrDraw(0, 8, s.bleOff ? "BLE_OFF" : link);
  char buf[24];
  snprintf(buf, sizeof(buf), "%s%s", gpsFix ? "GPS" : "gps", gpsFix ? "" : "?");
#if TTWR_GPS_ENABLE
  ttwrDraw(48, 8, buf);
#endif
  if (battPct >= 0) snprintf(buf, sizeof(buf), "%s%d%%", charging ? "+" : "", battPct);
  else snprintf(buf, sizeof(buf), "--%%");
  ttwrDraw(128 - ttwrOled.getStrWidth(buf), 8, buf);
  if (s.keyLock) {   // small padlock between the GPS and battery fields
    ttwrOled.drawFrame(100 - 14, 4, 7, 5);
    ttwrOled.drawBox(100 - 15, 6, 9, 4);
    ttwrOled.drawHLine(100 - 13, 2, 5);
    ttwrOled.drawVLine(100 - 13, 2, 3);
    ttwrOled.drawVLine(100 - 9, 2, 3);
  }
  ttwrOled.drawHLine(0, 11, 128);

  if (!s.radioOk) {
    ttwrOled.setFont(u8g2_font_8x13B_tf);
    ttwrDraw(8, 28, "RADIO NOT FOUND");
    ttwrOled.setFont(u8g2_font_5x7_tf);
    char d[28];
    snprintf(d, sizeof(d), "st%u hs%u rx%u pd%d r%d", (unsigned)ttwrStage, (unsigned)ttwrDiagHs, (unsigned)diagRadioRxBytes, digitalRead(TTWR_PIN_PD), digitalRead(TTWR_PIN_RF_RXD));
    ttwrDraw(0, 42, d);
    snprintf(d, sizeof(d), "%02X %02X %02X %02X %02X %02X", diagRadioLast[0], diagRadioLast[1], diagRadioLast[2], diagRadioLast[3], diagRadioLast[4], diagRadioLast[5]);
    ttwrDraw(0, 52, d);
    snprintf(d, sizeof(d), "lp%u f%u lost%u err%u pr%u", (unsigned)ttwrLoopStage, (unsigned)ttwrDiagFound, (unsigned)ttwrDiagLost, (unsigned)ttwrDiagErr, (unsigned)ttwrDiagProbes);
    ttwrDraw(0, 62, d);
    ttwrOled.sendBuffer();
    return;
  }

  // Frequency
  ttwrOled.setFont(u8g2_font_logisoso18_tn);
  if (s.configValid) {
    float f = (s.mode == UI_TX) ? s.freqTx : s.freqRx;
    snprintf(buf, sizeof(buf), "%.4f", f);
  } else {
    snprintf(buf, sizeof(buf), "-----.----");
  }
  ttwrDraw(2, 36, buf);
  ttwrOled.setFont(u8g2_font_6x10_tf);
  ttwrDraw(104, 36, "MHz");

  // Mode line
  ttwrOled.setFont(u8g2_font_8x13B_tf);
  const char *m = s.mode == UI_TX ? "TX" : (s.mode == UI_STOPPED ? "STOP" : (s.squelchOpen ? "RX" : "idle"));
  if (s.mode == UI_TX) {
    ttwrOled.drawBox(0, 41, 28, 14);
    ttwrOled.setDrawColor(0);
    ttwrDraw(4, 52, m);
    ttwrOled.setDrawColor(1);
  } else {
    ttwrDraw(2, 52, m);
  }
  // Level: TX audio level while keyed, otherwise RSSI
  int level = s.mode == UI_TX ? s.txLevel : s.rssi;
  ttwrUiDrawBar(36, 43, 60, 10, level, 255);
  ttwrOled.setFont(u8g2_font_6x10_tf);
  ttwrDraw(100, 52, s.highPower ? "HI" : "LO");

  // Footer
  if (s.overlay || s.remote) {
    ttwrOled.drawBox(0, 54, 128, 10);
    ttwrOled.setDrawColor(0);
    ttwrDraw(2, 63, s.overlay ? s.overlayText : "REMOTE CONTROL");
    ttwrOled.setDrawColor(1);
    ttwrOled.sendBuffer();
    return;
  }
  if (s.ctcssRx) snprintf(buf, sizeof(buf), "T%02u", s.ctcssRx); else snprintf(buf, sizeof(buf), "T--");
  ttwrDraw(0, 63, buf);
  ttwrDraw(28, 63, s.uhf ? "UHF" : "VHF");
  if (s.memoryId >= 0) { snprintf(buf, sizeof(buf), "M%d", s.memoryId); ttwrDraw(60, 63, buf); }
  if (TTWR_GPS_ENABLE && gpsFix) { snprintf(buf, sizeof(buf), "%dsat", sats); ttwrDraw(128 - ttwrOled.getStrWidth(buf), 63, buf); }
  ttwrOled.sendBuffer();
}

// Status pixel (GPIO42, WS2812-type). Brightness is kept low: at full scale it is blinding.
#ifndef TTWR_PIXEL_LEVEL
#define TTWR_PIXEL_LEVEL 24            // 0..255 peak channel value for "active" colours
#endif
#define TTWR_PIXEL_IDLE 3              // dim indicator for idle-with-link

// Priority: radio missing (red blink) > TX (red) > low battery (amber blink) > RX signal (green) >
// key lock (purple) > link up (dim blue) > off.
static void ttwrUiPixel(const TtwrUiSnapshot &s, int battPct, bool charging, uint32_t now) {
  static uint32_t last = 0xFFFFFFFF;
  const uint8_t L = TTWR_PIXEL_LEVEL;
  bool blink = (now / 500) & 1;
  uint8_t r = 0, g = 0, b = 0;
  if (!s.radioOk) { if (blink) r = L; }
  else if (s.mode == UI_TX || s.localTx) { r = L; }
  else if (battPct >= 0 && battPct < 15 && !charging) { if (blink) { r = L; g = L / 2; } }
  else if (s.mode == UI_RX && s.squelchOpen) { g = L; }
  else if (s.keyLock) { r = L / 2; b = L / 2; }
  else if (s.link != UI_LINK_NONE) { b = TTWR_PIXEL_IDLE; }
  uint32_t packed = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (packed == last) return;           // only touch the RMT when the colour changes
  last = packed;
  neopixelWrite(TTWR_PIN_PIXELS, r, g, b);
}

// PWR button = AXP2101 power key. The firmware sees it through the PMU IRQ line (GPIO 4): press/release edges.
// A hold of TTWR_PWR_HOLD_MS (while still held) raises ttwrPwrHoldEvent. The chip itself powers off at 6 s.
#define TTWR_PWR_HOLD_MS 3000
static volatile bool ttwrPwrHoldEvent = false;
static void ttwrPwrKeyPoll(uint32_t now) {
  static bool pressed = false, fired = false;
  static uint32_t t0 = 0, lastPoll = 0;
  if (!ttwrPmuOk) return;
  if (now - lastPoll >= 30) {
    lastPoll = now;
    if (digitalRead(TTWR_PIN_PMU_IRQ) == LOW) {
      ttwrPmu.getIrqStatus();
      if (ttwrPmu.isPekeyNegativeIrq()) { pressed = true; fired = false; t0 = now; }
      if (ttwrPmu.isPekeyPositiveIrq()) { pressed = false; }
      ttwrPmu.clearIrqStatus();
    }
  }
  if (pressed && !fired && now - t0 >= TTWR_PWR_HOLD_MS) { fired = true; ttwrPwrHoldEvent = true; }
}

// Set by the txcal/txclip console tests, which run inside the console handler and block the main loop (so the normal
// "TX" snapshot is never published while they key the radio).
static volatile bool ttwrTestKeyed = false;

static void ttwrUiTaskFn(void *) {
#if TTWR_GPS_ENABLE
  Serial2.begin(9600, SERIAL_8N1, TTWR_PIN_GNSS_RX, TTWR_PIN_GNSS_TX);
#endif
  uint32_t lastDraw = 0, lastBatt = 0;
  int battPct = -1;
  bool charging = false;
  // While keyed the OLED redraw (an I2C burst every 250 ms) and the PMU battery poll are audible on the air as a 4 Hz tick
  // (measured on the SDR: a 40 ms burst every 250 ms, gone with the redraw paused). So the screen is drawn once at the start
  // of a transmission (before the module's audio path opens, about 0.9 s after carrier-on) and left alone until it ends.
  bool drewKeyed = false;
  for (;;) {
#if TTWR_GPS_ENABLE
    while (Serial2.available()) ttwrGps.encode(Serial2.read());
#endif
    ttwrRouteApply();
    uint32_t now = millis();
    ttwrPwrKeyPoll(now);
    if (!drewKeyed && now - lastBatt >= 2000) {
      lastBatt = now;
      battPct = ttwrBatteryPercent();
      charging = ttwrIsCharging();
      ttwrBattMvShared = ttwrBatteryMilliVolts();
      ttwrChargingShared = charging;
    }
    if (now - lastDraw >= 250) {
      lastDraw = now;
      TtwrUiSnapshot s;
      portENTER_CRITICAL(&ttwrUiMux);
      s = ttwrUiShared;
      portEXIT_CRITICAL(&ttwrUiMux);
      bool keyed = s.mode == UI_TX || s.localTx || ttwrTestKeyed;
      if (!(keyed && drewKeyed)) {   // keyed and already drawn: leave the screen and the I2C bus alone
        ttwrUiPixel(s, battPct, charging, now);
        bool fix = ttwrGps.location.isValid() && ttwrGps.location.age() < 5000;
        ttwrUiRender(s, battPct, charging, fix, (int)ttwrGps.satellites.value());
        drewKeyed = keyed;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Call once from setup(), after ttwrBoardInit() (Wire is already running).
static inline void ttwrUiBegin() {
  uint8_t addr = (ttwrBand == TTWR_BAND_VHF) ? TTWR_OLED_ADDR_VHF : TTWR_OLED_ADDR_UHF;
  ttwrOled.setI2CAddress(addr << 1);
  ttwrOled.begin();
  ttwrOled.setBusClock(400000);
  ttwrOled.clearBuffer();
  ttwrOled.setFont(u8g2_font_8x13B_tf);
  ttwrDraw(8, 28, "kv4p T-TWR");
  ttwrOled.setFont(u8g2_font_6x10_tf);
  ttwrDraw(8, 46, ttwrBand == TTWR_BAND_UHF ? "UHF  PgPilot fw" : "VHF  PgPilot fw");
  ttwrOled.sendBuffer();
  xTaskCreatePinnedToCore(ttwrUiTaskFn, "ttwrUi", 6144, nullptr, 1, &ttwrUiTask, 0);
}

#endif  // BOARD_TTWR_REV21
