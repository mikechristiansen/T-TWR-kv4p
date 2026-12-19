/*
T-TWR Rev2.1 front-panel input: rotary encoder (interrupt-driven, so turns are
not lost while the main loop is busy reading audio) and the OK / DOWN buttons.
The physical PTT button stays in buttons.h.
*/
#pragma once
#ifdef BOARD_TTWR_REV21

#include <Arduino.h>
#include "boardTtwr.h"

// ---- Encoder: full-step gray-code state table (one count per detent) ----
#define TTWR_ENC_START     0x0
#define TTWR_ENC_CW_FINAL  0x1
#define TTWR_ENC_CW_BEGIN  0x2
#define TTWR_ENC_CW_NEXT   0x3
#define TTWR_ENC_CCW_BEGIN 0x4
#define TTWR_ENC_CCW_FINAL 0x5
#define TTWR_ENC_CCW_NEXT  0x6
#define TTWR_ENC_DIR_CW    0x10
#define TTWR_ENC_DIR_CCW   0x20

static const uint8_t ttwrEncTable[7][4] = {
  {TTWR_ENC_START,    TTWR_ENC_CW_BEGIN,  TTWR_ENC_CCW_BEGIN, TTWR_ENC_START},
  {TTWR_ENC_CW_NEXT,  TTWR_ENC_START,     TTWR_ENC_CW_FINAL,  TTWR_ENC_START | TTWR_ENC_DIR_CW},
  {TTWR_ENC_CW_NEXT,  TTWR_ENC_CW_BEGIN,  TTWR_ENC_START,     TTWR_ENC_START},
  {TTWR_ENC_CW_NEXT,  TTWR_ENC_CW_BEGIN,  TTWR_ENC_CW_FINAL,  TTWR_ENC_START},
  {TTWR_ENC_CCW_NEXT, TTWR_ENC_START,     TTWR_ENC_CCW_BEGIN, TTWR_ENC_START},
  {TTWR_ENC_CCW_NEXT, TTWR_ENC_CCW_FINAL, TTWR_ENC_START,     TTWR_ENC_START | TTWR_ENC_DIR_CCW},
  {TTWR_ENC_CCW_NEXT, TTWR_ENC_CCW_FINAL, TTWR_ENC_CCW_BEGIN, TTWR_ENC_START},
};

static volatile uint8_t ttwrEncState = TTWR_ENC_START;
static volatile int32_t ttwrEncCount = 0;
static portMUX_TYPE ttwrEncMux = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR ttwrEncIsr() {
  uint8_t pins = (digitalRead(TTWR_PIN_ENC_B) << 1) | digitalRead(TTWR_PIN_ENC_A);
  portENTER_CRITICAL_ISR(&ttwrEncMux);
  ttwrEncState = ttwrEncTable[ttwrEncState & 0x0f][pins];
  uint8_t dir = ttwrEncState & 0x30;
  if (dir == TTWR_ENC_DIR_CW) ttwrEncCount++;
  else if (dir == TTWR_ENC_DIR_CCW) ttwrEncCount--;
  portEXIT_CRITICAL_ISR(&ttwrEncMux);
}

// Detents turned since the last call (+ = clockwise).
static inline int ttwrEncoderTake() {
  portENTER_CRITICAL(&ttwrEncMux);
  int32_t c = ttwrEncCount;
  ttwrEncCount = 0;
  portEXIT_CRITICAL(&ttwrEncMux);
  return (int)c;
}

// ---- Buttons ----
enum TtwrButtonEvent : uint8_t { BTN_NONE = 0, BTN_OK_SHORT, BTN_OK_LONG, BTN_OK_HOLD, BTN_DOWN_SHORT, BTN_DOWN_LONG, BTN_DOWN_HOLD };

struct TtwrButton {
  explicit TtwrButton(uint8_t p) : pin(p) {}
  uint8_t pin;
  bool stable = false;        // true = pressed
  bool lastRaw = false;
  uint32_t rawChangedMs = 0;
  uint32_t pressedMs = 0;
  bool holdFired = false;
};

static TtwrButton ttwrBtnOk(TTWR_PIN_ENC_OK);
static TtwrButton ttwrBtnDown(TTWR_PIN_BTN_DOWN);
static const uint32_t TTWR_BTN_DEBOUNCE_MS = 30;
static const uint32_t TTWR_BTN_LONG_MS = 700;
static const uint32_t TTWR_BTN_HOLD_MS = 3000;   // key lock / unlock

// 0 = nothing, 1 = short press (on release), 2 = long press 0.7-3 s (on release),
// 3 = hold >= 3 s (fires while still held; the release then produces nothing)
static inline uint8_t ttwrButtonStep(TtwrButton &b, uint32_t now) {
  bool raw = digitalRead(b.pin) == LOW;
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.rawChangedMs = now;
  }
  uint8_t ev = 0;
  if (raw != b.stable && (now - b.rawChangedMs) >= TTWR_BTN_DEBOUNCE_MS) {
    b.stable = raw;
    if (raw) {
      b.pressedMs = now;
      b.holdFired = false;
    } else if (!b.holdFired) {
      ev = ((now - b.pressedMs) >= TTWR_BTN_LONG_MS) ? 2 : 1;
    }
  }
  if (b.stable && !b.holdFired && (now - b.pressedMs) >= TTWR_BTN_HOLD_MS) {
    b.holdFired = true;
    ev = 3;
  }
  return ev;
}

static inline void ttwrInputBegin() {
  pinMode(TTWR_PIN_ENC_A, INPUT_PULLUP);
  pinMode(TTWR_PIN_ENC_B, INPUT_PULLUP);
  pinMode(TTWR_PIN_ENC_OK, INPUT_PULLUP);
  pinMode(TTWR_PIN_BTN_DOWN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TTWR_PIN_ENC_A), ttwrEncIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(TTWR_PIN_ENC_B), ttwrEncIsr, CHANGE);
}

static inline TtwrButtonEvent ttwrButtonsPoll(uint32_t now) {
  uint8_t e = ttwrButtonStep(ttwrBtnOk, now);
  if (e == 1) return BTN_OK_SHORT;
  if (e == 2) return BTN_OK_LONG;
  if (e == 3) return BTN_OK_HOLD;
  e = ttwrButtonStep(ttwrBtnDown, now);
  if (e == 1) return BTN_DOWN_SHORT;
  if (e == 2) return BTN_DOWN_LONG;
  if (e == 3) return BTN_DOWN_HOLD;
  return BTN_NONE;
}

#endif  // BOARD_TTWR_REV21
