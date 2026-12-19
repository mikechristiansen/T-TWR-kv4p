/*
KV4P-HT (see http://kv4p.com)
Copyright (C) 2026 Vance Vagell

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/
#pragma once

#include <Arduino.h>
#include <AudioTools.h>
#include <AudioTools/AudioCodecs/CodecADPCM.h>
#ifdef BOARD_TTWR_REV21
#include "audioHalS3.h"
#else
#include <driver/dac.h>
#endif
#include <esp_task_wdt.h>
#include <AfskDemodulator.h>
#include <FreeDv2400b.h>
#include <math.h>
#include "globals.h"
#include "protocol.h"
#include "debug.h"
#include "i2sGuard.h"
#include "dsp/audioResampler.h"
#include "dsp/softSquelchEffect.h"
#include "freeDvSquelch.h"

class SerialOutput : public AudioOutput {
public:
  size_t write(const uint8_t *data, size_t len) override {
    if (len > 0) {
      if (len > PROTO_MTU) {
        len = PROTO_MTU;
      }
      if (mode == MODE_RX) {
        sendAudio((uint8_t*)data, len);
      }
      return len;
    }
    return len;
  } 
};

#define DECAY_TIME 0.25  // seconds

class DCOffsetRemover : public AudioEffect {
public:
  DCOffsetRemover(float decay_time = 0.25f, float sample_rate = AUDIO_SAMPLE_RATE): prev_y(0.0f) {
    alpha = 1.0f - expf(-1.0f / (sample_rate * (decay_time / logf(2.0f))));
  }
  DCOffsetRemover(const DCOffsetRemover &) = default;
  effect_t process(effect_t input) {
    return active() ? remove_dc(input) : input;
  }
  DCOffsetRemover *clone() override {
    return new DCOffsetRemover(*this);
  }
private:
  float prev_y;
  float alpha;
  int16_t remove_dc(int16_t x) {
    prev_y = alpha * x + (1.0f - alpha) * prev_y;
    return x - (int16_t)prev_y;
  }
};

static void onAfskPacketDecoded(const uint8_t *frame, size_t len) {
  if (frame && len > 0) {
    pulseAprsRxLED();
    sendAx25Packet(frame, len);
  }
}

AfskDemodulator afskDemod(AUDIO_SAMPLE_RATE, 2, onAfskPacketDecoded);

FreeDvSquelch freeDvSquelch;
uint32_t lastFreeDvFrameAtMs = 0;

static void onFreeDvFrameDecoded(const uint8_t *frame, size_t len,
                                 const FreeDv2400bDecodeResult &result) {
  lastFreeDvFrameAtMs = millis();
  const bool accepted = freeDvSquelch.accept(result);
  const bool nextSquelched = !freeDvSquelch.open();
  if (freeDv2400bEnabled() && nextSquelched != squelched) {
    squelched = nextSquelched;
    markDeviceStateDirty();
  }
  if (frame && len == freedv2400b::PAYLOAD_BYTES && accepted) {
    sendDigitalFrame(frame, len);
  }
}

void freeDvSquelchLoop() {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastFreeDvFrameAtMs) <
      FreeDvSquelch::NO_FRAME_TIMEOUT_MS) return;

  if (freeDv2400bEnabled() && freeDvSquelch.level() != 0 &&
      freeDvSquelch.open()) {
    freeDvSquelch.reset();
    if (!squelched) {
      squelched = true;
      markDeviceStateDirty();
    }
  }
}

FreeDv2400bDemodulator freeDvRx(onFreeDvFrameDecoded);

class FreeDvTapEffect : public AudioEffect {
public:
  FreeDvTapEffect *clone() override { return new FreeDvTapEffect(*this); }
  effect_t process(effect_t input) {
    if (active()) {
      samples[sampleCount++] = (int16_t)input;
      if (sampleCount == BUFFER_SAMPLES) {
        freeDvRx.processSamples(samples, sampleCount);
        if (freeDv2400bEnabled() && freeDvRx.hasDecodeResult()) {
          latestRssi = FreeDvSquelch::snrToRssi(
              freeDvRx.discriminatorSnrDbNow());
        }
        sampleCount = 0;
      }
    }
    return input;
  }
  void flush() {
    sampleCount = 0;
    freeDvRx.reset();
    freeDvSquelch.reset();
    if (freeDv2400bEnabled()) squelched = !freeDvSquelch.open();
    lastFreeDvFrameAtMs = millis();
  }
private:
  static const size_t BUFFER_SAMPLES = 256;
  int16_t samples[BUFFER_SAMPLES];
  size_t sampleCount = 0;
};

class AfskTapEffect : public AudioEffect {
public:
  AfskTapEffect *clone() override {
    return new AfskTapEffect(*this);
  }

  effect_t process(effect_t input) {
    if (active()) {
      samples[sampleCount++] = (int16_t)input;
      if (sampleCount >= AFSK_TAP_BUFFER_SAMPLES) {
        afskDemod.processSamples(samples, sampleCount);
        sampleCount = 0;
      }
    }
    return input;
  }

  void flush() {
    if (sampleCount > 0) {
      afskDemod.processSamples(samples, sampleCount);
      sampleCount = 0;
    }
    afskDemod.flush();
  }

private:
  static const size_t AFSK_TAP_BUFFER_SAMPLES = 256;
  int16_t samples[AFSK_TAP_BUFFER_SAMPLES];
  size_t sampleCount = 0;
};

bool rxStreamConfigured = false;
#ifdef BOARD_TTWR_REV21
S3AdcStream in;  // ADC digital controller; see audioHalS3.h
#else
AnalogAudioStream in;
#endif
AudioInfo rxInfo(AUDIO_SAMPLE_RATE, 1, 16);
// The ESP32 ADC/I2S clock was measured about 400 samples/s slow. Request the
// nominal 48 kHz rate plus that correction so the captured stream is near
// 48 kHz in real time; the DSP and wire formats remain 48 kHz.
#ifdef BOARD_TTWR_REV21
static const uint32_t RX_ADC_SAMPLE_RATE_CORRECTION = 0;  // S3 ADC clock: measure on hardware, then tune
#else
static const uint32_t RX_ADC_SAMPLE_RATE_CORRECTION = 400;
#endif
static const uint32_t RX_ADC_SAMPLE_RATE =
    AUDIO_SAMPLE_RATE + RX_ADC_SAMPLE_RATE_CORRECTION;
AudioInfo rxAudioInfo(AUDIO_WIRE_SAMPLE_RATE, 1, 16);
SerialOutput rxAudioOutput;
ADPCMEncoder rxAdpcmEncoder(AV_CODEC_ID_ADPCM_IMA_WAV, AUDIO_FRAME_BYTES);
EncodedAudioStream rxOut(&rxAudioOutput, &rxAdpcmEncoder);
AudioDownsampleConverter rxDownsample;
AudioEffectStream effects(in);  
ConverterStream<int16_t> rxDownsampledEffects(effects, rxDownsample);
StreamCopy rxCopier(rxOut, rxDownsampledEffects, AUDIO_FRAME_SAMPLES_48K * sizeof(int16_t));
Boost mute(0.0);
Boost gain(16.0);
class OutMeterEffect : public AudioEffect {   // bring-up: level of what is handed to the encoder
 public:
  effect_t process(effect_t in) override {
    float x = (float)in / 32768.0f;
    meanSq += 0.0001f * (x * x - meanSq);
    int a = in < 0 ? -(int)in : (int)in;
    if (a > peakAbs) peakAbs = a;
    if (a >= 32760) clips++;
    return in;
  }
  OutMeterEffect* clone() override { return new OutMeterEffect(*this); }
  float rms() const { return sqrtf(meanSq > 0 ? meanSq : 0); }
  int takePeak() { int p = peakAbs; peakAbs = 0; return p; }
  uint32_t clipCount() const { return clips; }
 private:
  volatile float meanSq = 0; volatile int peakAbs = 0; volatile uint32_t clips = 0;
};
OutMeterEffect outMeter;
Boost postGain(1.0);   // after the squelch/mute: raises voice without changing what the squelch sees
DCOffsetRemover dcOffsetRemover(DECAY_TIME, AUDIO_SAMPLE_RATE);
AfskTapEffect afskTapEffect;
FreeDvTapEffect freeDvTapEffect;
SoftSquelchEffect softSquelchEffect(AUDIO_SAMPLE_RATE, ZCR_DECAY_TIME, SQ_CLOSE_DELAY);

#ifdef BOARD_TTWR_REV21
// Bias comes from the board's offset circuit; attenuation is set in begin().
inline void injectADCBias() {}
inline void setUpADCAttenuator() {}
#else
inline void injectADCBias() {
  dac_output_enable(DAC_CHANNEL_2);  // GPIO26 (DAC1)
  dac_output_voltage(DAC_CHANNEL_2, (255.0 / 3.3) * hw.adcBias);
} 

inline void setUpADCAttenuator() {
  adc1_config_channel_atten(I2S_ADC_CHANNEL, hw.adcAttenuation);
}
#endif

static uint32_t rxStartFailures = 0;
static uint32_t rxStartEpisodeFailures = 0;
static uint32_t rxStartFailedAtMs = 0;
static constexpr uint32_t RX_START_RETRY_MS = 500;

void initI2SRx() {
  if (rxStreamConfigured) {
    return;
  }
  injectADCBias();
  setUpADCAttenuator();
  //AudioToolsLogger.begin(debugPrinter, AudioToolsLogLevel::Debug);
#ifdef BOARD_TTWR_REV21
  S3AdcStream::Config config;
  config.pin = hw.pins.pinAudioIn;
  config.attenuation = hw.adcAttenuation;
  config.sampleRate = RX_ADC_SAMPLE_RATE;
#define RX_DRIVER_INSTALLED() true  // no I2S port involved on the S3
#else
  auto config = in.defaultConfig(RX_MODE);
  config.copyFrom(rxInfo);
  config.is_auto_center_read = false; // We use dcOffsetRemover instead
  config.use_apll = true;
  config.auto_clear = false;
  config.adc_pin = hw.pins.pinAudioIn;
  config.sample_rate = RX_ADC_SAMPLE_RATE;
#define RX_DRIVER_INSTALLED() i2sGuardInstalled(I2S_NUM_0)
#endif
#ifdef KV4P_TEST_STARVE_I2S_RX
  // Bench-only fault injection: the first RX start after each transmission
  // (every even call; the boot one is spared, since Bluetooth is starting
  // then) finds the DMA heap held in 1 KB pieces.
  static uint32_t rxStarveCalls = 0;
  static void *rxStarveHog[96];
  size_t rxStarveHeld = 0;
  if (++rxStarveCalls % 2 == 0) {
    while (rxStarveHeld < 96 && heap_caps_get_largest_free_block(MALLOC_CAP_DMA) >= 1024) {
      rxStarveHog[rxStarveHeld] = heap_caps_malloc(1024, MALLOC_CAP_DMA);
      if (rxStarveHog[rxStarveHeld] == nullptr) break;
      ++rxStarveHeld;
    }
  }
  bool rxInstalled = in.begin(config) && RX_DRIVER_INSTALLED();
  for (size_t i = 0; i < rxStarveHeld; ++i) heap_caps_free(rxStarveHog[i]);
  if (!rxInstalled) {
#else
  if (!in.begin(config) || !RX_DRIVER_INSTALLED()) {
#endif
    // No DMA heap for the RX ring either. rxAudioLoop() tries again; until
    // then nothing is read from the missing driver (i2sGuard.h).
    in.end();
    ++rxStartFailures;
    // Once per episode, and every 20th attempt while it lasts.
    if (rxStartEpisodeFailures++ % 20 == 0) {
      debug_log_printf(COMMAND_DEBUG_WARN,
                       "RX audio start failed: I2S driver install failed, attempt %lu; dma_free=%lu dma_largest=%lu failures=%lu",
                       (unsigned long)rxStartEpisodeFailures, (unsigned long)heap_caps_get_free_size(MALLOC_CAP_DMA),
                       (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_DMA), (unsigned long)rxStartFailures);
    }
    rxStartFailedAtMs = millis();
    return;
  }
  if (rxStartEpisodeFailures != 0) {
    debug_log_printf(COMMAND_DEBUG_INFO, "RX audio started after %lu failed attempts", (unsigned long)rxStartEpisodeFailures);
    rxStartEpisodeFailures = 0;
  }
  // effects
  effects.clear();
  afskTapEffect.setActive(true);
  effects.addEffect(dcOffsetRemover);
  effects.addEffect(gain);
  effects.addEffect(afskTapEffect);
  freeDvTapEffect.setActive(true);
  effects.addEffect(freeDvTapEffect);
  effects.addEffect(softSquelchEffect);
  effects.addEffect(mute);
  effects.addEffect(postGain);
  effects.addEffect(outMeter);
  effects.begin(rxInfo);
  // open output
  rxDownsample.begin();
  rxOut.begin(rxAudioInfo);
  rxCopier.setMinCopySize(sizeof(int16_t));
  rxCopier.setCheckAvailable(false);
  rxStreamConfigured = true;
}

void endI2SRx() {
  if (rxStreamConfigured) {
    afskTapEffect.flush();
    freeDvTapEffect.flush();
    rxOut.end();
    effects.end();
    in.end();
  }
  rxStreamConfigured = false;
}
  
void rxAudioLoop() {
  softSquelchEffect.setHardwareSquelched(digitalRead(hw.pins.pinSq) == HIGH);
  if ((mode == MODE_RX || mode == MODE_STOPPED) && !rxStreamConfigured) {
    if ((uint32_t)(millis() - rxStartFailedAtMs) >= RX_START_RETRY_MS) {
      initI2SRx();
    }
    esp_task_wdt_reset();
    return;
  }
  if (mode == MODE_RX || mode == MODE_STOPPED) {
    mute.setActive(squelched);
    rxCopier.copy();
    esp_task_wdt_reset();
  }
}
