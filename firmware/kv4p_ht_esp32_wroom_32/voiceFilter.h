// TX voice band-limit for host-driven audio: a 6th-order Butterworth low-pass on the decoded 16 kHz PCM, ahead of the
// upsampler. The SA868's own filters do not act on the external audio input, and the phone's microphone audio carries a lot of
// energy above the voice band, which the standalone microphone path (the module's own input) never has.
// Console `txlpf <Hz>`: 0 = off (default), otherwise the cutoff in Hz.
#pragma once
#include <Arduino.h>
#include <math.h>

class TxVoiceFilter : public Print {
public:
  TxVoiceFilter(Print &target, float fs) : target(target), fs(fs) {}
  size_t write(uint8_t v) override { return write(&v, 1); }
  size_t write(const uint8_t *data, size_t len) override {
    if (!enabled || len < 2 || (len & 1) != 0) return target.write(data, len);
    int16_t tmp[128];
    const int16_t *in = reinterpret_cast<const int16_t *>(data);
    size_t n = len / 2, done = 0;
    while (n > 0) {
      size_t c = n > 128 ? 128 : n;
      for (size_t i = 0; i < c; i++) {
        float y = (float)in[i];
        for (int k = 0; k < 3; k++) y = run(s[k], y);
        tmp[i] = y > 32767.0f ? 32767 : y < -32768.0f ? -32768 : (int16_t)lrintf(y);
      }
      done += target.write(reinterpret_cast<const uint8_t *>(tmp), c * 2);
      in += c; n -= c;
    }
    return done;
  }
  void set(float hz) {
    enabled = false;
    if (hz >= 500.0f && hz < fs / 2.0f - 200.0f) {
      static const float q[3] = {0.5176f, 0.7071f, 1.9319f};
      for (int k = 0; k < 3; k++) design(s[k], hz, q[k]);
      enabled = true;
    }
    cutoff = enabled ? hz : 0.0f;
  }
  float cutoffHz() const { return cutoff; }
private:
  struct Bi { float b0, b1, b2, a1, a2, z1, z2; };
  void design(Bi &b, float fc, float q) {
    float w = 2.0f * (float)M_PI * fc / fs, cw = cosf(w), alpha = sinf(w) / (2.0f * q), a0 = 1.0f + alpha;
    b.b0 = (1 - cw) / 2 / a0; b.b1 = (1 - cw) / a0; b.b2 = (1 - cw) / 2 / a0;
    b.a1 = -2.0f * cw / a0; b.a2 = (1.0f - alpha) / a0; b.z1 = b.z2 = 0;
  }
  static float run(Bi &b, float x) {
    float y = b.b0 * x + b.z1;
    b.z1 = b.b1 * x - b.a1 * y + b.z2;
    b.z2 = b.b2 * x - b.a2 * y;
    return y;
  }
  Print &target;
  float fs;
  Bi s[3] = {};
  volatile bool enabled = false;
  float cutoff = 0.0f;
};

// TX voice high-pass, placed AHEAD of the compressor (voiceComp.h): a 4th-order Butterworth high-pass on the decoded 16 kHz PCM.
// Voice below about 250 Hz and engine/propeller rumble carry a large share of the deviation (the module's own filters do not act on
// the external audio input), and a compressor behind no high-pass lifts that rumble in the pauses and lets it steer the gain.
// Console `txhpf <Hz>`: 0 = off, otherwise the -3 dB cutoff (60..1000 Hz).
class TxVoiceHighPass : public Print {
public:
  TxVoiceHighPass(Print &target, float fs) : target(target), fs(fs) {}
  size_t write(uint8_t v) override { return write(&v, 1); }
  size_t write(const uint8_t *data, size_t len) override {
    if (!enabled || len < 2 || (len & 1) != 0) return target.write(data, len);
    int16_t tmp[128];
    const int16_t *in = reinterpret_cast<const int16_t *>(data);
    size_t n = len / 2, done = 0;
    while (n > 0) {
      size_t c = n > 128 ? 128 : n;
      for (size_t i = 0; i < c; i++) {
        float y = (float)in[i];
        for (int k = 0; k < 2; k++) y = run(s[k], y);
        tmp[i] = y > 32767.0f ? 32767 : y < -32768.0f ? -32768 : (int16_t)lrintf(y);
      }
      done += target.write(reinterpret_cast<const uint8_t *>(tmp), c * 2);
      in += c; n -= c;
    }
    return done;
  }
  void set(float hz) {
    enabled = false;
    if (hz >= 60.0f && hz <= 1000.0f) {
      static const float q[2] = {0.5412f, 1.3066f};   // 4th-order Butterworth
      for (int k = 0; k < 2; k++) design(s[k], hz, q[k]);
      enabled = true;
    }
    cutoff = enabled ? hz : 0.0f;
  }
  void resetState() { for (int k = 0; k < 2; k++) s[k].z1 = s[k].z2 = 0.0f; }
  float cutoffHz() const { return cutoff; }
private:
  struct Bi { float b0, b1, b2, a1, a2, z1, z2; };
  void design(Bi &b, float fc, float q) {
    float w = 2.0f * (float)M_PI * fc / fs, cw = cosf(w), alpha = sinf(w) / (2.0f * q), a0 = 1.0f + alpha;
    b.b0 = (1 + cw) / 2 / a0; b.b1 = -(1 + cw) / a0; b.b2 = (1 + cw) / 2 / a0;
    b.a1 = -2.0f * cw / a0; b.a2 = (1.0f - alpha) / a0; b.z1 = b.z2 = 0;
  }
  static float run(Bi &b, float x) {
    float y = b.b0 * x + b.z1;
    b.z1 = b.b1 * x - b.a1 * y + b.z2;
    b.z2 = b.b2 * x - b.a2 * y;
    return y;
  }
  Print &target;
  float fs;
  Bi s[2] = {};
  volatile bool enabled = false;
  float cutoff = 0.0f;
};
