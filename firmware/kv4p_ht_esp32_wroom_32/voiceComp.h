// TX voice compressor + look-ahead limiter for host-driven audio (16 kHz mono PCM, after the ADPCM decode).
// The SA868 limits and runs an ALC on its external audio input: at full drive it hard-limits speech (adding intermodulation
// above 3.4 kHz) and at low drive the quiet syllables sink into the module's idle noise. This stage keeps the level the module
// sees steady and just under its limit: a slow AGC lifts quiet speech (boost capped, gated so noise is not pumped up), then a
// 1.5 ms look-ahead peak limiter holds every peak at the ceiling.
// Below the gate level the gain falls instead of rising (a 2:1 downward expander), so the phone's background noise between
// words is not lifted: the boost never exceeds maxBoost and drops away as the input gets quieter.
// Console `txcomp <ceiling> [rmsRatio] [maxBoost]`: ceiling = peak limit as a fraction of full scale (0 = off; the module
// starts limiting near 0.02); rmsRatio = AGC target rms as a fraction of the ceiling (default 0.28); maxBoost = largest
// linear gain the AGC may apply (default 3, about +9.5 dB).
#pragma once
#include <Arduino.h>
#include <math.h>

class TxVoiceComp : public Print {
public:
  TxVoiceComp(Print &target, float fs) : target(target), fs(fs) {
    aAgcAtk = 1.0f - expf(-1.0f / (0.010f * fs));
    aAgcRel = 1.0f - expf(-1.0f / (0.300f * fs));
    aRms = 1.0f - expf(-1.0f / (0.060f * fs));
    aLimAtk = 1.0f - expf(-1.0f / (0.0003f * fs));
    aLimRel = 1.0f - expf(-1.0f / (0.050f * fs));
  }
  size_t write(uint8_t v) override { return write(&v, 1); }
  size_t write(const uint8_t *data, size_t len) override {
    if (!enabled || len < 2 || (len & 1) != 0) return target.write(data, len);
    int16_t tmp[128];
    const int16_t *in = reinterpret_cast<const int16_t *>(data);
    size_t n = len / 2, done = 0;
    while (n > 0) {
      size_t c = n > 128 ? 128 : n;
      for (size_t i = 0; i < c; i++) tmp[i] = step((float)in[i]);
      done += target.write(reinterpret_cast<const uint8_t *>(tmp), c * 2);
      in += c; n -= c;
    }
    return done;
  }
  void set(float ceilFrac, float rmsRatio, float maxBoost = 0.0f) {
    enabled = false;
    if (ceilFrac >= 0.002f && ceilFrac <= 0.9f) {
      ceil = ceilFrac * 32767.0f;
      target_rms = ceil * (rmsRatio >= 0.05f && rmsRatio <= 0.7f ? rmsRatio : 0.28f);
      gate = target_rms / (maxBoost >= 1.0f && maxBoost <= 30.0f ? maxBoost : 3.0f);   // full boost reached at this input level
      rmsEnv = gate; g = 1.0f; lim = 1.0f; idx = 0; minG = maxG = 1.0f;
      for (int i = 0; i < LA; i++) dl[i] = 0, ab[i] = 0;
      enabled = true;
    }
    frac = enabled ? ceilFrac : 0.0f;
    ratio = enabled ? target_rms / ceil : 0.0f;
  }
  void resetState() {   // fresh AGC/limiter state, e.g. at the start of a repeatable test transmission
    if (!enabled) return;
    rmsEnv = gate; g = 1.0f; lim = 1.0f; idx = 0; minG = maxG = 1.0f;
    for (int i = 0; i < LA; i++) dl[i] = 0, ab[i] = 0;
  }
  float ceilingFrac() const { return frac; }
  float rmsRatioNow() const { return ratio; }
  float gainDb() const { return 20.0f * log10f(g * lim + 1e-9f); }
  float minGainDb() const { return 20.0f * log10f(minG + 1e-9f); }
  float maxGainDb() const { return 20.0f * log10f(maxG + 1e-9f); }
  void resetStats() { minG = maxG = g * lim; }
private:
  static constexpr int LA = 24;   // 1.5 ms look-ahead at 16 kHz
  int16_t step(float x) {
    rmsEnv += aRms * (fabsf(x) * 1.2f - rmsEnv);          // mean-abs scaled to approximate rms
    float gt = rmsEnv >= gate ? target_rms / rmsEnv : (target_rms / gate) * (rmsEnv / gate);   // expander below the gate
    if (gt < 0.05f) gt = 0.05f;
    g += (gt - g) * (gt < g ? aAgcAtk : aAgcRel);
    // look-ahead: delay the audio by LA samples; the peak over the delay window sets the limiter gain
    float out = dl[idx];
    dl[idx] = x; ab[idx] = fabsf(x);
    idx = (idx + 1) % LA;
    float peak = 0;
    for (int i = 0; i < LA; i++) if (ab[i] > peak) peak = ab[i];
    float need = peak * g > ceil ? ceil / (peak * g) : 1.0f;
    lim += (need - lim) * (need < lim ? aLimAtk : aLimRel);
    if (need < lim) lim = need;
    float tot = g * lim;
    if (tot < minG) minG = tot;
    if (tot > maxG) maxG = tot;
    float y = out * tot;
    if (y > ceil) y = ceil;
    if (y < -ceil) y = -ceil;
    return (int16_t)lrintf(y);
  }
  Print &target;
  float fs;
  float aAgcAtk, aAgcRel, aRms, aLimAtk, aLimRel;
  float ceil = 655.0f, target_rms = 180.0f, gate = 15.0f, rmsEnv = 15.0f, g = 1.0f, lim = 1.0f, minG = 1.0f, maxG = 1.0f;
  float frac = 0, ratio = 0;
  float dl[LA] = {}, ab[LA] = {};
  int idx = 0;
  volatile bool enabled = false;
};
