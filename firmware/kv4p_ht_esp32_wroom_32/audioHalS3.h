/*
Audio HAL for the ESP32-S3 (T-TWR Rev2.1).

The classic-ESP32 firmware reads the radio's audio with the I2S built-in ADC
mode and biases it with a DAC channel. The S3 has neither, so RX audio is read
through the ADC digital controller (DMA, IDF 4.4 adc_digi_* API) instead:

  - one channel, ADC1 CH0 (GPIO1), 12-bit samples at AUDIO_SAMPLE_RATE;
  - samples are returned as raw 0..4095 values in int16_t, exactly like the
    classic AnalogAudioStream did, so the existing DC remover, gain (x16) and
    DSP chain behave the same;
  - the DC bias comes from the board's "ADC offset circuit", not a DAC.

TX audio is unchanged: txAudio.h already drives I2S in PDM mode, which the S3
supports (see KV4P_S3 notes there).
*/
#pragma once
#ifdef BOARD_TTWR_REV21

#include <Arduino.h>
#include <AudioTools.h>
#include <driver/adc.h>
#include <esp_heap_caps.h>

class S3AdcStream : public AudioStream {
public:
  struct Config {
    uint8_t pin = 1;                  // GPIO1 = ADC1_CH0 on the T-TWR
    adc_atten_t attenuation = ADC_ATTEN_DB_12;
    uint32_t sampleRate = AUDIO_SAMPLE_RATE;
    uint32_t ringBytes = 8192;        // 2048 samples (~42 ms at 48 kHz)
    uint32_t bytesPerInterrupt = 512; // 128 samples (~2.7 ms)
  };

  // Returns false (with nothing left running) if the driver could not start.
  bool begin(const Config &cfg) {
    if (running) return true;
#ifdef TTWR_TEST_NO_ADC
    return false;   // bring-up bisect: leave the ADC peripheral alone
#endif
    savedCfg = cfg;
    int channel = gpioToAdc1Channel(cfg.pin);
    if (channel < 0) return false;
    adc_digi_init_config_t init = {};
    init.max_store_buf_size = cfg.ringBytes;
    init.conv_num_each_intr = cfg.bytesPerInterrupt;
    init.adc1_chan_mask = BIT(channel);
    init.adc2_chan_mask = 0;
    if (adc_digi_initialize(&init) != ESP_OK) return false;

    pattern.atten = cfg.attenuation;
    pattern.channel = channel;
    pattern.unit = 0;  // ADC1
    pattern.bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
    adc_digi_configuration_t dig = {};
    dig.conv_limit_en = false;
    dig.conv_limit_num = 250;
    dig.pattern_num = 1;
    dig.adc_pattern = &pattern;
    dig.sample_freq_hz = cfg.sampleRate;
    dig.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    dig.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
    if (adc_digi_controller_configure(&dig) != ESP_OK || adc_digi_start() != ESP_OK) {
      adc_digi_deinitialize();
      return false;
    }
    running = true;
    return true;
  }

  void end() {
    if (!running) return;
    adc_digi_stop();
    adc_digi_deinitialize();
    running = false;
  }

  bool isRunning() const { return running; }

  // Always claims a full buffer, like the classic AnalogAudioStream; readBytes
  // blocks briefly for data.
  int available() override { return running ? DEFAULT_BUFFER_SIZE : 0; }

  // Fills `data` with int16_t samples (raw 12-bit ADC values). Returns the
  // number of bytes produced, which may be short on timeout.
  size_t readBytes(uint8_t *data, size_t len) override {
    if (!running) return 0;
    int16_t *out = reinterpret_cast<int16_t *>(data);
    size_t wantSamples = len / sizeof(int16_t);
    size_t got = 0;
    while (got < wantSamples) {
      size_t chunk = wantSamples - got;
      if (chunk > READ_CHUNK_SAMPLES) chunk = READ_CHUNK_SAMPLES;
      uint32_t bytes = 0;
      esp_err_t r = adc_digi_read_bytes(raw, chunk * sizeof(adc_digi_output_data_t), &bytes, READ_TIMEOUT_MS);
      if (r == ESP_ERR_INVALID_STATE) {
        // The ring overflowed (nobody read it, e.g. during setup). IDF 4.4 reports this on every
        // later read until the driver is restarted, so a plain retry spins forever and trips
        // the watchdog: restart the driver, drop what we have, and return what we got.
        overruns++;
        end();
        begin(savedCfg);
        break;
      }
      if (r != ESP_OK && r != ESP_ERR_TIMEOUT) break;
      const adc_digi_output_data_t *p = reinterpret_cast<const adc_digi_output_data_t *>(raw);
      size_t n = bytes / sizeof(adc_digi_output_data_t);
      for (size_t i = 0; i < n; i++) {
        out[got++] = (int16_t)p[i].type2.data;
      }
      if (r == ESP_ERR_TIMEOUT && n == 0) break;
    }
    return got * sizeof(int16_t);
  }

  Config savedCfg;
  uint32_t overrunCount() const { return overruns; }

private:
  static constexpr size_t READ_CHUNK_SAMPLES = 256;
  static constexpr uint32_t READ_TIMEOUT_MS = 20;
  adc_digi_pattern_config_t pattern = {};
  uint8_t raw[READ_CHUNK_SAMPLES * sizeof(adc_digi_output_data_t)];
  bool running = false;
  uint32_t overruns = 0;

  // ESP32-S3: GPIO1..10 are ADC1 channels 0..9.
  static int gpioToAdc1Channel(uint8_t pin) { return (pin >= 1 && pin <= 10) ? pin - 1 : -1; }
};

#endif  // BOARD_TTWR_REV21
