# T-TWR Rev2.1 hardware notes

Source: https://github.com/Xinyuan-LilyGO/T-TWR (README, `lib/LilyGo_TWR_Library/src/utilities.h`). Items marked **?** are unverified – check `schematic/` in the repo.

## Chips
| Item | Value |
|---|---|
| MCU | ESP32-S3R8, 16 MB flash, 8 MB OPI PSRAM, native USB-C (CDC/JTAG) |
| Radio | SA868 (NiceRF SA8x8 family, AT commands over UART), UHF or VHF variant by SKU; Rev2.1 OLED shows which |
| Display | SSD1306/SH1106 OLED on I2C. Address encodes the band: 0x3C = VHF unit, 0x3D = UHF unit |
| GPS | Quectel L76K GNSS, UART 9600, PPS wired; R34 = 0R GPS+GLONASS, NC = BeiDou+GPS; powered from PMU ALDO4 |
| Power | AXP2101 PMU (I2C 8/9, IRQ GPIO4), 18650/21700 holder; Rev2.1 **must run from battery** (SA868 fed from battery directly) |
| LEDs | addressable pixel(s) on GPIO42 (count **?**) |
| Input | PTT button, "down" button (GPIO0/BOOT), rotary encoder with OK switch, PWR/RST |
| Storage | SD card slot (SPI) |

## Pin map (utilities.h)
| Function | GPIO | Notes |
|---|---|---|
| SA868_TX_PIN / SA868_RX_PIN | 39 / 48 | UART `Serial1`, named from the ESP's viewpoint **?** |
| SA868_PTT_PIN | 41 | |
| SA868_PD_PIN | 40 | power-down/enable |
| MIC_CTRL_PIN = AUDIO_SELECT_PIN | 17 | mic/speaker audio-matrix select (same pin, two names) |
| ESP2SA868_MIC | 18 | ESP -> radio mic input (TX audio) |
| SA8682ESP_AUDIO | 1 | radio audio out -> ESP ADC (RX audio) |
| ESP_MIC_ADC (Rev2.1) | 15 | onboard mic into ESP |
| ESP32_PWM_TONE (Rev2.1) | 45 | PWM tone/audio to speaker path |
| SA868_SQL (Rev2.1) | 2 | squelch / carrier-detect input |
| SA868_RF_PIN (Rev2.0 only) | 38 | |
| BUTTON_PTT / BUTTON_DOWN | 3 / 0 | |
| ENCODER A / B / OK | 47 / 46 / 21 | |
| I2C SDA / SCL | 8 / 9 | OLED, PMU, (BME280?) |
| PMU_IRQ | 4 | |
| SPI MOSI/MISO/SCK | 11 / 13 / 12 | SD_CS 10, USER_CS 14 |
| GNSS TX / RX / PPS | 6 / 5 / 7 | `Serial2` |
| PIXELS | 42 | |

## Rev2.1 vs Rev2.0 (relevant to us)
Adds mic and speaker switching matrices, SQL on IO2, UHF/VHF indicator, radio powered from battery, PTT button moved, external mic connector removed. We target **Rev2.1 only**.

## Differences that matter to the kv4p port
- ESP32-S3 has **no DAC** and **no I2S built-in ADC/DAC mode** (the classic-ESP32 WROOM used by kv4p relies on both). RX = ADC1 on GPIO1 (continuous/DMA ADC driver or timer-paced oneshot); TX = PWM/PDM on GPIO18 (LEDC at >=250 kHz or I2S PDM TX) through whatever RC filter the board has **?**.
- No Bluetooth Classic on S3 (kv4p's SPP path is unavailable; BLE KISS is fine).
- arduino-esp32 / platform versions differ (kv4p pins ESP32 core 2.0.17 / platform espressif32 6.10.0, which does support S3).

## Schematic findings (T-TWR-Plus_Rev2.1.pdf, sheet 3 "RADIO")
- **MIC_CH_SEL (GPIO17)** drives two RS2257 analog switches. LOW (default) = onboard mic -> radio. HIGH = ESP32 audio (GPIO18) -> radio mic, and onboard mic -> ESP ADC (GPIO15). **For kv4p, GPIO17 must be HIGH** (done in `ttwrBoardInit()`). Onboard mic is powered by PMU BLDO1.
- **TX audio path:** GPIO18 `ESP2MIC` -> 1.5 kΩ + 10 nF low-pass (fc ~10.6 kHz) -> 1 µF AC coupling -> switch -> SA868 MIC_IN. A PWM/PDM carrier well above 20 kHz (ideally >=250 kHz) is filtered adequately; the filter is a single pole so ultrasonic carrier leakage is attenuated only ~-28 dB at 250 kHz – keep amplitude conservative and check deviation.
- **RX audio path:** SA868 AF_OUT -> `AUDIO2ESP` -> GPIO1 (ADC1_CH0). There is an **"ADC offset circuit"** (AC coupling 100 nF into a 10k/10k divider from the ext rail with 1N4148 clamp diodes), so the DC bias is provided in hardware. The classic-ESP32 DAC-based bias injection (`injectADCBias`) is **not needed**; just run the ADC at suitable attenuation (clamped swing is about 0..~1.3 V, so 11/12 dB attenuation or lower may be best – measure).
- **SA868 pins:** AudioON/MUTE, PTT, PD, H/L (**R6 NC: not connected**, so no hardware power-select; use the power field of `AT+DMOSETGROUP`: 0 = high, 1 = low), SQL out (via 330 Ω to GPIO2, LOW on receive).
- **Speaker amp:** LM4871 fed from radio AF out; PMU ALDO3 "AudioSwitchEn" = 0 -> amp controlled by radio, 1 -> controlled by ESP (GPIO45 PWM). Keep 0 for kv4p so the radio's speaker audio works as on a normal HT.
- **Radio downloader switch:** PMU DLDO1 connects ESP to the SA868 flash port (OpenRTX use). Keep disabled.
- **PMU rails (Rev2.1):** DC1 ESP+OLED+pixel, ALDO2 SD, ALDO3 amp switch, ALDO4 GPS, BLDO1 mic, DLDO1 downloader.
- UHF/VHF: also readable from OLED address strap (see above).

## Still unverified
Whether SA868 AT dialect needs changes vs DRA818 library (power field, volume range), actual ADC swing/noise, PWM-TX deviation; first power-on checks on hardware.
