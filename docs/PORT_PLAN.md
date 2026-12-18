# Port plan: kv4p-ht firmware -> T-TWR Rev2.1

## Baseline understanding
Upstream `VanceVagell/kv4p-ht`, `microcontroller-src/kv4p_ht_esp32_wroom_32/` (FW_VER 18 at time of reading):
- KISS framing over USB serial 115200 (also BT SPP + BLE KISS GATT). Vendor frame `C0 06 "KV4P" 01 <cmd> ... C0`.
- Desired-state / device-state snapshots, window-based flow control, HELLO with features + frequency range.
- Live audio = 4-bit ADPCM 16 kHz; FreeDV 2400B (Codec2 1300) and AFSK/AX.25 APRS done on the ESP.
- SA818/DRA818 on Serial2 9600 baud, PTT low = TX, PD high = on, HL pin for power, RSSI via `RSSI?`.
- Hardware abstraction already exists: `board.h` reads pins from NVS namespace `hwconfig` (PIN_RF_RXD/TXD, PIN_AUDIO_OUT/IN, PIN_PTT, PIN_PD, PIN_SQ, PIN_PIXELS, PIN_LED, PIN_HL, ADC_ATTEN, ADC_BIAS, RF_MODULE_TYPE). This is the natural seam for a new board.

## PgPilot firmware = branches of simeneide/kv4p-ht (verified by cloning)
simeneide is the PgPilot dev. The fork's `main` is just an old upstream snapshot (57 commits behind VanceVagell main, 0 ahead). The PgPilot firmware lives on branches (cloned to `reference/kv4p-ht-simeneide`, upstream in `reference/kv4p-ht`):
- `pgpilot/ble-robust` – FW "18 pgpilot": host TX-audio jitter buffer (`txJitterBuffer.h`, HELLO feature bit 7), block-wise ADPCM playout paced from real DAC samples, credit returned on receipt, 300 ms hold before first TX audio, BLE notification flush on reconnect, core-dump/brownout breadcrumbs (`resetDiagnostics.h`), `txKeyPolicy.h`, tools `kv4p_log.py`, `set_app_version.py`.
- `pgpilot/reset-diagnostics` – FW 19: adds SA818 silent-radio/POWERON handling, "never key a missing or mistuned SA818", lost-byte recovery.
- `pgpilot/i2s-tx-guard` – **newest superset (FW 19 pgpilot)**: also never keys on a failed TX I2S install (smaller DMA ring), key-retry gating, radio identity on every transport (`test_radio_identity`). **Primary port base.**
- Others: `bench/9deac3ff-no-rf` (no-RF bench build), `dimitry1`, `dkaukov-patch-1`, `patch-1`, `feature/vance-bug-295`.
Size: ~5.8k lines of firmware headers. Upstream has since moved on (FW 18 release, voice emphasis, etc.), so we need a rebase decision: branch off i2s-tx-guard, or merge up/main into it first (Phase 0b).

**Key porting consequence:** the audio path is built on classic-ESP32-only features: I2S built-in ADC on GPIO34 (ADC1_CH6) for RX, I2S built-in DAC on GPIO25 for TX (PgPilot's jitter buffer paces playout from DAC DMA sample counts), and the second DAC channel (GPIO26) to inject ADC bias voltage. The ESP32-S3 has none of these, so rxAudio.h and txAudio.h need an audio HAL (RX source, TX sink with a "samples consumed" counter, bias handling). The PgPilot TX pacing logic should survive if the HAL exposes the same consumed-sample counter.

## Phases
**0. Baseline** – (done) kv4p upstream and the simeneide fork are cloned in `reference/`; still to clone: T-TWR. Check which firmware the current PgPilot Android app expects (HELLO version/feature bits). Build and flash the T-TWR `Factory` example to confirm the board, battery and SA868 variant (UHF vs VHF). Read `schematic/` to fill the **?** items in HARDWARE.md (audio filter network, codec, PMU, OLED IC). Diff fork vs upstream for real.

**1. Board bring-up (no radio audio)** – new PlatformIO env (ESP32-S3, 16MB, OPI PSRAM, USB CDC on boot). Bring up PMU (XPowersLib: battery voltage/%, charge state), OLED, encoder, buttons, pixel LED, GPS on Serial2. Small `board_ttwr.h` with pins from HARDWARE.md.

**2. Radio control** – SA868 on Serial1 (39/48), PD/PTT/SQL pins, reuse kv4p's DRA818 lib usage (`handshake`, `group`, `volume`, `filters`). Verify AT dialect on this module (SA868 vs SA818 differences, RSSI query). Set `RF_MODULE_TYPE` from the SKU (or detect via handshake/frequency range). Squelch from GPIO2 (hardware carrier detect) instead of/alongside soft squelch.

**3. Audio path (the hard part)** – replace the ESP32-classic specifics:
- RX: ADC1 GPIO1 @ 16 kHz via `adc_continuous` (ESP-IDF driver under Arduino) or timer-driven oneshot as fallback; keep kv4p's filter/ADPCM chain unchanged; tune ADC attenuation and bias.
- TX: replace DAC output with PWM (LEDC) or I2S PDM TX on GPIO18 plus the on-board filter; keep the tx watchdog; set the mic/speaker matrix (GPIO17) to "radio mic from ESP".
- Local speaker monitoring through the PA path (GPIO45 tone / matrix) is a later nicety.
- Gate: loopback test (tone out -> radio TX into a dummy load or second radio -> RX capture), measure deviation and SNR.

**4. Protocol and host link** – keep protocol.h unmodified for compatibility. USB: native USB CDC (no UART bridge chip): check the Android app's USB device filter (VID/PID) and DTR/RTS behaviour (auto-reset!). BLE KISS retained; drop Classic BT SPP. Bump a board id/feature bit in HELLO if the app should know.

**5. UI and extras** – OLED screens: freq/channel/memory name, RX/TX, RSSI bar, battery %, GPS fix/time, link status (USB/BLE), squelch. Encoder: frequency/channel/volume/squelch; PTT button = physical PTT (kv4p has PHY_PTT feature bit). Low-battery TX inhibit, sleep with PD pin. GPS: position into APRS beacons (the ESP already does AFSK/AX.25).

**6. PgPilot compatibility** – apply fork deltas; test end-to-end with the app.

**7. Hardening** – partition table (16 MB allows OTA + big SPIFFS), watchdogs, thermal/current limits (high TX power draws a lot; Rev2.1 needs battery), release builds, flash docs.

## Risks
1. ADC/PWM audio quality on S3 (noise, bias, attenuation nonlinearity) – biggest risk, test early.
2. Unknown PgPilot delta / protocol version mismatch.
3. Native USB reset behaviour vs the Android app.
4. SA868 AT dialect/RSSI differences; Rev2.1 module-in-use is UHF or VHF by SKU.
5. Core-pinning: kv4p assumes dual-core WROOM (`ARDUINO_RUNNING_CORE=1`, events on 0); S3 is dual-core too, but re-check task priorities with OLED/GPS added.

## Open questions for you
1. Base on `pgpilot/i2s-tx-guard` as-is, or merge current upstream main into it first? Which PgPilot app build/release should we test against (app source: fork's `android-src`, branch?).
2. UHF or VHF unit? Licence/band plan target (NZ)?
3. Do you have the T-TWR in hand yet, and a dummy load / second radio for audio testing?
4. Where is Karearea_Connect (repo/stack)? I found nothing local.

## Decision log
- **Base = `simeneide/kv4p-ht` branch `pgpilot/i2s-tx-guard` as-is** (commit `6bfd944b9f651947c4e307130a877f260f5dda8a`, decided by user). No upstream merge for now. Imported unmodified into `firmware/` (copy of `microcontroller-src/`) as the baseline; `reference/` keeps pristine clones for diffing.
- Port gotcha: `platformio.ini` wraps legacy `i2s_*` calls (`-Wl,--wrap=...`, including `i2s_adc_enable`) for the I2S guard. The S3 lacks the ADC/DAC I2S modes, so the `ttwr-rev21` env omits these flags and the guard logic (`i2sGuard.h`) must be re-expressed over the new audio HAL.

## Progress
- [x] Phase 0: schematic read, HARDWARE.md updated (audio paths, MIC_CH_SEL, offset circuit, PMU rails).
- [x] Phase 1a: board layer `firmware/kv4p_ht_esp32_wroom_32/boardTtwr.h` (pin map, AXP2101 init, MIC_CH_SEL=HIGH, UHF/VHF detect from OLED strap, battery accessors); hooked into `globals.h` (defaults under `BOARD_TTWR_REV21`) and `board.h` (`boardSetup()` skips legacy HW-version probe).
- First `pio run -e ttwr-rev21`: libraries resolve, board layer compiles, first failure is `rxAudio.h: driver/dac.h not found` -> the audio HAL is the next work item (it will also unblock the `Serial2`, `BluetoothSerial` (no Classic BT on S3) and `i2s_*` legacy-API issues that follow).
- [ ] Phase 1b: OLED status screen, buttons/encoder, pixel LED, GPS, battery in HELLO/status.
- [ ] Phase 2/3: SA868 power via AT, audio HAL (RX ADC on GPIO1, TX PWM/PDM on GPIO18 with consumed-sample counter for the PgPilot jitter buffer).

## Audio layer (done in code, untested on hardware)
`pio run -e ttwr-rev21` now builds (RAM 36%, flash 21%); `esp32dev` still builds and all 83 native tests pass.
- **RX**: `audioHalS3.h` `S3AdcStream` replaces `AnalogAudioStream`: ADC digital controller (IDF 4.4 `adc_digi_*`), ADC1_CH0/GPIO1, 48 kHz, returns raw 12-bit values as int16 so the DC remover/x16 gain/DSP chain is unchanged. No DAC bias (board offset circuit). I2S is no longer used for RX, so the RX-side I2S guard check is skipped on S3. Sample-rate correction constant is 0 on S3 (classic needed +400 Hz): **measure real rate on hardware**.
- **TX**: already I2S **PDM** in PgPilot's code, which the S3 supports. S3 changes only: no APLL, `pin_ws = -1` (GPIO27 is flash/PSRAM on S3). PgPilot's DMA-ring pacing, jitter buffer and I2S guard are unchanged. PDM output goes through the board's 1.5k/10nF filter.
- **I2S guard**: kept, with the `i2s_adc_*` wraps removed for S3 (`[i2s_guard_s3]` in platformio.ini).
- **Classic Bluetooth** is stubbed out on S3 (`NoClassicBtSerial`); USB and BLE KISS remain. BLE TX power uses `ESP_PWR_LVL_P9` (S3 has no P7).
- **Hardware bring-up checklist** (do with a dummy load or a second receiver, never an antenna-less TX):
  1. Flash, confirm USB CDC logs, HELLO, radio handshake, UHF/VHF detect.
  2. RX: feed a tone on-air or check `rssi`/audio level; verify actual ADC sample rate (count samples/second) and set the correction constant; check noise floor and ADC attenuation.
  3. TX: PDM at 48 kHz mono through the RC filter; check mic level / deviation, confirm the first-syllable and PTT-release behaviour from PgPilot's jitter buffer.
  4. Check S3 PDM-TX channel format (mono `ONLY_RIGHT` is inherited from the classic config; fall back to stereo if the S3 driver rejects it).
- **Still open**: TX power via the AT group command (no H/L pin), OLED UI/battery in status, encoder/buttons, GPS, USB-CDC reset behaviour with the Android app.

## TX power + OLED UI (done in code, untested on hardware)
- **SA868 power quirk (important):** the SA868's `AT+DMOSETGROUP` first field is **TX power** (0 high ~1.6-1.8 W, 1 low), *not* bandwidth as on the SA818/DRA818. Left alone, the firmware's `bw` value (25 kHz = 1) would have silently selected LOW power. On the T-TWR, `sa818GroupLead()` now sends power (from the host's HIGH_POWER flag) in that field for both group() call sites, power changes trigger a re-group (`powerConfigChanged()`), and the firmware advertises `FEATURE_HAS_HL` so the app shows its power control. Bandwidth is fixed by the module (datasheet lists 12.5/25 kHz; not host-selectable on this part).
- Pin-based H/L writes are skipped when `pinHl < 0`; `buttons.h` no longer touches pin -1.
- **OLED UI** (`uiTtwr.h`): one low-priority task on core 0 owns I2C after setup: SSD1306 128x64 (addr from band strap; `-DKV4P_OLED_SH1106` if the panel is SH1106), battery % / charging from AXP2101, GPS fix/sats from L76K on `Serial1` (TinyGPSPlus). Screen: link (USB/BLE), GPS, battery; big RX/TX frequency; RX/TX/idle state, RSSI or TX-level bar, HI/LO power; CTCSS code, UHF/VHF, memory id. The main loop only publishes a snapshot every 100 ms.
- Not yet: encoder/buttons UI (local tuning/volume), GPS->APRS, battery in the protocol, low-battery TX inhibit.

## Front-panel controls (done in code, untested on hardware)
`inputTtwr.h` (interrupt-driven encoder + OK/DOWN buttons) and `ttwrControlsLoop()` in the .ino.
- **OK short** cycles the function: FREQ -> VOL -> SQL -> TONE -> PWR. **OK long** returns to FREQ. **Knob** adjusts the selected function. **DOWN short** (in FREQ) cycles the step 12.5k / 25k / 100k / 1 MHz.
- FREQ is simplex (rx = tx), clamped to the module's band, in exact 100 Hz units. VOL 1-8 is sent to the SA868 immediately and saved to flash after the knob rests. SQL 0-8 is the firmware's soft squelch. TONE sets the CTCSS code (0 = off) for both RX decode and TX. PWR sets high/low via the group command.
- Edits go through `desiredState` and `reconcileDesiredState()` 350 ms after the last turn, so they persist like host changes. A 3 s overlay on the OLED shows the active function and value.
- **Locked while a host app is connected** (USB/BLE session) and while transmitting; the screen then shows "REMOTE CONTROL". The host's next state snapshot would overwrite local edits anyway.
- **No local TX.** The PTT button still only reports to the host. Standalone voice TX (onboard mic with MIC_CH_SEL low, or ESP audio) is a separate decision because it bypasses the host's TX-allowed gate and station ID.
- Note: GPIO0 (DOWN) is the boot-mode strap; holding it at reset enters download mode.

## Standalone RX (speaker) and TX (onboard mic) (done in code, untested on hardware)
"Standalone" = no host app on USB or BLE. Anything else is "host mode" and behaves like upstream PgPilot.
- **Hardware routing** (schematic sheet 6/3): `MIC_CH_SEL` (GPIO17) low = onboard mic -> radio; PMU **ALDO3** off = radio AF -> speaker amp, gated by the radio's own AudioON/squelch; ALDO3 on = amp fed from the ESP (GPIO45), driven low = silent. Mic supply is PMU **BLDO1** (2.0 V). `ttwrRequestRoute()` posts the mode; the UI task (sole I2C owner) applies it.
  - Standalone: mic LDO on, GPIO17 low, ALDO3 off (speaker live).
  - Host: ALDO3 on with GPIO45 low (speaker silent, costs a few mA of amp quiescent current), BLDO1 off, GPIO17 high (ESP audio -> radio).
- **Speaker squelch:** in standalone the radio squelches and decodes CTCSS itself (`group()` gets the SQL level and RX tone); with a host they stay 0 as upstream so the ESP can squelch in software. `appliedStandalone` forces a re-group on every transition. Default squelch on this board is 3 (was 0) so the speaker is quiet when idle. VOL changes the radio's AF level, so it sets the speaker volume.
- **Standalone TX:** PTT button keys the radio directly (`PTT` low) with the onboard mic; the ESP audio/TX machinery is not involved. Conditions: local TX enabled (menu item `LOCAL TX ON/OFF`, saved in NVS `ttwr/loc_tx`, **default ON**), no host, radio found and config applied (no pending retune), route switched to standalone, battery not below 3.3 V unless charging. 60 s time-out (needs PTT release to re-key). A host connecting drops the carrier immediately.
- OLED: TX box while keyed with the bar showing time-out used; RX/idle follows the radio's SQ line in standalone.
- Left alone: the host-mode TX path, `HOST_STATE_TX_ALLOWED`, and the app's own gating are unchanged. Station ID / callsign announcements are **not** implemented for local TX.
- To verify on hardware: mic level/deviation through the radio's mic input, speaker audio level and squelch tail, no thump when the route flips, PTT release timing, behaviour when an app connects/disconnects mid-RX and mid-TX.

## Bring-up log (first hardware, 2026-12-18)

- **Root cause of "radio not found" + vanishing USB port:** `S3AdcStream::readBytes()` retried forever on
  `ESP_ERR_INVALID_STATE`. In IDF 4.4 that is returned on every read after the DMA ring overflows (which happens
  during the ~20 s setup, with nobody reading), so `loop()` hung in `rxAudioLoop()` and the task watchdog rebooted
  the board every ~10 s. Fixed: restart the ADC driver and return. The radio itself answered `+DMOCONNECT:0` all along.
- Radio UART pins, 9600 baud and the AT handshake are confirmed good on Rev2.1.
- **Flashing:** esptool's auto-reset into the bootloader does not work with this firmware; entering download mode by
  hand (hold BOOT while plugging in) does. A 3 s BOOT hold at runtime (`ttwrRecoveryTask`) is meant to do it in software
  but did not work while the loop was hung; retest now that the loop runs.
- A bad USB cable looked exactly like a firmware fault at first. Try another cable before debugging.
- Bring-up aids left in: `TTWR_GATE` setup bisect (`-DTTWR_GATE=n`), OLED diagnostics on the "RADIO NOT FOUND" screen
  (setup stage, handshakes, UART bytes, loop step), and the `ttwr-usbmin` env (bare USB-CDC sketch).
