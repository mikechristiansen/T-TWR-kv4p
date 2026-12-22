# T-TWR kv4p port

A port of the [kv4p-ht](https://github.com/VanceVagell/kv4p-ht) firmware, in the
[PgPilot](https://github.com/simeneide/kv4p-ht)-compatible fork (branch `pgpilot/i2s-tx-guard`,
baseline commit `6bfd944`), to the **LILYGO T-TWR Rev2.1** (ESP32-S3 + SA868 UHF/VHF module,
SH1106 OLED, AXP2101 power chip, L76K GPS, rotary encoder).

The KISS/KV4P vendor protocol is unchanged, so the unit connects to PgPilot and other
kv4p apps over USB or BLE as a normal kv4p radio. It also works standalone, using the
T-TWR's own speaker, wheel and display.

> **Status: working bring-up, not a finished release.** Receive, audio, USB console,
> BLE/USB host mode, display, status pixel and key lock work on the author's unit.
> The transmit path has had little testing. Never transmit without a suitable load or
> an appropriate amateur radio licence for your band and region.

## What this fork changes

Upstream firmware targets the ESP32-WROOM-32 kv4p board. This fork adds, in `firmware/`:

- A `ttwr-rev21` PlatformIO environment and board layer (`boardTtwr.h`, `audioHalS3.h`,
  `uiTtwr.h`, `inputTtwr.h`) for the ESP32-S3 and the Rev2.1 audio switching matrix.
- Standalone operation: wheel controls volume, frequency, squelch, CTCSS tone, power and
  local TX; 3 s hold on the wheel button locks the keys (PTT stays active).
- OLED status screen (all caps): frequency, mode, battery, BLE state (GPS is compiled out by default; `-DTTWR_GPS_ENABLE=1` re-enables it).
- RGB status pixel (idle, connected, receiving, transmitting, key lock, low battery).
- PWR button: 3 s hold toggles BLE off/on (runtime only).
- A USB text console (`help`, `status`, `level`, `i2c`, `pmukey`, gain and volume commands).
- Fixes found during bring-up: radio UART moved to `Serial1` (so USB-CDC works), ESP32-S3
  ADC overflow hang, host-mode audio levels (radio volume plus digital gain), and a soft
  squelch latch that left the squelch open in standalone mode.

### Transmit audio quality (PgPilot)

Audio sent from the app to the SA868 was grainy and noisy. Measured against an SDR, these changes improve it:

- **Pre-emphasis**, [Dmitry Kaukov's](https://github.com/dkaukov) filter from upstream kv4p, on by default: clearer on air by ear. The module's own filters do not
  act on audio from the app, so they stay bypassed.
- **Level passed through unchanged**: the SA868 limits its own input. An earlier compressor, 250 Hz high-pass and silence
  gate were removed, since none made an audible difference at this drive level or helped.
- **Exact 48 kHz TX audio clock**, using [Dmitry Kaukov's](https://github.com/dkaukov) method from his
  [`feature/s3-idf4` branch](https://github.com/dkaukov/kv4p-ht/tree/feature/s3-idf4), and the module's transmit tail turned off.
- **Quiet display while keyed**: the OLED redraw was audible on the air as a 4 Hz tick; the screen is now drawn once at key-down.

All of it is adjustable from the USB console (`txpre`, `txlpf`, `txclk`, `txrate`) and measured with the built-in
`txcal` / `txclip` tools. A faint 10.9 kHz tone remains; it is in the module or board, not the audio path.

## Documentation

- [`docs/USER_GUIDE.md`](docs/USER_GUIDE.md) – buttons, modes, display, pixel colours, console, flashing

## Build and flash

```bash
cd firmware
pio run -e ttwr-rev21                              # build
pio run -e ttwr-rev21 -t upload --upload-port <port>   # flash
```

If the port stops responding, hold the BOOT button while plugging in USB to enter the
bootloader. `esp32dev` still builds for the original kv4p board.

Optional upstream clones for reference go in `reference/` (git-ignored):

```bash
git clone https://github.com/Xinyuan-LilyGO/T-TWR reference/T-TWR
git clone https://github.com/VanceVagell/kv4p-ht reference/kv4p-ht
git clone https://github.com/simeneide/kv4p-ht reference/kv4p-ht-simeneide
```

## Credits and licence

Based on the work of Vance Vagell (kv4p-ht), the PgPilot fork by simeneide, and LILYGO's
T-TWR examples. Dmitry Kaukov
([dkaukov](https://github.com/dkaukov)) wrote two things the transmit audio depends on: the ESP32-S3 PDM clock setting
(from his [`feature/s3-idf4` branch](https://github.com/dkaukov/kv4p-ht/tree/feature/s3-idf4)) and the voice
pre-emphasis filter (from upstream kv4p-ht). This repository is licensed under the **GNU GPL v3** (see [`LICENSE`](LICENSE)),
the same licence as kv4p-ht. Not affiliated with or endorsed by the upstream authors or LILYGO.
