# T-TWR (Rev2.1) kv4p / PgPilot radio: user guide

A UHF (SA868) radio that works two ways:

- **Standalone**: a plain handheld, using the front panel, the onboard mic and speaker.
- **With PgPilot**: a Bluetooth (or USB) radio interface; the phone app does the tuning, audio and TX.

> **Transmit only with a dummy load or an antenna you're licensed to use on that frequency.**

## Controls

| Control | Action | Result |
|---|---|---|
| **Encoder wheel** | Turn | Changes the value of the selected function (see below) |
| **Encoder button (OK)** | Short press | Next function: VOLUME, FREQ, SQL, TONE, POWER, LOCAL TX, then back to VOLUME |
| | Long press (0.7–3 s, acts on release) | Jump back to VOLUME (the default) |
| | **Hold 3 s** | **Key lock on/off** (see below) |
| **BOOT / DOWN button** (GPIO 0) | Short press while on FREQ | Cycle the tuning step: 12.5 kHz, 25 kHz, 100 kHz, 1 MHz |
| **PTT button** (GPIO 3) | Hold | Transmit (standalone only, if LOCAL TX is ON). Never affected by the key lock |
| **PWR button** | Hold **3 s** | **BLE on/off** (the screen shows `BLE OFF` / `BLE ON`; while off, the top-left says `BLE_OFF`). Ignored while the key lock is on |
| | Hold about **6 s** | **Powers the unit off** (power chip, not the firmware). Release before 6 s if you only want the BLE toggle |

Whenever you touch the wheel or buttons, a one-line overlay at the bottom of the screen shows the selected function and its value for about 3 seconds.

## Functions (cycled with OK)

The wheel controls **VOLUME** by default. Press OK once to reach FREQ.

| Function | Range | Notes |
|---|---|---|
| **VOLUME** | 1–8 | Radio volume (the speaker). Saved to flash when the wheel rests |
| **FREQ** | Module band (UHF) | Simplex (TX = RX). Repeater offsets come from the app |
| **SQUELCH** | 0–8 | 0 = squelch open (constant noise). Higher = needs a stronger signal |
| **TONE** | 0–38 | CTCSS tone for TX and RX. 0 = none |
| **POWER** | LOW / HIGH | TX power |
| **LOCAL TX** | ON / OFF | Enables the PTT button for standalone transmitting. Saved to flash |

Frequency, squelch, tone and power are applied to the radio a moment after you stop turning, and saved.

## The screen

- **Top bar:** link (`--` none, `BLE`, `USB`, `USB+BLE`, or `BLE_OFF` when BLE has been switched off), a padlock when keys are locked, battery percent (a `+` means charging).
- **Main area:** the frequency; the mode (`idle`, `RX`, `TX`, `STOP`; see below); a signal bar (RSSI) while receiving, or the TX audio level while transmitting; `HI`/`LO` power.
- **`STOP`** only appears while an app (PgPilot) is connected but hasn't opened the RX audio stream. It isn't a fault. With no app connected the unit is a standalone radio, so it shows `idle` or `RX`.
- **Footer:** CTCSS tone (`T--` = none), band, memory number if one is selected, satellites in view once there's a fix.
- **"RADIO NOT FOUND"** means the SA868 didn't answer. The lines under it are diagnostics, which are useful for a bug report.

All on-screen text is upper case.

## Status pixel

The pixel at the upper right shows the state at a glance. Where several apply, the first row wins.

| Colour | Meaning |
|---|---|
| **Red, flashing** | Radio (SA868) not responding |
| **Red, steady** | Transmitting |
| **Amber, flashing** | Battery below 15% and not charging |
| **Green** | Receiving a signal (squelch open) |
| **Purple** | Key lock is on (and nothing above applies) |
| **Dim blue** | PgPilot connected over USB or BLE |
| Off | Idle, nothing connected |

It's kept dim on purpose. Change `TTWR_PIXEL_LEVEL` in `uiTtwr.h` to alter the brightness.

## Modes of operation

### Standalone (no app connected)

- The radio's own squelch gates the audio, which plays through the **speaker**.
- Press **PTT** to transmit using the **onboard mic**. It is time-limited to **60 s** per key-up (release and press again), and refused when the battery is below about **3.3 V**.
- Local TX can be switched off with the **LOCAL TX** function.

### With PgPilot (BLE or USB)

- Pair/connect from the app; the device advertises as `kv4p-XXXXXX`.
- The footer shows **REMOTE CONTROL**: the front panel doesn't tune or transmit, because the app owns the radio. The PTT button's state is still reported to the app.
- Audio goes to and from the **phone**. The speaker is silent.
- The app sets frequency, squelch (done in firmware by audio analysis), tones, power and TX.
- The radio is run at a low volume with digital gain to compensate. This keeps the speaker quiet without upsetting the squelch.
- **Transmit voice processing** (the SA868's own mic filters do not act on audio from the app, so the firmware does it): a **250 Hz high-pass** (removes rumble and engine noise, about 4 dB more speech level for the same deviation), then a **compressor and limiter** (ceiling 0.02 of full scale, just below the module's own limiter, so loud syllables are not hard-clipped), then a **silence gate** that stops the PDM audio output while the voice is digital silence. The gate removes about 16 dB of idle hiss, at the cost of one short tick just before the first word after a pause. All three are adjustable from the console and reset at reboot.
- If the app disconnects, the unit returns to standalone and re-applies your front-panel settings.

## Key lock

Hold the encoder button for **3 seconds** to lock or unlock. The padlock appears in the top bar, and the footer says `KEYS LOCKED` or `KEYS UNLOCKED`.

- While locked, the wheel and both buttons are ignored. Touching them shows `LOCKED: HOLD OK 3s`.
- The **PTT button still works**.
- The lock survives a power cycle. Unlock the same way.

## Power and battery

- Runs from USB or the battery; the percentage in the top bar comes from the PMU (AXP2101).
- TX is refused when the battery is low (standalone).
- The unit boots in a few seconds. The OLED comes up after the radio handshake.
- Rev2.1 powers the radio module straight from the battery, so run it with a battery fitted.

### Power button

The PWR button goes to the AXP2101 power chip, not directly to the ESP32.

- **Hold about 6 s: power off.** The chip's long-press shutdown is enabled and set to 6 s (read from the chip with the `pmukey` console command).
- **Press briefly: power on**, when the unit has been switched off. The chip's power-on press time is 128 ms.
- **Hold 3 s: BLE on/off.** The firmware sees the button through the power chip's key-press interrupts (PMU IRQ line, GPIO 4) and toggles BLE while the button is still held. BLE off drops any connected app and stops advertising; USB is unaffected. It's runtime only: BLE is back on after a reboot.
- A short press does nothing.
- Not tested on the unit: what happens when you hold PWR while USB is plugged in, and whether a separate reset button exists. Those come from the power-chip settings and the vendor docs, not from trying it.

## USB console (for debugging)

Open the USB serial port at 115200 baud in any terminal (`screen /dev/cu.usbmodem* 115200`). The firmware speaks binary KISS to apps, so the console only works as plain text when no app is using USB.

| Command | What it does |
|---|---|
| `help`, `status` | Commands, and mode / link / battery / radio state |
| `level` | Live RX audio level, squelch state, gains |
| `route auto\|host\|std` | Force the audio routing |
| `aldo3 0\|1` | Amp fed by radio (0) or ESP (1) |
| `tone <hz>\|off` | Test tone on the speaker (needs `aldo3 1`) |
| `txgain <x>` | Scale TX audio from the app (default 1.0) |
| `txclk [0\|1]` | TX audio clock method: `1` (default) sets the S3's fractional divider for an exact 48 kHz (method by Dmitry Kaukov), `0` requests a lower rate instead. Also shows the clock registers from the last transmission |
| `txrate [Hz]` | The rate requested when `txclk 0` is selected (default 44308; resets on reboot) |
| `txhpf [Hz]` | TX high-pass ahead of the compressor, 60 to 1000 Hz, `0` = off (default 250) |
| `txcomp [ceiling] [rmsRatio] [maxBoost]` | TX compressor and limiter; `txcomp 0` = off, `txcomp reset` clears the gain statistics (default ceiling 0.02) |
| `txlpf [Hz]` | TX low-pass after the compressor, `0` = off (default off) |
| `txgate [0\|1]`, `txgate <hang ms> <quiet> <wake>` | The PDM silence gate: on/off, or the silence time (default 250 ms) and the peak levels (16-bit counts, default 24 and 48) that stop and restart the output. Shows how often it paused |
| `filt` | Re-send the SA868 filter-bypass command and show the module's answer; `status` also lists the filter state |
| `txcal sine\|sweep\|dc\|multi [peak] [dur ms] [lead ms] [dry\|norf]` | **Keys the radio** with a 1 kHz sine, an amplitude sweep, a constant level (`dc`, 0 = digital silence) or a 21-tone speech-band signal, for measuring TX deviation with an SDR. `dry` only reports, `norf` runs the audio path with PTT held off. Licensed use with an antenna or dummy load only |
| `txclip pcm\|adpcm [lead ms] [dry\|norf]` | **Keys the radio** with a fixed 2.9 s speech clip through the same chain as app audio (needs `clipData.h`, generated by `firmware/tools/clip/make_clip.py`; without it the command says so). Same licence rule as `txcal` |
| `rxgain <x>`, `postgain <x>` | Pre- and post-squelch RX gain |
| `at <AT+...>` | Send a raw SA868 AT command (debug only) |
| `i2c` | Scan the I2C bus (OLED `0x3D`, power chip `0x34`; nothing else is fitted) |
| `pmukey` | Show how the PWR button is set up in the power chip |
| `dl` | Reboot into download mode (for flashing) |
| `reboot` | Reboot |

Runtime settings from the console (`rxgain`, `txgain`, `txhpf`, `txcomp`, `txgate`, etc.) reset at reboot.

## Updating the firmware

```bash
cd firmware && pio run -e ttwr-rev21 -t upload --upload-port /dev/cu.usbmodem*
```

If the board doesn't respond: unplug, **hold BOOT**, plug in, release after about 2 seconds (ROM bootloader), then upload. Use a **data** USB cable. A charge-only cable can look like a dead port.

## Known limitations

- GPS: switched off in firmware (its power rail is off to save current) and hidden from the display. Build with `-DTTWR_GPS_ENABLE=1` to bring it back; it then shows the fix state (`GPS` / `GPS?`) and satellite count.
- Repeater offsets and memories are managed from the app. The front panel tunes simplex only.
- The first second of each received transmission is faded in by the Android app. This is app behaviour.
