# T-TWR (Rev2.1) kv4p / PgPilot radio: user guide

A UHF (SA868) radio that works two ways:

- **Standalone**: a plain handheld, using the front panel, the onboard mic and speaker.
- **With PgPilot**: a Bluetooth (or USB) radio interface; the phone app does the tuning, audio and TX.

> **Transmit only with a dummy load or an antenna you're licensed to use on that frequency.**

## Controls

| Control | Action | Result |
|---|---|---|
| **Encoder wheel** | Turn | Changes the value of the selected function (see below) |
| **Encoder button (OK)** | Short press | Next function: FREQ, VOL, SQL, TONE, PWR, TXEN, then back to FREQ |
| | Long press (0.7–3 s, acts on release) | Jump back to FREQ |
| | **Hold 3 s** | **Key lock on/off** (see below) |
| **BOOT / DOWN button** (GPIO 0) | Short press while on FREQ | Cycle the tuning step: 12.5 kHz, 25 kHz, 100 kHz, 1 MHz |
| **PTT button** (GPIO 3) | Hold | Transmit (standalone only, if LOCAL TX is ON). Never affected by the key lock |

Whenever you touch the wheel or buttons, a one-line overlay at the bottom of the screen shows the selected function and its value for about 3 seconds.

## Functions (cycled with OK)

| Function | Range | Notes |
|---|---|---|
| **FREQ** | Module band (UHF) | Simplex (TX = RX). Repeater offsets come from the app |
| **VOLUME** | 1–8 | Radio volume (the speaker). Saved to flash when the wheel rests |
| **SQUELCH** | 0–8 | 0 = squelch open (constant noise). Higher = needs a stronger signal |
| **TONE** | 0–38 | CTCSS tone for TX and RX. 0 = none |
| **POWER** | LOW / HIGH | TX power |
| **LOCAL TX** | ON / OFF | Enables the PTT button for standalone transmitting. Saved to flash |

Frequency, squelch, tone and power are applied to the radio a moment after you stop turning, and saved.

## The screen

- **Top bar:** link (`--` none, `BLE`, `USB`, `USB+BLE`), GPS (`GPS` = fix, `gps?` = no fix), a padlock when keys are locked, battery percent (a `+` means charging).
- **Main area:** the frequency; the mode (`idle`, `RX`, `TX`, `STOP`); a signal bar (RSSI) while receiving, or the TX audio level while transmitting; `HI`/`LO` power.
- **Footer:** CTCSS tone (`T--` = none), band, memory number if one is selected, satellites in view once there's a fix.
- **"RADIO NOT FOUND"** means the SA868 didn't answer. The lines under it are diagnostics, which are useful for a bug report.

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
| `rxgain <x>`, `postgain <x>` | Pre- and post-squelch RX gain |
| `at <AT+...>` | Send a raw SA868 AT command (debug only) |
| `dl` | Reboot into download mode (for flashing) |
| `reboot` | Reboot |

Runtime settings from the console (`rxgain`, `txgain`, etc.) reset at reboot.

## Updating the firmware

```bash
cd firmware && pio run -e ttwr-rev21 -t upload --upload-port /dev/cu.usbmodem*
```

If the board doesn't respond: unplug, **hold BOOT**, plug in, release after about 2 seconds (ROM bootloader), then upload. Use a **data** USB cable. A charge-only cable can look like a dead port.

## Known limitations

- BME280 environment sensor: not supported yet.
- GPS: only the fix state and satellite count are shown; position and time aren't used or sent anywhere yet.
- Repeater offsets and memories are managed from the app. The front panel tunes simplex only.
- The first second of each received transmission is faded in by the Android app. This is app behaviour.
