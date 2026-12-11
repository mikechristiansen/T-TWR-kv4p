# Ideas and extensions

## Making the most of the T-TWR hardware
- **Standalone mode**: OLED + encoder let it work as a plain handheld (channel memories, tone/squelch, TX power) without a phone; the phone app becomes optional.
- **Status screen**: freq/channel name, RX/TX, RSSI bar, battery %, GPS fix, link (USB/BLE).
- **APRS tracker/digi-lite**: GPS + the firmware's built-in AFSK/AX.25 -> smart beaconing, with PPS-disciplined clock. Messaging via the phone over BLE.
- **Battery smarts**: PMU reporting to the app (voltage, %, charging), low-battery TX inhibit, auto power-down, power-aware TX power.
- **Remote/fixed station**: battery + USB power makes a good portable repeater-link or monitoring node; WiFi on the S3 enables a web config page (the Factory example already ships a web UI).
- **SD card**: record RX audio/QSOs, store channel lists and logs, voice announcer WAV (ID every N minutes).
- **Repeater/crossband helper**: with SQL pin + CTCSS handling, timeouts and courtesy tones.
- **OTA updates** over WiFi/BLE using the 16 MB flash.
- **Pixel LED**: state colour (RX green, TX red, scan, low-battery).

## Karearea_Connect support
Nothing local to inspect yet. Suggested approach once we know its stack:
- Treat the T-TWR as another transport/device driver: reuse the kv4p KISS vendor protocol (USB CDC and BLE) so the app handles "kv4p-compatible" devices uniformly.
- Advertise capabilities through the HELLO feature bits (GPS, battery, display, physical PTT), and add a small optional extension frame for GPS position and battery status.
- Pairing/identification via BLE name `kv4p-ttwr` or a board-id byte.

## UHF <-> Zello bridge
The radio device itself can't speak to Zello; the bridge runs on a phone, PC or Pi that the T-TWR is attached to (or inside Karearea_Connect):
```
UHF RX -> T-TWR -> ADPCM/PCM over USB/BLE -> bridge -> Opus -> Zello channel
Zello channel -> Opus decode -> PCM -> bridge -> T-TWR TX audio + PTT -> UHF
```
Key points:
- Zello's developer **Channel API** (websocket, Opus) is the supported way; it needs developer credentials and typically a Zello Work/Consumer channel account. Check current terms before building.
- Radio side: squelch/SQL = start of a Zello voice message, squelch close = end; Zello->radio needs PTT hold, TX timeout, and anti-loop logic (don't re-transmit what you just bridged; half-duplex arbitration, hang time).
- Add a TX allowlist/lockout and station-ID: transmitting other people's internet audio on amateur bands raises licence and third-party-traffic questions. Confirm what band/licence you'll operate under (amateur vs licence-exempt UHF CB in NZ) before enabling auto-TX.
- Good first milestone: one-way RX -> Zello (monitor), then add TX with a manual enable.
