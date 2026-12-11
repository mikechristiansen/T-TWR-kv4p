# T-TWR kv4p port

Goal: run the kv4p-ht firmware (PgPilot-compatible fork) on the LILYGO T-TWR Rev2.1 (ESP32-S3 + SA868), using OLED/GPS/battery, with later Karearea_Connect support and a UHF<->Zello bridge.

- Read `docs/PORT_PLAN.md` and `docs/HARDWARE.md` first; items marked `?` are unverified.
- Upstream sources go in `reference/` (git-ignored); don't edit them, port into `firmware/`.
- Keep the KISS/KV4P vendor protocol unchanged for app compatibility.
- Build: `cd firmware && pio run`. Never transmit without a dummy load/licensed use.
