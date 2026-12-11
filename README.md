# T-TWR kv4p port

Port of the kv4p-ht firmware (the version PgPilot talks to) to the LILYGO T-TWR Rev2.1 (ESP32-S3 + SA868 UHF/VHF module, OLED, GPS, battery, encoder).

- `docs/HARDWARE.md` – verified facts and pin map (with open questions)
- `docs/PORT_PLAN.md` – phased port plan, risks, open questions
- `docs/IDEAS.md` – device utility ideas, Karearea_Connect support, UHF <-> Zello bridge
- `firmware/` – PgPilot firmware baseline (`pgpilot/i2s-tx-guard` @ 6bfd944) + `ttwr-rev21` env; port in progress
- `reference/` – put upstream clones here (git-ignored): `T-TWR`, `kv4p-ht` (and the PgPilot fork)

## Quick start (once reference repos are cloned)
```bash
git clone https://github.com/Xinyuan-LilyGO/T-TWR reference/T-TWR
git clone https://github.com/VanceVagell/kv4p-ht reference/kv4p-ht
git clone https://github.com/simeneide/kv4p-ht reference/kv4p-ht-simeneide   # PgPilot firmware is on branch pgpilot/i2s-tx-guard
cd firmware && pio run
```

Status: planning. See PORT_PLAN.md "Open questions" first.
