# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). One version covers
the whole repository (base board, keyfob, firmware); board revisions are tracked
separately in the KiCad projects.

## [Unreleased]

### Changed

- Firmware: require ESPHome 2026.12.0; `lora_link` drives the SX1262 through its
  own SPI device (new `cs_pin`) since `sx126x` no longer exposes raw SPI.

## [0.1.0] - unreleased

First tagged release.

### Hardware
- Base board Rev 4: ESP32-C6-MINI-1U, LTC4079 charger with ISL23315 digipot,
  TPS63900 buck-boost, MAX17260 fuel gauge, Wio-SX1262 LoRa, optocoupled bell
  input, solid-state door-opener and bell-mute relays.
- Keyfob: PIC12LF1552 + RFM95W (868 MHz), CR2032, U.FL antenna, ICSP pogo pads,
  3D-printed enclosure (FreeCAD source and STLs).

### Firmware
- ESPHome firmware as always-connected Thread SED with automatic light sleep,
  ESPHome 2026.11.2.
- Custom components `doorbell_controller`, `max17260` and `lora_link`
  (authenticated keyfob receiver: XTEA CBC-MAC, rolling counter).
- Keyfob firmware (XC8) with per-device identity and counter journal in HEF,
  provisioning over ICSP via `tools/provision.py`.

### Tooling
- CI builds and tests ESPHome and keyfob firmware, runs ERC/DRC and exports
  fabrication data for both boards with KiCad 10.
- Tag-triggered release workflow publishing firmware, fabrication data and
  enclosure files.

[Unreleased]: https://github.com/usimd/esphome-rf-doorbell/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/usimd/esphome-rf-doorbell/releases/tag/v0.1.0
