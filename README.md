# ESPHome RF Doorbell

[![CI](https://github.com/usimd/esphome-rf-doorbell/actions/workflows/ci.yaml/badge.svg)](https://github.com/usimd/esphome-rf-doorbell/actions/workflows/ci.yaml)
[![Release](https://img.shields.io/github/v/release/usimd/esphome-rf-doorbell?include_prereleases&sort=semver)](https://github.com/usimd/esphome-rf-doorbell/releases)
[![License: MIT](https://img.shields.io/badge/license_SW-MIT-green)](LICENSE)
[![License: CERN-OHL-W-2.0](https://img.shields.io/badge/license_HW-CERN--OHL--W--2.0-blue)](LICENSE-HARDWARE)
[![Base board on AISLER](https://img.shields.io/badge/AISLER-base_board-ff8000)](https://aisler.net/p/FIVDUQOC)
[![Keyfob on AISLER](https://img.shields.io/badge/AISLER-keyfob-ff8000)](https://aisler.net/p/ZAZDKRRY)

Battery-powered smart doorbell for an STR HT2001 intercom, integrated with
Home Assistant over Thread. It notifies on a ring, can mute the bell, opens the
door from Home Assistant, and accepts an authenticated single-button LoRa keyfob
as a door opener.

The repository has two boards and their firmware:

| | Hardware | Firmware |
|---|---|---|
| **Base** | [`base/`](base/): ESP32-C6 board, KiCad 10, Rev 4 | [`esphome/`](esphome/): ESPHome, Thread SED with light sleep |
| **Keyfob** | [`remote/`](remote/): PIC12LF1552 + RFM95W, CR2032, 3D-printed case | [`remote/firmware/`](remote/firmware/): XC8, rolling-code LoRa |

![Base board](base/esphome-rf-doorbell.png)

## Base board

4-layer board. The main parts:

| Ref | Part | Purpose |
|-----|------|---------|
| U1 | ESP32-C6-MINI-1U | Main MCU, Thread radio (external antenna) |
| U2 | Wio-SX1262 | LoRa receiver for the keyfob |
| U3 | ISL23315 | Digipot setting the charger's input voltage limit |
| U4 | MAX17260 | Fuel gauge (R10 = 15 mΩ sense resistor) |
| U5 | LTC4079 | Li-ion charger |
| U6 | TPS63900 | Low-Iq buck-boost regulator |
| U7 | G3VM-63ER | Bell mute relay (normally closed) |
| U8 | G3VM-31DR | Door opener relay |
| U9 | LTV-354T | Bell input optocoupler |
| J1 | Phoenix PTSM 1702474 | 4-pin terminal to the intercom |
| BT1 | Molex PicoBlade | Li-ion cell |

Fit R25 (0 Ω): the Wio-SX1262 needs RF_SW high to receive, otherwise the
receive path loses about 30 dB.

## Keyfob

22 × 44 mm 2-layer board with a PIC12LF1552, an RFM95W (SX1276, 868 MHz) and a
CR2032 on the back. It sleeps below 1 µA and sends one authenticated packet
(XTEA CBC-MAC, rolling counter) per button press. Each fob is provisioned with
its own ID and key over ICSP. See [remote/README.md](remote/README.md) for the
board and enclosure and [remote/firmware/README.md](remote/firmware/README.md)
for building and provisioning.

## Getting started

1. **Order the boards.** Open the AISLER projects
   ([base board](https://aisler.net/p/FIVDUQOC), [keyfob](https://aisler.net/p/ZAZDKRRY)),
   or upload the `.kicad_pcb` files yourself. Gerbers, drill files, BOM and
   placement files are also attached to every
   [release](https://github.com/usimd/esphome-rf-doorbell/releases).
2. **Base firmware.** Copy `esphome/secrets.example.yaml` to
   `esphome/secrets.yaml`, fill in your Thread dataset and keys, then build and
   flash as described in [esphome/README.md](esphome/README.md).
3. **Keyfob.** Download `keyfob-firmware-<version>.hex` from the release (or
   build it with XC8) and provision each fob with
   `remote/firmware/tools/provision.py`. Add the printed identity to
   `secrets.yaml`.
4. **Print the enclosure** from `remote/enclosure/*.stl`
   (also in the release as `keyfob-enclosure-<version>.zip`).

## Repository layout

```text
base/                    Base board KiCad project
esphome/                 ESPHome firmware (doorbell.yaml) and custom components
lib/                     Shared KiCad footprints, symbols and 3D models
remote/                  Keyfob KiCad project, enclosure (FreeCAD, STL)
remote/firmware/         Keyfob firmware, tests and provisioning tool
scripts/kicad-export.sh  ERC/DRC and fabrication exports with kicad-cli
tests/                   Host tests for the ESPHome components
```

## Releases

The repository uses one [semantic version](https://semver.org) for everything;
board revisions are tracked in the KiCad projects. Changes are listed in
[CHANGELOG.md](CHANGELOG.md).

Each release contains:

| Asset | Content |
|---|---|
| `keyfob-firmware-<v>.hex` | Keyfob firmware without identity, input for `provision.py --hex` |
| `pcb-base-<v>.zip`, `pcb-remote-<v>.zip` | Gerbers and drill, BOM, placement, schematic PDF, ERC/DRC reports |
| `keyfob-enclosure-<v>.zip` | STL print files and FreeCAD source |
| `esphome-config-<v>.zip` | `doorbell.yaml`, custom components, `secrets.example.yaml` |
| `SHA256SUMS` | Checksums |

There is no prebuilt ESPHome binary, because the firmware compiles your Thread
dataset and keys into the image.

To release: move the `Unreleased` entries in `CHANGELOG.md` under the new
version, set `esphome.project.version` in `esphome/doorbell.yaml`, merge, then
push a tag `vX.Y.Z`. The release workflow checks that the three versions match,
runs the full CI and publishes the release.

## Development

CI ([`ci.yaml`](.github/workflows/ci.yaml)) runs on every pull request and on `main`:

- host tests: bell wakeup logic, LoRa packet authentication on the base, and the
  keyfob's C packet code against the Python reference,
- ESPHome config validation and compile, using the public test dataset in
  `.github/ci/secrets.yaml`,
- keyfob firmware build with XC8 via
  [usimd/setup-xc-action](https://github.com/usimd/setup-xc-action) and the
  PIC12-16F1xxx device family pack,
- ERC, DRC (with zone refill and schematic parity) and fabrication exports for
  both boards in the official KiCad 10 container.

Run the KiCad checks locally:

```bash
docker run --rm -v "$PWD:/w" -w /w -e HOME=/tmp kicad/kicad:10.0 \
  scripts/kicad-export.sh base/esphome-rf-doorbell.kicad_pro out/base
```

## Status

- The keyfob is built and opens the door.
- The Thread firmware still needs hardware bring-up, current measurement and a
  soak test before deployment (see [esphome/README.md](esphome/README.md)).
- ESPHome warns about the USB-Serial-JTAG pins (GPIO12/13) and strapping pins
  (GPIO4/5/15). These are known hardware choices; keep them in mind during
  bring-up.

## License

Software (ESPHome configuration and components, keyfob firmware, tools, CI) is
licensed under the [MIT License](LICENSE). Hardware design files are licensed
under [CERN-OHL-W-2.0](LICENSE-HARDWARE). Third-party footprints and 3D models
in `lib/` remain under their vendors' terms.

## AISLER discount

If you order this (or any other) project at AISLER, here's a 10 € discount code:
`MakeInEurope-ZDCTN`
