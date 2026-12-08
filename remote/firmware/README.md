# Keyfob firmware

PIC12LF1552 firmware for the LoRa keyfob. It sleeps (< 1 µA) until SW1 is pressed, then sends one authenticated packet to the doorbell base and sleeps again.
Packet: header, ID, counter, command, VDD, 8-byte XTEA CBC-MAC (19 bytes). The base (`esphome/components/lora_link`) accepts only known IDs with a valid MAC and a rising counter.

## Requirements

- XC8 (v3.x) and the `PIC12-16F1xxx_DFP` pack (installed with MPLAB X), found automatically under `/opt/microchip` and `~/.mchp_packs`. Override with `make XC8=... DFP=...`.
- MPLAB IPE (`ipecmd.sh`, part of MPLAB X) and a PICkit 4/5. Override the path with `IPECMD=...`.
- Python 3.10+, no extra packages.

## Build and test

```sh
make          # build/keyfob.hex
make test     # C packet/MAC code against the Python reference (no XC8 needed)
```

CI builds the firmware with XC8 3.10 via
[usimd/setup-xc-action](https://github.com/usimd/setup-xc-action) and the
PIC12-16F1xxx DFP 1.10.270 (both pinned in `.github/workflows/ci.yaml`), and
attaches `keyfob-firmware-<version>.hex` to each release. To provision with a release hex instead of building locally, pass it
before the command: `tools/provision.py --hex keyfob-firmware-v0.1.0.hex new <name>`.
The release hex carries no identity; `provision.py` adds ID, key and counter.

## Provision a keyfob

Every keyfob gets its own random ID and 128-bit key. Both are written into the PIC over ICSP together with the firmware; nothing is ever paired over the air.

1. Remove the CR2032. The PICkit powers the board at 3.3 V; the script refuses to flash while the board has its own supply.
2. Clamp the pogo adapter onto J1 (pin 1 = MCLR at the D1 end). JP1 may stay bridged.
3. Run:

   ```sh
   tools/provision.py new <name>            # e.g. tools/provision.py new alice
   tools/provision.py new <name> --protect  # also blocks reading the key back
   ```

4. Copy the printed line into `esphome/secrets.yaml`, e.g. `lora_keyfob_alice: "<id>:<key>"`.

The identity is kept in `keys/<name>.json` (ignored by git). Keep it private: anyone with the key can open your door.

Reflash firmware without changing the identity (the counter carries on from the device):

```sh
tools/provision.py flash --keyfile keys/<name>.json
```

A code-protected fob cannot be read back, so give the start counter instead (anything above the last counter the base accepted): `--counter 100000`.

Check a received packet: `tools/provision.py decode --keyfile keys/<name>.json <38 hex digits>`.

## Memory map

| Words | Use |
|---|---|
| 0x000–0x77F | Firmware |
| 0x780–0x79F | Identity: magic `0x4B`, ID (4), key (16) |
| 0x7A0–0x7FF | Counter journal, 6 rows |
