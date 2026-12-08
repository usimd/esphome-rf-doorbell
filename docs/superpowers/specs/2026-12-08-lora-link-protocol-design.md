# LoRa link protocol: keyfob, mailbox sensor, base

Shared one-way protocol for battery senders (keyfob, mailbox detector) to the doorbell base (Wio-SX1262).
Senders are TX-only; the base receives duty-cycled so that both ends sleep almost all the time.

## PHY (all devices, one base RX config)

| Parameter | Value | Why |
|---|---|---|
| Frequency | 868.3 MHz | Centre of g1 sub-band (868.0–868.6 MHz, 25 mW ERP, 1 % duty cycle). 868.0 MHz puts half the channel outside g1. |
| Modulation | LoRa SF9, BW125, CR4/5, explicit header, CRC on | SF9 gives ~5 dB more link budget than SF7 for the mailbox (metal box, concrete floors). Raise to SF10 for all devices if the mailbox link needs it. |
| Sync word | SX127x `0x12` = SX126x `0x1424` | Private network. |
| Preamble | 136 symbols (557 ms) from senders | Must cover one full base RX cycle (see below). |
| TX power | Keyfob +10 dBm (PA_BOOST, ~40 mA); mailbox may go higher | Keyfob limited by CR2032 pulse capability. |

Airtime per keyfob press: ~0.71 s (574 ms preamble + 135 ms payload). 1 % duty cycle allows ~50 presses/hour.

## Base receive (requirement for the base firmware)

- SX1262 `SetRxDutyCycle`: RX window 37 ms (9 symbols; 3 symbols missed every packet in testing), sleep 480 ms, so a full window always falls inside the 557 ms preamble; preamble detection extends RX until the packet ends. DIO1 (RxDone) wakes the ESP32-C6 from light sleep; the ESP never polls the radio.
- Expected base cost: ~7 % RX duty at ~5 mA, about 0.4 mA average (≈9 mAh/day), covered by the intercom charger.
- The current `on_packet` handler in `esphome/doorbell.yaml` (door opens on `x[0] == 0x01`) is a placeholder with no authentication and must be replaced by the verification below.

## Packet (19 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Header: high nibble protocol version (1), low nibble device type (1 = keyfob, 2 = mailbox) |
| 1 | 4 | Device ID, big-endian, random per device |
| 5 | 4 | Counter, big-endian, strictly increasing per device |
| 9 | 1 | Command (keyfob: `0x01` button press; mailbox: TBD) |
| 10 | 1 | Data (keyfob: VDD as ADC reading of the 1.024 V FVR against VDD, 8 bit left-justified; VDD ≈ 262.1 / value) |
| 11 | 8 | MAC |

## MAC

- XTEA (32 cycles, 128-bit key, big-endian word loads) as CBC-MAC over a fixed 16-byte block: bytes 0–10 of the packet followed by 5 zero bytes.
  `X = E(K, M[0:8])`, `MAC = E(K, X xor M[8:16])`.
- Fixed message length per key makes CBC-MAC secure here. Every device has its own key.
- Reference implementation and test vectors: `remote/firmware/tools/provision.py vector`.

## Base verification

1. Look up the device ID; unknown IDs are dropped.
2. Recompute the MAC; constant-time compare.
3. Accept only `counter > last[id]`, then persist `last[id]` (flash/NVS) before acting.
4. Act on the command (keyfob `0x01`: door opener pulse).

Presses made out of range simply advance the counter; there is no upper window.
Known limit of any TX-only scheme: a jammed-and-recorded packet that never reached the base stays valid until a newer one arrives.

## Keyfob counter persistence

- HEF rows 0x7A0–0x7FF (6 rows) hold a journal of reservations `S` ("counters below S may have been used"), round-robin, each row with magic and checksum.
- Before using counter `S`, the fob writes `S + 16` to the oldest row. On boot it resumes at the largest valid `S`.
- A power loss can skip at most 16 counter values; it never repeats one. Endurance: 6 rows × 100k cycles × 16 ≈ 9.6 M presses.

## Provisioning

- Device ID and key are generated on the PC and written into HEF rows 0x780–0x79F over ICSP together with the firmware (`provision.py new`). No key ever goes over the air; there is no pairing mode.
- The base gets the same ID and key from `esphome/secrets.yaml`.
- Optional code protection (`--protect`) stops reading the key back out; such a fob can only be reflashed with a new identity.

## Keyfob power

- PIC sleeps with WDT off and BOR disabled in sleep (`BOREN = NSLEEP`); RFM95W in LoRa sleep with registers retained. Expected sleep current under 1 µA.
- Wake on button (IOC falling edge on RA3), debounce, one packet, PIC sleeps during TX and wakes on DIO0 TxDone (IOC rising on RA4), WDT as a 2 s timeout, then waits asleep for button release.
- Per press about 28 mAs; a CR2032 (~200 mAh) lasts for well over 10,000 presses, dominated by self-discharge in practice.
