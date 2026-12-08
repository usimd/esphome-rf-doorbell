# ESPHome Custom Components

Custom components used by `doorbell.yaml` on the Rev 4 base board.

## Components

### `doorbell_controller`

Controls the LTC4079 support circuitry around the ISL23315 digipot and exposes:

- VINDPM threshold control
- charging enable/disable
- charge-disable override
- supply voltage measurement
- charge current estimation from `V_PROG`
- direct, restored bell-mute control
- light-sleep wake sources for the bell and battery alert, with bell cooldown suppression

This component explicitly re-enables the ESP-IDF `esp_adc` component because ESPHome excludes it by default for faster builds.

### `max17260`

Fuel gauge driver for the MAX17260 with support for:

- battery percentage
- voltage, current, temperature
- remaining/full capacity
- cycle count
- time-to-empty and time-to-full
- device name and serial number
- POR detection and reinitialization
- persistence of learned parameters in ESPHome preferences

### `lora_link`

Authenticated LoRa receiver for the keyfob, on top of ESPHome's built-in `sx126x`:

- RX duty cycle on the SX1262 (37 ms every 480 ms), wake on DIO1
- 19-byte packets with XTEA CBC-MAC; only provisioned keyfob IDs are accepted
- rolling counter per keyfob, stored in NVS, rejects replays
- `on_command` trigger with the command byte

The packet format is shared with `remote/firmware`; `test/lora_auth_test.cpp`
checks it against the provisioning tool's vectors.

## Loading

`doorbell.yaml` loads all three components from the local `components/`
directory via `external_components`. To use them from another configuration,
pin a release tag:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/usimd/esphome-rf-doorbell
      ref: v0.1.0
      path: esphome/components
    components: [doorbell_controller, max17260, lora_link]
```
