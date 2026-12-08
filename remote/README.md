# Keyfob remote

Single-button LoRa keyfob that triggers the door buzzer on the doorbell base.
Firmware and provisioning: `firmware/README.md`.

## PCB

Order: [AISLER project "ESPHome Doorbell Remote"](https://aisler.net/p/ZAZDKRRY).
Fabrication files are attached to each release as `pcb-remote-<version>.zip`.

`remote.kicad_sch` / `remote.kicad_pcb`: 2-layer, 22 × 44 mm, AISLER rules. PIC12LF1552 with an RFM95W-868S2R (SX1276), CR2032 holder on the bottom, U.FL J2 for the Molex 211140 FPC antenna, J1 ICSP pogo pads at the keyring end.
Radio: 868.3 MHz LoRa, SF9, BW125, +10 dBm, shared with the base.

Assembly: D1's cathode (pad 1) faces SW1 (the bar on the LY Q976 is not the cathode); JP1 must be bridged so SW1 reaches RA3.

## Enclosure

`remote.FCStd` (FreeCAD 1.1): all dimensions are in the `Params` spreadsheet; print files in `enclosure/keyfob_*.stl`. The FPC antenna sits flat under the top shell, a TPU cover snaps over SW1, and D1 shines through a thinned spot in the shell.

### Printing

The STLs are already in print orientation. Use 0.2 mm layers and no supports.

| File | Material | Orientation |
|---|---|---|
| `keyfob_topshell.stl` | PETG/PLA | outer face down |
| `keyfob_bottomshell.stl` | PETG/PLA | outer face down |
| `keyfob_buttoncover.stl` | TPU 95A, any colour | outer face down |

### Assembly

1. Stick the FPC antenna into the top shell: centred, flat on the ceiling from the button cover towards the nose, end pressed down along the nose wall. Plug the coax into J2 and coil the surplus along the side walls, beside the RFM95W.
2. Drop the PCBA onto the support ribs. The side bumps locate it.
3. Press the TPU cover into the recess on the top shell from the outside until the snap ring clicks under the shell's inner surface. Push it in evenly all the way around. For extra sealing, add a drop of flexible adhesive.
4. Hook the two front tabs of the top shell into the pockets at the antenna end, then close the shell at the tail.
5. Fix it with one M2 × 10 self-tapping screw from the bottom, at the keyring end.
