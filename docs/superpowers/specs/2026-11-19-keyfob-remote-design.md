# Keyfob Remote (LoRa door-buzzer button) — Design

Date: 2026-11-19
Status: Approved (brainstorming), pending implementation plan

## Goal

A garage-door-opener-like single-button keyfob that is paired with the doorbell
base and triggers the door buzzer when pressed. This spec covers **hardware
only**: schematic, PCB and 3D-printable enclosure. Remote firmware (one-way
rolling code, pairing) and the base-side LoRa receive path (duty-cycled RX under
Thread SED light sleep) are separate follow-up projects.

## Intent of the existing WIP design (kept)

`remote/remote.kicad_sch` already captures the intended architecture:

- PIC12LF1552 (MSOP-8) as ultra-low-power controller, sleeping until the button
  wakes it via interrupt-on-change on RA3.
- Seeed Wio-SX1262 LoRa module (same radio family as the base board, 868 MHz).
- CR2032 cell in a Keystone 1060 holder.
- Button with RC debounce (R2 10k pull-up, R1 1k, C4 100 nF) on RA3/MCLR.
- SPI: RA0 = SDO, RA1 = SCK (MSSP default pins, verified against
  Microchip DS40001674F, APFCON reset state), RA2 = radio NSS (GPIO),
  RA4 = radio DIO1 (TX-done IRQ), RA5 = radio MISO.
  *Rev. narrow:* the original RA2 = SDI / RA4 = NSS / RA5 = DIO1 mapping
  forced a trace crossing on the 22 mm board. Radio MISO is therefore on RA5,
  which is not the MSSP SDI pin: firmware reads it by bit-banging (MSSP
  disabled around the read) or runs TX-only.
- ICSP access with JP1 isolating MCLR/VPP from the button network.

The base firmware already reserves packet type `0x01` = open door and has a
"LoRa Pairing Mode" switch stub.

## Constraints

- Parts from local PartDB stock (one remote build):
  - Wio-SX1262 `114993390`, PIC12LF1552-I/MS, Keystone `1060`
  - Antenna Molex `211140-0100` (868/915 MHz FPC, 38 × 10 × 0.1 mm, U.FL,
    100 mm Ø1.13 mm cable)
  - CL31A107MQHNNNE 100 µF 6.3 V X5R 1206
  - TS110926045 tactile switch 4.5 × 4.5 mm (4.5 mm height)
  - Osram LY Q976 yellow 0603 LED
- Hand soldering / reflow; 0402 passives acceptable.
- Fabrication at AISLER, 2-layer **simple** rule set
  (`~/Desktop/aisler-2-layer-simple-drc`): track 0.2 mm, clearance 0.15 mm,
  via Ø0.7 / drill 0.3 mm, copper-to-edge 0.3 mm, standard 1.6 mm FR4.
- Keyfob form factor, organically shaped (no chamfered box).
- FreeCAD model must be properly part-based and parametric; PCB imported via
  KicadStepUp.

## Section 1 — Schematic

Changes to `remote/remote.kicad_sch`:

| Item | Change | Reason |
|---|---|---|
| U1 MISO/MOSI | Radio MISO → MCU RA5 (bit-banged), radio MOSI → MCU SDO (RA0) | Existing schematic swaps them (output-to-output); RA5 avoids a crossing on the narrow board |
| U1 footprint | `lib:Wio-SX1262 PCB Package` + local STEP | Footprint missing |
| U1 RF_SW (pin 1) | Tie to GND | TX-only remote; pin must not float (high = RX path) |
| U1 BUSY, NRST, ANT | No-connect flags | BUSY handled by firmware delays; NRST has internal pull-up; antenna via module IPEX |
| NSS | New 100 k pull-up to VDD | Radio deselected while PIC is in reset/programming |
| Bulk cap | New C5 100 µF 1206 at Wio VCC | Supplies TX current pulses from CR2032 |
| LED | New D1 LY Q976 + R3 1 k in series, VDD → switch node (parallel to R2) | Lights (~1 mA) only while button is pressed |
| SW1 | TS110926045 footprint | Stocked part |
| JP2, JP3, TP1–TP4 | Remove; add J1 1.27 mm pogo pad footprint (`lib:Connector_PogoClamp_1.27mm`): VDD, GND, MCLR, ICSPDAT, ICSPCLK | Radio pins on ICSP lines are inputs, no conflict; through-hole test points are too tall |
| JP1 | Keep (open by default, bridged after programming) | Keeps VPP off the button network and out of the CR2032 |
| Passives | 0402 where practical | Space |
| `sym-lib-table` | Use `${KIPRJMOD}/../lib` instead of absolute path | Portability |

ERC must report 0 errors; unconnected pins carry explicit no-connect flags.

## Section 2 — PCB

- 2 layers, 1.6 mm FR4, 22 × 34 mm (r 3 mm corners, ±1 mm locating bumps on
  the long sides), about as wide as the battery holder.
- Bottom: only the Keystone 1060, rotated 90° (tabs toward the board ends).
  The one-piece clip makes both tabs one net (pads flagged as jumpers). GND
  vias drop into the cell contact pad.
- Routing is deterministic (hand-routing script, no autorouter); J1 sits on
  the right edge beside the Wio module.
- Top: SW1 at the thumb position with D1 beside it; Wio-SX1262 at the edge
  facing the antenna end with its IPEX connector toward the antenna zone;
  C5 next to Wio VCC; U2 and passives grouped; J1 pogo pads near an edge.
- No screws through the PCB: it is clamped between shell ribs; two edge bumps
  locate it.
- GND pour on both layers with stitching vias; 0.2 mm signal tracks, wider
  supply tracks.
- AISLER 2-layer simple `.kicad_dru` and project constraints applied; DRC 0
  errors/0 unconnected.
- All footprints carry 3D models so KicadStepUp exports a complete PCBA.

## Section 3 — Enclosure (FreeCAD 1.1)

Document `remote/remote.FCStd`, structured as:

- `Params` spreadsheet with aliases driving every dimension (outer length/width/
  height ≈ 66.5 × 28 × 16 mm, wall 1.6 mm, clearances, PCB thickness/z,
  button/LED positions, antenna bend radius, screw sizes).
- `PCBA` (App::Part) — KicadStepUp import of `remote.kicad_pcb`, reference only.
- `Pebble` (PartDesign Body) — master outer form: additive loft through
  superellipse sections for a domed top and bottom with smooth sides.
- `TopShell`, `BottomShell` (Bodies) — SubShapeBinder of `Pebble`, hollowed,
  split at the parting plane, tongue-and-groove lip, PCB clamping ribs.
- Closure: hook tab at the antenna end, one M2 self-tapping screw near the
  keyring end; opening gives battery access.
- Integrated keyring loop at the PCB end (keys kept away from the antenna).
- `ButtonCap` (Body) — thumb-dished cap with retaining flange and plunger onto
  SW1.
- `LightPipe` (Body) — clear-printed pin above D1.
- Antenna: FPC adhered along the curved inner end wall of the top shell (bend
  radius parameterised); surplus cable coiled in printed clips; ≥5 mm from
  battery/ground copper.
- Verification: interference check (shells ∩ PCBA = empty, button travel
  clear), screenshots, print orientation without supports for the shells.
- Export STL/3MF per printed part to `remote/enclosure/`.

## Out of scope

- Remote PIC firmware (rolling code, pairing protocol, TX power/preamble).
- Base-side LoRa RX enablement and its power budget.
- RF tuning/measurement of the antenna in the enclosure.

## Testing / acceptance

- KiCad ERC and DRC clean against AISLER rules.
- Netlist check: SPI direction, RF_SW, pull-ups, LED path.
- FreeCAD recompute without errors; interference check clean; parts printable.
- Physical: board programs through J1, button lights the LED, enclosure closes
  and the button actuates SW1 (user verification).
