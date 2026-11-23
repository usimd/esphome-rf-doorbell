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
- HopeRF RFM95W-868S2R LoRa module (SX1276, 868 MHz).
  *Rev. RFM95W:* this replaces the Seeed Wio-SX1262 (only one left in stock, three RFM95W). It
  interoperates with the SX1262 base when the base uses SX126x sync word `0x1424`, which
  matches SX127x `RegSyncWord` `0x12`.
- CR2032 cell in a Keystone 1060 holder.
- Button with RC debounce (R2 10k pull-up, R1 1k, C4 100 nF) on RA3/MCLR.
- SPI: RA0 = SDO, RA1 = SCK (MSSP default pins, verified against
  Microchip DS40001674F, APFCON reset state), RA2 = radio NSS (GPIO),
  RA4 = radio DIO0 (TxDone IRQ), RA5 = radio MISO.
  *Rev. narrow:* the original RA2 = SDI / RA4 = NSS / RA5 = DIO1 mapping
  forced a trace crossing on the 22 mm board. Radio MISO is therefore on RA5,
  which is not the MSSP SDI pin: firmware reads it by bit-banging (MSSP
  disabled around the read) or runs TX-only.
- ICSP access with JP1 isolating MCLR/VPP from the button network.

The base firmware already reserves packet type `0x01` = open door and has a
"LoRa Pairing Mode" switch stub.

## Constraints

- Parts from local PartDB stock (one remote build):
  - RFM95W-868S2R, PIC12LF1552-I/MS, Keystone `1060`
  - Antenna Molex `211140-0100` (868/915 MHz FPC, 38 × 10 × 0.1 mm, U.FL,
    100 mm Ø1.13 mm cable)
  - U.FL receptacle Linx `CONUFL001-SMD-T`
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
| U1 | `RF_Module:RFM95W-868S2` with footprint `RF_Module:HOPERF_RFM9XW_SMD` and local box STEP | RFM95W revision; the stock 3D model is missing |
| U1 RESET, DIO1–DIO5 | No-connect flags | RESET has an internal pull-up; TxDone is on DIO0 |
| J2 | U.FL receptacle (`Connector_Coaxial:U.FL_Hirose_U.FL-R-SMT-1_Vertical`) on U1 ANT | Antenna stays detachable; no cable surgery |
| NSS | New 100 k pull-up to VDD | Radio deselected while PIC is in reset/programming |
| Bulk cap | New C5 100 µF 1206 at the radio supply | Supplies TX current pulses from CR2032 |
| LED | New D1 LY Q976 + R3 1 k in series, VDD → switch node (parallel to R2) | Lights (~1 mA) only while button is pressed |
| SW1 | TS110926045 footprint | Stocked part |
| JP2, JP3, TP1–TP4 | Remove; add J1 1.27 mm pogo pad footprint (`lib:Connector_PogoClamp_1.27mm`): VDD, GND, MCLR, ICSPDAT, ICSPCLK | Radio pins on ICSP lines are inputs, no conflict; through-hole test points are too tall |
| JP1 | Keep (open by default, bridged after programming) | Keeps VPP off the button network and out of the CR2032 |
| Passives | 0402 where practical | Space |
| `sym-lib-table` | Use `${KIPRJMOD}/../lib` instead of absolute path | Portability |

ERC must report 0 errors; unconnected pins carry explicit no-connect flags.

## Section 2 — PCB

- 2 layers, 1.6 mm FR4, 22 × 44 mm (r 3 mm corners, ±1 mm locating bumps on
  the long sides), about as wide as the battery holder.
- Bottom: only the Keystone 1060, rotated 90° (tabs toward the board ends).
  The one-piece clip makes both tabs one net (pads flagged as jumpers). GND
  vias drop into the cell contact pad.
- Routing is deterministic (hand-routing script, no autorouter); J1 sits on
  the keyring-end edge.
- Top: SW1 at the thumb position on the fob axis, D1 on the axis 6.8 mm below it
  (keyring side, between SW1 and J1); the RFM95W fills the
  antenna end with its ANT pad at the top right and J2 directly above it;
  C5 near the button; U2 and passives grouped; J1 pogo pads near an edge.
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
  height ≈ 67 × 30 × 16 mm, wall 1.6 mm, clearances, PCB thickness/z,
  button/LED positions, antenna strip position, screw sizes).
- `PCBA` (App::Part) — KicadStepUp import of `remote.kicad_pcb`, reference only.
- `Pebble` (PartDesign Body) — master outer form: additive loft through
  superellipse sections for a domed top and bottom with smooth sides.
- `TopShell`, `BottomShell` (Bodies) — SubShapeBinder of `Pebble`, hollowed,
  split at the parting plane, tongue-and-groove lip, PCB clamping ribs.
- Closure: two hook tabs at the antenna end (either side of the antenna strip), one M2 self-tapping screw near the
  keyring end; opening gives battery access.
- Integrated keyring loop at the PCB end (keys kept away from the antenna).
- `ButtonCover` (Body) — round TPU cover centred on SW1, snap ring under the
  shell, flex ring and plunger onto SW1.
- LED spot: no light pipe or hole; a blind pocket from inside the top shell
  leaves a thin skin (`led_skin`) over D1 that the LED shines through.
- Antenna: FPC adhered flat to the inside of the top shell above the PCB (about
  5 mm above ground copper, 3 mm above the RFM95W), end curving down the nose;
  surplus coax coiled along the side walls. This is a trade for a nose only just
  past the PCB: it gives up some antenna efficiency, to be checked by RSSI at
  the base.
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
