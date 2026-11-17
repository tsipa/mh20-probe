# MH probe radio board (P3)

Round radio board for the MH probe, 49.0 mm across, for a 49.5 mm bore: an Ebyte **E70-433MT14S** module (TI CC1310,
433 MHz), the **CR2477** cell on the board in a side-loading holder, two **Hirose DF13** 2-pin sockets for the probe
switch and the probe LED, a vertical **SMD MCX** antenna jack and two **M4** mounting holes near the centre. Every
part is on the front; the back carries only the J2 programming pads. Total height: 9.9 mm (the 8.3 mm cell holder on
the 1.6 mm board). The housing is steel and stays off the circuit: no copper within 1 mm of the board edge and none
within 4.55 mm of each hole centre, on either side.

JLCPCB assembles everything except U1 (the module) in **Economic PCBA**; U1 is soldered by hand afterwards.
The earlier rectangular board P2 (20.3 x 21.8 mm, cell off the board, through-hole MCX) is in the git history.

| Front | Back |
|---|---|
| ![front](preview/probe-3d-top.png) | ![back](preview/probe-3d-bottom.png) |

The 3D views use the STEP models of U1, J1, J3/J4 and BT1 and plain boxes for the small parts. No 2D layer plots are
committed; `probe.py render` writes them to `preview/` when Ghostscript (`gs`) is on PATH. Lay the parts on
`print/probe-print-1to1.pdf` before ordering.

## Board

**D49.0 mm**, 2 layers, FR4 1.6 mm, 1 oz copper, **ENIG** (the cell's minus contact is a bare pad), two 4.3 mm
non-plated mounting holes, no copper within 1.0 mm of the edge (the BT1 feet excepted, 0.8 mm) and none within D9.1
around each hole on either side. Coordinates below are mm from the board centre, x right, y down, seen from the front.
A 3D model of the board with every part is in `3d/` (see [3D model](#3d-model)).

| Item | Where | Why |
|---|---|---|
| Diameter 49.0 | - | 0.25 mm radial clearance in the 49.5 mm bore (JLCPCB outline tolerance about +/-0.2 mm) |
| BT1 cell holder | bottom, cell centre (0, 12.0), open side down | the cell slides out along +y; its front is 0.25 mm inside the edge, so the holder lobes stay on the board; an insulating cover in the housing window (about 0.5 mm beyond the cell) is its front stop |
| U1 module | (5.0, -16.0), rot 90 | top right; pads 1-5 face the centre, 6-10 (RF) face J1, 11-15 the top edge, 16-20 (DIO) face R1/R2/C3 |
| J1 MCX | (17.1, -7.9), about 2 o'clock | short RF line from U1 pad 6, room for the plug |
| J4 LED / J3 SW | (-9.5, -15.8) / (-16.4, -7.9), about 11 / 10 o'clock | D2/D1 (ESD) at their pin 1, filters at U1 pads 19/20 |
| H1 / H2 (M4) | (-7.5, -3.5) / (7.5, -3.5) | near the centre, 15.0 mm apart, mirror images about the axis through the board centre and the cell centre, for a housing post under the board: y between the U1 bottom pad row (H2 under its RST/TCK/TMS vias) and the cell holder; H2 clear of C2 and the MCX plug, H1 clear of the J3 plug, both clear of the cell's way out |
| J2 (back) | (5.77, -14.0) | behind U1, 10.5 mm towards the top edge from the line through the two holes |
| C4 tantalum | (19.9, 2.4), rot 270 | right edge beside JP1 and Q1, its band (+) towards JP1 / VDD; 0.9 mm outside the MCX plug circle, clear of the holder foot and the cell's way out; 3.1 mm high |

| Side | Content |
|---|---|
| Front | U1 (by hand), BT1, J1, J3, J4, Q1, C1-C4, R1, R2, D1, D2 (JLCPCB), JP1 (copper), ground pour |
| Back | J2 programming pads, the BAT+ link between the two holder feet, the J2 fan-out, ground pour, label MH PROBE P3 |

## Mechanics

- **Cell removal:** the cell lies flat (**+ up**) in BT1 and slides out along +y (towards the bottom edge in the front
  view) through a window in the housing: at least 25 mm measured straight across (a chord: 25 mm along the 49.5 mm wall
  is only a 24 mm chord, too narrow for the 24.5 mm cell) and 8.5 mm high above the board's top surface, its sill at or
  below the board top (the cell slides on the board). The holder holds the cell towards the window by friction only, so
  in service the window must be closed by a removable **insulating** cover, plug or insert whose inner face is no more
  than about 0.5 mm in front of the cell; it also covers the holder's top-plate lobes (BAT+), which sit in the window at
  about r = 24.4 mm, 8.05-8.3 mm above the board.
- **Connectors:** J1, J3 and J4 are vertical (plug from above, cable away from the board), at least 15 mm from the
  centre (the housing comes closest to the board in the central 30 mm) and 2 mm in from the edge (their courtyards),
  so the plugs clear the bore wall. Nothing taller than 1.2 mm stands within 5 mm of the J1 centre (the coupling of the
  right-angle MCX plug) or within 1.5 mm of the J3/J4 courtyards (fingers on the DF13 lock). Turn the right-angle MCX
  plug's cable along the rim, towards U1 or towards C1/Q1, never outwards (the bore wall is about 6 mm from the J1 axis).
- **Screws:** two M4 screws in 4.3 mm non-plated holes at (-7.5, -3.5) and (7.5, -3.5), 15.0 mm apart and symmetric
  about the line through the board centre and the cell centre, into a post of the housing under the middle of the board.
  Centre the post on (0, -3.5), the midpoint of the holes (on that line, 3.5 mm from the board centre towards U1): D24
  leaves 2.5 mm of wall round each M4 thread, D20 only 0.5 mm. A post coaxial with the board needs D25 for 2 mm of wall,
  because the hole centres are 8.3 mm from the board centre. No copper at all (GND included) within D9.1 around
  each hole on either side, so a steel screw head (DIN 912 D7, ISO 7380 D7.6, a DIN 433 washer D8) rests on bare
  laminate and the screws stay off the circuit. The post is larger than these copper-free discs: it lies under the J2 pads
  (RST and TCK fully inside D24, VDD and TMS partly) and the masked VDD track, so it must not touch the back directly. The heads stay below the 8.3 mm holder, so they add no height;
  the screws go in after U1 is soldered, so they do not block the iron.
- **Seat on the back:** a printed plastic pad of 1-2 mm under the whole board carries it so nothing hangs: the back has
  the six bare J2 pads (VDD, RST, TCK, TMS, TXD, GND) and the BAT+ link between the holder feet, so no steel may touch
  it. The pad adds its thickness below the board, on top of the 9.9 mm stack. It also insulates the board from the
  post, which lies under J2: program the board before it goes into the housing, and leave no opening at J2 in the pad.
- **Steel housing:** no copper, GND included, within 1.0 mm of the board edge (DRC rule), so the board touching the
  bore wall cannot connect a net to it. Exceptions: the BT1 feet (0.8 mm), and the **whole BT1 retainer and the cell
  can, which are + (BAT+)**: the retainer is bare phosphor bronze, 8.3 mm high, x +/-12.8 mm, y -0.5 to 22.4 mm, about
  half of it inside the central 30 mm where the housing comes closest. Keep steel clear of it or insulate it there, and
  do not use the holder to hold the board down. The housing may become GND through the antenna cable shield or the
  probe wiring (use an insulated feed-through for the antenna cable), and the cell can or the retainer on a GND wall is
  a dead short of the cell.
- **Height:** 9.9 mm stack (8.3 mm holder + 1.6 mm board; nothing on the back; the holder top is bare BAT+ metal).
  Above the board: J1 6.4 mm + the right-angle MCX plug (measure the chosen plug, expect about 10-11 mm), J3/J4 4.8 mm
  (5.8 mm mated) + the wires.

## 3D model

`probe.py step` (part of `all`) writes the board with every part's 3D model:

- `3d/probe.step`: the board body (outline and holes) and the parts, for designing the housing in a mechanical CAD
  (FreeCAD, Fusion, SolidWorks...). The STEP models of U1, J1, J3/J4 and the BT1 retainer come from the makers via
  EasyEDA, the small parts use KiCad's library models, and the **CR2477 cell** is a plain D24.5 x 7.7 mm cylinder in its
  seated position (the retainer model has no cell). The mated plugs and cables are not in the model.
- `3d/probe.glb`: the same with copper, solder mask and silk, for a quick look (Windows 3D Viewer, Blender, or any glTF
  viewer).

Origin at the board centre; the board's back is at z = 0 and its top surface, where the parts stand, at z = 1.6 (the
holder top at 9.9). The y axis points to the board's top edge (up in the front view), i.e. spec y is mirrored: the cell
slides out towards -y in the model.

## Pin assignment

Same as P2, `firmware/probe_cc1310/board/board.h` and `docs/probe-link.md` (P2 and P3 run the same firmware images):

| Function | CC1310 | E70 pad | Board |
|---|---|---|---|
| CONTACT (input, active low) | DIO0 | 20 (M0) | J3 pin 1 through D1 (ESD) and R1 1 kohm, C3 1 nF at the DIO |
| LED (output, high = on) | DIO1 | 19 (M1) | R2 330 ohm to J4 pin 1, D2 (ESD) at J4 pin 1 |
| Debug UART TX | DIO3 | 12 (TXD) | J2 TXD |
| cJTAG TMSC / TCKC | TMS / TCK | 5 / 4 | J2 TMS / TCK |
| nRESET | RESET_N | 3 | J2 RST |
| RF | ANT | 6 | J1 centre pin (50 ohm line) |
| VCC / GND | - | 1 / 2, 7, 16 | VDD / ground pour |
| Not connected | - | 8-11, 13-15, 17, 18 | free pads (solder them for strength) |

## Circuit

- **Power:** BT1 + (both feet) -> Q1 AO3401A drain; source -> VBAT -> JP1 (bridged solder jumper) -> VDD; gate to
  GND (SOT-23 pin 1 G, 2 S, 3 D). With the cell the right way round the body diode conducts first and the gate (at
  -3 V to the source) turns the FET on; a cell inserted upside down leaves it off. Q1 protects the electronics only:
  upside down, the cell is short-circuited by the holder itself (its spring tongues land on the - face, the stop tab
  and walls touch the can) and discharges, so **insert it + up only**. C1 100 uF (1206, about 45 uF
  effective at 3 V) is the bulk for the radio start-up; C2 100 nF at U1 pad 1. **C4 470 uF tantalum** (AVX
  TAJD477M006RNJ, 7343-31, + to VDD) carries each radio frame (about 20 mA for 4.5 ms; a touch is a burst of 5 frames,
  about 19 ms), so the CR2477 mainly has to supply the average current. Estimated cell resistance (cold, part used)
  at which VDD falls to 2 V: with C1 alone about 50 ohm for a touch and 60 ohm for the heartbeats, with C4 about
  230 ohm for a touch (410 ohm to the CC1310's 1.8 V) and 930 ohm for the heartbeats (see the power estimate in
  [docs/probe-link.md](../../docs/probe-link.md)). Cut JP1 to measure the
  current (solder it closed afterwards); C4 sits after JP1, so the meter sees the cell current, smoothed.
- **CONTACT:** J3 pin 1 -> D1 (H5VL10B, 5 V bidirectional ESD to GND) -> R1 1 kohm -> DIO0 (pad 20), C3 1 nF from
  DIO0 to GND (1 us filter). The switch closes to GND (J3 pin 2).
- **LED:** DIO1 (pad 19) -> R2 330 ohm -> J4 pin 1 (LED anode), D2 at J4 pin 1; LED cathode to J4 pin 2.
- **J2:** VDD, RST, TCK, TMS, TXD, GND, see [Programming](#programming).

## Connectors

### J3 (probe switch, SW) and J4 (probe LED, LED): Hirose DF13C-2P-1.25V(21) (C116899)

| Pin | J3 (SW) | J4 (LED) |
|---|---|---|
| 1 (silk dot) | CONTACT | LED anode |
| 2 | GND (switch) | GND (LED cathode) |

Vertical SMD headers, 4.8 mm high, positive lock; the housings are DF13-2S-1.25C with DF13 crimp contacts (AWG 26-30),
or ready-made "DF13 2-pin" leads. **Hirose DF13 only:** JST GH, SH, PicoBlade or MX1.25 plugs do not mate, although
many listings call them all "1.25 mm". J3 and J4 are the same part: plug by the SW / LED labels. Press the lock to
unplug; never pull on the wires; tie the wires down in the housing.

### J1 (antenna): Kinghelm KH-MCX-KE-STM (C7542041)

Vertical SMD MCX jack, 6.4 mm high: a 6.0 mm square base on four corner feet 0.8 mm above the board and a 4.5 mm mating
cylinder; placed by JLCPCB. Plug the antenna from above: a right-angle MCX plug, its cable turned along the rim (see
[Mechanics](#mechanics)); a straight plug would add its full length to the height. Mating with your plug is not checked
against the standard (the drawing gives only the 4.5 mm cylinder and the 1.0 mm pin).

## BT1, the cell holder: MYOUNG MY-2477-02 (C2979175)

SMD phosphor bronze retainer for a CR2477 (24.5 x 7.7 mm), 36.0 x 22.9 x 8.3 mm. The two feet are + (pad 1); the - contact
is the bare D10 pad under the cell centre (pad 2, no paste, four GND vias in it). The cell lies flat with **+ up** and
slides in from the open heart-shaped side (towards the board edge at +y) until it hits the stop tab; two spring tongues
press it onto the pad. Upside down, the one-piece + retainer shorts the cell. A CR2450 would sit loose (the frame is 8 mm
high). The whole retainer is BAT+ and there is no GND fill under its side walls (0.25 mm above the board).

The cell's + rim slides over the board on its way in and out, so nothing but the holder's own pads is on F.Cu under the
cell and along its way out to the edge (a rule area: no tracks, no copper fill; vias only in the - pad), and no part
stands in that band (`battery_slot`). The rim crosses the - pad while the cell slides: a brief short, normal for this
kind of holder.

## U1 footprint and hand-soldering access

Footprint `Probe:E70-433MT14S` (generated by `tools/easyeda_fp.py` from `sources/parts/C5333979`), unchanged from P2:

- Pad positions and numbering from the Ebyte manual drawing (section 3.4), checked against Ebyte's Altium footprint and
  the EasyEDA footprint by `probe.py check`: 10.0 x 10.0 mm, 20 castellations at 1.27 mm, pad 1 top left, counted
  anticlockwise. No bottom pad; the top ground pour runs under the module (solder mask covered), no vias under it.
- Pads 0.8 mm wide, from 0.8 mm inside to 1.0 mm outside the module edge, no paste; the courtyard adds a 1.0 mm iron
  access strip across each pad row (no via and no part there).
- **Access on P3:** U1 is soldered after JLCPCB has placed everything else, so tall parts are kept away from its pads
  (courtyard to pad, `tall_parts`): J1 3.92 mm (only diagonally off pad 6; pad 7 is 5.1 mm from it), J4 3.81, C1 10.9, C4 12.5, BT1 9.29 mm (the screws go in after soldering). The top pad row (11-15) faces the board edge with nothing in front. The
  small JLCPCB parts keep pads >= 1.0 mm and courtyards >= 0.75 mm from the exposed pad ends (`iron_access`; closest
  R1/R2 1.38/1.12 mm).
- **Silk:** an L at each corner 0.25 mm outside the module and a chamfer at the pin 1 corner.

## Other footprints

| Ref | Footprint | Source |
|---|---|---|
| BT1 | `Probe:CR2477_MYOUNG_MY-2477-02_SideLoad` | EasyEDA BAT-SMD_MY-2477-02; origin moved to the seated cell centre (0.08 mm), both feet pad 1, the - pad moved to the cell centre and left without paste; courtyard = cell disc, feet, stop tab and walls/lobes + 0.25 mm. STEP lifted by 8.3 mm (it is modelled below z = 0) |
| J1 | `Probe:MCX_KH-MCX-KE-STM_Vertical_SMD` | EasyEDA MCX-SMD_KH-MCX-KE-STM; centre pin = pad 1, the four feet = pad 2; STEP lifted by 0.8 mm |
| J3, J4 | `Probe:Hirose_DF13C-2P-1.25V_21_Vertical` | signal pads from EasyEDA CONN-SMD_DF13C-P1.25-LS-2P (same as Hirose); fitting pads 1.6 x 2.2 mm at +/-2.975 mm per the Hirose (21) drawing (EasyEDA 2.0 x 2.4 at +/-3.375); rule area over Hirose's pattern prohibition area under the contacts; STEP re-centred |
| H1, H2 | `MountingHole:MountingHole_4.3mm_M4` | KiCad library: non-plated 4.3 mm, courtyard D9.1 (board-only parts in `spec.json`, not in the schematic) |
| J2 | `Probe:ProgPads_2x03_P2.54mm` | own: 2 x 3 SMD pads 1.6 mm at 2.54 mm, no paste, labelled |
| JP1 | `Probe:SolderJumper-2_P1.3mm_Bridged_Pad1.0x1.5mm` | own: two 1.0 x 1.5 mm pads bridged by a 0.4 mm link under the mask (net tie) |
| Q1 | `Package_TO_SOT_SMD:SOT-23` | KiCad library |
| C1 | `Capacitor_SMD:C_1206_3216Metric` | KiCad library |
| C4 | `Capacitor_Tantalum_SMD:CP_EIA-7343-31_Kemet-D` | KiCad library (D case, pad 1 = +) |
| C2, C3, R1, R2 | `Capacitor_SMD:C_0603_1608Metric`, `Resistor_SMD:R_0603_1608Metric` | KiCad library |
| D1, D2 | `Diode_SMD:D_SOD-882` (= DFN1006-2L) | KiCad library |

## RF line (U1 ANT -> J1)

Grounded coplanar waveguide on F.Cu only: 1.1 mm wide, 0.25 mm gap to the front ground pour (0.25-0.44 mm along the
line), solid back ground under it, **9.49 mm** from U1 pad 6 to the J1 centre pin with one bend at (15.66, -11.00),
**no via**. The last 3.4 mm run along J1's own -x axis and enter the jack through the slot between two feet; J1's
grounded base stands 0.8 mm above the board, so the line keeps its impedance under it (about 2.35 mm, from the base
edge to the centre-pin pad, with the base above it in air: a few ohm lower over 0.006 wavelength). Seven ground fence
vias within 1.6 mm of the line (`rf_fence`).

Line impedance, conductor-backed CPW (Wadell), h = 1.53 mm, t = 35 um, the same cross-section as P2:

| W / G (mm) | er 4.2 | er 4.5 | er 4.8 |
|---|---|---|---|
| 1.1 / 0.25 (used) | 56.4 ohm | 54.8 ohm | 53.3 ohm |

With the copper thickness correction the line is 47.5-55 ohm; 9.5 mm is 0.024 wavelength at 434 MHz in the board, so
even 55 ohm reflects only about -37 dB (-35 dB at 56.4 ohm). Measure it before relying on it (VERIFY).

## Rules (JLCPCB 2-layer standard, with margin)

`probe.kicad_dru` and `probe.kicad_pro` (written by `tools/probe.py` from `spec.json`):

| Rule | Value |
|---|---|
| Track width | >= 0.2 mm (signals 0.25, power 0.4, RF 1.1) |
| Clearance | >= 0.2 mm, 0.25 mm next to the RF net |
| Via | exactly 0.3 mm drill / 0.6 mm pad |
| Annular ring | >= 0.15 mm |
| Copper to board edge | >= 1.0 mm (steel housing), the BT1 feet >= 0.5 mm |
| Mounting hole seats | no copper (pour, tracks, vias) within 4.55 mm of each hole centre on either side (rule areas) |
| Under the cell and its way out | no tracks or fill on F.Cu, vias only in the BT1 - pad (rule area); no GND fill under the holder walls |
| Hole to hole / hole to copper | >= 0.5 / 0.25 mm |
| Silk text | >= 1.0 mm high, >= 0.18 mm stroke; glyphs >= 0.15 mm from the edge and from every mask opening on the same side |

## Checks

`probe.py check` runs KiCad's ERC and DRC (custom rules, schematic parity, all track errors) and the extra checks in
`tools/probe.py`: the RF line (width, gaps, reference plane, fence, length, vias), silk text, the U1 footprint against
the drawing and Ebyte's library, no via in the U1 courtyard, iron access and tall parts around U1 (every JLCPCB part
1.5 mm or taller must be listed), JLCPCB parts on the front, SMD, with paste (and no paste elsewhere), and for the round
board: courtyards inside the outline (`inside_outline`), the connectors outside the central circle and in from the edge
(`outer_ring`), room for the mated plugs (`plug_keepout`), the cell's way out free of parts and screw heads, its front at
the edge and no F.Cu copper under it or along its way out (`battery_slot`, `cell_keepout`), and the stack height.

Last result (KiCad 10.0.8 native on Windows, 2026-11-15): ERC 0; DRC 0 violations, 0 unconnected items, 0 schematic
parity issues; extra checks 0 violations. Closest margins: the DF13 finger room J3-J4 0.04 mm, the H2 / H1 courtyards to
the cell's way out 0.12 / 0.13 mm, the MCX plug circle to the C4 / H2 courtyards 0.93 / 1.01 mm, U1 courtyard 0.05 mm
inside the outline.

## Ordering (JLCPCB)

### PCB

Upload `fab/probe-jlcpcb.zip` (Gerbers, drill files, top paste layer): 2 layers, 49 x 49 mm (round), FR4 1.6 mm, 1 oz,
**ENIG**, any mask colour with white silk, "Remove order number" if offered. The two 4.3 mm mounting holes are
non-plated (`probe-NPTH.drl`).

### Assembly (PCBA)

- **Economic PCBA, top side**, 2-50 boards of a 5-board order. Upload `fab/probe-jlc-bom.csv` and
  `fab/probe-jlc-cpl.csv`: thirteen parts in eleven lines (BT1, C1-C4, D1, D2, J1, J3, J4, Q1, R1, R2). **U1 is not in the
  files** (you solder it), J2 and JP1 are copper only. Economic PCBA accepts boards from 10 x 10 mm without edge rails.
- **Order remarks:** "No solder paste on BT1 pad 2 (the round pad under the cell): it is the battery contact." Buy
  **parts placement confirmation** ($0.45): J1, J3, J4 and D1 sit at non-right angles.
- **Cost estimate** (JLCPCB fees and part prices read live on 2026-11-14; the bare-board price is an estimate; shipping
  and tax extra): setup $8.18, stencil $1.53, four Extended parts (BT1, J1, the DF13, C4) x $3.07 = $12.28 (Basic parts
  and the Preferred D1/D2 have no loading fee), about $0.0016 per joint, parts with JLCPCB's attrition $6.6 (2 boards)
  to $19 (10 boards) plus C4 at about $1.9 each (LCSC, 2026-11-15); ENIG board about $14-16. Totals: **about $47 for 5
  PCBs with 2 assembled, $57 with 5 assembled, $77 for 10/10**, plus the E70 modules (about $7.6 each on AliExpress;
  JLCPCB stocks them for Standard PCBA only).
- **Placement preview:** the CPL rotation is KiCad's rotation plus `spec.json` "jlc_rotation":

  | Footprint | Offset | Check in the preview |
  |---|---|---|
  | SOT-23 (Q1) | +180 | the single pin (drain) towards the BAT+ track |
  | 0603, 1206, SOD-882 | 0 | two-terminal parts; H5VL10B is bidirectional |
  | CR2477 holder (BT1) | 0 | converted from the EasyEDA footprint in the same orientation: the open heart-shaped side towards the board edge (the cell's way out), the stop tab towards the centre |
  | DF13 (J3, J4) | 0 | same orientation as EasyEDA: pin 1 at the silk dot |
  | MCX (J1) | 0 | symmetric |
  | Tantalum 7343 (C4) | +180 | KiCad has pad 1 (+) on the left, the EasyEDA footprint on the right: the band (anode, +) towards JP1 / VDD |

  Fix any wrong rotation in the preview and correct `jlc_rotation` for the next order. Positions are absolute (the
  Gerber origin), in mm.

## Hand assembly

1. Check the JLCPCB board: BT1 open side towards the edge, J3/J4 pin 1 at the dots, Q1, C4 with its band (+) towards
   JP1, no short between VDD and GND (J2 VDD to GND).
2. **U1:** flux the pads, place the module by the silk corners with the pin 1 chamfer at its pin 1 dot, tack two
   opposite corner pads, then solder all 20 castellations from outside with a fine chisel or conical tip in the 1 mm
   strip. Every row has room for the iron (see [U1](#u1-footprint-and-hand-soldering-access)); for pad 6 (RF) come in
   along the row rather than straight from J1's side. The NC pads hold the module. Check for bridges with a loupe.
3. Program the module (below).
4. Plug the DF13 cables into J3 (SW) and J4 (LED), the antenna into J1.
5. Slide the cell in, **+ up** (never upside down: the holder shorts a reversed cell), from the board edge into BT1
   until it stops, then close the housing window with its insulating stop.

## Programming

J2 is six pads on the back behind U1, every pad labelled. Seen from the back with the board's top edge up:

| Row | Left | Middle | Right |
|---|---|---|---|
| A (towards the top edge) | TXD (5) | GND (6) | VDD (1, square) |
| B | TMS (4) | TCK (3) | RST (2) |

| J2 | Signal | U1 pad | XDS110 (TI 10-pin ARM / cJTAG) |
|---|---|---|---|
| VDD | VDD (supply / VTref) | 1 VCC | pin 1 VTref (LaunchPad: 3V3) |
| RST | RESET_N | 3 | pin 10 nRESET |
| TCK | TCKC | 4 | pin 4 TCK |
| TMS | TMSC | 5 | pin 2 TMS |
| TXD | DIO3, debug UART out | 12 | backchannel UART RX |
| GND | GND | 2, 7, 16 | pin 3, 5 or 9 |

- Press a 2 x 3, 2.54 mm pogo-pin jig on the pads from the back (the two mounting holes can locate it), or solder thin
  wires. Program the board before it goes into the housing: J2 lies over the housing post.
- **Take the cell out of BT1** before connecting a CC13xx LaunchPad XDS110 (fixed 3.3 V I/O): power the board from its
  3V3 through VDD. Q1 conducts both ways, so 3.3 V on VDD with the cell in would charge it. Details and tools:
  [firmware README](../../firmware/probe_cc1310/README.md#programming-cjtag).
- The first cJTAG programming erases the module's factory UART firmware.

## Files

| Path | Content |
|---|---|
| `netlist.json` | parts (values, footprints, assembly, sourcing, JLC class and stock), bought items, nets, no-connects, net classes, schematic texts and positions |
| `spec.json` | outline and what limits it, rules, JLC rotation table, placement (incl. the board-only mounting holes), routes, vias, keepouts, zones, stitching, silk text, check settings |
| `probe.kicad_pro`, `.kicad_pcb`, `.kicad_dru`, `.kicad_sch`, `Probe.kicad_sym`, `fp-lib-table`, `sym-lib-table` | KiCad project (generated) |
| `Probe.pretty`, `Probe.3dshapes` | own footprints (`easyeda_fp.py`) with their STEP models, box models (`probe.py build`) |
| `fab/` | Gerbers (X2: copper, F/B paste, mask, silk, outline), Excellon PTH/NPTH with maps, job file, `probe-jlcpcb.zip`, `probe-jlc-bom.csv` and `probe-jlc-cpl.csv` |
| `print/` | `probe-print-1to1.pdf` (front, mirrored back, 50 mm calibration bars), `probe-schematic.pdf` |
| `preview/` | 3D top/bottom (`kicad-cli pcb render`); 2D layer plots only when Ghostscript is available (not committed) |
| `3d/` | `probe.step` (board body and every part, for mechanical CAD), `probe.glb` (with copper, mask and silk, for a viewer) |
| `bom.csv`, `bom.md` | BOM in sections: assembled by JLCPCB, soldered by hand, PCB features, bought items (cables, cell, antenna) |
| `check/` | ERC, DRC, extra checks, geometry and schematic netlist from the last `probe.py check` |
| `tools/` | `probe.py` (pipeline), `board_tasks.py` (runs in KiCad's Python), `schematic.py`, `easyeda_fp.py`, `jlc_db.py`, `fetch_parts.sh` |
| `sources/parts/` | EasyEDA/LCSC data of the parts the footprints are built from: C5333979 (E70, with Ebyte's manual and PcbLib), C2979175 (BT1), C116899 (DF13), C7542041 (MCX); `index.tsv` lists the fetched parts |

## Build and check

From the repository root, with KiCad 10 native or in a container (`hardware/pcb/tools/kicad.py`). On Windows with
KiCad 10 installed, KiCad's own Python has everything (pcbnew, pypdf, reportlab, Pillow):

    $env:PATH = "C:\Program Files\KiCad\10.0\bin;" + $env:PATH; $env:KICAD_RUNNER = "native"
    & "C:\Program Files\KiCad\10.0\bin\python.exe" -s hardware/probe_cc1310/tools/probe.py footprints
    & "C:\Program Files\KiCad\10.0\bin\python.exe" -s hardware/probe_cc1310/tools/probe.py all

Elsewhere:

    KICAD_RUNNER=container python3 -s hardware/probe_cc1310/tools/probe.py footprints   # Probe.pretty (needs sources/parts)
    KICAD_RUNNER=container python3 -s hardware/probe_cc1310/tools/probe.py all          # sch, build, check, export, render, bom

or step by step: `sch`, `build`, `check`, `export`, `render`, `bom`. The build is reproducible (seeded KiCad UUIDs,
name-based schematic UUIDs, fixed dates in Gerbers, PDFs and the zip, `--quality basic` 3D renders); on Windows the text
files come out with CRLF line endings, which git normalises (`.gitattributes`).

Parts database (offline, read-only): `tools/jlc_db.py --db PATH/jlcpcb-components.sqlite3 check`; live LCSC data:
`tools/fetch_parts.sh bom` (needs bash and internet).

## VERIFY (not proven yet)

- [ ] JLCPCB placement preview: BT1 (open side towards the edge), J3/J4 pin 1, J1, Q1 (+180), D1/D2, C4 (+180, band
      towards JP1).
- [ ] Stock before ordering (J1 C7542041: 1715 on 2026-11-14; DF13 C116899: 2168; BT1 C2979175: 4663; C4 C106188:
      4344 on 2026-11-15).
- [ ] VDD during a touch (5-frame TRIGGERED burst) with a cold or part-used CR2477, and C4's leakage in SNIFF (JP1).
- [ ] The cart does not add edge rails (Economic PCBA should not need them; U1's courtyard is 0.05 mm from the edge).
- [ ] U1 hand soldering on the first board: every castellation reachable, no bridges.
- [ ] BT1: the cell slides in and out through the housing window and stays put under tool-change shocks with the wall
      as its front stop; contact on the - pad (ENIG).
- [ ] The M4 screws into the housing post (wall round the threads), the heads clear of BT1 and U1; the printed pad under
      the board (nothing steel touches the J2 pads or the BAT+ link).
- [ ] The cell's front stop in the housing window is insulating; nothing conductive touches the cell can or the BT1
      retainer (+), its top included; the antenna cable passes the steel through an insulated feed-through.
- [ ] Reversed cell: with a spent cell inserted upside down, the holder shorts it and the board stays unpowered (VBAT 0).
- [ ] DF13 cables mate and latch; the right-angle MCX plug fits with its cable turned to a free side.
- [ ] RF line: return loss at 434 MHz through J1 with a NanoVNA (expected better than about 30 dB for the line; the
      module's port dominates once U1 is fitted).
- [ ] E70 module details the manual does not give: RF front-end mode, DC/DC inductor (firmware defaults: differential
      with external bias, LDO).
- [ ] Sleep current (cut JP1, ammeter across it) and TX droop on VDD with a cold or part-used CR2477.
