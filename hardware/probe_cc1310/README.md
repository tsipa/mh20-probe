# MH probe radio board (P2)

Radio board for the MH probe: an Ebyte **E70-433MT14S** module (TI CC1310, 433 MHz), an MCX antenna jack, a
**JST GH** 4-pin socket for the probe (LED and contact switch) and a **JST GH** 2-pin socket for the CR2477 cell,
which sits in its own holder in the probe body. cJTAG and the debug UART are on six pads on the back, at the top
edge, for a 2 x 3 pogo clamp.

JLCPCB assembles all small parts on the front (one-sided, Economic PCBA). The user solders U1 (the module) and J1
(the MCX jack) by hand afterwards: JLCPCB stocks the E70 for Standard PCBA only, and J1 is a through-hole part.

| Front | Back |
|---|---|
| ![front](preview/probe-3d-top.png) | ![back](preview/probe-3d-bottom.png) |

The 3D views show the E70 and MCX STEP models and plain boxes for the other parts (the KiCad container image has
no 3D library). Layer plots: [front](preview/probe-2d-front.png), [back](preview/probe-2d-back.png) (mirrored, as
seen from the back). Lay the parts on `print/probe-print-1to1.pdf` before ordering.

## Board

**20.3 x 21.8 mm**, 2 layers, FR4 1.6 mm, 1 oz copper, 0.3 mm corner radius, no mounting holes (glue or pot it).
Coordinates below are mm from the U1 centre, x right, y down, seen from the front.

| Dimension | Limited by |
|---|---|
| Width 20.3 | J3 (6.4 mm courtyard) + J1 (7.9 mm) + J4 (6.4 mm) side by side along the bottom edge; the courtyards touch |
| Left edge | J3 fixing tabs 0.3 mm from the edge (J3 lies on its side, mating face outward) |
| Right edge | J4 fixing tabs 0.3 mm from the edge; the TXD track past the tips of U1 pads 13-15 |
| Height 21.8 | U1 with its pad rows and iron access strips (14 mm) above J1 (7.9 mm) |
| Top edge | the DIO1 track past the tip of U1 pad 20, the C3 and R2 pads (all 0.33 mm from the edge); the J2 labels between the pads and the edge (glyphs 0.157 mm from the pads, 0.163 mm from the edge) |
| Bottom edge | J1 legs 0.3 mm from the edge; J1's courtyard just clears the U1 iron access strip above it |

| Side | Content |
|---|---|
| Front | U1 (user), J1 (user), J3, J4, Q1, C1-C3, R1, R2, D1, D2 (JLCPCB), JP1 (copper), ground pour |
| Back | J2 programming pads (copper), the B.Cu part of the RF line (under J1), ground pour, labels PROBE, BAT, MH PROBE P2 |

Placement: U1 at the top right with the iron access strips free; the connectors in one row along the bottom
edge: J3 facing left, J1 (vertical MCX) in the middle, J4 facing right, so the probe cable, the battery cable
and the antenna never cross. The small parts are in the column left of U1: C1 (100 uF 1206, upright) in the
top-left corner; beside it along the top R2 (on DIO1, at the edge), R1 (between DIO0 and CONTACT, below R2) and C3
(on the DIO0 line from U1 pad 20, next to U1's top-left corner); C2 below R1 at U1 pad 1 (VCC); JP1 and Q1 below
C1; D2 above J3's signal pins; D1 to its right, at U1's bottom-left corner above J1's top-left leg. Every JLCPCB
part keeps its pads at least 1.0 mm and its courtyard at least 0.75 mm from the exposed part of every U1 pad, also
at the module corners (`iron_access` check; pad distances are measured to the pad bounding boxes, so they are lower
bounds): C3 1.08 / 0.83 mm, D1 1.12 / 0.87 mm, C2 1.38 / 1.12 mm, R1 1.61 / 1.26 mm, the rest further. DIO1 leaves U1 pad 19 along the top edge and crosses to R2
on the back (two vias), so the top-left corner of U1 stays free. The CONTACT and LED lines run down the left on
the back. The RF line changes to the back through a via just above J1 (see [RF line](#rf-line-u1-ant---j1)).

## Pin assignment

Same as `firmware/probe_cc1310/board/board.h` and `docs/probe-link.md`:

| Function | CC1310 | E70 pad | Board |
|---|---|---|---|
| CONTACT (input, active low) | DIO0 | 20 (M0) | J3 pin 4 through D1 (ESD) and R1 1 kohm, C3 1 nF at the DIO |
| LED (output, high = on) | DIO1 | 19 (M1) | R2 330 ohm to J3 pin 1, D2 (ESD) at J3 pin 1 |
| Debug UART TX | DIO3 | 12 (TXD) | J2 TXD |
| cJTAG TMSC / TCKC | TMS / TCK | 5 / 4 | J2 TMS / TCK |
| nRESET | RESET_N | 3 | J2 RST |
| RF | ANT | 6 | J1 centre pin (50 ohm line) |
| VCC / GND | - | 1 / 2, 7, 16 | VDD / ground pour |
| Not connected | - | 8-11, 13-15, 17, 18 | free pads (solder them for strength) |

## Circuit

- **Power:** J4 pin 1 (BAT+) -> Q1 AO3401A drain; source -> VBAT -> JP1 (bridged solder jumper) -> VDD; gate
  to GND (SOT-23 pin 1 G, 2 S, 3 D). With the cell the right way round the body diode conducts first and the
  gate (at -3 V to the source) turns the FET on; reversed, it stays off. C1 100 uF (1206, about 45 uF effective
  at 3 V DC bias) is low-impedance bulk for the radio start-up and fast load steps. It does not carry a TX frame:
  with a 20 ohm cell its time constant is about 1 ms (20 ohm x 45 uF), so during a 3.5 ms frame VDD sags by the TX
  current x the cell resistance, about 0.4 V at 20 mA (10 dBm) and 0.64 V at 32 mA (14 dBm). C2 100 nF at U1
  pad 1. Cut JP1 to measure the current (solder it closed afterwards).
- **CONTACT:** J3 pin 4 -> D1 (H5VL10B, 5 V bidirectional ESD to GND) -> R1 1 kohm -> DIO0 (pad 20), C3 1 nF
  from DIO0 to GND (1 us filter). The switch closes to GND (J3 pins 2/3).
- **LED:** DIO1 (pad 19) -> R2 330 ohm -> J3 pin 1 (LED anode), D2 at J3 pin 1; LED cathode to J3 pin 2/3.
- **J2:** VDD, RST, TCK, TMS, TXD, GND, see [Programming](#programming).

## Connectors

### J3, probe: JST GH 4-pin, SM04B-GHS-TB (C189895)

| Pin | Signal |
|---|---|
| 1 | LED (anode) |
| 2 | GND |
| 3 | GND |
| 4 | CONTACT (switch to GND) |

Right-angle SMD socket, mating face at the **left** board edge (0.55 mm inside it). Pin 1 is the top pin (nearest
U1), marked by the footprint's silk tick and a "1". Alternates, GH-compatible but not JST: A1257WR-S-4P (CJT,
C225127), XY-SM04B-GHS-TB (C51940118), X1251WRS-04HF-LPSW (XKB, C388709, 4.85 mm deep). Check the land pattern in
the JLCPCB preview, and **try the fit with your GH cable before ordering a batch** (plug in, latch, unplug). J3 had
only 103 in stock at JLCPCB on 2026-11-12.

### J4, battery: JST GH 2-pin, SM02B-GHS-TB (C189893)

| Pin | Signal | Silk |
|---|---|---|
| 1 | BAT+ | "+" (next to the lower pin) |
| 2 | BAT- (GND) | "-" (next to the upper pin) |

Mating face at the **right** board edge, label "BAT" above it (and on the back). Alternates: A1257WR-S-2P
(CJT, C225125), X1251WRS-02HF-LPSW (XKB, C388707); as for J3, **try the fit with your GH cable before ordering a
batch**. J4 C189893 was not checked live (33822 in the offline database snapshot): check the stock, and that
JLCPCB offers it for Economic PCBA, on the order page.

### Cables

- J3 and J4 take **JST GH 1.25 mm** housings (GHR-04V-S / GHR-02V-S with SSHL-002T-P0.2 contacts) or ready-made
  "JST GH 1.25mm" cables. Molex PicoBlade / MX1.25 and JST SH 1.0 mm plugs do **not** mate, although many listings
  call all three "1.25 mm" or "JST 1.25".
- **Pin 1 and latch:** housing pin 1 goes to the board's pin 1 (J3: the silk "1" and tick at the top pin; J4: the
  "+" mark). The GH plug latches: its latch is on the top of the housing (away from the board). Press the latch to
  unplug; never pull on the wires.
- **Strain relief:** glue or tie both cables to the probe body close to the board, so that a pull on a cable does
  not load the SMD solder joints and fixing tabs of J3/J4.
- **Battery cable polarity:** the wire in housing pin 1 (at the "+" mark when plugged in) goes to the cell +.
  Ready-made cables use random colours: find pin 1 on the housing and mark the wire before soldering the holder.
  Before the first plug-in, **check with a meter** at the plug, with the cell in the holder: pin 1 (+) must read
  about +3 V against pin 2. Q1 protects the board from a reversed cell, but the board does not run then.

### J1, antenna: MCX-KE vertical jack, HJ-MCX009 (C2904906)

Through hole, soldered by the user after U1. The probe body needs room for the plug above it (about 5.5 mm jack
plus the plug).

| Item | HJ-MCX009 (C2904906) drawing | Other candidates (drawings) | EasyEDA ANT-TH_L6.0-W6.0_MCX-KE | Footprint |
|---|---|---|---|---|
| Body | SQ6.00, 8.4 high incl. 2.8 legs | KH-MCX-KE-Z, SAMZO MCX-KE-096, HC-MCX-KE-9H, MCX-KE-7: 6 x 6 | 6 x 6 | fab 6 x 6, courtyard ±3.94 |
| Legs | 4 x SQ0.9 at the corners, flush with the body: centres 5.1 mm apart | SAMZO 0.95 mm square on 5.05; MCX-KE-7 on 5.2 ± 0.05 (maker recommends Ø1.3 holes, so legs up to about 0.9 mm) | 4 holes on 5.08 | pad 2 = 4 legs on 5.08, Ø2.3 pads, 1.7 drill |
| Centre pin | Ø1.0 | 0.5-1.0 | Ø2.0 pad, 1.3 drill | pad 1, Ø2.0 pad, 1.3 drill (as EasyEDA) |

The leg holes are 1.7 mm (0.3 mm ring on the 2.3 mm pad), 1.62 mm in the worst case with JLCPCB's -0.08 mm
plating tolerance. Clearance between the leg corner and the wall of a worst-case hole: HJ-MCX009 (0.9 mm square on
5.1 mm) 0.16 mm, SAMZO MCX-KE-096 (0.95 mm on 5.05 mm) 0.12 mm, MCX-KE-7 (0.9 mm legs) 0.09 mm on 5.2 mm and
0.05 mm on its 5.25 mm worst case. The leg tails on the back are 14.4 mm from the J2 edge (outside any pogo clamp)
and 8.8 mm from the J2 pads; trim them flush.

## U1 footprint and hand-soldering access

Footprint `Probe:E70-433MT14S` (generated by `tools/easyeda_fp.py` from `sources/parts/C5333979`):

- Pad positions and numbering from the drawing in the Ebyte user manual (section 3.4, `datasheet.pdf` page 18):
  10.0 x 10.0 mm, 20 castellations at 1.27 mm, pad 1 top left, counted anticlockwise (1-5 left side downward,
  6-10 bottom, 11-15 right side upward, 16-20 top from the right). `probe.py check` compares the generated pads,
  the drawing and Ebyte's own Altium footprint (`ebyte-E70-433MT14S.PcbLib`): all 20 pads on the same side and
  within 0.06 mm along the edge. The JLCEDA/EasyEDA official footprint (WIRELM-SMD_20P-L10.0-W10.0-P1.27-TL) agrees.
- **No bottom pad**: the module has only the 20 castellations (drawing, EasyEDA data and PcbLib agree). The top
  ground pour runs under the module (solder mask covered); there are no vias under it.
- Pads 0.8 mm wide, from 0.8 mm inside to **1.0 mm outside** the module edge (EasyEDA 0.9 x 1.5 mm, 0.7 mm outside;
  Ebyte 0.8 x 1.5 mm, 0.75 mm outside), **no paste** (JLCPCB does not place U1).
- **Iron access strip:** the courtyard covers the module outline + 0.25 mm and, across each pad row, the pad ends
  + 1.0 mm (a cross). KiCad's courtyard check therefore keeps every JLCPCB part out of the strips, and `probe.py
  check` rejects any via in the U1 courtyard (`via_in_u1_keepout`). The cross leaves the module corners open, so
  `iron_access` also measures every JLCPCB part against the exposed part of every U1 pad (outside the module
  body): pads >= 1.0 mm, courtyard >= 0.75 mm (closest: C3 1.08 / 0.83, D1 1.12 / 0.87). Tall JLCPCB parts are kept
  2 mm or more from the U1 pads (`tall_part_near_u1`): C1 (1.6 mm high) 5.15 mm, J3 (4.25 mm) 3.76 mm, J4
  (4.25 mm) 2.25 mm, the last one below the NC pads 8-10.
- **Silk:** an L at each corner 0.25 mm outside the module and a chamfer at the pin 1 corner (top left), so the
  outline and the pin 1 mark stay visible with the module fitted.

## Other footprints

| Ref | Footprint | Source |
|---|---|---|
| J1 | `Probe:MCX_KE_Vertical_6x6mm` | EasyEDA ANT-TH_L6.0-W6.0_MCX-KE, leg holes enlarged from 1.5 to 1.7 mm (Ø2.2 to Ø2.3 pads); centre hole 1.3 mm as in EasyEDA (see J1) |
| J2 | `Probe:ProgPads_2x03_P2.54mm_Edge` | own: 2 x 3 SMD pads 1.6 mm at 2.54 mm, no paste, labels in the footprint (outer row 1.50 mm, inner row 1.64 mm beyond the pad centres: every glyph >= 0.15 mm from the pads and the edge) |
| J3, J4 | `Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal`, `..._SM02B-GHS-TB_1x02-1MP_...` | KiCad library |
| Q1 | `Package_TO_SOT_SMD:SOT-23` | KiCad library |
| C1 | `Capacitor_SMD:C_1206_3216Metric` | KiCad library |
| C2, C3, R1, R2 | `Capacitor_SMD:C_0603_1608Metric`, `Resistor_SMD:R_0603_1608Metric` | KiCad library |
| D1, D2 | `Diode_SMD:D_SOD-882` (= DFN1006-2L) | KiCad library |
| JP1 | `Probe:SolderJumper-2_P1.3mm_Bridged_Pad1.0x1.5mm` | own: two 1.0 x 1.5 mm pads 0.3 mm apart, bridged by a 0.4 mm copper link under the mask (net tie), no paste. Same size as KiCad's `Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm`, but that one's 3D render changed from run to run |

The JLCPCB parts use the normal (not HandSolder) footprints.

## RF line (U1 ANT -> J1)

Grounded coplanar waveguide: 1.1 mm wide, 0.25 mm gap to the ground pour of its own layer on both sides (`rf_gap`;
on the U1 side of the 45 degree jog and the first 0.3 mm below it, 1.45 mm from pad 6, the pour follows the pad's
own clearance and the gap is 0.30-0.47 mm: locally up to about 59 ohm over 0.004 wavelength, a reflection below
-45 dB), solid ground on
the other layer under it (`rf_reference`), 6.24 mm from U1 pad 6 to the J1 centre pin in two parts joined by one
via (`rf_length`):

- **F.Cu, 2.59 mm:** from pad 6 a 45 degree jog to the left to x = -3.35 (J1's centre line), then straight down
  to the via at (-3.35, 7.35). Reference plane: the back ground pour.
- **Via:** 0.3 mm drill / 0.6 mm pad (the board's only via size), just below the corner of the U1 courtyard
  (iron access strip; via pad 0.08 mm outside it); the via pad is 0.35 mm and the end of the F.Cu track 0.1 mm
  outside J1's body outline (6 x 6 mm, J1 F.Fab).
- **B.Cu, 3.65 mm:** from the via straight down to the J1 centre-pin pad, on the back under J1. Reference plane:
  the front ground pour between the J1 legs, with J1's grounded base on top of it. 0.84 mm from the J1 leg pads;
  the nearest other back-side items are the MH PROBE P2 label (1.7 mm) and the BAT+ track (3.2 mm).

**Why the layer change:** J1's metal base (6 x 6 mm, grounded through its legs) sits on the front solder mask.
With the whole line on F.Cu (the first P2 layout), the last 2 mm before the centre pin ran under the base with only
the mask (about 20 um) between them: an estimated 1-3.5 pF shunt at the jack, return loss 12.5-25 dB at 434 MHz.
On B.Cu the line has the 1.53 mm board between it and the base, as the F.Cu part has to the back pour, so it keeps
its impedance. `rf_under_body` rejects any RF copper on F.Cu under the J1 body (apart from the centre-pin pad).
Two ground vias next to the RF via, (-4.6, 7.55) and (-2.05, 7.5), 1.27 and 1.31 mm from it, carry the return
current from the back pour (reference of the F.Cu part) to the front pour (reference of the B.Cu part).

Formula: conductor-backed CPW, quasi-static conformal mapping (Wadell, "Transmission Line Design Handbook"):

    k  = W / (W + 2G)                      k3 = tanh(pi W / 4h) / tanh(pi (W + 2G) / 4h)
    q  = K(k') K(k3) / (K(k) K(k3'))       eeff = (1 + er q) / (1 + q)
    Z0 = 60 pi / sqrt(eeff) / (K(k)/K(k') + K(k3)/K(k3'))

h = 1.53 mm (dielectric of a 1.6 mm 2-layer board), er 4.2-4.8, t = 35 um; the same for both parts (the B.Cu
cross-section is the F.Cu one upside down: line and coplanar ground on B.Cu, ground plane on F.Cu):

| W / G (mm) | er 4.2 | er 4.5 | er 4.8 |
|---|---|---|---|
| 1.1 / 0.25 (used) | 56.4 ohm | 54.8 ohm | 53.3 ohm |
| 1.0 / 0.25 | 58.3 | 56.6 | 55.1 |
| 1.2 / 0.25 | 54.7 | 53.2 | 51.7 |

With the copper thickness correction (Gupta) the line is 47.5 ohm at er 4.5, so 47.5-55 ohm. Return loss at
434 MHz, lumped-element estimate (not measured): the line alone (6.24 mm, 0.015 wavelength) better than 40 dB;
with the via (1.0-1.5 nH, its pad capacitance 0-0.3 pF) and up to 0.9 nH more for the path up the J1 centre pin
through the board, 22.5-36 dB (worst case: 55 ohm, 1.5 nH + 0.9 nH, no pad capacitance). The all-F.Cu route
estimates 12.5-25 dB for 1-3.5 pF under the base (28-32 dB only if the base stood off the mask and the shunt were
0.5 pF). Measure it before relying on it (VERIFY).

Fence vias: 5 ground vias within 1.6 mm of the line (`rf_fence`: at least 5 in total and 2 next to each layer's
part): (-4.65, 6.4) beside the F.Cu part, the two at the RF via, and (-4.65, 9.81), (-2.05, 9.81) between the J1
legs and the centre pin beside the B.Cu part. That is all there is room for: vias are not allowed in the U1 iron
access strip at pads 6/7, and the J1 legs and centre pin need their hole-to-hole and RF clearances. U1 pad 7 (GND)
runs beside the line at the pad and the four J1 ground legs surround the launch.

## Rules (JLCPCB 2-layer standard, with margin)

`probe.kicad_dru` and `probe.kicad_pro` (written by `tools/probe.py` from `spec.json`):

| Rule | Value |
|---|---|
| Track width | >= 0.2 mm (signals 0.25, power 0.4, RF 1.1) |
| Clearance | >= 0.2 mm, 0.25 mm next to the RF net |
| Via | exactly 0.3 mm drill / 0.6 mm pad |
| Annular ring | >= 0.15 mm |
| Copper to board edge | >= 0.3 mm |
| Hole to hole | >= 0.5 mm |
| Hole to copper | >= 0.25 mm |
| Silk text | >= 1.0 mm high, >= 0.18 mm stroke (KiCad rule); the stroked glyphs (KiCad's text shape, not the text box) >= 0.15 mm from the board edge (`silk_text_edge`, and KiCad's silk clearance 0.15 mm, which also covers the silk lines) and >= 0.15 mm from every solder mask opening on the same side, pad shape plus its mask expansion (`silk_text_pad`). KiCad's DRC flags silk over a mask opening (`silk_over_copper`, also for a footprint's own pads) but applies no margin to it: tried with a 0.2 mm silk clearance, it flagged the J2 labels against the edge (0.163 mm) and not against their pads (0.157 mm) |

## Ordering (JLCPCB)

### PCB

Upload `fab/probe-jlcpcb.zip` (Gerbers, drill files and the top paste layer `probe-F_Paste.gtp`, from which
JLCPCB cuts the assembly stencil; it has openings only on the ten JLCPCB parts, none on U1, J1, J2 or JP1;
`probe-B_Paste.gbp` is empty): 2 layers, 20.3 x 21.8 mm, FR4 1.6 mm, 1 oz, HASL (lead-free) or ENIG, any mask
colour with white silk. The board has no order-number placeholder: choose "Remove
order number" if JLCPCB offers it, otherwise it prints the number where it finds room.

### Assembly (PCBA)

- **Economic PCBA, top side.** Upload `fab/probe-jlc-bom.csv` (Comment, Designator, Footprint, LCSC Part #) and
  `fab/probe-jlc-cpl.csv` (Designator, Mid X, Mid Y, Layer, Rotation). They contain exactly the ten JLCPCB parts:
  C1-C3, D1, D2, J3, J4, Q1, R1, R2. **U1 and J1 are not in the files** (do not place; the user solders them),
  J2 and JP1 are copper only.
- **Fees (JLCPCB prices read on 2026-11-12):** 9 BOM lines. Basic (Q1, C1, C2, C3, R1, R2) and Preferred (D1/D2)
  parts have no loading fee in Economic PCBA; J3 and J4 are Extended: 2 x $3.07 loading fee. U1 (C5333979) is
  "Standard PCBA only" at JLCPCB. Standard PCBA for the whole board would cost about $35 more per order: assembly
  $25.56 instead of $8.18, stencil $8.21 instead of $1.53, a $1.53 loading fee for every unique part (Basic too),
  and edge rails or a panel for boards under 70 x 70 mm. That is why U1 is left out and soldered by hand.
- **J3/J4 alternates:** if C189895 (103 in stock on 2026-11-12) or C189893 has run out, replace the LCSC number
  in `fab/probe-jlc-bom.csv` with an alternate from the BOM (CJT A1257WR-S-4P C225127 / A1257WR-S-2P C225125, XY,
  XKB): same footprint, same $3.07 fee, but try the fit with your GH cable before ordering a batch.
- **Board size and edge rails:** JLCPCB has a minimum board size for assembly and may require edge rails or a
  panel for a 20.3 x 21.8 mm board; the limit could not be checked offline (VERIFY). If the order page asks for
  it, choose JLCPCB's edge rails (or "panel by JLCPCB") with **tab routing (stamp holes / mouse bites), not
  V-cut**: copper is 0.3 mm from the edges (the J3/J4 fixing tabs, J1, C1, the DIO1 track), too close for a
  V-cut.
  - **Prefer rails on the left and right edges.** Their break lines run parallel to the long axis of C1 (the
    100 uF 1206 in the top-left corner, 0.3 mm from the left and 0.45 mm from the top edge). A break line across
    a large MLCC can crack it, and a cracked C1 shorts VDD to GND across the cell. Left/right rails also keep the
    top edge (where the J2 pogo clamp registers) free of nubs; the J3/J4 plugs are not fitted during assembly.
  - Ask in the order remark for the tabs only where there is no copper near the edge, in mm from the
    **top-left corner, seen from the front**: left edge 6.8-12.3 mm down (between JP1 and the J3 fixing tab; pads,
    tracks and vias there are 0.5 mm or more from the edge, the ground pour 0.3 mm as everywhere), right edge
    9.8-14.8 mm down (between U1 pad 11 and the J4 fixing tab). No tab along C1 (left edge 0-5 mm down), the J3/J4 mating faces, or the TXD track (right edge 0-8.5 mm).
  - If JLCPCB uses top and bottom rails instead: bottom-edge tabs only 3.0-6.5, 8.8-11.5 or 13.8-17.3 mm from
    the left edge (between the J3 tab, the J1 legs and the J4 tab), top-edge tabs only 12.7-20.0 mm from the left
    edge (above U1 pads 16-18, a GND via and the TXD via; pads, tracks and vias there are 0.5 mm or more from the
    edge; left of 12.4 mm the DIO1 track and the C3/R2 pads are 0.33 mm from it), and no tab
    within 3 mm of the top-left corner (C1). File or sand the top-edge nubs flush before using the J2 pogo clamp:
    it registers on that edge.
  - After depaneling, look at C1 (cracks at the terminations) and measure VDD to GND (J2 VDD to GND): no short.
- **Confirm the placement:** select JLCPCB's parts-placement confirmation option if the order page offers it (they
  send the placement for approval before production): the J3/J4 rotation offset below is not verified.
- **Check the JLCPCB placement preview** before paying. The CPL rotation is KiCad's rotation plus the offset in
  `spec.json` "jlc_rotation":

  | Footprint | Offset | Why |
  |---|---|---|
  | SOT-23 (Q1) | +180 | JLCPCB/EasyEDA SOT-23 zero orientation has pin 1 at the bottom; the usual correction |
  | 0603, 1206 (C1-C3, R1, R2) | 0 | two-terminal chips, same zero orientation |
  | SOD-882 (D1, D2) | 0 | same; H5VL10B is bidirectional, so a 180 degree error is harmless |
  | JST GH SM04B / SM02B (J3, J4) | +180 | EasyEDA GH right-angle footprints have the pins at the opposite side to KiCad's; **not verified** |

  In the preview: J3 and J4 must have their 4/2 signal pins on the pads nearest the board centre and the wide
  fixing tabs on the tab pads at the board edge (mating face outward); Q1's single pin (drain) points right,
  towards the BAT+ via. Fix any wrong rotation in the preview (JLCPCB lets you rotate parts there) and correct
  `jlc_rotation` for the next order.
- Positions are absolute (the same origin as the Gerbers), in mm.

## Assembly by the user

1. Check the JLCPCB-assembled board: J3/J4 orientation, D1/D2, Q1, C1 (no crack), no VDD-GND short.
2. **U1:** flux the pads, place the module by the silk corners with the pin 1 chamfer at its pin 1 dot, tack two
   opposite corner pads, then solder all 20 castellations from outside with the iron in the 1 mm strip (a fine
   chisel or conical tip). The NC pads have no function but hold the module. Check for bridges with a loupe.
3. **J1** after U1: legs through the holes, solder from the back, trim the leg tails flush. The centre pin is the
   RF joint: the line reaches it on the back, so give it a full, small fillet and no flux residue.
4. Program the module (below), then plug in the probe cable (J3) and, after the meter check of its polarity
   (see [Cables](#cables)), the battery cable (J4).

## Programming

J2 is six pads on the back at the **top edge**, every pad labelled. Seen from the back with the top edge up:

| Row | Left | Middle | Right |
|---|---|---|---|
| Outer (pad centres 2.3 mm from the edge) | TXD (5) | GND (6) | VDD (1, square) |
| Inner (4.84 mm from the edge) | TMS (4) | TCK (3) | RST (2) |

| J2 | Signal | U1 pad | XDS110 (TI 10-pin ARM / cJTAG) |
|---|---|---|---|
| VDD | VDD (supply / VTref) | 1 VCC | pin 1 VTref (LaunchPad: 3V3) |
| RST | RESET_N | 3 | pin 10 nRESET |
| TCK | TCKC | 4 | pin 4 TCK |
| TMS | TMSC | 5 | pin 2 TMS |
| TXD | DIO3, debug UART out | 12 | backchannel UART RX |
| GND | GND | 2, 7, 16 | pin 3, 5 or 9 |

- A 2 x 3, 2.54 mm pogo clamp grips the top edge; its pins land on the back pads and its other jaw rests on U1.
  Check that the clamp's pins reach 2.3 mm and 4.84 mm from the edge (VERIFY). Dupont wires soldered to the pads
  work too.
- **Unplug the battery from J4** before connecting a CC13xx LaunchPad XDS110 (fixed 3.3 V I/O): power the board
  from its 3V3 through VDD. Q1 conducts both ways, so 3.3 V on VDD with the cell plugged in would charge it.
  Details, tools and the standalone XDS110 case: [firmware README](../../firmware/probe_cc1310/README.md#programming-cjtag).
- The first cJTAG programming erases the module's factory UART firmware.

## Files

| Path | Content |
|---|---|
| `netlist.json` | parts (values, footprints, assembly, sourcing, JLC class and stock), bought items that are not board parts, nets, no-connects, net classes |
| `spec.json` | outline and what limits it, rules, JLC rotation table, placement, routes, vias, zones, stitching, silk text, extra check settings |
| `probe.kicad_pro`, `.kicad_pcb`, `.kicad_dru`, `.kicad_sch`, `Probe.kicad_sym`, `fp-lib-table`, `sym-lib-table` | KiCad project (generated) |
| `Probe.pretty`, `Probe.3dshapes` | U1, J1, J2, JP1 footprints and the STEP models (`easyeda_fp.py`), box models (`probe.py build`) |
| `fab/` | Gerbers (X2: copper, F/B paste, mask, silk, outline), Excellon PTH/NPTH with maps, job file, `probe-jlcpcb.zip` (upload: Gerbers and drill files), `probe-jlc-bom.csv` and `probe-jlc-cpl.csv` (assembly) |
| `print/` | `probe-print-1to1.pdf` (front, mirrored back, 50 mm calibration bars), `probe-schematic.pdf` |
| `preview/` | 3D top/bottom (`kicad-cli pcb render`), 2D front/back layer plots |
| `bom.csv`, `bom.md` | BOM in sections: assembled by JLCPCB, soldered by the user, PCB features, bought items (cables, crimp parts, cell, holder, antenna) |
| `check/` | ERC, DRC, extra checks, geometry and schematic netlist from the last `probe.py check` |
| `tools/` | `probe.py` (pipeline), `board_tasks.py` (runs in KiCad's Python), `schematic.py`, `easyeda_fp.py`, `jlc_db.py` (offline JLCPCB parts database), `fetch_parts.sh` (EasyEDA/LCSC downloads) |
| `sources/parts/` | EasyEDA/LCSC data of the two parts the footprints are built from: C5333979 (E70: component.json, STEP, the Ebyte manual as datasheet.pdf, Ebyte's PcbLib) and C2904906 (MCX jack); `index.tsv` lists every part `fetch_parts.sh` fetched. Other parts' data is not committed (`.gitignore`) |

## Build and check

From the repository root, KiCad 10 native or in a container (`hardware/pcb/tools/kicad.py`); export and render
need pypdf, reportlab and Pillow on the host Python (`PYTHONPATH` may point to a directory with them):

    KICAD_RUNNER=container python3 -s hardware/probe_cc1310/tools/probe.py footprints   # Probe.pretty (needs sources/parts)
    KICAD_RUNNER=container python3 -s hardware/probe_cc1310/tools/probe.py all          # sch, build, check, export, render, bom

or step by step: `sch`, `build`, `check`, `export`, `render`, `bom`. The build is reproducible: two runs of `all`
give byte-identical files (seeded KiCad UUIDs, name-based schematic UUIDs, fixed dates in Gerbers, PDFs and the
zip, `--quality basic` 3D renders). The zones are filled by the build and refilled by `kicad-cli pcb drc
--refill-zones --save-board`, so the saved fill follows the custom rules.

Last result (KiCad 10, 2026-11-13): ERC 0; DRC 0 violations, 0 unconnected items, 0 schematic parity issues (with
`--schematic-parity --all-track-errors`); extra checks 0 violations (incl. `iron_access`, `paste`, `silk_text_pad`,
`rf_under_body`); the export finds the front paste Gerber with 27 openings.

Parts database (offline, read-only, standard library only):

    python3 -I hardware/probe_cc1310/tools/jlc_db.py --db PATH/jlcpcb-components.sqlite3 check   # every LCSC number in bom.csv
    python3 -I hardware/probe_cc1310/tools/jlc_db.py --db PATH/jlcpcb-components.sqlite3 search --package 0603 100nF X7R

"NOT IN DB" means missing from the snapshot (incomplete; parts under 5 in stock are dropped): U1 C5333979 and J1
C2904906 are missing, check them on jlcpcb.com / lcsc.com. Live LCSC data (needs internet):

    hardware/probe_cc1310/tools/fetch_parts.sh bom    # every LCSC number in bom.csv, alternates and bought items too

## VERIFY (not proven yet)

- [ ] JLCPCB placement preview: J3/J4 rotation (+180 assumed), Q1 (+180), then D1/D2, C, R.
- [ ] JLCPCB minimum board size for Economic PCBA and whether edge rails are needed at 20.3 x 21.8 mm (tab routing,
      not V-cut, left/right rails, tab positions: see Ordering).
- [ ] J4 C189893 on the order page: in stock and offered for Economic PCBA (not Standard-only like U1); otherwise
      an alternate (try the fit with your GH cable first).
- [ ] Stock before ordering: `tools/jlc_db.py check` with a fresh database and `tools/fetch_parts.sh bom` (live LCSC
      data, including the cable, crimp and holder lines); then the JLCPCB order page. J3 C189895 had 103 in stock on 2026-11-12 (alternates listed);
      J4 C189893 was not checked live (33822 in the database snapshot). GHR-02V-S has no LCSC number in the
      database.
- [ ] U1 footprint and iron access on the first board: module outline within the silk corners, every
      castellation reachable, no bridges.
- [ ] J2 pogo clamp: pin positions 2.3 / 4.84 mm from the edge, the jaw on U1, contact on all six pads.
- [ ] J1: the bought MCX jack's legs fit the 1.7 mm holes on 5.08 mm and the centre pin the 1.3 mm hole.
- [ ] Battery cable polarity at J4 (pin 1 = BAT+, "+" mark) with a meter before the first power-up; Q1 should
      block a reversed cell (check with a current-limited supply).
- [ ] RF line and the layer change: return loss at 434 MHz through J1 with a NanoVNA (calculated 22.5-36 dB; the
      line 47.5-55 ohm with JLCPCB's real FR4). On a spare board before U1 is fitted: a 50 ohm 0603/0402 resistor
      from U1 pad 6 to pad 7 (GND), calibrate at the MCX end of the cable, measure S11 at J1; expect better than
      about 20 dB. With U1 fitted the reading is the module's port, not the line.
- [ ] E70 module details the manual does not give: the CC1310 RF front-end mode (firmware default differential with
      external bias) and whether a DC/DC inductor is fitted (firmware default LDO, `BOARD_DCDC 0`); DIO6/DIO7
      (LNA_EN/PA_EN, pads 14/15) are left unconnected and parked by the firmware.
- [ ] Sleep current (cut JP1, ammeter across it) and TX droop on VDD with a cold or part-used CR2477 through the
      J4 cable.
