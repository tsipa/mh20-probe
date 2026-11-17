"""Generate the probe schematic and its symbol library from ../netlist.json.

  schematic.py [--netlist ../netlist.json] [--out ..]

Writes <out>/Probe.kicad_sym and <out>/probe.kicad_sch. Same approach as the carrier board's
hardware/pcb/tools/schematic.py: one box symbol per part with the real pin names (pin sides from
the netlist's "left"/"right" lists), a net label on every connected pin and a no-connect flag on
every pin listed in no_connect. Symbols carry Footprint, MPN, Maker and LCSC fields from the
netlist. UUIDs are derived from names, so the output is reproducible. Check the result with
`kicad-cli sch erc` (probe.py check does) and the board with probe.py check (schematic parity).

The netlist's optional "schematic" object sets the title block revision and first comment ("rev",
"comment"), the sheet notes ("notes") and the symbol centres ("place": {ref: [x, y]} in mm on the A4
sheet); without it the P2 values below are used.
"""
import argparse, json, math, uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
NS = uuid.UUID('3b0e5a52-0c1f-4c5e-9d2a-2477c1310a01')
PITCH, PIN_LEN = 2.54, 2.54

# sheet position (mm, A4 landscape) of each symbol centre
PLACE = {'J4': (35, 45), 'Q1': (70, 45), 'JP1': (105, 45), 'C1': (135, 45), 'C2': (160, 45),
         'J1': (60, 95), 'U1': (140, 110), 'J2': (60, 140),
         'R2': (215, 85), 'D2': (245, 70), 'R1': (215, 125), 'C3': (215, 145), 'D1': (245, 140), 'J3': (270, 105)}


def uid(*parts):
    return str(uuid.uuid5(NS, '/'.join(parts)))


def n(v):
    return ('%.2f' % v).rstrip('0').rstrip('.')


def q(s):
    return '"%s"' % str(s).replace('\\', '\\\\').replace('"', '\\"')


def font(size=1.27, hide=False):
    return '(effects (font (size %s %s))%s)' % (n(size), n(size), ' (hide yes)' if hide else '')


def box(part):
    names = dict(part['pins'])
    left, right = part.get('left', []), part.get('right', [])
    ll = max([len(names[p]) for p in left] + [0])
    lr = max([len(names[p]) for p in right] + [0])
    w = max(5.08, math.ceil(((ll + lr) * 0.85 + 2.5) / PITCH) * PITCH)
    rows = max(len(left), len(right), 1)
    top = (rows - 1) * PITCH / 2
    h = top + PITCH
    pins = []
    for side, plist in ((-1, left), (1, right)):
        for i, num in enumerate(plist):
            pins.append((num, names[num], side * (w / 2 + PIN_LEN), top - i * PITCH, 0 if side < 0 else 180))
    return w, h, pins


def yn(v):
    return 'yes' if v else 'no'


def symbol_def(name, part, ref, prefix=''):
    w, h, pins = box(part)
    prefix_ref = ''.join(c for c in ref if not c.isdigit())
    out = ['(symbol %s (pin_names (offset 0.5)) (exclude_from_sim no) (in_bom %s) (on_board yes)' % (q(prefix + name), yn(part.get('in_bom', True))),
           '(property "Reference" %s (at 0 %s 0) %s)' % (q(prefix_ref), n(h + 1.27), font()),
           '(property "Value" %s (at 0 %s 0) %s)' % (q(name), n(-h - 1.27), font()),
           '(property "Footprint" "" (at 0 0 0) %s)' % font(hide=True),
           '(property "Datasheet" "" (at 0 0 0) %s)' % font(hide=True),
           '(property "Description" %s (at 0 0 0) %s)' % (q(part.get('description', '')), font(hide=True)),
           '(symbol %s (rectangle (start %s %s) (end %s %s) (stroke (width 0.254) (type default)) (fill (type background))))'
           % (q(name + '_0_1'), n(-w / 2), n(h), n(w / 2), n(-h)),
           '(symbol %s' % q(name + '_1_1')]
    seen = set()
    for num, pname, x, y, rot in pins:
        if num in seen:
            continue
        seen.add(num)
        out.append('(pin passive line (at %s %s %d) (length %s) (name %s %s) (number %s %s))' % (
            n(x), n(y), rot, n(PIN_LEN), q(pname), font(1.0), q(num), font(1.0)))
    out.append('))')
    return ' '.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--netlist', default=str(HERE.parent / 'netlist.json'))
    ap.add_argument('--out', default=str(HERE.parent))
    ap.add_argument('--name', default='probe')
    a = ap.parse_args()
    nl = json.loads(Path(a.netlist).read_text())
    out = Path(a.out)
    pin_net = {p: net.lstrip('/') for net, pins in nl['nets'].items() for p in pins}
    nc = set(nl.get('no_connect', []))
    parts = nl['parts']
    sheet = nl.get('schematic', {})
    place = dict(PLACE, **sheet.get('place', {}))
    unplaced = sorted(set(parts) - set(place))
    if unplaced:
        raise SystemExit('parts without a schematic position (netlist "schematic": {"place": ...}): %s' % ', '.join(unplaced))

    names = {}
    for ref, part in parts.items():
        names.setdefault(part['symbol'], (part, ref))
    lib = ['(kicad_symbol_lib (version 20241209) (generator "probe_schematic") (generator_version "10.0")']
    lib += [symbol_def(name, part, ref) for name, (part, ref) in names.items()]
    (out / 'Probe.kicad_sym').write_text('\n'.join(lib) + '\n)\n')

    root = uid('sheet')
    sch = ['(kicad_sch (version 20250114) (generator "probe_schematic") (generator_version "10.0") (uuid %s) (paper "A4")' % root,
           '(title_block (title "MH probe radio board") (rev %s)' % q(sheet.get('rev', 'P2')) +
           ' (comment 1 %s)' % q(sheet.get('comment', 'Ebyte E70-433MT14S (CC1310) 433 MHz module, off-board CR2477 cell on J4, MCX antenna jack')) +
           ' (comment 2 "Generated by tools/schematic.py from netlist.json; edit that file, not this one")'
           ' (comment 3 "Pin assignment: docs/probe-link.md (Probe > Hardware interface)"))',
           '(lib_symbols']
    sch += [symbol_def(name, part, ref, 'Probe:') for name, (part, ref) in names.items()]
    sch.append(')')
    items, missing, have = [], [], set()
    for ref, part in parts.items():
        sx, sy = (round(v / PITCH) * PITCH for v in place[ref])
        w, h, pins = box(part)
        items.append('(symbol (lib_id %s) (at %s %s 0) (unit 1) (exclude_from_sim no) (in_bom %s) (on_board yes) (dnp no) (uuid %s)'
                     % (q('Probe:' + part['symbol']), n(sx), n(sy), yn(part.get('in_bom', True)), uid(ref)))
        items.append('(property "Reference" %s (at %s %s 0) %s)' % (q(ref), n(sx), n(sy - h - 1.27), font()))
        items.append('(property "Value" %s (at %s %s 0) %s)' % (q(part['value']), n(sx), n(sy + h + 1.27), font(1.0)))
        items.append('(property "Footprint" %s (at %s %s 0) %s)' % (q(part['footprint']), n(sx), n(sy), font(hide=True)))
        items.append('(property "Datasheet" "" (at %s %s 0) %s)' % (n(sx), n(sy), font(hide=True)))
        for key in ('MPN', 'Maker', 'LCSC'):
            if part.get(key.lower()):
                items.append('(property %s %s (at %s %s 0) %s)' % (q(key), q(part[key.lower()]), n(sx), n(sy), font(hide=True)))
        seen = set()
        for num, *_ in pins:
            if num not in seen:
                items.append('(pin %s (uuid %s))' % (q(num), uid(ref, num)))
                seen.add(num)
        items.append('(instances (project %s (path "/%s" (reference %s) (unit 1)))))' % (q(a.name), root, q(ref)))
        for num, _, x, y, rot in pins:
            px, py, key = sx + x, sy - y, '%s.%s' % (ref, num)
            have.add(key)
            if key in pin_net:
                ang = 180 if rot == 0 else 0
                items.append('(label %s (at %s %s %d) (effects (font (size 1.27 1.27)) (justify %s bottom)) (uuid %s))' % (
                    q(pin_net[key]), n(px), n(py), ang, 'right' if ang == 180 else 'left', uid('label', key)))
            elif key in nc:
                items.append('(no_connect (at %s %s) (uuid %s))' % (n(px), n(py), uid('nc', key)))
            else:
                missing.append(key)
    if missing:
        raise SystemExit('pins neither connected nor no_connect: %s' % ', '.join(missing))
    unknown = sorted((set(pin_net) | nc) - have)
    if unknown:
        raise SystemExit('netlist pins without a symbol pin: %s' % ', '.join(unknown))
    notes = sheet.get('notes') or [
        'J4: JST GH 2-pin socket for the CR2477 cell (own holder in the probe body); Q1 makes a reversed cell harmless (gate to GND)',
        'JP1 is a bridged solder jumper: cut it to measure the supply current, bridge it again with solder',
        'RF: U1 ANT to J1 is a 50 ohm grounded coplanar line (W 1.1 mm, gap 0.25 mm)',
        'J3: probe connector, JST GH 1.25 mm 4-pin; D1, D2: 5 V ESD diodes at its CONTACT and LED pins; R1/C3 = 1 kohm / 1 nF contact filter',
        'U1 and J1 are soldered by hand after the JLCPCB assembly; J2 and JP1 are copper features']
    for i, t in enumerate(notes):
        items.append('(text %s (exclude_from_sim no) (at 20 %s 0) (effects (font (size 1.27 1.27)) (justify left bottom)) (uuid %s))'
                     % (q(t), n(172 + 4 * i), uid('note', str(i))))
    sch += items
    sch.append('(sheet_instances (path "/" (page "1"))) (embedded_fonts no)')
    (out / (a.name + '.kicad_sch')).write_text('\n'.join(sch) + '\n)\n')
    (out / 'sym-lib-table').write_text('(sym_lib_table (lib (name "Probe")(type "KiCad")(uri "${KIPRJMOD}/Probe.kicad_sym")'
                                       '(options "")(descr "Probe board symbols")))\n')
    print('wrote %s, %s and sym-lib-table' % (out / 'Probe.kicad_sym', out / (a.name + '.kicad_sch')))


if __name__ == '__main__':
    main()
