"""Offline converter from EasyEDA/LCSC component.json footprints to KiCad footprints.

  easyeda_fp.py convert <component.json> [-o out.kicad_mod] [--name NAME] [--origin X,Y]
  easyeda_fp.py dump <component.json>          print the footprint primitives in mm
  easyeda_fp.py library [--out DIR]            generate ../Probe.pretty (and ../Probe.3dshapes)

component.json is the "result" object that `fetch_parts.sh` stores per part. Its footprint
(packageDetail.dataStr.shape) uses EasyEDA standard-editor primitives in units of 10 mil
(0.254 mm), y pointing down, as KiCad:

  PAD~shape~x~y~w~h~layer~net~number~holeR~points~rot~id~holeLen~holePts~plated~...
  HOLE~x~y~r~id                       non-plated hole
  TRACK~width~layer~net~x1 y1 x2 y2 ...
  CIRCLE~cx~cy~r~width~layer~id
  ARC~width~layer~net~svg-path~...
  SOLIDREGION~layer~net~svg-path~type~id
  SVGNODE~{json}                      3D model outline (layer 19), c_origin, z, c_rotation

Layers: 1 top copper, 2 bottom, 3 top silk, 4 bottom silk, 11 multi-layer (THT), 12 document,
13 top assembly, 99 component outline, 100 lead shapes, 101 polarity mark. Silk becomes
F/B.SilkS, layers 12/13/99/100 become F.Fab, everything is converted relative to the chosen
origin (default: the EasyEDA footprint origin).

`library` builds the probe board's own footprints: U1 (Ebyte E70-433MT14S, pad positions from the
manual drawing, checked against the EasyEDA data; pads lengthened outward for an iron, courtyard
over the iron access strip), J1 (Kinghelm KH-MCX-KE-STM SMD MCX jack), BT1 (MYOUNG MY-2477-02 CR2477
side-loading retainer, origin at the seated cell centre) and J3/J4 (Hirose DF13C-2P-1.25V(21)), each
converted with the documented changes in its description, plus the J2 programming pads (back side,
pogo jig or wires) and the JP1 bridged solder jumper (plain pads, see fp_jumper). The small parts
and the M4 mounting holes use KiCad library footprints unchanged; the small parts' plain box models
for the 3D preview come from probe.py ("box_model" in spec.json).
The source data is the JLCEDA/EasyEDA official library (https://lceda.cn/, https://easyeda.com),
downloaded per part by fetch_parts.sh; every change against it is written in the footprint
description and in ../README.md.
"""
import argparse, json, math, re, shutil, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import step_cylinder  # noqa: E402
BOARD = HERE.parent
PARTS = BOARD / 'sources' / 'parts'
U = 0.254                       # mm per EasyEDA unit (10 mil)
SILK, FAB, CRT = 0.15, 0.1, 0.05
TEXT, TEXT_W = 1.0, 0.18      # silk text height / stroke (JLCPCB legend minimum 1.0 / 0.153 mm)
LAYER = {'1': 'F.Cu', '2': 'B.Cu', '3': 'F.SilkS', '4': 'B.SilkS', '12': 'F.Fab', '13': 'F.Fab', '99': 'F.Fab', '100': 'F.Fab',
         '101': 'F.Fab'}


def num(v):
    s = ('%.4f' % v).rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def q(s):
    return '"%s"' % str(s).replace('\\', '\\\\').replace('"', '\\"')


# ---------------------------------------------------------------- EasyEDA parsing

def load(path):
    d = json.loads(Path(path).read_text(encoding='utf-8'))
    pkg = d.get('packageDetail') or {}
    ds = pkg.get('dataStr') or {}
    if not ds.get('shape'):
        raise SystemExit('%s: no footprint shapes' % path)
    return d, ds


def svg_numbers(path):
    return [float(v) for v in re.findall(r'-?\d+(?:\.\d+)?(?:e-?\d+)?', path)]


def arc_from_svg(path):
    """'M x1 y1 A rx ry rot large sweep x2 y2' -> (start, mid, end) in EasyEDA units."""
    m = re.match(r'\s*M\s*([-\d.e]+)[ ,]+([-\d.e]+)\s*A\s*([-\d.e]+)[ ,]+([-\d.e]+)[ ,]+([-\d.e]+)[ ,]+(\d)[ ,]+(\d)[ ,]+([-\d.e]+)[ ,]+([-\d.e]+)', path)
    if not m:
        return None
    x1, y1, rx, ry, _, large, sweep, x2, y2 = (float(v) for v in m.groups())
    r = max(rx, ry, 1e-9)
    dx, dy = (x2 - x1) / 2, (y2 - y1) / 2
    d2 = dx * dx + dy * dy
    r = max(r, math.sqrt(d2))
    h = math.sqrt(max(r * r - d2, 0))
    mx, my = (x1 + x2) / 2, (y1 + y2) / 2
    ux, uy = (-dy / math.sqrt(d2), dx / math.sqrt(d2)) if d2 else (0, 0)
    sign = 1 if int(large) != int(sweep) else -1
    cx, cy = mx + sign * h * ux, my + sign * h * uy
    a1, a2 = math.atan2(y1 - cy, x1 - cx), math.atan2(y2 - cy, x2 - cx)
    da = a2 - a1
    if int(sweep):          # SVG sweep 1 = positive angle direction (clockwise on screen, y down)
        da += 2 * math.pi if da < 0 else 0
    else:
        da -= 2 * math.pi if da > 0 else 0
    am = a1 + da / 2
    return (x1, y1), (cx + r * math.cos(am), cy + r * math.sin(am)), (x2, y2)


def parse(ds, origin=None):
    """Footprint primitives in mm relative to origin (EasyEDA units, default head x/y)."""
    head = ds['head']
    ox, oy = origin or (float(head['x']), float(head['y']))
    P = lambda x, y: (round((float(x) - ox) * U, 4), round((float(y) - oy) * U, 4))
    out = {'pads': [], 'holes': [], 'lines': [], 'circles': [], 'arcs': [], 'polys': [], 'model': None, 'origin': (ox, oy)}
    for s in ds['shape']:
        f = s.split('~')
        kind = f[0]
        if kind == 'PAD':
            shape, x, y, w, h, layer, number = f[1], f[2], f[3], float(f[4]), float(f[5]), f[6], f[8]
            hole_r = float(f[9] or 0)
            pts = svg_numbers(f[10]) if f[10] else []
            rot = float(f[11] or 0)
            hole_len = float(f[13] or 0) if len(f) > 13 else 0
            plated = (f[15] if len(f) > 15 else 'Y') != 'N'
            out['pads'].append({'number': number, 'shape': shape, 'at': P(x, y), 'size': (round(w * U, 4), round(h * U, 4)),
                                'rot': rot, 'layer': layer, 'drill': round(2 * hole_r * U, 4), 'slot': round(hole_len * U, 4),
                                'plated': plated, 'poly': [P(pts[i], pts[i + 1]) for i in range(0, len(pts) - 1, 2)]})
        elif kind == 'HOLE':
            out['holes'].append({'at': P(f[1], f[2]), 'drill': round(2 * float(f[3]) * U, 4)})
        elif kind == 'TRACK':
            layer = LAYER.get(f[2])
            pts = svg_numbers(f[4])
            pts = [P(pts[i], pts[i + 1]) for i in range(0, len(pts) - 1, 2)]
            if layer:
                out['lines'] += [{'layer': layer, 'width': round(float(f[1]) * U, 4), 'a': a, 'b': b} for a, b in zip(pts, pts[1:])]
        elif kind == 'CIRCLE':
            layer = LAYER.get(f[5])
            if layer:
                out['circles'].append({'layer': layer, 'width': round(float(f[4]) * U, 4), 'c': P(f[1], f[2]), 'r': round(float(f[3]) * U, 4)})
        elif kind == 'ARC':
            layer = LAYER.get(f[2])
            arc = arc_from_svg(f[4])
            if layer and arc:
                out['arcs'].append({'layer': layer, 'width': round(float(f[1]) * U, 4), 'pts': [P(*p) for p in arc]})
        elif kind == 'SOLIDREGION':
            layer = LAYER.get(f[1])
            nums = svg_numbers(re.sub(r'[MLZ]', ' ', f[3])) if 'A' not in f[3] else []
            if layer and len(nums) >= 6:
                out['polys'].append({'layer': layer, 'pts': [P(nums[i], nums[i + 1]) for i in range(0, len(nums) - 1, 2)], 'type': f[4]})
        elif kind == 'SVGNODE':
            try:
                a = json.loads(s.split('~', 1)[1])['attrs']
            except (ValueError, KeyError):
                continue
            cx, cy = (float(v) for v in a.get('c_origin', '%s,%s' % (ox, oy)).split(','))
            rot = [float(v) for v in a.get('c_rotation', '0,0,0').split(',')]
            out['model'] = {'title': a.get('title', ''), 'offset': (round((cx - ox) * U, 4), round(-(cy - oy) * U, 4)),
                            'z': round(float(a.get('z', 0)) * U, 4), 'rot': rot}
    return out


# ---------------------------------------------------------------- KiCad writer

class Footprint:
    def __init__(self, name, descr, tags, tht):
        self.name, self.descr, self.tags, self.is_tht = name, descr, tags, tht
        self.items, self.pads, self.model, self.extra_models = [], [], None, []
        self.attr_extra, self.net_tie = '', None
        self.ref_at, self.val_at = (0, -3), (0, 3)

    def line(self, a, b, layer, width):
        self.items.append('(fp_line (start %s %s) (end %s %s) (stroke (width %s) (type solid)) (layer %s))'
                          % (num(a[0]), num(a[1]), num(b[0]), num(b[1]), num(width), q(layer)))

    def poly(self, pts, layer, width, closed=True, fill=False):
        if fill:
            self.items.append('(fp_poly (pts %s) (stroke (width %s) (type solid)) (fill yes) (layer %s))'
                              % (' '.join('(xy %s %s)' % (num(x), num(y)) for x, y in pts), num(width), q(layer)))
            return
        seq = list(pts) + ([pts[0]] if closed else [])
        for a, b in zip(seq, seq[1:]):
            self.line(a, b, layer, width)

    def rect(self, x1, y1, x2, y2, layer, width):
        self.poly([(x1, y1), (x2, y1), (x2, y2), (x1, y2)], layer, width)

    def circle(self, c, r, layer, width, fill=False):
        self.items.append('(fp_circle (center %s %s) (end %s %s) (stroke (width %s) (type solid)) (fill %s) (layer %s))'
                          % (num(c[0]), num(c[1]), num(c[0] + r), num(c[1]), num(width), 'yes' if fill else 'no', q(layer)))

    def arc(self, a, m, b, layer, width):
        self.items.append('(fp_arc (start %s %s) (mid %s %s) (end %s %s) (stroke (width %s) (type solid)) (layer %s))'
                          % (num(a[0]), num(a[1]), num(m[0]), num(m[1]), num(b[0]), num(b[1]), num(width), q(layer)))

    def text(self, s, at, layer, size=TEXT, thick=TEXT_W, rot=0, justify=None, width=None):
        mirror = layer.startswith('B.')
        just = ' (justify%s%s)' % (' ' + justify if justify else '', ' mirror' if mirror else '') if (justify or mirror) else ''
        self.items.append('(fp_text user %s (at %s %s %s) (layer %s) (effects (font (size %s %s) (thickness %s))%s))'
                          % (q(s), num(at[0]), num(at[1]), num(rot), q(layer), num(size), num(width or size), num(thick), just))

    def smd(self, number, at, size, shape='rect', rot=0, extra='', paste=True):
        self.pads.append('(pad %s smd %s (at %s %s%s) (size %s %s) (layers %s)%s)'
                         % (q(number), shape, num(at[0]), num(at[1]), ' %s' % num(rot) if rot else '', num(size[0]), num(size[1]),
                            '"F.Cu" "F.Paste" "F.Mask"' if paste else '"F.Cu" "F.Mask"', extra))

    def tht(self, number, at, size, drill, shape='circle', slot=None):
        d = '(drill oval %s %s)' % (num(slot[0]), num(slot[1])) if slot else '(drill %s)' % num(drill)
        self.pads.append('(pad %s thru_hole %s (at %s %s) (size %s %s) %s (layers "*.Cu" "*.Mask") (remove_unused_layers no))'
                         % (q(number), shape, num(at[0]), num(at[1]), num(size[0]), num(size[1]), d))

    def keepout(self, pts, name, layer='F.Cu'):
        """Footprint rule area: no tracks, vias or copper fill inside the polygon on the layer (pads and parts allowed)."""
        self.items.append('(zone (net 0) (net_name "") (layers %s) (name %s) (hatch edge 0.5) (connect_pads (clearance 0)) '
                          '(min_thickness 0.25) (filled_areas_thickness no) (keepout (tracks not_allowed) (vias not_allowed) '
                          '(pads allowed) (copperpour not_allowed) (footprints allowed)) (fill (thermal_gap 0.5) '
                          '(thermal_bridge_width 0.5)) (polygon (pts %s)))'
                          % (q(layer), q(name), ' '.join('(xy %s %s)' % (num(x), num(y)) for x, y in pts)))

    def npth(self, at, drill):
        self.pads.append('(pad "" np_thru_hole circle (at %s %s) (size %s %s) (drill %s) (layers "*.Cu" "*.Mask"))'
                         % (num(at[0]), num(at[1]), num(drill), num(drill), num(drill)))

    def render(self):
        out = ['(footprint %s' % q(self.name), '\t(version 20260206)', '\t(generator "easyeda_fp")', '\t(layer "F.Cu")',
               '\t(descr %s)' % q(self.descr), '\t(tags %s)' % q(self.tags),
               '\t(property "Reference" "REF**" (at %s %s 0) (layer "F.SilkS") (effects (font (size %s %s) (thickness %s))))'
               % (num(self.ref_at[0]), num(self.ref_at[1]), num(TEXT), num(TEXT), num(TEXT_W)),
               '\t(property "Value" %s (at %s %s 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))'
               % (q(self.name), num(self.val_at[0]), num(self.val_at[1])),
               '\t(property "Datasheet" "" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1.27 1.27) (thickness 0.15))))',
               '\t(property "Description" "" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1.27 1.27) (thickness 0.15))))',
               '\t(attr %s%s)' % ('through_hole' if self.is_tht else 'smd', self.attr_extra)]
        if self.net_tie:
            out.append('\t(net_tie_pad_groups %s)' % q(self.net_tie))
        out.append('\t(duplicate_pad_numbers_are_jumpers no)')
        out += ['\t' + i for i in self.items]
        out.append('\t(fp_text user "${REFERENCE}" (at 0 0 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.12))))')
        out += ['\t' + p for p in self.pads]
        for path, (x, y, z), (rx, ry, rz) in ([self.model] if self.model else []) + self.extra_models:
            out.append('\t(model %s (offset (xyz %s %s %s)) (scale (xyz 1 1 1)) (rotate (xyz %s %s %s)))'
                       % (q(path), num(x), num(y), num(z), num(rx), num(ry), num(rz)))
        out += ['\t(embedded_fonts no)', ')']
        return '\n'.join(out) + '\n'


def kicad_pad_from_easyeda(fp, p):
    """Generic pad conversion (used by `convert`)."""
    w, h = p['size']
    rot = (-p['rot']) % 360            # EasyEDA rotates clockwise on screen, KiCad counter-clockwise
    if p['layer'] == '11' or p['drill'] > 0:
        if not p['plated']:
            fp.npth(p['at'], p['drill'])
            return
        shape = 'circle' if p['shape'] == 'ELLIPSE' and abs(w - h) < 1e-3 else 'oval' if p['shape'] in ('ELLIPSE', 'OVAL') else 'rect'
        slot = None
        if p['slot'] > 0:
            slot = (p['slot'], p['drill']) if w >= h else (p['drill'], p['slot'])
        fp.tht(p['number'], p['at'], (w, h), p['drill'], shape, slot)
    else:
        shape = 'oval' if p['shape'] in ('ELLIPSE', 'OVAL') else 'rect'
        if p['shape'] == 'POLYGON' and p['poly']:
            cx, cy = p['at']
            prim = ' '.join('(xy %s %s)' % (num(x - cx), num(y - cy)) for x, y in p['poly'])
            fp.smd(p['number'], p['at'], (0.2, 0.2), 'custom', 0,
                   ' (options (clearance outline) (anchor circle)) (primitives (gr_poly (pts %s) (width 0) (fill yes)))' % prim)
        else:
            fp.smd(p['number'], p['at'], (w, h), shape, rot)


def convert(component, name=None, origin=None):
    d, ds = load(component)
    g = parse(ds, origin)
    name = name or ds['head'].get('c_para', {}).get('package', 'easyeda_footprint')
    tht = any(p['layer'] == '11' for p in g['pads'])
    fp = Footprint(name, 'Converted from the JLCEDA/EasyEDA official library footprint %s (%s)' % (
        ds['head'].get('c_para', {}).get('package', ''), d.get('title', '')), 'easyeda', tht)
    for p in g['pads']:
        kicad_pad_from_easyeda(fp, p)
    for h in g['holes']:
        fp.npth(h['at'], h['drill'])
    for l in g['lines']:
        fp.line(l['a'], l['b'], l['layer'], l['width'] if l['layer'] != 'F.Fab' else FAB)
    for c in g['circles']:
        fp.circle(c['c'], c['r'], c['layer'], c['width'] if c['layer'] != 'F.Fab' else FAB)
    for a in g['arcs']:
        fp.arc(*a['pts'], a['layer'], a['width'])
    for p in g['polys']:
        if p['layer'] == 'F.Fab' and p['type'] == 'solid':
            fp.poly(p['pts'], 'F.Fab', FAB)
    xs = [x for p in g['pads'] for x in (p['at'][0] - p['size'][0] / 2, p['at'][0] + p['size'][0] / 2)]
    ys = [y for p in g['pads'] for y in (p['at'][1] - p['size'][1] / 2, p['at'][1] + p['size'][1] / 2)]
    for p in g['polys']:
        xs += [x for x, _ in p['pts']]
        ys += [y for _, y in p['pts']]
    if xs:
        fp.rect(min(xs) - 0.25, min(ys) - 0.25, max(xs) + 0.25, max(ys) + 0.25, 'F.CrtYd', CRT)
        fp.ref_at, fp.val_at = (0, min(ys) - 1.2), (0, max(ys) + 1.2)
    return fp, g


# ---------------------------------------------------------------- probe library

# U1 Ebyte E70-433MT14S, user manual section 3.4 (p. 17, dimension drawing and pin table):
E70_SIZE = 10.0                 # module 10.0 x 10.0 mm (+-0.1), 2.5 mm high
E70_PITCH = 1.27                # 5 pads per side
E70_EDGE_TO_PAD1 = 2.46         # top edge to the pad 1 centre (bottom view dimension)
E70_MODULE_PAD = (0.80, 0.75)   # module bottom pad: 0.80 wide along the edge, 0.75 deep; half hole 0.40
E70_PINS = ['VCC', 'GND', 'RESET', 'TCK', 'TMS', 'ANT', 'GND', 'NC', 'NC', 'NC',
            'AUX', 'TXD', 'RXD', 'LNA_EN', 'PA_EN', 'GND', 'NC', 'M2', 'M1', 'M0']
PAD_IN, PAD_W = 0.8, 0.8        # U1 footprint pad: width, length inside the module edge
PAD_OUT = 1.0                   # length outside the module edge (iron access), all 20 pads
IRON = 1.0                      # iron access strip beyond the outer pad ends: inside the U1 courtyard, so DRC keeps parts out
SILK_GAP = 0.25                 # silk outline centre line outside the module edge (stays visible next to the fitted module)
MCX_LEG_DRILL, MCX_PIN_DRILL = 1.7, 1.3


def e70_edge_pads():
    """Pad number -> (side, x, y) of the module edge point under the pad centre line (drawing, top view, y down,
    origin at the module centre): 1-5 down the left side, 6-10 along the bottom from the left, 11-15 up the right
    side, 16-20 along the top from the right; pad 1 is 2.46 mm below the top edge."""
    h, out = E70_SIZE / 2, {}
    first = -h + E70_EDGE_TO_PAD1
    for i in range(5):
        a = first + i * E70_PITCH
        out[str(1 + i)] = ('L', -h, round(a, 4))
        out[str(6 + i)] = ('B', round(a, 4), h)
        out[str(11 + i)] = ('R', h, round(-a, 4))
        out[str(16 + i)] = ('T', round(-a, 4), -h)
    return out


def check_e70_source(g):
    """The EasyEDA pads must agree with the manual drawing: numbering, side and position along the edge (0.06 mm)."""
    ref = e70_edge_pads()
    pads = {p['number']: p for p in g['pads']}
    if sorted(pads, key=int) != sorted(ref, key=int):
        raise SystemExit('E70 EasyEDA footprint: pad numbers %s' % sorted(pads, key=int))
    for n, (side, x, y) in ref.items():
        px, py = pads[n]['at']
        along = (py - y) if side in 'LR' else (px - x)
        across = abs(px) if side in 'LR' else abs(py)
        if abs(along) > 0.06 or not (E70_SIZE / 2 - 0.9 < across < E70_SIZE / 2 + 0.3):
            raise SystemExit('E70 EasyEDA pad %s at %s does not match the drawing (%s side, %.2f, %.2f)' % (n, pads[n]['at'], side, x, y))


def fp_u1(lib3d):
    """E70-433MT14S: pad positions from the drawing (checked against the EasyEDA data), pads lengthened outward for an iron,
    no paste (hand-soldered after the JLCPCB assembly), courtyard over the iron access strip."""
    comp = PARTS / 'C5333979' / 'component.json'
    _, ds = load(comp)
    raw = parse(ds)                        # EasyEDA origin = module centre (outline -5.0 ... 5.0)
    check_e70_source(raw)
    h = E70_SIZE / 2
    fp = Footprint('E70-433MT14S',
                   'Ebyte E70-433MT14S CC1310 433 MHz module, 10.0 x 10.0 mm, 20 castellated pads at 1.27 mm (LCSC C5333979), '
                   'for soldering with an iron. Pad positions and numbering from the Ebyte user manual drawing (section 3.4), '
                   'checked against the JLCEDA/EasyEDA official library footprint WIRELM-SMD_20P-L10.0-W10.0-P1.27-TL and the Ebyte '
                   'Altium library. The module has no bottom pad (only the 20 castellations). Pads %.1f mm wide (module pad 0.80 x '
                   '0.75 mm), from %.1f mm inside to %.1f mm outside the module edge (EasyEDA 0.9 x 1.5 mm, 0.7 mm outside; Ebyte '
                   '0.8 x 1.5 mm, 0.75 mm outside); no paste (not placed by the assembler). Courtyard = module outline + 0.25 mm, '
                   'and across each pad row the pad ends + %.1f mm iron access strip. Silk outline %.2f mm outside the module with '
                   'a chamfer at the pin 1 corner, visible with the module fitted.' % (PAD_W, PAD_IN, PAD_OUT, IRON, SILK_GAP),
                   'CC1310 E70 433MHz module castellated hand-solder', False)
    for n, (side, x, y) in sorted(e70_edge_pads().items(), key=lambda kv: int(kv[0])):
        c = (PAD_OUT - PAD_IN) / 2                # pad centre offset outward from the edge
        if side == 'L':
            fp.smd(n, (x - c, y), (PAD_IN + PAD_OUT, PAD_W), paste=False)
        elif side == 'R':
            fp.smd(n, (x + c, y), (PAD_IN + PAD_OUT, PAD_W), paste=False)
        elif side == 'B':
            fp.smd(n, (x, y + c), (PAD_W, PAD_IN + PAD_OUT), paste=False)
        else:
            fp.smd(n, (x, y - c), (PAD_W, PAD_IN + PAD_OUT), paste=False)
    # silkscreen outside the module (visible once it is fitted): an L at each corner, beside the pad rows; at the pin 1
    # corner (top left: pad 1 is the top pad of the left row) a chamfer line instead of the L corner
    e, a = h + SILK_GAP, 2 * E70_PITCH + PAD_W / 2 + 0.25 + SILK / 2
    k = 0.9                                                    # chamfer leg
    for sx in (-1, 1):
        for sy in (-1, 1):
            if sx < 0 and sy < 0:
                fp.line((-e, -a), (-e, -e + k), 'F.SilkS', SILK)
                fp.line((-e, -e + k), (-e + k, -e), 'F.SilkS', SILK)
                fp.line((-e + k, -e), (-a, -e), 'F.SilkS', SILK)
            else:
                fp.line((sx * e, sy * a), (sx * e, sy * e), 'F.SilkS', SILK)
                fp.line((sx * a, sy * e), (sx * e, sy * e), 'F.SilkS', SILK)
    fp.rect(-h, -h, h, h, 'F.Fab', FAB)
    fp.line((-h, -h + 1.0), (-h + 1.0, -h), 'F.Fab', FAB)
    fp.text('E70', (0, -0.8), 'F.Fab', 1.0, 0.15)
    fp.text('pin 1', (-h + 2.2, -h + 2.6), 'F.Fab', 0.6, 0.1)
    for n, name in enumerate(E70_PINS, 1):                     # pin names on the fab layer, inside the outline
        side, x, y = e70_edge_pads()[str(n)]
        d = 1.6
        at = {'L': (x + d, y), 'R': (x - d, y), 'B': (x, y - d), 'T': (x, y + d)}[side]
        fp.text(name, at, 'F.Fab', 0.4, 0.06, rot=90 if side in 'TB' else 0)
    # courtyard: module outline + 0.25 at the corners; across the pad rows the pad ends + the iron access strip
    c = 0.25
    w = 2 * E70_PITCH + PAD_W / 2 + c
    o = h + PAD_OUT + IRON
    crt = [(-h - c, -h - c), (-w, -h - c), (-w, -o), (w, -o), (w, -h - c), (h + c, -h - c),
           (h + c, -w), (o, -w), (o, w), (h + c, w), (h + c, h + c), (w, h + c),
           (w, o), (-w, o), (-w, h + c), (-h - c, h + c), (-h - c, w), (-o, w), (-o, -w), (-h - c, -w)]
    fp.poly(crt, 'F.CrtYd', CRT)
    fp.ref_at, fp.val_at = (0, 0.8), (0, 2.0)
    if g_model(raw) and (PARTS / 'C5333979' / 'model.step').exists():
        dst = lib3d / 'E70-433MT14S.step'
        shutil.copyfile(PARTS / 'C5333979' / 'model.step', dst)
        # The STEP (Ebyte's E70-x00MT14S body) is centred, z = 0 at the module bottom, pin 1 dot top left: no offset.
        fp.model = ('${KIPRJMOD}/Probe.3dshapes/' + dst.name, (0, 0, 0), (0, 0, 0))
    return fp, raw, raw


def g_model(g):
    return g.get('model')


MCX_HEIGHT = 6.4                # KH-MCX-KE-STM: 0.8 feet + 1.1 base + 4.5 mating cylinder (Kinghelm drawing, STEP)


def fp_j1(lib3d):
    """MCX jack, vertical SMD, Kinghelm KH-MCX-KE-STM (EasyEDA MCX-SMD_KH-MCX-KE-STM): 6.0 mm square base on four corner
    feet 0.8 mm high, centre pin flush with the feet."""
    comp = PARTS / 'C7542041' / 'component.json'
    _, ds = load(comp)
    g = parse(ds)
    fp = Footprint('MCX_KH-MCX-KE-STM_Vertical_SMD',
                   'MCX female jack, vertical (plug from above), SMD, Kinghelm KH-MCX-KE-STM (LCSC C7542041), %.1f mm high: 6.0 mm '
                   'square grounded base standing 0.8 mm above the board on four corner feet, centre pin flush with the feet. Pads '
                   'from the JLCEDA/EasyEDA footprint MCX-SMD_KH-MCX-KE-STM (feet 1.7 x 1.7 mm at +/-2.25 mm, pin D1.3); changes: '
                   'pad 1 = centre pin (signal, EasyEDA 5), pad 2 = the four feet (ground, EasyEDA 1-4). The slots between the feet '
                   'are open (2.8 mm between the pads): the 50 ohm line enters on F.Cu through the -x slot (marked RF on F.Fab); the '
                   'base 0.8 mm above it in air barely changes the line over the 2.35 mm under it.' % MCX_HEIGHT,
                   'MCX jack vertical SMD coax 50 ohm', False)
    for p in g['pads']:
        (x, y), (w, h) = p['at'], p['size']
        if abs(x) < 0.01 and abs(y) < 0.01:
            fp.smd('1', (0, 0), (w, h), 'circle')
        else:
            fp.smd('2', (x, y), (w, h))
    # silk: the base edge between the feet on the three sides without the RF line
    e, k = 3.0 + 0.3, 1.1
    for sx, sy in ((1, 0), (0, 1), (0, -1)):
        if sx:
            fp.line((sx * e, -k), (sx * e, k), 'F.SilkS', SILK)
        else:
            fp.line((-k, sy * e), (k, sy * e), 'F.SilkS', SILK)
    fp.rect(-3, -3, 3, 3, 'F.Fab', FAB)
    for sx in (-1, 1):
        for sy in (-1, 1):
            fp.rect(sx * 1.5, sy * 1.5, sx * 3.0, sy * 3.0, 'F.Fab', FAB)
    fp.circle((0, 0), 2.25, 'F.Fab', FAB)
    fp.text('RF', (-4.4, 0), 'F.Fab', 0.6, 0.1)
    fp.text('MCX', (0, 4.2), 'F.Fab', 0.8, 0.12)
    fp.rect(-3.35, -3.35, 3.35, 3.35, 'F.CrtYd', CRT)
    fp.ref_at, fp.val_at = (0, -4.4), (0, 5.4)
    if g['model'] and (PARTS / 'C7542041' / 'model.step').exists():
        dst = lib3d / 'KH-MCX-KE-STM.step'
        shutil.copyfile(PARTS / 'C7542041' / 'model.step', dst)
        # the STEP has z = 0 at the base underside (feet down to z = -0.8): lift it onto the board
        fp.model = ('${KIPRJMOD}/Probe.3dshapes/' + dst.name, (g['model']['offset'][0], g['model']['offset'][1], 0.8), (0, 0, 0))
    return fp, None, g


# BT1 MYOUNG MY-2477-02 (LCSC C2979175): CR2477 retainer, SMD, the cell slides in and out parallel to the board through
# the open (heart-shaped) side. Coordinates of the MYOUNG drawing WD-CP-0145 and the EasyEDA model in EasyEDA footprint
# units (mm, y down, open side towards -y): lobe tips -10.47, V edge (stop tab) outer face +12.42 / inner face +12.17,
# side walls 12.8 long at x = +/-12.55 inside (25.6 outside), feet 5.45 x 5.0 out to x = +/-18.0, 8.30 high. The cell
# rests against the stop tab: its centre is at y = 12.17 - 12.25 = -0.08, which is the footprint origin here.
BT1_CELL_Y = -0.08              # seated cell centre, EasyEDA footprint y
BT1_CELL_D = 24.5
BT1_HEIGHT = 8.30
BT1_LOBE_Y, BT1_STOP_Y, BT1_WALL_X, BT1_FOOT_X = -10.47, 12.42, 12.8, 18.0


def star_union(rects, circle_r, step=1.0):
    """Outline of the union of a circle of radius circle_r at the origin and axis-parallel rectangles (x1, y1, x2, y2)
    that each reach from the origin or from inside the circle outward, as a polygon: the union is star-shaped from the
    origin, so its edge at each angle is the farthest exit point of the shapes the ray crosses. step in degrees; the
    rectangle corners are added exactly."""
    def exit_r(ux, uy, r):
        x1, y1, x2, y2 = r
        t0, t1 = 0.0, 1e9
        for o, d, lo, hi in ((0.0, ux, x1, x2), (0.0, uy, y1, y2)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    return None
            else:
                a, b = (lo - o) / d, (hi - o) / d
                t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
        return t1 if t0 <= t1 and t0 <= circle_r else None
    angles = {round(a * step, 6) for a in range(int(360 / step))}
    for x1, y1, x2, y2 in rects:
        angles |= {round(math.degrees(math.atan2(y, x)) % 360, 6) for x, y in ((x1, y1), (x2, y1), (x2, y2), (x1, y2))}
    pts = []
    for a in sorted(angles):
        ux, uy = math.cos(math.radians(a)), math.sin(math.radians(a))
        r = max([circle_r] + [e for e in (exit_r(ux, uy, q) for q in rects) if e is not None])
        pts.append((round(r * ux, 4), round(r * uy, 4)))

    def straight(a, b, c):                     # b on the line a-c (within 1 um)
        L = math.hypot(c[0] - a[0], c[1] - a[1])
        return L > 0 and abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / L < 1e-3
    k = max(range(len(pts)), key=lambda i: math.hypot(*pts[i]))      # start at a true vertex (the farthest corner)
    pts = pts[k:] + pts[:k]
    out = []
    for q in pts + pts[:1]:                    # drop the inner points of straight runs
        while len(out) >= 2 and straight(out[-2], out[-1], q):
            out.pop()
        out.append(q)
    return out[:-1]


def fp_bt1(lib3d):
    """CR2477 side-loading retainer MY-2477-02, origin at the seated cell centre, open side towards -y."""
    comp = PARTS / 'C2979175' / 'component.json'
    _, ds = load(comp)
    g = parse(ds)
    dy = -BT1_CELL_Y                                            # EasyEDA y -> footprint y
    r = BT1_CELL_D / 2
    fp = Footprint('CR2477_MYOUNG_MY-2477-02_SideLoad',
                   'CR2477 coin cell retainer MYOUNG MY-2477-02 (LCSC C2979175), SMD, phosphor bronze, %.2f mm high: the cell lies '
                   'flat on the board (+ can up) and slides in and out parallel to the board through the open heart-shaped side '
                   '(-y); a stop tab at the V edge (+y) holds it, two spring tongues press it onto the - pad; nothing holds it '
                   'towards the open side but friction, so an insulating stop in the housing window must hold it. Pads from the JLCEDA/EasyEDA '
                   'footprint BAT-SMD_MY-2477-02 (two 6.5 x 6.0 mm feet = + (pad 1), D10 - pad (pad 2), moved from x = -0.2 to '
                   'the cell centre; no paste on the - pad: bare copper contact, ENIG advisable). Origin = centre of the seated '
                   'cell (MYOUNG drawing WD-CP-0145 and the EasyEDA model: stop tab inner face 12.17 mm from the EasyEDA origin). '
                   'Courtyard = the cell disc (D24.5, it sticks out 1.85 mm past the lobes), the feet, the stop tab and the '
                   'walls/lobes (x +/-12.8, lobe tips 10.39 mm towards the open side), + 0.25 mm. The cell rim (+) slides over the '
                   'board on its way in and out: keep tracks, vias other than those in pad 2 and copper fill off F.Cu under the '
                   'cell and along its way out.' % BT1_HEIGHT,
                   'CR2477 coin cell holder retainer horizontal side entry SMD', False)
    for p in g['pads']:
        x, y = p['at']
        if p['number'] in ('1', '2'):                           # the two feet (EasyEDA numbers them 1 and 2): +
            fp.smd('1', (x, round(y + dy, 4)), p['size'])
    fp.smd('2', (0, 0), (10.0, 10.0), 'circle', paste=False)    # - contact under the cell centre
    yl, ys = BT1_LOBE_Y + dy, BT1_STOP_Y + dy                    # lobe tips, stop tab outer face
    pad_y = g['pads'][0]['at'][1] + dy
    wy1, wy2 = pad_y - 6.4, pad_y + 6.4                          # side walls, 12.8 long, on the feet
    # fab: cell disc, walls, feet, stop tab, open side marked by an arrow
    fp.circle((0, 0), r, 'F.Fab', FAB)
    for sx in (-1, 1):
        fp.line((sx * BT1_WALL_X, wy1), (sx * BT1_WALL_X, wy2), 'F.Fab', FAB)
        fp.rect(sx * BT1_WALL_X, pad_y - 2.5, sx * BT1_FOOT_X, pad_y + 2.5, 'F.Fab', FAB)
        fp.line((sx * BT1_WALL_X, wy2), (sx * 3.0, ys), 'F.Fab', FAB)
        fp.arc((sx * BT1_WALL_X, wy1), (sx * 9.6, yl + 0.6), (sx * 5.0, yl), 'F.Fab', FAB)
        fp.line((sx * 5.0, yl), (0, yl + 5.0), 'F.Fab', FAB)
    fp.line((-3.0, ys), (3.0, ys), 'F.Fab', FAB)
    fp.poly([(0, -r - 0.6), (-1.0, -r + 0.9), (1.0, -r + 0.9)], 'F.Fab', FAB)
    fp.text('CR2477 +', (0, 4.5), 'F.Fab', 1.0, 0.15)
    fp.text('cell out', (0, -r + 2.4), 'F.Fab', 0.8, 0.12)
    # silk: the walls and the stop tab, clear of the feet; a + by the left foot
    for sx in (-1, 1):
        x = sx * (BT1_WALL_X + SILK / 2 + 0.1)
        fp.line((x, wy1), (x, pad_y - 3.0 - 0.25), 'F.SilkS', SILK)
        fp.line((x, pad_y + 3.0 + 0.25), (x, wy2), 'F.SilkS', SILK)
    fp.line((-3.0, ys + 0.2), (3.0, ys + 0.2), 'F.SilkS', SILK)
    fp.text('+', (-15.25, pad_y - 4.2), 'F.SilkS')                # beside the foot, on the open side
    crt = star_union([(-BT1_FOOT_X - 0.75, pad_y - 3.25, BT1_FOOT_X + 0.75, pad_y + 3.25), (-3.25, ys - 1.0, 3.25, ys + 0.25),
                      (-BT1_WALL_X - 0.25, yl - 0.25, BT1_WALL_X + 0.25, wy2 + 0.25)], r + 0.25)
    fp.poly(crt, 'F.CrtYd', CRT)
    fp.ref_at, fp.val_at = (0, 7.0), (0, 8.4)
    if g['model'] and (PARTS / 'C2979175' / 'model.step').exists():
        dst = lib3d / 'MY-2477-02.step'
        shutil.copyfile(PARTS / 'C2979175' / 'model.step', dst)
        mx, my = g['model']['offset']                            # KiCad model offsets have y up
        # the STEP spans z = -8.30 (feet) .. 0 (top plate): lift it by the holder height so the feet sit on the board
        fp.model = ('${KIPRJMOD}/Probe.3dshapes/' + dst.name, (mx, round(my - dy, 4), BT1_HEIGHT), (0, 0, 0))
    # the cell itself (the holder model has none): a D24.5 x 7.7 cylinder on the board at the seated position
    cell = lib3d / 'CR2477_cell.step'
    cell.write_text(step_cylinder.cylinder_step('CR2477', BT1_CELL_D, 7.7), newline='\n')
    fp.extra_models.append(('${KIPRJMOD}/Probe.3dshapes/' + cell.name, (0, 0, 0), (0, 0, 0)))
    return fp, None, g


def fp_df13(lib3d):
    """Hirose DF13C-2P-1.25V(21) (LCSC C116899), 2-pin 1.25 mm vertical SMD header with a positive lock, 4.8 mm high."""
    comp = PARTS / 'C116899' / 'component.json'
    _, ds = load(comp)
    g = parse(ds)
    fp = Footprint('Hirose_DF13C-2P-1.25V_21_Vertical',
                   'Hirose DF13C-2P-1.25V(21) (LCSC C116899), DF13 1.25 mm 2-pin vertical SMD header, top entry, positive lock, '
                   '4.8 mm high, 5.8 mm with the DF13-2S-1.25C housing mated (Hirose drawing EDC3-083672-03). Signal pads 0.7 x '
                   '1.8 mm (JLCEDA/EasyEDA CONN-SMD_DF13C-P1.25-LS-2P, same as the Hirose (21) recommended pattern); metal fitting '
                   'pads 1.6 x 2.2 mm at x = +/-2.975 per the Hirose (21) pattern, inner gap B + 0.2 = 4.35 mm (EasyEDA has 2.0 x '
                   '2.4 at +/-3.375). Fitting pads = MP (no net). Rule area over the Hirose pattern prohibition area under the '
                   'contacts: no tracks, vias or copper fill there.',
                   'Hirose DF13 1.25mm vertical SMD 2 pin', False)
    for p in sorted(g['pads'], key=lambda p: p['number']):
        (x, y), (w, h) = p['at'], p['size']
        if round(p['rot']) % 180 == 90:
            w, h = h, w
        if p['number'] in ('1', '2'):
            fp.smd(p['number'], (x, y), (w, h))
    for sx in (-1, 1):
        fp.smd('MP', (sx * 2.975, 1.35), (1.6, 2.2))
    fp.keepout([(-0.975, -0.35), (0.975, -0.35), (0.975, 2.02), (-0.975, 2.02)], 'DF13 pattern prohibition')
    fp.rect(-2.83, -0.41, 2.83, 2.99, 'F.Fab', FAB)                 # housing; fittings and leads below
    for sx in (-1, 1):
        fp.rect(sx * 2.075, 0.45, sx * 3.575, 2.25, 'F.Fab', FAB)
    fp.text('1', (-0.625, 1.1), 'F.Fab', 0.6, 0.1)
    for l in g['lines']:                                            # EasyEDA silk: housing outline between the pads
        if l['layer'] == 'F.SilkS':
            fp.line(l['a'], l['b'], 'F.SilkS', SILK)
    fp.circle((-1.55, -2.45), 0.12, 'F.SilkS', 0.24, fill=True)      # pin 1 dot beyond the pad 1 end
    fp.rect(-4.025, -2.5, 4.025, 3.25, 'F.CrtYd', CRT)
    fp.ref_at, fp.val_at = (0, 4.3), (0, 5.5)
    if g['model'] and (PARTS / 'C116899' / 'model.step').exists():
        dst = lib3d / 'DF13C-2P-1.25V.step'
        shutil.copyfile(PARTS / 'C116899' / 'model.step', dst)
        mx, my = g['model']['offset']
        # the EasyEDA STEP is not centred on its origin (vertex box x -4.20..2.95, y -1.21..3.69, y up): EasyEDA centres
        # that box on c_origin, so shift by its centre (-0.625, +1.24)
        fp.model = ('${KIPRJMOD}/Probe.3dshapes/' + dst.name, (round(mx + 0.625, 4), round(my - 1.24, 4), 0), (0, 0, 0))
    return fp, None, g


# J2 programming pads (back side). Footprint coordinates are as seen from the back after KiCad flips the part, row "A"
# at -y: number -> (x, y, label). Seen from the front x is mirrored.
PROG_PITCH, PROG_PAD = 2.54, 1.6
PROG_PADS = {'5': (-2.54, -1.27, 'TXD'), '6': (0.0, -1.27, 'GND'), '1': (2.54, -1.27, 'VDD'),
             '4': (-2.54, 1.27, 'TMS'), '3': (0.0, 1.27, 'TCK'), '2': (2.54, 1.27, 'RST')}
# Label anchor beyond the pad centre line, row A (-y) and row B (+y). KiCad draws a 1.0 mm label with a 0.18 mm stroke as
# a 1.18 mm high glyph whose centre lies 0.047 mm from the anchor towards -y (KiCad's stroke font; probe.py check
# measures the real glyph): 1.50 puts the row A glyphs 0.157 mm from the pads, 1.64 the row B glyphs 0.20 mm.
PROG_LABEL_OUTER, PROG_LABEL_INNER = 1.50, 1.64


def fp_prog():
    fp = Footprint('ProgPads_2x03_P2.54mm',
                   'Programming pads, 2 rows x 3 SMD pads %.1f mm square at %.2f mm, no paste, for the back of the probe board: '
                   'press a 2 x 3 2.54 mm pogo-pin jig on them, or solder thin wires. Seen from the back: row A TXD (5), GND (6), '
                   'VDD (1, square); row B TMS (4), TCK (3), RST (2). Every pad has its name on the silkscreen, row A labels '
                   'above row A, row B labels below row B, every glyph at least 0.15 mm from the pads.' % (PROG_PAD, PROG_PITCH),
                   'programming pads cJTAG 2x3 2.54mm SMD pogo', False)
    for n in sorted(PROG_PADS, key=int):
        x, y, name = PROG_PADS[n]
        fp.smd(n, (x, y), (PROG_PAD, PROG_PAD), 'rect' if n == '1' else 'roundrect',
               extra='' if n == '1' else ' (roundrect_rratio 0.15)', paste=False)
        fp.text(name, (x, y + (PROG_LABEL_INNER if y > 0 else -PROG_LABEL_OUTER)), 'F.SilkS', TEXT, TEXT_W, width=0.8)
    w, h = PROG_PITCH + PROG_PAD / 2, PROG_PITCH / 2 + PROG_PAD / 2
    fp.rect(-w, -h, w, h, 'F.Fab', FAB)
    c = 0.25
    fp.rect(-w - c, -h - c, w + c, h + c, 'F.CrtYd', CRT)
    fp.ref_at, fp.val_at = (w + 1.6, 0), (0, h + 2.4)
    return fp


def fp_jumper():
    """Bridged 2-pad solder jumper (JP1). Like KiCad's SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm, but with
    plain rectangular pads and the bridge under the solder mask: KiCad's version (custom pads plus a separate mask
    opening over the bridge) renders differently from run to run in kicad-cli pcb render."""
    fp = Footprint('SolderJumper-2_P1.3mm_Bridged_Pad1.0x1.5mm',
                   'Solder jumper, 2 pads 1.0 x 1.5 mm at 1.3 mm, bridged by a 0.4 mm copper link under the solder mask (net '
                   'tie). Cut the link between the pads with a knife to open it (e.g. to measure the supply current), bridge '
                   'the pads with solder to close it again. No paste: not placed by the assembler.',
                   'solder jumper bridged net tie cut', False)
    for n, x in (('1', -0.65), ('2', 0.65)):
        fp.smd(n, (x, 0), (1.0, 1.5), paste=False)
    fp.poly([(-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)], 'F.Cu', 0, fill=True)
    fp.rect(-1.4, -1.0, 1.4, 1.0, 'F.SilkS', SILK)
    fp.rect(-1.15, -0.75, 1.15, 0.75, 'F.Fab', FAB)
    fp.rect(-1.65, -1.25, 1.65, 1.25, 'F.CrtYd', CRT)
    fp.ref_at, fp.val_at = (0, -2.0), (0, 2.0)
    fp.attr_extra, fp.net_tie = ' exclude_from_pos_files exclude_from_bom allow_soldermask_bridges', '1, 2'
    return fp


def library(out):
    lib = out / 'Probe.pretty'
    lib3d = out / 'Probe.3dshapes'
    lib.mkdir(parents=True, exist_ok=True)
    lib3d.mkdir(parents=True, exist_ok=True)
    report, written = {}, set()
    for maker in (fp_u1, fp_j1, fp_bt1, fp_df13):
        fp, raw, g = maker(lib3d)
        (lib / (fp.name + '.kicad_mod')).write_text(fp.render())
        report[fp.name] = {'easyeda_pads': (raw or g)['pads'], 'pads': fp.pads}
        written.add(fp.name + '.kicad_mod')
    for fp in (fp_prog(), fp_jumper()):
        (lib / (fp.name + '.kicad_mod')).write_text(fp.render())
        written.add(fp.name + '.kicad_mod')
    for old in lib.glob('*.kicad_mod'):            # footprints of earlier revisions
        if old.name not in written:
            old.unlink()
    (out / 'check').mkdir(exist_ok=True)
    (out / 'check' / 'footprint-sources.json').write_text(json.dumps(report, indent=1) + '\n')
    print('wrote %s (%d footprints) and %s' % (lib, len(list(lib.glob('*.kicad_mod'))), lib3d))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['convert', 'dump', 'library'])
    ap.add_argument('component', nargs='?')
    ap.add_argument('-o', '--output')
    ap.add_argument('--name')
    ap.add_argument('--origin', help='origin in EasyEDA units "x,y" (default: the footprint origin)')
    ap.add_argument('--out', default=str(BOARD))
    a = ap.parse_args()
    if a.command == 'library':
        return library(Path(a.out).resolve())
    if not a.component:
        ap.error('component.json required')
    origin = tuple(float(v) for v in a.origin.split(',')) if a.origin else None
    if a.command == 'dump':
        _, ds = load(a.component)
        g = parse(ds, origin)
        for p in g['pads']:
            print('PAD %-3s %-8s at (%8.3f, %8.3f) size %.3f x %.3f rot %g drill %.3f slot %.3f %s layer %s' % (
                p['number'], p['shape'], p['at'][0], p['at'][1], p['size'][0], p['size'][1], p['rot'], p['drill'], p['slot'],
                'plated' if p['plated'] else 'NPTH', p['layer']))
        for h in g['holes']:
            print('HOLE at (%8.3f, %8.3f) drill %.3f' % (h['at'][0], h['at'][1], h['drill']))
        print('lines %d, circles %d, arcs %d, regions %d, model %s' % (len(g['lines']), len(g['circles']), len(g['arcs']), len(g['polys']), g['model']))
        return
    fp, _ = convert(a.component, a.name, origin)
    text = fp.render()
    if a.output:
        Path(a.output).write_text(text)
        print('wrote', a.output)
    else:
        sys.stdout.write(text)


if __name__ == '__main__':
    main()
