"""Build, check and export the probe radio board P3 (Ebyte E70-433MT14S, round, CR2477 on the board) with KiCad.

  probe.py footprints   Probe.pretty + Probe.3dshapes from the EasyEDA data in sources/parts (easyeda_fp.py library)
  probe.py sch          Probe.kicad_sym, probe.kicad_sch, sym-lib-table from netlist.json (schematic.py)
  probe.py build        probe.kicad_pcb, .kicad_pro, .kicad_dru, fp-lib-table from spec.json + netlist.json
  probe.py check        ERC, DRC (custom rules, schematic parity, all track errors) and the extra checks below
  probe.py export       fab/ (Gerbers X2 incl. paste, Excellon PTH/NPTH + maps, JLCPCB zip, JLCPCB assembly BOM + CPL),
                        print/ (1:1 PDF, schematic PDF)
  probe.py render       preview/ PNGs: 3D top/bottom (kicad-cli pcb render) and 2D layer plots
  probe.py step         3d/probe.step (mechanical CAD) and 3d/probe.glb (viewer): board and every part's model
  probe.py bom          bom.csv and bom.md from the sourcing fields in netlist.json
  probe.py all          sch, build, check, export, render, step, bom

Extra checks (check/extra.json): RF line (segments on F.Cu and/or B.Cu joined by vias) width, gap to the ground of its
own layer on both sides, solid ground on the opposite layer under every segment, fence vias along every layer's segments,
length and layer changes, no RF copper under a listed grounded body; silk text sizes, the stroked glyphs away from the
board edge and from every solder mask opening on the same side; every netlist part on the board, the U1 (E70) footprint
against the manual drawing, the generated Probe.pretty footprint and Ebyte's Altium library (sources/parts/C5333979),
no via in the U1 courtyard (module and iron access strips), every JLCPCB part away from the exposed part of the U1 pads
(also at the module corners, which the U1 courtyard does not cover), tall parts away from the U1 pads (a minimum per
part), JLCPCB parts on the front and SMD, solder paste on the JLCPCB parts only; for the round board every courtyard
inside the outline, the connectors outside the central circle (outer_ring), the cell's way out of BT1 free of other
parts and screw heads with its front at the board edge and no copper but its own pads on F.Cu under it (battery_slot),
and the stack height. Older checks for a rectangular board (connector faces at an edge, a pogo clamp over an edge) run
only when spec.json configures them.

Assembly: netlist.json "assembly" per part: JLC (placed by JLCPCB: fab/probe-jlc-bom.csv and fab/probe-jlc-cpl.csv),
user (bought separately and soldered by hand: U1) or PCB (copper only: J2, JP1). Board-only parts in spec.json (the mounting
holes) are not in the schematic. The CPL comes from kicad-cli pcb export pos, rotated by spec.json "jlc_rotation"
(first matching footprint pattern; every JLC footprint needs an entry).
A part's "box_model" writes a plain VRML box (Probe.3dshapes/<name>.wrl) over the given body outline and shows it
on the board instead of the library model (kept, hidden): the KiCad container image has no 3D model libraries.

KiCad runs natively or in a container, see hardware/pcb/tools/kicad.py (KICAD_RUNNER=container).
Host Python needs pypdf and reportlab for the print PDF (same as the carrier board pipeline).
"""
import argparse, csv, io, json, math, os, re, shutil, subprocess, sys, types, zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
BOARD_DIR = HERE.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(BOARD_DIR.parent / 'pcb' / 'tools'))
from kicad import KiCad  # noqa: E402
try:
    import extra_checks  # noqa: E402,F401
except ImportError:      # p4 loads the carrier's shapely-based checks at import time; this board does not use them
    sys.modules['extra_checks'] = types.ModuleType('extra_checks')
import p4  # noqa: E402  (scrub, privacy_scan, print_pdf, schematic_netlist, run_drc, fmt_row)
import easyeda_fp  # noqa: E402  (E70 drawing: e70_edge_pads)

# F.Paste: JLCPCB cuts the assembly stencil from it (paste only on the JLCPCB parts; U1, J2, JP1 and the BT1 - contact
# pad have none).
# B.Paste is empty (one-sided assembly) but exported so that the set is complete.
FAB_LAYERS = 'F.Cu,B.Cu,F.Paste,B.Paste,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts'
STD_LIBS = ('Package_TO_SOT_SMD', 'Capacitor_SMD', 'Resistor_SMD', 'Diode_SMD')    # + every other library a part uses
SEVERITIES = {
    'missing_courtyard': 'error', 'courtyards_overlap': 'error', 'malformed_courtyard': 'error',
    'npth_inside_courtyard': 'error', 'items_not_allowed': 'error', 'text_height': 'error', 'text_thickness': 'error',
    'silk_over_copper': 'error', 'silk_edge_clearance': 'error', 'silk_overlap': 'error', 'track_dangling': 'error',
    'via_dangling': 'error', 'unconnected_items': 'error', 'hole_to_hole': 'error',
    'lib_footprint_issues': 'warning',
    'pth_inside_courtyard': 'ignore',   # checked by extra_checks with the spec allowlist (allow_pth_under)
    'lib_footprint_mismatch': 'warning', 'footprint_type_mismatch': 'ignore', 'footprint_filters_mismatch': 'ignore',
    'track_not_centered_on_via': 'ignore'}


class Spec:
    def __init__(self, path):
        self.path = Path(path).resolve()
        self.dir = self.out = self.path.parent
        self.data = json.loads(self.path.read_text())
        self.name = self.data['name']
        refs = [q['ref'] for q in self.data['parts']]
        if len(refs) != len(set(refs)):
            sys.exit('spec.json: parts placed twice: %s' % ' '.join(sorted({r for r in refs if refs.count(r) > 1})))
        self.netlist = json.loads((self.dir / self.data['netlist']).read_text())
        self.rules = self.data['rules']
        self.offset = self.data['page_offset']
        self.netclasses = self.netlist.get('netclasses', {})

    def file(self, ext):
        return self.dir / (self.name + ext)

    def pins(self):
        return {pin: net for net, pins in self.netlist['nets'].items() for pin in pins}

    def page(self, xy):
        return xy if isinstance(xy, str) else [round(xy[0] + self.offset[0], 4), round(xy[1] + self.offset[1], 4)]

    def net_class(self, net):
        return next((c for c, nets in self.netclasses.items() if net in nets), 'Default')

    def part_frame(self, ref):
        """Map a point in a placed part's own frame (footprint coordinates, rotation a multiple of 90 degrees, front side)
        to spec coordinates; KiCad turns a footprint counter-clockwise on the screen for a positive angle."""
        q = next(p for p in self.data['parts'] if p['ref'] == ref)
        (px, py), quarter = q['at'], int(round(q.get('rot', 0) / 90.0)) % 4
        if abs(q.get('rot', 0) - 90 * round(q.get('rot', 0) / 90.0)) > 1e-6:
            sys.exit('%s: part-relative areas need a rotation that is a multiple of 90 degrees' % ref)
        return lambda x, y: (px + [x, y, -x, -y][quarter], py + [y, -x, -y, x][quarter])

    def outline(self):
        """Board outline in spec coordinates: {'circle': (cx, cy, r)} (spec "circle": centre, diameter) or {'rect': (x1, y1,
        x2, y2), 'radius': corner radius}; 'bbox' (x1, y1, x2, y2) either way."""
        o = self.data['outline']
        if 'circle' in o:
            (cx, cy), r = o['circle']['center'], o['circle']['diameter'] / 2
            return {'circle': (cx, cy, r), 'bbox': (cx - r, cy - r, cx + r, cy + r)}
        return {'rect': tuple(o['rect']), 'radius': o.get('radius', 0), 'bbox': tuple(o['rect'])}


def kicad(spec, verbose=False):
    return KiCad(mounts=[spec.dir], verbose=verbose)


# ---------------------------------------------------------------- project files

def write_project(spec):
    pro = spec.file('.kicad_pro')
    data = json.loads(pro.read_text()) if pro.exists() else {}
    r = spec.rules
    size, drill = r['via']['size'], r['via']['drill']
    ds = data.setdefault('board', {}).setdefault('design_settings', {})
    ds.setdefault('rules', {}).update(
        min_clearance=r['clearance'], min_track_width=r['min_width'] if 'min_width' in r else 0.2,
        min_copper_edge_clearance=min([r['edge_clearance']] + list(r.get('edge_clearance_except', {}).values())),
        min_via_diameter=size, min_via_annular_width=r['annular_ring'],
        min_through_hole_diameter=drill, min_hole_to_hole=r['hole_to_hole'], min_hole_clearance=0.25,
        min_text_height=r['silk']['min_height'], min_text_thickness=r['silk']['min_thickness'],
        min_silk_clearance=r['silk'].get('edge_mm', 0.0),     # KiCad: silk to board edge and silk to silk, not silk to mask
        min_connection=0.2, solder_mask_to_copper_clearance=0.0, use_height_for_length_calcs=True)
    ds['rule_severities'] = dict(ds.get('rule_severities', {}), **SEVERITIES)
    ds['drc_exclusions'] = []
    ds['track_widths'] = [0.0] + sorted(set(r['track_width'].values()) | {0.3, 0.5})
    ds['via_dimensions'] = [{'diameter': 0.0, 'drill': 0.0}, {'diameter': size, 'drill': drill}]
    ds.setdefault('defaults', {}).update(silk_text_size_h=r['silk']['text_height'], silk_text_size_v=r['silk']['text_height'],
                                         silk_text_thickness=r['silk']['text_thickness'], silk_line_width=0.15,
                                         board_outline_line_width=0.05)
    zd = ds['defaults'].setdefault('zones', {})
    zd.update(min_clearance=r['zone']['clearance'], min_thickness=r['zone']['min_width'],
              thermal_relief_gap=r['zone']['thermal_gap'], thermal_relief_spoke_width=r['zone']['thermal_spoke'])
    base = (data.get('net_settings', {}).get('classes') or [{}])[0]
    classes = [dict(base, name='Default', clearance=r['class_clearance']['Default'], track_width=r['track_width']['Default'],
                    via_diameter=size, via_drill=drill, priority=2147483647)]
    for i, c in enumerate(sorted(spec.netclasses)):
        classes.append(dict(classes[0], name=c, priority=i, clearance=r['class_clearance'].get(c, r['clearance']),
                            track_width=r['track_width'].get(c, r['track_width']['Default'])))
    ns = data.setdefault('net_settings', {})
    ns.update(classes=classes, netclass_assignments=None, meta={'version': 5},
              netclass_patterns=[{'netclass': c, 'pattern': n} for c, nets in sorted(spec.netclasses.items()) for n in nets])
    data.setdefault('meta', {}).update(filename=pro.name, version=data.get('meta', {}).get('version', 3))
    data.get('pcbnew', {}).pop('last_paths', None)
    sch = data.setdefault('schematic', {})
    if not sch.get('top_level_sheets'):
        sch['top_level_sheets'] = [{'filename': spec.name + '.kicad_sch', 'name': spec.name, 'uuid': '00000000-0000-0000-0000-000000000000'}]
    sch.setdefault('drawing', {})
    erc = data.setdefault('erc', {})
    erc.setdefault('rule_severities', {}).update(lib_symbol_mismatch='warning', footprint_link_issues='warning')
    erc['erc_exclusions'] = []
    pro.write_text(json.dumps(data, indent=2, sort_keys=True) + '\n')


def write_dru(spec):
    r = spec.rules
    track = "(A.Type == 'Track' || A.Type == 'Arc')"
    out = ['(version 1)',
           '# Generated by tools/probe.py from spec.json; edit that file, not this one.',
           '# JLCPCB 2-layer standard process with margin: track/space >= %s, via %s/%s, annular >= %s,' % (
               r['clearance'], r['via']['drill'], r['via']['size'], r['annular_ring']),
           '# copper to edge >= %s, hole to hole >= %s, silk text >= %s high / %s stroke.' % (
               r['edge_clearance'], r['hole_to_hole'], r['silk']['min_height'], r['silk']['min_thickness'])]

    def rule(name, constraint, cond=None, layer=None):
        out.append('(rule "%s"%s%s\n  %s)' % (name, ' (layer "%s")' % layer if layer else '',
                                            '\n  (condition "%s")' % cond if cond else '', constraint))
    rule('clearance', '(constraint clearance (min %smm))' % r['clearance'])
    rule('RF line gap', '(constraint clearance (min %smm))' % r['class_clearance']['RF'], "A.hasNetclass('RF') || B.hasNetclass('RF')")
    rule('board edge', '(constraint edge_clearance (min %smm))' % r['edge_clearance'])
    for ref, mm_ in sorted(r.get('edge_clearance_except', {}).items()):   # parts allowed closer (a later rule wins)
        rule('board edge %s' % ref, '(constraint edge_clearance (min %smm))' % mm_, "A.memberOfFootprint('%s')" % ref)
    rule('track width', '(constraint track_width (min 0.2mm))', track)
    rule('track width Power', '(constraint track_width (min 0.3mm))', track + " && A.hasNetclass('Power')")
    rule('track width RF', '(constraint track_width (min 0.9mm))', track + " && A.hasNetclass('RF')")
    v = r['via']
    rule('via size', '(constraint via_diameter (min {0}mm) (max {0}mm)) (constraint hole_size (min {1}mm) (max {1}mm))'.format(v['size'], v['drill']),
         "A.Type == 'Via'")
    rule('annular ring', '(constraint annular_width (min %smm))' % r['annular_ring'])
    rule('hole to hole', '(constraint hole_to_hole (min %smm))' % r['hole_to_hole'])
    rule('hole to copper', '(constraint hole_clearance (min 0.25mm))')
    for layer in ('F.SilkS', 'B.SilkS'):
        rule('silk text %s' % layer, '(constraint text_height (min %smm)) (constraint text_thickness (min %smm))' % (
            r['silk']['min_height'], r['silk']['min_thickness']), None, layer)
    spec.file('.kicad_dru').write_text('\n'.join(out) + '\n')


def write_fp_lib_table(spec):
    used = {q['footprint'].split(':', 1)[0] for q in spec.netlist['parts'].values()} | \
        {q['fp'].split(':', 1)[0] for q in spec.data['parts'] if q.get('fp')}
    rows = [' (lib (name "Probe")(type "KiCad")(uri "${KIPRJMOD}/Probe.pretty")(options "")(descr "Probe board footprints"))']
    rows += [' (lib (name "%s")(type "KiCad")(uri "${KICAD10_FOOTPRINT_DIR}/%s.pretty")(options "")(descr ""))' % (n, n)
             for n in sorted((set(STD_LIBS) | used) - {'Probe'}, key=lambda n: (n not in STD_LIBS, STD_LIBS.index(n) if n in STD_LIBS else n))]
    (spec.dir / 'fp-lib-table').write_text('(fp_lib_table\n' + '\n'.join(rows) + '\n)\n')


def write_project_files(spec):
    write_project(spec)
    write_dru(spec)
    write_fp_lib_table(spec)


def write_box_model(spec, bm):
    """Plain VRML 2.0 box over a footprint's body outline: the housing size and position only, no detail.

    bm (spec.json "box_model"): name, rect [x1, y1, x2, y2] in footprint coordinates (mm, y down, as the KiCad
    fab outline), height (mm above the board), face "+y" / "-y" / "top" = mating side, drawn as a dark inset
    panel. KiCad reads VRML in units of 0.1 inch; the model y axis points up (footprint y down).
    Returns the model path for the footprint."""
    x1, y1, x2, y2 = bm['rect']
    h, face, u = bm['height'], bm.get('face', ''), 25.4 / 10
    xa, xb, ya, yb = x1, x2, -y2, -y1                 # model coordinates
    box = [(xa, ya, 0), (xb, ya, 0), (xb, yb, 0), (xa, yb, 0), (xa, ya, h), (xb, ya, h), (xb, yb, h), (xa, yb, h)]
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    k, e = 0.5, 0.02                                    # panel inset and offset in front of the face
    panel = {'+y': [(xa + k, ya - e, k), (xb - k, ya - e, k), (xb - k, ya - e, h - k), (xa + k, ya - e, h - k)],
             '-y': [(xb - k, yb + e, k), (xa + k, yb + e, k), (xa + k, yb + e, h - k), (xb - k, yb + e, h - k)],
             'top': [(xa + k, ya + k, h + e), (xb - k, ya + k, h + e), (xb - k, yb - k, h + e), (xa + k, yb - k, h + e)]}.get(face)

    def shape(pts, idx, rgb):
        return ['Shape {', ' appearance Appearance { material Material { diffuseColor %s specularColor 0.1 0.1 0.1 shininess 0.1 } }' % rgb,
                ' geometry IndexedFaceSet {', '  solid FALSE',
                '  coord Coordinate { point [ %s ] }' % ', '.join('%.4f %.4f %.4f' % (x / u, y / u, z / u) for x, y, z in pts),
                '  coordIndex [ %s ]' % ' '.join('%s -1' % ' '.join(str(i) for i in f) for f in idx), ' }', '}']
    out = ['#VRML V2.0 utf8',
           '# Generated by tools/probe.py from spec.json ("box_model" of %s). Plain box %.2f x %.2f mm, %.2f mm high (approximate),' % (
               bm['name'], x2 - x1, y2 - y1, h),
           '# over the KiCad footprint fab outline; the dark panel marks the mating side. Size and position only, not the real part.']
    out += shape(box, faces, '0.92 0.90 0.82')
    if panel:
        out += shape(panel, [(0, 1, 2, 3)], '0.12 0.12 0.12')
    d = spec.dir / 'Probe.3dshapes'
    d.mkdir(exist_ok=True)
    (d / (bm['name'] + '.wrl')).write_text('\n'.join(out) + '\n')
    return '${KIPRJMOD}/Probe.3dshapes/%s.wrl' % bm['name']


# ---------------------------------------------------------------- commands

def cmd_footprints(spec, k):
    return subprocess.run([sys.executable, '-I', str(HERE / 'easyeda_fp.py'), 'library', '--out', str(spec.dir)]).returncode


def cmd_sch(spec, k):
    rc = subprocess.run([sys.executable, '-I', str(HERE / 'schematic.py'), '--netlist', str(spec.dir / spec.data['netlist']),
                         '--out', str(spec.dir), '--name', spec.name]).returncode
    write_project_files(spec)
    return rc


def cmd_build(spec, k):
    (spec.dir / 'check').mkdir(exist_ok=True)
    board = spec.file('.kicad_pcb')
    write_project_files(spec)
    k.python(HERE / 'board_tasks.py', 'skeleton', board, spec.data.get('seed', 1), cwd=spec.dir)
    write_project_files(spec)              # the skeleton save writes a default project; put the rules back before the build
    pins, paths = spec.pins(), {}
    sch = p4.schematic_netlist(k, spec)
    if sch:
        paths = sch['paths']
        diff = sorted(q for q in set(pins) | set(sch['pins'])
                      if pins.get(q) != sch['pins'].get(q) and not str(sch['pins'].get(q, '')).startswith('unconnected-'))
        for q in diff:
            print('netlist/schematic mismatch: %s netlist=%s schematic=%s' % (q, pins.get(q), sch['pins'].get(q)))
        if diff:
            return 1
        for q, n in sch['pins'].items():
            pins.setdefault(q, n)          # no-connect pins carry KiCad's unconnected-(...) nets, as after "Update PCB"
    parts = []
    nl = spec.netlist['parts']
    for q in spec.data['parts']:
        if q['ref'] not in nl and not q.get('board_only'):
            print('spec part %s is not in the netlist (mark board-only parts such as mounting holes "board_only")' % q['ref'])
            return 1
        # board-only parts (mounting holes): footprint, value and pad nets from spec.json, not in the schematic
        src = nl.get(q['ref']) or {'footprint': q['fp'], 'value': q.get('value', q['fp'].split(':', 1)[1])}
        for num, n in q.get('pins', {}).items():
            pins['%s.%s' % (q['ref'], num)] = n
        part = dict(q, fp=src['footprint'], value=src['value'], path=paths.get(q['ref']), at=spec.page(q['at']),
                    mpn=src.get('mpn', ''), lcsc=src.get('lcsc', ''), maker=src.get('maker', ''))
        if 'ref_text' in q:
            part['ref_text'] = dict(q['ref_text'])
            if 'at' in part['ref_text']:
                part['ref_text']['at'] = spec.page(part['ref_text']['at'])
        if 'box_model' in q:
            part['model'] = write_box_model(spec, q['box_model'])
        parts.append(part)
    models = {Path(q['model']).name for q in parts if q.get('model')}
    for f in (spec.dir / 'Probe.3dshapes').glob('*.wrl'):          # box models of earlier revisions
        if f.name not in models:
            f.unlink()
    missing = sorted(set(nl) - {q['ref'] for q in parts})
    if missing:
        print('netlist parts without a placement:', ' '.join(missing))
        return 1
    r = spec.rules
    ol = spec.outline()
    if 'circle' in ol:
        outline = {'circle': spec.page(ol['circle'][:2]) + [ol['circle'][2]]}
    else:
        outline = {'rect': spec.page(ol['rect'][:2]) + spec.page(ol['rect'][2:]), 'radius': ol['radius']}
    st = json.loads(json.dumps(spec.data.get('stitching', {})))
    for e in st.get('exclude', []):
        if 'part' in e:                   # relative to a part (its centre and rotation, multiples of 90 degrees)
            to_spec = spec.part_frame(e['part'])
            if 'rect' in e:
                (ax, ay), (bx, by) = to_spec(*e['rect'][:2]), to_spec(*e['rect'][2:])
                e['rect'] = [min(ax, bx), min(ay, by), max(ax, bx), max(ay, by)]
            if 'circle' in e:
                e['circle'] = list(to_spec(*e['circle'][:2])) + [e['circle'][2]]
        if 'rect' in e:
            e['rect'] = spec.page(e['rect'][:2]) + spec.page(e['rect'][2:])
        if 'circle' in e:
            e['circle'] = spec.page(e['circle'][:2]) + [e['circle'][2]]
    keepouts = []
    for ks in spec.data.get('keepouts', []):
        ko = dict(ks)
        to_spec = spec.part_frame(ko['part']) if 'part' in ko else (lambda x, y: (x, y))
        if 'circle' in ko:
            ko['circle'] = spec.page(list(to_spec(*ko['circle'][:2]))) + [ko['circle'][2]]
        if 'poly' in ko:
            ko['poly'] = [spec.page(list(to_spec(*q))) for q in ko['poly']]
        keepouts.append(ko)
    if 'rf_fence' in st:
        st['rf_fence']['net'] = '/RF'
    st['net'] = '/GND'
    job = {'board': str(board), 'seed': spec.data.get('seed', 1), 'title': spec.data.get('title', ''),
           'revision': spec.data.get('revision', ''), 'comments': spec.data.get('comments', []),
           'outline': outline,
           'libraries': {'Probe': str(spec.dir / 'Probe.pretty')}, 'parts': parts, 'pins': pins,
           'routes': [dict(t, points=[spec.page(q) for q in t['points']],
                           width=t.get('width', r['track_width'].get(spec.net_class(t['net']), r['track_width']['Default'])))
                      for t in spec.data['routes']],
           'vias': [dict(v, at=spec.page(v['at'])) for v in spec.data.get('vias', [])], 'via': r['via'],
           'silk': [dict(s, at=spec.page(s['at'])) for s in spec.data.get('silk', [])],
           'zones': spec.data.get('zones', []), 'zone': r['zone'], 'keepouts': keepouts, 'stitching': st, 'hole_to_hole': r['hole_to_hole'],
           'edge_clearance': r['edge_clearance'], 'clearance': r['clearance'],
           'text_height': r['silk']['text_height'], 'text_thickness': r['silk']['text_thickness']}
    jobfile = spec.dir / 'check' / 'build-job.json'
    jobfile.write_text(json.dumps(job, indent=1))
    try:
        print(k.python(HERE / 'board_tasks.py', 'build', jobfile, cwd=spec.dir).stdout.strip())
    finally:
        jobfile.unlink()
    write_project_files(spec)
    # refill the zones with KiCad's DRC engine so the fill honours the custom rules (RF line gap 0.25 mm)
    tmp = spec.dir / 'check' / 'build-refill.json'
    k.cli('pcb', 'drc', '--refill-zones', '--save-board', '--format', 'json', '-o', tmp, board, cwd=spec.dir)
    tmp.unlink(missing_ok=True)
    write_project_files(spec)
    spec.file('.kicad_prl').unlink(missing_ok=True)
    leaks = p4.privacy_scan([board, spec.file('.kicad_pro'), spec.file('.kicad_dru'), spec.dir / 'fp-lib-table'])
    return 1 if leaks else 0


def report(spec, k):
    out = spec.dir / 'check' / 'geometry.json'
    k.python(HERE / 'board_tasks.py', 'report', spec.file('.kicad_pcb'), out, spec.offset[0], spec.offset[1], cwd=spec.dir)
    return json.loads(out.read_text())


def point_in_ring(x, y, ring):
    inside = False
    for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def in_fill(x, y, polys):
    return any(point_in_ring(x, y, rings[0]) and not any(point_in_ring(x, y, h) for h in rings[1:]) for rings in polys)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def extra_checks(spec, g):
    v, info = [], {}
    r = spec.rules
    # outline
    ol = spec.outline()
    x1, y1, x2, y2 = ol['bbox']
    info['board_mm'] = 'diameter %.2f' % (x2 - x1) if 'circle' in ol else '%.2f x %.2f' % (x2 - x1, y2 - y1)
    # every netlist part on the board, with the netlist footprint
    fps = {f['ref']: f for f in g['footprints']}
    for ref, part in spec.netlist['parts'].items():
        if ref not in fps:
            v.append({'check': 'missing_part', 'msg': '%s not on the board' % ref})
        elif fps[ref]['fpid'] != part['footprint']:
            v.append({'check': 'footprint_id', 'msg': '%s is %s, netlist says %s' % (ref, fps[ref]['fpid'], part['footprint'])})
    # silk text: size (also a KiCad rule), and the stroked glyphs (KiCad's effective text shape, not the text box, which
    # includes the line spacing and is not centred on the glyphs) inside the rounded board outline and away from every
    # solder mask opening on the same side. KiCad 10's DRC (silk_over_copper) flags silk that overlaps a mask opening,
    # also of the footprint's own pads, but applies no margin there: min_silk_clearance (set to edge_mm) is used for
    # silk to board edge and silk to silk only (tried: at 0.2 mm KiCad flags the J2 labels against the edge, not against
    # their pads 0.157 mm away). This check adds the margin to the pads for the text.
    sk = r['silk']
    m_edge, m_pad = sk.get('edge_mm', 0.15), sk.get('pad_mm', 0.15)
    worst = {}
    for t in g['texts']:
        if 'Silk' not in t['layer']:
            continue
        name = '"%s"%s' % (t['text'], ' (%s)' % t['owner'] if t.get('owner') else '')
        if t['height'] < sk['min_height'] - 1e-6 or t['thickness'] < sk['min_thickness'] - 1e-6:
            v.append({'check': 'silk_text', 'msg': '%s %.2f/%.2f mm' % (name, t['height'], t['thickness']), 'at': t['at']})
        gx1, gy1, gx2, gy2 = t['glyph']
        de = min(outline_inset(x, y, ol) for x in (gx1, gx2) for y in (gy1, gy2))
        if de < worst.get('edge', (99,))[0]:
            worst['edge'] = (de, name)
        if de < m_edge - 1e-4:
            v.append({'check': 'silk_text_edge', 'msg': '%s glyphs %.3f mm from the board edge (want >= %.2f)' % (name, de, m_edge),
                      'at': t['at']})
        box = [(gx1, gy1), (gx2, gy1), (gx2, gy2), (gx1, gy2)]
        side = t['layer'][0]                                        # F.Silkscreen -> F.Mask, B.Silkscreen -> B.Mask
        for q in g['pads']:
            for poly in q.get('mask', {}).get(side, []):
                ring = poly[0]
                if min(x for x, _ in ring) > gx2 + 1 or max(x for x, _ in ring) < gx1 - 1 or \
                        min(y for _, y in ring) > gy2 + 1 or max(y for _, y in ring) < gy1 - 1:
                    continue
                dp = ring_ring_dist(box, ring)
                if dp < worst.get('pad', (99,))[0]:
                    worst['pad'] = (dp, '%s to %s.%s' % (name, q['ref'], q['num']))
                if dp < m_pad - 1e-4:
                    v.append({'check': 'silk_text_pad', 'msg': '%s glyphs %.3f mm from the %s.%s mask opening (want >= %.2f)' % (
                        name, dp, q['ref'], q['num'], m_pad), 'at': t['at']})
    info['silk_text_min_mm'] = ', '.join('%s %.3f %s' % (k, worst[k][0], worst[k][1]) for k in ('edge', 'pad') if k in worst)
    rv, rinfo = rf_checks(spec, g)
    v += rv
    info.update(rinfo)
    # plated holes inside another footprint's courtyard (KiCad's pth_inside_courtyard, with the spec allowlist)
    allow = {k: set(v['parts']) for k, v in spec.data.get('allow_pth_under', {}).items()}
    for f in g['footprints']:
        for q in g['pads']:
            if q['ref'] == f['ref'] or q['drill'][0] <= 0 or q['ref'] in allow.get(f['ref'], ()):
                continue
            x, y, hr = q['at'][0], q['at'][1], max(q['drill']) / 2
            for poly in f['courtyard']:
                ring = poly[0]
                edge = min(seg_dist(x, y, *ring[i], *ring[(i + 1) % len(ring)]) for i in range(len(ring)))
                if point_in_ring(x, y, ring) or edge < hr:
                    v.append({'check': 'pth_inside_courtyard', 'msg': '%s.%s hole inside the courtyard of %s' % (q['ref'], q['num'], f['ref']),
                              'at': q['at']})
                    break
    under = sorted({'%s.%s' % (q['ref'], q['num']) for f in g['footprints'] for q in g['pads'] if q['ref'] in allow.get(f['ref'], ())
                    and any(point_in_ring(q['at'][0], q['at'][1], poly[0]) for poly in f['courtyard'])})
    if under:
        info['pth_under_allowed'] = ' '.join(under)
    info['vias'] = len(g['vias'])
    info['stitching_vias'] = len([w for w in g['vias'] if w['net'] == '/GND'])
    info['footprints'] = '%d (%d back)' % (len(g['footprints']), len([f for f in g['footprints'] if f['back']]))
    lv, linfo = layout_checks(spec, g)
    return v + lv, dict(info, **linfo)


def outline_inset(x, y, ol):
    """Distance from a point to the edge of the board outline (Spec.outline(): circle, or rectangle with rounded
    corners), negative outside."""
    if 'circle' in ol:
        cx, cy, r = ol['circle']
        return r - math.hypot(x - cx, y - cy)
    (x1, y1, x2, y2), rad = ol['rect'], ol['radius']
    cx, cy = min(max(x, x1 + rad), x2 - rad), min(max(y, y1 + rad), y2 - rad)
    if rad > 0 and cx != x and cy != y:                       # in a corner square: distance to the arc
        return rad - math.hypot(x - cx, y - cy)
    return min(x - x1, x2 - x, y - y1, y2 - y)


def rect_dist(x, y, rect):
    """Distance from a point to an axis-parallel rectangle [x1, y1, x2, y2] (0 inside)."""
    return math.hypot(max(rect[0] - x, 0, x - rect[2]), max(rect[1] - y, 0, y - rect[3]))


def side_dist(px, py, nx, ny, segs):
    """Distance from (px, py) to the nearest of the segments, counting only their parts in the half-plane
    n . (q - p) >= 0 (one side of the RF track)."""
    best = 99.0
    for (ax, ay), (bx, by) in segs:
        da, db = nx * (ax - px) + ny * (ay - py), nx * (bx - px) + ny * (by - py)
        if da < 0 and db < 0:
            continue
        if da < 0 or db < 0:                                    # clip the segment at the half-plane boundary
            k = da / (da - db)
            cx, cy = ax + (bx - ax) * k, ay + (by - ay) * k
            ax, ay, bx, by = (cx, cy, bx, by) if da < 0 else (ax, ay, cx, cy)
        best = min(best, seg_dist(px, py, ax, ay, bx, by))
    return best


def rf_checks(spec, g):
    """The RF line from U1 ANT to J1 (any number of segments on F.Cu and B.Cu joined by vias): track width; on every
    segment the gap to the ground copper of its own layer on both sides (0.25..0.6 mm: a grounded coplanar waveguide)
    and a ground fill on the opposite layer under it (reference plane); ground fence vias near every layer's segments;
    total length and layer changes; and no RF copper under the metal body of a part listed in checks.rf.body_keepout
    (J1's grounded base on the front solder mask), apart from that part's own RF pad."""
    v, info = [], {}
    r = spec.rules
    ck = spec.data.get('checks', {}).get('rf', {})
    clear = r['class_clearance']['RF']
    rf = [t for t in g['tracks'] if t['net'] == '/RF']
    rf_vias = [w for w in g['vias'] if w['net'] == '/RF']
    rf_pads = [q for q in g['pads'] if q['net'] == '/RF']
    if not rf:
        return [{'check': 'rf_line', 'msg': 'no RF tracks'}], info
    width = min(t['width'] for t in rf)
    if width < 0.9:
        v.append({'check': 'rf_width', 'msg': 'RF track narrower than 0.9 mm'})
    fills = {z['layer']: z['filled'] for z in g['zones'] if z['net'] == '/GND'}
    other = {'F.Cu': 'B.Cu', 'B.Cu': 'F.Cu'}
    # ground copper outlines per layer: fill polygon edges, GND pad outlines on the layer, GND vias (octagons)
    gnd = {}
    for layer in ('F.Cu', 'B.Cu'):
        segs = [(ring[i], ring[(i + 1) % len(ring)]) for poly in fills.get(layer, []) for ring in poly for i in range(len(ring))]
        for q in g['pads']:
            if q['net'] == '/GND':
                for poly in q.get('copper', {}).get(layer[0], []):
                    ring = poly[0]
                    segs += [(ring[i], ring[(i + 1) % len(ring)]) for i in range(len(ring))]
        for w in g['vias']:
            if w['net'] == '/GND':
                rr = w['size'] / 2
                ring = [(w['at'][0] + rr * math.cos(a * math.pi / 4), w['at'][1] + rr * math.sin(a * math.pi / 4)) for a in range(8)]
                segs += [(ring[i], ring[(i + 1) % 8]) for i in range(8)]
        gnd[layer] = segs
    # launch areas: RF pads wider than the track (J1 centre pin, on both layers) and the layer-change vias; the gap is
    # measured where the line is a plain track, the reference plane wherever the other layer is not RF copper
    wide = [(q['at'], max(q['bbox']) / 2 + clear + 0.05) for q in rf_pads if min(q['bbox']) > width]
    ref_skip = [(q['at'], max(q['bbox']) / 2 + clear + 0.05) for q in rf_pads if q['layers'] == 'both'] + \
               [(w['at'], max(w['size'] / 2, width / 2) + clear + 0.05) for w in rf_vias]
    near = lambda x, y, zones: any(math.hypot(x - c[0], y - c[1]) < rr for c, rr in zones)
    gaps, unref, samples, length = {}, {}, {}, {}
    for t in rf:
        (ax, ay), (bx, by) = t['start'], t['end']
        L = math.hypot(bx - ax, by - ay)
        layer = t['layer']
        length[layer] = length.get(layer, 0) + L
        if L < 1e-6:
            continue
        ux, uy = (bx - ax) / L, (by - ay) / L
        n = max(1, int(L / 0.05))                              # 0.05 mm steps: the gap changes quickly at the pads
        for i in range(n + 1):
            x, y = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
            if not near(x, y, ref_skip):
                samples[layer] = samples.get(layer, 0) + 1
                if not in_fill(x, y, fills.get(other[layer], [])):
                    unref[layer] = unref.get(layer, 0) + 1
            if not near(x, y, wide):
                for sgn in (1, -1):
                    d = side_dist(x, y, -uy * sgn, ux * sgn, gnd[layer])
                    gaps.setdefault(layer, []).append(round(d - t['width'] / 2, 3))
    for layer in sorted(unref):
        v.append({'check': 'rf_reference', 'msg': '%d of %d RF samples on %s have no ground fill under them on %s' % (
            unref[layer], samples[layer], layer, other[layer])})
    for layer in sorted(length):
        if layer not in gaps:
            v.append({'check': 'rf_gap', 'msg': 'no gap samples on the %s RF segments' % layer})
    for layer, gl in sorted(gaps.items()):
        info['rf_gap_%s_mm' % layer.split('.')[0]] = '%.3f..%.3f' % (min(gl), max(gl))
        if min(gl) < clear - 0.01 or max(gl) > 0.6:
            v.append({'check': 'rf_gap', 'msg': 'RF line gap to %s ground %.3f..%.3f mm (want %.2f..0.6 on both sides)' % (
                layer, min(gl), max(gl), clear)})
    # fence: ground vias near the line, in total and next to every layer's segments
    rad = ck.get('fence_radius_mm', 1.6)
    close = lambda w, ts: any(seg_dist(w['at'][0], w['at'][1], *t['start'], *t['end']) < rad for t in ts)
    fence = [w for w in g['vias'] if w['net'] == '/GND' and close(w, rf)]
    per_layer = {layer: len([w for w in fence if close(w, [t for t in rf if t['layer'] == layer])]) for layer in length}
    info['rf_fence_vias'] = '%d (%s)' % (len(fence), ', '.join('%s %d' % kv for kv in sorted(per_layer.items())))
    need = ck.get('fence_vias_min', 8)
    if len(fence) < need:
        v.append({'check': 'rf_fence', 'msg': 'only %d ground vias within %.1f mm of the RF line (want %d)' % (len(fence), rad, need)})
    for layer, k in sorted(per_layer.items()):
        if k < ck.get('fence_vias_per_layer_min', 0):
            v.append({'check': 'rf_fence', 'msg': 'only %d ground vias within %.1f mm of the %s RF segments (want %d)' % (
                k, rad, layer, ck['fence_vias_per_layer_min'])})
    # length and layer changes
    total = sum(length.values())
    info['rf_length_mm'] = '%.2f (%s, %d via%s)' % (total, ' + '.join('%s %.2f' % (l_, length[l_]) for l_ in sorted(length)),
                                                     len(rf_vias), '' if len(rf_vias) == 1 else 's')
    if total > ck.get('max_length_mm', 99) + 1e-6:
        v.append({'check': 'rf_length', 'msg': 'RF line %.2f mm long (want <= %.1f)' % (total, ck['max_length_mm'])})
    if len(rf_vias) > ck.get('max_vias', 99):
        v.append({'check': 'rf_length', 'msg': '%d RF vias (want <= %d)' % (len(rf_vias), ck['max_vias'])})
    # no RF copper under a grounded metal body (except the part's own RF pad)
    fps = {f['ref']: f for f in g['footprints']}
    for kb in ck.get('body_keepout', []):
        (cx, cy), (hx, hy) = fps[kb['ref']]['at'], kb['half']
        if round(fps[kb['ref']]['rot']) % 180 == 90:
            hx, hy = hy, hx
        body = [cx - hx, cy - hy, cx + hx, cy + hy]
        own = [(q['at'], max(q['bbox']) / 2) for q in rf_pads if q['ref'] == kb['ref']]
        under, ends, step = 0.0, 0, 0.05
        for t in rf:
            if t['layer'] not in kb['layers']:
                continue
            (ax, ay), (bx, by) = t['start'], t['end']
            n = max(1, int(math.hypot(bx - ax, by - ay) / step))
            for i in range(n):                                    # track centre line in steps (copper reach: half width)
                x, y = ax + (bx - ax) * (i + 0.5) / n, ay + (by - ay) * (i + 0.5) / n
                if rect_dist(x, y, body) < t['width'] / 2 and not near(x, y, own):
                    under += math.hypot(bx - ax, by - ay) / n
            ends += sum(1 for x, y in (t['start'], t['end']) if rect_dist(x, y, body) < t['width'] / 2 and not near(x, y, own))
        bad_vias = [w for w in rf_vias if rect_dist(w['at'][0], w['at'][1], body) < w['size'] / 2]
        info['rf_under_%s_mm' % kb['ref']] = round(under, 2)
        if under > 0.01 or ends or bad_vias:
            v.append({'check': 'rf_under_body', 'msg': '%.2f mm of RF track%s%s on %s under the %s body (+/-%.1f x %.1f mm)' % (
                under, ' (%d track end(s))' % ends if ends else '', ' and %d RF via(s)' % len(bad_vias) if bad_vias else '',
                '/'.join(kb['layers']), kb['ref'], hx, hy)})
    return v, info


def ring_dist(x, y, ring):
    """Distance from a point to a closed polygon outline, 0 inside."""
    if point_in_ring(x, y, ring):
        return 0.0
    return min(seg_dist(x, y, *ring[i], *ring[(i + 1) % len(ring)]) for i in range(len(ring)))


def pad_rect(q):
    (x, y), (w, h) = q['at'], q['bbox']
    return [(x - w / 2, y - h / 2), (x + w / 2, y - h / 2), (x + w / 2, y + h / 2), (x - w / 2, y + h / 2)]


def u1_exposed_pads(g, u1):
    """The part of each U1 pad outside the 10 x 10 mm module body (where the iron touches), as rectangles. The
    module is square, so this holds for any multiple of 90 degrees."""
    (ux, uy), h, res = u1['at'], easyeda_fp.E70_SIZE / 2, []
    for q in g['pads']:
        if q['ref'] != 'U1':
            continue
        (x, y), (w, hh) = q['at'], q['bbox']
        x1, y1, x2, y2 = x - w / 2 - ux, y - hh / 2 - uy, x + w / 2 - ux, y + hh / 2 - uy
        if x1 < -h:
            x2 = min(x2, -h)
        elif x2 > h:
            x1 = max(x1, h)
        elif y1 < -h:
            y2 = min(y2, -h)
        elif y2 > h:
            y1 = max(y1, h)
        res.append([(ux + x1, uy + y1), (ux + x2, uy + y1), (ux + x2, uy + y2), (ux + x1, uy + y2)])
    return res


def segs_cross(p1, p2, p3, p4):
    """True if segments p1-p2 and p3-p4 intersect (touching counts)."""
    def orient(a, b, c):
        v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        return 0 if abs(v) < 1e-12 else (1 if v > 0 else -1)

    def on_seg(a, b, c):
        return min(a[0], b[0]) - 1e-9 <= c[0] <= max(a[0], b[0]) + 1e-9 and min(a[1], b[1]) - 1e-9 <= c[1] <= max(a[1], b[1]) + 1e-9
    o1, o2, o3, o4 = orient(p1, p2, p3), orient(p1, p2, p4), orient(p3, p4, p1), orient(p3, p4, p2)
    if o1 != o2 and o3 != o4:
        return True
    return (o1 == 0 and on_seg(p1, p2, p3)) or (o2 == 0 and on_seg(p1, p2, p4)) or \
        (o3 == 0 and on_seg(p3, p4, p1)) or (o4 == 0 and on_seg(p3, p4, p2))


def ring_ring_dist(a, b):
    """Distance between two closed polygons, 0 if they overlap: a vertex of one inside the other, or two edges crossing
    (a plus-shaped overlap has no vertex inside the other polygon); otherwise the vertex-to-edge minimum both ways,
    which is exact for disjoint polygons."""
    if any(point_in_ring(x, y, b) for x, y in a) or any(point_in_ring(x, y, a) for x, y in b):
        return 0.0
    ea, eb = list(zip(a, a[1:] + a[:1])), list(zip(b, b[1:] + b[:1]))
    if any(segs_cross(p1, p2, p3, p4) for p1, p2 in ea for p3, p4 in eb):
        return 0.0
    return min(min(ring_dist(x, y, b) for x, y in a), min(ring_dist(x, y, a) for x, y in b))


def layout_checks(spec, g):
    """Hand-soldering access to U1, JLCPCB assembly constraints, connector faces and the pogo clamp."""
    v, info = [], {}
    ck = spec.data.get('checks', {})
    x1, y1, x2, y2 = spec.outline()['bbox']
    fps = {f['ref']: f for f in g['footprints']}
    nl = spec.netlist['parts']
    # no via in the U1 courtyard (module outline and the iron access strips beyond the pad rows)
    u1 = fps['U1']['courtyard'][0][0]
    bad = [w for w in g['vias'] if ring_dist(w['at'][0], w['at'][1], u1) < w['size'] / 2]
    for w in bad:
        v.append({'check': 'via_in_u1_keepout', 'msg': '%s via inside the U1 courtyard / iron access strip' % w['net'], 'at': w['at']})
    info['u1_keepout_vias'] = len(bad)
    # tall JLCPCB parts away from the U1 pads
    tp = ck.get('tall_parts', {})
    u1pads = [pad_rect(q) for q in g['pads'] if q['ref'] == 'U1']
    dists = []
    refs = tp.get('refs', [])
    for ref in refs:                          # a list (all at min_mm) or {ref: min_mm} for taller parts further away
        want = refs[ref] if isinstance(refs, dict) else tp['min_mm']
        d = min(ring_ring_dist(poly[0], pr) for poly in fps[ref]['courtyard'] for pr in u1pads)
        dists.append('%s %.2f' % (ref, d))
        if d < want - 1e-6:
            v.append({'check': 'tall_part_near_u1', 'msg': '%s courtyard %.2f mm from a U1 pad (want >= %.1f)' % (ref, d, want)})
    if dists:
        info['tall_parts_to_u1_pads_mm'] = ', '.join(dists)
    # every part that is on the board before U1 is soldered (placed by JLCPCB) and at least 1.5 mm high must be in the list
    for q in spec.data['parts']:
        h = q.get('height', q.get('box_model', {}).get('height'))
        if tp and nl.get(q['ref'], {}).get('assembly') == 'JLC' and h is not None and h >= 1.5 and q['ref'] not in refs:
            v.append({'check': 'tall_part_near_u1', 'msg': '%s (%.1f mm high, placed by JLCPCB) is not in checks.tall_parts' % (q['ref'], h)})
    # every JLCPCB part away from the exposed part (outside the module body) of every U1 pad: the iron access at the
    # module corners, where the U1 courtyard (a cross: body + strips across the pad rows) leaves room for parts
    ia = ck.get('iron_access')
    jlc = sorted(r for r, q in nl.items() if q.get('assembly') == 'JLC')
    if ia:
        exposed = u1_exposed_pads(g, fps['U1'])
        near = []
        for ref in jlc:
            pd = min(ring_ring_dist(pad_rect(q), e) for q in g['pads'] if q['ref'] == ref for e in exposed)
            cd = min(ring_ring_dist(poly[0], e) for poly in fps[ref]['courtyard'] for e in exposed)
            near.append((pd, cd, ref))
            if pd < ia['pad_mm'] - 1e-6 or cd < ia['courtyard_mm'] - 1e-6:
                v.append({'check': 'iron_access', 'msg': '%s pad %.2f mm / courtyard %.2f mm from the exposed part of a U1 pad '
                          '(want >= %.2f / %.2f)' % (ref, pd, cd, ia['pad_mm'], ia['courtyard_mm'])})
        info['jlc_parts_to_u1_exposed_pads_mm'] = ', '.join('%s %.2f/%.2f' % (r, p_, c_) for p_, c_, r in sorted(near)[:5]) + \
            ' (pad/courtyard, closest 5)'
    # solder paste only on the JLCPCB parts (the stencil): none on the hand-soldered parts and the copper-only features
    pasted = {q['ref'] for q in g['pads'] if q.get('paste')}
    for ref in sorted(pasted - set(jlc)):
        v.append({'check': 'paste', 'msg': '%s has solder paste openings but is not placed by JLCPCB' % ref})
    for ref in sorted(set(jlc) - pasted):
        v.append({'check': 'paste', 'msg': '%s is placed by JLCPCB but has no solder paste openings' % ref})
    info['paste_pads'] = '%d (on %s only)' % (len([q for q in g['pads'] if q.get('paste')]), ', '.join(sorted(pasted, key=ref_key)))
    # JLCPCB parts: front side, SMD only
    for ref in jlc:
        if fps[ref]['back']:
            v.append({'check': 'jlc_side', 'msg': '%s is a JLCPCB part on the back (one-sided assembly)' % ref})
        if any(q['drill'][0] > 0 for q in g['pads'] if q['ref'] == ref):
            v.append({'check': 'jlc_smd', 'msg': '%s has through-hole pads' % ref})
    info['jlc_parts'] = ' '.join(jlc)
    # connector mating faces at their board edges (box model face, footprint coordinates, rotated like KiCad)
    parts = {q['ref']: q for q in spec.data['parts']}
    for ref, edge in sorted(ck.get('edge_faces', {}).items()):
        q = parts[ref]
        bm = q['box_model']
        yf = bm['rect'][3] if bm.get('face') == '+y' else bm['rect'][1]
        a = math.radians(q.get('rot', 0))
        fx, fy = q['at'][0] + yf * math.sin(a), q['at'][1] + yf * math.cos(a)
        d = {'left': fx - x1, 'right': x2 - fx, 'top': fy - y1, 'bottom': y2 - fy}[edge]
        info['%s_face_to_%s_edge_mm' % (ref, edge)] = round(d, 2)
        if not 0 <= d <= 1.0:
            v.append({'check': 'connector_face', 'msg': '%s mating face %.2f mm from the %s edge (want 0..1.0)' % (ref, d, edge)})
    # pogo clamp over the J2 edge: no through-hole leg tails (J1) within its depth
    cl = ck.get('clamp')
    if cl:
        holes = [q for q in g['pads'] if q['drill'][0] > 0]
        far = {'top': lambda q: q['at'][1] - q['drill'][0] / 2 - y1, 'bottom': lambda q: y2 - q['at'][1] - q['drill'][0] / 2,
               'left': lambda q: q['at'][0] - q['drill'][0] / 2 - x1, 'right': lambda q: x2 - q['at'][0] - q['drill'][0] / 2}[cl['edge']]
        dmin = min(far(q) for q in holes) if holes else 99
        info['tht_holes_to_clamp_edge_mm'] = round(dmin, 2)
        for q in holes:
            if far(q) < cl['depth']:
                v.append({'check': 'clamp_area', 'msg': '%s.%s hole %.1f mm from the %s edge (clamp depth %.1f)' % (
                    q['ref'], q['num'], far(q), cl['edge'], cl['depth']), 'at': q['at']})
        j2 = [pad_rect(q) for q in g['pads'] if q['ref'] == 'J2']
        if j2 and holes:
            info['tht_holes_to_j2_pads_mm'] = round(min(ring_dist(q['at'][0], q['at'][1], r) - q['drill'][0] / 2 for q in holes for r in j2), 2)
    rv, rinfo = round_board_checks(spec, g, fps)
    v += rv
    info.update(rinfo)
    info['board_limits'] = '; '.join('%s: %s' % kv for kv in spec.data['outline'].get('limits', {}).items())
    return v, info


def seg_seg_dist(a, b, c, d):
    """Distance between the segments a-b and c-d (0 if they cross)."""
    if segs_cross(a, b, c, d):
        return 0.0
    return min(seg_dist(a[0], a[1], c[0], c[1], d[0], d[1]), seg_dist(b[0], b[1], c[0], c[1], d[0], d[1]),
               seg_dist(c[0], c[1], a[0], a[1], b[0], b[1]), seg_dist(d[0], d[1], a[0], a[1], b[0], b[1]))


def ring_seg_dist(ring, a, b):
    """Distance between a closed polygon and the segment a-b, 0 if they touch or a lies inside the polygon."""
    if point_in_ring(a[0], a[1], ring) or any(segs_cross(p1, p2, a, b) for p1, p2 in zip(ring, ring[1:] + ring[:1])):
        return 0.0
    return min(min(seg_dist(x, y, a[0], a[1], b[0], b[1]) for x, y in ring), ring_dist(a[0], a[1], ring), ring_dist(b[0], b[1], ring))


def round_board_checks(spec, g, fps):
    """Every courtyard inside the board outline; the parts in checks.outer_ring outside a central circle (a round board:
    the housing is closest to the board there); the cell's way out of its holder to the board edge (checks.battery_slot:
    the swept band of the cell disc) free of every other courtyard (screw heads included: the mounting hole courtyards);
    and the stack height (tallest part per side from spec "height" or the box model height, plus the board)."""
    v, info = [], {}
    ck = spec.data.get('checks', {})
    ol = spec.outline()
    io = ck.get('inside_outline')                   # {"min_mm": ..., "except": [refs whose courtyard may cross the edge]}
    if io:
        worst = (99.0, '')
        for f in g['footprints']:
            if f['ref'] in io.get('except', []):
                continue
            d = min((outline_inset(x, y, ol) for poly in f['courtyard'] for x, y in poly[0]), default=99.0)
            worst = min(worst, (d, f['ref']))
            if d < io.get('min_mm', 0.0) - 1e-6:
                v.append({'check': 'outside_outline', 'msg': '%s courtyard %.2f mm inside the board edge (want >= %.2f)' % (
                    f['ref'], d, io.get('min_mm', 0.0))})
        if worst[1]:
            info['courtyard_to_edge_min_mm'] = '%.2f %s' % worst
    ring = ck.get('outer_ring')
    if ring and 'circle' in ol:
        # connectors on the outer ring: outside the central circle, at the board edge (edge_max_mm: the courtyard's outermost
        # point at most this far inside the edge) and spread round the circle (min_spread_deg between neighbours)
        cx, cy, rr = ol['circle']
        dists, gaps, angles = [], [], []
        for ref in ring['refs']:
            d = min(ring_dist(cx, cy, poly[0]) for poly in fps[ref]['courtyard'])
            dists.append('%s %.2f' % (ref, d))
            if d < ring['min_radius_mm'] - 1e-6:
                v.append({'check': 'outer_ring', 'msg': '%s courtyard %.2f mm from the board centre (want >= %.1f, outside the central %.0f mm circle)' % (
                    ref, d, ring['min_radius_mm'], 2 * ring['min_radius_mm'])})
            gap = rr - max(math.hypot(x - cx, y - cy) for poly in fps[ref]['courtyard'] for x, y in poly[0])
            gaps.append('%s %.2f' % (ref, gap))
            if gap > ring.get('edge_max_mm', 99) + 1e-6:
                v.append({'check': 'outer_ring', 'msg': '%s courtyard %.2f mm inside the board edge (want <= %.1f: at the edge)' % (ref, gap, ring['edge_max_mm'])})
            if gap < ring.get('edge_min_mm', -99) - 1e-6:          # room for the mated plug inside the bore
                v.append({'check': 'outer_ring', 'msg': '%s courtyard %.2f mm inside the board edge (want >= %.1f: room for the plug)' % (ref, gap, ring['edge_min_mm'])})
            fx, fy = fps[ref]['at']
            angles.append((math.degrees(math.atan2(fy - cy, fx - cx)) % 360, ref))
        angles.sort()
        seps = [((angles[(i + 1) % len(angles)][0] - a) % 360, ref, angles[(i + 1) % len(angles)][1]) for i, (a, ref) in enumerate(angles)]
        for s, a, b in seps:
            if len(angles) > 1 and s < ring.get('min_spread_deg', 0) - 1e-6:
                v.append({'check': 'outer_ring', 'msg': '%s and %s only %.0f degrees apart round the board (want >= %.0f)' % (a, b, s, ring['min_spread_deg'])})
        info['outer_ring_courtyard_radius_mm'] = ', '.join(dists)
        info['outer_ring_edge_gap_mm'] = ', '.join(gaps)
        info['outer_ring_angles_deg'] = ', '.join('%s %.0f' % (r, a) for a, r in angles)
    pk = ck.get('plug_keepout')
    if pk:
        # room for the mated plugs (and fingers): around each listed connector no courtyard of a part taller than low_mm
        # (spec "height" / box model height; parts without a height count as tall) - a circle of radius r round its
        # centre, or its courtyard grown by margin
        heights = {q['ref']: q.get('height', q.get('box_model', {}).get('height')) for q in spec.data['parts']}
        low = pk.get('low_mm', 1.2)
        near = []
        for ref, zone in sorted(pk['refs'].items()):
            (jx, jy) = fps[ref]['at']
            for f in g['footprints']:
                h = heights.get(f['ref'])
                if f['ref'] == ref or f['back'] or (h is not None and h <= low):
                    continue
                if 'r' in zone:
                    d = min(ring_dist(jx, jy, poly[0]) for poly in f['courtyard']) - zone['r']
                else:
                    d = min(ring_ring_dist(pa[0], pb[0]) for pa in fps[ref]['courtyard'] for pb in f['courtyard']) - zone['margin']
                near.append((round(d, 2), ref, f['ref']))
                if d < -1e-6:
                    v.append({'check': 'plug_keepout', 'msg': '%s (%s mm high) is %.2f mm inside the plug room of %s' % (
                        f['ref'], 'unknown' if h is None else h, -d, ref)})
        info['plug_keepout_closest_mm'] = ', '.join('%s-%s %.2f' % (a, b, d) for d, a, b in sorted(near)[:4])
    bs = ck.get('battery_slot')
    if bs:
        (bx, by), (ux, uy) = bs['cell_center'], bs['out']
        n = math.hypot(ux, uy)
        ux, uy = ux / n, uy / n
        x1, y1, x2, y2 = ol['bbox']
        far = (bx + ux * (x2 - x1 + bs['cell_d']), by + uy * (y2 - y1 + bs['cell_d']))      # well beyond the board edge
        half = bs['cell_d'] / 2 + bs.get('clear_mm', 0.3)
        near = []
        for f in g['footprints']:
            if f['ref'] in [bs['ref']] + bs.get('ignore', []) or f['back']:      # the cell slides over the front
                continue
            d = min((ring_seg_dist(poly[0], (bx, by), far) for poly in f['courtyard']), default=99.0) - half
            near.append((d, f['ref']))
            if d < -1e-6:
                v.append({'check': 'battery_slot', 'msg': '%s courtyard in the way of the cell sliding out of %s (%.2f mm overlap)' % (
                    f['ref'], bs['ref'], -d)})
        info['battery_slot_clear_mm'] = ', '.join('%s %.2f' % (r, d) for d, r in sorted(near)[:3]) + ' (closest 3)'
        # how far the leading point of the cell sits inside the board edge (negative: it overhangs); spec "edge_mm":
        # [min, max] keeps the cell at the edge, where a stop in the housing window holds it
        lead = outline_inset(bx + ux * bs['cell_d'] / 2, by + uy * bs['cell_d'] / 2, ol)
        info['battery_cell_to_edge_mm'] = round(lead, 2)
        lo, hi = bs.get('edge_mm', [-99, 99])
        if not lo - 1e-6 <= lead <= hi + 1e-6:
            v.append({'check': 'battery_edge', 'msg': 'cell front %.2f mm inside the board edge (want %.2f..%.2f)' % (lead, lo, hi)})
        # under the cell and along its way out (its + rim slides over the board): nothing on F.Cu but the holder's own pads,
        # i.e. no track, no via and no copper fill that a scratch in the solder mask could expose to the rim. The swept
        # area is the band of the cell disc moved from its seat to beyond the board edge: points within rc of the segment
        # from the cell centre to `far`.
        rc = bs['cell_d'] / 2 + bs.get('keepout_margin_mm', 0.25)
        band = lambda x, y: seg_dist(x, y, bx, by, far[0], far[1])
        under = []
        for t in g['tracks']:
            if t['layer'] != 'F.Cu':
                continue
            if seg_seg_dist(t['start'], t['end'], (bx, by), far) < rc + t['width'] / 2:
                under.append('%s track' % t['net'])
        inpad = [(q['at'], min(q['bbox']) / 2) for q in g['pads'] if q['ref'] == bs['ref']]   # vias inside the - pad are fine
        for w in g['vias']:
            if band(*w['at']) < rc + w['size'] / 2 and \
                    not any(math.hypot(w['at'][0] - c[0], w['at'][1] - c[1]) + w['size'] / 2 <= rr for c, rr in inpad):
                under.append('%s via' % w['net'])
        # copper fill: exact. A fill outline (outer or hole) edge reaching into the band means copper in it; with no such
        # edge the band is either all fill or all free, which its centre point decides.
        fills = [z['filled'] for z in g['zones'] if z['layer'] == 'F.Cu']
        edges = 0
        for f in fills:
            for rings in f:
                for ring in rings:
                    for a, c in zip(ring, ring[1:] + ring[:1]):
                        if seg_seg_dist(a, c, (bx, by), far) < rc:
                            edges += 1
        if edges:
            under.append('F.Cu fill (%d fill outline edges inside the band)' % edges)
        elif any(in_fill(bx, by, f) for f in fills):
            under.append('F.Cu fill (the whole band)')
        for u in under:
            v.append({'check': 'cell_keepout', 'msg': '%s under the cell of %s or on its way out (only its own pads may be on F.Cu there)' % (
                u, bs['ref'])})
    tall = {}
    for q in spec.data['parts']:
        h = q.get('height', q.get('box_model', {}).get('height'))
        if h is not None:
            side = q.get('side', 'front')
            tall[side] = max(tall.get(side, (0.0, '')), (float(h), q['ref']))
    if tall:
        th = spec.data.get('board_thickness', 1.6)
        front, back = tall.get('front', (0.0, '-')), tall.get('back', (0.0, '-'))
        total = front[0] + th + back[0]
        info['stack_height_mm'] = 'front %.2f (%s) + board %.1f + back %.2f (%s) = %.2f' % (front[0], front[1], th, back[0], back[1], total)
        if total > ck.get('max_stack_mm', 99) + 1e-6:
            v.append({'check': 'stack_height', 'msg': 'stack %.2f mm (want <= %.2f)' % (total, ck['max_stack_mm'])})
    return v, info


E70_LIB = ('sources/parts/C5333979/ebyte-E70-433MT14S.PcbLib', 'E70-433MT14S')


def e70_side_along(x, y, tol=1.0):
    """Side (L/R/T/B) and position along that edge of a pad centre near the 10 x 10 mm module edge, or None."""
    h = easyeda_fp.E70_SIZE / 2
    if abs(abs(x) - h) < tol and abs(y) < h - tol:
        return ('L' if x < 0 else 'R'), y
    if abs(abs(y) - h) < tol and abs(x) < h - tol:
        return ('T' if y < 0 else 'B'), x
    return None


def e70_compare(pads, what, tol=0.06):
    """pads: {number: (x, y)} in footprint coordinates (y down). Violations against the manual drawing."""
    ref, v = easyeda_fp.e70_edge_pads(), []
    if sorted(pads, key=int) != sorted(ref, key=int):
        return [{'check': 'e70_footprint', 'msg': '%s: pad numbers %s' % (what, ' '.join(sorted(pads, key=int)))}]
    for n, (side, ex, ey) in sorted(ref.items(), key=lambda kv: int(kv[0])):
        got = e70_side_along(*pads[n])
        want = ey if side in 'LR' else ex
        if not got or got[0] != side or abs(got[1] - want) > tol:
            v.append({'check': 'e70_footprint', 'msg': '%s: pad %s at %s, drawing says side %s at %.2f' % (what, n, pads[n], side, want)})
    return v


def e70_checks(spec, k):
    """U1 footprint: Probe.pretty pads against the manual drawing, and Ebyte's own Altium footprint against both."""
    v, info = [], {}
    mod = (spec.dir / 'Probe.pretty' / 'E70-433MT14S.kicad_mod').read_text()
    ours = {m[0]: (float(m[1]), float(m[2])) for m in re.findall(r'\(pad "(\d+)" smd \w+ \(at ([-\d.]+) ([-\d.]+)', mod)}
    v += e70_compare(ours, 'Probe.pretty E70-433MT14S')
    lib = spec.dir / E70_LIB[0]
    if lib.exists():
        out = spec.dir / 'check' / 'pcblib.json'
        k.python(HERE / 'board_tasks.py', 'pcblib', lib, out, cwd=spec.dir)
        d = json.loads(out.read_text())
        out.unlink()
        pads = {q['num']: tuple(q['at']) for q in d.get(E70_LIB[1], [])}
        v += e70_compare(pads, 'Ebyte PcbLib ' + E70_LIB[1])
        info['e70_footprint'] = 'drawing = Probe.pretty = Ebyte PcbLib (%d pads, side and position along the edge within 0.06 mm)' % len(pads)
    else:
        info['e70_footprint'] = 'drawing = Probe.pretty (%d pads); Ebyte PcbLib not present, not compared' % len(ours)
    return v, info


def run_erc(spec, k):
    out = spec.dir / 'check' / 'erc.json'
    k.cli('sch', 'erc', '--format', 'json', '--units', 'mm', '--severity-all', '-o', out, spec.file('.kicad_sch'), cwd=spec.dir, check=False)
    p4.scrub(out)
    d = json.loads(out.read_text())
    d['source'] = spec.file('.kicad_sch').name
    out.write_text(json.dumps(d, indent=2) + '\n')
    rows = []
    for sheet in d.get('sheets', []):
        for e in sheet.get('violations', []):
            rows.append({'check': e.get('type'), 'severity': e.get('severity'), 'msg': e.get('description'),
                         'items': [i.get('description', '') for i in e.get('items', [])]})
    return rows


def cmd_check(spec, k):
    board = spec.file('.kicad_pcb')
    erc = run_erc(spec, k)
    drc = p4.run_drc(k, board, spec.dir / 'check' / 'drc.json', spec.offset, parity=True)
    d = json.loads((spec.dir / 'check' / 'drc.json').read_text())
    d['source'] = board.name
    (spec.dir / 'check' / 'drc.json').write_text(json.dumps(d, indent=2) + '\n')
    g = report(spec, k)
    extra, info = extra_checks(spec, g)
    e70, e70_info = e70_checks(spec, k)
    extra += e70
    info.update(e70_info)
    (spec.dir / 'check' / 'extra.json').write_text(json.dumps({'violations': extra, 'info': info}, indent=1) + '\n')
    lines = ['KiCad ERC (%s): %d item(s)' % (spec.file('.kicad_sch').name, len(erc))] + [p4.fmt_row(e) for e in erc]
    lines += ['KiCad DRC (%s, schematic parity, all track errors): %d item(s)' % (board.name, len(drc))] + [p4.fmt_row(e) for e in drc]
    lines += ['Extra checks: %d violation(s)' % len(extra)] + [p4.fmt_row(e) for e in extra]
    lines += ['Info: ' + ', '.join('%s %s' % kv for kv in info.items())]
    bad = len(erc) + len(drc) + len(extra)
    lines += ['RESULT: %s' % ('PASS' if not bad else 'FAIL (%d)' % bad)]
    (spec.dir / 'check' / 'report.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return 1 if bad else 0


def cmd_export(spec, k):
    board = spec.file('.kicad_pcb')
    fab, prn = spec.dir / 'fab', spec.dir / 'print'
    for d in (fab, prn):
        d.mkdir(exist_ok=True)
        for f in d.iterdir():
            if f.is_file():
                f.unlink()
    k.cli('pcb', 'export', 'gerbers', '-l', FAB_LAYERS, '-o', str(fab) + os.sep, board, cwd=spec.dir)
    paste = fab / (spec.name + '-F_Paste.gtp')
    flashes = len(re.findall(r'D03\*', paste.read_text())) if paste.exists() else 0
    if not flashes:
        print('export: no front paste Gerber (or no openings in it): JLCPCB needs it for the stencil')
    else:
        print('export: front paste layer %s, %d openings' % (paste.name, flashes))
    k.cli('pcb', 'export', 'drill', '--excellon-separate-th', '--generate-map', '--map-format', 'pdf', '-o', str(fab) + os.sep,
          board, cwd=spec.dir)
    front, back = prn / (spec.name + '-front-1to1.pdf'), prn / (spec.name + '-back-1to1.pdf')
    k.cli('pcb', 'export', 'pdf', '--mode-single', '-l', 'F.Cu,F.SilkS,F.Fab,Edge.Cuts', '--drill-shape-opt', '2', '-o', front, board, cwd=spec.dir)
    k.cli('pcb', 'export', 'pdf', '--mode-single', '--mirror', '-l', 'B.Cu,B.SilkS,B.Fab,Edge.Cuts', '--drill-shape-opt', '2', '-o', back,
          board, cwd=spec.dir)
    y2 = spec.outline()['bbox'][3]
    p4.print_pdf(front, back, prn / (spec.name + '-print-1to1.pdf'), 'MH probe board ' + spec.data.get('revision', ''), spec.offset[1] + y2)
    front.unlink()
    back.unlink()
    k.cli('sch', 'export', 'pdf', '-o', prn / (spec.name + '-schematic.pdf'), spec.file('.kicad_sch'), cwd=spec.dir)
    rc = jlc_assembly_files(spec, k, board, fab)
    files = sorted(q for d in (fab, prn) for q in d.iterdir() if q.is_file() and q.suffix != '.zip')
    for f in files:
        p4.scrub(f)
    with zipfile.ZipFile(fab / (spec.name + '-jlcpcb.zip'), 'w', zipfile.ZIP_DEFLATED) as z:
        for f in files:
            if f.parent == fab and f.suffix not in ('.pdf', '.csv'):
                info = zipfile.ZipInfo(f.name, (2026, 1, 1, 0, 0, 0))
                info.compress_type, info.external_attr = zipfile.ZIP_DEFLATED, 0o644 << 16
                z.writestr(info, f.read_bytes())
    leaks = p4.privacy_scan(files)
    print('exported %d files to fab/ and print/ (+ %s-jlcpcb.zip)' % (len(files), spec.name))
    return 1 if leaks or rc or not flashes else 0


def jlc_rotation(spec, footprint):
    for r in spec.data.get('jlc_rotation', []):
        if re.search(r['match'], footprint):
            return r['offset']
    return None


def jlc_assembly_files(spec, k, board, fab):
    """JLCPCB assembly BOM (Comment, Designator, Footprint, LCSC Part #) and CPL (Designator, Mid X, Mid Y, Layer,
    Rotation) for the parts with "assembly": "JLC". Positions from kicad-cli pcb export pos (absolute origin, y up, as
    the Gerbers), rotations + spec.json jlc_rotation."""
    pos = spec.dir / 'check' / 'pos.csv'
    k.cli('pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '-o', pos, board, cwd=spec.dir)
    rows = {r['Ref']: r for r in csv.DictReader(io.StringIO(pos.read_text()))}
    pos.unlink()
    nl = spec.netlist['parts']
    jlc = sorted((r for r, q in nl.items() if q.get('assembly') == 'JLC'), key=ref_key)
    err = [r for r in jlc if r not in rows]
    cpl = []
    for ref in jlc:
        if ref not in rows:
            continue
        row, fp = rows[ref], nl[ref]['footprint'].split(':', 1)[1]
        off = jlc_rotation(spec, fp)
        if off is None:
            err.append('%s (no jlc_rotation entry for %s)' % (ref, fp))
            continue
        if row['Side'].lower() != 'top':
            err.append('%s (on the %s side)' % (ref, row['Side']))
        rot = (float(row['Rot']) + off) % 360
        cpl.append([ref, '%.4fmm' % float(row['PosX']), '%.4fmm' % float(row['PosY']), 'Top' if row['Side'].lower() == 'top' else 'Bottom',
                    ('%d' % rot) if rot == int(rot) else '%.1f' % rot])
    groups = {}
    for ref in jlc:
        q = nl[ref]
        groups.setdefault((q['lcsc'], q['value'], q['footprint'].split(':', 1)[1]), []).append(ref)
    bom = [[val, ','.join(refs), fp, lcsc] for (lcsc, val, fp), refs in sorted(groups.items(), key=lambda kv: ref_key(kv[1][0]))]
    if any(not row[3] for row in bom):
        err.append('JLC parts without an LCSC number: ' + ' '.join(r[1] for r in bom if not r[3]))
    for name, header, data in (('-jlc-bom.csv', ['Comment', 'Designator', 'Footprint', 'LCSC Part #'], bom),
                               ('-jlc-cpl.csv', ['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'], cpl)):
        buf = io.StringIO()
        w = csv.writer(buf, lineterminator='\n')
        w.writerow(header)
        w.writerows(data)
        (fab / (spec.name + name)).write_text(buf.getvalue())
    for e in err:
        print('JLC assembly files: ' + e)
    print('JLC assembly: %d parts, %d BOM lines (not in the files: %s)' % (
        len(cpl), len(bom), ' '.join(sorted((r for r in nl if r not in jlc), key=ref_key))))
    return 1 if err else 0


def ref_key(r):
    head = r.rstrip('0123456789')
    return (head, int(r[len(head):] or 0))


def cmd_render(spec, k):
    board = spec.file('.kicad_pcb')
    pv = spec.dir / 'preview'
    pv.mkdir(exist_ok=True)
    out = []
    for side in ('top', 'bottom'):
        f = pv / ('%s-3d-%s.png' % (spec.name, side))
        # 'basic' quality is byte-reproducible; 'high' (raytraced) differs from run to run
        k.cli('pcb', 'render', '--side', side, '--width', '1600', '--height', '1300', '--quality', 'basic', '--background', 'opaque',
              '--zoom', '1.0', '-o', f, board, cwd=spec.dir)
        out.append(f)
    # 2D plots: KiCad PDF of the copper/silk layers, rasterised by Ghostscript (in the KiCad container image; natively only
    # if gs / gswin64c is on PATH). Without it the 2D previews are skipped and stale ones removed.
    gs = 'gs' if not k.native else (shutil.which('gs') or shutil.which('gswin64c'))
    for name, layers, mirror in (('front', 'F.Cu,F.Mask,F.SilkS,Edge.Cuts', False), ('back', 'B.Cu,B.Mask,B.SilkS,Edge.Cuts', True)):
        png = pv / ('%s-2d-%s.png' % (spec.name, name))
        if not gs:
            png.unlink(missing_ok=True)
            print('2D preview %s skipped: Ghostscript not available' % name)
            continue
        pdf = pv / ('%s-%s.pdf' % (spec.name, name))
        args = ['pcb', 'export', 'pdf', '--mode-single', '-l', layers, '--drill-shape-opt', '2', '-o', pdf, board]
        if mirror:
            args.insert(3, '--mirror')
        k.cli(*args, cwd=spec.dir)
        r = k.run([gs, '-q', '-dSAFER', '-dBATCH', '-dNOPAUSE', '-sDEVICE=png16m', '-r600', '-dTextAlphaBits=4', '-dGraphicsAlphaBits=4',
                   '-sOutputFile=%s' % png, pdf], cwd=spec.dir, check=False)
        pdf.unlink()
        if r.returncode == 0 and png.exists():
            crop_png(png, spec)
            out.append(png)
        else:
            png.unlink(missing_ok=True)
            print('2D preview %s skipped: Ghostscript failed' % name)
    print('rendered', ', '.join(f.name for f in out))
    return 0


def cmd_step(spec, k):
    """3d/<name>.step (for mechanical CAD: board body and every part's 3D model) and 3d/<name>.glb (for viewers, e.g. the
    Windows 3D Viewer: also copper, mask and silk). Library models instead of the box models, the CR2477 cell in BT1;
    origin at the board centre (STEP y points up, i.e. spec y is mirrored)."""
    board = spec.file('.kicad_pcb')
    out = spec.dir / '3d'
    out.mkdir(exist_ok=True)
    tmp = spec.file('-3d.kicad_pcb')            # next to the project: ${KIPRJMOD} (Probe.3dshapes) must resolve
    k.python(HERE / 'board_tasks.py', 'step_prep', board, tmp, cwd=spec.dir)
    ol = spec.outline()
    cx, cy = ((ol['bbox'][0] + ol['bbox'][2]) / 2, (ol['bbox'][1] + ol['bbox'][3]) / 2) if 'circle' not in ol else ol['circle'][:2]
    ox, oy = spec.page([cx, cy])
    common = ['--force', '--user-origin', '%sx%smm' % (ox, oy)]
    looks = ['--include-tracks', '--include-pads', '--include-zones', '--include-silkscreen', '--include-soldermask']
    try:
        # STEP: board body (with its holes) and the parts only, light enough for the housing design; GLB: everything
        for ext, extra in (('step', []), ('glb', looks)):
            f = out / ('%s.%s' % (spec.name, ext))
            k.cli('pcb', 'export', ext, *common, *extra, '-o', f, tmp, cwd=spec.dir)
            if ext == 'step':
                p4.scrub(f)
            else:
                scrub_glb(f)
            p4.privacy_scan([f])
            print('3D: %s (%d kB)' % (f.name, f.stat().st_size // 1024))
    finally:
        tmp.unlink(missing_ok=True)
        spec.file('-3d.kicad_prl').unlink(missing_ok=True)
    return 0


def scrub_glb(f):
    """Fixed date in the GLB's JSON chunk ("generated_at"), as in the other outputs: same length, so the chunk sizes
    stay valid; a reproducible build gives the same file."""
    data = f.read_bytes()
    out = re.sub(rb'("generated_at"\s*:\s*")\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d', rb'\g<1>2026-01-01T00:00:00', data, count=1)
    if out != data:
        f.write_bytes(out)


def crop_png(png, spec):
    """Crop the A4 raster to the board plus a 3 mm margin (PIL if available)."""
    try:
        from PIL import Image
    except ImportError:
        return
    im = Image.open(png)
    dpi = 600 / 25.4
    x1, y1, x2, y2 = spec.outline()['bbox']
    ox, oy = spec.offset
    m = 3
    box = [(ox + x1 - m) * dpi, (oy + y1 - m) * dpi, (ox + x2 + m) * dpi, (oy + y2 + m) * dpi]
    if 'back' in png.name:                      # mirrored page: x -> page width - x
        W = im.width / dpi
        box = [(W - (ox + x2 + m)) * dpi, box[1], (W - (ox + x1 - m)) * dpi, box[3]]
    im.crop(tuple(int(round(b)) for b in box)).save(png, optimize=True)


BOM_COLS = ['Ref', 'Qty', 'Value', 'Package', 'Footprint', 'Assembled by', 'MPN', 'Maker', 'LCSC', 'JLC class', 'Stock',
            'Price', 'AliExpress search', 'Notes', 'Alternates', 'Optional']
ASSEMBLY = {'JLC': 'JLCPCB', 'user': 'by hand', 'PCB': 'PCB feature'}
SECTIONS = [('JLC', 'Assembled by JLCPCB (fab/probe-jlc-bom.csv and fab/probe-jlc-cpl.csv)'),
            ('user', 'Bought separately and soldered by hand (not in the JLCPCB files)'),
            ('PCB', 'PCB features (copper only, nothing to buy)'),
            ('extra', 'Bought separately, not soldered to the board (cables, cell, antenna)')]


def cmd_bom(spec, k):
    groups = {}
    for ref, p in spec.netlist['parts'].items():
        key = (p['value'], p['footprint'], p.get('mpn', ''), p.get('assembly', ''))
        groups.setdefault(key, []).append((ref, p))
    order = list(spec.netlist['parts'])
    rows = []
    for key, items in sorted(groups.items(), key=lambda kv: min(order.index(r) for r, _ in kv[1])):
        refs = sorted((r for r, _ in items), key=ref_key)
        p = dict(items[0][1])
        notes = sorted(((r, q.get('notes', '')) for r, q in items), key=lambda t: ref_key(t[0]))
        if len({n for _, n in notes}) > 1:                    # same part, different roles (J3/J4): keep each note
            p['notes'] = ' / '.join('%s: %s' % rn for rn in notes)
        rows.append({'Ref': ' '.join(refs), 'Qty': len(refs), 'Value': p['value'], 'Package': p.get('package', ''),
                     'Footprint': p['footprint'], 'Assembled by': ASSEMBLY.get(p.get('assembly'), '-'), 'MPN': p.get('mpn', ''),
                     'Maker': p.get('maker', ''), 'LCSC': p.get('lcsc') or '-', 'JLC class': p.get('jlc_class', '-'),
                     'Stock': p.get('stock', '-'), 'Price': p.get('price', '-'), 'AliExpress search': p.get('aliexpress', ''),
                     'Notes': p.get('notes', ''), 'Alternates': p.get('alternates', ''), 'Optional': p.get('optional', ''),
                     '_section': p.get('assembly', '')})
    for p in spec.netlist.get('bom_extra', []):          # bought items that are not board parts
        rows.append({'Ref': '-', 'Qty': p.get('qty', 1), 'Value': p.get('value', ''), 'Package': p.get('package', ''), 'Footprint': '',
                     'Assembled by': 'not on the board', 'MPN': p.get('mpn', ''), 'Maker': p.get('maker', ''),
                     'LCSC': p.get('lcsc') or '-', 'JLC class': '-', 'Stock': '-', 'Price': '-',
                     'AliExpress search': p.get('aliexpress', ''), 'Notes': p.get('notes', ''), 'Alternates': p.get('alternates', ''),
                     'Optional': p.get('optional', ''), '_section': 'extra'})
    rows.sort(key=lambda r: [s for s, _ in SECTIONS].index(r['_section']))
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=BOM_COLS, lineterminator='\n', extrasaction='ignore')
    w.writeheader()
    w.writerows(rows)
    (spec.dir / 'bom.csv').write_text(buf.getvalue())
    cols = [c for c in BOM_COLS if c not in ('Footprint', 'Assembled by')]
    md = ['# Probe board BOM (%s)' % spec.data.get('revision', ''), '',
          'Generated by `tools/probe.py bom` from netlist.json. JLC class, stock and price: "jlcpcb.com, 2026-11-12" = read on',
          'the JLCPCB parts page on that date; "offline database" = the jlcpcb-parts-database snapshot (tools/jlc_db.py), not',
          'checked live. Check stock again before ordering (`tools/jlc_db.py check` with a fresh database, then the JLCPCB order',
          'page). "-" = not known or not applicable.', '',
          '**Hirose DF13 only.** J3 and J4 are Hirose DF13 1.25 mm 2-pin headers. JST GH, Molex PicoBlade / MX1.25 and JST SH plugs',
          'and cables do NOT mate with them, although many listings call them all "1.25 mm": the cable listing must say DF13.', '']
    for sec, title in SECTIONS:
        part = [r for r in rows if r['_section'] == sec]
        if not part:
            continue
        md += ['## ' + title, '', '| ' + ' | '.join(cols) + ' |', '|' + '---|' * len(cols)]
        for r in part:
            md.append('| ' + ' | '.join(str(r[c]).replace('|', '/') or '-' for c in cols) + ' |')
        md.append('')
    md += ['Footprints: ' + '; '.join('%s `%s`' % (r['Ref'], r['Footprint']) for r in rows if r['Footprint']), '']
    (spec.dir / 'bom.md').write_text('\n'.join(md))
    print('wrote bom.csv and bom.md (%d lines, %d parts)' % (len(rows), sum(r['Qty'] for r in rows)))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['footprints', 'sch', 'build', 'check', 'export', 'render', 'step', 'bom', 'all'])
    ap.add_argument('--spec', default=str(BOARD_DIR / 'spec.json'))
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args()
    spec = Spec(a.spec)
    k = kicad(spec, a.verbose)
    print('KiCad:', k.describe())
    steps = ['sch', 'build', 'check', 'export', 'render', 'step', 'bom'] if a.command == 'all' else [a.command]
    rc = 0
    for s in steps:
        print('== %s' % s)
        rc |= {'footprints': cmd_footprints, 'sch': cmd_sch, 'build': cmd_build, 'check': cmd_check, 'export': cmd_export,
               'render': cmd_render, 'step': cmd_step, 'bom': cmd_bom}[s](spec, k)
        spec.file('.kicad_prl').unlink(missing_ok=True)
    return rc


if __name__ == '__main__':
    sys.exit(main())
