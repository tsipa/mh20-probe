"""Probe board tasks that run inside KiCad's Python (pcbnew); started by probe.py through kicad.py.

  skeleton <board> [seed]     write an empty 2-layer board (probe.py then writes the project file)
  build <job.json>            populate the board from a resolved build job (see probe.py)
  report <board> <out.json> <ox> <oy>
                              footprints, pads (with their copper and solder mask outlines), tracks, vias, zone fills
                              and silk texts (text box and stroked glyph box), spec coordinates, for the checks
  pcblib <library> <out.json> pads of every footprint in a footprint library KiCad can read (e.g. an Altium .PcbLib)
  step_prep <board> <out>     copy of the board with the library 3D models shown instead of the box models (STEP export)

Coordinates in the job are page coordinates in mm (spec coordinates + page offset).
"""
import json, math, os, sys
import pcbnew as p

LAYERS = {'F.Cu': p.F_Cu, 'B.Cu': p.B_Cu, 'F.SilkS': p.F_SilkS, 'B.SilkS': p.B_SilkS, 'Edge.Cuts': p.Edge_Cuts,
          'F.Fab': p.F_Fab, 'B.Fab': p.B_Fab, 'Dwgs.User': p.Dwgs_User}
STD_DIRS = [os.environ.get(v) for v in ('KICAD10_FOOTPRINT_DIR', 'KICAD9_FOOTPRINT_DIR', 'KICAD_FOOTPRINT_DIR')] + [
    '/usr/share/kicad/footprints', '/usr/local/share/kicad/footprints',
    '/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints', r'C:\Program Files\KiCad\10.0\share\kicad\footprints']


def mm(v):
    return p.FromMM(float(v))


def r4(v):
    return round(p.ToMM(v), 4)


def V(x, y):
    return p.VECTOR2I(mm(x), mm(y))


def std_lib(nick):
    for base in filter(None, STD_DIRS):
        if os.path.isdir(os.path.join(base, nick + '.pretty')):
            return os.path.join(base, nick + '.pretty')
    sys.exit('standard footprint library %s not found; set KICAD10_FOOTPRINT_DIR' % nick)


def save(path, b):
    try:
        p.SaveBoard(path, b, True)           # board only; probe.py writes the project file
    except TypeError:
        p.SaveBoard(path, b)


def skeleton(path, seed=1):
    p.KIID.SeedGenerator(int(seed))
    b = p.BOARD()
    b.SetCopperLayerCount(2)
    save(path, b)
    print('skeleton', os.path.basename(path))


def segment(b, layer, a, c, width):
    s = p.PCB_SHAPE(b)
    s.SetShape(p.SHAPE_T_SEGMENT)
    s.SetLayer(layer)
    s.SetWidth(mm(width))
    s.SetStart(a)
    s.SetEnd(c)
    b.Add(s)


def in_poly(x, y, pts):
    inside = False
    for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def seg_d(x, y, a, c):
    dx, dy = c[0] - a[0], c[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / L2))
    return math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)


def flip(fp):
    fp.Flip(fp.GetPosition(), p.FLIP_DIRECTION_LEFT_RIGHT)       # mirror x; the spec then sets the orientation


def build(job_path):
    job = json.load(open(job_path))
    out = job['board']
    b = p.LoadBoard(out)
    p.KIID.SeedGenerator(int(job.get('seed', 1)))
    tb = b.GetTitleBlock()
    tb.SetTitle(job.get('title', ''))
    tb.SetRevision(job.get('revision', ''))
    tb.SetCompany('')
    tb.SetDate('')
    for i in range(9):
        tb.SetComment(i, job['comments'][i] if i < len(job.get('comments', [])) else '')
    ds = b.GetDesignSettings()
    ds.m_CopperEdgeClearance = mm(job['edge_clearance'])
    ds.m_MinClearance = mm(job['clearance'])
    nets = {}

    def net(name):
        if name not in nets:
            nets[name] = p.NETINFO_ITEM(b, name)
            b.Add(nets[name])
        return nets[name]

    # outline: a circle [cx, cy, radius], or a rectangle with rounded corners; x1..y2 is its bounding box (zones, stitching
    # grid: KiCad clips the zone fill to the board outline)
    if 'circle' in job['outline']:
        cx, cy, r = job['outline']['circle']
        x1, y1, x2, y2 = cx - r, cy - r, cx + r, cy + r
        s = p.PCB_SHAPE(b)
        s.SetShape(p.SHAPE_T_CIRCLE)
        s.SetLayer(p.Edge_Cuts)
        s.SetWidth(mm(0.05))
        s.SetCenter(V(cx, cy))
        s.SetRadius(mm(r))
        b.Add(s)
        r = 0
    else:
        x1, y1, x2, y2 = job['outline']['rect']
        r = float(job['outline'].get('radius', 0))
        for a, c in (((x1 + r, y1), (x2 - r, y1)), ((x2, y1 + r), (x2, y2 - r)), ((x2 - r, y2), (x1 + r, y2)), ((x1, y2 - r), (x1, y1 + r))):
            segment(b, p.Edge_Cuts, V(*a), V(*c), 0.05)
    if r > 0:
        k = r * (1 - math.sqrt(.5))
        for (sx, sy), (mx, my), (ex, ey) in (((x2 - r, y1), (x2 - k, y1 + k), (x2, y1 + r)), ((x2, y2 - r), (x2 - k, y2 - k), (x2 - r, y2)),
                                             ((x1 + r, y2), (x1 + k, y2 - k), (x1, y2 - r)), ((x1, y1 + r), (x1 + k, y1 + k), (x1 + r, y1))):
            s = p.PCB_SHAPE(b)
            s.SetShape(p.SHAPE_T_ARC)
            s.SetLayer(p.Edge_Cuts)
            s.SetWidth(mm(0.05))
            s.SetArcGeometry(V(sx, sy), V(mx, my), V(ex, ey))
            b.Add(s)

    fps = {}
    th, tt = job['text_height'], job['text_thickness']
    for part in job['parts']:
        lib, name = part['fp'].split(':', 1)
        fp = p.FootprintLoad(job['libraries'].get(lib) or std_lib(lib), name)
        if fp is None:
            sys.exit('footprint %s not found' % part['fp'])
        fp.SetFPID(p.LIB_ID(lib, name))
        fp.SetReference(part['ref'])
        fp.SetValue(part.get('value', name))
        b.Add(fp)
        fp.SetPosition(V(*part['at']))
        if part.get('side') == 'back':
            flip(fp)
        fp.SetOrientationDegrees(float(part.get('rot', 0)))
        if part.get('path'):
            fp.SetPath(p.KIID_PATH(part['path']))
        if part.get('board_only'):                               # e.g. mounting holes: not in the schematic (parity)
            fp.SetBoardOnly(True)
        for key in ('MPN', 'Maker', 'LCSC'):                    # same fields as the schematic symbol (parity)
            if part.get(key.lower()):
                fld = p.PCB_FIELD(fp, p.FIELD_T_USER, key)
                fld.SetText(part[key.lower()])
                fld.SetVisible(False)
                fld.SetLayer(p.B_Fab if part.get('side') == 'back' else p.F_Fab)
                fld.SetPosition(fp.GetPosition())
                fp.Add(fld)
        ref, rt = fp.Reference(), part.get('ref_text', {})
        ref.SetTextSize(p.VECTOR2I(mm(rt.get('size', th)), mm(rt.get('size', th))))
        ref.SetTextThickness(mm(rt.get('stroke', tt)))
        if 'at' in rt:
            ref.SetPosition(V(*rt['at']))
        ref.SetTextAngleDegrees(float(rt.get('rot', 0)))
        if rt.get('layer'):                                      # e.g. F.Fab where the silk has no room
            ref.SetLayer(LAYERS[rt['layer']])
        if rt.get('hide'):
            ref.SetVisible(False)
        fp.Value().SetVisible(False)
        if part.get('model'):                                    # project box model (probe.py box_model); the library
            models = fp.Models()                                 # model stays in the footprint, hidden, for KiCad
            for i in range(len(models)):                         # installs that have the 3D libraries (index access:
                models[i].m_Show = False                         # iterating the vector yields copies)
            box = p.FP_3DMODEL()
            box.m_Filename = part['model']
            fp.Models().push_back(box)
        for pad in fp.Pads():
            n = job['pins'].get('%s.%s' % (part['ref'], pad.GetNumber()))
            if n:
                pad.SetNet(net(n))
        fps[part['ref']] = fp
    missing = [k for k in job['pins'] if k.rsplit('.', 1)[0] in fps and not fps[k.rsplit('.', 1)[0]].FindPadByNumber(k.rsplit('.', 1)[1])]
    if missing:
        sys.exit('netlist pins without a footprint pad: ' + ' '.join(sorted(missing)))

    def point(q):
        if isinstance(q, str):
            ref, num = q.rsplit('.', 1)
            pad = fps[ref].FindPadByNumber(num) if ref in fps else None
            if pad is None:
                sys.exit('route point %s: no such pad' % q)
            return pad.GetPosition()
        return V(*q)

    for t in job['routes']:
        pts = [point(q) for q in t['points']]
        for a, c in zip(pts, pts[1:]):
            tr = p.PCB_TRACK(b)
            tr.SetStart(a)
            tr.SetEnd(c)
            tr.SetWidth(mm(t['width']))
            tr.SetLayer(LAYERS[t['layer']])
            tr.SetNet(net(t['net']))
            b.Add(tr)

    def add_via(at, netname):
        v = p.PCB_VIA(b)
        b.Add(v)
        v.SetViaType(p.VIATYPE_THROUGH)
        v.SetLayerPair(p.F_Cu, p.B_Cu)
        v.SetPosition(at)
        v.SetDrill(mm(job['via']['drill']))
        v.SetWidth(mm(job['via']['size']))
        v.SetNet(net(netname))
        return v

    for v in job['vias']:
        add_via(point(v['at']), v['net'])

    silk_boxes = []                                  # no stitching via under a board silk text
    for s in job['silk']:
        layer = LAYERS[s.get('layer', 'F.SilkS')]
        t = p.PCB_TEXT(b)
        t.SetText(s['text'])
        t.SetLayer(layer)
        t.SetTextSize(p.VECTOR2I(mm(s.get('size', th)), mm(s.get('size', th))))
        t.SetTextThickness(mm(s.get('stroke', tt)))
        t.SetTextAngleDegrees(float(s.get('rot', 0)))
        t.SetHorizJustify({'left': p.GR_TEXT_H_ALIGN_LEFT, 'right': p.GR_TEXT_H_ALIGN_RIGHT}.get(s.get('justify'), p.GR_TEXT_H_ALIGN_CENTER))
        t.SetMirrored(layer == p.B_SilkS)
        t.SetPosition(V(*s['at']))
        b.Add(t)
        bb = t.GetBoundingBox()
        silk_boxes.append((r4(bb.GetLeft()), r4(bb.GetTop()), r4(bb.GetRight()), r4(bb.GetBottom())))

    zr = job['zone']
    zones = []
    for zs in job['zones']:
        z = p.ZONE(b)
        z.SetLayer(LAYERS[zs['layer']])
        z.SetNet(net(zs['net']))
        z.SetZoneName(zs.get('name', ''))
        z.SetLocalClearance(mm(zr['clearance']))
        z.SetMinThickness(mm(zr['min_width']))
        z.SetThermalReliefGap(mm(zr['thermal_gap']))
        z.SetThermalReliefSpokeWidth(mm(zr['thermal_spoke']))
        z.SetPadConnection(p.ZONE_CONNECTION_THERMAL)
        z.SetIslandRemovalMode(p.ISLAND_REMOVAL_MODE_ALWAYS)
        ol = z.Outline()
        ol.NewOutline()
        for xy in ((x1, y1), (x2, y1), (x2, y2), (x1, y2)):
            ol.Append(mm(xy[0]), mm(xy[1]))
        b.Add(z)
        zones.append((z, LAYERS[zs['layer']]))     # a new zone's GetLayer() does not follow SetLayer() before a save
    # rule areas (keepouts): a circle [cx, cy, r] or a polygon, on the given copper layers; "allow" lists what may sit
    # inside (tracks, vias, pads, pour, footprints; default nothing but pads and footprints)
    keepouts = []
    for ks in job.get('keepouts', []):
        allow = set(ks.get('allow', ['pads', 'footprints']))
        z = p.ZONE(b)
        z.SetIsRuleArea(True)
        z.SetZoneName(ks.get('name', ''))
        ls = p.LSET()
        for name in ks['layers']:
            ls.AddLayer(LAYERS[name])
        z.SetLayerSet(ls)
        z.SetDoNotAllowTracks('tracks' not in allow)
        z.SetDoNotAllowVias('vias' not in allow)
        z.SetDoNotAllowPads('pads' not in allow)
        z.SetDoNotAllowZoneFills('pour' not in allow)
        z.SetDoNotAllowFootprints('footprints' not in allow)
        if 'circle' in ks:
            kx, ky, kr = ks['circle']
            pts = [(kx + kr * math.cos(a * math.pi / 36), ky + kr * math.sin(a * math.pi / 36)) for a in range(72)]
        else:
            pts = ks['poly']
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            ol.Append(mm(x), mm(y))
        b.Add(z)
        keepouts.append((pts, 'vias' not in allow))
    b.BuildConnectivity()                  # island removal needs the connectivity
    filler = p.ZONE_FILLER(b)
    filler.Fill(b.Zones())

    # stitching vias: candidates must sit inside the GND fill on both layers with the whole via disc
    st = job.get('stitching')
    added = 0
    if st and zones:
        rad = job['via']['size'] / 2 + st.get('margin', 0.15)

        def inside_fill(x, y):
            ring = [(x, y)] + [(x + rad * math.cos(a * math.pi / 6), y + rad * math.sin(a * math.pi / 6)) for a in range(12)]
            return all(z.HitTestFilledArea(layer, V(px, py), 0) for z, layer in zones for px, py in ring)

        holes = [(r4(pd.GetPosition().x), r4(pd.GetPosition().y), r4(max(pd.GetDrillSize().x, pd.GetDrillSize().y)) / 2)
                 for fp in fps.values() for pd in fp.Pads() if pd.GetDrillSize().x > 0]
        for t in b.GetTracks():
            if isinstance(t, p.PCB_VIA):
                holes.append((r4(t.GetPosition().x), r4(t.GetPosition().y), r4(t.GetDrill()) / 2))
        placed, why = [], {'excluded': 0, 'under silk text': 0, 'near hole': 0, 'spacing': 0, 'outside fill': 0}

        def excluded(x, y):
            for e in st.get('exclude', []):
                if 'circle' in e and math.hypot(x - e['circle'][0], y - e['circle'][1]) <= e['circle'][2] + rad:
                    return True
                if 'rect' in e and e['rect'][0] <= x <= e['rect'][2] and e['rect'][1] <= y <= e['rect'][3]:
                    return True
            # no stitching via in a rule area that forbids vias (whole via disc outside it)
            return any(no_vias and (in_poly(x, y, pts) or min(seg_d(x, y, pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))) < rad)
                       for pts, no_vias in keepouts)

        def ok(x, y, min_sep):
            if excluded(x, y):
                why['excluded'] += 1
            elif any(bx1 - rad <= x <= bx2 + rad and by1 - rad <= y <= by2 + rad for bx1, by1, bx2, by2 in silk_boxes):
                why['under silk text'] += 1
            elif any(math.hypot(x - hx, y - hy) < hr + job['via']['drill'] / 2 + job['hole_to_hole'] for hx, hy, hr in holes):
                why['near hole'] += 1
            elif any(math.hypot(x - vx, y - vy) < min_sep for vx, vy in placed):
                why['spacing'] += 1
            elif not inside_fill(x, y):
                why['outside fill'] += 1
            else:
                return True
            return False

        fence = st.get('rf_fence')
        if fence:
            for t in job['routes']:
                if t['net'] != fence['net']:
                    continue
                pts = [point(q) for q in t['points']]
                off = t['width'] / 2 + zr['clearance'] + job['via']['size'] / 2 + fence.get('offset_extra', 0.15)
                for a, c in zip(pts, pts[1:]):
                    ax, ay, cx, cy = r4(a.x), r4(a.y), r4(c.x), r4(c.y)
                    L = math.hypot(cx - ax, cy - ay)
                    if L < 1e-6:
                        continue
                    ux, uy = (cx - ax) / L, (cy - ay) / L
                    k = 0.0
                    while k <= L + 1e-6:
                        for side in (1, -1):
                            x, y = ax + ux * k - side * uy * off, ay + uy * k + side * ux * off
                            if ok(x, y, fence['pitch'] * 0.9):
                                add_via(V(x, y), job['stitching']['net'])
                                placed.append((x, y))
                                added += 1
                        k += fence['pitch']
        g = st['grid']
        gx0, gy0 = x1 + 0.8, y1 + 0.8
        nx, ny = int((x2 - x1 - 1.6) / g) + 1, int((y2 - y1 - 1.6) / g) + 1
        for i in range(nx):
            for j in range(ny):
                x, y = gx0 + i * g, gy0 + j * g
                if ok(x, y, g * 0.9):
                    add_via(V(x, y), job['stitching']['net'])
                    placed.append((x, y))
                    added += 1
        b.BuildConnectivity()
        filler.Fill(b.Zones())
        print('stitching candidates rejected: ' + ', '.join('%s %d' % kv for kv in why.items()))

    save(out, b)
    prl = os.path.splitext(out)[0] + '.kicad_prl'
    if os.path.exists(prl):
        os.remove(prl)
    print('built %s: %d footprints, %d tracks/vias (%d stitching vias), %d nets' % (
        os.path.basename(out), len(b.GetFootprints()), len(b.GetTracks()), added, len(nets)))


def polys(s, ox, oy):
    res = []
    for i in range(s.OutlineCount()):
        rings = [s.Outline(i)] + [s.Hole(i, h) for h in range(s.HoleCount(i))]
        res.append([[[round(p.ToMM(c.CPoint(j).x) - ox, 4), round(p.ToMM(c.CPoint(j).y) - oy, 4)] for j in range(c.PointCount())] for c in rings])
    return res


def report(board, out, ox, oy):
    b = p.LoadBoard(board)
    ox, oy = float(ox), float(oy)
    P = lambda v: [round(p.ToMM(v.x) - ox, 4), round(p.ToMM(v.y) - oy, 4)]
    g = {'footprints': [], 'pads': [], 'tracks': [], 'vias': [], 'zones': [], 'texts': []}
    for fp in b.GetFootprints():
        fp.BuildCourtyardCaches()
        side = p.B_CrtYd if fp.IsFlipped() else p.F_CrtYd
        g['footprints'].append({'ref': fp.GetReference(), 'fpid': fp.GetFPIDAsString(), 'value': fp.GetValue(), 'at': P(fp.GetPosition()),
                                'rot': round(fp.GetOrientationDegrees(), 3), 'back': bool(fp.IsFlipped()),
                                'courtyard': polys(fp.GetCourtyard(side), ox, oy)})
        for pad in fp.Pads():
            d = pad.GetDrillSize()
            bb = pad.GetBoundingBox()
            mask, copper = {}, {}                # outline polygons per side: copper, solder mask opening
            for side, layer, dst in (('F', p.F_Cu, copper), ('B', p.B_Cu, copper), ('F', p.F_Mask, mask), ('B', p.B_Mask, mask)):
                if pad.IsOnLayer(layer) and (layer not in (p.F_Cu, p.B_Cu) or pad.IsOnCopperLayer()):
                    ps = p.SHAPE_POLY_SET()
                    # the mask opening is the pad shape grown by its solder mask expansion (pad, footprint or board
                    # setting; 0 on this board); TransformShapeToPolygon does not add it by itself. A negative
                    # expansion is taken as 0 (opening = pad), which can only understate the silk clearance.
                    grow = max(0, pad.GetSolderMaskExpansion(layer)) if layer in (p.F_Mask, p.B_Mask) else 0
                    pad.TransformShapeToPolygon(ps, layer, grow, p.FromMM(0.005), p.ERROR_OUTSIDE)
                    ps.Simplify()
                    dst[side] = polys(ps, ox, oy)
            g['pads'].append({'ref': fp.GetReference(), 'num': pad.GetNumber(), 'net': pad.GetNetname(), 'at': P(pad.GetPosition()),
                              'drill': [r4(d.x), r4(d.y)], 'bbox': [r4(bb.GetWidth()), r4(bb.GetHeight())],
                              'npth': pad.GetAttribute() == p.PAD_ATTRIB_NPTH,
                              'paste': bool(pad.IsOnLayer(p.F_Paste) or pad.IsOnLayer(p.B_Paste)),
                              'layers': 'both' if pad.GetDrillSize().x > 0 else ('B.Cu' if pad.IsOnLayer(p.B_Cu) else 'F.Cu'),
                              'copper': copper, 'mask': mask})
    for t in b.GetTracks():
        if isinstance(t, p.PCB_VIA):
            g['vias'].append({'net': t.GetNetname(), 'at': P(t.GetPosition()), 'size': r4(t.GetWidth(p.F_Cu)), 'drill': r4(t.GetDrill())})
        else:
            g['tracks'].append({'net': t.GetNetname(), 'layer': b.GetLayerName(t.GetLayer()), 'width': r4(t.GetWidth()),
                                'start': P(t.GetStart()), 'end': P(t.GetEnd())})
    for z in b.Zones():
        g['zones'].append({'net': z.GetNetname(), 'layer': b.GetLayerName(z.GetLayer()),
                           'filled': polys(z.GetFilledPolysList(z.GetLayer()), ox, oy) if z.HasFilledPolysForLayer(z.GetLayer()) else []})
    def text(d, owner=''):
        bb = d.GetBoundingBox()                  # text box incl. line spacing
        gb = d.GetEffectiveTextShape().BBox()    # the stroked glyphs as drawn (position, rotation, mirror, stroke width)
        g['texts'].append({'text': d.GetShownText(True) if hasattr(d, 'GetShownText') else d.GetText(), 'owner': owner,
                           'layer': b.GetLayerName(d.GetLayer()), 'at': P(d.GetPosition()), 'height': r4(d.GetTextHeight()),
                           'thickness': r4(d.GetTextThickness()), 'rot': round(d.GetDrawRotation().AsDegrees(), 1),
                           'bbox': P(bb.GetOrigin()) + P(bb.GetEnd()),
                           'glyph': P(gb.GetOrigin()) + P(gb.GetEnd())})
    for d in b.GetDrawings():
        if isinstance(d, p.PCB_TEXT):
            text(d)
    for fp in b.GetFootprints():
        for d in list(fp.GetFields()) + [t for t in fp.GraphicalItems() if isinstance(t, p.PCB_TEXT)]:
            if d.IsVisible() and d.GetLayer() in (p.F_SilkS, p.B_SilkS):
                text(d, fp.GetReference())
    with open(out, 'w') as f:
        json.dump(g, f, separators=(',', ':'))
    print('report: %d footprints, %d pads, %d tracks, %d vias, %d zones' % (len(g['footprints']), len(g['pads']), len(g['tracks']),
                                                                          len(g['vias']), len(g['zones'])))


def step_prep(src, dst):
    """Copy of the board for the STEP/GLB export: where a footprint shows a plain box model (probe.py box_model) and still
    carries its hidden library model, show the library model instead (the STEP exporter cannot use VRML boxes)."""
    b = p.LoadBoard(src)
    swapped = []
    for fp in b.GetFootprints():
        models = fp.Models()
        boxes = [i for i in range(len(models)) if models[i].m_Show and models[i].m_Filename.endswith('_box.wrl')]
        lib = [i for i in range(len(models)) if not models[i].m_Show and 'KICAD' in models[i].m_Filename]
        if boxes and lib:
            for i in boxes:
                models[i].m_Show = False
            for i in lib:
                models[i].m_Show = True
            swapped.append(fp.GetReference())
    save(dst, b)
    print('step_prep: library 3D models shown for %s' % ' '.join(sorted(swapped)))


def pcblib(lib, out):
    res = {}
    for name in p.FootprintEnumerate(lib):
        fp = p.FootprintLoad(lib, name)
        res[name] = [{'num': pad.GetNumber(), 'at': [r4(pad.GetPosition().x), r4(pad.GetPosition().y)],
                      'size': [r4(pad.GetSize(p.F_Cu).x), r4(pad.GetSize(p.F_Cu).y)], 'rot': round(pad.GetOrientationDegrees(), 1)}
                     for pad in fp.Pads()]
    with open(out, 'w') as f:
        json.dump(res, f, indent=1, sort_keys=True)
    print('pcblib: %s' % ', '.join('%s (%d pads)' % (n, len(v)) for n, v in sorted(res.items())))


if __name__ == '__main__':
    {'skeleton': skeleton, 'build': build, 'report': report, 'pcblib': pcblib, 'step_prep': step_prep}[sys.argv[1]](*sys.argv[2:])
