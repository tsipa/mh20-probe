"""Write a minimal AP214 STEP file of a solid cylinder (axis z, base at z = 0), e.g. a coin cell for the 3D model.

  step_cylinder.py OUT.step DIAMETER HEIGHT [NAME]

Three faces (two planes and the cylinder), one seam edge; millimetres. Used by easyeda_fp.py for the CR2477 cell that
sits in BT1 (the holder's own STEP has no cell).
"""
import sys


def cylinder_step(name, d, h):
    r = d / 2.0
    e = []

    def add(s):
        e.append(s)
        return '#%d' % len(e)

    ctx_unc = add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#{len},'distance_accuracy_value','confusion accuracy')")
    len_u = add('( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )')
    e[int(ctx_unc[1:]) - 1] = e[int(ctx_unc[1:]) - 1].replace('#{len}', len_u)
    ang_u = add('( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )')
    sol_u = add('( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )')
    ctx = add("( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((%s)) GLOBAL_UNIT_ASSIGNED_CONTEXT((%s,%s,%s)) "
              "REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') )" % (ctx_unc, len_u, ang_u, sol_u))
    o = add('CARTESIAN_POINT(\'\',(0.,0.,0.))')
    ot = add('CARTESIAN_POINT(\'\',(0.,0.,%.6f))' % h)
    dz = add("DIRECTION('',(0.,0.,1.))")
    dx = add("DIRECTION('',(1.,0.,0.))")
    ax0 = add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (o, dz, dx))
    axh = add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (ot, dz, dx))
    p0 = add("CARTESIAN_POINT('',(%.6f,0.,0.))" % r)
    ph = add("CARTESIAN_POINT('',(%.6f,0.,%.6f))" % (r, h))
    v0 = add("VERTEX_POINT('',%s)" % p0)
    vh = add("VERTEX_POINT('',%s)" % ph)
    c0 = add("CIRCLE('',%s,%.6f)" % (ax0, r))
    ch = add("CIRCLE('',%s,%.6f)" % (axh, r))
    lv = add("VECTOR('',%s,1.)" % dz)
    ln = add("LINE('',%s,%s)" % (p0, lv))
    e0 = add("EDGE_CURVE('',%s,%s,%s,.T.)" % (v0, v0, c0))
    eh = add("EDGE_CURVE('',%s,%s,%s,.T.)" % (vh, vh, ch))
    es = add("EDGE_CURVE('',%s,%s,%s,.T.)" % (v0, vh, ln))
    # bottom face: plane normal +z, face reversed (outward normal -z)
    pl0 = add("PLANE('',%s)" % ax0)
    lp0 = add("EDGE_LOOP('',(%s))" % add("ORIENTED_EDGE('',*,*,%s,.F.)" % e0))
    f0 = add("ADVANCED_FACE('',(%s),%s,.F.)" % (add("FACE_OUTER_BOUND('',%s,.T.)" % lp0), pl0))
    plh = add("PLANE('',%s)" % axh)
    lph = add("EDGE_LOOP('',(%s))" % add("ORIENTED_EDGE('',*,*,%s,.T.)" % eh))
    fh = add("ADVANCED_FACE('',(%s),%s,.T.)" % (add("FACE_OUTER_BOUND('',%s,.T.)" % lph), plh))
    cyl = add("CYLINDRICAL_SURFACE('',%s,%.6f)" % (ax0, r))
    lps = add("EDGE_LOOP('',(%s,%s,%s,%s))" % (add("ORIENTED_EDGE('',*,*,%s,.T.)" % e0), add("ORIENTED_EDGE('',*,*,%s,.T.)" % es),
                                                add("ORIENTED_EDGE('',*,*,%s,.F.)" % eh), add("ORIENTED_EDGE('',*,*,%s,.F.)" % es)))
    fs = add("ADVANCED_FACE('',(%s),%s,.T.)" % (add("FACE_BOUND('',%s,.T.)" % lps), cyl))
    shell = add("CLOSED_SHELL('',(%s,%s,%s))" % (f0, fh, fs))
    solid = add("MANIFOLD_SOLID_BREP('%s',%s)" % (name, shell))
    rep = add("ADVANCED_BREP_SHAPE_REPRESENTATION('',(%s,%s),%s)" % (ax0, solid, ctx))
    app = add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')")
    add("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,%s)" % app)
    prod = add("PRODUCT('%s','%s','',(%s))" % (name, name, add("PRODUCT_CONTEXT('',%s,'mechanical')" % app)))
    pdf = add("PRODUCT_DEFINITION_FORMATION('','',%s)" % prod)
    pd = add("PRODUCT_DEFINITION('design','',%s,%s)" % (pdf, add("PRODUCT_DEFINITION_CONTEXT('part definition',%s,'design')" % app)))
    pds = add("PRODUCT_DEFINITION_SHAPE('','',%s)" % pd)
    add("SHAPE_DEFINITION_REPRESENTATION(%s,%s)" % (pds, rep))
    # colour: light grey metal
    col = add("COLOUR_RGB('',0.78,0.78,0.80)")
    sty = add("SURFACE_STYLE_USAGE(.BOTH.,%s)" % add("SURFACE_SIDE_STYLE('',(%s))" % add(
        "SURFACE_STYLE_FILL_AREA(%s)" % add("FILL_AREA_STYLE('',(%s))" % add("FILL_AREA_STYLE_COLOUR('',%s)" % col)))))
    si = add("STYLED_ITEM('color',(%s),%s)" % (add("PRESENTATION_STYLE_ASSIGNMENT((%s))" % sty), solid))
    add("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',(%s),%s)" % (si, ctx))
    head = ['ISO-10303-21;', 'HEADER;', "FILE_DESCRIPTION(('%s'),'2;1');" % name,
            "FILE_NAME('%s.step','2026-01-01T00:00:00',(''),(''),'step_cylinder.py','','');" % name,
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));", 'ENDSEC;', 'DATA;']
    body = ['#%d=%s;' % (i + 1, s) for i, s in enumerate(e)]
    return '\n'.join(head + body + ['ENDSEC;', 'END-ISO-10303-21;']) + '\n'


if __name__ == '__main__':
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    out, d, h = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    name = sys.argv[4] if len(sys.argv) > 4 else 'cylinder'
    open(out, 'w', newline='\n').write(cylinder_step(name, d, h))
    print('wrote', out)
