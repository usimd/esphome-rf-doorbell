# Keyfob enclosure generator for FreeCAD 1.1 (run inside the FreeCAD GUI):
#   exec(open('<repo>/remote/enclosure/build_enclosure.py').read())
# Builds a part-based, spreadsheet-driven model in remote/remote.FCStd:
#   Params (Spreadsheet) drives every dimension via expressions.
#   Pebble / Cavity: master outer form (loft of offset planforms) and the same loft inset by `wall`.
#   TopShell, BottomShell, ButtonCover (TPU): App::Parts with PartDesign bodies
#   that consume the masters through SubShapeBinders.
#   PCBA: KicadStepUp import of remote.kicad_pcb (reference only).
# Coordinates: KicadStepUp places the board centre at the origin, top copper at z=0,
# KiCad +y maps to FreeCAD -y (antenna end = +y, keyring end = -y).
import math
import FreeCAD as App
import Part
import Sketcher

REPO = '/home/q425942/private/projects/esphome-rf-doorbell'
FCSTD = REPO + '/remote/remote.FCStd'
PCB = REPO + '/remote/remote.kicad_pcb'

PARAMS = [
    # name, value / formula, comment
    ('wall', 1.8, 'shell wall thickness'),
    ('clr', 0.3, 'PCB-to-wall clearance'),
    ('pcb_t', 1.6, 'PCB thickness'),
    ('z_top', 6.8, 'outer top (board top copper = 0)'),
    ('z_bot', -8.9, 'outer bottom'),
    ('z_mid', -0.8, 'widest section height'),
    ('e_t', 6.5, 'top edge rounding depth'),
    ('e_b', 5.5, 'bottom edge rounding depth'),
    ('n', 2.2, 'superellipse exponent of the edge profile'),
    ('yf', 38.5, 'antenna-end apex'),
    ('yb', -35.0, 'keyring-end apex'),
    ('Rf', 13.5, 'antenna-end arc radius'),
    ('Rb', 13.0, 'keyring-end arc radius'),
    ('Rs', 250.0, 'side arc radius'),
    ('cf', '=yf - Rf', 'antenna-end arc centre y'),
    ('cb', '=yb + Rb', 'keyring-end arc centre y'),
    ('z_split', 0.0, 'parting plane (board top)'),
    ('lip_h', 1.6, 'tongue height'),
    ('lip_tol', 0.15, 'tongue/groove clearance'),
    ('rib_w', 1.2, 'rib width'),
    ('sw_x', 0.0, 'SW1 actuator x'),
    ('sw_y', -12.3, 'SW1 actuator y'),
    ('sw_top', 4.4, 'SW1 actuator top z'),
    ('btn_d', 4.0, 'cover plunger diameter'),
    ('btn_gap', 0.1, 'plunger-to-actuator gap'),
    ('led_x', 4.5, 'D1 x'),
    ('led_y', -13.6, 'D1 y'),
    ('led_top', 1.1, 'D1 top z'),
    ('cov_rb', 5.8, 'TPU cover radius around the button'),
    ('cov_rl', 3.5, 'TPU cover radius around the LED'),
    ('cov_rec', 0.8, 'cover recess depth in the top shell'),
    ('cov_proud', 0.4, 'cover height above the shell surface'),
    ('cov_clr', 0.1, 'cover-to-recess clearance'),
    ('cov_band', 0.8, 'recess seat ledge width (printed as an overhang)'),
    ('cov_skirt', 0.8, 'cover skirt thickness through the opening'),
    ('cov_bead', 0.6, 'snap barb width (0.5 mm undercut past the opening; >= 1.5 nozzle widths)'),
    ('cov_bead_h', 0.9, 'snap barb height below the shell inner surface (tapered lead-in)'),
    ('cov_hinge', 0.6, 'flex ring thickness around the plunger'),
    ('cov_hinge_d', 6.4, 'flex ring outer diameter'),
    ('cov_win', 0.5, 'cover thickness over the LED'),
    ('cov_win_d', 2.4, 'LED window diameter'),
    ('screw_y', -23.6, 'M2 closure screw y'),
    ('screw_pilot', 1.6, 'M2 self-tapping pilot hole'),
    ('screw_clear', 2.4, 'M2 clearance hole'),
    ('screw_head', 4.2, 'M2 head counterbore'),
    ('screw_len', 10.0, 'M2 screw length'),
    ('boss_d', 5.0, 'screw boss diameter'),
    ('ring_y', -29.5, 'keyring hole y'),
    ('ring_d', 5.5, 'keyring hole diameter'),
    ('ring_bar_t', 2.6, 'ring bridge height above the split (clears the groove)'),
    ('ring_bar_b', 2.0, 'ring bridge depth below the split'),
    ('scoop_y', -33.5, 'keyring scoop centre y'),
    ('scoop_rx', 6.0, 'keyring scoop half width'),
    ('scoop_ry', 7.0, 'keyring scoop half length'),
    ('scoop_rz', 9.0, 'keyring scoop depth radius (must reach past the outer surface)'),
    ('tail_w', 7.0, 'solid tail half width (keeps the scoops out of the cavity)'),
    ('ring_boss', 8.5, 'keyring hole surround diameter'),
    ('ant_r', 9.2, 'antenna U-path radius around (0, cf), just inside the nose wall; legs end ~0.5 mm in front of the PCB'),
    ('ant_a', 0.0, 'optional sine fold amplitude (0: smooth U; FPC bends must stay >= ~5 mm radius)'),
    ('ant_per', 4.0, 'sine fold periods (only if ant_a > 0)'),
    ('ant_h', 10.0, 'antenna FPC width (stands on edge)'),
    ('ant_slot', 0.5, 'antenna slot width'),
    ('hook_w', 8.0, 'front hook width'),
    ('hook_t', 1.2, 'front hook tab thickness'),
    ('hook_barb', 0.8, 'front hook barb depth (engages ~0.3 mm behind the wall)'),
    ('hook_ro', '=Rf - wall - 0.6', 'front hook outer radius about (0, cf)'),
    ('ant_rib', 0.8, 'antenna slot rib thickness'),
    ('ant_rib_h', 2.5, 'antenna slot rib height'),
    ('ant_z0', -6.3, 'antenna lower edge z'),
    ('ant_len', 38.0, 'antenna FPC length'),
    ('pcb_hw', 11.0, 'PCB half width (KiCad 22 mm)'),
    ('pcb_hl', 20.0, 'PCB half length (KiCad 40 mm)'),
    ('bump_y', 10.0, 'PCB side bump y'),
    ('bump_r', 1.0, 'PCB side bump radius'),
    ('end_rib_x', 4.6, 'PCB end support/clamp rib x (inboard of the antenna legs)'),
    ('end_loc_x', 2.5, 'PCB end locating rib x'),
]
# Loft sections: u = normalised distance from z_mid (negative = below).
SECTIONS = [-1.0, -0.92, -0.75, -0.45, 0.0, 0.45, 0.75, 0.92, 1.0]


def get_doc():
    for d in App.listDocuments().values():
        if d.FileName == FCSTD:
            return d
    return App.openDocument(FCSTD)


def clear(doc):
    for o in list(doc.Objects):
        try:
            doc.removeObject(o.Name)
        except Exception:
            pass


def make_params(doc):
    s = doc.addObject('Spreadsheet::Sheet', 'Params')
    s.set('A1', 'Parameter'); s.set('B1', 'Value'); s.set('C1', 'Comment')
    r = 2
    for name, val, com in PARAMS:
        s.set('A%d' % r, name)
        s.set('B%d' % r, str(val) if isinstance(val, str) else '%g' % val)
        s.setAlias('B%d' % r, name)
        s.set('C%d' % r, com)
        r += 1
    # (alias prefix, top, bottom, top rounding, bottom rounding, base inset)
    for pre, zt, zb, et, eb, d0 in (('', 'z_top', 'z_bot', 'e_t', 'e_b', '0'),
                                    ('c', '(z_top - wall)', '(z_bot + wall)', '(e_t - wall)', '(e_b - wall)', 'wall')):
        r += 1
        s.set('A%d' % r, '%ssection' % pre); s.set('B%d' % r, 'z'); s.set('C%d' % r, 'inset')
        r += 1
        for i, u in enumerate(SECTIONS):
            e = et if u >= 0 else eb
            zr = '(%s - z_mid)' % zt if u >= 0 else '(z_mid - %s)' % zb
            s.set('A%d' % r, '%ss%d' % (pre, i))
            s.set('B%d' % r, '=z_mid %s %g * %s' % ('+' if u >= 0 else '-', abs(u), zr))
            s.setAlias('B%d' % r, '%sz_s%d' % (pre, i))
            if abs(u) >= 1:
                s.set('C%d' % r, '=%s + %s' % (d0, e))
            else:
                s.set('C%d' % r, '=%s + %s * (1 - pow(1 - pow(%g; n); 1 / n))' % (d0, e, abs(u)))
            s.setAlias('C%d' % r, '%sd_s%d' % (pre, i))
            r += 1
    doc.recompute()
    return s


def pv(name):
    return float(App.ActiveDocument.Params.get(name))


def egg_geom(Rf, Rb, Rs, cf, cb):
    A, B = Rs - Rf, Rs - Rb
    ys = (cf + cb) / 2 + (A * A - B * B) / (2 * (cb - cf))
    xs = -math.sqrt(A * A - (ys - cf) ** 2)
    return xs, ys


def add_egg(sk, inset, inset_expr):
    """Add the 4-arc egg planform, offset inward by `inset`, fully constrained via Params."""
    Rf, Rb, Rs, cf, cb = (pv(k) for k in ('Rf', 'Rb', 'Rs', 'cf', 'cb'))
    xs, ys = egg_geom(Rf, Rb, Rs, cf, cb)
    V = App.Vector
    Cf, Cb, Cr, Cl = V(0, cf, 0), V(0, cb, 0), V(xs, ys, 0), V(-xs, ys, 0)

    def tp(c_side, c_end):
        u = (c_end - c_side); u.normalize()
        return c_side + u * (Rs - inset)

    def ang(p, c):
        return math.atan2(p.y - c.y, p.x - c.x)

    Tfr, Tbr, Tfl, Tbl = tp(Cr, Cf), tp(Cr, Cb), tp(Cl, Cf), tp(Cl, Cb)

    def arc(c, r, a1, a2):
        while a2 <= a1:
            a2 += 2 * math.pi
        return Part.ArcOfCircle(Part.Circle(c, V(0, 0, 1), r), a1, a2)

    g0 = sk.GeometryCount
    sk.addGeometry([
        arc(Cf, Rf - inset, ang(Tfr, Cf), ang(Tfl, Cf)),   # front
        arc(Cl, Rs - inset, ang(Tfl, Cl), ang(Tbl, Cl)),   # left side
        arc(Cb, Rb - inset, ang(Tbl, Cb), ang(Tbr, Cb)),   # back
        arc(Cr, Rs - inset, ang(Tbr, Cr), ang(Tfr, Cr)),   # right side
    ], False)
    f, l, b, r = g0, g0 + 1, g0 + 2, g0 + 3
    cons = [Sketcher.Constraint('Tangent', f, 2, l, 1), Sketcher.Constraint('Tangent', l, 2, b, 1),
            Sketcher.Constraint('Tangent', b, 2, r, 1), Sketcher.Constraint('Tangent', r, 2, f, 1),
            Sketcher.Constraint('PointOnObject', f, 3, -2), Sketcher.Constraint('PointOnObject', b, 3, -2)]
    sk.addConstraint(cons)
    exprs = [(Sketcher.Constraint('DistanceY', -1, 1, f, 3, cf), 'Params.cf'),
             (Sketcher.Constraint('DistanceY', b, 3, -1, 1, -cb), '-Params.cb'),
             (Sketcher.Constraint('Radius', f, Rf - inset), 'Params.Rf - (%s)' % inset_expr),
             (Sketcher.Constraint('Radius', b, Rb - inset), 'Params.Rb - (%s)' % inset_expr),
             (Sketcher.Constraint('Radius', l, Rs - inset), 'Params.Rs - (%s)' % inset_expr),
             (Sketcher.Constraint('Radius', r, Rs - inset), 'Params.Rs - (%s)' % inset_expr)]
    for c, e in exprs:
        i = sk.addConstraint(c)
        sk.setExpression('Constraints[%d]' % i, e)


def xy_sketch(body, name, z_expr):
    sk = body.newObject('Sketcher::SketchObject', name)
    sk.AttachmentSupport = [(body.Origin.OriginFeatures[3], '')]  # XY_Plane
    sk.MapMode = 'FlatFace'
    sk.setExpression('.AttachmentOffset.Base.z', z_expr)
    return sk


def make_loft(doc, name, pre):
    body = doc.addObject('PartDesign::Body', name)
    secs = []
    for i in range(len(SECTIONS)):
        sk = xy_sketch(body, '%sSec%d' % (name, i), 'Params.%sz_s%d' % (pre, i))
        add_egg(sk, pv('%sd_s%d' % (pre, i)), 'Params.%sd_s%d' % (pre, i))
        sk.Visibility = False
        secs.append(sk)
    loft = body.newObject('PartDesign::AdditiveLoft', name + 'Form')
    loft.Profile = secs[0]
    loft.Sections = secs[1:]
    loft.Ruled = False
    doc.recompute()
    return body


def make_pebble(doc):
    # Cavity: same construction inset by `wall` (clean B-spline faces, unlike Part::Offset).
    return make_loft(doc, 'Pebble', ''), make_loft(doc, 'Cavity', 'c')


def build_masters():
    doc = get_doc()
    App.setActiveDocument(doc.Name)
    clear(doc)
    make_params(doc)
    peb, cav = make_pebble(doc)
    masters = doc.addObject('App::DocumentObjectGroup', 'Masters')
    masters.addObject(peb); masters.addObject(cav)
    cav.Visibility = False
    doc.recompute()
    return doc


def import_pcba(doc):
    """Copy the KicadStepUp import (ksu.open(PCB) creates document 'remote') as reference part."""
    src = App.listDocuments().get('remote')
    if src is None or src is doc:
        import kicadStepUptools as ksu
        ksu.open(PCB)  # shows an info dialog when done
        src = App.ActiveDocument
    board = [o for o in src.RootObjects if o.TypeId == 'App::Part' and o.Name.startswith('Board')][0]
    part = doc.copyObject(board, True)
    part.Label = 'PCBA'
    App.setActiveDocument(doc.Name)
    return part


def solid_of(obj):
    sh = obj.Shape.copy()
    sols = sh.Solids
    return Part.makeCompound(sols) if sols else sh


# ---------------------------------------------------------------- feature helpers
import re
_PNAMES = None


def ex(e):
    """Prefix parameter names in an expression with 'Params.'."""
    global _PNAMES
    if _PNAMES is None:
        _PNAMES = sorted({p[0] for p in PARAMS}, key=len, reverse=True)
    e = str(e)
    return re.sub(r'\b(%s)\b' % '|'.join(_PNAMES), r'Params.\1', e)


def attach_xy(body, f):
    f.AttachmentSupport = [(body.Origin.OriginFeatures[3], '')]
    f.MapMode = 'FlatFace'


def box(body, kind, name, x0, x1, y0, y1, z0, z1):
    f = body.newObject('PartDesign::%sBox' % kind, name)
    attach_xy(body, f)
    f.setExpression('Length', ex('(%s) - (%s)' % (x1, x0)))
    f.setExpression('Width', ex('(%s) - (%s)' % (y1, y0)))
    f.setExpression('Height', ex('(%s) - (%s)' % (z1, z0)))
    for ax, v in (('x', x0), ('y', y0), ('z', z0)):
        f.setExpression('.AttachmentOffset.Base.' + ax, ex(v))
    return f


def cyl(body, kind, name, d, x, y, z0, z1):
    f = body.newObject('PartDesign::%sCylinder' % kind, name)
    attach_xy(body, f)
    f.setExpression('Radius', ex('(%s) / 2' % d))
    f.setExpression('Height', ex('(%s) - (%s)' % (z1, z0)))
    for ax, v in (('x', x), ('y', y), ('z', z0)):
        f.setExpression('.AttachmentOffset.Base.' + ax, ex(v))
    return f


def sphere(body, kind, name, r, x, y, z):
    f = body.newObject('PartDesign::%sSphere' % kind, name)
    attach_xy(body, f)
    f.setExpression('Radius', ex(r))
    for ax, v in (('x', x), ('y', y), ('z', z)):
        f.setExpression('.AttachmentOffset.Base.' + ax, ex(v))
    return f


def binder(body, name, src):
    b = body.newObject('PartDesign::SubShapeBinder', name)
    b.Support = [(src, '')]
    b.Visibility = False
    return b


_BOOLS = []


def boolean(body, name, typ, tool):
    f = body.newObject('PartDesign::Boolean', name)
    f.Type = typ
    f.addObjects([tool])
    _BOOLS.append((f, tool))
    return f


def fix_booleans(doc):
    # Adding later features to the body can drop a Boolean's tool list; restore it.
    for f, tool in _BOOLS:
        if tool not in f.Group:
            f.Group = [tool]
            f.touch()
    doc.recompute()


def ring(body, name, inset_out, inset_in):
    """Pad/Pocket of the band between two egg offsets at the parting plane."""
    sk = xy_sketch(body, name + 'Sketch', 'Params.z_split')
    for e in (inset_out, inset_in):
        add_egg(sk, _evalf(e), ex(e))
    sk.Visibility = False
    return sk


def _evalf(e):
    v = App.ActiveDocument.Params.evalExpression(ex(e))
    return float(getattr(v, 'Value', v))


def arc_band(body, kind, name, r_in, r_out, half_w, z0, z1):
    """Pad/Pocket of a band between two arcs about (0, cf), cut off at x = +-half_w, from z0 to z1."""
    V = App.Vector
    cf, ri, ro, hw = (_evalf(e) for e in ('cf', r_in, r_out, half_w))
    sk = xy_sketch(body, name + 'Sketch', ex(z0 if kind == 'Additive' else z1))
    sk.Visibility = False

    def arc(r):
        a = math.atan2(math.sqrt(r * r - hw * hw), hw)
        return Part.ArcOfCircle(Part.Circle(V(0, cf, 0), V(0, 0, 1), r), a, math.pi - a)
    pr = lambda r, sx: V(sx * hw, cf + math.sqrt(r * r - hw * hw), 0)
    sk.addGeometry([arc(ro), arc(ri), Part.LineSegment(pr(ro, 1), pr(ri, 1)),
                    Part.LineSegment(pr(ro, -1), pr(ri, -1))], False)
    sk.addConstraint([
        Sketcher.Constraint('Coincident', 0, 3, 1, 3), Sketcher.Constraint('PointOnObject', 0, 3, -2),
        Sketcher.Constraint('Coincident', 2, 1, 0, 1), Sketcher.Constraint('Coincident', 2, 2, 1, 1),
        Sketcher.Constraint('Coincident', 3, 1, 0, 2), Sketcher.Constraint('Coincident', 3, 2, 1, 2),
        Sketcher.Constraint('Vertical', 2), Sketcher.Constraint('Vertical', 3),
        Sketcher.Constraint('Symmetric', 0, 1, 0, 2, -2)])
    for c, e in ((Sketcher.Constraint('DistanceY', -1, 1, 0, 3, cf), 'cf'),
                 (Sketcher.Constraint('Radius', 0, ro), r_out), (Sketcher.Constraint('Radius', 1, ri), r_in),
                 (Sketcher.Constraint('DistanceX', 3, 1, 2, 1, 2 * hw), '2 * (%s)' % half_w)):
        sk.setExpression('Constraints[%d]' % sk.addConstraint(c), ex(e))
    f = body.newObject('PartDesign::Pad' if kind == 'Additive' else 'PartDesign::Pocket', name)
    f.Profile = sk
    f.setExpression('Length', ex('(%s) - (%s)' % (z1, z0)))
    return f


def drop(body, kind, name, off, z0, z1):
    """Pad/Pocket of the cover outline (hull of circles at the button and the LED) offset by `off`."""
    V = App.Vector
    sx, sy, lx, ly, rb, rl, o = (_evalf(e) for e in ('sw_x', 'sw_y', 'led_x', 'led_y', 'cov_rb', 'cov_rl', off))
    rb, rl = rb + o, rl + o
    cb, cl = V(sx, sy, 0), V(lx, ly, 0)
    u = cl - cb
    D = u.Length
    u = u * (1 / D)
    w = V(-u.y, u.x, 0)
    k = (rb - rl) / D
    s = math.sqrt(1 - k * k)
    n1, n2 = u * k + w * s, u * k - w * s      # outward normals of the two tangent lines
    a1, a2 = math.atan2(n1.y, n1.x), math.atan2(n2.y, n2.x)
    a2 = a2 if a2 > a1 else a2 + 2 * math.pi
    sk = xy_sketch(body, name + 'Sketch', ex(z0 if kind == 'Additive' else z1))
    sk.Visibility = False
    sk.addGeometry([
        Part.ArcOfCircle(Part.Circle(cb, V(0, 0, 1), rb), a1, a2),
        Part.LineSegment(cb + n2 * rb, cl + n2 * rl),
        Part.ArcOfCircle(Part.Circle(cl, V(0, 0, 1), rl), a2, a1 + 2 * math.pi),
        Part.LineSegment(cl + n1 * rl, cb + n1 * rb)], False)
    sk.addConstraint([
        Sketcher.Constraint('Tangent', 0, 2, 1, 1), Sketcher.Constraint('Tangent', 1, 2, 2, 1),
        Sketcher.Constraint('Tangent', 2, 2, 3, 1), Sketcher.Constraint('Tangent', 3, 2, 0, 1)])
    cons = [(Sketcher.Constraint('DistanceY', -1, 1, 0, 3, sy), 'sw_y'),
            (Sketcher.Constraint('DistanceY', -1, 1, 2, 3, ly), 'led_y'),
            (Sketcher.Constraint('Radius', 0, rb), 'cov_rb + (%s)' % off),
            (Sketcher.Constraint('Radius', 2, rl), 'cov_rl + (%s)' % off)]
    for g, x, e in ((0, sx, 'sw_x'), (2, lx, 'led_x')):
        if abs(x) < 1e-9:
            sk.addConstraint(Sketcher.Constraint('PointOnObject', g, 3, -2))
        else:
            cons.append((Sketcher.Constraint('DistanceX', -1, 1, g, 3, x), e))
    for c, e in cons:
        sk.setExpression('Constraints[%d]' % sk.addConstraint(c), ex(e))
    f = body.newObject('PartDesign::Pad' if kind == 'Additive' else 'PartDesign::Pocket', name)
    f.Profile = sk
    f.setExpression('Length', ex('(%s) - (%s)' % (z1, z0)))
    return f


def ellipsoid(body, kind, name, rx, ry, rz, x, y, z):
    f = body.newObject('PartDesign::%sEllipsoid' % kind, name)
    attach_xy(body, f)
    for prop, e in (('Radius1', rz), ('Radius2', rx), ('Radius3', ry)):
        f.setExpression(prop, ex(e))
    for ax, v in (('x', x), ('y', y), ('z', z)):
        f.setExpression('.AttachmentOffset.Base.' + ax, ex(v))
    return f


def new_part(doc, name):
    part = doc.addObject('App::Part', name)
    body = doc.addObject('PartDesign::Body', name + 'Body')
    part.addObject(body)
    return part, body


# ---------------------------------------------------------------- antenna (FPC bent into a U along the nose wall)
def antenna_points(ext=0.0):
    """Antenna centre line: U path (semicircle of radius ant_r about (0, cf) plus straight legs back
    towards the PCB), optionally with a sine fold of amplitude ant_a; legs sized for length ant_len."""
    cf, r0, a, per, L = (pv(k) for k in ('cf', 'ant_r', 'ant_a', 'ant_per', 'ant_len'))
    V = App.Vector

    def pts(leg, n=900):
        arc = math.pi * r0
        tot = 2 * leg + arc
        out = []
        for i in range(n + 1):
            s_ = tot * i / n
            if s_ < leg:                      # right leg, upwards
                c, nrm = V(r0, cf - leg + s_, 0), V(1, 0, 0)
            elif s_ <= leg + arc:             # semicircle, right to left
                th = (s_ - leg) / r0
                nrm = V(math.cos(th), math.sin(th), 0)
                c = V(0, cf, 0) + nrm * r0
            else:                             # left leg, downwards
                c, nrm = V(-r0, cf - (s_ - leg - arc), 0), V(-1, 0, 0)
            out.append(c + nrm * (a * math.sin(2 * math.pi * per * i / n)))
        return out

    def length(p):
        return sum((p[i + 1] - p[i]).Length for i in range(len(p) - 1))

    lo, hi = 0.0, 20.0
    for _ in range(50):
        mid = (lo + hi) / 2
        if length(pts(mid)) < L:
            lo = mid
        else:
            hi = mid
    p = pts(lo)
    if ext:
        d0 = (p[0] - p[1]); d0.normalize()
        d1 = (p[-1] - p[-2]); d1.normalize()
        p = [p[0] + d0 * ext] + p + [p[-1] + d1 * ext]
    return p, lo


def band(p, o1, o2):
    """Face between the signed offsets o1 < o2 of the polyline p (square ends)."""
    s1, s2 = [], []
    for i in range(len(p)):
        t = p[min(i + 1, len(p) - 1)] - p[max(i - 1, 0)]
        t.normalize()
        nrm = App.Vector(-t.y, t.x, 0)
        s1.append(p[i] + nrm * o1)
        s2.append(p[i] + nrm * o2)
    b1 = Part.BSplineCurve(); b1.approximate(s1, Tolerance=0.005)
    b2 = Part.BSplineCurve(); b2.approximate(s2[::-1], Tolerance=0.005)
    w = Part.Wire([b1.toShape(), Part.makeLine(s1[-1], s2[-1]), b2.toShape(), Part.makeLine(s2[0], s1[0])])
    return Part.Face(w)


def make_antenna_refs(doc):
    z0, h, slot, rib, rh = (pv(k) for k in ('ant_z0', 'ant_h', 'ant_slot', 'ant_rib', 'ant_rib_h'))
    zb, zt = pv('z_bot'), pv('z_top')
    path, leg = antenna_points()
    fpc = band(path, -0.075, 0.075).extrude(App.Vector(0, 0, h))
    fpc.translate(App.Vector(0, 0, z0))
    ant = doc.addObject('Part::Feature', 'Antenna')
    ant.Shape = fpc
    ant.Label = 'Antenna (Molex 211140, U-bent r%.1f, legs %.1f mm)' % (pv('ant_r'), leg)
    walls = Part.makeCompound([band(path, slot / 2, slot / 2 + rib), band(path, -slot / 2 - rib, -slot / 2)])
    lo = walls.extrude(App.Vector(0, 0, (z0 + rh) - (zb - 1)))
    lo.translate(App.Vector(0, 0, zb - 1))
    hi = walls.extrude(App.Vector(0, 0, (zt + 1) - (z0 + h - rh)))
    hi.translate(App.Vector(0, 0, z0 + h - rh))
    r_lo = doc.addObject('Part::Feature', 'AntennaRibsLow'); r_lo.Shape = lo
    r_hi = doc.addObject('Part::Feature', 'AntennaRibsHigh'); r_hi.Shape = hi
    for o in (r_lo, r_hi):
        o.Visibility = False
    return ant, r_lo, r_hi


# ---------------------------------------------------------------- shells
def common_start(body, peb, cav):
    pr = binder(body, body.Name + 'PebbleRef', peb)
    cr = binder(body, body.Name + 'CavityRef', cav)
    body.Document.recompute()  # binders must hold a shape before the first Boolean runs
    boolean(body, 'Form', 'Fuse', pr)
    boolean(body, 'Hollow', 'Cut', cr)


def make_bottom(doc, peb, cav, ribs_lo):
    part, b = new_part(doc, 'BottomShell')
    common_start(b, peb, cav)
    box(b, 'Subtractive', 'SplitCut', '-40', '40', '-40', '40', 'z_split', 'z_top + 5')
    for s, n in ((1, 'R'), (-1, 'L')):
        X = (lambda a, c: (a, c)) if s > 0 else (lambda a, c: ('-(%s)' % c, '-(%s)' % a))
        for yy, tag in (('bump_y + 1.6', 'Front'), ('-bump_y - 1.6', 'Rear')):
            x0, x1 = X('pcb_hw - 0.8', 'pcb_hw + 6')
            box(b, 'Additive', 'Support%s%s' % (tag, n), x0, x1, '%s - rib_w / 2' % yy, '%s + rib_w / 2' % yy, 'z_bot - 1', '-pcb_t')
        x0, x1 = X('pcb_hw + 0.15', 'pcb_hw + 6')
        for yy, tag in (('bump_y - bump_r - 0.15 - rib_w', 'A'), ('bump_y + bump_r + 0.15', 'B')):
            box(b, 'Additive', 'Locate%s%s' % (tag, n), x0, x1, yy, '%s + rib_w' % yy, 'z_bot - 1', 'z_split - 0.2')
        x0, x1 = X('pcb_hw + bump_r + 0.15', 'pcb_hw + 6')
        box(b, 'Additive', 'LocateBump%s' % n, x0, x1, 'bump_y - rib_w / 2', 'bump_y + rib_w / 2', 'z_bot - 1', 'z_split - 0.2')
        for yy, tag in (('pcb_hl', 'Front'), ('-pcb_hl', 'Rear')):
            sg = 1 if tag == 'Front' else -1
            xx = '%send_rib_x' % ('' if s > 0 else '-')
            y0, y1 = ('%s - 0.8' % yy, '%s + 6' % yy) if sg > 0 else ('%s - 6' % yy, '%s + 0.8' % yy)
            box(b, 'Additive', 'SupportEnd%s%s' % (tag, n), '%s - rib_w / 2' % xx, '%s + rib_w / 2' % xx, y0, y1, 'z_bot - 1', '-pcb_t')
            xx = '%send_loc_x' % ('' if s > 0 else '-')
            y0, y1 = ('%s + 0.15' % yy, '%s + 6' % yy) if sg > 0 else ('%s - 6' % yy, '%s - 0.15' % yy)
            box(b, 'Additive', 'LocateEnd%s%s' % (tag, n), '%s - rib_w / 2' % xx, '%s + rib_w / 2' % xx, y0, y1, 'z_bot - 1', 'z_split - 0.2')
    cyl(b, 'Additive', 'ScrewBoss', 'boss_d', '0', 'screw_y', 'z_bot - 1', 'z_split')
    cyl(b, 'Additive', 'RingBoss', 'ring_boss', '0', 'ring_y', 'z_bot - 1', 'z_split')
    box(b, 'Additive', 'TailFill', '-tail_w', 'tail_w', 'yb - 1', 'ring_y + 3', 'z_bot - 1', 'z_split')
    boolean(b, 'AntennaRibs', 'Fuse', binder(b, 'AntennaRibsLowRef', ribs_lo))
    boolean(b, 'Trim', 'Common', binder(b, b.Name + 'TrimRef', peb))
    sk = ring(b, 'Tongue', 'wall / 2 + lip_tol', 'wall')
    pad = b.newObject('PartDesign::Pad', 'Tongue')
    pad.Profile = sk
    pad.setExpression('Length', ex('lip_h'))
    cyl(b, 'Subtractive', 'ScrewHole', 'screw_clear', '0', 'screw_y', 'z_bot - 1', 'z_split + 1')
    cyl(b, 'Subtractive', 'ScrewHead', 'screw_head', '0', 'screw_y', 'z_bot - 1', 'sw_top - 0.4 - screw_len')
    cyl(b, 'Subtractive', 'RingHole', 'ring_d', '0', 'ring_y', 'z_bot - 1', 'z_split + 1')
    ellipsoid(b, 'Subtractive', 'RingScoop', 'scoop_rx', 'scoop_ry', 'scoop_rz', '0', 'scoop_y', 'z_split - ring_bar_b - scoop_rz')
    arc_band(b, 'Subtractive', 'HookPocket', 'hook_ro - 0.1', 'hook_ro + hook_barb + 0.2', 'hook_w / 2 + 0.3', '-2.8', '-1.7')
    return part, b


def make_top(doc, peb, cav, ribs_hi):
    part, b = new_part(doc, 'TopShell')
    common_start(b, peb, cav)
    box(b, 'Subtractive', 'SplitCut', '-40', '40', '-40', '40', 'z_bot - 5', 'z_split')
    for s, n in ((1, 'R'), (-1, 'L')):
        X = (lambda a, c: (a, c)) if s > 0 else (lambda a, c: ('-(%s)' % c, '-(%s)' % a))
        for yy, tag in (('4', 'A'), ('-6', 'B'), ('12', 'C')):
            x0, x1 = X('pcb_hw - 0.8', 'pcb_hw + 6')
            box(b, 'Additive', 'Clamp%s%s' % (tag, n), x0, x1, '%s - rib_w / 2' % yy, '%s + rib_w / 2' % yy, 'z_split', 'z_top + 1')
        xx = '%send_rib_x' % ('' if s > 0 else '-')
        box(b, 'Additive', 'ClampFront%s' % n, '%s - rib_w / 2' % xx, '%s + rib_w / 2' % xx, 'pcb_hl - 0.4', 'pcb_hl + 6', 'z_split', 'z_top + 1')
        box(b, 'Additive', 'ClampRear%s' % n, '%s - rib_w / 2' % xx, '%s + rib_w / 2' % xx, '-pcb_hl - 6', '-pcb_hl + 0.8', 'z_split', 'z_top + 1')
    cyl(b, 'Additive', 'ScrewBoss', 'boss_d', '0', 'screw_y', 'z_split', 'z_top + 1')
    cyl(b, 'Additive', 'RingBoss', 'ring_boss', '0', 'ring_y', 'z_split', 'z_top + 1')
    box(b, 'Additive', 'TailFill', '-tail_w', 'tail_w', 'yb - 1', 'ring_y + 3', 'z_split', 'z_top + 1')
    arc_band(b, 'Additive', 'HookTab', 'hook_ro - hook_t', 'hook_ro', 'hook_w / 2', '-2.6', 'z_top + 1')
    arc_band(b, 'Additive', 'HookBarb', 'hook_ro - 0.1', 'hook_ro + hook_barb', 'hook_w / 2', '-2.6', '-1.9')
    boolean(b, 'AntennaRibs', 'Fuse', binder(b, 'AntennaRibsHighRef', ribs_hi))
    boolean(b, 'Trim', 'Common', binder(b, b.Name + 'TrimRef', peb))
    sk = ring(b, 'Groove', 'wall / 2', 'wall + 0.5')
    pk = b.newObject('PartDesign::Pocket', 'Groove')
    pk.Profile = sk
    pk.Reversed = True
    pk.setExpression('Length', ex('lip_h + lip_tol'))
    drop(b, 'Subtractive', 'CoverRecess', 'cov_clr', 'z_top - cov_rec', 'z_top + 1')
    drop(b, 'Subtractive', 'CoverOpening', '-cov_band', 'z_split', 'z_top')
    cyl(b, 'Subtractive', 'ScrewPilot', 'screw_pilot', '0', 'screw_y', 'z_split - 1', 'sw_top - 0.2')
    cyl(b, 'Subtractive', 'RingHole', 'ring_d', '0', 'ring_y', 'z_split - 1', 'z_top + 1')
    ellipsoid(b, 'Subtractive', 'RingScoop', 'scoop_rx', 'scoop_ry', 'scoop_rz', '0', 'scoop_y', 'z_split + ring_bar_t + scoop_rz')
    return part, b


def make_cover(doc):
    """TPU cover over button and LED: sits on a seat ledge in the top-shell recess, a skirt with a snap
    barb hooks under the shell from inside; flex ring around the plunger, thinned LED window."""
    part, b = new_part(doc, 'ButtonCover')
    zr = 'z_top - cov_rec'
    drop(b, 'Additive', 'Plate', '0', zr, 'z_top + cov_proud')
    zi = 'z_top - wall'  # shell inner surface under the recess
    sk = '-cov_band - cov_clr'
    drop(b, 'Additive', 'Skirt', sk, '%s - cov_bead_h' % zi, zr)
    drop(b, 'Subtractive', 'SkirtInner', '%s - cov_skirt' % sk, '%s - cov_bead_h - 1' % zi, zr)
    # tapered from flush with the skirt at the bottom (lead-in) to full width at the flat shoulder
    barb = drop(b, 'Additive', 'Barb', sk, '%s - cov_bead_h' % zi, '%s - 0.05' % zi)
    barb.setExpression('TaperAngle', ex('atan(cov_bead / (cov_bead_h - 0.05))'))
    drop(b, 'Subtractive', 'BarbInner', '%s - cov_skirt' % sk, '%s - cov_bead_h - 1' % zi, zi)
    cyl(b, 'Subtractive', 'Hinge', 'cov_hinge_d', 'sw_x', 'sw_y', '%s - 1' % zr, 'z_top + cov_proud - cov_hinge')
    cyl(b, 'Additive', 'Plunger', 'btn_d', 'sw_x', 'sw_y', 'sw_top + btn_gap', 'z_top + cov_proud - cov_hinge')
    cyl(b, 'Subtractive', 'LedWindow', 'cov_win_d', 'led_x', 'led_y', '%s - 1' % zr, 'z_top + cov_proud - cov_win')
    return part, b


def build_all(with_pcba=True):
    doc = build_masters()
    if with_pcba:
        import_pcba(doc)
    ant, rlo, rhi = make_antenna_refs(doc)
    ref = doc.addObject('App::Part', 'AntennaRef')
    for o in (ant, rlo, rhi):
        ref.addObject(o)
    peb, cav = doc.Pebble, doc.Cavity
    make_bottom(doc, peb, cav, rlo)
    make_top(doc, peb, cav, rhi)
    make_cover(doc)
    peb.Visibility = False
    doc.recompute()
    fix_booleans(doc)
    if App.GuiUp:
        for n, c in (('TopShellBody', (0.85, 0.85, 0.88)), ('BottomShellBody', (0.3, 0.32, 0.36)),
                     ('ButtonCoverBody', (0.9, 0.45, 0.1))):
            doc.getObject(n).ViewObject.ShapeAppearance = [App.Material(DiffuseColor=c)]
    return doc


PRINT_FLIP = {'TopShell': True, 'BottomShell': False, 'ButtonCover': True}


def export_prints(doc, out=REPO + '/remote/enclosure/'):
    """Write one STL per printed part in print orientation (outer face down, centred, z min = 0)."""
    import MeshPart
    for n, flip in PRINT_FLIP.items():
        s = doc.getObject(n + 'Body').Shape.copy()
        if flip:
            s.rotate(App.Vector(), App.Vector(1, 0, 0), 180)
        bb = s.BoundBox
        s.translate(App.Vector(-bb.Center.x, -bb.Center.y, -bb.ZMin))
        m = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.02, AngularDeflection=0.08, Relative=False)
        assert m.isSolid() and not m.hasNonManifolds(), n
        m.write(out + 'keyfob_%s.stl' % n.lower())
