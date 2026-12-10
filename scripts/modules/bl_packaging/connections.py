# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later

"""Independent 4D connection coupons; no claim of a general carton fastener.

All removal, solid contacts, face coverage and translation intervals use the
existing C++ kernel. Python supplies named sketch constraints and assemblies.
The ear junction is the union of ideal square-bend segments: overlapping
cross sections are subtracted, never exempted from collision checks. It is
not a calibrated finite crease or a proof of constant blank volume.
"""

import math
from uuid import uuid4

from .document import Boundary, Document, Joint, Region
from .folding import IDENTITY, _native, point, rotation
from .validation import TOLERANCE_MM, cutouts, polygon
from . import mounted

STAPLE = 'PREPUNCHED_STAPLE_COUPON_V1'
LOCK = 'FOLD_EAR_T_LOCK_COUPON_V1'
TEMPLATES = frozenset((STAPLE, LOCK)) | mounted.TEMPLATES
LABELS = {STAPLE: '钉合 · 预冲孔搭接试件', LOCK: 'T 形折耳插锁 · 独立试件'} | mounted.LABELS
DEFAULTS = {
    STAPLE: dict(COUPON_WIDTH=60, COUPON_HEIGHT=40, OVERLAP=16, THICKNESS=.4,
                 STAPLE_PITCH=12, WIRE_SIZE=.6, HOLE_CLEARANCE=.05, LEG_LENGTH=4.8),
    LOCK: dict(COUPON_WIDTH=60, COUPON_HEIGHT=40, THICKNESS=.4, NECK_WIDTH=8,
               NECK_HEIGHT=18, HEAD_WIDTH=16, HEAD_DEPTH=6, SLOT_LENGTH=10, SLOT_WIDTH=6),
}
DEFAULTS.update(mounted.DEFAULTS)


def selected(document):
    return document.template_id in TEMPLATES


def values(document):
    return {k: v.value for k, v in document.parameters.items()}


def _check(template, p):
    if any(not math.isfinite(v) or not 0 < v <= 10000 for v in p.values()):
        raise ValueError('CONNECTION_DIMENSIONS_INVALID')
    w, height, h = (p[k] for k in ('COUPON_WIDTH', 'COUPON_HEIGHT', 'THICKNESS'))
    if h >= min(w, height)/10:
        raise ValueError('CONNECTION_THICKNESS_UNSUPPORTED')
    if template == STAPLE:
        overlap, pitch, d, c, leg = (p[k] for k in
            ('OVERLAP', 'STAPLE_PITCH', 'WIRE_SIZE', 'HOLE_CLEARANCE', 'LEG_LENGTH'))
        tail = leg-2*h
        if not (2*(d+2*c) < overlap < height and pitch+d+2*c < w and
                tail > d/2+c+TOLERANCE_MM and 2*tail < pitch-d):
            raise ValueError('STAPLE_HOLE_CLINCH_OR_OVERLAP_INVALID')
    else:
        n, nh, hw, depth, sl, sw = (p[k] for k in
            ('NECK_WIDTH', 'NECK_HEIGHT', 'HEAD_WIDTH', 'HEAD_DEPTH', 'SLOT_LENGTH', 'SLOT_WIDTH'))
        if not (n+h+2*TOLERANCE_MM < sl < hw-2*h and sl < w-2*h and
                (hw-n)/2+h/2+2*TOLERANCE_MM < sw < height-2*h and depth > h and nh > h):
            raise ValueError('LOCK_NO_INSERTION_OR_RETENTION_CLEARANCE')


def make(template, overrides=None, object_id=None):
    if template in mounted.TEMPLATES:
        return mounted.make(template, overrides, object_id)
    from .templates import _parameters
    if template not in TEMPLATES:
        raise ValueError('CONNECTION_TEMPLATE_UNSUPPORTED')
    p = _parameters(tuple((k, v, 'mm') for k, v in DEFAULTS[template].items()), (), overrides)
    numeric = {k: v.value for k, v in p.items()}
    _check(template, numeric)
    doc = Document(object_id or uuid4().hex, template, dimension_basis='OUTER_CUT', parameters=p)
    owners = {}

    def owner(role, outer, holes=(), offset=0.):
        points, lines, loops = [], [], []
        for li, ring in enumerate((outer, *holes)):
            indices = []
            keys = []
            for xy in ring:
                indices.append(len(points))
                points.append(xy)
            for i, a in enumerate(indices):
                key = 'CUT_'+role+('_OUT_' if li == 0 else '_HOLE_'+str(li)+'_')+str(i)
                b = indices[(i+1) % len(indices)]
                lines.append((key, a, b))
                keys.append(key)
                doc.boundaries[key] = Boundary(key, 'CUT', role, points[a][2:], points[b][2:],
                                                region_roles=(role,))
            loops.append(tuple(keys))
        doc.regions[role] = Region(role, role, loops[0], uv_source={'space': 'DIELINE_MM', 'owner_role': role},
            metadata={'cutout_loops': [list(loop) for loop in loops[1:]], 'layout_offset_mm': [offset, 0.]})
        owners[role] = dict(points=points, lines=lines, display_offset_mm=(offset, 0.))

    def rect(x0, y0, x1, y1):
        return ((x0[0], y0[0], x0[1], y0[1]), (x1[0], y0[0], x1[1], y0[1]),
                (x1[0], y1[0], x1[1], y1[1]), (x0[0], y1[0], x0[1], y1[1]))

    w, ht, h = (numeric[k] for k in ('COUPON_WIDTH', 'COUPON_HEIGHT', 'THICKNESS'))
    outer = rect(('0', 0), ('0', 0), ('coupon_width', w), ('coupon_height', ht))
    if template == STAPLE:
        overlap, pitch, d, c = (numeric[k] for k in ('OVERLAP', 'STAPLE_PITCH', 'WIRE_SIZE', 'HOLE_CLEARANCE'))
        for role in ('PANEL_A', 'PANEL_B'):
            holes = []
            cy = overlap/2 if role == 'PANEL_A' else ht-overlap/2
            ye = 'overlap/2' if role == 'PANEL_A' else 'coupon_height-overlap/2'
            for sign in (-1, 1):
                xe = 'coupon_width/2'+('+' if sign > 0 else '-')+'staple_pitch/2'
                cx = w/2+sign*pitch/2
                holes.append(rect((xe+'-wire_size/2-hole_clearance', cx-d/2-c),
                                  (ye+'-wire_size/2-hole_clearance', cy-d/2-c),
                                  (xe+'+wire_size/2+hole_clearance', cx+d/2+c),
                                  (ye+'+wire_size/2+hole_clearance', cy+d/2+c)))
            owner(role, outer, holes, 0. if role == 'PANEL_A' else w+15)
        doc.joints['STAPLE_MAIN'] = Joint('STAPLE_MAIN', 'STAPLE', ('PANEL_A', 'PANEL_B'),
            surface_sides=('OUTER', 'INNER'), metadata={'process': 'PREPUNCHED_SQUARE_WIRE',
                'crown_side': 'PANEL_B_INNER', 'clinch_side': 'PANEL_A_OUTER', 'capture_axis': 'Z',
                'layer_stack': ['PANEL_A', 'PANEL_B']})
    else:
        n, nh, hw, depth, sl, sw = (numeric[k] for k in
            ('NECK_WIDTH', 'NECK_HEIGHT', 'HEAD_WIDTH', 'HEAD_DEPTH', 'SLOT_LENGTH', 'SLOT_WIDTH'))
        slot = rect(('(coupon_width-slot_length)/2', (w-sl)/2),
                    ('(coupon_height-slot_width)/2', (ht-sw)/2),
                    ('(coupon_width+slot_length)/2', (w+sl)/2),
                    ('(coupon_height+slot_width)/2', (ht+sw)/2))
        owner('RECEIVER', outer, (slot,))
        owner('T_TAB', (('-head_width/2', '0', -hw/2, 0), ('head_width/2', '0', hw/2, 0),
            ('head_width/2', 'head_depth', hw/2, depth), ('neck_width/2', 'head_depth', n/2, depth),
            ('neck_width/2', 'head_depth+neck_height', n/2, depth+nh),
            ('-neck_width/2', 'head_depth+neck_height', -n/2, depth+nh),
            ('-neck_width/2', 'head_depth', -n/2, depth), ('-head_width/2', 'head_depth', -hw/2, depth)),
            offset=w+15)
        doc.joints['LOCK_MAIN'] = Joint('LOCK_MAIN', 'LOCK', ('RECEIVER', 'T_TAB'),
            surface_sides=('OUTER', 'HEAD_TOP_EDGE'), metadata={'process': 'T_FOLD_EARS',
                'insertion': 'EARS_FOLD_THEN_TRANSLATE_THEN_UNFOLD', 'retention_direction': '+Z',
                'contact': 'HEAD_SHOULDERS_TO_RECEIVER_OUTER', 'layer_stack': ['T_HEAD', 'RECEIVER']})
    return dict(document=doc, owners=owners)


def synchronize(document, objects):
    if mounted.selected(document):
        return mounted.synchronize(document, objects)
    for role, region in document.regions.items():
        offset = 0. if role in {'PANEL_A', 'RECEIVER'} else document.parameters['COUPON_WIDTH'].value+15
        region.metadata['layout_offset_mm'] = [offset, 0.]
        objects[role].location.x = offset*objects[role].scale.x


def validate(document, report):
    if mounted.selected(document):
        return mounted.validate(document, report)
    try:
        expected = make(document.template_id, values(document), document.object_id)['document']
        if (document.dimension_basis != 'OUTER_CUT' or set(document.regions) != set(expected.regions) or
                document.joints != expected.joints or set(document.boundaries) != set(expected.boundaries)):
            raise ValueError('CONNECTION_TOPOLOGY_SIDE_OR_LAYER_INVALID')
        if any(p.expression or p.unit != 'mm' for p in document.parameters.values()):
            raise ValueError('CONNECTION_PARAMETER_FORMULA_DRIFT')
        for role, b in expected.boundaries.items():
            actual = document.boundaries[role]
            if (actual.kind != 'CUT' or actual.owner_role != b.owner_role or
                    actual.is_opening or actual.region_roles != b.region_roles or
                    math.dist(actual.start_mm, b.start_mm) > TOLERANCE_MM or
                    math.dist(actual.end_mm, b.end_mm) > TOLERANCE_MM):
                raise ValueError('CONNECTION_ENDPOINT_INVALID: '+role)
        for role, r in expected.regions.items():
            actual = document.regions[role]
            if (actual.owner_role != r.owner_role or actual.uv_source != r.uv_source or
                    actual.front_side != r.front_side or actual.back_side != r.back_side or
                    actual.boundary_roles != r.boundary_roles or actual.metadata != r.metadata):
                raise ValueError('CONNECTION_HOLE_OR_REFERENCE_INVALID: '+role)
        report('CONNECTION_UNCALIBRATED', '独立几何试件；未校准保持力、纸层穿刺和金属 / 压痕变形', severity='WARNING')
    except (KeyError, TypeError, ValueError) as error:
        report('CONNECTION_CONTRACT_INVALID', str(error))


def _shift(solid, delta):
    return solid | {'vertices': [tuple(p[i]+delta[i] for i in range(3)) for p in solid['vertices']]}


def _rect(rect, z=0.):
    x0, y0, x1, y1 = rect
    return [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]


def _raw(document, angle=0., delta=(0., 0., 0.)):
    from .thickness import prism
    p = values(document)
    w, ht, h = (p[k] for k in ('COUPON_WIDTH', 'COUPON_HEIGHT', 'THICKNESS'))
    result = []

    def add(role, part, poly, low, high, owner, shift=(0., 0., 0.), source=None):
        solid = prism(part, poly, IDENTITY, high-low)
        solid = _shift(solid, (shift[0], shift[1], shift[2]+low))
        solid.update(part=part, region_role=owner, component=role)
        if source:
            solid['flat_mm'] = [source(q) for q in solid['vertices']]
        result.append(solid)

    def panel(owner, low, shift=(0., 0., 0.)):
        pieces = _native.subtract_polygons([[(*q, 0.) for q in polygon(document, owner)]],
                                           [[(*q, 0.) for q in ring] for ring in cutouts(document, owner)])
        for i, poly in enumerate(pieces):
            add(owner, owner+'_'+str(i), poly, low, low+h, owner, shift)

    if document.template_id == STAPLE:
        ov, pitch, d, leg = (p[k] for k in ('OVERLAP', 'STAPLE_PITCH', 'WIRE_SIZE', 'LEG_LENGTH'))
        panel('PANEL_A', 0.)
        panel('PANEL_B', h, (0., ov-ht, 0.))
        x0, x1, y, tail = (w-pitch)/2, (w+pitch)/2, ov/2, leg-2*h
        boxes = [('CROWN', (x0-d/2, y-d/2, x1+d/2, y+d/2), 2*h, 2*h+d),
                 ('LEG_LEFT', (x0-d/2, y-d/2, x0+d/2, y+d/2), 0., 2*h),
                 ('LEG_RIGHT', (x1-d/2, y-d/2, x1+d/2, y+d/2), 0., 2*h),
                 ('FOOT_LEFT', (x0-d/2, y-d/2, x0+tail, y+d/2), -d, 0.),
                 ('FOOT_RIGHT', (x1-tail, y-d/2, x1+d/2, y+d/2), -d, 0.)]
        for part, rect, low, high in boxes:
            add('FASTENER', part, _rect(rect), low, high, 'PANEL_A')
    else:
        panel('RECEIVER', 0.)
        n, nh, hw, depth = (p[k] for k in ('NECK_WIDTH', 'NECK_HEIGHT', 'HEAD_WIDTH', 'HEAD_DEPTH'))
        cx, cy = w/2, ht/2
        core = _rect((cx-n/2, cy-h/2, cx+n/2, cy+h/2))
        add('T_TAB', 'HEAD_CORE', core, -depth, 0., 'T_TAB', source=lambda q: (q[0]-cx, q[2]+depth))
        add('T_TAB', 'NECK', core, 0., nh, 'T_TAB', source=lambda q: (q[0]-cx, q[2]+depth))
        for side in (-1, 1):
            lo, hi = ((cx-hw/2, cx-n/2) if side < 0 else (cx+n/2, cx+hw/2))
            axis = (cx+side*n/2, cy, 0.)
            matrix = rotation(axis, (axis[0], axis[1], 1.), side*angle)
            ring = [point(matrix, q) for q in _rect((lo, cy-h/2, hi, cy+h/2))]
            pieces = _native.subtract_polygons([ring], [core])
            inverse = rotation(axis, (axis[0], axis[1], 1.), -side*angle)
            for i, poly in enumerate(pieces):
                add('T_TAB', ('EAR_LEFT_' if side < 0 else 'EAR_RIGHT_')+str(i), poly, -depth, 0., 'T_TAB',
                    source=lambda q, inverse=inverse: (point(inverse, q)[0]-cx, q[2]+depth))
        result = [_shift(s, delta) if s['component'] == 'T_TAB' else s for s in result]
    return result


def _contacts(solids):
    return _native.contacts(solids, 1e-6)


def _surface(solids, z, upward, tolerance=1e-6):
    result = []
    for solid in solids:
        for face in solid['faces']:
            ring = [solid['vertices'][i] for i in face]
            if all(abs(q[2]-z) < tolerance for q in ring):
                area = sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(ring, ring[1:]+ring[:1]))
                if (area > 0) == upward:
                    result.append(ring)
    return result


def report(document, solids):
    p = values(document)
    h = p['THICKNESS']
    contacts = _contacts(solids)
    penetration = [dict(parts=[solids[i]['part'], solids[j]['part']], **row)
                   for i, j, row in contacts if row['kind'] == 'PENETRATION']
    groups = {c: [s for s in solids if s['component'] == c] for c in {s['component'] for s in solids}}

    def measure(source, target, holes):
        source = _native.subtract_rectangles(source, holes) if source else []
        if not source or not target:
            return {'geometric_contact_passed': False}
        return _native.measure_layer_contact(source, target, 0., TOLERANCE_MM)

    if document.template_id == STAPLE:
        fixed, a, b = (groups.get(k, []) for k in ('FASTENER', 'PANEL_A', 'PANEL_B'))
        hole_bounds = [[min(q[0] for q in ring), min(q[1] for q in ring),
                        max(q[0] for q in ring), max(q[1] for q in ring)] for ring in cutouts(document, 'PANEL_A')]
        foot = [s for s in fixed if s['part'].startswith('FOOT_')]
        crown = [s for s in fixed if s['part'] == 'CROWN']
        layers = [measure(_surface([s for s in foot if s['part'] == name], 0., True),
                          _surface(a, 0., False), hole_bounds) for name in ('FOOT_LEFT', 'FOOT_RIGHT')]
        layers.append(measure(_surface(crown, 2*h, False), _surface(b, 2*h, True), hole_bounds))
        required_parts = {s['part'] for s in fixed} == {'CROWN', 'LEG_LEFT', 'LEG_RIGHT', 'FOOT_LEFT', 'FOOT_RIGHT'}
        capture = [bool(fixed and a and _native.translation_sweep(fixed, a, (0., 0., -2*h))),
                   bool(fixed and b and _native.translation_sweep(fixed, b, (0., 0., 2*h)))]
    else:
        fixed, tab = groups.get('RECEIVER', []), groups.get('T_TAB', [])
        w, ht, sl, sw = (p[k] for k in ('COUPON_WIDTH', 'COUPON_HEIGHT', 'SLOT_LENGTH', 'SLOT_WIDTH'))
        layers = [measure(_surface([s for s in tab if s['part'].startswith(side)], 0., True),
                          _surface(fixed, 0., False), [((w-sl)/2, (ht-sw)/2, (w+sl)/2, (ht+sw)/2)])
                  for side in ('EAR_LEFT_', 'EAR_RIGHT_')]
        required_parts = all(any(s['part'].startswith(name) for s in tab)
                             for name in ('EAR_LEFT_', 'EAR_RIGHT_', 'HEAD_CORE', 'NECK'))
        capture = [bool(fixed and tab and _native.translation_sweep(fixed, tab, (0., 0., 2*h)))]
    return dict(model=document.template_id, backend='CPP_CONVEX_V1', independent_connection_coupon=True,
        penetration_count=len(penetration), penetrations=penetration, layer_contacts=layers,
        normal_extraction_blocked=capture, geometric_retention_passed=all(capture),
        required_parts_present=required_parts,
        assembly_geometry_passed=required_parts and not penetration and all(capture) and all(r['geometric_contact_passed'] for r in layers),
        material_calibration='UNCALIBRATED', holding_force_n=None, manufacturing_validated=False,
        piercing_simulated=False, ideal_square_bends=True, finite_crease_calibrated=False,
        blank_volume_conservation_proven=False, all_pair_solid_checks=True, allowed_penetration_pairs=[])


def evaluate(document):
    if mounted.selected(document):
        return mounted.evaluate(document)
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('CONNECTION_STRUCTURE_INVALID')
    solids = _raw(document)
    result = report(document, solids)
    if not result['assembly_geometry_passed']:
        raise ValueError('CONNECTION_ASSEMBLY_FAILED: '+str(result))
    return dict(solids=solids, report=result)


def verify_path(document):
    if mounted.selected(document):
        return mounted.verify_path(document)
    evaluate(document)
    if document.template_id != LOCK:
        return dict(available=False, reason='STAPLE_PIERCING_AND_CLINCH_PATH_NOT_SIMULATED', continuous_path_certified=False)
    p = values(document)
    h, depth, ear = p['THICKNESS'], p['HEAD_DEPTH'], (p['HEAD_WIDTH']-p['NECK_WIDTH'])/2
    # Both ears fold to +Y. Centre their entire cross section in the aperture.
    shift = -(ear-h/2)/2
    travel = depth+h+1
    state = _raw(document, math.pi/2, (0., shift, 0.))
    fixed = [s for s in state if s['component'] == 'RECEIVER']
    moving = [s for s in state if s['component'] == 'T_TAB']
    start = [_shift(s, (0., 0., travel)) for s in moving]
    insertion = _native.translation_sweep(fixed, start, (0., 0., -travel))
    samples = []
    for i in range(17):
        solids = _raw(document, (1-i/16)*math.pi/2, (0., shift, 0.))
        samples.append(sum(c['kind'] == 'PENETRATION' for a, b, c in _contacts(solids)))
    unfolded = [s for s in _raw(document, 0., (0., shift, 0.)) if s['component'] == 'T_TAB']
    centring = _native.translation_sweep(fixed, unfolded, (0., -shift, 0.))
    return dict(available=True, insertion_continuous_passed=not insertion,
        final_centring_continuous_passed=not centring, ear_unfolding_samples=17,
        ear_unfolding_sample_penetrations=samples,
        sampled_path_passed=not insertion and not centring and not any(samples),
        continuous_path_certified=False, ear_rotation_continuously_certified=False,
        insertion_travel_mm=[0., 0., -travel], insertion_y_offset_mm=shift)
