# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later
"""A frozen T/C track on a two-film host, with explicit mounting wings."""
from copy import deepcopy
import math

from .document import Boundary, Joint, Region
from .folding import _native

TEMPLATE = 'THREE_SEAL_SINGLE_TC_ZIPPER_V1'
LABEL = '三边封袋 · 单轨 T/C 拉链'
EXTRA = dict(RAIL_SCALE=1., ZIP_MARGIN=20., END_TAPER=3.)
PRIMARY = ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH', 'LAYOUT_GAP', *EXTRA)
NAMES = ('MALE_WING', 'MALE_NECK', 'MALE_HEAD', 'FEMALE_WING', 'FEMALE_WALL_LOW',
         'FEMALE_WALL_HIGH', 'FEMALE_LIP_LOW', 'FEMALE_LIP_HIGH')
OWNERS = ('FRONT', 'BACK', 'ZIP_MALE', 'ZIP_FEMALE')


def selected(document):
    return document.template_id == TEMPLATE


def config(document, progress=None):
    p = document.parameters
    c = dict(zip(('width', 'height', 'seal', 'scale', 'margin', 'end'),
                 (p[k].value for k in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH', *EXTRA))))
    c['progress'] = document.joints['ZIPPER_MAIN'].metadata['progress'] if progress is None else progress
    if isinstance(c['progress'], bool):
        raise ValueError('ZIPPER_PROGRESS_INVALID')
    _native.zipper_points(c, 0, [])
    return c


def make(overrides=None, object_id=None):
    from .templates import _parameters, pouch
    supplied = dict(overrides or {})
    extra = {k: supplied.pop(k, v) for k, v in EXTRA.items()}
    bundle = pouch(supplied, object_id)
    doc = bundle['document']
    doc.template_id = TEMPLATE
    doc.parameters.update(_parameters(tuple((k, v, 'mm' if k != 'RAIL_SCALE' else 'factor')
                                            for k, v in extra.items()), (), None))
    p = doc.parameters
    w, h, s, scale, margin = (p[k].value for k in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH', 'RAIL_SCALE', 'ZIP_MARGIN'))
    gap = p['LAYOUT_GAP'].value
    for i, owner in enumerate(OWNERS[:2]):
        corners = [(0., 0.), (w, 0.), (w, h), (0., h)]
        doc.regions[owner].metadata.update(layout_offset_mm=[i*(w+gap), 0.], flat_outer_normal_z=-1 if i == 0 else 1)
        for k, key in enumerate(doc.regions[owner].boundary_roles):
            doc.boundaries[key].start_mm, doc.boundaries[key].end_mm = corners[k], corners[(k+1)%4]
    for key, rect in [('SEAL_LEFT', (0., 0., s, h)), ('SEAL_RIGHT', (w-s, 0., w, h)),
                      ('SEAL_BOTTOM', (0., 0., w, s))]:
        doc.joints[key].areas_mm = (rect, rect)
    rect = (s, h-margin-4*scale, w-s, h-margin+4*scale)
    for i, owner in enumerate(OWNERS[2:]):
        points = [('seal_width', 'pouch_height-zip_margin-4*rail_scale', rect[0], rect[1]),
                  ('pouch_width-seal_width', 'pouch_height-zip_margin-4*rail_scale', rect[2], rect[1]),
                  ('pouch_width-seal_width', 'pouch_height-zip_margin+4*rail_scale', rect[2], rect[3]),
                  ('seal_width', 'pouch_height-zip_margin+4*rail_scale', rect[0], rect[3])]
        lines = [('CUT_'+owner+'_'+str(k), k, (k+1)%4) for k in range(4)]
        offset = (i+2)*(w+gap)
        doc.regions[owner] = Region(owner, owner, tuple(k for k, _, _ in lines),
            uv_source={'space': 'DIELINE_MM', 'owner_role': owner}, metadata={
                'layout_offset_mm': [offset, 0.], 'flat_outer_normal_z': -1 if i == 0 else 1,
                'purpose': 'EXTRUDED_TC_PROFILE_WING', 'printable': False})
        for k, a, b in lines:
            doc.boundaries[k] = Boundary(k, 'CUT', owner, points[a][2:], points[b][2:], region_roles=(owner,))
        bundle['owners'][owner] = dict(points=points, lines=lines, display_offset_mm=(offset, 0.))
        key = 'ATTACH_'+owner
        doc.joints[key] = Joint(key, 'HEAT_SEAL', (OWNERS[i], owner),
            surface_sides=('INNER', 'OUTER'), areas_mm=(rect, rect),
            metadata={'purpose': 'ZIPPER_WING_ATTACHMENT', 'host_side': 'INNER'})
    doc.joints['ZIPPER_MAIN'] = Joint('ZIPPER_MAIN', 'ZIPPER', OWNERS[2:],
        metadata={'schema': 'SINGLE_TC_TRACK_V1', 'path': 'REFERENCE_X', 'progress': 0.,
                  'opening_model': 'PRESCRIBED_JAW_SPREAD_THEN_SEPARATION'})
    config(doc)
    return bundle


def synchronize(document, objects):
    expected = make({k: p.value for k, p in document.parameters.items() if not p.expression}, document.object_id)['document']
    for key, region in expected.regions.items():
        if 'layout_offset_mm' in region.metadata:
            document.regions[key].metadata['layout_offset_mm'] = region.metadata['layout_offset_mm']
            objects[key].location.x = region.metadata['layout_offset_mm'][0]*objects[key].scale.x
    for key, joint in expected.joints.items():
        if joint.kind == 'HEAT_SEAL':
            document.joints[key].areas_mm = joint.areas_mm


def validate(document, report):
    from . import softbag
    try:
        c = config(document)
        expected = make({k: p.value for k, p in document.parameters.items() if not p.expression}, document.object_id)['document']
        expected.joints['ZIPPER_MAIN'].metadata['progress'] = c['progress']
        if document.regions != expected.regions or document.joints != expected.joints or set(document.boundaries) != set(expected.boundaries):
            raise ValueError('ZIPPER_PAIR_SIDE_OR_PROFILE_CONTRACT_INVALID')
        for key, b in expected.boundaries.items():
            a = document.boundaries[key]
            if ((a.kind, a.owner_role, a.region_roles, a.is_opening) != (b.kind, b.owner_role, b.region_roles, b.is_opening) or
                    math.dist(a.start_mm, b.start_mm) > .0001 or math.dist(a.end_mm, b.end_mm) > .0001):
                raise ValueError('ZIPPER_ENDPOINT_INVALID: '+key)
        if set(document.parameters) != set(expected.parameters) or any(
                p.expression != expected.parameters[k].expression or p.unit != expected.parameters[k].unit
                for k, p in document.parameters.items()):
            raise ValueError('ZIPPER_PARAMETER_CONTRACT_INVALID')
        if softbag.configuration(document)['condition'] != 'SEALED':
            raise ValueError('ZIPPER_FIXED_HOST_ONLY')
        report('ZIPPER_UNCALIBRATED', '指定 T/C 型材；启闭为几何预览，非保持力或气密验证', severity='WARNING')
    except (ValueError, KeyError, TypeError) as error:
        report('ZIPPER_CONTRACT_INVALID', str(error))


def points(document, owner, samples, progress=None):
    if owner in document.regions:
        owner = document.regions[owner].owner_role
    mode = OWNERS.index(owner)
    if mode >= 2:
        c = config(document, progress)
        samples = [(p[0], (p[1]-c['height']+c['margin'])/c['scale'], -2 if mode == 2 else 2.2) for p in samples]
        mode = 2 if mode == 2 else 5
    else:
        samples = [(*p[:2], 0.) for p in samples]
    return _native.zipper_points(config(document, progress), mode, samples)['points']


def _loft(c, mode, rect, x0, x1, name):
    y0, z0, y1, z1 = rect
    cross = [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]
    source = [(x, y, z) for x in (x0, x1) for y, z in cross]
    raw = _native.zipper_points(c, mode, source)['points']
    vertices, indices = [], []
    for q in raw:
        index = next((i for i, p in enumerate(vertices) if math.dist(p, q) < 1e-9), None)
        if index is None:
            index = len(vertices)
            vertices.append(q)
        indices.append(index)
    faces, groups = [], []
    for group, ring in enumerate(((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
                                   (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))):
        f = tuple(dict.fromkeys(indices[i] for i in ring))
        if len(f) >= 3:
            faces.append(f)
            groups.append(group)
    return dict(vertices=vertices, faces=faces, part=name, groups=groups, core=x0 >= c['seal']+c['end']-1e-8 and
                x1 <= c['width']-c['seal']-c['end']+1e-8, component='ZIPPER')


def raw(document, progress=None):
    c = config(document, progress)
    w, h, s, scale, end = (c[k] for k in ('width', 'height', 'seal', 'scale', 'end'))
    cy = h-c['margin']
    xs = sorted(set([0., s, s+end, w-s-end, w-s, w]+[w*i/32 for i in range(33)]))
    ys = sorted(set([0., s, cy-4*scale, cy, cy+4*scale, h]+[h*i/48 for i in range(49)]))
    state = dict(vertices=[], source_mm=[], faces=[], owners=[], seal_masks=[], components=[], back_owners=[], back_source_mm=[])
    for oi, owner in enumerate(OWNERS[:2]):
        source = [(x, y) for y in ys for x in xs]
        start, nx = len(state['vertices']), len(xs)
        state['vertices'].extend(points(document, owner, source, c['progress']))
        state['source_mm'].extend(source)
        for j in range(len(ys)-1):
            for i in range(nx-1):
                mask = xs[i+1] <= s+1e-8 or xs[i] >= w-s-1e-8 or ys[j+1] <= s+1e-8
                if oi and mask:
                    continue
                a = start+j*nx+i
                q = (a, a+1, a+nx+1, a+nx)
                for f in ((q[0], q[1], q[2]), (q[0], q[2], q[3])):
                    collapsed = all(abs(state['vertices'][k][2]) < 1e-10 for k in f)
                    if oi and collapsed:
                        continue
                    if not oi:
                        f = f[::-1]
                    state['faces'].append(f)
                    state['owners'].append(oi)
                    state['seal_masks'].append(int(mask or collapsed))
                    state['components'].append(0)
                    state['back_owners'].append(1 if not oi and (mask or collapsed) else oi)
                    state['back_source_mm'].append([state['source_mm'][k] for k in f])
    info = _native.zipper_points(c, 0, [])
    sections = info['sections']
    solids = []
    for name, (mode, *rect) in zip(NAMES, sections):
        for x0, x1 in zip(xs, xs[1:]):
            if x0 < s-1e-8 or x1 > w-s+1e-8:
                continue
            solid = _loft(c, mode, rect, x0, x1, name)
            solids.append(solid)
    # Render the exposed union boundary, rather than duplicate all decomposition
    # interfaces. SAT above still receives every closed finite part.
    from mathutils import Vector
    jaw = .7*min(c['progress']/.25, 1.)
    for oi, ring in enumerate(info['profiles'], 2):
        for a, b in zip(ring, ring[1:]+ring[:1]):
            if a[2] == b[2] == (-2. if oi == 2 else 2.2):
                continue  # Common film/wing interface, displayed by the film.
            spans = [(0., 1.)]
            if a[2] == b[2] == 0. and c['progress'] <= .25:
                shift = -jaw if a[0] == 3 else jaw if a[0] == 4 else 0.
                ya, yb = a[1]+shift, b[1]+shift
                clips = [(-1-jaw, -.4-jaw), (.4+jaw, 1+jaw)] if oi == 2 else [(-1., 1.)]
                cuts = sorted(set([0., 1.]+[max(0., min(1., (v-ya)/(yb-ya))) for pair in clips for v in pair]))
                spans = [(u, v) for u, v in zip(cuts, cuts[1:]) if v-u > 1e-10 and
                         not any(lo+1e-9 < ya+(yb-ya)*(u+v)/2 < hi-1e-9 for lo, hi in clips)]
            if c['progress'] == 0. and a[1] == b[1] and abs(a[1]) in (.4, 1.):
                clips = [(-.4, 0.)] if abs(a[1]) == .4 else [(0., .6)]
                za, zb = a[2], b[2]
                cuts = sorted(set([0., 1.]+[max(0., min(1., (v-za)/(zb-za))) for pair in clips for v in pair]))
                spans = [(u, v) for u, v in zip(cuts, cuts[1:]) if v-u > 1e-10 and
                         not any(lo+1e-9 < za+(zb-za)*(u+v)/2 < hi-1e-9 for lo, hi in clips)]
            for u, v in spans:
                aa = (a[0], a[1]+(b[1]-a[1])*u, a[2]+(b[2]-a[2])*u)
                bb = (b[0], a[1]+(b[1]-a[1])*v, a[2]+(b[2]-a[2])*v)
                for x0, x1 in zip(xs, xs[1:]):
                    if x0 < s-1e-8 or x1 > w-s+1e-8:
                        continue
                    start = len(state['vertices'])
                    vertices = [_native.zipper_points(c, mode, [(x, y, z)])['points'][0]
                                for x, (mode, y, z) in ((x0, aa), (x1, aa), (x1, bb), (x0, bb))]
                    state['vertices'].extend(vertices)
                    state['source_mm'].extend((p[0], p[1]) for p in vertices)
                    for f in ((0, 1, 2), (0, 2, 3)):
                        pp = [Vector(vertices[k]) for k in f]
                        if (pp[1]-pp[0]).cross(pp[2]-pp[0]).length < 1e-9:
                            continue
                        tri = tuple(start+k for k in f)
                        state['faces'].append(tri)
                        state['owners'].append(oi)
                        state['seal_masks'].append(0)
                        state['components'].append(2)
                        state['back_owners'].append(oi)
                        state['back_source_mm'].append([state['source_mm'][k] for k in tri])
    return state, solids


def report(document, state, solids, progress=None):
    from .connections import _surface, _shift
    c = config(document, progress)
    collisions = [r for i, j, r in _native.contacts(solids, .0001) if r['kind'] == 'PENETRATION']
    core = [s for s in solids if s['core']]
    male = [s for s in core if s['part'].startswith('MALE')]
    female = [s for s in core if s['part'].startswith('FEMALE')]
    shoulder = None
    blocked = False
    if c['progress'] == 0:
        lips = _surface([s for s in female if 'LIP' in s['part']], 0., True, .0001)
        head = _surface([s for s in male if s['part'] == 'MALE_HEAD'], 0., False, .0001)
        shoulder = _native.measure_layer_contact(lips, head, 0., .0001) if lips and head else {'passed': False}
        blocked = any(r['kind'] == 'PENETRATION' for i, j, r in _native.contacts(male+[_shift(s, (0, 0, .01)) for s in female], .0001))
    w, h, s, scale = (c[k] for k in ('width', 'height', 'seal', 'scale'))
    error = 0.
    for role, mode, z in (('FRONT', 2, -2.), ('BACK', 5, 2.2)):
        source = [(s+(w-2*s)*i/16, h-c['margin']+dy*scale) for i in range(17) for dy in (-4., 0., 4.)]
        film = points(document, role, source, c['progress'])
        rail = _native.zipper_points(c, mode, [(x, (y-h+c['margin'])/scale, z) for x, y in source])['points']
        error = max(error, *(math.dist(a, b) for a, b in zip(film, rail)))
    triangles = _native.softbag_intersections(state['vertices'], state['faces'])
    seam_error = 0.
    for joint in document.joints.values():
        if joint.kind == 'HEAT_SEAL':
            samples = [[(r[0]+(r[2]-r[0])*i/8, r[1]+(r[3]-r[1])*j/4)
                        for i in range(9) for j in range(5)] for r in joint.areas_mm]
            pair = [points(document, owner, uv, c['progress']) for owner, uv in zip(joint.region_roles, samples)]
            seam_error = max(seam_error, *(math.dist(a, b) for a, b in zip(*pair)))
    required = {s['part'] for s in solids} == set(NAMES)
    good = required and not collisions and not triangles and max(error, seam_error) < .0001 and (
        c['progress'] != 0 or shoulder.get('geometric_contact_passed', False) and blocked)
    return dict(model=TEMPLATE, backend='CPP_TC_ZIPPER_V1', appearance_preview=True,
        material_calibration='UNCALIBRATED', manufacturing_validated=False, condition='SEALED',
        paired_seal_max_distance_mm=seam_error, wing_attachment_error_mm=error, zipper_progress=c['progress'],
        shoulder_contact=shoulder, normal_pull_blocked=blocked, profile_parts_present=required,
        penetration_count=len(collisions), discrete_triangle_intersections=triangles,
        open_top_center_gap_mm=(4.2+8*max(0., (c['progress']-.25)/.75))*scale,
        appearance_geometry_passed=good, hermetic_seal=False, holding_force_n=None,
        max_sampled_stretch_ratio=None, continuous_surface_certified=False, fill_capacity=None)


def geometry(document, segments=32):
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('ZIPPER_STRUCTURE_INVALID')
    state, solids = raw(document)
    state['zipper_report'] = report(document, state, solids)
    if not state['zipper_report']['appearance_geometry_passed']:
        raise ValueError('ZIPPER_GEOMETRY_FAILED: '+str(state['zipper_report']))
    return state


def mapper(document):
    def mapped(role, vertices):
        samples = []
        pairs = list(zip(vertices, vertices[1:]))
        if len(vertices) > 2:
            pairs.append((vertices[-1], vertices[0]))
        for a, b in pairs:
            n = max(1, math.ceil(math.dist(a[:2], b[:2])/2))
            samples.extend((a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(n))
        if len(vertices) == 2:
            samples.append(vertices[-1][:2])
        return points(document, role, samples)
    return mapped


def set_progress(root, progress):
    from . import blender as adapter, preview
    document = preview.valid_document(root)
    candidate = deepcopy(document)
    candidate.joints['ZIPPER_MAIN'].metadata['progress'] = progress
    config(candidate)
    with preview.suspended():
        preview.refresh(root, candidate)
        adapter.attach(root, candidate)
    preview.redraw()
    return candidate
