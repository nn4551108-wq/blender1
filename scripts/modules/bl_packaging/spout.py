# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later
"""An open, finite flanged fitment through a real hole in a frozen two-film host."""
import math
from uuid import uuid4

from .document import Boundary, Document, Joint, Region
from .folding import IDENTITY, _native

TEMPLATE = 'THREE_SEAL_FRONT_FLANGE_OPEN_SPOUT_V1'
LABEL = '三边封袋 · 前膜开孔吸嘴（未加盖）'
DEFAULTS = dict(POUCH_WIDTH=150., POUCH_HEIGHT=220., SEAL_WIDTH=8., LAYOUT_GAP=20.,
                SPOUT_INNER_RADIUS=5., SPOUT_OUTER_RADIUS=7., SPOUT_HOLE_CLEARANCE=.2,
                SPOUT_FLANGE_RADIUS=15., SPOUT_FLANGE_THICKNESS=2., SPOUT_LENGTH=14.,
                SPOUT_DEPTH=12., SPOUT_MARGIN=35.)
PRIMARY = tuple(DEFAULTS)
OWNERS = ('FRONT', 'BACK', 'SPOUT')
UNIT = tuple((round(math.cos(i*math.tau/32), 12), round(math.sin(i*math.tau/32), 12)) for i in range(32))


def selected(document):
    return document.template_id == TEMPLATE


def config(document):
    p = document.parameters
    keys = ('width', 'height', 'seal', 'inner_radius', 'outer_radius', 'clearance',
            'flange_radius', 'flange_thickness', 'length', 'depth', 'margin')
    roles = ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH', *PRIMARY[4:])
    value = dict(zip(keys, (p[k].value for k in roles)))
    _native.spout_points(value, 0, [])
    return value


def ring(document, radius):
    p = document.parameters
    cx = p['POUCH_WIDTH'].value/2
    cy = p['POUCH_HEIGHT'].value-p['SPOUT_MARGIN'].value
    return [[cx+radius*x, cy+radius*y] for x, y in UNIT]


def make(overrides=None, object_id=None):
    from .templates import _parameters
    parameters = _parameters(tuple((k, v, 'mm') for k, v in DEFAULTS.items()), (
        ('HOLE_RADIUS', 7.2, 'spout_outer_radius+spout_hole_clearance'),
        ('CENTER_Y', 185., 'pouch_height-spout_margin'),
    ), overrides)
    doc = Document(object_id or uuid4().hex, TEMPLATE, dimension_basis='OUTER_CUT', parameters=parameters)
    c = config(doc)
    w, h, s, gap = (parameters[k].value for k in PRIMARY[:4])
    # These are construction seeds and independent validation targets. All editable
    # derived coordinates are still assigned to the existing native sketch solver.
    parameters['HOLE_RADIUS'].value = c['outer_radius']+c['clearance']
    parameters['CENTER_Y'].value = h-c['margin']
    owners = {}
    for oi, owner in enumerate(OWNERS):
        points, lines = [], []

        def loop(name, specs):
            start = len(points)
            points.extend(specs)
            keys = []
            for i in range(len(specs)):
                key = name+'_'+(str(i) if name.endswith('EDGE') else str(i).zfill(2))
                a, b = start+i, start+(i+1)%len(specs)
                lines.append((key, a, b))
                keys.append(key)
                doc.boundaries[key] = Boundary(key, 'CUT', owner, points[a][2:], points[b][2:],
                                               region_roles=(owner,), is_opening=owner != 'SPOUT' and
                                               name.endswith('EDGE') and i == 2)
            return keys

        def circle(name, radius_key):
            r = parameters[radius_key].value
            coords = ring(doc, r)
            return loop(name, [(f'pouch_width/2+{radius_key.lower()}*{x:.12g}',
                                f'center_y+{radius_key.lower()}*{y:.12g}', *xy)
                               for (x, y), xy in zip(UNIT, coords)])

        if owner == 'SPOUT':
            outer = circle('SPOUT_OUTER', 'SPOUT_FLANGE_RADIUS')
            holes = [circle('SPOUT_BORE', 'SPOUT_INNER_RADIUS')]
        else:
            outer = loop(owner+'_EDGE', [('0', '0', 0., 0.), ('pouch_width', '0', w, 0.),
                         ('pouch_width', 'pouch_height', w, h), ('0', 'pouch_height', 0., h)])
            holes = [circle('FRONT_HOLE', 'HOLE_RADIUS')] if owner == 'FRONT' else []
        doc.regions[owner] = Region(owner, owner, tuple(outer),
            uv_source={'space': 'DIELINE_MM', 'owner_role': owner}, metadata={
                'layout_offset_mm': [oi*(w+gap), 0.], 'flat_outer_normal_z': -1 if oi != 1 else 1,
                'cutout_loops': holes, 'printable': oi != 2,
                'purpose': 'OPEN_RIGID_FLANGED_FITMENT' if oi == 2 else 'REFERENCE_FILM',
                'opening': 'UNCAPPED_BORE' if oi == 2 else 'TOP'})
        owners[owner] = dict(points=points, lines=lines, display_offset_mm=(oi*(w+gap), 0.))
    for key, rect in [('SEAL_LEFT', (0., 0., s, h)), ('SEAL_RIGHT', (w-s, 0., w, h)),
                      ('SEAL_BOTTOM', (0., 0., w, s))]:
        doc.joints[key] = Joint(key, 'HEAT_SEAL', ('FRONT', 'BACK'),
                               surface_sides=('INNER', 'INNER'), areas_mm=(rect, rect),
                               metadata={'corner_overlap': 'DESIGNED'})
    doc.joints['INSTALL_SPOUT'] = Joint('INSTALL_SPOUT', 'HEAT_SEAL', ('FRONT', 'SPOUT'),
        surface_sides=('INNER', 'OUTER'), metadata={
            'schema': 'SPOUT_ANNULAR_INSTALL_V1', 'axis': 'FRONT_NEGATIVE_Z',
            'opening': 'UNCAPPED', 'outer_loop_mm': ring(doc, c['flange_radius']),
            'inner_loop_mm': ring(doc, c['outer_radius']+c['clearance'])})
    return dict(document=doc, owners=owners)


def synchronize(document, objects):
    expected = make({k: p.value for k, p in document.parameters.items() if not p.expression}, document.object_id)['document']
    for key, r in expected.regions.items():
        document.regions[key].metadata['layout_offset_mm'] = r.metadata['layout_offset_mm']
        objects[key].location.x = r.metadata['layout_offset_mm'][0]*objects[key].scale.x
    for key, j in expected.joints.items():
        document.joints[key].areas_mm = j.areas_mm
        document.joints[key].metadata = j.metadata


def validate(document, report):
    from . import softbag
    try:
        config(document)
        expected = make({k: p.value for k, p in document.parameters.items() if not p.expression}, document.object_id)['document']
        if document.regions != expected.regions or document.joints != expected.joints or set(document.boundaries) != set(expected.boundaries):
            raise ValueError('SPOUT_HOLE_PAIR_OR_SIDE_CONTRACT_INVALID')
        for key, b in expected.boundaries.items():
            a = document.boundaries[key]
            if ((a.kind, a.owner_role, a.region_roles, a.is_opening) != (b.kind, b.owner_role, b.region_roles, b.is_opening) or
                    math.dist(a.start_mm, b.start_mm) > .0001 or math.dist(a.end_mm, b.end_mm) > .0001):
                raise ValueError('SPOUT_ENDPOINT_INVALID: '+key)
        if set(document.parameters) != set(expected.parameters) or any(
                p.expression != expected.parameters[k].expression or p.unit != expected.parameters[k].unit or
                abs(p.value-expected.parameters[k].value) > .0001 for k, p in document.parameters.items()):
            raise ValueError('SPOUT_PARAMETER_CONTRACT_INVALID')
        if softbag.configuration(document)['condition'] != 'SEALED':
            raise ValueError('SPOUT_FIXED_HOST_ONLY')
        report('OPEN_SPOUT_UNCALIBRATED', '开口吸嘴外观；上口仍开，法兰封合强度和气密未校准', severity='WARNING')
    except (ValueError, KeyError, TypeError) as error:
        report('SPOUT_CONTRACT_INVALID', str(error))


def points(document, owner, samples):
    if owner in document.regions:
        owner = document.regions[owner].owner_role
    return _native.spout_points(config(document), OWNERS.index(owner), [(*p[:2], 0.) for p in samples])


def annulus(document, outer, inner):
    a, b = ring(document, outer), ring(document, inner)
    return [[b[i], a[i], a[(i+1)%32], b[(i+1)%32]] for i in range(32)]


def raw(document):
    from .thickness import prism
    from .validation import cutouts
    c = config(document)
    w, h, s, f, d = (c[k] for k in ('width', 'height', 'seal', 'flange_radius', 'depth'))
    xs = sorted(set([0., s, s+f, w-s-f, w-s, w]+[w*i/24 for i in range(25)]))
    ys = sorted(set([0., s, h-c['margin']-f, h]+[h*i/36 for i in range(37)]))
    state = dict(vertices=[], source_mm=[], faces=[], owners=[], seal_masks=[], components=[], back_owners=[], back_source_mm=[])

    def add(vertices, source, owner, mask=0, component=0, back=None):
        start = len(state['vertices'])
        state['vertices'].extend(vertices)
        state['source_mm'].extend(source)
        for i in range(1, len(vertices)-1):
            indices = (0, i, i+1)
            state['faces'].append(tuple(start+k for k in indices))
            state['owners'].append(owner)
            state['seal_masks'].append(mask)
            state['components'].append(component)
            state['back_owners'].append(owner if back is None else back)
            state['back_source_mm'].append([source[k] for k in indices])

    for oi, owner in enumerate(OWNERS[:2]):
        for y0, y1 in zip(ys, ys[1:]):
            for x0, x1 in zip(xs, xs[1:]):
                mask = x1 <= s+1e-8 or x0 >= w-s-1e-8 or y1 <= s+1e-8
                if oi and mask:
                    continue
                poly = [(x0, y0, 0.), (x1, y0, 0.), (x1, y1, 0.), (x0, y1, 0.)]
                parts = _native.subtract_polygons([poly], [[(*p, 0.) for p in hole] for hole in cutouts(document, owner)])
                for part in parts:
                    if not oi:
                        part = part[::-1]
                    source = [p[:2] for p in part]
                    add(points(document, owner, source), source, oi, int(mask), back=1 if not oi and mask else oi)
    solids = []
    for name, ri, ro, low, high in (
            ('TUBE', c['inner_radius'], c['outer_radius'], -c['length'], c['flange_thickness']),
            ('FLANGE', c['outer_radius'], f, 0., c['flange_thickness'])):
        for i, patch in enumerate(annulus(document, ro, ri)):
            solid = prism(name+'_'+str(i), patch, IDENTITY, high-low)
            solid['vertices'] = _native.spout_points(c, 2, [(v[0], v[1], v[2]+low) for v in solid['vertices']])
            solid.update(part=name, component='SPOUT')
            solids.append(solid)
    # One exposed r/z profile; decomposition interfaces stay in SAT, not in display.
    profile = [(c['inner_radius'], -c['length']), (c['outer_radius'], -c['length']),
               (c['outer_radius'], 0.), (f, 0.), (f, c['flange_thickness']),
               (c['inner_radius'], c['flange_thickness'])]
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]+profile[:1]):
        contact_edge = z0 == z1 == 0.
        if contact_edge:
            r1 = c['outer_radius']+c['clearance']  # Film displays the actual common contact annulus.
        a, b = ring(document, r0), ring(document, r1)
        if contact_edge:
            b = cutouts(document, 'FRONT')[0]
        for i in range(32):
            j = (i+1)%32
            source = [(*a[i], z0), (*a[j], z0), (*b[j], z1), (*b[i], z1)]
            verts = _native.spout_points(c, 2, source)
            add(verts, [p[:2] for p in source], 2, component=2)
    return state, solids


def report(document, state, solids):
    from .connections import _surface
    from .validation import cutouts
    c = config(document)
    d, ri, ro, f = (c[k] for k in ('depth', 'inner_radius', 'outer_radius', 'flange_radius'))
    rows = _native.contacts(solids, .0001)
    penetrations = [dict(parts=[solids[i]['part'], solids[j]['part']], **r) for i, j, r in rows if r['kind'] == 'PENETRATION']
    flange = _surface([s for s in solids if s['part'] == 'FLANGE'], -d, False, .0001)
    hole = [[(*p, -d) for p in cutouts(document, 'FRONT')[0]]]
    flange = _native.subtract_polygons(flange, hole) if flange else []
    # Source flange OUTER -Z, target actual FRONT INNER +Z.
    for patch in flange:
        area = sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(patch, patch[1:]+patch[:1]))
        if area > 0:
            patch.reverse()
    target = [[state['vertices'][i] for i in face][::-1] for face, owner in zip(state['faces'], state['owners'])
              if owner == 0 and all(abs(state['vertices'][i][2]+d) < .0001 for i in face)]
    contacts = []
    for patch in flange:
        bounds = [(min(p[k] for p in patch), max(p[k] for p in patch)) for k in (0, 1)]
        nearby = [t for t in target if all(min(p[k] for p in t) <= bounds[k][1]+.0001 and
                    max(p[k] for p in t) >= bounds[k][0]-.0001 for k in (0, 1))]
        contacts.append(_native.measure_layer_contact([patch], nearby, 0., .0001)
                        if nearby else {'geometric_contact_passed': False})
    contact = dict(geometric_contact_passed=bool(contacts) and all(r['geometric_contact_passed'] for r in contacts),
                   checked_patches=len(contacts),
                   max_gap_residual_mm=max((r.get('max_gap_residual_mm', 0.) for r in contacts), default=0.),
                   opposed_normal_dot=max((r.get('opposed_normal_dot', 1.) for r in contacts), default=1.))
    contact_area = sum(abs(sum(a[0]*b[1]-a[1]*b[0] for a, b in zip(p, p[1:]+p[:1])))/2 for p in flange)
    expected_area = 16*math.sin(math.tau/32)*(f*f-(ro+c['clearance'])**2)
    area_tolerance = math.tau*(f+ro+c['clearance'])*.0001
    source = ring(document, ro+c['clearance'])+ring(document, f)
    pair = [points(document, owner, source) for owner in ('FRONT', 'SPOUT')]
    error = max(math.dist(a, b) for a, b in zip(*pair))
    seam_error = 0.
    for j in document.joints.values():
        if j.areas_mm:
            r = j.areas_mm[0]
            uv = [(r[0]+(r[2]-r[0])*i/8, r[1]+(r[3]-r[1])*k/8) for i in range(9) for k in range(9)]
            seam_error = max(seam_error, *(math.dist(a, b) for a, b in zip(points(document, 'FRONT', uv), points(document, 'BACK', uv))))
    intersections = _native.softbag_intersections(state['vertices'], state['faces'])
    clearance = min(p[2] for p in points(document, 'BACK', ring(document, f)))-max(v[2] for s in solids for v in s['vertices'])
    required = len(solids) == 64 and sum(s['part'] == 'TUBE' for s in solids) == 32 and sum(s['part'] == 'FLANGE' for s in solids) == 32
    bore = min(math.hypot(v[0]-c['width']/2, v[1]-c['height']+c['margin']) for s in solids for v in s['vertices'])
    good = required and not penetrations and not intersections and contact['geometric_contact_passed'] and (
        max(error, seam_error) < .0001 and abs(contact_area-expected_area) < area_tolerance and clearance > .0001 and abs(bore-ri) < .0001)
    return dict(model=TEMPLATE, backend='CPP_OPEN_FLANGED_SPOUT_V1', appearance_preview=True,
        condition='SEALED', material_calibration='UNCALIBRATED', manufacturing_validated=False,
        paired_seal_max_distance_mm=max(error, seam_error), annular_contact=contact,
        annular_contact_area_mm2=contact_area, area_tolerance_mm2=area_tolerance, back_clearance_mm=clearance,
        minimum_bore_diameter_mm=2*ri*math.cos(math.pi/32), real_front_cutout=True,
        penetration_count=len(penetrations), penetrations=penetrations, all_pair_solid_checks=True,
        allowed_penetration_pairs=[], discrete_triangle_intersections=intersections,
        appearance_geometry_passed=good, uncapped_spout=True, hermetic_seal=False,
        installation_path_certified=False, continuous_surface_certified=False,
        max_sampled_stretch_ratio=None, fill_capacity=None)


def geometry(document, segments=32):
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('SPOUT_STRUCTURE_INVALID')
    state, solids = raw(document)
    state['spout_report'] = report(document, state, solids)
    if not state['spout_report']['appearance_geometry_passed']:
        raise ValueError('SPOUT_GEOMETRY_FAILED: '+str(state['spout_report']))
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
