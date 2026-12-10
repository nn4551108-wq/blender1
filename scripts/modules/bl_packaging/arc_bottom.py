# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later
"""Independent 16-chord arc-sealed bottom film. Geometry is an uncalibrated preview."""
from copy import deepcopy
import math
from uuid import uuid4

from .document import Boundary, Document, Joint, Region
from .folding import _native

TEMPLATE = 'ARC_SEAL_BOTTOM_GUSSET_THREE_FILMS_V1'
LABEL = '弧封底褶袋 · 独立底膜'
PRIMARY = ('POUCH_WIDTH', 'POUCH_HEIGHT', 'GUSSET_WIDTH', 'SEAL_WIDTH', 'ARC_RISE', 'LAYOUT_GAP')


def selected(document):
    return document.template_id == TEMPLATE


def dimensions(document):
    return tuple(document.parameters[k].value for k in PRIMARY[:5])


def arc(document, x):
    w, h, g, s, rise = dimensions(document)
    u = max(0., min(16., x/w*16))
    k = min(15, int(u))
    return rise*((2*k/16-1)**2*(k+1-u)+(2*(k+1)/16-1)**2*(u-k))


def _check(w, h, g, s, rise):
    if not all(math.isfinite(v) and 0 < v <= 100000 for v in (w, h, g, s, rise)) or not (2*s < g < w and h > g+rise):
        raise ValueError('ARC_BOTTOM_DIMENSIONS_INVALID')


def _owners(doc):
    w, h, g, s, rise = dimensions(doc)
    gap = doc.parameters['LAYOUT_GAP'].value
    result = {}
    for owner in ('FRONT', 'BACK', 'BOTTOM'):
        offset = (w+gap)*('FRONT', 'BACK', 'BOTTOM').index(owner)
        if owner == 'BOTTOM':
            points = [('0', '0', 0., 0.), ('pouch_width', '0', w, 0.),
                      ('0', 'gusset_width/2', 0., g/2), ('pouch_width', 'gusset_width/2', w, g/2),
                      ('0', 'gusset_width', 0., g), ('pouch_width', 'gusset_width', w, g)]
            rings = {'BOTTOM_A': [0, 1, 3, 2], 'BOTTOM_B': [2, 3, 5, 4]}
        else:
            points = [(f'pouch_width*{i}/16', f'arc_rise*{(2*i/16-1)**2:.8g}', w*i/16, rise*(2*i/16-1)**2)
                      for i in range(17)]
            points += [('pouch_width', 'pouch_height', w, h), ('0', 'pouch_height', 0., h)]
            rings = {owner: list(range(19))}
        pairs, lines = {}, []
        for role, indices in rings.items():
            keys = []
            for a, b in zip(indices, indices[1:]+indices[:1]):
                pair = tuple(sorted((a, b)))
                if pair not in pairs:
                    key = 'EDGE_'+owner+'_'+str(len(pairs))
                    pairs[pair] = key
                    lines.append((key, a, b))
                keys.append(pairs[pair])
            doc.regions[role] = Region(role, owner, tuple(keys), uv_source={'space': 'DIELINE_MM', 'owner_role': owner},
                metadata={'layout_offset_mm': [offset, 0.], 'film_reference': True,
                    'base_style': 'INDEPENDENT_16_CHORD_ARC_SEAL', 'flat_outer_normal_z': -1 if owner == 'FRONT' else 1,
                    'opening': 'NONE' if owner == 'BOTTOM' else 'TOP'})
        for key, a, b in lines:
            adjacent = tuple(r for r in rings if key in doc.regions[r].boundary_roles)
            doc.boundaries[key] = Boundary(key, 'CREASE' if len(adjacent) == 2 else 'CUT', owner,
                points[a][2:], points[b][2:], region_roles=adjacent,
                is_opening=owner != 'BOTTOM' and a == 17)
            if len(adjacent) == 2:
                doc.joints['PLEAT_BOTTOM'] = Joint('PLEAT_BOTTOM', 'HINGE', adjacent, (key,), metadata={
                    'purpose': 'REFERENCE_PLEAT', 'fold_side': 'OUTER', 'order': 0,
                    'global_pleat_direction': 'INTO_BAG_INTERIOR', 'kinematics': 'FILM_REFERENCE_ONLY'})
        result[owner] = dict(points=points, lines=lines, display_offset_mm=(offset, 0.))
    return result


def seals(doc):
    w, h, g, s, rise = dimensions(doc)
    xs = [w*i/16 for i in range(17)]
    rows = {}

    def band(x0, x1, v0, v1, curved):
        xx = [x0]+[x for x in xs if x0 < x < x1]+[x1]
        return [(x, (arc(doc, x) if curved else 0)+v0) for x in xx]+[
            (x, (arc(doc, x) if curved else 0)+v1) for x in reversed(xx)]

    def add(key, a, b, bounds, curve=(False, False), reverse=False, outer=False, upper=False):
        bands = []
        for r, curved in zip(bounds, curve):
            x0, y0, x1, y1 = r
            poly = band(x0, x1, y0, y1, curved)
            if upper:
                poly = [(x, min(h, y)) if i < len(poly)//2 else (x, h) for i, (x, y) in enumerate(poly)]
            bands.append(poly)
        rows[key] = Joint(key, 'HEAT_SEAL', (a, b), surface_sides=('OUTER', 'OUTER') if outer else ('INNER', 'INNER'),
            metadata={'schema': 'ARC_BAND_PAIR_V1', 'bands_mm': bands,
                'source_bounds_mm': [list(r) for r in bounds], 'curved_reference': list(curve),
                'reverse_v': reverse, 'upper_to_top': upper,
                'layer_stack': ['FRONT', 'BOTTOM_A', 'BOTTOM_B', 'BACK'] if 'SIDE' in key else [a, b],
                'width_basis': 'REFERENCE_VERTICAL', 'double_side_sealable_verified': False})

    add('ARC_FRONT', 'FRONT', 'BOTTOM_A', [(0, 0, w, s), (0, 0, w, s)], (True, False))
    add('ARC_BACK', 'BACK', 'BOTTOM_B', [(0, 0, w, s), (0, g-s, w, g)], (True, False), True)
    for name, x0, x1 in (('LEFT', 0., s), ('RIGHT', w-s, w)):
        add('SIDE_'+name+'_1', 'FRONT', 'BOTTOM_A', [(x0, 0, x1, g/2)]*2, (True, False))
        add('SIDE_'+name+'_2', 'BOTTOM_A', 'BOTTOM_B', [(x0, 0, x1, g/2), (x0, g/2, x1, g)], reverse=True, outer=True)
        add('SIDE_'+name+'_3', 'BACK', 'BOTTOM_B', [(x0, 0, x1, g/2), (x0, g/2, x1, g)], (True, False), True)
        add('SIDE_'+name+'_UPPER', 'FRONT', 'BACK', [(x0, g/2, x1, h)]*2, (True, True), upper=True)
    for joint in rows.values():
        joint.metadata['bands_mm'] = [[list(q) for q in band] for band in joint.metadata['bands_mm']]
    return rows


def make(overrides=None, object_id=None):
    from .templates import _parameters
    params = _parameters(tuple(zip(PRIMARY, (150, 220, 40, 8, 12, 20), ('mm',)*6)), (), overrides)
    doc = Document(object_id or uuid4().hex, TEMPLATE, dimension_basis='OUTER_CUT', parameters=params)
    _check(*dimensions(doc))
    owners = _owners(doc)
    doc.joints.update(seals(doc))
    return dict(document=doc, owners=owners)


def synchronize(document, objects):
    # Keep design semantics checked; update only size-dependent placement and explicit bands.
    expected = deepcopy(document)
    _owners(expected)
    for role, region in expected.regions.items():
        document.regions[role].metadata['layout_offset_mm'] = region.metadata['layout_offset_mm']
        objects[region.owner_role].location.x = region.metadata['layout_offset_mm'][0]*objects[region.owner_role].scale.x
    for key, joint in seals(document).items():
        document.joints[key].metadata['bands_mm'] = joint.metadata['bands_mm']
        document.joints[key].metadata['source_bounds_mm'] = joint.metadata['source_bounds_mm']


def validate(document, report):
    from . import softbag
    try:
        _check(*dimensions(document))
        expected = make({k: document.parameters[k].value for k in PRIMARY}, document.object_id)['document']
        if (document.dimension_basis != 'OUTER_CUT' or set(document.parameters) != set(expected.parameters) or
                document.regions != expected.regions or document.joints != expected.joints or
                set(document.boundaries) != set(expected.boundaries)):
            raise ValueError('ARC_BOTTOM_PAIR_SIDE_LAYER_OR_TOPOLOGY_INVALID')
        for k, b in expected.boundaries.items():
            a = document.boundaries[k]
            if ((a.kind, a.owner_role, a.region_roles, a.is_opening) != (b.kind, b.owner_role, b.region_roles, b.is_opening) or
                    math.dist(a.start_mm, b.start_mm) > .0001 or math.dist(a.end_mm, b.end_mm) > .0001):
                raise ValueError('ARC_BOTTOM_ENDPOINT_OR_OPENING_INVALID: '+k)
        if any(p.expression or p.unit != 'mm' for p in document.parameters.values()):
            raise ValueError('ARC_BOTTOM_PARAMETER_FORMULA_INVALID')
        if softbag.configuration(document)['condition'] != 'SEALED':
            raise ValueError('ARC_BOTTOM_FIXED_APPEARANCE_ONLY')
        report('ARC_BOTTOM_UNCALIBRATED', '独立弧封底褶外观；材料、封合和抗倾倒未经校准', severity='WARNING')
    except (KeyError, ValueError, TypeError) as error:
        report('ARC_BOTTOM_CONTRACT_INVALID', str(error))


def points(document, owner, samples):
    if owner in document.regions:
        owner = document.regions[owner].owner_role
    return _native.arc_bottom_points(*dimensions(document), ('FRONT', 'BACK', 'BOTTOM').index(owner),
                                      [(*q[:2], 0.) for q in samples])


def geometry(document, segments=32):
    from mathutils import Vector
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('ARC_BOTTOM_STRUCTURE_INVALID')
    if type(segments) is not int or not 16 <= segments <= 128:
        raise ValueError('ARC_BOTTOM_SEGMENT_BUDGET')
    w, h, g, s, rise = dimensions(document)
    xs = sorted(set([s, w-s]+[w*i/32 for i in range(33)]))
    state = dict(vertices=[], source_mm=[], faces=[], owners=[], seal_masks=[], back_owners=[], back_source_mm=[])
    for oi, owner in enumerate(('FRONT', 'BACK', 'BOTTOM')):
        levels = [0., s, g/2] if owner != 'BOTTOM' else [s+(g-2*s)*i/16 for i in range(17)]
        grid = []
        for x in xs:
            a = arc(document, x)
            ys = [a+v for v in levels]+[a+g/2+(h-a-g/2)*i/16 for i in range(1, 17)] if owner != 'BOTTOM' else levels
            grid.append([(x, y) for y in ys])
        nx, ny, start = len(xs), len(grid[0]), len(state['vertices'])
        src = [q for column in grid for q in column]
        state['source_mm'].extend(src)
        state['vertices'].extend(points(document, owner, src))
        for i in range(nx-1):
            side = xs[i+1] <= s+1e-8 or xs[i] >= w-s-1e-8
            if (owner == 'BACK' and side) or (owner == 'BOTTOM' and side):
                continue
            for j in range(ny-1):
                ids = [start+i*ny+j, start+(i+1)*ny+j, start+(i+1)*ny+j+1, start+i*ny+j+1]
                if owner == 'BOTTOM':
                    # Evaluate the true patch centre. A diagonal-only tessellation at a
                    # collapsed corner creates a spurious planar overlap with the wall.
                    xy = tuple(sum(state['source_mm'][k][axis] for k in ids)/4 for axis in (0, 1))
                    center = len(state['vertices'])
                    state['source_mm'].append(xy)
                    state['vertices'].extend(points(document, owner, [xy]))
                    triangles = [(ids[k], ids[(k+1)%4], center) for k in range(4)]
                else:
                    triangles = ((ids[0], ids[1], ids[2]), (ids[0], ids[2], ids[3]))
                for f in triangles:
                    a, b, c = [Vector(state['vertices'][k]) for k in f]
                    if (b-a).cross(c-a).length < 1e-10:
                        continue
                    f = tuple(reversed(f)) if owner == 'FRONT' else f
                    state['faces'].append(f)
                    state['owners'].append(oi)
                    seal = side or owner != 'BOTTOM' and j == 0
                    state['seal_masks'].append(int(seal))
                    back_owner = 1 if owner == 'FRONT' and side else 2 if owner != 'BOTTOM' and j == 0 else oi
                    state['back_owners'].append(back_owner)
                    state['back_source_mm'].append([(state['source_mm'][k][0],
                        (state['source_mm'][k][1]-arc(document, state['source_mm'][k][0])) if owner == 'FRONT' and not side and j == 0 else
                        g-(state['source_mm'][k][1]-arc(document, state['source_mm'][k][0])) if owner == 'BACK' and j == 0 else state['source_mm'][k][1]) for k in f])
    state['self_intersections'] = _native.softbag_intersections(state['vertices'], state['faces'])
    measured = report(document, state)
    if not measured['appearance_geometry_passed']:
        raise ValueError('ARC_BOTTOM_GEOMETRY_FAILED: '+str(measured))
    return state


def report(document, state):
    from mathutils import Vector
    w, h, g, s, rise = dimensions(document)
    error, normal_error = 0., 0.
    for joint in document.joints.values():
        if joint.kind != 'HEAT_SEAL':
            continue
        meta = joint.metadata
        samples = [[], []]
        for i in range(5):
            for j in range(5):
                for k, bounds in enumerate(meta['source_bounds_mm']):
                    x = bounds[0]+(bounds[2]-bounds[0])*i/4
                    v = 1-j/4 if k and meta['reverse_v'] else j/4
                    base = arc(document, x) if meta['curved_reference'][k] else 0.
                    y0, y1 = base+bounds[1], h if meta['upper_to_top'] else base+bounds[3]
                    samples[k].append((x, y0+(y1-y0)*v))
        paired = [points(document, role, xy) for role, xy in zip(joint.region_roles, samples)]
        error = max(error, *(math.dist(a, b) for a, b in zip(*paired)))
        normals = []
        for k, (role, side) in enumerate(zip(joint.region_roles, joint.surface_sides)):
            x, y = samples[k][12]
            a, b, c = map(Vector, points(document, role, [(x, y), (x+.001, y), (x, y+.001)]))
            sign = document.regions[role].metadata['flat_outer_normal_z']*(-1 if side == 'INNER' else 1)
            normals.append((b-a).cross(c-a).normalized()*sign)
        normal_error = max(normal_error, abs(1+normals[0].dot(normals[1])))
    return dict(model=TEMPLATE, backend='CPP_ARC_BOTTOM_V1', appearance_preview=True,
        material_calibration='UNCALIBRATED', manufacturing_validated=False,
        reference_film_count=3, reference_size_mm=[w, h], gusset_width_mm=g, seal_width_mm=s,
        paired_seal_max_distance_mm=error, paired_surface_opposition_error=normal_error,
        open_top_center_gap_mm=g-2*s, top_cap_faces=0,
        discrete_triangle_intersections=state['self_intersections'],
        max_sampled_stretch_ratio=None, max_sampled_compression_ratio=None,
        appearance_geometry_passed=error < .0001 and normal_error < .0001 and state['self_intersections'] == 0,
        inextensibility_proven=False, continuous_surface_certified=False, standing_stability_calibrated=False,
        generic_doypack=False, fill_capacity=None, pressure_pa=None, gas_quantity=None,
        condition='SEALED', vertex_count=len(state['vertices']), face_count=len(state['faces']))


def mapper(document):
    w, h, g, s, rise = dimensions(document)
    def mapped(role, vertices):
        owner = document.regions[role].owner_role
        samples = []
        pairs = list(zip(vertices, vertices[1:]))
        if len(vertices) > 2:
            pairs.append((vertices[-1], vertices[0]))
        for a, b in pairs:
            n = max(1, min(4096, math.ceil(math.dist(a[:2], b[:2])/2)))
            samples.extend((a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(n))
        if len(vertices) == 2:
            samples.append(vertices[-1][:2])
        return points(document, owner, [(max(0., min(w, x)), max(0. if owner == 'BOTTOM' else arc(document, x),
                min(g if owner == 'BOTTOM' else h, y))) for x, y in samples])
    return mapped
