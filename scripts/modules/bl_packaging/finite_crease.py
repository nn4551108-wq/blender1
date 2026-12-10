# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Finite crease geometry and analytically constrained layer assembly.

The existing sketch constraints determine compensation. The C++ crease integral
determines every child attachment; no independent per-panel correction is applied.
All compressed pieces are collision-tested, including neighbors and shared contact faces.
"""

from collections import OrderedDict
from copy import deepcopy
import hashlib
import math

from . import assembly, compensation, easy_open, folding, manufacturing, templates, thickness
from .document import Diagnostic
from .validation import polygon

TOLERANCE_MM = .0001  # Same mm tolerance as the float32 native sketch endpoint gate.
SEGMENTS = 8
STAGES = (0., .30, .45, .60, .85, 1.)
_GEOMETRY_CACHE = OrderedDict()
_PATH_CACHE = OrderedDict()
PATH_VERSION = 'PRETUCK_CLOSE_INSERT_V1'
MODEL_VERSION = 'CPP_FINITE_CREASE_LAYERS_V2'
SWEEP_VERSION = 'CPP_FINITE_CREASE_INTERVAL_V1'


def fingerprint(document):
    return hashlib.sha256(document.dumps().encode('utf8')).hexdigest()


def _smooth(value):
    value = min(1., max(0., value))
    return value*value*(3-2*value)


def chord_error_bound(width, compressed, segments, max_angle=math.pi):
    """Local circular surface-to-chord bound, using 1-cos(x) <= x*x/2.

    This is a geometric approximation bound, not a smooth-shell collision certificate.
    """
    return (width*max_angle/8+compressed*max_angle*max_angle/16)/(segments*segments)


def angle(t, child):
    if child in {'RIGHT', 'BACK', 'LEFT', 'GLUE_FLAP'}:
        return math.pi/2*_smooth(t/.30)
    if child.startswith('DUST_'):
        return math.pi/2*_smooth((t-.30)/.15)
    if child.startswith('LID_'):
        return math.pi/2*_smooth((t-.60)/.25)
    # Pre-fold the tongue over its lid, close the lid, then unfold to the 90 degree insertion pose.
    return math.pi*_smooth((t-.45)/.15)-math.pi/2*_smooth((t-.85)/.15)


def inputs(document):
    from . import structures
    if structures.selected(document):
        folding.tree(document)
        return structures.process(document)
    if compensation.selected(document) is None:
        raise ValueError('FINITE_CREASE_REQUIRES_COMPENSATED_DIELINE')
    p = {key: value.value for key, value in document.parameters.items()}
    h, c, width = (p[key] for key in ('THICKNESS', 'COMPRESSED_CALIPER', 'BEND_WIDTH'))
    if c <= 0 or c > h or width/math.pi < h/2+1e-8:
        raise ValueError('FINITE_CREASE_RADIUS_OR_CALIPER_INVALID')
    card = manufacturing.material(document)
    if (card['compressed_caliper_mm'] is None or
            abs(card['compressed_caliper_mm']-c) > TOLERANCE_MM):
        raise ValueError('FINITE_CREASE_COMPRESSED_DIMENSION_DRIFT: recalculate named dimension')
    spec = document.extensions['manufacturing_spec']
    if spec['nominal_contact_gap_mm'] != 0:
        raise ValueError('FINITE_CREASE_NONZERO_CONTACT_GAP_UNSUPPORTED')
    for role, row in manufacturing.profiles(document).items():
        if (not row['geometry_supported'] or row['axis_mode'] != 'COMPRESSED_MID' or
                row['bend_zone_width_mm'] is None or abs(row['bend_zone_width_mm']-width) > TOLERANCE_MM):
            raise ValueError('FINITE_CREASE_PROCESS_INCOMPATIBLE: '+role)
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        metadata = document.regions[role].metadata
        if (metadata.get('closure_target') != templates.tuck_target(document.template_id, role) or
                metadata.get('target_side') != 'INNER'):
            raise ValueError('FINITE_CREASE_INSERT_LAYER_INVALID: '+role)
    folding.tree(document)  # Fold side, target angles and stage order remain a document contract.
    return h, c, width


def clip(points, a, b, side, distance):
    """Convex clipping by a crease attachment line in the original mm reference."""
    length = math.dist(a, b)
    normal = (-side*(b[1]-a[1])/length, side*(b[0]-a[0])/length)
    signed = lambda p: (p[0]-a[0])*normal[0]+(p[1]-a[1])*normal[1]-distance
    output = []
    for p, q in zip(points, points[1:]+points[:1]):
        u, v = signed(p), signed(q)
        if u >= -1e-10:
            output.append(p)
        if (u < -1e-10 and v > 1e-10) or (v < -1e-10 and u > 1e-10):
            weight = u/(u-v)
            output.append(tuple(p[i]+weight*(q[i]-p[i]) for i in (0, 1)))
    return output


def _clean(points):
    """Remove duplicate/collinear vertices without replacing a concave boundary by its hull."""
    points = list(points)
    changed = True
    while changed and len(points) >= 3:
        changed = False
        for i, p in enumerate(points):
            a, b = points[i-1], points[(i+1) % len(points)]
            length = math.dist(a, b)
            cross = abs((p[0]-a[0])*(b[1]-a[1])-(p[1]-a[1])*(b[0]-a[0]))
            along = sum((p[k]-a[k])*(b[k]-a[k]) for k in (0, 1))
            # Nearly coincident crease caps can leave an out-and-back zero-area spike after
            # float32 sketch storage. Remove its tip before triangulating the actual remainder.
            if (length < TOLERANCE_MM/10 or math.dist(a, p) < TOLERANCE_MM/10 or
                    length > 1e-10 and cross/length < TOLERANCE_MM/10 and 0 <= along <= length*length):
                points.pop(i)
                changed = True
                break
    return points


def _area(points):
    if len(points) < 3:
        return 0.
    x, y = points[0][:2]
    return abs(sum((a[0]-x)*(b[1]-y)-(b[0]-x)*(a[1]-y)
                   for a, b in zip(points, points[1:]+points[:1])))/2


def _convex_parts(points):
    area = sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(points, points[1:]+points[:1]))
    turns = [(b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
             for a, b, c in zip(points, points[1:]+points[:1], points[2:]+points[:2])]
    if all(turn*(1 if area > 0 else -1) >= -1e-8 for turn in turns):
        return [points]
    # Native Blender polygon tessellation preserves finite shoulder notches, including float32
    # concavities. A convex hull would hide real cut geometry and make collision tests incomplete.
    from mathutils import Vector
    from mathutils.geometry import tessellate_polygon
    ring = [Vector((*p, 0.)) for p in points]
    triangles = [[points[index] for index in triangle] for triangle in tessellate_polygon([ring])]
    triangles = [triangle for triangle in triangles if _area(triangle) > 1e-10]
    if abs(sum(_area(t) for t in triangles)-_area(points)) > max(1e-8, _area(points)*1e-10):
        raise ValueError('FINITE_RIGID_PARTITION_AREA_MISMATCH')
    return triangles


def rigid_polygons(document, role, width):
    """Partition only the finite strip, retaining the actual cut corners beyond its end caps."""
    pieces = [polygon(document, role)]
    for joint in folding.tree(document):
        if role not in joint.region_roles:
            continue
        line = document.boundaries[joint.boundary_roles[0]]
        side = folding.child_side(document, joint)*(1 if role == joint.region_roles[1] else -1)
        a, b = line.start_mm, line.end_mm
        dx, dy = b[0]-a[0], b[1]-a[1]
        output = []
        for points in pieces:
            output.append(clip(points, a, b, side, width/2))
            strip = clip(points, a, b, -side, -width/2)
            if strip:
                output.append(clip(strip, a, (a[0]-dy, a[1]+dx), 1, 0.))
                output.append(clip(strip, b, (b[0]-dy, b[1]+dx), -1, 0.))
        pieces = [_clean(points) for points in output if len(points) >= 3 and _area(points) > 1e-9]
    if not pieces:
        raise ValueError('FINITE_CREASE_CONSUMES_RIGID_PANEL: '+role)
    parts = [part for piece in pieces for part in _convex_parts(piece)]
    if easy_open.selected(document) and role == 'LID_TOP':
        parts = [list(map(lambda p: tuple(p[:2]), patch)) for patch in
                 easy_open.subtract(document, [[(*p, 0.) for p in part] for part in parts])]
    if document.regions[role].metadata.get('cutout_loops'):
        from .validation import cutouts
        parts = [list(map(lambda p: tuple(p[:2]), patch)) for patch in folding._native.subtract_polygons(
            [[(*q, 0.) for q in part] for part in parts],
            [[(*q, 0.) for q in ring] for ring in cutouts(document, role)])]
    return sorted(parts, key=_area, reverse=True)


def convex_piece(role, vertices, flat):
    """Orient the six faces of a native strip wedge; C++ validates closure and convexity."""
    faces = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 4, 5, 1),
             (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)]
    center = thickness.center(vertices)
    oriented = []
    for face in faces:
        a, b, c = (vertices[i] for i in face[:3])
        normal = thickness.cross(thickness.sub(b, a), thickness.sub(c, a))
        oriented.append(tuple(reversed(face)) if thickness.dot(normal, thickness.sub(a, center)) < 0 else face)
    return {'role': role, 'vertices': vertices, 'faces': oriented,
            'flat_mm': [p[:2] for p in flat], 'kind': 'FINITE_CREASE'}


def _context(document):
    key = fingerprint(document)
    if key not in _GEOMETRY_CACHE:
        h, c, width = inputs(document)
        joints = folding.tree(document)
        panels = {}
        for role in sorted(document.regions):
            for i, points in enumerate(rigid_polygons(document, role, width)):
                panel_key = role if i == 0 else role+'_CORNER_'+str(i).zfill(2)
                panels[panel_key] = thickness.prism(panel_key, points, folding.IDENTITY, h)
                panels[panel_key].update(kind='RIGID_PANEL', region_role=role)
        _GEOMETRY_CACHE[key] = (h, c, width, joints, panels)
        if len(_GEOMETRY_CACHE) > 8:
            _GEOMETRY_CACHE.popitem(last=False)
    return _GEOMETRY_CACHE[key]


def geometry(document, t, segments=SEGMENTS):
    if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) or not 0 <= t <= 1:
        raise ValueError('FOLD_T_RANGE')
    native = folding._native
    if native is None or not hasattr(native, 'finite_crease_tree'):
        raise ValueError('PACKAGING_CPP_FINITE_CREASE_KERNEL_UNAVAILABLE')
    if not hasattr(native, 'measure_layer_contact'):
        raise ValueError('PACKAGING_CPP_LAYER_KERNEL_UNAVAILABLE')
    h, c, width, joints, panels = _context(document)
    from . import structures
    roles, steps = [structures.root_role(document) if structures.selected(document) else 'FRONT'], []
    for joint in joints:
        parent, child = joint.region_roles
        boundary = document.boundaries[joint.boundary_roles[0]]
        steps.append((roles.index(parent), (*boundary.start_mm, 0.), (*boundary.end_mm, 0.),
                      folding.child_side(document, joint),
                      structures.angle(document, t, joint) if structures.selected(document) else angle(t, child),
                      width, h, c))
        roles.append(child)
    native_result = native.finite_crease_tree(steps, segments)
    matrices = dict(zip(roles, native_result['matrices']))
    solids = {}
    for key, source in panels.items():
        matrix = matrices[source['region_role']]
        solids[key] = {'role': key, 'kind': 'RIGID_PANEL', 'region_role': source['region_role'],
                       'matrix': matrix, 'thickness_mm': h, 'flat_mm': list(source['flat_mm']),
                       'faces': list(source['faces']),
                       'vertices': [folding.point(matrix, p) for p in source['vertices']]}
    for i, piece in enumerate(native_result['pieces']):
        joint = joints[piece['step']]
        key = joint.role+'_SEG_'+str(i % segments).zfill(2)
        solids[key] = convex_piece(key, piece['vertices'], piece['flat_source'])
        solids[key]['joint_role'] = joint.role
    return {'transforms': matrices, 'solids': solids, 'thickness_mm': h,
            'max_attachment_error_mm': native_result['max_attachment_error_mm'],
            'local_crease_chord_error_bound_mm': chord_error_bound(width, c, segments,
                                                                   max(step[4] for step in steps)),
            'segments_per_crease': segments}


def collisions(solids):
    roles = sorted(solids)
    result = {'method': 'FINITE_CREASE_AND_RIGID_SOLID_SAT', 'scope': 'CURRENT_POSE',
              'backend': 'CPP_CONVEX_V1', 'tolerance_mm': TOLERANCE_MM,
              'checked_pairs': len(roles)*(len(roles)-1)//2, 'hinge_pairs_excluded': [], 'allowlist': [],
              'collisions': [], 'allowed_overlaps': [], 'crease_model_overlaps': [], 'touching': [],
              'manufacturing_validated': False, 'diagnosis_complete': True, 'diagnosis_groups': {}}
    for i, j, overlap in folding._native.contacts([solids[role] for role in roles], TOLERANCE_MM):
        row = {'regions': [roles[i], roles[j]], 'depth_mm': overlap['depth_mm'],
               'location_mm': thickness.center(overlap['points']) if overlap['points'] else (),
               'category': 'FINITE_SOLID_INTERFERENCE', 'category_label': '有限实体干涉',
               'reason': 'NO_VOLUME_PENETRATION_ALLOWED'}
        result['touching' if overlap['kind'] == 'TOUCHING' else 'collisions'].append(row)
    result['physical_penetration_pairs'] = len(result['collisions'])
    result['passed'] = result['non_exempt_passed'] = not result['collisions']
    return result


def mapper(document, t):
    """Map viewport markings onto the same native strip facets and rigid panels as the mesh."""
    state = geometry(document, t)
    _h, _c, width = inputs(document)
    bands = {}
    for joint in folding.tree(document):
        line = document.boundaries[joint.boundary_roles[0]]
        a, b = line.start_mm, line.end_mm
        length = math.dist(a, b)
        axis = tuple((b[i]-a[i])/length for i in (0, 1))
        side = folding.child_side(document, joint)
        normal = (-side*axis[1], side*axis[0])
        pieces = [state['solids'][joint.role+'_SEG_'+str(i).zfill(2)] for i in range(SEGMENTS)]
        bands[joint.role] = (a, length, axis, normal, pieces, joint.region_roles)

    def mapped_point(role, p):
        for a, length, axis, normal, pieces, roles in bands.values():
            if role not in roles:
                continue
            delta = (p[0]-a[0], p[1]-a[1])
            s = sum(delta[i]*axis[i] for i in (0, 1))/length
            u = (sum(delta[i]*normal[i] for i in (0, 1))+width/2)/width*SEGMENTS
            if not -1e-7 <= s <= 1+1e-7 or not -1e-7 <= u <= SEGMENTS+1e-7:
                continue
            index = max(0, min(SEGMENTS-1, int(u)))
            v = max(0., min(1., u-index))
            vertices = pieces[index]['vertices']
            weights = ((1-s)*(1-v), s*(1-v), s*v, (1-s)*v)
            return tuple(sum(weight*point[i] for weight, point in zip(weights, vertices[:4])) for i in range(3))
        return folding.point(state['transforms'][role], p)

    def mapped(role, vertices):
        points = list(vertices)
        closed = len(points) > 2
        if closed:
            points.append(points[0])
        result = []
        for p, q in zip(points, points[1:]):
            fractions = {0., 1.}
            for a, length, axis, normal, _pieces, roles in bands.values():
                if role not in roles:
                    continue
                start = sum((p[i]-a[i])*normal[i] for i in (0, 1))
                slope = sum((q[i]-p[i])*normal[i] for i in (0, 1))
                if abs(slope) < 1e-12:
                    continue
                for i in range(SEGMENTS+1):
                    fraction = (-width/2+width*i/SEGMENTS-start)/slope
                    if 0 < fraction < 1:
                        xy = tuple(p[j]+fraction*(q[j]-p[j]) for j in (0, 1))
                        along = sum((xy[j]-a[j])*axis[j] for j in (0, 1))
                        if -1e-7 <= along <= length+1e-7:
                            fractions.add(fraction)
            values = sorted(fractions)
            result.extend(mapped_point(role, tuple(p[i]+fraction*(q[i]-p[i]) for i in (0, 1)))
                          for fraction in (values if not result else values[1:]))
        return result[:-1] if closed else result
    return mapped


def assembly_report(document, state, report):
    """Actual rigid face gaps, finite contact footprints and inner plane spans."""
    matrices, solids = state['transforms'], state['solids']
    h = state['thickness_mm']
    rows = []
    pairs = {frozenset(solids[key].get('region_role', key) for key in row['regions'])
             for row in report['collisions']}

    def patches(role, side):
        return [[piece['vertices'][index] for index in piece['faces'][side]]
                for piece in solids.values() if piece.get('region_role') == role]

    for rule in assembly.contract(document)['contacts']:
        source, target = rule['source'], rule['target']
        row = dict(rule)
        row['has_volume_penetration'] = frozenset((source, target)) in pairs
        if rule['kind'] == 'SURFACE_CONTACT':
            # First/second caps carry real OUTER/INNER winding; C++ measures entire patch unions.
            support = patches(source, 0)
            if target == 'LID_TOP' and easy_open.selected(document):
                local = [[folding.inverse_point(matrices[target], p) for p in patch] for patch in support]
                # Only parallel assembled faces have a meaningful material support footprint.
                if all(max(p[2] for p in patch)-min(p[2] for p in patch) < 1e-8 for patch in local):
                    original_area = sum(_area(patch) for patch in local)
                    local = easy_open.subtract(document, local, notches=True)
                    remaining_area = sum(_area(patch) for patch in local)
                    support = [[folding.point(matrices[target], p) for p in patch] for patch in local]
                    row.update(footprint_scope='SOURCE_SUPPORT_MINUS_DECLARED_LID_SLOTS_AND_NOTCHES',
                               original_support_area_mm2=original_area,
                               unsupported_cutout_area_mm2=original_area-remaining_area,
                               net_support_area_mm2=remaining_area,
                               support_fraction=remaining_area/original_area,
                               minimum_support_fraction=easy_open.MIN_SUPPORT_FRACTION)
            row.update(folding._native.measure_layer_contact(support, patches(target, 1),
                                                             rule['nominal_gap_mm'], TOLERANCE_MM))
            row['geometric_contact_passed'] &= not row['has_volume_penetration']
            row['geometric_contact_passed'] &= row.get('support_fraction', 1.) >= easy_open.MIN_SUPPORT_FRACTION
        elif rule['kind'] == 'BODY_EDGE_CLOSURE':
            # Finite GLUE_ROOT bridges this deliberate seam setback; the free edges are not coincident.
            a, b = matrices['FRONT'], matrices['LEFT']
            end = document.parameters['X_END'].value
            ys = [p[1] for piece in solids.values() if piece.get('region_role') == 'LEFT' for p in piece['flat_mm']]
            distances = [math.dist(folding.point(a, (0., y, 0.)), folding.point(b, (end, y, h)))
                         for y in (min(ys), max(ys))]
            shift = document.parameters['BEND_SHIFT'].value
            residuals = [math.dist(thickness.sub(folding.point(b, (end, y, h)),
                                                 folding.point(a, (0., y, 0.))), (-shift, 0., shift))
                         for y in (min(ys), max(ys))]
            glue_passed = next(row for row in rows if row['id'] == 'GLUE_MAIN')['geometric_contact_passed']
            row.update(max_reference_edge_distance_mm=max(distances),
                       reference_edge_basis='INNER_SEAM_EDGE_WITH_FINITE_GLUE_BRIDGE',
                       target_offset_mm=[-shift, 0., shift], max_closure_residual_mm=max(residuals),
                       geometric_contact_passed=(max(residuals) <= TOLERANCE_MM and glue_passed and
                                                 not row['has_volume_penetration']))
        else:
            row['geometric_contact_passed'] = not row['has_volume_penetration']
        rows.append(row)
    spans = []
    for parameter, left, right in (('INNER_LENGTH', 'LEFT', 'RIGHT'), ('INNER_WIDTH', 'FRONT', 'BACK'),
                                   ('INNER_HEIGHT', 'LID_BOTTOM', 'LID_TOP')):
        nominal = document.parameters[parameter].value
        measurement = folding._native.measure_layer_contact(patches(left, 1), patches(right, 1),
                                                             nominal, TOLERANCE_MM)
        distance = measurement['min_signed_gap_mm']
        spans.append({'parameter': parameter, 'nominal_mm': nominal, 'regions': [left, right],
                      'opposed_parallel_planes': measurement['opposed_normal_dot'] <= -1+1e-8 and distance > 0,
                      'inner_plane_span_mm': distance, 'nominal_error_mm': distance-nominal,
                      'max_plane_span_residual_mm': measurement['max_gap_residual_mm'],
                      'scope': 'INNER_REFERENCE_PLANES_NOT_USABLE_CAPACITY'})
    policy = assembly.contract(document)
    policy.update(dimension_compensation=compensation.selected(document),
                  crease_axis='FINITE_STRIP_ATTACHMENTS', crease_band_radius='NOT_AN_EXEMPTION',
                  layer_placement='SKETCH_CONSTRAINTS_AND_FINITE_CREASE_ATTACHMENTS')
    return {'contract': policy, 'measurements': rows, 'inner_plane_spans': spans,
            'geometric_contacts_passed': all(row['geometric_contact_passed'] for row in rows),
            'max_attachment_error_mm': state['max_attachment_error_mm'],
            'solution_method': 'SKETCH_ANALYTIC_CONSTRAINTS_AND_CPP_FINITE_CONNECTIONS',
            'measurement_backend': 'CPP_FINITE_LAYER_PATCHES_V1',
            'manufacturing_validated': False, 'material_calibration': 'UNCALIBRATED'}


def evaluate(document, t):
    from . import structures
    if structures.selected(document):
        return structures.evaluate(document, t)
    state = geometry(document, t)
    report = collisions(state['solids'])
    report['assembly'] = assembly_report(document, state, report)
    report['manufacturing'] = {'material': manufacturing.material(document),
                               'creases': manufacturing.profiles(document)}
    report['finite_crease'] = {'model': 'CONSTANT_CURVATURE_COMPRESSED_MID',
                               'model_version': MODEL_VERSION,
                               'segments_per_crease': SEGMENTS,
                               'local_crease_chord_error_bound_mm': state['local_crease_chord_error_bound_mm'],
                               'max_attachment_error_mm': state['max_attachment_error_mm'],
                               'solid_count': len(state['solids']), 'calibration': 'UNCALIBRATED'}
    report['fold_backend'] = 'CPP_FINITE_CREASE_V1'
    path = _PATH_CACHE.get(fingerprint(document))
    if path is not None:
        report['path'] = deepcopy(path)
    report['readiness'] = manufacturing.readiness(document, report, t)
    state['collision'] = report
    contacts = {row['id']: row for row in report['assembly']['measurements']}
    glue = contacts['GLUE_MAIN']
    state['closure'] = {'GLUE_MAIN': {
        'min_signed_inner_gap_mm': glue['min_signed_gap_mm'],
        'max_signed_inner_gap_mm': glue['max_signed_gap_mm'],
        'max_distance_mm': max(abs(glue['min_signed_gap_mm']), abs(glue['max_signed_gap_mm'])),
        'distance_basis': 'FINITE_TARGET_INNER_PLANE; COVERAGE_CHECKED_SEPARATELY',
        'opposed_normal_dot': glue['opposed_normal_dot'],
    }}
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        target = templates.tuck_target(document.template_id, role)
        row = contacts[role+'_'+target]
        state['closure'][role] = {'min_signed_inner_gap_mm': row['min_signed_gap_mm'],
                                  'max_signed_inner_gap_mm': row['max_signed_gap_mm'],
                                  'max_abs_gap_mm': max(abs(row['min_signed_gap_mm']), abs(row['max_signed_gap_mm'])),
                                  'inside_target': row['projected_inside_target'], 'target': target}
    state['diagnostics'] = [Diagnostic('FINITE_CREASE_UNCALIBRATED', 'WARNING',
                                      '有限压痕几何样机；压缩、回弹与折叠力未经实测标定',
                                      source='THICKNESS_PREVIEW')]
    return state


def final_passed(report):
    return (report['passed'] and report['assembly']['geometric_contacts_passed'] and
            report['assembly']['max_attachment_error_mm'] <= TOLERANCE_MM and
            all(row['opposed_parallel_planes'] and row['max_plane_span_residual_mm'] <= TOLERANCE_MM
                for row in report['assembly']['inner_plane_spans']))


def verify_path(document, *, max_vertex_motion_mm=2., max_angle_step_degrees=3., max_samples=2048,
                continuous=False, max_intervals=50000):
    """Adaptive discrete solid audit. This deliberately makes no continuous collision claim."""
    if (isinstance(max_vertex_motion_mm, bool) or not math.isfinite(max_vertex_motion_mm) or
            max_vertex_motion_mm <= 0 or isinstance(max_angle_step_degrees, bool) or
            not math.isfinite(max_angle_step_degrees) or not 0 < max_angle_step_degrees <= 15 or
            type(max_samples) is not int or not 6 <= max_samples <= 8192):
        raise ValueError('FOLD_PATH_SAMPLING_INPUT_INVALID')
    final = evaluate(document, 1.)['collision']
    result = {'method': 'ADAPTIVE_DISCRETE_SOLID_SAT', 'path_id': PATH_VERSION, 'model_version': MODEL_VERSION,
              'source_fingerprint': fingerprint(document), 'critical_t': list(STAGES),
              'final_pose_passed': final_passed(final), 'sampled_passed': False,
              'continuous_collision_proven': False, 'manufacturing_validated': False,
              'max_vertex_motion_mm': max_vertex_motion_mm,
              'max_angle_step_degrees': max_angle_step_degrees, 'max_samples': max_samples,
              'tolerance_mm': TOLERANCE_MM, 'segments_per_crease': SEGMENTS,
              'sample_count': 0, 'samples': [], 'first_failure': None, 'sampling_complete': False}
    if result['final_pose_passed']:
        poses = {}
        children = [joint.region_roles[1] for joint in folding.tree(document)]

        def sample(t):
            if t not in poses:
                if len(poses) >= max_samples:
                    raise ValueError('FOLD_PATH_SAMPLE_BUDGET_EXCEEDED')
                state = geometry(document, t)
                collision = collisions(state['solids'])
                poses[t] = (state, collision)
                if (collision['collisions'] or state['max_attachment_error_mm'] > TOLERANCE_MM):
                    if result['first_failure'] is None or t < result['first_failure']['t']:
                        result['first_failure'] = {'t': t, 'collisions': collision['collisions'],
                                                   'max_attachment_error_mm': state['max_attachment_error_mm']}
            return poses[t][0]

        def refine(a, b):
            x, y = sample(a), sample(b)
            movement = max(math.dist(p, q) for role in x['solids']
                           for p, q in zip(x['solids'][role]['vertices'], y['solids'][role]['vertices']))
            angular = max(abs(angle(a, child)-angle(b, child)) for child in children)*180/math.pi
            if movement > max_vertex_motion_mm or angular > max_angle_step_degrees:
                mid = (a+b)/2
                if mid == a or mid == b or b-a < 1e-12:
                    raise ValueError('FOLD_PATH_RESOLUTION_LIMIT')
                sample(mid)
                refine(a, mid)
                refine(mid, b)

        try:
            for a, b in zip(STAGES, STAGES[1:]):
                # Midpoints are always sampled, including otherwise stationary stage endpoints.
                mid = (a+b)/2
                refine(a, mid)
                refine(mid, b)
            result['sampling_complete'] = True
        except ValueError as error:
            if str(error) not in {'FOLD_PATH_SAMPLE_BUDGET_EXCEEDED', 'FOLD_PATH_RESOLUTION_LIMIT'}:
                raise
            result['incomplete_reason'] = str(error)
        result['samples'] = [{'t': t, 'physical_penetration_pairs': collision['physical_penetration_pairs'],
                              'checked_pairs': collision['checked_pairs'],
                              'max_attachment_error_mm': state['max_attachment_error_mm']}
                             for t, (state, collision) in sorted(poses.items())]
        result['sample_count'] = len(poses)
        result['sampled_passed'] = result['sampling_complete'] and result['first_failure'] is None
    else:
        result['incomplete_reason'] = 'FINAL_POSE_GATE_FAILED'
    if continuous and result['sampled_passed']:
        result['continuous'] = verify_continuous_path(document, max_intervals=max_intervals)
        result['critical_pairs_continuous_proven'] = result['continuous']['critical_pairs_proven']
    _PATH_CACHE[result['source_fingerprint']] = deepcopy(result)
    if len(_PATH_CACHE) > 8:
        _PATH_CACHE.popitem(last=False)
    return result


def verify_continuous_path(document, *, max_intervals=50000):
    """Interval proof for named closure motion pairs; other solid pairs remain discrete evidence."""
    if type(max_intervals) is not int or not 1 <= max_intervals <= 1000000:
        raise ValueError('FOLD_SWEEP_BUDGET_INVALID')
    native = folding._native
    if native is None or not hasattr(native, 'finite_crease_sweep'):
        raise ValueError('PACKAGING_CPP_SWEEP_KERNEL_UNAVAILABLE')
    h, c, width, joints, sources = _context(document)
    roles = ['FRONT']+[joint.region_roles[1] for joint in joints]
    panels = [dict(source, node=roles.index(source['region_role'])) for source in sources.values()]
    keys = list(sources)
    owners = [source['region_role'] for source in sources.values()]
    incoming = {}
    for joint in joints:
        incoming[joint.region_roles[1]] = []
        for i in range(SEGMENTS):
            incoming[joint.region_roles[1]].append(len(keys))
            keys.append(joint.role+'_SEG_'+str(i).zfill(2))
    pairs = set()
    for rule in assembly.contract(document)['contacts']:
        first = [i for i, role in enumerate(owners) if role == rule['source']]
        second = [i for i, role in enumerate(owners) if role == rule['target']]
        first += incoming.get(rule['source'], [])
        for a in first:
            for b in second:
                if a != b:
                    pairs.add(tuple(sorted((a, b))))
    pairs = sorted(pairs)
    stages = []
    for start, end in zip(STAGES, STAGES[1:]):
        steps = []
        for joint in joints:
            parent, child = joint.region_roles
            line = document.boundaries[joint.boundary_roles[0]]
            steps.append((roles.index(parent), (*line.start_mm, 0.), (*line.end_mm, 0.),
                          folding.child_side(document, joint), angle(start, child), width, h, c))
        rows = native.finite_crease_sweep(steps, [angle(end, joint.region_roles[1]) for joint in joints],
                                          panels, pairs, SEGMENTS, TOLERANCE_MM, max_intervals)
        for row in rows:
            row['solids'] = [keys[row['first']], keys[row['second']]]
            inverse = lambda u: .5-math.sin(math.asin(max(-1., min(1., 1-2*u)))/3)
            row['t_interval'] = [start+(end-start)*inverse(row[key])
                                 for key in ('interval_start', 'interval_end')]
            row['witness_t'] = (start+(end-start)*inverse(row['witness'])
                                if row['witness'] >= 0 else None)
        stages.append({'t_start': start, 't_end': end, 'rows': rows,
                       'intervals': sum(row['intervals'] for row in rows),
                       'proven_pairs': sum(row['status'] == 'PROVEN' for row in rows),
                       'unresolved_pairs': sum(row['status'] == 'UNRESOLVED' for row in rows),
                       'penetration_pairs': sum(row['status'] == 'PENETRATION' for row in rows)})
    return {'method': SWEEP_VERSION, 'scope': 'NAMED_CLOSURE_PAIRS_AND_SOURCE_CREASES',
            'source_fingerprint': fingerprint(document), 'path_id': PATH_VERSION,
            'model_version': MODEL_VERSION, 'segments_per_crease': SEGMENTS,
            'local_crease_chord_error_bound_mm': chord_error_bound(width, c, SEGMENTS),
            'pair_count': len(pairs), 'all_solid_pair_count': len(keys)*(len(keys)-1)//2,
            'max_intervals_per_stage': max_intervals, 'tolerance_mm': TOLERANCE_MM,
            'parameter': 'COMMON_MONOTONE_STAGE_ANGLE; NOT_LINEAR_TIME',
            'critical_pairs_proven': all(stage['proven_pairs'] == len(pairs) for stage in stages),
            'penetration_found': any(stage['penetration_pairs'] for stage in stages),
            'continuous_collision_proven': False, 'smooth_shell_proven': False,
            'stages': stages}
