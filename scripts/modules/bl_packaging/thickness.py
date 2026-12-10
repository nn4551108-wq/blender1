# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Rigid paper prisms and static convex collision checks, in document mm.

The immutable dieline is the OUTER reference surface (flat Z=0). Paper occupies
0 <= Z <= caliper on its INNER side. Hinges move to Z=caliper/2 before rotation.
No dimensional compensation, layer displacement, bending or collision response is invented.
"""

from itertools import combinations
import math

from . import assembly, folding, manufacturing
from .document import Diagnostic
from .validation import polygon

TOLERANCE_MM = 1e-6

try:
    import _bpy_packaging as _native
except ImportError:
    _native = None


def backend():
    return 'CPP_CONVEX_V1' if _native is not None else 'PYTHON_REFERENCE'


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def unit(value):
    length = math.sqrt(dot(value, value))
    return tuple(x/length for x in value) if length > 1e-12 else None


def center(points):
    return tuple(sum(p[i] for p in points)/len(points) for i in range(3))


def caliper(document):
    value = document.parameters['THICKNESS'].value
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('THICKNESS_INVALID')
    return value


def transforms(document, t):
    from . import compensation
    if compensation.selected(document):
        from . import finite_crease
        return finite_crease.geometry(document, t)['transforms']
    return folding.transforms(document, t, axis_offsets_mm=manufacturing.axis_offsets(document))


def prism(role, vertices, matrix, thickness_mm):
    """Closed convex prism with outward winding and a flat mm source for every vertex."""
    if not math.isfinite(thickness_mm) or thickness_mm <= 0:
        raise ValueError('THICKNESS_INVALID')
    vertices = [tuple(p[:2]) for p in vertices]
    if len(vertices) < 3:
        raise ValueError('THICKNESS_POLYGON_INVALID: '+role)
    area = sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(vertices, vertices[1:]+vertices[:1]))
    if abs(area) < 1e-8:
        raise ValueError('THICKNESS_POLYGON_DEGENERATE: '+role)
    if area > 0:
        vertices.reverse()
    count = len(vertices)
    for i, a in enumerate(vertices):
        b, c = vertices[(i+1) % count], vertices[(i+2) % count]
        if (b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0]) > 1e-8:
            raise ValueError('THICKNESS_POLYGON_NONCONVEX: '+role)
    points = [folding.point(matrix, (*p, z)) for z in (0., thickness_mm) for p in vertices]
    faces = [tuple(range(count)), tuple(reversed(range(count, 2*count)))]
    faces += [(i, i+count, (i+1) % count+count, (i+1) % count) for i in range(count)]
    edges = sorted({tuple(sorted((face[i], face[(i+1) % len(face)])))
                    for face in faces for i in range(len(face))})
    planes, normals, directions = [], [], []
    for face in faces:
        a, b, c = (points[index] for index in face[:3])
        normal = unit(cross(sub(b, a), sub(c, a)))
        planes.append((normal, dot(normal, a)))
        if not any(abs(dot(normal, previous)) > 1-1e-9 for previous in normals):
            normals.append(normal)
    for i, j in edges:
        direction = unit(sub(points[j], points[i]))
        if not any(abs(dot(direction, previous)) > 1-1e-9 for previous in directions):
            directions.append(direction)
    return {'role': role, 'vertices': points, 'faces': faces, 'edges': edges, 'planes': planes,
            'normals': normals, 'directions': directions, 'flat_mm': vertices*2, 'matrix': matrix,
            'thickness_mm': thickness_mm, 'center': center(points),
            'bounds': tuple((min(p[i] for p in points), max(p[i] for p in points)) for i in range(3))}


def _intersection_reference(a, b, tolerance=TOLERANCE_MM):
    """SAT over face normals and every edge cross product; containment counts as penetration."""
    if any(min(a['bounds'][i][1], b['bounds'][i][1])-max(a['bounds'][i][0], b['bounds'][i][0]) < -tolerance
           for i in range(3)):
        return None
    axes = list(a['normals'])+list(b['normals'])
    for x in a['directions']:
        for y in b['directions']:
            normal = unit(cross(x, y))
            if normal and not any(abs(dot(normal, previous)) > 1-1e-9 for previous in axes):
                axes.append(normal)
    minimum, direction = math.inf, None
    for axis in axes:
        ap = [dot(axis, p) for p in a['vertices']]
        bp = [dot(axis, p) for p in b['vertices']]
        depth = min(max(ap)-min(bp), max(bp)-min(ap))
        if depth < -tolerance:
            return None
        if depth < minimum:
            minimum, direction = depth, axis
    return {'depth_mm': max(0., minimum), 'axis': direction,
            'kind': 'PENETRATION' if minimum > tolerance else 'TOUCHING'}


def _intersection_points_reference(a, b, tolerance=TOLERANCE_MM):
    """Vertices of the convex intersection, including edge/face crossings without contained corners."""
    result = []
    for source, target in ((a, b), (b, a)):
        for i, j in source['edges']:
            start, end = source['vertices'][i], source['vertices'][j]
            low, high = 0., 1.
            for normal, offset in target['planes']:
                distance = dot(normal, start)-offset
                slope = dot(normal, sub(end, start))
                if abs(slope) < 1e-12:
                    if distance > tolerance:
                        break
                elif slope > 0:
                    high = min(high, -distance/slope)
                else:
                    low = max(low, -distance/slope)
                if low > high+tolerance:
                    break
            else:
                if high >= low-tolerance:
                    for value in (max(0., low), min(1., high)):
                        p = tuple(start[k]+value*(end[k]-start[k]) for k in range(3))
                        if not any(math.dist(p, previous) <= tolerance for previous in result):
                            result.append(p)
    return result


def intersection(a, b, tolerance=TOLERANCE_MM):
    if _native is None:
        return _intersection_reference(a, b, tolerance)
    result = _native.contacts([a, b], tolerance)
    return {key: value for key, value in result[0][2].items() if key != 'points'} if result else None


def intersection_points(a, b, tolerance=TOLERANCE_MM):
    if _native is None:
        return _intersection_points_reference(a, b, tolerance)
    result = _native.contacts([a, b], tolerance)
    return result[0][2]['points'] if result else []


def _hinge_band_reference(points, start, end, radius, tolerance):
    axis = sub(end, start)
    length = math.sqrt(dot(axis, axis))
    if length <= tolerance:
        return False
    direction = tuple(value/length for value in axis)
    for p in points:
        delta = sub(p, start)
        along = dot(delta, direction)
        radial = tuple(delta[i]-along*direction[i] for i in range(3))
        if not -tolerance <= along <= length+tolerance or dot(radial, radial) > (radius+tolerance)**2:
            return False
    return bool(points)


def hinge_relief(document, joint, solids, points, tolerance=TOLERANCE_MM):
    """Require matching real axes and every intersection vertex within a finite local band."""
    boundary = document.boundaries[joint.boundary_roles[0]]
    parent, child = (solids[role] for role in joint.region_roles)
    h = parent['thickness_mm']
    z = manufacturing.profile(document, joint)['effective_axis_offset_mm']
    endpoints = [folding.point(parent['matrix'], (*p, z)) for p in (boundary.start_mm, boundary.end_mm)]
    child_endpoints = [folding.point(child['matrix'], (*p, z))
                       for p in (boundary.start_mm, boundary.end_mm)]
    if any(math.dist(a, b) > tolerance for a, b in zip(endpoints, child_endpoints)):
        return None
    check = _native.inside_hinge_band if _native is not None else _hinge_band_reference
    if not check(points, *endpoints, h, tolerance):
        return None
    return {'joint': joint.role, 'axis_start_mm': endpoints[0], 'axis_end_mm': endpoints[1],
            'radius_mm': h, 'axis_offset_mm': z, 'calibration': 'UNCALIBRATED', 'kind': 'LOCAL_CREASE_MODEL_RELIEF'}


def allowlist(document):
    """The frozen variant's five scoped permissions; not a general pair-exclusion switch."""
    glue = document.joints['GLUE_MAIN']
    rules = [{'id': 'GLUE_MAIN', 'kind': 'GLUE_PATCH', 'source': glue.region_roles[0],
              'target': glue.region_roles[1], 'source_side': glue.surface_sides[0],
              'target_side': glue.surface_sides[1], 'layer_side': glue.metadata['target_side'],
              'scope': 'GLUE_FLAP translated by X_END on LEFT'}]
    for end in ('TOP', 'BOTTOM'):
        for side in ('LEFT', 'RIGHT'):
            role = 'TUCK_'+end
            rules.append({'id': role+'_DUST_'+side, 'kind': 'INSERT_EDGE', 'source': role,
                          'target': 'DUST_'+end+'_'+side, 'source_side': 'OUTER', 'target_side': 'INNER',
                          'layer_side': document.regions[role].metadata['target_side'],
                          'scope': 'BACK-adjacent dust edge band, one caliper wide'})
    return rules


def _contains(vertices, p, tolerance=TOLERANCE_MM):
    values = []
    for a, b in zip(vertices, vertices[1:]+vertices[:1]):
        length = math.dist(a, b)
        if length:
            values.append(((b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]))/length)
    return all(x >= -tolerance for x in values) or all(x <= tolerance for x in values)


def permitted(document, rule, solids, points, tolerance=TOLERANCE_MM):
    """Every intersection point must stay inside the intended contact patch and face side."""
    if (not points or rule['layer_side'] != 'INNER' or rule['source_side'] != 'OUTER' or
            rule['target_side'] != 'INNER'):
        return False
    source, target = (solids[rule[key]] for key in ('source', 'target'))
    source_outer = folding.direction(source['matrix'], (0., 0., -1.))
    target_inner = folding.direction(target['matrix'], (0., 0., 1.))
    local_source = [folding.inverse_point(source['matrix'], p) for p in points]
    local_target = [folding.inverse_point(target['matrix'], p) for p in points]
    source_polygon = polygon(document, rule['source'])
    if not all(_contains(source_polygon, p[:2], tolerance) for p in local_source):
        return False
    h = source['thickness_mm']
    target_inner_origin = folding.point(target['matrix'], (*polygon(document, rule['target'])[0], h))
    if dot(sub(source['center'], target_inner_origin), target_inner) < -h-tolerance:
        return False
    if rule['kind'] == 'GLUE_PATCH':
        shift = document.parameters['X_END'].value
        patch = [(p[0]+shift, p[1]) for p in source_polygon]
        return dot(source_outer, target_inner) < -.9 and all(
            _contains(patch, p[:2], tolerance) for p in local_target)
    # Insertion crosses a dust edge; it is not permission to penetrate the whole dust face.
    back_inner = folding.direction(solids['BACK']['matrix'], (0., 0., 1.))
    if dot(source_outer, back_inner) > -.9 or abs(dot(source_outer, target_inner)) > .25:
        return False
    target_polygon = polygon(document, rule['target'])
    side = rule['target'].rsplit('_', 1)[1]
    edge = document.parameters['X_LEFT' if side == 'LEFT' else 'X_BACK'].value
    return all(_contains(target_polygon, p[:2], tolerance) and abs(p[0]-edge) <= h+tolerance
               for p in local_target)


def collisions(document, solids, tolerance=TOLERANCE_MM):
    hinges = {frozenset(j.region_roles): j for j in document.joints.values() if j.kind == 'HINGE'}
    rules = allowlist(document)
    permissions = {frozenset((r['source'], r['target'])): r for r in rules}
    result = {'method': 'CONVEX_PRISM_SAT', 'scope': 'CURRENT_POSE', 'tolerance_mm': tolerance,
              'backend': backend(), 'hinge_pairs_excluded': [], 'allowlist': rules, 'checked_pairs': 0,
              'collisions': [], 'allowed_overlaps': [], 'crease_model_overlaps': [], 'touching': []}
    roles = sorted(solids)
    native_contacts = {(roles[i], roles[j]): overlap for i, j, overlap in
                       _native.contacts([solids[role] for role in roles], tolerance)} if _native is not None else {}
    for left, right in combinations(roles, 2):
        pair = frozenset((left, right))
        result['checked_pairs'] += 1
        a, b = solids[left], solids[right]
        overlap = native_contacts.get((left, right)) if _native is not None else intersection(a, b, tolerance)
        if overlap is None:
            continue
        item = {'regions': [left, right], 'depth_mm': overlap['depth_mm']}
        if overlap['kind'] == 'TOUCHING':
            result['touching'].append(item)
            continue
        points = overlap['points'] if _native is not None else intersection_points(a, b, tolerance)
        item['location_mm'] = center(points) if points else center((a['center'], b['center']))
        relief = hinge_relief(document, hinges[pair], solids, points, tolerance) if pair in hinges else None
        if relief:
            item.update(assembly.classify(document, item, local_crease=True), relief=relief)
            result['crease_model_overlaps'].append(item)
            continue
        item.update(assembly.classify(document, item))
        rule = permissions.get(pair)
        if rule is not None and permitted(document, rule, solids, points, tolerance):
            item['rule'] = rule['id']
            item['layer_side'] = rule['layer_side']
            result['allowed_overlaps'].append(item)
        else:
            item['reason'] = ('OUTSIDE_LOCAL_CREASE_BAND_OR_AXIS' if pair in hinges else
                              'OUTSIDE_ALLOWED_PATCH_OR_SIDE' if rule else 'NO_OVERLAP_PERMISSION')
            result['collisions'].append(item)
    result['non_exempt_passed'] = not result['collisions']
    result['physical_penetration_pairs'] = sum(len(result[key]) for key in
                                               ('collisions', 'allowed_overlaps', 'crease_model_overlaps'))
    result['passed'] = result['physical_penetration_pairs'] == 0
    result['manufacturing_validated'] = False
    groups = {}
    for key in ('collisions', 'allowed_overlaps', 'crease_model_overlaps'):
        for item in result[key]:
            group = groups.setdefault(item['category'], {'label': item['category_label'],
                                      'collisions': 0, 'allowed_overlaps': 0, 'crease_model_overlaps': 0})
            group[key] += 1
    result['diagnosis_groups'] = groups
    result['diagnosis_complete'] = 'UNCLASSIFIED' not in groups
    return result


def evaluate(document, t):
    from . import compensation
    if compensation.selected(document):
        from . import finite_crease
        return finite_crease.evaluate(document, t)
    h = caliper(document)
    matrices = transforms(document, t)
    solids = {role: prism(role, polygon(document, role), matrices[role], h) for role in sorted(document.regions)}
    report = collisions(document, solids)
    report['assembly'] = assembly.evaluate(document, solids, report)
    report['manufacturing'] = {'material': manufacturing.material(document),
                               'creases': manufacturing.profiles(document)}
    report['readiness'] = manufacturing.readiness(document, report, t)
    report['fold_backend'] = ('CPP_KINEMATICS_V1' if folding._native is not None and
                              hasattr(folding._native, 'fold_tree') else 'PYTHON_REFERENCE')
    closure = folding.closure(document, matrices, thickness_mm=h)
    diagnostics = [Diagnostic('PANEL_PENETRATION', 'WARNING',
                              '{} / {}：穿透深度 {:.6g} mm'.format(*item['regions'], item['depth_mm']),
                              tuple(item['regions']), item['location_mm'], 'THICKNESS_PREVIEW')
                   for item in report['collisions']]
    diagnostics.append(Diagnostic('THICKNESS_PREVIEW_UNCALIBRATED', 'WARNING',
                                  '刚片纸厚预览；按各铰链工艺取轴；补偿系数仍为 0，未求解压痕与层间让位',
                                  source='THICKNESS_PREVIEW'))
    if report['allowed_overlaps']:
        diagnostics.append(Diagnostic('DESIGN_OVERLAP_IS_PENETRATION', 'WARNING',
                                      '设计叠合范围内仍有实体穿透；允许关系不代表装配净空通过',
                                      source='THICKNESS_PREVIEW'))
    return {'transforms': matrices, 'closure': closure, 'solids': solids, 'collision': report,
            'thickness_mm': h, 'diagnostics': diagnostics}
