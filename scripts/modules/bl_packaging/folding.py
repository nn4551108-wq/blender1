# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Pure zero-thickness evaluation. Flat INNER is +Z; all distances remain mm.

Matrices act on the original global dieline coordinates, not panel-centred copies.
The directed Boundary axis and the child's half-plane determine the rotation sign.
Three equal time windows use smoothstep; GLUE and tuck targets never enter the tree.
"""

from copy import deepcopy
import math

from .document import Diagnostic
from .templates import CARTON_TEMPLATES, tuck_target
from .validation import _inside, polygon, validate

try:
    import _bpy_packaging as _native
except ImportError:
    _native = None


IDENTITY = tuple(tuple(float(i == j) for j in range(4)) for i in range(4))


def multiply(a, b):
    return tuple(tuple(sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def point(matrix, value):
    vector = (*value, 0.0) if len(value) == 2 else value
    return tuple(sum(matrix[i][j]*vector[j] for j in range(3))+matrix[i][3] for i in range(3))


def direction(matrix, value):
    return tuple(sum(matrix[i][j]*value[j] for j in range(3)) for i in range(3))


def inverse_point(matrix, value):
    offset = tuple(value[i]-matrix[i][3] for i in range(3))
    return tuple(sum(matrix[j][i]*offset[j] for j in range(3)) for i in range(3))


def rotation(a, b, angle):
    if angle == 0:
        return IDENTITY
    length = math.dist(a, b)
    if length < 1e-8:
        raise ValueError('FOLD_AXIS_ZERO_LENGTH')
    x, y, z = tuple((b[i]-a[i])/length for i in range(3))
    c, s, v = math.cos(angle), math.sin(angle), 1-math.cos(angle)
    r = ((c+x*x*v, x*y*v-z*s, x*z*v+y*s),
         (y*x*v+z*s, c+y*y*v, y*z*v-x*s),
         (z*x*v-y*s, z*y*v+x*s, c+z*z*v))
    return tuple((*r[i], a[i]-sum(r[i][j]*a[j] for j in range(3))) for i in range(3)) + ((0., 0., 0., 1.),)


def expected_order(child):
    return 1 if child in {'RIGHT', 'BACK', 'LEFT', 'GLUE_FLAP'} else 2 if child.startswith('DUST_') else 3


def prepare(document):
    """Explicit additive migration for old v0.1 files; never changes the input."""
    result = deepcopy(document)
    if result.template_id in CARTON_TEMPLATES:
        for joint in result.joints.values():
            if joint.kind == 'HINGE':
                defaults = {'fold_side': 'INNER', 'target_angle': math.pi/2,
                            'order': expected_order(joint.region_roles[1])}
                for key, value in defaults.items():
                    joint.metadata.setdefault(key, value)
    return result


def tree(document):
    from . import structures
    if structures.selected(document):
        return structures.tree(document)
    if document.template_id not in CARTON_TEMPLATES:
        raise ValueError('FOLD_TEMPLATE_UNSUPPORTED')
    issues = validate(document)
    if any(issue.severity == 'ERROR' for issue in issues):
        raise ValueError('FOLD_STRUCTURE_INVALID')
    hinges = [joint for joint in document.joints.values() if joint.kind == 'HINGE']
    if len(hinges) != 12 or len(document.regions) != 13:
        raise ValueError('FOLD_TREE_SIZE')
    children = set()
    for joint in hinges:
        parent, child = joint.region_roles
        meta = joint.metadata
        if parent == child or child == 'FRONT' or child in children:
            raise ValueError('FOLD_TREE_AMBIGUOUS: '+joint.role)
        children.add(child)
        angle = meta.get('target_angle')
        if (meta.get('fold_side') != 'INNER' or isinstance(angle, bool) or not isinstance(angle, (int, float)) or
                not math.isfinite(angle) or abs(angle-math.pi/2) > 1e-10 or
                type(meta.get('order')) is not int or meta['order'] != expected_order(child)):
            raise ValueError('FOLD_METADATA_INVALID: '+joint.role)
    reached, ordered = {'FRONT'}, []
    pending = list(hinges)
    while pending:
        ready = [joint for joint in pending if joint.region_roles[0] in reached]
        if not ready:
            raise ValueError('FOLD_TREE_DISCONNECTED_OR_CYCLIC')
        for joint in ready:
            ordered.append(joint)
            reached.add(joint.region_roles[1])
            pending.remove(joint)
    if reached != set(document.regions):
        raise ValueError('FOLD_TREE_INCOMPLETE')
    return ordered


def child_side(document, joint):
    boundary = document.boundaries[joint.boundary_roles[0]]
    a, b = boundary.start_mm, boundary.end_mm
    vertices = polygon(document, joint.region_roles[1])
    center = tuple(sum(p[i] for p in vertices)/len(vertices) for i in (0, 1))
    cross = (b[0]-a[0])*(center[1]-a[1])-(b[1]-a[1])*(center[0]-a[0])
    if abs(cross) < 1e-8:
        raise ValueError('FOLD_CHILD_ON_AXIS: '+joint.role)
    return 1 if cross > 0 else -1


def progress(t, order):
    value = max(0.0, min(1.0, 3*t-(order-1)))
    return value*value*(3-2*value)


def transforms(document, t, *, axis_offset_mm=0., axis_offsets_mm=None):
    if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) or not 0 <= t <= 1:
        raise ValueError('FOLD_T_RANGE: expected a finite value in [0, 1]')
    if (isinstance(axis_offset_mm, bool) or not isinstance(axis_offset_mm, (int, float)) or
            not math.isfinite(axis_offset_mm) or axis_offset_mm < 0):
        raise ValueError('FOLD_AXIS_OFFSET_RANGE')
    joints = tree(document)
    if axis_offsets_mm is not None:
        if not isinstance(axis_offsets_mm, dict) or axis_offsets_mm.keys() != {joint.role for joint in joints}:
            raise ValueError('FOLD_AXIS_PROFILE_COVERAGE')
        for value in axis_offsets_mm.values():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError('FOLD_AXIS_OFFSET_RANGE')
    result, steps, roles = {'FRONT': IDENTITY}, [], ['FRONT']
    for joint in joints:
        boundary = document.boundaries[joint.boundary_roles[0]]
        z = axis_offsets_mm[joint.role] if axis_offsets_mm is not None else axis_offset_mm
        a, b = (*boundary.start_mm, z), (*boundary.end_mm, z)
        angle = joint.metadata['target_angle']*child_side(document, joint)*progress(t, joint.metadata['order'])
        parent, child = joint.region_roles
        if _native is not None and hasattr(_native, 'fold_tree'):
            steps.append((roles.index(parent), a, b, angle))
            roles.append(child)
        else:
            result[child] = multiply(result[parent], rotation(a, b, angle))
    if steps:
        matrices = _native.fold_tree(steps)
        return {role: tuple(tuple(row) for row in matrix) for role, matrix in zip(roles, matrices)}
    return result


def closure(document, matrices, *, thickness_mm=0.):
    """Corresponding glue points and finite target polygons, not infinite planes alone."""
    shift = document.parameters['X_END'].value
    glue = polygon(document, 'GLUE_FLAP')
    source_points = [point(matrices['GLUE_FLAP'], p) for p in glue]
    target_points = [point(matrices['LEFT'], (p[0]+shift, p[1], thickness_mm)) for p in glue]
    errors = [math.dist(a, b) for a, b in zip(source_points, target_points)]
    source_normal = direction(matrices['GLUE_FLAP'], (0., 0., -1.))
    target_normal = direction(matrices['LEFT'], (0., 0., 1.))
    result = {'GLUE_MAIN': {'max_distance_mm': max(errors),
                            'opposed_normal_dot': sum(a*b for a, b in zip(source_normal, target_normal))}}
    gaps = [sum((a[i]-b[i])*target_normal[i] for i in range(3))
            for a, b in zip(source_points, target_points)]
    result['GLUE_MAIN'].update(min_signed_inner_gap_mm=min(gaps), max_signed_inner_gap_mm=max(gaps))
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        target = tuck_target(document.template_id, role)
        back = polygon(document, target)
        normal = direction(matrices[target], (0., 0., 1.))
        origin = point(matrices[target], (*back[0], thickness_mm))
        vertices = [point(matrices[role], p) for p in polygon(document, role)]
        gaps = [sum((p[i]-origin[i])*normal[i] for i in range(3)) for p in vertices]
        result[role] = {'max_abs_gap_mm': max(abs(value) for value in gaps),
                        'min_signed_inner_gap_mm': min(gaps), 'max_signed_inner_gap_mm': max(gaps),
                        'target': target,
                        'inside_target': all(_inside(inverse_point(matrices[target], p)[:2], back) for p in vertices)}
    return result


def evaluate(document, t):
    matrices = transforms(document, t)
    report = closure(document, matrices)
    diagnostics = [Diagnostic('GLUE_CLOSURE_DISTANCE', 'INFO',
                              '糊口到左侧内壁对应接触块：{:.6g} mm'.format(report['GLUE_MAIN']['max_distance_mm']),
                              ('GLUE_MAIN', 'GLUE_FLAP', 'LEFT'), source='FOLD_PREVIEW')]
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        value = report[role]
        diagnostics.append(Diagnostic('TUCK_INNER_GAP', 'INFO',
                                      '{} 到 {} 内侧：{:.6g} mm；投影{}'.format(
                                          role, value['target'], value['max_abs_gap_mm'],
                                          '在目标内' if value['inside_target'] else '在目标外'),
                                      (role, value['target']), source='FOLD_PREVIEW'))
    return {'transforms': matrices, 'closure': report, 'diagnostics': diagnostics}
