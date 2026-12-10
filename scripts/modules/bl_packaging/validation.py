# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""2D topology checks, with no expression engine or 3D state."""

import math

from .document import Diagnostic
from .templates import CARTON_TEMPLATES, POUCH, hinge_pairs, tuck_target

TOLERANCE_MM = 0.0001


def near(a, b):
    return len(a) == len(b) and all(abs(x-y) <= TOLERANCE_MM for x, y in zip(a, b))


def polygon(document, role):
    """Assemble a region using explicit boundary roles; never infer semantic identity."""
    region = document.regions[role]
    return _ring(document, region.boundary_roles, role)


def cutouts(document, role):
    return [_ring(document, loop, role) for loop in document.regions[role].metadata.get('cutout_loops', ())]


def _ring(document, roles, role):
    remaining = [document.boundaries[key] for key in roles]
    if len(remaining) < 3:
        raise ValueError("Region requires at least three boundaries: " + role)
    first = remaining.pop(0)
    points = [first.start_mm, first.end_mm]
    while remaining:
        choices = [(index, line.end_mm if near(line.start_mm, points[-1]) else line.start_mm)
                   for index, line in enumerate(remaining)
                   if near(line.start_mm, points[-1]) or near(line.end_mm, points[-1])]
        if len(choices) != 1:
            raise ValueError("Disconnected or ambiguous region boundary: " + role)
        index, following = choices[0]
        remaining.pop(index)
        points.append(following)
    if not near(points[0], points[-1]):
        raise ValueError("Region boundary is open: " + role)
    return points[:-1]


def _cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])


def _proper_cross(a, b, c, d):
    return (_cross(a, b, c)*_cross(a, b, d) < -TOLERANCE_MM**2 and
            _cross(c, d, a)*_cross(c, d, b) < -TOLERANCE_MM**2)


def _inside(point, points):
    inside = False
    for index, a in enumerate(points):
        b = points[(index+1) % len(points)]
        if (abs(_cross(a, b, point)) <= TOLERANCE_MM and
                min(a[0], b[0])-TOLERANCE_MM <= point[0] <= max(a[0], b[0])+TOLERANCE_MM and
                min(a[1], b[1])-TOLERANCE_MM <= point[1] <= max(a[1], b[1])+TOLERANCE_MM):
            return True
        if (a[1] > point[1]) != (b[1] > point[1]):
            x = a[0] + (point[1]-a[1])*(b[0]-a[0])/(b[1]-a[1])
            if point[0] < x:
                inside = not inside
    return inside


def validate(document):
    document.check_schema()
    issues = []
    from . import manufacturing
    issues.extend(manufacturing.diagnostics(document))

    def report(code, message, roles=(), severity='ERROR', location=()):
        issues.append(Diagnostic(code, severity, message, tuple(roles), tuple(location)))

    for boundary in document.boundaries.values():
        if math.dist(boundary.start_mm, boundary.end_mm) <= TOLERANCE_MM:
            report('ZERO_LENGTH_BOUNDARY', '边界长度为零', (boundary.role,), location=boundary.start_mm)
    polygons = {}
    for role in document.regions:
        try:
            points = polygon(document, role)
        except ValueError as error:
            report('REGION_NOT_CLOSED', str(error), (role,))
            continue
        polygons[role] = points
        area = sum(_cross((0, 0), point, points[(i+1) % len(points)]) for i, point in enumerate(points)) / 2
        if abs(area) <= TOLERANCE_MM**2:
            report('ZERO_AREA_REGION', '区域面积为零', (role,))
        for i, a in enumerate(points):
            for j in range(i+2, len(points)):
                if i == 0 and j == len(points)-1:
                    continue
                if _proper_cross(a, points[(i+1) % len(points)], points[j], points[(j+1) % len(points)]):
                    report('SELF_INTERSECTION', '区域边界自交', (role,))
    for boundary in document.boundaries.values():
        expected = tuple(region.role for region in document.regions.values()
                         if boundary.role in region.boundary_roles or any(
                             boundary.role in loop for loop in region.metadata.get('cutout_loops', ())))
        if set(boundary.region_roles) != set(expected):
            report('BOUNDARY_ADJACENCY_MISMATCH', '边界与区域引用不一致', (boundary.role,))
        if boundary.kind == 'CREASE' and len(expected) != 2:
            report('CREASE_ADJACENCY', '压线必须连接两个区域', (boundary.role,))
    if document.template_id in CARTON_TEMPLATES:
        report('UNCALIBRATED_CALIPER', '纸厚补偿未经校准；CALIPER_COEFF 固定为 0', severity='WARNING')
        if document.parameters['CALIPER_COEFF'].value != 0:
            report('CALIBRATION_REQUIRED', '缺少校准数据，不能使用非零纸厚补偿系数')
        topology = {'HINGE_'+key: value for key, value in hinge_pairs(document.template_id).items()}
        if {key for key, joint in document.joints.items() if joint.kind == 'HINGE'} != set(topology):
            report('HINGE_VARIANT_TOPOLOGY', '铰链集合与冻结盒型不一致')
        for joint in document.joints.values():
            if joint.kind == 'HINGE':
                if tuple(joint.region_roles) != topology.get(joint.role):
                    report('HINGE_VARIANT_TOPOLOGY', '铰链父子区域与冻结盒型不一致', (joint.role,))
                meta = joint.metadata
                if any(key in meta for key in ('fold_side', 'target_angle', 'order')):
                    child = joint.region_roles[1]
                    order = (1 if child in {'RIGHT', 'BACK', 'LEFT', 'GLUE_FLAP'} else
                             2 if child.startswith('DUST_') else 3)
                    angle = meta.get('target_angle')
                    if (meta.get('fold_side') != 'INNER' or type(meta.get('order')) is not int or
                            meta.get('order') != order or isinstance(angle, bool) or
                            not isinstance(angle, (int, float)) or not math.isfinite(angle) or
                            abs(angle-math.pi/2) > 1e-10):
                        report('FOLD_METADATA_INVALID', '冻结变体要求内折 90° 和约定的三组顺序', (joint.role,))
                if len(joint.boundary_roles) != 1:
                    report('HINGE_BOUNDARY', '铰链需要一条压线', (joint.role,))
                else:
                    boundary = document.boundaries[joint.boundary_roles[0]]
                    if boundary.kind != 'CREASE' or set(boundary.region_roles) != set(joint.region_roles):
                        report('HINGE_ADJACENCY', '铰链与压线相邻区域不匹配', (joint.role,))
        glue = document.joints.get('GLUE_MAIN')
        if glue is None or glue.region_roles != ('GLUE_FLAP', 'LEFT') or glue.surface_sides != ('OUTER', 'INNER'):
            report('GLUE_SIDE', '糊口必须贴在左侧壁内侧', ('GLUE_MAIN',))
        for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
            region = document.regions.get(role)
            if (region is None or region.metadata.get('closure_target') != tuck_target(document.template_id, role) or
                    region.metadata.get('target_side') != 'INNER'):
                report('TUCK_VARIANT_TARGET', '插舌闭合目标与冻结盒型不一致', (role,))
    elif document.template_id == POUCH:
        _validate_seals(document, polygons, report)
    else:
        from . import connections, softbag, structures, tube
        if connections.selected(document):
            connections.validate(document, report)
        elif tube.selected(document):
            tube.validate(document, report)
        elif softbag.selected(document):
            softbag.validate(document, report)
        elif structures.selected(document):
            structures.validate(document, report)
        else:
            report('UNKNOWN_TEMPLATE', '未支持的冻结模板')
    from . import easy_open
    issues.extend(easy_open.validate(document))
    from . import softbag
    if softbag.is_film(document):
        try:
            softbag.configuration(document)
        except (ValueError, TypeError) as error:
            report('SOFTBAG_CONDITION_INVALID', str(error))
    return issues


def _intersection(a, b):
    rect = (max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3]))
    return rect if rect[2]-rect[0] > TOLERANCE_MM and rect[3]-rect[1] > TOLERANCE_MM else None


def _validate_seals(document, polygons, report):
    values = {name: item.value for name, item in document.parameters.items()}
    width, height, seal = (values[name] for name in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))
    expected = {
        'SEAL_LEFT': (0, 0, seal, height),
        'SEAL_RIGHT': (width-seal, 0, width, height),
        'SEAL_BOTTOM': (0, 0, width, seal),
    }
    from . import roll_top
    if set(document.joints) != set(expected) | ({roll_top.ROLE} if roll_top.selected(document) else set()):
        report('SEAL_TOPOLOGY', '三边封要求且仅要求左、右、底三条封合关系')
    for role, target in expected.items():
        joint = document.joints.get(role)
        if joint is None:
            continue
        if joint.kind != 'HEAT_SEAL' or joint.region_roles != ('FRONT', 'BACK'):
            report('SEAL_PAIR', '封合必须配对前后两张膜片', (role,))
        if joint.surface_sides != ('INNER', 'INNER'):
            report('SEAL_WRONG_SIDE', '必须内表面对内表面封合', (role,))
        if len(joint.areas_mm) != 2:
            report('SEAL_PAIR', '封合需要两个配对区域', (role,))
            continue
        if not near(joint.areas_mm[0], joint.areas_mm[1]):
            report('SEAL_PAIR_MISALIGNED', '前后膜的封合区域错位', (role,))
        for index, rect in enumerate(joint.areas_mm):
            if not near(rect, target):
                report('SEAL_GEOMETRY_MISMATCH', '封合区与声明的封宽和位置不一致', (role,))
            if rect[0] >= rect[2] or rect[1] >= rect[3]:
                report('SEAL_ZERO_AREA', '封合区域没有正面积', (role,))
            region_role = ('FRONT', 'BACK')[index]
            points = polygons.get(region_role, [])
            if len(points) != 4:
                report('SEAL_MEMBRANE_SHAPE', '本变体需要矩形参考膜片', (role, region_role))
                continue
            bounds = (min(p[0] for p in points), min(p[1] for p in points),
                      max(p[0] for p in points), max(p[1] for p in points))
            if (rect[0] < bounds[0]-TOLERANCE_MM or rect[1] < bounds[1]-TOLERANCE_MM or
                    rect[2] > bounds[2]+TOLERANCE_MM or rect[3] > bounds[3]+TOLERANCE_MM or
                    not all(_inside(point, points) for point in (
                        (rect[0], rect[1]), (rect[2], rect[1]), (rect[2], rect[3]), (rect[0], rect[3])))):
                report('SEAL_OUTSIDE_MEMBRANE', '封合区超出参考膜片', (role, region_role))
    for side in range(2):
        for a, b in (('SEAL_LEFT', 'SEAL_BOTTOM'), ('SEAL_RIGHT', 'SEAL_BOTTOM'), ('SEAL_LEFT', 'SEAL_RIGHT')):
            if a not in document.joints or b not in document.joints:
                continue
            aj, bj = document.joints[a], document.joints[b]
            if len(aj.areas_mm) != 2 or len(bj.areas_mm) != 2:
                continue
            overlap = _intersection(aj.areas_mm[side], bj.areas_mm[side])
            wanted = _intersection(expected[a], expected[b])
            if overlap is None and wanted is None:
                continue
            if overlap is not None and wanted is not None and near(overlap, wanted):
                report('DESIGNED_SEAL_OVERLAP', '角部侧封与底封为设计重叠焊区', (a, b, ('FRONT', 'BACK')[side]),
                       severity='INFO',
                       location=((overlap[0]+overlap[2])/2, (overlap[1]+overlap[3])/2))
            else:
                report('SEAL_OVERLAP_MISALIGNED', '封合区重叠位置或大小不符合角部设计',
                       (a, b, ('FRONT', 'BACK')[side]))
