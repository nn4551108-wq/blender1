# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Versioned TPMS definitions, material components and their user interface."""

import json
import math
import uuid
from itertools import product

import bpy
from bpy.props import (BoolProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty,
                       IntVectorProperty, StringProperty)
from bpy.types import Operator, Panel

from . import math_visualization as math_vis


SCHEMA_VERSION = 2
PRESET_EXPRESSIONS = {
    'GYROID': 'sin(x)*cos(y)+sin(y)*cos(z)+sin(z)*cos(x)',
    'SCHWARZ_P': 'cos(x)+cos(y)+cos(z)',
    'SCHWARZ_D': ('sin(x)*sin(y)*sin(z)+sin(x)*cos(y)*cos(z)+'
                  'cos(x)*sin(y)*cos(z)+cos(x)*cos(y)*sin(z)'),
    'LIDINOID': ('0.5*(sin(2*x)*cos(y)*sin(z)+sin(2*y)*cos(z)*sin(x)+sin(2*z)*cos(x)*sin(y))'
                 '-0.5*(cos(2*x)*cos(2*y)+cos(2*y)*cos(2*z)+cos(2*z)*cos(2*x))+0.15'),
    'NEOVIUS': '3*(cos(x)+cos(y)+cos(z))+4*cos(x)*cos(y)*cos(z)',
    'SPLIT_P': ('1.1*(sin(2*x)*sin(y)*cos(z)+sin(2*y)*sin(z)*cos(x)+sin(2*z)*sin(x)*cos(y))'
                '-0.2*(cos(2*x)*cos(2*y)+cos(2*y)*cos(2*z)+cos(2*z)*cos(2*x))'
                '-0.4*(cos(2*x)+cos(2*y)+cos(2*z))'),
}
math_vis.register_builtin_expressions(PRESET_EXPRESSIONS.values())


def recommended_wall_mm(preset, cell_mm):
    """Initial physical wall, scaled to the smallest cell; never changes saved input.

    High-frequency nodal families have much narrower channels. A common 0.6 mm
    wall in a 2 mm cell closes both Lidinoid and Split P almost completely.
    These are starting values, not certified manufacturing limits.
    """
    ratio = {'SCHWARZ_D': .15, 'DIAMOND': .15, 'LIDINOID': .08,
             'NEOVIUS': .15, 'SPLIT_P': .10}.get(preset, .30)
    return float(cell_mm) * ratio

PRESET_ITEMS = (
    ('GYROID', "Gyroid", "三角函数近似的 Gyroid 中面"),
    ('SCHWARZ_P', "Schwarz P", "三角函数近似的 Schwarz P 中面"),
    ('SCHWARZ_D', "Schwarz D", "三角函数近似的 Schwarz D 中面"),
    ('LIDINOID', 'Lidinoid', 'Nodal approximation v1; 2*pi period'),
    ('NEOVIUS', 'Neovius', 'Nodal approximation v1; 2*pi period'),
    ('SPLIT_P', 'Split P', 'Nodal approximation v1; 2*pi period'),
    ('CUSTOM', "自定义场", "在单胞角坐标 x/y/z 中输入 F；不自动认证周期或极小性"),
)
_V1_FIELDS = frozenset({
    'schema_version', 'definition_id', 'preset', 'expression', 'parameters',
    'cell_size', 'cell_count', 'phase', 'level', 'samples_per_cell',
})
MATERIAL_ITEMS = (
    ('MIDSURFACE', '中面', '开放中面，没有材料厚度'),
    ('NEGATIVE', '负侧迷宫', 'F-c <= 0 的有界材料'),
    ('POSITIVE', '正侧迷宫', 'F-c >= 0 的有界材料'),
    ('FIELD_BAND', '无量纲场带', 'abs(F-c) <= b；b 不是长度壁厚'),
    ('DISTANCE_BAND', '物理薄壁', 'OpenVDB 重建距离的长度带'),
)
_EXTRA_DEFAULTS = {
    'material_mode': 'MIDSURFACE', 'band_width': 0.35, 'wall_thickness': 0.5,
    'level_gradient': [0.0]*3, 'band_gradient': [0.0]*3, 'thickness_gradient': [0.0]*3,
    'host_mode': 'NONE', 'shell_thickness': 0.0, 'connection_overlap': 0.1,
    'attachment_thickness': 0.5, 'twist_rate': 0.0,
    'mapping_mode': 'NONE', 'mapping_radius': 4.0, 'mapping_minor_radius': 1.0,
}
_DEFINITION_FIELDS = _V1_FIELDS | _EXTRA_DEFAULTS.keys()


def _serialize(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _finite_number(value, label, *, minimum=None, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise math_vis.MathPlotError(f"{label} 必须是有限实数")
    try:
        value = float(value)
    except OverflowError as exc:
        raise math_vis.MathPlotError(f"{label} 超出有效范围") from exc
    if not math.isfinite(value) or (minimum is not None and value < minimum) or \
            (maximum is not None and value > maximum):
        raise math_vis.MathPlotError(f"{label} 超出有效范围")
    return value


def _integer(value, label, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, int) or not minimum <= value <= maximum:
        raise math_vis.MathPlotError(f"{label} 必须是 {minimum} 到 {maximum} 之间的整数")
    return value


def _triple(value, label, validate):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise math_vis.MathPlotError(f"{label} 需要 XYZ 三个值")
    return [validate(item, f"{label} {axis}") for item, axis in zip(value, 'XYZ')]


def new_definition(preset='GYROID', **overrides):
    """Create a definition; tpms_components manages sharing and instance overrides."""
    preset = 'SCHWARZ_D' if preset == 'DIAMOND' else preset
    definition = {
        **_EXTRA_DEFAULTS,
        'schema_version': SCHEMA_VERSION,
        'definition_id': str(uuid.uuid4()),
        'preset': preset,
        'expression': PRESET_EXPRESSIONS['GYROID'],
        'parameters': '',
        'cell_size': [2.0, 2.0, 2.0],
        'cell_count': [1, 1, 1],
        'phase': [0.0, 0.0, 0.0],
        'level': 0.0,
        'samples_per_cell': 16,
    }
    definition.update(overrides)
    return validate_definition(definition)


def validate_definition(definition):
    """Validate without changing the caller's definition or inventing material properties."""
    if not isinstance(definition, dict):
        raise math_vis.MathPlotError("TPMS 定义必须是 JSON 对象")
    if type(definition.get('schema_version')) is not int or definition['schema_version'] not in {1, SCHEMA_VERSION}:
        raise math_vis.MathPlotError("不支持的 TPMS 定义版本")
    if definition['schema_version'] == 1:
        if set(definition) != _V1_FIELDS:
            raise math_vis.MathPlotError('旧 TPMS 定义字段不完整或包含未知字段')
        definition = {**_EXTRA_DEFAULTS, **definition, 'schema_version': SCHEMA_VERSION}
    unknown = set(definition) - _DEFINITION_FIELDS
    missing = _DEFINITION_FIELDS - set(definition)
    if unknown or missing:
        raise math_vis.MathPlotError("TPMS 定义字段不完整或包含未知字段：" +
                                     ', '.join(sorted(unknown | missing)))
    result = dict(definition)
    if result.get('preset') == 'DIAMOND':
        result['preset'] = 'SCHWARZ_D'
    try:
        result['definition_id'] = str(uuid.UUID(definition['definition_id']))
    except (ValueError, TypeError, AttributeError) as exc:
        raise math_vis.MathPlotError("TPMS definition_id 无效") from exc
    if not isinstance(result['preset'], str) or result['preset'] not in {*PRESET_EXPRESSIONS, 'CUSTOM'}:
        raise math_vis.MathPlotError("未知的 TPMS 预设")
    for key in ('expression', 'parameters'):
        if not isinstance(result[key], str):
            raise math_vis.MathPlotError(f"TPMS {key} 必须是文本")
    if len(result['parameters']) > 4096:
        raise math_vis.MathPlotError("TPMS 参数文本过长")
    result['cell_size'] = _triple(
        result['cell_size'], "单胞尺寸", lambda value, label: _finite_number(
            value, label, minimum=1.0e-6, maximum=1.0e6))
    result['cell_count'] = _triple(
        result['cell_count'], "单胞数量", lambda value, label: _integer(value, label, 1, 128))
    result['phase'] = _triple(
        result['phase'], "相位", lambda value, label: _finite_number(
            value, label, minimum=-1.0e6, maximum=1.0e6))
    # Only the presets have an established 2-pi period. Custom formulas may be linear.
    if result['preset'] != 'CUSTOM':
        result['phase'] = [math.remainder(value, math.tau) for value in result['phase']]
    result['level'] = _finite_number(result['level'], "等值 c", minimum=-1.0e12, maximum=1.0e12)
    result['samples_per_cell'] = _integer(result['samples_per_cell'], "每单胞分段", 8, 64)
    for key, choices in (('material_mode', {item[0] for item in MATERIAL_ITEMS}),
                         ('host_mode', {'NONE', 'FILL', 'ATTACH'}),
                         ('mapping_mode', {'NONE', 'CYLINDER', 'TORUS', 'SURFACE'})):
        if not isinstance(result[key], str) or result[key] not in choices:
            raise math_vis.MathPlotError(f'TPMS {key} 无效')
    for key in ('band_width', 'wall_thickness', 'attachment_thickness', 'mapping_radius', 'mapping_minor_radius'):
        result[key] = _finite_number(result[key], key, minimum=1e-6, maximum=1e6)
    for key in ('shell_thickness', 'connection_overlap'):
        result[key] = _finite_number(result[key], key, minimum=0.0, maximum=1e6)
    result['twist_rate'] = _finite_number(result['twist_rate'], 'twist_rate', minimum=-100, maximum=100)
    for key in ('level_gradient', 'band_gradient', 'thickness_gradient'):
        result[key] = _triple(result[key], key, lambda value, label: _finite_number(
            value, label, minimum=-1e6, maximum=1e6))
    if result['band_width'] <= sum(abs(v) for v in result['band_gradient'])/2:
        raise math_vis.MathPlotError('场带宽度渐变不能变为零或负值')
    if result['wall_thickness'] <= sum(abs(v) for v in result['thickness_gradient'])/2:
        raise math_vis.MathPlotError('物理厚度渐变不能变为零或负值')
    if any(size * count > 1.0e6 for size, count in zip(result['cell_size'], result['cell_count'])):
        raise math_vis.MathPlotError("TPMS 总尺寸超过局部坐标范围")
    parameters = math_vis.resolve_parameters(result['parameters'])
    expression = (result['expression'] if result['preset'] == 'CUSTOM' else
                  PRESET_EXPRESSIONS[result['preset']])
    result['expression'] = expression
    math_vis.compile_expression(expression, {'x', 'y', 'z'} | parameters.keys(), field='TPMS F')
    return result


def formula_definition(definition, *, preview=False):
    """Sample in angle coordinates; affine conversion preserves anisotropic cell dimensions."""
    definition = validate_definition(definition)
    per_cell = definition['samples_per_cell']
    final_resolution = [count * per_cell for count in definition['cell_count']]
    if any(count > maximum for count, maximum in zip(final_resolution, (512, 512, 256))):
        raise math_vis.MathPlotError("TPMS 最终轴向分段超过当前上限（X/Y 512，Z 256），参数不会被自动降低")
    if math.prod(count + 1 for count in final_resolution) > math_vis._MAX_IMPLICIT_VOLUME_SAMPLES:
        raise math_vis.MathPlotError(
            "TPMS 最终采样超过当前中面预算；请减少单胞数量或每单胞分段，参数不会被自动降低")
    if preview:
        per_cell = max(4, per_cell // 4)
    result = {
        'schema_version': math_vis.SCHEMA_VERSION,
        'object_id': definition['definition_id'],
        'mode': 'IMPLICIT_SURFACE',
        'expressions': {'F': (definition['expression'] if definition['preset'] == 'CUSTOM' else
                              PRESET_EXPRESSIONS[definition['preset']])},
        'parameters': definition['parameters'],
        'dependencies': [],
        'level': definition['level'],
        'length_scale': 1.0,
        '_preview_sampling': preview,
    }
    for axis, count, phase in zip('uvw', definition['cell_count'], definition['phase']):
        result[f'{axis}_min'] = phase - math.pi * count
        result[f'{axis}_max'] = phase + math.pi * count
        result[f'resolution_{axis}'] = count * per_cell
    return result


def evaluate_field(definition, point, *, with_gradient=False):
    """Evaluate F-c and its gradient in component-local length coordinates."""
    definition = validate_definition(definition)
    point = _triple(point, "查询位置", _finite_number)
    if definition['twist_rate'] or any(definition['level_gradient']):
        from . import tpms_analysis, tpms_geometry
        if with_gradient:
            values, gradient, _ = tpms_analysis.derivatives(definition, [point])
        else:
            values = tpms_geometry.field_values(definition, [point])
        return {'valid': True, 'residual': float(values[0]), 'point': point,
                'field_gradient': dict(zip('xyz', map(float, gradient[0]))) if with_gradient else None,
                'coordinate_space': 'component_local_length'}
    # The field exists outside the cropped component, independently of meshing budgets.
    field_definition = {**definition, 'cell_count': [1, 1, 1], 'samples_per_cell': 8}
    prepared = math_vis._compile_definition(formula_definition(field_definition))
    for axis in 'uvw':
        prepared[f'{axis}_min'], prepared[f'{axis}_max'] = -math_vis._MAX_DOMAIN, math_vis._MAX_DOMAIN
    coordinates = {axis: math.tau * value / size + phase for axis, value, size, phase in
                   zip('xyz', point, definition['cell_size'], definition['phase'])}
    result = math_vis._evaluate_point_prepared(prepared, coordinates, with_derivatives=with_gradient)
    result['point'] = point
    result['coordinate_space'] = 'component_local_length'
    if result.get('field_gradient') is not None:
        result['field_gradient'] = {axis: result['field_gradient'][axis] * math.tau / size
                                    for axis, size in zip('xyz', definition['cell_size'])}
    return result


def _clean_midsurface(geometry, sampling_definition):
    """Weld floating-point copies of lattice crossings before converting length units."""
    tolerance = 64.0 * max(math.ulp(sampling_definition[f'{axis}_{bound}'])
                           for axis in 'uvw' for bound in ('min', 'max'))
    offsets = tuple(product((-1, 0, 1), repeat=3))
    bins, remap, representatives = {}, [], []
    source_vertices = geometry['vertices']
    for index, point in enumerate(source_vertices):
        cell = tuple(math.floor(value / tolerance) for value in point)
        match = None
        for offset in offsets:
            for candidate in bins.get(tuple(a + b for a, b in zip(cell, offset)), ()):
                other = source_vertices[representatives[candidate]]
                if math.dist(point, other) <= tolerance:
                    match = candidate
                    break
            if match is not None:
                break
        if match is None:
            match = len(representatives)
            representatives.append(index)
            bins.setdefault(cell, []).append(match)
        remap.append(match)
    faces, seen = [], set()
    collapsed, duplicates = 0, 0
    for face in geometry['faces']:
        face = tuple(remap[index] for index in face)
        if len(set(face)) < 3:
            collapsed += 1
            continue
        key = tuple(sorted(face))
        if key in seen:
            duplicates += 1
            continue
        seen.add(key)
        faces.append(face)
    used = sorted({index for face in faces for index in face})
    compact = {old: new for new, old in enumerate(used)}
    geometry['faces'] = [tuple(compact[index] for index in face) for face in faces]
    for key in ('vertices', 'vertex_normals', 'field_values'):
        source = geometry[key]
        geometry[key] = [source[representatives[index]] for index in used]
    parent = list(range(len(used)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    edges = {}
    for face in geometry['faces']:
        for index in face[1:]:
            parent[find(index)] = find(face[0])
        for a, b in zip(face, (*face[1:], face[0])):
            key = tuple(sorted((a, b)))
            edges[key] = edges.get(key, 0) + 1
    geometry['face_count'] = len(faces)
    geometry['boundary_edges'] = sum(count == 1 for count in edges.values())
    geometry['connected_components'] = len({find(index) for index in range(len(used))})
    interior_edges = 0
    for edge, count in edges.items():
        if count != 1:
            continue
        on_box = any(all(abs(geometry['vertices'][index][axis] -
                            sampling_definition[f'{name}_{bound}']) <= 2.0 * tolerance
                         for index in edge)
                     for axis, name in enumerate('uvw') for bound in ('min', 'max'))
        interior_edges += not on_box
    geometry['tpms_cleanup'] = {
        'weld_tolerance_cell_angles': tolerance,
        'merged_vertices': len(source_vertices) - len(representatives),
        'collapsed_faces_removed': collapsed,
        'duplicate_faces_removed': duplicates,
        'nonmanifold_edges': sum(count > 2 for count in edges.values()),
        'interior_boundary_edges': interior_edges,
    }
    if not faces:
        raise math_vis.MathPlotError("TPMS 中面清理后没有有效三角面")
    if interior_edges or geometry['tpms_cleanup']['nonmanifold_edges']:
        raise math_vis.MathPlotError("TPMS 中面存在内部裂缝或非流形边；请修改采样或场，原几何保留")


def _legacy_midsurface(definition):
    return (definition['material_mode'] == 'MIDSURFACE' and
            definition['host_mode'] == 'NONE' and definition['mapping_mode'] == 'NONE' and
            not definition['twist_rate'] and not any(definition['level_gradient']) and
            math.prod(n*definition['samples_per_cell']+1 for n in definition['cell_count']) <=
            math_vis._MAX_IMPLICIT_VOLUME_SAMPLES)


def build_component_geometry(definition, *, preview=False):
    """Build a nodal midsurface; do not label it a closed material or a distance field."""
    definition = validate_definition(definition)
    if not _legacy_midsurface(definition):
        from . import tpms_geometry as geo
        mesh, report = geo.build_mesh(definition, preview=preview)
        try:
            points, faces = geo.mesh_arrays(mesh)
            return {'kind': 'MESH', 'vertices': points.tolist(), 'faces': faces.tolist(),
                    'face_count': report['face_count'], 'tpms_report': report,
                    'boundary_edges': report['boundary_edges'], 'connected_components': report['connected_components']}
        finally:
            bpy.data.meshes.remove(mesh)
    sampling_definition = formula_definition(definition, preview=preview)
    prepared = math_vis._compile_definition(sampling_definition)
    # These bounded sums have a known order-one scale. Arbitrary custom fields keep
    # exact signs; their scale cannot be inferred from the largest sample value.
    expression = sampling_definition['expressions']['F']
    zero_tolerance = (32.0 * math.ulp(4.0) if expression in PRESET_EXPRESSIONS.values() else 0.0)
    geometry = math_vis._drain_geometry_steps(math_vis._implicit_surface_geometry_steps(
        sampling_definition, prepared, zero_tolerance=zero_tolerance))
    if geometry.get('invalid_samples'):
        raise math_vis.MathPlotError("TPMS 场在采样域内存在未定义值，原几何保留")
    if geometry.get('budget_hit') or geometry.get('unresolved_cells'):
        raise math_vis.MathPlotError("TPMS 中面计算达到预算，保留原几何；请减少采样或单胞数量")
    if geometry.get('singular_samples'):
        raise math_vis.MathPlotError("TPMS 采样梯度奇异或场尺度过小；请修改场或等值，原几何保留")
    _clean_midsurface(geometry, sampling_definition)
    sizes, phases = definition['cell_size'], definition['phase']
    geometry['vertices'] = [tuple((value - phase) * size / math.tau
                                  for value, phase, size in zip(point, phases, sizes))
                            for point in geometry['vertices']]
    normals = []
    for normal in geometry['vertex_normals']:
        transformed = tuple(value / size for value, size in zip(normal, sizes))
        length = math.sqrt(sum(value * value for value in transformed))
        normals.append(tuple(value / length for value in transformed) if length else (0.0, 0.0, 0.0))
    geometry['vertex_normals'] = normals
    geometry['tpms_report'] = {
        'representation': 'MIDSURFACE_MESH',
        'quality': 'PREVIEW' if preview else 'FINAL',
        'coordinate_space': 'component_local_length',
        'formula_coordinates': 'cell_angles_radians',
        'surface_model': ('CUSTOM_FIELD_NOT_CERTIFIED' if definition['preset'] == 'CUSTOM' else
                          'TRIGONOMETRIC_NODAL_APPROXIMATION'),
        'periodicity': 'NOT_VERIFIED' if definition['preset'] == 'CUSTOM' else 'ANALYTIC_2PI_AXES',
        'material_volume_defined': False,
        'physical_thickness_defined': False,
        'closed_solid_validated': False,
        'face_count': geometry['face_count'],
        'boundary_edges': geometry['boundary_edges'],
        'cleanup': geometry['tpms_cleanup'],
        'lattice_zero_tolerance_dimensionless': zero_tolerance,
        'connected_components': geometry['connected_components'],
        'invalid_samples': geometry['invalid_samples'],
        'evaluations': geometry['evaluations'],
        'field_residual_estimate': geometry['max_field_residual'],
        'error_estimate_kind': 'SAMPLED_DIMENSIONLESS_FIELD_RESIDUAL',
        'position_error_certified': False,
        'sampling_resolution': [sampling_definition[f'resolution_{axis}'] for axis in 'uvw'],
    }
    return geometry


def _is_component(obj):
    return bool(obj and obj.type == 'MESH' and 'tpms_definition' in obj)


def read_definition(obj):
    if not _is_component(obj):
        raise math_vis.MathPlotError("当前对象没有 TPMS 定义")
    try:
        from . import tpms_components
        return tpms_components.effective_definition(obj)
    except (ValueError, TypeError, KeyError) as exc:
        raise math_vis.MathPlotError(f"无法读取 TPMS 定义：{exc}") from exc


def compute_result(context, definition, obj=None, *, preview=False):
    """Stage an owned result without changing the component or its definition."""
    definition = validate_definition(definition)
    if obj is not None and (not _is_component(obj) or not obj.is_editable):
        raise math_vis.MathPlotError("需要可编辑的 TPMS 网格对象")
    if obj is not None and definition['definition_id'] != read_definition(obj)['definition_id']:
        raise math_vis.MathPlotError("TPMS 编辑不能替换已有定义身份")
    if obj is not None and obj.get('tpms_result_signature'):
        from . import tpms_components
        if tpms_components.mesh_signature(obj.data) != obj['tpms_result_signature']:
            raise math_vis.MathPlotError('生成器网格已被手工修改；请先建立编辑副本，原网格保留')
    from . import tpms_geometry as geo
    from . import tpms_hosts
    tpms_hosts.check_component_metric(context, obj, definition)
    if _legacy_midsurface(definition):
        geometry = build_component_geometry(definition, preview=preview)
        report = geometry['tpms_report']
        mesh = math_vis._make_geometry_data('TPMS Surface', {}, geometry)
    else:
        host, mapping = None, None
        try:
            if definition['host_mode'] != 'NONE' or definition['mapping_mode'] != 'NONE':
                host, mapping = tpms_hosts.prepare_sources(context, obj, definition)
            mesh, report = geo.build_mesh(definition, preview=preview, host_mesh=host, mapping=mapping)
            if host is not None:
                source = tpms_hosts.source_for(obj)
                report['host'] = {'source_id': tpms_hosts.identity(source, create=False),
                    'source_type': source.type, 'evaluated_vertices': len(host.vertices),
                    'source_signature': tpms_hosts.signature(source),
                    'source_tessellation_error_certified': False,
                    'clip_error_estimate': report['sampling_position_error_estimate']}
        finally:
            if host is not None and host.users == 0:
                bpy.data.meshes.remove(host)
    return mesh, report


def commit_result(context, definition, mesh, report, obj=None):
    """Atomically publish a staged result, retaining old data for global undo."""
    from . import tpms_components
    definition_text, report_text = _serialize(definition), _serialize(report)
    preview = report['quality'] == 'PREVIEW'
    status = (f"{'预览' if preview else '最终'} · {report['face_count']:,} 三角面 · "
              f"{report['boundary_edges']} 开放边 · {report['representation']}")
    name = obj.name if obj is not None else 'TPMS ' + definition['preset']
    mesh.name = name + ' Result'
    old_data = obj.data if obj is not None else None
    created = obj is None
    property_keys = tuple(key for key in obj.keys() if key.startswith('tpms_')) if obj else ()
    previous_properties = {key: obj[key] for key in property_keys if obj and key in obj}
    previous_source = tpms_components.definition_source(obj) if obj else None
    try:
        if created:
            obj = bpy.data.objects.new(name, mesh)
            context.collection.objects.link(obj)
            obj.location = context.scene.cursor.location
            obj['tpms_instance_id'] = str(uuid.uuid4())
        else:
            for material in old_data.materials:
                mesh.materials.append(material)
            obj.data = mesh
        obj['tpms_definition'] = definition_text
        obj['tpms_report'] = report_text
        obj['tpms_status'] = status
        obj['tpms_revision'] = int(obj.get('tpms_revision', 0)) + 1
        context.view_layer.update()
        tpms_components.committed(obj, definition, report)
        if 'tpms_error' in obj:
            del obj['tpms_error']
    except Exception:
        new_source = obj.get('tpms_definition_ref') if obj else None
        if previous_source is None and new_source is not None:
            bpy.data.objects.remove(new_source, do_unlink=True)
        if created and obj is not None:
            bpy.data.objects.remove(obj, do_unlink=True)
        elif old_data is not None:
            obj.data = old_data
            for key in tuple(key for key in obj.keys() if key.startswith('tpms_')):
                if key in previous_properties:
                    obj[key] = previous_properties[key]
                elif key in obj:
                    del obj[key]
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise
    if created:
        for selected in context.selected_objects:
            selected.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
    context.view_layer.update()
    return obj


def apply_definition(context, definition, obj=None, *, preview=False):
    definition = validate_definition(definition)
    if obj is None:
        definition['definition_id'] = str(uuid.uuid4())
    else:
        from . import tpms_jobs
        tpms_jobs.cancel_job(obj.name)
    mesh, report = compute_result(context, definition, obj, preview=preview)
    return commit_result(context, definition, mesh, report, obj)


def _defer_large_gui_result(context, obj, definition, *, preview=False):
    if (not bpy.app.background and context.window is not None and
            math.prod(n*definition['samples_per_cell']+5 for n in definition['cell_count']) > 500000):
        from . import tpms_jobs
        tpms_jobs.start_job(context, obj, definition, preview=preview)
        return True
    return False


def _record_error(obj, error):
    if _is_component(obj):
        obj['tpms_error'] = _serialize({'message': str(error), 'previous_geometry_retained': True})


def _operator_properties():
    return {
        'preset': EnumProperty(name="TPMS 类型", items=PRESET_ITEMS, default='GYROID'),
        'expression': StringProperty(name="F(x,y,z)", default=PRESET_EXPRESSIONS['GYROID'], maxlen=2048),
        'parameters': StringProperty(name="命名参数", default='', maxlen=4096,
                                     description="用分号分隔，例如 a=1; b=a/2"),
        'cell_size': FloatVectorProperty(name="单胞尺寸", size=3, default=(2.0, 2.0, 2.0),
                                         min=1.0e-6, max=1.0e6, subtype='XYZ', unit='LENGTH'),
        'cell_count': IntVectorProperty(name="单胞数量", size=3, default=(1, 1, 1),
                                        min=1, max=128, subtype='XYZ'),
        'phase': FloatVectorProperty(name="相位", size=3, default=(0.0, 0.0, 0.0),
                                     min=-1.0e6, max=1.0e6, subtype='EULER'),
        'level': FloatProperty(name="等值 c", default=0.0, min=-1.0e12, max=1.0e12),
        'samples_per_cell': IntProperty(name="每单胞分段", default=16, min=8, max=64),
        'material_mode': EnumProperty(name='材料模式', items=MATERIAL_ITEMS, default='MIDSURFACE'),
        'band_width': FloatProperty(name='半场带宽 b（无量纲）', default=.35, min=1e-6, max=1e6),
        'wall_thickness': FloatProperty(name='物理壁厚', default=.5, min=1e-6, max=1e6, unit='LENGTH'),
        'shell_thickness': FloatProperty(name='宿主外壳厚度', default=0, min=0, max=1e6, unit='LENGTH'),
        'connection_overlap': FloatProperty(name='填充连接重叠', default=.1, min=0, max=1e6, unit='LENGTH'),
        'attachment_thickness': FloatProperty(name='开放片贴附厚度', default=.5, min=1e-6, unit='LENGTH'),
        'host_mode': EnumProperty(name='宿主模式', items=(('NONE', '无宿主', ''),
                                  ('FILL', '填充闭合宿主', ''), ('ATTACH', '贴附开放片', '')), default='NONE'),
        'level_gradient': FloatVectorProperty(name='等值渐变 XYZ', size=3),
        'band_gradient': FloatVectorProperty(name='场带宽渐变 XYZ', size=3),
        'thickness_gradient': FloatVectorProperty(name='物理厚度渐变 XYZ', size=3, unit='LENGTH'),
        'twist_rate': FloatProperty(name='连续扭转率（rad/长度）', default=0, min=-100, max=100),
        'mapping_mode': EnumProperty(name='随形映射', items=(('NONE', '无', ''),
            ('CYLINDER', '圆柱弯曲体', ''), ('TORUS', '环面体', ''), ('SURFACE', '原生 NURBS 曲面带', ''))),
        'mapping_radius': FloatProperty(name='主半径', default=4, min=1e-6, unit='LENGTH'),
        'mapping_minor_radius': FloatProperty(name='次半径', default=1, min=1e-6, unit='LENGTH'),
        'advanced': BoolProperty(name='渐变与随形选项', default=False, options={'SKIP_SAVE'}),
    }


def _properties_definition(operator, *, previous=None):
    values = dict(previous) if previous is not None else {}
    for key in sorted(_DEFINITION_FIELDS - {'schema_version', 'definition_id'}):
        if previous is None or operator.properties.is_property_set(key):
            value = getattr(operator, key)
            values[key] = list(value) if key in {'cell_size', 'cell_count', 'phase', 'level_gradient',
                                                 'band_gradient', 'thickness_gradient'} else value
    return new_definition(**values)


def _draw_properties(layout, operator):
    layout.use_property_split = True
    layout.prop(operator, 'preset')
    if operator.preset == 'CUSTOM':
        layout.prop(operator, 'expression')
        layout.prop(operator, 'parameters')
        layout.label(text="公式坐标是单胞角坐标；周期通常为 2π")
    layout.prop(operator, 'cell_size')
    layout.prop(operator, 'cell_count')
    layout.prop(operator, 'phase')
    layout.prop(operator, 'level')
    layout.prop(operator, 'samples_per_cell')
    layout.prop(operator, 'material_mode')
    if operator.material_mode == 'FIELD_BAND':
        layout.prop(operator, 'band_width')
    elif operator.material_mode == 'DISTANCE_BAND':
        layout.prop(operator, 'wall_thickness')
    layout.prop(operator, 'host_mode')
    if operator.host_mode == 'FILL':
        layout.prop(operator, 'shell_thickness')
        layout.prop(operator, 'connection_overlap')
    elif operator.host_mode == 'ATTACH':
        layout.prop(operator, 'attachment_thickness')
    layout.prop(operator, 'advanced', toggle=True)
    if not operator.advanced:
        return
    box = layout.box()
    box.label(text='渐变与随形（局部长度坐标）')
    for key in ('level_gradient', 'band_gradient', 'thickness_gradient', 'twist_rate', 'mapping_mode'):
        box.prop(operator, key)
    if operator.mapping_mode != 'NONE':
        box.prop(operator, 'mapping_radius')
    if operator.mapping_mode == 'TORUS':
        box.prop(operator, 'mapping_minor_radius')
    layout.label(text='中面无材料厚度；场带 b 无量纲；物理壁厚为长度')


class OBJECT_OT_tpms_add(Operator):
    bl_idname = 'object.tpms_add'
    bl_label = "添加 TPMS 组件"
    bl_description = "按单胞尺寸和数量创建可重算的 TPMS 中面或材料组件"
    bl_options = {'REGISTER', 'UNDO'}
    __annotations__ = _operator_properties()

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.collection is not None

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        _draw_properties(self.layout, self)

    def execute(self, context):
        try:
            obj = apply_definition(context, _properties_definition(self))
        except (math_vis.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj['tpms_status'])
        return {'FINISHED'}


class OBJECT_OT_tpms_edit(Operator):
    bl_idname = 'object.tpms_edit'
    bl_label = "编辑 TPMS 参数"
    bl_description = "读取保存的 TPMS 定义，成功计算后替换结果；失败保留上次结果"
    bl_options = {'REGISTER', 'UNDO'}
    __annotations__ = {
        **_operator_properties(),
        'object_name': StringProperty(options={'HIDDEN'}),
        'instance_id': StringProperty(options={'HIDDEN'}),
    }

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and _is_component(context.active_object)

    def invoke(self, context, _event):
        obj = context.active_object
        try:
            definition = read_definition(obj)
            for key in sorted(_DEFINITION_FIELDS - {'schema_version', 'definition_id'}):
                if not self.properties.is_property_set(key):
                    setattr(self, key, definition[key])
        except (math_vis.MathPlotError, ValueError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.object_name, self.instance_id = obj.name, obj.get('tpms_instance_id', '')
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        _draw_properties(self.layout, self)

    def execute(self, context):
        obj = bpy.data.objects.get(self.object_name) if self.object_name else context.active_object
        try:
            if self.instance_id and (obj is None or obj.get('tpms_instance_id') != self.instance_id):
                raise math_vis.MathPlotError("TPMS 对象已删除或替换")
            previous = read_definition(obj)
            definition = _properties_definition(self, previous=previous)
            if _defer_large_gui_result(context, obj, definition):
                self.report({'INFO'}, '大型 TPMS 已转后台计算；面板可取消，旧结果保留至成功')
                return {'FINISHED'}
            apply_definition(context, definition, obj)
            if context.window is not None and not bpy.app.background and not self.options.is_invoke:
                bpy.ops.ed.undo_push(message="Edit TPMS parameters")
        except (math_vis.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            if not self.instance_id or (obj and obj.get('tpms_instance_id') == self.instance_id):
                _record_error(obj, exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj['tpms_status'])
        return {'FINISHED'}


class OBJECT_OT_tpms_rebuild(Operator):
    bl_idname = 'object.tpms_rebuild'
    bl_label = "重算 TPMS"
    bl_description = "按保存的 TPMS 参数计算预览或最终结果，预览不降低保存的最终目标"
    bl_options = {'REGISTER', 'UNDO'}
    quality: EnumProperty(name="质量", items=(('PREVIEW', "预览", "低分辨率中面"),
                                              ('FINAL', "最终", "保存的目标分段")), default='FINAL')

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and _is_component(context.active_object)

    def execute(self, context):
        obj = context.active_object
        try:
            definition = read_definition(obj)
            if _defer_large_gui_result(context, obj, definition, preview=self.quality == 'PREVIEW'):
                self.report({'INFO'}, '大型 TPMS 已转后台计算；面板可取消')
                return {'FINISHED'}
            apply_definition(context, definition, obj, preview=self.quality == 'PREVIEW')
            if context.window is not None and not bpy.app.background:
                bpy.ops.ed.undo_push(message="Rebuild TPMS surface")
        except (math_vis.MathPlotError, RuntimeError, ValueError, TypeError, OverflowError) as exc:
            _record_error(obj, exc)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, obj['tpms_status'])
        return {'FINISHED'}


class VIEW3D_PT_tpms_component(Panel):
    bl_label = "TPMS 组件"
    bl_idname = 'VIEW3D_PT_tpms_component'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        layout = self.layout
        row = layout.row()
        row.operator_context = 'INVOKE_DEFAULT'
        row.operator('object.tpms_add', icon='MESH_ICOSPHERE')
        row.operator('object.tpms_import', text='', icon='IMPORT')
        obj = context.active_object
        if not _is_component(obj):
            if obj and obj.get('tpms_editable_copy'):
                layout.label(text='独立编辑副本 · 来源生成器保留', icon='MESH_DATA')
                layout.operator_menu_enum('object.tpms_topology', 'action', text='拓扑编辑 / 统计')
                layout.operator_menu_enum('object.tpms_export', 'format', text='导出编辑副本')
            return
        try:
            definition = read_definition(obj)
            report = json.loads(obj.get('tpms_report', '{}'))
        except (ValueError, TypeError, KeyError) as exc:
            layout.label(text=str(exc), icon='ERROR')
            return
        layout.label(text=f"{definition['preset']} · {report.get('quality', '?')}")
        layout.label(text=report.get('representation', 'MIDSURFACE_MESH'))
        if report.get('field_band_sampling', {}).get('possibly_underresolved'):
            layout.label(text='场带可能欠采样：请提高最终分段并加密比较', icon='ERROR')
        layout.label(text="单胞 " + ' × '.join(str(value) for value in definition['cell_count']))
        row = layout.row()
        row.operator_context = 'INVOKE_DEFAULT'
        row.operator('object.tpms_edit', icon='PREFERENCES')
        row = layout.row()
        row.operator_context = 'INVOKE_DEFAULT'
        row.operator('object.tpms_chip', icon='GIZMO')
        row = layout.row(align=True)
        row.operator('object.tpms_rebuild', text="预览").quality = 'PREVIEW'
        row.operator('object.tpms_rebuild', text="最终重算").quality = 'FINAL'
        row = layout.row(align=True)
        row.operator('object.tpms_compute', text='后台最终计算').quality = 'FINAL'
        row.operator('object.tpms_compute', text='取消').quality = 'CANCEL'
        layout.operator_menu_enum('object.tpms_component_action', 'action', text='实例 / 资产 / 编辑副本')
        row = layout.row()
        row.operator_context = 'INVOKE_DEFAULT'
        row.operator('object.tpms_bind', text='绑定宿主/随形来源')
        row = layout.row()
        row.operator_context = 'INVOKE_DEFAULT'
        row.operator('object.tpms_calibrate_density', text='标定材料体积分数')
        layout.operator_menu_enum('object.tpms_diagnostics', 'action', text='DG / 厚度 / 断面')
        layout.operator_menu_enum('object.tpms_export', 'format', text='导出组件')
        if 'tpms_auto_update' in obj:
            layout.prop(obj, '["tpms_auto_update"]', text='来源变化自动更新')
        if obj.get('tpms_stale'):
            layout.label(text='来源已变化，需要更新', icon='FILE_REFRESH')
        if obj.get('tpms_job_status'):
            layout.label(text=obj['tpms_job_status'][:45])
        layout.label(text=f"{report.get('face_count', 0):,} 三角面 · "
                          f"{report.get('boundary_edges', 0)} 开放边")
        residual = report.get('field_residual_estimate')
        if residual is not None:
            layout.label(text=f"场残差估计 {residual:.4g}")
        if report.get('material_volume_defined'):
            layout.label(text=f"材料体积 {report.get('signed_volume', 0):.6g}")
        if definition['preset'] == 'CUSTOM':
            layout.label(text="自定义场：周期与极小性未认证")
        else:
            layout.label(text="三角函数近似 · 非精确极小曲面")
        if 'tpms_error' in obj:
            layout.label(text="上次操作失败，保留原结果", icon='ERROR')
            try:
                layout.label(text=json.loads(obj['tpms_error'])['message'][:100])
            except (ValueError, TypeError, KeyError):
                pass


classes = (
    OBJECT_OT_tpms_add,
    OBJECT_OT_tpms_edit,
    OBJECT_OT_tpms_rebuild,
    VIEW3D_PT_tpms_component,
)
