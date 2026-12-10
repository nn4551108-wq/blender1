# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Evaluated host snapshots, dependency identities and sampled volume mappings."""

import hashlib
import json
import math
import uuid

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

from . import math_visualization as mv
from . import tpms_geometry as geo


def identity(obj, *, create=True):
    if not obj.get('tpms_source_id') and create:
        obj['tpms_source_id'] = str(uuid.uuid4())
    return str(obj.get('tpms_source_id', ''))


def source_for(obj, key='tpms_host'):
    source = obj.get(key) if obj else None
    expected = obj.get(key+'_id', '') if obj else ''
    if source is None or (expected and identity(source, create=False) != expected):
        raise mv.MathPlotError('TPMS 来源已删除、缺失或身份改变，请重新绑定')
    return source


def check_dependency(component, source):
    visited = set()

    def visit(obj):
        if obj == component:
            raise mv.MathPlotError('TPMS 宿主/映射依赖形成循环')
        pointer = obj.as_pointer()
        if pointer in visited:
            return
        visited.add(pointer)
        for key in ('tpms_host', 'tpms_mapping'):
            if obj.get(key) is not None:
                visit(obj[key])
    visit(source)


def signature(obj):
    if obj is None:
        return ''
    digest = hashlib.sha256()
    digest.update(str(obj.type).encode())
    digest.update(np.asarray(obj.matrix_world, dtype=np.float64).tobytes())
    if obj.type in {'MESH', 'SURFACE'}:
        depsgraph = bpy.context.evaluated_depsgraph_get()
        evaluated = obj.evaluated_get(depsgraph)
        evaluated_mesh = evaluated.to_mesh()
        try:
            points, faces = geo.mesh_arrays(evaluated_mesh)
        finally:
            evaluated.to_mesh_clear()
        digest.update(points.tobytes())
        digest.update(faces.tobytes())
    if obj.type == 'SURFACE':
        for spline in obj.data.splines:
            digest.update(np.asarray([point.co[:] for point in spline.points], dtype=np.float64).tobytes())
            digest.update(str((spline.order_u, spline.order_v, spline.point_count_u, spline.point_count_v,
                               spline.use_cyclic_u, spline.use_cyclic_v, spline.use_endpoint_u,
                               spline.use_endpoint_v, obj.data.resolution_u, obj.data.resolution_v)).encode())
    for modifier in obj.modifiers:
        digest.update(str((modifier.type, modifier.show_viewport)).encode())
    return digest.hexdigest()


def evaluated_snapshot(context, source, matrix):
    if source.type not in {'MESH', 'SURFACE'}:
        raise mv.MathPlotError('TPMS 宿主需要网格或原生 NURBS 曲面')
    depsgraph = context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(source.evaluated_get(depsgraph), depsgraph=depsgraph)
    mesh.transform(matrix @ source.matrix_world)
    mesh.update()
    if not mesh.polygons:
        bpy.data.meshes.remove(mesh)
        raise mv.MathPlotError('TPMS 宿主没有可评估面')
    bm = bmesh.new()
    bm.from_mesh(mesh)
    scale = max((vert.co.length for vert in bm.verts), default=1.0)
    # NURBS seam evaluation may duplicate exactly coincident endpoint vertices.
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=max(1e-10, scale*1e-7))
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    return mesh


def check_component_metric(context, obj, definition):
    matrix = obj.matrix_world if obj else Matrix.Translation(context.scene.cursor.location)
    if definition['material_mode'] == 'DISTANCE_BAND' or definition['host_mode'] != 'NONE':
        metric = np.asarray(matrix.to_3x3(), dtype=float)
        if not np.allclose(metric.T@metric, np.eye(3), atol=1e-5) or np.linalg.det(metric) <= 0:
            raise mv.MathPlotError('物理壁厚/宿主填充需要先应用组件缩放及镜像，原结果保留')


def prepare_sources(context, obj, definition):
    check_component_metric(context, obj, definition)
    matrix = obj.matrix_world if obj else Matrix.Translation(context.scene.cursor.location)
    host, mapping = None, None
    try:
        if definition['host_mode'] != 'NONE':
            source = source_for(obj)
            check_dependency(obj, source)
            if definition['material_mode'] == 'MIDSURFACE':
                raise mv.MathPlotError('宿主填充需要材料模式，中面不定义材料体')
            host = evaluated_snapshot(context, source, matrix.inverted())
            report = geo.diagnose_mesh(host)
            if report['closed_manifold'] and report['signed_volume'] < 0:
                # Several native NURBS primitives evaluate with inward winding.
                # Reverse only the disposable snapshot, preserving cavity orientation.
                bm = bmesh.new()
                bm.from_mesh(host)
                bmesh.ops.reverse_faces(bm, faces=list(bm.faces))
                bm.to_mesh(host)
                bm.free()
                host.update()
                report = geo.diagnose_mesh(host)
            if report['self_intersections'] or report['orientation_conflicts'] or report['nonmanifold_edges']:
                raise mv.MathPlotError('宿主自交、方向或非流形检查不通过')
            if definition['host_mode'] == 'FILL' and (
                    not report['closed_manifold'] or report['signed_volume'] <= 0):
                raise mv.MathPlotError('填充宿主必须是正向闭合体；开放片请选贴附模式：'+str(report))
            if definition['host_mode'] == 'FILL':
                validate_host_nesting(host)
            if definition['host_mode'] == 'ATTACH' and report['boundary_edges'] == 0:
                raise mv.MathPlotError('贴附模式需要开放片；闭合体请选填充模式')
        if definition['mapping_mode'] != 'NONE':
            mapping = {'mode': definition['mapping_mode']}
            if definition['mapping_mode'] == 'SURFACE':
                source = source_for(obj, 'tpms_mapping')
                check_dependency(obj, source)
                mapping.update(surface_snapshot(context, source, matrix.inverted()))
        return host, mapping
    except Exception:
        if host is not None:
            bpy.data.meshes.remove(host)
        raise


def validate_host_nesting(mesh):
    shells = geo.split_shells(mesh)
    try:
        if len(shells) <= 1:
            return
        trees, points = [], []
        for shell, _volume in shells:
            p, faces = geo.mesh_arrays(shell)
            trees.append(BVHTree.FromPolygons(p.tolist(), faces.tolist(), all_triangles=True))
            points.append(Vector(p[0]))
        scale = max((vertex.co.length for vertex in mesh.vertices), default=1)
        # BVH ray positions use float32. Moving by only one or two ulps can
        # hit the same exit triangle again and flip parity nondeterministically.
        eps = max(1e-9, scale*2e-6)
        direction = Vector((.931, .277, .235)).normalized()
        for index, (_shell, volume) in enumerate(shells):
            depth = 0
            for other, tree in enumerate(trees):
                if other == index:
                    continue
                origin, crossings = points[index].copy(), 0
                for _ in range(1024):
                    hit = tree.ray_cast(origin, direction)
                    if hit[0] is None:
                        break
                    crossings += 1
                    origin = hit[0]+direction*eps
                else:
                    raise mv.MathPlotError('宿主内外射线超过交点预算')
                depth += crossings % 2
            if (volume > 0) != (depth % 2 == 0):
                raise mv.MathPlotError(f'宿主壳方向与内外嵌套不一致（壳 {index}，深度 {depth}，体积 {volume:.6g}），'
                                      '请修复内腔/多分量方向')
    finally:
        for shell, _ in shells:
            bpy.data.meshes.remove(shell)


def surface_snapshot(context, source, matrix, resolution=24):
    if source.type != 'SURFACE' or len(source.data.splines) != 1 or source.data.splines[0].point_count_v < 2:
        raise mv.MathPlotError('曲面随形需要单片原生 NURBS 曲面')
    from . import math_visualization_dg as dg
    transform = matrix @ source.matrix_world
    normal_matrix = transform.to_3x3().inverted().transposed()
    points, normals = [], []
    for i in range(resolution+1):
        row, normal_row = [], []
        for j in range(resolution+1):
            sample = dg.query_surface_dg(source, coordinates=(i/resolution, j/resolution))
            row.append(list(transform @ Vector(sample['point'])))
            normal_row.append(list((normal_matrix @ Vector(sample['normal'])).normalized()))
        points.append(row)
        normals.append(normal_row)
    result = {'surface_points': points, 'surface_normals': normals,
            'surface_resolution': resolution, 'source_signature': signature(source),
            'periodic_u': source.data.splines[0].use_cyclic_u,
            'periodic_v': source.data.splines[0].use_cyclic_v}
    reference_parameters = [(i/8+1/16, j/8+1/16) for i in range(8) for j in range(8)]
    fake = {'cell_size': [2, 2, 2], 'cell_count': [1, 1, 1], 'mapping_radius': 1, 'mapping_minor_radius': 1}
    parameters = np.array([(2*u-1, 2*v-1, 0) for u, v in reference_parameters])
    positions = _map_points(parameters, fake, {**result, 'mode': 'SURFACE'})
    normal_parameters = parameters.copy()
    normal_parameters[:, 2] = 1
    normal_samples = _map_points(normal_parameters, fake, {**result, 'mode': 'SURFACE'})-positions
    position_errors, normal_errors = [], []
    for index, uv in enumerate(reference_parameters):
        exact = dg.query_surface_dg(source, coordinates=uv)
        exact_point = transform@Vector(exact['point'])
        exact_normal = (normal_matrix@Vector(exact['normal'])).normalized()
        position_errors.append(float(np.linalg.norm(positions[index]-np.asarray(exact_point))))
        normal_errors.append(math.degrees(math.acos(float(np.clip(normal_samples[index]@np.asarray(exact_normal), -1, 1)))))
    result['surface_interpolation_position_error_estimate'] = max(position_errors)
    result['surface_interpolation_normal_error_degrees_estimate'] = max(normal_errors)
    result['surface_independent_validation_samples'] = len(reference_parameters)
    return result


def _map_points(points, definition, mapping):
    p = np.asarray(points)+np.asarray(mapping.get('coordinate_offset', [0, 0, 0]))
    mode = mapping['mode']
    half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
    radius, minor = definition['mapping_radius'], definition['mapping_minor_radius']
    if mode == 'CYLINDER':
        theta = p[:, 0]/radius
        return np.column_stack(((radius+p[:, 2])*np.cos(theta),
                                (radius+p[:, 2])*np.sin(theta), p[:, 1]))
    if mode == 'TORUS':
        u, v = p[:, 0]/radius, p[:, 1]/minor
        r = minor+p[:, 2]
        return np.column_stack(((radius+r*np.cos(v))*np.cos(u),
                                (radius+r*np.cos(v))*np.sin(u), r*np.sin(v)))
    uv = p[:, :2]/(half[:2]*2)+.5
    for axis, cyclic in enumerate((mapping.get('periodic_u'), mapping.get('periodic_v'))):
        uv[:, axis] = np.mod(uv[:, axis], 1) if cyclic else uv[:, axis].clip(0, 1)
    n = mapping['surface_resolution']
    cells = np.minimum(np.floor(uv*n).astype(int), n-1)
    fraction = uv*n-cells

    def interpolate(values):
        values = np.asarray(values)
        i, j = cells.T
        a, b = fraction[:, 0, None], fraction[:, 1, None]
        return ((1-a)*(1-b)*values[i, j] + a*(1-b)*values[i+1, j] +
                a*b*values[i+1, j+1] + (1-a)*b*values[i, j+1])
    surface, normal = interpolate(mapping['surface_points']), interpolate(mapping['surface_normals'])
    normal /= np.maximum(np.linalg.norm(normal, axis=1)[:, None], 1e-12)
    return surface+p[:, 2, None]*normal


def mapping_diagnostics(definition, mapping):
    half = np.asarray(mapping.get('domain_half', np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2))
    radius, minor = definition['mapping_radius'], definition['mapping_minor_radius']
    mode = mapping['mode']
    if mode == 'CYLINDER' and (half[2] >= radius or 2*half[0] > math.tau*radius+1e-6):
        raise mv.MathPlotError('圆柱映射半径/范围造成折叠或重复覆盖')
    if mode == 'TORUS' and (half[2] >= minor or radius <= minor+half[2] or
                           2*half[0] > math.tau*radius+1e-6 or 2*half[1] > math.tau*minor+1e-6):
        raise mv.MathPlotError('环面映射造成折叠、奇异或重复覆盖')
    grid = np.array(np.meshgrid(*(np.linspace(-h*.9999, h*.9999, 7) for h in half),
                                 indexing='ij')).reshape(3, -1).T
    eps = min(half)*1e-5
    columns = []
    for axis in range(3):
        delta = np.zeros(3)
        delta[axis] = eps
        columns.append((_map_points(grid+delta, definition, mapping)-
                        _map_points(grid-delta, definition, mapping))/(2*eps))
    jacobian = np.stack(columns, axis=2)
    determinants = np.linalg.det(jacobian)
    singular = np.linalg.svd(jacobian, compute_uv=False)
    # Cylinder parameter orientation is consistently reversed; repair face orientation once.
    orientation = np.sign(np.median(determinants))
    if np.min(determinants*orientation) <= 1e-7 or np.min(singular) <= 1e-5:
        raise mv.MathPlotError('随形映射 Jacobian 翻折或奇异，原结果保留')
    return {'mode': mode, 'jacobian_samples': len(grid), 'min_absolute_determinant': float(abs(determinants).min()),
            'orientation': int(orientation),
            'min_stretch': float(singular.min()), 'max_stretch': float(singular.max()),
            'physical_thickness_after_mapping': 'DEFORMED_BY_RECORDED_METRIC',
            'continuous_injectivity_certified': False, 'minimality_certified': False,
            'method': 'ANALYTIC_VOLUME_MAP' if mode != 'SURFACE' else 'BILINEAR_NATIVE_NURBS_SAMPLES',
            'surface_sample_resolution': mapping.get('surface_resolution'),
            'surface_interpolation_position_error_estimate': mapping.get('surface_interpolation_position_error_estimate'),
            'surface_interpolation_normal_error_degrees_estimate': mapping.get('surface_interpolation_normal_error_degrees_estimate'),
            'surface_independent_validation_samples': mapping.get('surface_independent_validation_samples'),
            'seam_weld_relative_tolerance': 1e-7}


def map_mesh(mesh, definition, mapping):
    report = mapping_diagnostics(definition, mapping)
    points, _ = geo.mesh_arrays(mesh)
    if not len(points):
        return {**report, 'empty': True}
    mesh.vertices.foreach_set('co', _map_points(points, definition, mapping).ravel())
    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        if report['orientation'] < 0:
            bmesh.ops.reverse_faces(bm, faces=list(bm.faces))
        half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
        bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=float(min(half))*1e-7)
        bm.to_mesh(mesh)
    finally:
        bm.free()
    mesh.update()
    return report


def cyclic_axes(definition, mapping):
    half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
    mode = mapping['mode']
    axes = []
    if mode in {'CYLINDER', 'TORUS'} and math.isclose(2*half[0], math.tau*definition['mapping_radius'], rel_tol=1e-7):
        axes.append(0)
    if mode == 'TORUS' and math.isclose(2*half[1], math.tau*definition['mapping_minor_radius'], rel_tol=1e-7):
        axes.append(1)
    if mode == 'SURFACE':
        for axis, key in enumerate(('periodic_u', 'periodic_v')):
            if mapping.get(key):
                samples = np.asarray(mapping['surface_points'])
                normals = np.asarray(mapping['surface_normals'])
                gap = np.max(np.linalg.norm(np.take(samples, 0, axis=axis)-np.take(samples, -1, axis=axis), axis=-1))
                normal_gap = np.max(np.linalg.norm(np.take(normals, 0, axis=axis)-np.take(normals, -1, axis=axis), axis=-1))
                if gap > 1e-6*max(1.0, float(np.max(np.abs(samples)))) or normal_gap > 1e-4:
                    raise mv.MathPlotError('NURBS 周期接缝的位置/法向不连续，不能闭合随形材料')
                axes.append(axis)
    return axes


classes = ()
