# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Final physical mesh checks: normal-ray walls and clearance-aware pore graphs."""

from collections import deque
import hashlib
import json
import math
import time
import uuid

import bpy
import numpy as np
from bpy.props import BoolProperty, FloatProperty, FloatVectorProperty, IntProperty
from bpy.types import Operator, Panel
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from . import tpms_components as components, tpms_geometry as geometry
from . import tpms_manufacturing_audit as audit, tpms_manufacturing_mesh as controlled


VERSION = 1
DEFAULTS = {'version': VERSION, 'min_wall_mm': .8, 'min_channel_mm': 1.0, 'grid_mm': .5,
            'sample_budget': 65536, 'grid_cell_budget': 500000, 'seconds_budget': 180.0,
            'memory_budget_mb': 4096, 'require_connection': False, 'inlet_mm': [0.0, 0.0, 0.0],
            'outlet_mm': [0.0, 0.0, 0.0], 'reject_trapped_voids': True}


def options(values=None):
    result = {**DEFAULTS, **(values or {})}
    if result.keys() != DEFAULTS.keys() or type(result['version']) is not int or result['version'] != VERSION:
        raise ValueError('最终壁厚/孔道设置版本或字段无效')
    for key in ('min_wall_mm', 'min_channel_mm', 'grid_mm', 'seconds_budget'):
        value = result[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError(key+' 必须为有限正数')
    for key, low, high in (('sample_budget', 12, 500000), ('grid_cell_budget', 64, 4000000),
                            ('memory_budget_mb', 1, 32768)):
        if type(result[key]) is not int or not low <= result[key] <= high:
            raise ValueError(key+' 超出范围')
    for key in ('require_connection', 'reject_trapped_voids'):
        if type(result[key]) is not bool:
            raise ValueError(key+' 必须为布尔值')
    for key in ('inlet_mm', 'outlet_mm'):
        value = result[key]
        if (not isinstance(value, (list, tuple)) or len(value) != 3 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
            raise ValueError('端口必须是有限世界毫米坐标')
        result[key] = list(value)
    return result


def signature(context, obj, mesh=None, depsgraph=None):
    record = {'geometry': audit.signature(context, obj, mesh, depsgraph),
              'controlled_record': obj.get('tpms_manufacturing_mesh'),
              'controlled_state': controlled.status(context, obj, depsgraph)
                  if 'tpms_manufacturing_mesh' in obj else 'NOT_BOUND'}
    return hashlib.sha256(components.encode(record).encode()).hexdigest()


def prepare(context, obj, settings=None):
    from . import tpms_manufacturing as wall
    if obj is None or obj.type != 'MESH' or obj.mode != 'OBJECT' or not obj.is_editable:
        raise ValueError('请选择最终制造网格；NURBS 请先生成当前制造网格副本')
    settings = options(settings)
    mesh = audit.snapshot(context, obj)
    try:
        identity = obj.get('tpms_final_inspection_id') or str(uuid.uuid4())
        state = controlled.status(context, obj) if 'tpms_manufacturing_mesh' in obj else 'NOT_BOUND'
        error = json.loads(obj['tpms_manufacturing_mesh'])['precision']['position_bound_mm'] if state == 'GEOMETRY_CURRENT' else 0
        prepared = {'kind': 'FINAL_INSPECTION', 'version': VERSION, 'settings': settings,
                    'source_id': identity, 'source_name': obj.name, 'source_type': obj.type,
                    'source_signature': signature(context, obj, mesh), 'units': wall.unit_contract(context),
                    'matrix_world': [list(row) for row in obj.matrix_world], 'upstream_status': state,
                    'mesh_position_error_mm': error, 'prior_report': obj.get('tpms_final_inspection')}
        obj['tpms_final_inspection_id'] = identity
        return mesh, prepared
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise


class Budget:
    def __init__(self, settings):
        self.started = time.monotonic()
        self.settings = settings

    def check(self):
        from . import tpms_jobs
        if time.monotonic()-self.started > self.settings['seconds_budget']:
            raise ValueError('最终检查时间预算耗尽，旧报告保留')
        if tpms_jobs.peak_memory_bytes() > self.settings['memory_budget_mb']*1024**2:
            raise ValueError('最终检查内存预算耗尽，旧报告保留')


def _components(mask, budget):
    shape = mask.shape
    flat = mask.ravel()
    labels = np.zeros(len(flat), dtype=np.int32)
    rows = []
    strides = (shape[1]*shape[2], shape[2], 1)
    for number, seed in enumerate(np.flatnonzero(flat)):
        if number % 4096 == 0:
            budget.check()
        if labels[seed]:
            continue
        identity, count, boundary = len(rows)+1, 0, False
        labels[seed] = identity
        queue = deque([int(seed)])
        while queue:
            i = queue.popleft()
            count += 1
            if count % 4096 == 0:
                budget.check()
            coord = (i//strides[0], (i//strides[1]) % shape[1], i % shape[2])
            for axis in range(3):
                boundary |= coord[axis] in (0, shape[axis]-1)
                for delta in (-1, 1):
                    if not 0 <= coord[axis]+delta < shape[axis]:
                        continue
                    neighbour = i+delta*strides[axis]
                    if flat[neighbour] and labels[neighbour] == 0:
                        labels[neighbour] = identity
                        queue.append(neighbour)
        rows.append({'id': identity, 'cells': count, 'touches_box': bool(boundary)})
    return labels.reshape(shape), rows


def channel_report(tree, points, settings, error_mm, budget):
    step = settings['grid_mm']
    low, high = points.min(axis=0), points.max(axis=0)
    count = np.maximum(1, np.ceil((high-low)/step).astype(int))
    if int(np.prod(count, dtype=np.int64)) > settings['grid_cell_budget']:
        raise ValueError('孔道体素预算不足；请显式调整网格步长或预算')
    spacing = (high-low)/count
    axes = [low[i]+(np.arange(count[i])+.5)*spacing[i] for i in range(3)]
    # Cells exactly partition the material bounds; no route is allowed to
    # escape through an artificial exterior halo and re-enter another opening.
    centres = np.stack(np.meshgrid(*axes, indexing='ij'), axis=-1)
    clearance = np.zeros(tuple(count), dtype=np.float32)
    material = np.zeros(tuple(count), dtype=bool)
    known = np.ones(tuple(count), dtype=bool)
    epsilon = max(step*1e-7, float(np.ptp(points, axis=0).max())*1e-8)
    ray_epsilon = max(epsilon, float(np.max(np.abs(np.spacing(points.astype(np.float32)))))*16)
    # Oriented scan lines avoid inferring inside/outside from an arbitrary
    # closest face at a sharp concave edge. Ambiguous/tangent columns remain
    # unresolved and cannot form an accepted clearance route.
    direction = Vector((0, 0, 1))
    for i in range(count[0]):
        budget.check()
        for j in range(count[1]):
            start = float(low[2]-4*ray_epsilon)
            origin = Vector((axes[0][i], axes[1][j], start))
            crossings, signs, ambiguous = [], [], False
            for _ in range(10000):
                if origin.z > high[2]+ray_epsilon:
                    break
                hit, normal, _face, _distance = tree.ray_cast(origin, direction)
                if hit is None or hit.z > high[2]+ray_epsilon:
                    break
                if abs(normal.z) < 1e-6:
                    ambiguous = True
                    break
                crossings.append(hit.z)
                signs.append(normal.z < 0)
                origin = hit.copy()
                origin.z = hit.z+ray_epsilon
            else:
                ambiguous = True
            if (ambiguous or len(crossings) % 2 or
                    any(sign != (index % 2 == 0) for index, sign in enumerate(signs))):
                known[i, j, :] = False
            else:
                material[i, j, :] = np.searchsorted(crossings, axes[2], side='right') % 2 == 1
    for index in np.ndindex(tuple(count)):
        if (index[0]*count[1]*count[2]+index[1]*count[2]+index[2]) % 1024 == 0:
            budget.check()
        point = Vector(centres[index])
        nearest, normal, _face, distance = tree.find_nearest(point)
        if nearest is None:
            raise ValueError('孔道距离查询失败')
        if distance < epsilon:
            known[index] = False
        clearance[index] = distance
    _labels, pores = _components((~material) & known, budget)
    half_diagonal = float(np.linalg.norm(spacing)*.5)
    radius = settings['min_channel_mm']*.5
    safe = (~material) & known & (clearance >= radius+half_diagonal+error_mm)
    safe_labels, safe_pores = _components(safe, budget)
    trapped = [row for row in pores if not row['touches_box']]
    errors = []
    if settings['reject_trapped_voids'] and trapped:
        errors.append('TRAPPED_VOID_COMPONENTS')
    unknown = int(np.sum(~known))
    if unknown:
        errors.append('UNRESOLVED_OCCUPANCY_CELLS')
    route = {'state': 'NOT_RUN', 'reason': 'NO_EXPLICIT_INLET_OUTLET'}
    if settings['require_connection']:
        ports = [np.asarray(settings[key]) for key in ('inlet_mm', 'outlet_mm')]
        indices = [np.minimum(count-1, np.floor((port-low)/spacing).astype(int)) for port in ports]
        if any(np.any(port < low) or np.any(port > high) for port in ports):
            route = {'state': 'FAILED', 'reason': 'PORT_OUTSIDE_MATERIAL_BOUNDING_BOX'}
        else:
            ids = [int(safe_labels[tuple(i)]) for i in indices]
            endpoint_clearances = []
            for key in ('inlet_mm', 'outlet_mm'):
                port = Vector(settings[key])
                nearest, normal, _face, distance = tree.find_nearest(port)
                endpoint_clearances.append(distance if (port-nearest).dot(normal) >= 0 else -distance)
            passed = bool(ids[0] and ids[0] == ids[1] and min(endpoint_clearances) >= radius+error_mm)
            route = {'state': 'PASSED' if passed else 'FAILED', 'safe_component_ids': ids,
                     'port_clearance_mm': endpoint_clearances,
                     'reason': 'SIX_NEIGHBOUR_CLEARANCE_PATH' if passed else 'BLOCKED_OR_GRID_UNRESOLVED',
                     'minimum_supported_diameter_mm': settings['min_channel_mm'] if passed else None}
        if route['state'] != 'PASSED':
            errors.append('CHANNEL_ROUTE_NOT_VERIFIED')
    return {'state': 'FAILED' if errors else 'SCREENED', 'errors': errors, 'route': route,
            'grid_mm': step, 'cell_dimensions_mm': spacing.tolist(), 'grid_shape': count.tolist(),
            'cells': int(np.prod(count)), 'unresolved_cells': unknown,
            'scanline_step_allowance_mm': ray_epsilon, 'features_below_scanline_allowance': 'NOT_RESOLVED',
            'half_cell_diagonal_mm': half_diagonal, 'mesh_position_allowance_mm': error_mm,
            'safe_centre_clearance_mm': radius+half_diagonal+error_mm,
            'void_components': pores, 'safe_components': safe_pores,
            'trapped_void_components': len(trapped),
            'trapped_void_volume_estimate_mm3': sum(r['cells'] for r in trapped)*float(np.prod(spacing)),
            'method': 'ORIENTED_PARITY_SCANLINES_AND_CONSERVATIVE_SIX_NEIGHBOUR_CELLS',
            'domain': 'MATERIAL_WORLD_BOUNDING_BOX_WITHOUT_ADDED_HALO',
            'nonconvex_host_domain_certified': False,
            'smallest_feature_detection_certified': False, 'subgrid_features': 'NOT_RESOLVED',
            'grid_convergence': 'NOT_RUN', 'global_channel_minimum_certified': False}


def compute(mesh, prepared):
    settings = options(prepared['settings'])
    budget = Budget(settings)
    material = audit.compute(mesh, {**prepared, 'settings': audit.options({key: settings[key]
        for key in ('seconds_budget', 'memory_budget_mb')})})
    if material['state'] != 'PASSED':
        raise ValueError('最终壁厚/孔道检查需要有效材料体：'+', '.join(material['errors']))
    points, faces = geometry.mesh_arrays(mesh)
    transform = np.asarray(prepared['matrix_world'])
    mm = prepared['units']['mm_per_blender_unit']
    points = (points@transform[:3, :3].T+transform[:3, 3])*mm
    world_storage_error = float(np.linalg.norm(points.astype(np.float32).astype(float)-points, axis=1).max())
    numeric_allowance = world_storage_error+4*float(np.max(np.abs(np.spacing(points.astype(np.float32)))))
    error_mm = prepared['mesh_position_error_mm']+numeric_allowance
    if numeric_allowance > min(settings['min_wall_mm'], settings['min_channel_mm'], settings['grid_mm'])*.01:
        raise ValueError('当前世界坐标的数值精度不足，请移近原点或明确检查尺度')
    tree = BVHTree.FromPolygons(points.tolist(), faces.tolist(), all_triangles=True)
    tri = points[faces]
    normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    widths = np.full(len(faces), -1.0)
    gaps = np.full(len(faces), -1.0)
    epsilon = max(float(np.ptp(points, axis=0).max())*1e-7, 1e-7)
    limit = min(len(faces), settings['sample_budget'])
    selected = np.unique(np.linspace(0, len(faces)-1, limit).astype(int))
    unresolved, extra_rays = 0, 0
    for number, index in enumerate(selected):
        if number % 256 == 0:
            budget.check()
        normal = Vector(normals[index])
        barycentric = [(1/3,)*3]
        measured = []
        for bary in barycentric:
            seed = Vector(np.asarray(bary)@tri[index])
            hit, hit_normal, _face, distance = tree.ray_cast(seed-normal*epsilon, -normal)
            if hit is not None and hit_normal.dot(normal) < -.05:
                measured.append(distance+epsilon)
                if len(barycentric) == 1 and measured[0] < settings['min_wall_mm']*1.5:
                    barycentric.extend(((.6, .2, .2), (.2, .6, .2), (.2, .2, .6)))
                    extra_rays += 3
            hit, hit_normal, _face, distance = tree.ray_cast(seed+normal*epsilon, normal)
            if hit is not None and hit_normal.dot(normal) < -.05:
                value = distance+epsilon
                gaps[index] = min(gaps[index], value) if gaps[index] >= 0 else value
        if len(measured) != len(barycentric):
            unresolved += 1
        if measured:
            widths[index] = min(measured)
    valid = widths[widths > 0]
    if not len(valid):
        raise ValueError('最终几何没有有效的内部壁厚射线；未检查不标为通过')
    thin = int(np.sum((widths > 0) & (widths-2*error_mm < settings['min_wall_mm'])))
    thickness_state = 'FAILED' if thin else 'INCOMPLETE' if unresolved or len(selected) < len(faces) else 'PASSED'
    channels = channel_report(tree, points, settings, error_mm, budget)
    budget.check()
    return {'version': VERSION, 'state': 'FAILED' if thin or channels['errors'] else
            'INCOMPLETE' if thickness_state != 'PASSED' else 'SCREENED',
            'source_id': prepared['source_id'], 'source_signature': prepared['source_signature'],
            'settings': settings, 'units': prepared['units'], 'material_audit': material,
            'controlled_mesh_state': prepared['upstream_status'], 'production_ready': False,
            'thickness': {'state': thickness_state, 'min_sampled_mm': float(valid.min()),
                'max_sampled_mm': float(valid.max()), 'mean_sampled_mm': float(valid.mean()),
                'faces_covered': len(selected), 'total_triangles': len(faces), 'unresolved_faces': unresolved,
                'thin_faces': thin, 'extra_rays': extra_rays, 'mesh_position_allowance_mm': error_mm,
                'world_query_numeric_allowance_mm': numeric_allowance,
                'method': 'CURRENT_WORLD_MESH_INWARD_NORMAL_RAYS_WITH_RISK_RESAMPLING',
                'global_minimum_certified': False}, 'channels': channels,
            'triangle_wall_mm': widths.tolist(), 'triangle_gap_mm': gaps.tolist(),
            'gates': {'final_mesh_topology': 'PASSED', 'sampled_thickness': thickness_state,
                      'channel_routes': channels['route']['state'], 'channels_screening': channels['state'],
                      'global_thickness': 'NOT_RUN', 'subgrid_channels': 'NOT_RUN', 'process': 'NOT_RUN',
                      'export_roundtrip': 'NOT_RUN', 'physical_validation': 'NOT_RUN'},
            'seconds': time.monotonic()-budget.started}


def target(context, prepared):
    objects = [obj for obj in bpy.data.objects if obj.get('tpms_final_inspection_id') == prepared['source_id']]
    if len(objects) != 1 or signature(context, objects[0]) != prepared['source_signature']:
        raise ValueError('最终检查来源/制造网格/单位已改变，拒绝旧代次')
    if 'prior_report' in prepared and objects[0].get('tpms_final_inspection') != prepared['prior_report']:
        raise ValueError('已有更新的最终复验报告，拒绝旧代次')
    return objects[0]


def publish(context, prepared, report):
    obj = target(context, prepared)
    if report['source_signature'] != prepared['source_signature']:
        raise ValueError('最终检查报告与几何不匹配')
    obj['tpms_final_inspection'] = components.encode(report)
    obj['tpms_final_inspection_status'] = report['state']
    return obj


def inspect(context, obj, settings=None):
    mesh, prepared = prepare(context, obj, settings)
    try:
        report = compute(mesh, prepared)
        publish(context, prepared, report)
        return report
    finally:
        bpy.data.meshes.remove(mesh)


def status(context, obj, depsgraph=None):
    try:
        record = json.loads(obj['tpms_final_inspection'])
        if type(record['version']) is not int or record['version'] != VERSION:
            return 'UNSUPPORTED_VERSION'
        return record['state'] if signature(context, obj, depsgraph=depsgraph) == record['source_signature'] else 'STALE'
    except (ValueError, RuntimeError, KeyError, TypeError, ReferenceError):
        return 'SOURCE_MISSING_OR_INVALID'


def heatmap(context, obj):
    if status(context, obj) not in {'SCREENED', 'FAILED', 'INCOMPLETE'}:
        raise ValueError('请先重新计算当前几何的最终壁厚/孔道检查')
    report = json.loads(obj['tpms_final_inspection'])
    mesh = audit.snapshot(context, obj)
    mesh.calc_loop_triangles()
    widths = report['triangle_wall_mm']
    if len(widths) != len(mesh.loop_triangles):
        bpy.data.meshes.remove(mesh)
        raise ValueError('热力图三角形索引已过期')
    values = np.full(len(mesh.polygons), -1.0)
    for tri, value in zip(mesh.loop_triangles, widths):
        if value > 0:
            i = tri.polygon_index
            values[i] = min(values[i], value) if values[i] > 0 else value
    for name in ('tpms_wall_mm', 'TPMS Wall Thickness'):
        previous = mesh.attributes.get(name)
        if previous:
            mesh.attributes.remove(previous)
    attribute = mesh.attributes.new('tpms_wall_mm', 'FLOAT', 'FACE')
    attribute.data.foreach_set('value', values)
    colors = mesh.color_attributes.new(name='TPMS Wall Thickness', type='FLOAT_COLOR', domain='CORNER')
    limit = report['settings']['min_wall_mm']
    allowance = report['thickness']['mesh_position_allowance_mm']
    for polygon in mesh.polygons:
        value = values[polygon.index]
        color = (.3, .3, .3, 1) if value < 0 else (1, .05, .02, 1) if value-2*allowance < limit else (.05, .35, 1, 1)
        for i in polygon.loop_indices:
            colors.data[i].color = color
    made = bpy.data.objects.new(obj.name+' Wall Heatmap', mesh)
    context.collection.objects.link(made)
    made.matrix_world = obj.matrix_world.copy()
    made['tpms_heatmap_source'] = obj
    made['tpms_heatmap_signature'] = report['source_signature']
    for item in context.selected_objects:
        item.select_set(False)
    made.select_set(True)
    context.view_layer.objects.active = made
    if context.area and context.area.type == 'VIEW_3D':
        context.space_data.shading.color_type = 'VERTEX'
    return made


class OBJECT_OT_tpms_final_inspection(Operator):
    bl_idname = 'object.tpms_final_inspection'
    bl_label = '复验最终壁厚与孔道'
    bl_options = {'REGISTER', 'UNDO'}

    min_wall_mm: FloatProperty(name='最小允许壁厚（mm）', default=.8, min=.00001)
    min_channel_mm: FloatProperty(name='要求通道直径（mm）', default=1, min=.00001)
    grid_mm: FloatProperty(name='孔道网格步长（mm）', default=.5, min=.00001)
    sample_budget: IntProperty(name='壁厚三角形预算', default=65536, min=12, max=500000)
    grid_cell_budget: IntProperty(name='孔道网格预算', default=500000, min=64, max=4000000)
    reject_trapped_voids: BoolProperty(name='封闭孔隙判为不合格', default=True)
    require_connection: BoolProperty(name='验证指定入口到出口', default=False)
    inlet_mm: FloatVectorProperty(name='入口世界坐标（mm）', size=3)
    outlet_mm: FloatVectorProperty(name='出口世界坐标（mm）', size=3)
    seconds_budget: FloatProperty(name='时间预算（秒）', default=180, min=.1, max=3600)
    memory_budget_mb: IntProperty(name='内存预算（MiB）', default=4096, min=1, max=32768)

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.active_object is not None and context.active_object.type == 'MESH'

    def invoke(self, context, _event):
        obj = context.active_object
        if 'tpms_final_inspection' in obj:
            settings = options(json.loads(obj['tpms_final_inspection'])['settings'])
            for key in self.__annotations__:
                setattr(self, key, settings[key])
        return context.window_manager.invoke_props_dialog(self, width=530)

    def draw(self, _context):
        self.layout.label(text='检查当前最终网格；后续编辑使报告过期')
        for key in self.__annotations__:
            if key in {'inlet_mm', 'outlet_mm'} and not self.require_connection:
                continue
            self.layout.prop(self, key)
        self.layout.label(text='有限射线 + 保守网格路径；不认证全局最薄壁或子网格孔道')

    def execute(self, context):
        try:
            settings = {key: list(getattr(self, key)) if key in {'inlet_mm', 'outlet_mm'} else getattr(self, key)
                        for key in self.__annotations__}
            if bpy.app.background:
                inspect(context, context.active_object, settings)
            else:
                from . import tpms_manufacturing_jobs as jobs
                jobs.start_inspection(context, context.active_object, settings)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_final_inspection_cancel(Operator):
    bl_idname = 'object.tpms_final_inspection_cancel'
    bl_label = '取消最终复验'

    def execute(self, context):
        from . import tpms_manufacturing_jobs as jobs
        obj = context.active_object
        if obj is not None:
            jobs.cancel('INSPECT:'+obj.get('tpms_final_inspection_id', ''))
        return {'FINISHED'}


class OBJECT_OT_tpms_final_inspection_check(Operator):
    bl_idname = 'object.tpms_final_inspection_check'
    bl_label = '核对最终复验记录'

    def execute(self, context):
        obj = context.active_object
        if obj is not None and 'tpms_final_inspection' in obj:
            obj['tpms_final_inspection_status'] = status(context, obj)
        return {'FINISHED'}


class OBJECT_OT_tpms_wall_heatmap(Operator):
    bl_idname = 'object.tpms_wall_heatmap'
    bl_label = '生成壁厚热力图副本'
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        try:
            heatmap(context, context.active_object)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class VIEW3D_PT_tpms_final_inspection(Panel):
    bl_label = 'TPMS 制造 · 最终复验'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        from . import tpms_manufacturing_jobs as jobs
        self.layout.operator_context = 'INVOKE_DEFAULT'
        self.layout.operator('object.tpms_final_inspection')
        self.layout.operator('object.tpms_final_inspection_cancel')
        for job in jobs.JOBS.values():
            if job['prepared'].get('kind') == 'FINAL_INSPECTION':
                self.layout.label(text='复验中：'+job['prepared']['source_name'])
        obj = context.active_object
        if obj is not None:
            recent = next((job for job in reversed(tuple(jobs.FINISHED.values())) if
                job['prepared'].get('kind') == 'FINAL_INSPECTION' and job['prepared']['source_name'] == obj.name), None)
            if recent:
                self.layout.label(text='最近复验任务：'+recent['state'])
                if recent['error']:
                    self.layout.label(text=recent['error'][:60], icon='ERROR')
        if obj is None or 'tpms_final_inspection' not in obj:
            self.layout.label(text='选择当前最终制造网格')
            return
        try:
            report = json.loads(obj['tpms_final_inspection'])
            wall, channels = report['thickness'], report['channels']
            self.layout.label(text='状态：'+obj.get('tpms_final_inspection_status', 'CHECK_REQUIRED'))
            self.layout.label(text=f"采样最小壁厚 {wall['min_sampled_mm']:.5g} mm · 薄面 {wall['thin_faces']}")
            self.layout.label(text=f"孔隙分量 {len(channels['void_components'])} / 封闭 {channels['trapped_void_components']}")
            self.layout.label(text='指定通道：'+channels['route']['state'])
            self.layout.operator('object.tpms_final_inspection_check')
            self.layout.operator('object.tpms_wall_heatmap')
            self.layout.label(text='热图：红=薄壁风险，蓝=采样满足')
            self.layout.label(text='灰=未覆盖；不认证全局最薄处')
        except (ValueError, KeyError, TypeError):
            self.layout.label(text='复验记录无效', icon='ERROR')


classes = (OBJECT_OT_tpms_final_inspection, OBJECT_OT_tpms_final_inspection_cancel,
           OBJECT_OT_tpms_final_inspection_check, OBJECT_OT_tpms_wall_heatmap, VIEW3D_PT_tpms_final_inspection)
