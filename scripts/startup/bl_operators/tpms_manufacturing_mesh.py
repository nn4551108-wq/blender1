# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Traceable actual-mesh, Bezier and trimmed rational CurveSheet copies."""

import hashlib
import json
import math
import time
import uuid
from collections import defaultdict

import bpy
import numpy as np
from bpy.props import FloatProperty, IntProperty
from bpy.types import Operator, Panel
from mathutils import Matrix

from . import tpms_components as components, tpms_geometry as geometry, tpms_patchfit as fit
from . import tpms_manufacturing_audit as audit, tpms_manufacturing_tessellate as tessellate


VERSION = 1
DEFAULTS = {'version': VERSION, 'position_tolerance_mm': .05, 'normal_tolerance_degrees': 10.0,
            'max_edge_mm': 1.0, 'max_depth': 8, 'triangle_budget': 500000,
            'seconds_budget': 180.0, 'memory_budget_mb': 4096, 'cad_volume_tolerance_percent': 1.0}


def options(values=None):
    result = {**DEFAULTS, **(values or {})}
    if result.keys() != DEFAULTS.keys() or type(result['version']) is not int or result['version'] != VERSION:
        raise ValueError('制造网格设置版本或字段无效')
    for name in ('position_tolerance_mm', 'normal_tolerance_degrees', 'max_edge_mm', 'seconds_budget',
                 'cad_volume_tolerance_percent'):
        value = result[name]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(name+' 必须是有限正数')
    if result['normal_tolerance_degrees'] >= 90:
        raise ValueError('制造法向容差必须小于 90 度')
    for name, low, high in (('max_depth', 0, 12), ('triangle_budget', 4, 4000000),
                            ('memory_budget_mb', 1, 32768)):
        if type(result[name]) is not int or not low <= result[name] <= high:
            raise ValueError(name+' 超出制造网格支持范围')
    return result


def source_for(obj):
    if obj is not None and 'tpms_manufacturing_mesh' in obj:
        source = obj.get('tpms_manufacturing_mesh_source')
        if source is None or source.get('tpms_manufacturing_mesh_source_id') != obj.get('tpms_manufacturing_mesh_source_ref'):
            raise ValueError('制造网格来源已丢失或身份改变')
        return source
    return obj


def patch_snapshot(obj):
    """Read CURRENT controls; the reconstruction archive is not an input."""
    data = obj.data
    if (obj.modifiers or 'tpms_reconstruction' not in obj or data.sheet_kind != 2 or
            [step.type for step in data.hist_steps] != ['TPMS_RECONSTRUCT']):
        raise ValueError('本轮只支持未修剪、无后续布尔和修改器的 TPMS NURBS 基础实体')
    if not len(data.splines) or len(data.sheet_faces) != len(data.splines):
        raise ValueError('NURBS 面片与 CurveSheet 面不匹配')
    faces = {face.face_id: face for face in data.sheet_faces}
    edges = {edge.edge_id: edge for edge in data.sheet_edges}
    vertices = {vertex.vert_id for vertex in data.sheet_verts}
    if (len(faces) != len(data.sheet_faces) or len(edges) != len(data.sheet_edges) or
            len(vertices) != len(data.sheet_verts) or len(edges) != 4*len(faces) or
            len(data.sheet_loops) != len(faces)):
        raise ValueError('CurveSheet 共享拓扑身份重复或数量无效')
    loops_by_face, edges_by_face = defaultdict(list), defaultdict(list)
    for loop in data.sheet_loops:
        loops_by_face[loop.face_id].append(loop)
    for edge in data.sheet_edges:
        edges_by_face[edge.face_id].append(edge)
    carriers = {carrier.carrier_id: carrier for carrier in data.sheet_carriers}
    patches, seen = [], set()
    for face in data.sheet_faces:
        index = face.spline_index
        if face.sense != 1 or index in seen or not 0 <= index < len(data.splines):
            raise ValueError('本轮不支持反向或重复的 NURBS 面引用')
        seen.add(index)
        carrier = carriers.get(face.carrier_id)
        if carrier is None or carrier.spline_index != index or carrier.kind != 'UNKNOWN':
            raise ValueError('本轮只支持原始 TPMS NURBS 面片载体')
        spline = data.splines[index]
        if (spline.type != 'NURBS' or (spline.point_count_u, spline.point_count_v, spline.order_u,
                spline.order_v) != (6, 6, 6, 6) or spline.use_cyclic_u or spline.use_cyclic_v or
                not spline.use_endpoint_u or not spline.use_endpoint_v or spline.use_bezier_u or
                spline.use_bezier_v or spline.is_face_reversed or len(spline.trims)):
            raise ValueError('本轮仅支持无修剪的等权双五次单 Bezier 面片')
        controls = np.asarray([tuple(point.co) for point in spline.points])
        if not np.isfinite(controls).all() or np.any(controls[:, 3] != 1):
            raise ValueError('NURBS 控制点非有限或不是等权')
        loops = loops_by_face[face.face_id]
        rows = sorted(edges_by_face[face.face_id], key=lambda e: e.side)
        if (len(loops) != 1 or loops[0].kind != 0 or [row.side for row in rows] != [0, 1, 2, 3] or
                any(row.loop_id != loops[0].loop_id or row.loop_order != row.side for row in rows)):
            raise ValueError('本轮不支持孔洞、裁剪或非矩形 CurveSheet 面域')
        shared = []
        for side, edge in enumerate(rows):
            partner = edges.get(edge.partner_edge_id)
            if (partner is None or partner.partner_edge_id != edge.edge_id or partner.face_id not in faces or
                    partner.face_id == face.face_id or partner.curve_id != edge.curve_id or not edge.curve_id or
                    (partner.vert_a_id, partner.vert_b_id) != (edge.vert_b_id, edge.vert_a_id) or
                    edge.vert_b_id != rows[(side+1) % 4].vert_a_id or edge.vert_a_id not in vertices or
                    edge.vert_a_id == edge.vert_b_id):
                raise ValueError('CurveSheet 共享边、方向或端点不一致')
            shared.append({'key': min(edge.edge_id, partner.edge_id), 'a': edge.vert_a_id,
                           'b': edge.vert_b_id})
        patches.append({'net': controls[:, :3].reshape(6, 6, 3).tolist(), 'edges': shared,
                        'material': spline.material_index, 'face_id': face.face_id, 'spline': index})
    ids = {identity: i for i, identity in enumerate(sorted(vertices))}
    top = fit.topology(np.zeros((len(ids), 3)), [[ids[edge['a']] for edge in p['edges']] for p in patches])
    if any(not row['closed'] for row in top['components']):
        raise ValueError('NURBS 中面不是闭合材料体')
    return patches, fit.signature(top)


def _hash(record):
    return hashlib.sha256(components.encode(record).encode()).hexdigest()


def _reconstruction_status(context, output, depsgraph):
    """Match the reconstruction source using the handler's existing depsgraph."""
    from . import tpms, tpms_reconstruct
    mesh = None
    try:
        source = tpms_reconstruct.source_for(output)
        mesh = audit.snapshot(context, source, depsgraph)
        report = json.loads(output['tpms_reconstruction'])
        definition = tpms.read_definition(source) if tpms._is_component(source) else None
        return 'CURRENT' if (components.mesh_signature(mesh) == report['source_signature'] and
                             definition == report['source_definition'] and
                             [list(row) for row in source.matrix_world] == report['source_matrix_world']) else 'STALE'
    except (ValueError, KeyError, TypeError, ReferenceError):
        return 'SOURCE_MISSING'
    finally:
        if mesh is not None:
            bpy.data.meshes.remove(mesh)


def provenance(context, source, depsgraph=None):
    from . import tpms_manufacturing as manufacturing
    rows, seen = [], set()
    while source is not None:
        if source in seen:
            raise ValueError('制造来源链形成循环')
        seen.add(source)
        if 'tpms_edit_source' in source:
            from . import tpms_material
            rows.append({'kind': 'INDEPENDENT_TOPOLOGY_EDIT_COPY', 'state': 'CURRENT',
                         'upstream_state': tpms_material.edit_status(source),
                         'snapshot': source.get('tpms_edit_snapshot'),
                         'material_report': source.get('tpms_edit_material_report'),
                         'manual_mesh_is_parameter_graph': False})
            break
        elif 'tpms_implicit_source_id' in source:
            from . import tpms_implicit
            rows.append({'kind': 'IMPLICIT_GRAPH', 'state': tpms_implicit.final_status(context, source),
                         'snapshot': source.get('tpms_implicit_snapshot'),
                         'precision': source.get('tpms_implicit_material_report')})
            rows[-1]['material_report'] = source.get('tpms_material_report')
            break
        elif 'tpms_manufacturing' in source:
            rows.append({'kind': 'PHYSICAL_WALL', 'state': manufacturing.status(context, source),
                         'record': source['tpms_manufacturing']})
            source = source.get('tpms_manufacturing_source')
        elif 'tpms_reconstruction' in source:
            rows.append({'kind': 'RECONSTRUCTION', 'state': _reconstruction_status(context, source, depsgraph),
                         'record': source['tpms_reconstruction']})
            source = source.get('tpms_reconstruction_source')
        else:
            break
    return rows


def signature(context, source, mesh=None, patches=None, depsgraph=None, sheet=None):
    from . import tpms_manufacturing as manufacturing
    if source.type not in {'MESH', 'SURFACE'}:
        raise ValueError('制造网格来源类型已改变')
    if source.type == 'MESH':
        return audit.signature(context, source, mesh, depsgraph)
    if patches is None and sheet is None:
        patches, _top, sheet = surface_snapshot(source)
    return _hash({'patches': patches, 'matrix': [list(row) for row in source.matrix_world],
                  'sheet': sheet,
                  'units': manufacturing.unit_contract(context), 'reconstruction': source.get('tpms_reconstruction'),
                  'upstream_trace': provenance(context, source, depsgraph), 'type': source.type})


def surface_snapshot(source):
    try:
        patches, top = patch_snapshot(source)
        return patches, top, None
    except ValueError:
        from . import tpms_manufacturing_trim as trim
        sheet = trim.snapshot(source)
        return None, trim.topology(sheet), sheet


def output_signature(output):
    if output is None:
        return None
    if output.type != 'MESH' or output.modifiers:
        raise ValueError('制造网格副本已改变类型或加入修改器')
    edges = np.empty(len(output.data.edges)*2, dtype=np.int32)
    output.data.edges.foreach_get('vertices', edges)
    return _hash({'mesh': components.mesh_signature(output.data), 'edges': _hash(edges.tolist()),
                  'matrix': [list(row) for row in output.matrix_world]})


def prepare(context, obj, settings=None, output=None):
    from . import tpms_manufacturing as manufacturing
    settings = options(settings)
    source = source_for(obj)
    if source is None or source.type not in {'MESH', 'SURFACE'} or source.mode != 'OBJECT' or not source.is_editable:
        raise ValueError('对象模式选择实际材料网格或闭合 CurveSheet 实体')
    if 'tpms_implicit_source_id' in source:
        from . import tpms_implicit
        if tpms_implicit.final_status(context, source) != 'CURRENT':
            raise ValueError('隐式精算来源、单位或网格已改变；请重新精算后交接制造')
    matrix = np.asarray(source.matrix_world)
    if not np.isfinite(matrix).all() or np.linalg.det(matrix[:3, :3]) <= 0:
        raise ValueError('制造网格不支持退化或镜像变换')
    if output is source:
        raise ValueError('制造网格必须是独立副本')
    mesh = None
    try:
        if output is not None:
            record = json.loads(output['tpms_manufacturing_mesh'])
            if (type(record['version']) is not int or record['version'] != VERSION or not output.is_editable or
                    output.mode != 'OBJECT' or source_for(output) != source or
                    output_signature(output) != record['result_signature']):
                raise ValueError('制造网格副本已手改；请另建副本，原结果保留')
        patches, topology, sheet = (None, None, None) if source.type == 'MESH' else surface_snapshot(source)
        if source.type == 'MESH':
            mesh = audit.snapshot(context, source)
        identity = source.get('tpms_manufacturing_mesh_source_id') or str(uuid.uuid4())
        prepared = {'kind': 'MESH_COPY', 'version': VERSION, 'settings': settings,
                    'source_name': source.name, 'source_id': identity, 'source_type': source.type,
                    'source_signature': signature(context, source, mesh, patches, sheet=sheet),
                    'source_trace': provenance(context, source),
                    'matrix_world': matrix.tolist(), 'units': manufacturing.unit_contract(context),
                    'patches': patches, 'patch_topology': topology, 'sheet': sheet,
                    'upstream_status': manufacturing.status(context, source) if 'tpms_manufacturing' in source else 'NOT_BOUND',
                    'output_id': output.get('tpms_manufacturing_mesh_id') if output else None,
                    'output_name': output.name if output else None,
                    'output_signature': output_signature(output),
                    'output_record': output.get('tpms_manufacturing_mesh') if output else None}
        source['tpms_manufacturing_mesh_source_id'] = identity
        return mesh, prepared
    except Exception:
        if mesh is not None:
            bpy.data.meshes.remove(mesh)
        raise


def _audit(mesh, prepared):
    return audit.compute(mesh, {**prepared, 'settings': audit.options({key: prepared['settings'][key]
        for key in ('seconds_budget', 'memory_budget_mb')})})


def _topology(report):
    return sorted((row['euler'], row['genus'], row['signed_volume'] > 0)
                  for row in report['diagnostics']['components'])


def compute(prepared, input_mesh=None):
    from . import tpms_jobs
    settings = options(prepared['settings'])
    budget = tessellate.Budget(settings)
    mesh = None
    try:
        if tpms_jobs.peak_memory_bytes() > settings['memory_budget_mb']*1024**2:
            raise ValueError('制造网格内存预算耗尽，原结果保留')
        source_audit = None
        if prepared['source_type'] == 'MESH':
            source_audit = _audit(input_mesh, prepared)
            if source_audit['state'] != 'PASSED':
                raise ValueError('来源不是合格闭合材料体：'+', '.join(source_audit['errors']))
            points, faces = geometry.mesh_arrays(input_mesh)
            points, faces, owners, precision = tessellate.mesh_subdivide(points, faces, prepared, budget)
            material = [input_mesh.polygons[tri.polygon_index].material_index for tri in input_mesh.loop_triangles]
        elif prepared.get('sheet') is not None:
            from . import tpms_manufacturing_trim as trim
            points, faces, owners, precision = trim.triangulate(prepared['sheet'], prepared, budget)
            material = [prepared['sheet']['splines'][face['spline']]['material']
                        for face in prepared['sheet']['faces']]
        else:
            patches = prepared['patches']
            metric = tessellate.world_metric(prepared)
            shared, corners, gap = {}, {}, 0.0
            for patch in patches:
                net = np.asarray(patch['net'])
                for side, edge in enumerate(patch['edges']):
                    boundary = np.asarray([net[v, u] for v, u in fit.edge_indices(side)])
                    if edge['a'] > edge['b']:
                        boundary = boundary[::-1]
                    if edge['key'] in shared:
                        gap = max(gap, float(np.linalg.norm((boundary-shared[edge['key']])@metric, axis=1).max()))
                    else:
                        shared[edge['key']] = boundary
                    point = net[fit.edge_indices(side)[0]]
                    if edge['a'] in corners:
                        gap = max(gap, float(np.linalg.norm((point-corners[edge['a']])@metric)))
                    else:
                        corners[edge['a']] = point
            if gap > settings['position_tolerance_mm']*.1:
                raise ValueError('当前 NURBS 控制点的共享边间隙超出制造预算')
            points, faces, owners, precision = tessellate.patch_subdivide(patches, prepared, budget)
            precision['shared_control_gap_bound_mm'] = gap
            material = [patch['material'] for patch in patches]
        budget.check(len(faces))
        mesh = bpy.data.meshes.new('.TPMS manufacturing mesh staging')
        mesh.from_pydata(points.tolist(), [], faces.tolist())
        if input_mesh is not None:
            for slot in input_mesh.materials:
                mesh.materials.append(slot)
        mesh.polygons.foreach_set('material_index', np.asarray(material, dtype=np.int32)[owners])
        mesh.update()
        result_audit = _audit(mesh, prepared)
        if result_audit['state'] != 'PASSED':
            raise ValueError('制造网格实体验收失败：'+', '.join(result_audit['errors']))
        if source_audit is not None and _topology(source_audit) != _topology(result_audit):
            raise ValueError('制造网格的材料分量、内腔或拓扑与来源不一致')
        if prepared['source_type'] == 'SURFACE':
            expected = sorted((row['euler'], row['genus']) for row in prepared['patch_topology'])
            if expected != sorted(row[:2] for row in _topology(result_audit)):
                raise ValueError('制造网格与 CurveSheet 面片拓扑不一致')
        cad_reference = None
        if prepared.get('sheet'):
            value = prepared['sheet']['native_volume']*float(np.linalg.det(np.asarray(prepared['matrix_world'])[:3, :3]))*prepared['units']['mm_per_blender_unit']**3
            if not math.isfinite(value) or value <= 0:
                raise ValueError('当前 CAD 实体体积参考无效')
            delta = abs(value-result_audit['volume_mm3'])/value*100
            if delta > settings['cad_volume_tolerance_percent']:
                raise ValueError('制造网格与当前 CAD 体积参考差异超过明确容差')
            cad_reference = {'volume_estimate_mm3': value, 'difference_percent': delta,
                             'state': 'WITHIN_DECLARED_REFERENCE_TOLERANCE', 'continuous_volume_certified': False}
        budget.check(len(faces))
        if tpms_jobs.peak_memory_bytes() > settings['memory_budget_mb']*1024**2:
            raise ValueError('制造网格内存预算耗尽，原结果保留')
        record = {'version': VERSION, 'state': 'PASSED', 'process_profile': 'GEOMETRY_ONLY',
                  'production_ready': False, 'source_id': prepared['source_id'], 'source_type': prepared['source_type'],
                  'source_signature': prepared['source_signature'], 'units': prepared['units'],
                  'source_trace': prepared['source_trace'],
                  'matrix_world': prepared['matrix_world'], 'settings': settings, 'precision': precision,
                  'triangles': len(faces), 'vertices': len(points), 'source_audit': source_audit,
                  'result_audit': result_audit, 'result_mesh_signature': components.mesh_signature(mesh),
                  'cad_volume_reference': cad_reference,
                  'volume_change_percent': abs(result_audit['volume_mm3']-source_audit['volume_mm3'])/
                      source_audit['volume_mm3']*100 if source_audit is not None else None,
                  'gates': {'controlled_mesh': 'PASSED', 'mesh_material_topology': 'PASSED',
                            'continuous_cad_solid': 'NOT_RUN', 'thickness': 'NOT_RUN', 'channels': 'NOT_RUN',
                            'process': 'NOT_RUN', 'export_roundtrip': 'NOT_RUN', 'physical_validation': 'NOT_RUN'},
                  'seconds': time.monotonic()-budget.started}
        return mesh, record
    except Exception:
        if mesh is not None and mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise


def targets(context, prepared):
    from . import tpms_manufacturing as manufacturing
    sources = [obj for obj in bpy.data.objects if obj.get('tpms_manufacturing_mesh_source_id') == prepared['source_id']]
    if len(sources) != 1:
        raise ValueError('制造网格来源已删除或身份不唯一')
    source = sources[0]
    if (signature(context, source) != prepared['source_signature'] or
            manufacturing.unit_contract(context) != prepared['units']):
        raise ValueError('制造网格来源或单位已改变，拒绝旧代次')
    output = None
    if prepared['output_id']:
        outputs = [obj for obj in bpy.data.objects if obj.get('tpms_manufacturing_mesh_id') == prepared['output_id']]
        if len(outputs) != 1:
            raise ValueError('制造网格输出已删除或身份不唯一')
        output = outputs[0]
        if (output_signature(output) != prepared['output_signature'] or
                output.get('tpms_manufacturing_mesh') != prepared['output_record'] or source_for(output) != source):
            raise ValueError('制造网格输出已手改，拒绝旧代次')
    return source, output


def publish(context, prepared, mesh, record):
    output, previous, created = None, None, False
    try:
        source, output = targets(context, prepared)
        if (record['source_signature'] != prepared['source_signature'] or record['state'] != 'PASSED' or
                components.mesh_signature(mesh) != record['result_mesh_signature']):
            raise ValueError('制造暂存网格与验收记录不匹配')
        created = output is None
        if created:
            output = bpy.data.objects.new(source.name+' Manufacturing Mesh', mesh)
            context.collection.objects.link(output)
        else:
            previous = (output.data, output.matrix_world.copy(), dict(output.items()))
            output.data = mesh
        output.matrix_world = Matrix(prepared['matrix_world'])
        if source.type == 'SURFACE':
            for slot in source.data.materials:
                mesh.materials.append(slot)
        output['tpms_manufacturing_mesh_id'] = output.get('tpms_manufacturing_mesh_id') or str(uuid.uuid4())
        output['tpms_manufacturing_mesh_source'] = source
        output['tpms_manufacturing_mesh_source_ref'] = prepared['source_id']
        record = {**record, 'result_signature': output_signature(output)}
        output['tpms_manufacturing_mesh'] = components.encode(record)
        output['tpms_manufacturing_mesh_status'] = 'GEOMETRY_CURRENT'
        for item in context.selected_objects:
            item.select_set(False)
        output.select_set(True)
        context.view_layer.objects.active = output
        if previous is not None and previous[0].users == 0:
            bpy.data.meshes.remove(previous[0])
        return output
    except Exception:
        if created and output is not None:
            bpy.data.objects.remove(output, do_unlink=True)
        elif previous is not None:
            output.data, output.matrix_world = previous[:2]
            for key in tuple(output.keys()):
                del output[key]
            for key, value in previous[2].items():
                output[key] = value
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise


def create(context, obj, settings=None, output=None):
    input_mesh, prepared = prepare(context, obj, settings, output)
    try:
        mesh, record = compute(prepared, input_mesh)
        return publish(context, prepared, mesh, record)
    finally:
        if input_mesh is not None:
            bpy.data.meshes.remove(input_mesh)


def status(context, output, depsgraph=None):
    try:
        record = json.loads(output['tpms_manufacturing_mesh'])
        if type(record['version']) is not int or record['version'] != VERSION:
            return 'UNSUPPORTED_VERSION'
        from . import tpms_manufacturing as manufacturing
        if manufacturing.unit_contract(context) != record['units']:
            return 'UNITS_CHANGED'
        if output_signature(output) != record['result_signature']:
            return 'EDITED'
        source = source_for(output)
        if (source.get('tpms_manufacturing_mesh_source_id') != record['source_id'] or
                sum(obj.get('tpms_manufacturing_mesh_source_id') == record['source_id'] for obj in bpy.data.objects) != 1 or
                sum(obj.get('tpms_manufacturing_mesh_id') == output.get('tpms_manufacturing_mesh_id')
                    for obj in bpy.data.objects) != 1):
            return 'SOURCE_MISSING_OR_INVALID'
        return 'GEOMETRY_CURRENT' if signature(context, source, depsgraph=depsgraph) == record['source_signature'] else 'SOURCE_STALE'
    except (ValueError, RuntimeError, KeyError, TypeError, AttributeError, ReferenceError):
        return 'SOURCE_MISSING_OR_INVALID'


def relevant_changes(context, output, changed):
    relevant = context.scene in changed
    pending, seen = [output], set()
    while pending:
        obj = pending.pop()
        if obj in seen:
            continue
        seen.add(obj)
        relevant |= obj in changed or obj.data in changed or obj.get('tpms_definition_ref') in changed
        for name in ('tpms_manufacturing_mesh_source', 'tpms_manufacturing_source', 'tpms_reconstruction_source',
                     'tpms_implicit_source', 'tpms_implicit_host'):
            if name in obj:
                source = obj.get(name)
                if source is None:
                    relevant = True
                else:
                    pending.append(source)
    return relevant


def invalidate(context, output, changed, depsgraph):
    if output.get('tpms_manufacturing_mesh_status') != 'GEOMETRY_CURRENT':
        return
    if relevant_changes(context, output, changed) and status(context, output, depsgraph) != 'GEOMETRY_CURRENT':
        output['tpms_manufacturing_mesh_status'] = 'CHECK_REQUIRED'


class OBJECT_OT_tpms_manufacturing_mesh(Operator):
    bl_idname = 'object.tpms_manufacturing_mesh'
    bl_label = '生成制造网格副本'
    bl_options = {'REGISTER', 'UNDO'}

    position_tolerance_mm: FloatProperty(name='位置容差（mm）', default=.05, min=.000001, precision=5)
    normal_tolerance_degrees: FloatProperty(name='法向容差（°）', default=10, min=.01, max=89)
    max_edge_mm: FloatProperty(name='最大边长（mm）', default=1, min=.000001, precision=5)
    cad_volume_tolerance_percent: FloatProperty(name='CAD 体积参考容差（%）', default=1, min=.000001)
    max_depth: IntProperty(name='细分上限', default=8, min=0, max=12)
    triangle_budget: IntProperty(name='三角数预算', default=500000, min=4, max=4000000)
    seconds_budget: FloatProperty(name='时间预算（秒）', default=180, min=.1, max=3600)
    memory_budget_mb: IntProperty(name='内存预算（MiB）', default=4096, min=1, max=32768)

    @classmethod
    def poll(cls, context):
        return (context.mode == 'OBJECT' and context.active_object is not None and
                context.active_object.type in {'MESH', 'SURFACE'})

    def invoke(self, context, _event):
        obj = context.active_object
        if 'tpms_manufacturing_mesh' in obj:
            settings = options(json.loads(obj['tpms_manufacturing_mesh'])['settings'])
            for key in self.__annotations__:
                setattr(self, key, settings[key])
        return context.window_manager.invoke_props_dialog(self, width=510)

    def draw(self, context):
        from . import tpms_manufacturing as manufacturing
        units = manufacturing.unit_contract(context)
        self.layout.label(text=f"1 BU = {units['mm_per_blender_unit']:.6g} mm；来源保留")
        self.layout.label(text='材料网格 / 当前 CurveSheet（含修剪、布尔、有理面）')
        try:
            source = source_for(context.active_object)
        except ValueError:
            self.layout.label(text='来源已丢失；请重新选择材料对象', icon='ERROR')
            return
        if source.type == 'MESH':
            self.layout.label(text='保留当前三角几何；不改善隐式提取误差')
        if units['scene_system'] == 'NONE':
            self.layout.label(text='场景未设单位；按场景比例解释，请核对尺寸', icon='INFO')
        for key in self.__annotations__:
            self.layout.prop(self, key)
        self.layout.label(text='独立于视口；网格精度不代表壁厚、孔道或生产合格')

    def execute(self, context):
        try:
            obj = context.active_object
            output = obj if 'tpms_manufacturing_mesh' in obj else None
            values = {key: getattr(self, key) for key in self.__annotations__}
            if bpy.app.background:
                create(context, obj, values, output)
            else:
                from . import tpms_manufacturing_jobs as jobs
                jobs.start_mesh(context, obj, values, output)
                self.report({'INFO'}, '制造网格在后台生成；可取消')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_manufacturing_mesh_cancel(Operator):
    bl_idname = 'object.tpms_manufacturing_mesh_cancel'
    bl_label = '取消制造网格'

    def execute(self, context):
        from . import tpms_manufacturing_jobs as jobs
        obj = context.active_object
        try:
            source = source_for(obj)
            key = obj.get('tpms_manufacturing_mesh_id') if 'tpms_manufacturing_mesh' in obj else 'MESH:'+source[
                'tpms_manufacturing_mesh_source_id']
            jobs.cancel(key)
        except (ValueError, TypeError, KeyError, ReferenceError):
            pass
        return {'FINISHED'}


class OBJECT_OT_tpms_manufacturing_mesh_check(Operator):
    bl_idname = 'object.tpms_manufacturing_mesh_check'
    bl_label = '核对制造网格记录'

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and 'tpms_manufacturing_mesh' in context.active_object

    def execute(self, context):
        state = status(context, context.active_object)
        context.active_object['tpms_manufacturing_mesh_status'] = state
        self.report({'INFO'}, state)
        return {'FINISHED'}


class VIEW3D_PT_tpms_manufacturing_mesh(Panel):
    bl_label = 'TPMS 制造 · 独立网格'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        from . import tpms_manufacturing_jobs as jobs
        self.layout.operator_context = 'INVOKE_DEFAULT'
        self.layout.operator('object.tpms_manufacturing_mesh', icon='MESH_DATA')
        self.layout.operator('object.tpms_manufacturing_mesh_cancel', icon='CANCEL')
        obj = context.active_object
        for job in jobs.JOBS.values():
            if job['prepared'].get('kind') == 'MESH_COPY':
                self.layout.label(text='计算中：'+job['prepared']['source_name'])
        if obj is not None:
            recent = next((job for job in reversed(tuple(jobs.FINISHED.values()))
                           if job['prepared'].get('kind') == 'MESH_COPY' and
                           obj.name in {job['prepared']['source_name'], job['prepared'].get('output_name'),
                                        job.get('result_name')}), None)
            if recent:
                self.layout.label(text='最近网格任务：'+recent['state'])
                if recent['error']:
                    self.layout.label(text=recent['error'][:60], icon='ERROR')
        if obj is None or 'tpms_manufacturing_mesh' not in obj:
            self.layout.label(text='选择材料网格或闭合 CurveSheet 实体')
            return
        try:
            record = json.loads(obj['tpms_manufacturing_mesh'])
            precision = record['precision']
            self.layout.label(text='状态：'+obj.get('tpms_manufacturing_mesh_status', 'CHECK_REQUIRED'))
            self.layout.label(text='参考：'+('来源求值三角形' if record['source_type'] == 'MESH' else '当前 NURBS 面片'))
            self.layout.label(text=f"{record['triangles']} 三角 · {precision['max_edge_mm']:.4g} mm 最大边长")
            qualifier = '估计' if precision.get('precision_kind') == 'SAMPLED_ESTIMATE' else '数值界'
            self.layout.label(text=f"位置{qualifier} {precision['position_bound_mm']:.4g} mm / "
                                   f"法向{qualifier} {precision['normal_bound_degrees']:.4g}°")
            self.layout.label(text='GEOMETRY_ONLY · 壁厚/孔道/生产尚未验收')
            self.layout.operator('object.tpms_manufacturing_mesh_check')
        except (ValueError, KeyError, TypeError):
            self.layout.label(text='制造网格记录无效', icon='ERROR')


classes = (OBJECT_OT_tpms_manufacturing_mesh, OBJECT_OT_tpms_manufacturing_mesh_cancel,
           OBJECT_OT_tpms_manufacturing_mesh_check, VIEW3D_PT_tpms_manufacturing_mesh)
