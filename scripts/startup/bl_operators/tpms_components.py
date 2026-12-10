# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""TPMS shared definitions, atomic batches, assets, dependencies and mesh copies."""

import hashlib
import json
import os
import uuid

import bmesh
import bpy
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, FloatVectorProperty, StringProperty
from bpy.types import Operator

from . import math_visualization as mv
from . import tpms_geometry as geo
from . import tpms_hosts as hosts


def api():
    from . import tpms
    return tpms


def encode(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def mesh_signature(mesh):
    points, faces = geo.mesh_arrays(mesh)
    return hashlib.sha256(points.tobytes()+faces.tobytes()).hexdigest()


def definition_source(obj):
    source = obj.get('tpms_definition_ref')
    if source is None:
        if obj.get('tpms_definition_ref_id'):
            raise mv.MathPlotError('共享定义已删除或缺失，原几何保留')
        return None
    definition = api().validate_definition(json.loads(source.get('tpms_shared_definition', '{}')))
    if definition['definition_id'] != obj.get('tpms_definition_ref_id'):
        raise mv.MathPlotError('共享定义身份已改变，原几何保留')
    return source


def effective_definition(obj):
    source = definition_source(obj)
    stored = json.loads(source['tpms_shared_definition'] if source else obj['tpms_definition'])
    overrides = json.loads(obj.get('tpms_overrides', '{}')) if source else {}
    if {'schema_version', 'definition_id'} & overrides.keys():
        raise mv.MathPlotError('实例覆盖不能修改版本或定义身份')
    return api().validate_definition({**stored, **overrides})


def source_signature(obj, definition, preview=False):
    record = {'definition': definition, 'quality': 'PREVIEW' if preview else 'FINAL',
              'transform': [list(row) for row in obj.matrix_world] if obj else None}
    for key, needed in (('tpms_host', definition['host_mode'] != 'NONE'),
                        ('tpms_mapping', definition['mapping_mode'] == 'SURFACE')):
        if needed:
            source = hosts.source_for(obj, key)
            hosts.check_dependency(obj, source)
            record[key] = [hosts.identity(source, create=False), hosts.signature(source)]
    return hashlib.sha256(encode(record).encode()).hexdigest()


def committed(obj, definition, report):
    source = definition_source(obj)
    if source is None:
        source = bpy.data.objects.new('TPMS Definition '+definition['preset'], None)
        bpy.context.scene.collection.objects.link(source)
        source.empty_display_type = 'PLAIN_AXES'
        source.hide_render = True
        source.hide_set(True)
        source['tpms_shared_definition'] = encode(definition)
        obj['tpms_definition_ref'] = source
        obj['tpms_definition_ref_id'] = definition['definition_id']
    baseline = api().validate_definition(json.loads(source['tpms_shared_definition']))
    obj['tpms_overrides'] = encode({key: value for key, value in definition.items() if baseline.get(key) != value})
    obj['tpms_source_signature'] = source_signature(obj, definition, report.get('quality') == 'PREVIEW')
    obj['tpms_result_signature'] = mesh_signature(obj.data)
    obj['tpms_stale'] = False
    if 'tpms_auto_update' not in obj:
        obj['tpms_auto_update'] = False


def shared_instances(source):
    return [obj for obj in bpy.data.objects if obj.get('tpms_definition_ref') == source and
            'tpms_definition' in obj]


def update_shared(context, obj, definition):
    tpms = api()
    source = definition_source(obj)
    if source is None:
        raise mv.MathPlotError('组件尚未建立共享定义')
    definition = tpms.validate_definition(definition)
    old = json.loads(source['tpms_shared_definition'])
    if old['definition_id'] != definition['definition_id']:
        raise mv.MathPlotError('共享定义身份不能替换')
    staged = []
    try:
        for instance in shared_instances(source):
            effective = tpms.validate_definition({**definition, **json.loads(instance.get('tpms_overrides', '{}'))})
            mesh, report = tpms.compute_result(context, effective, instance)
            staged.append((instance, effective, mesh, report))
        # All results are computed before the first object changes.
        backups = [(instance, instance.data, {key: instance[key] for key in instance.keys()
                    if key.startswith('tpms_')}) for instance, *_ in staged]
        source['tpms_shared_definition'] = encode(definition)
        try:
            for instance, effective, mesh, report in staged:
                tpms.commit_result(context, effective, mesh, report, instance)
        except Exception:
            source['tpms_shared_definition'] = encode(old)
            for instance, data, props in backups:
                instance.data = data
                for key in list(instance.keys()):
                    if key.startswith('tpms_') and key not in props:
                        del instance[key]
                for key, value in props.items():
                    instance[key] = value
            raise
    finally:
        for _, _, mesh, _ in staged:
            try:
                if mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            except ReferenceError:
                pass  # A failed commit has already disposed of its own staging mesh.
    return len(staged)


def duplicate_component(context, obj, *, independent=False, editable=False):
    if 'tpms_definition' not in obj:
        raise mv.MathPlotError('请选择 TPMS 生成器')
    copy = obj.copy()
    copy.data = obj.data.copy()
    context.collection.objects.link(copy)
    copy.name = obj.name + (' Edit' if editable else ' Instance')
    if editable:
        snapshot = obj['tpms_definition']
        for key in list(copy.keys()):
            if key.startswith('tpms_'):
                del copy[key]
        copy['tpms_editable_copy'] = True
        copy['tpms_origin_instance_id'] = obj['tpms_instance_id']
        copy['tpms_origin_definition'] = snapshot
        copy['tpms_origin_revision'] = obj.get('tpms_revision', 0)
    else:
        copy['tpms_instance_id'] = str(uuid.uuid4())
        if independent:
            definition = effective_definition(obj)
            definition['definition_id'] = str(uuid.uuid4())
            for key in ('tpms_definition_ref', 'tpms_definition_ref_id', 'tpms_overrides'):
                if key in copy:
                    del copy[key]
            copy['tpms_definition'] = encode(definition)
            committed(copy, definition, json.loads(copy['tpms_report']))
    for selected in context.selected_objects:
        selected.select_set(False)
    copy.select_set(True)
    context.view_layer.objects.active = copy
    return copy


def topology_edit(context, obj, action, voxel=.15):
    if not obj or not obj.get('tpms_editable_copy'):
        raise mv.MathPlotError('拓扑操作需要独立编辑副本；请先烘焙副本')
    old = obj.data
    mesh = old.copy()
    previous = {key: obj[key] for key in ('tpms_topology_report', 'tpms_edit_history') if key in obj}
    try:
        if action in {'SUBDIVIDE', 'BRIDGE', 'HANDLE'}:
            bm = bmesh.new()
            bm.from_mesh(mesh)
            try:
                if action == 'SUBDIVIDE':
                    edges = [edge for edge in bm.edges if edge.select] or list(bm.edges)
                    bmesh.ops.subdivide_edges(bm, edges=edges, cuts=1, use_grid_fill=True)
                elif action == 'BRIDGE':
                    edges = [edge for edge in bm.edges if edge.select and edge.is_boundary]
                    if not edges:
                        raise mv.MathPlotError('桥接需要选择两条开放边环')
                    pending, loops = set(edges), []
                    while pending:
                        todo, loop = [pending.pop()], set()
                        while todo:
                            edge = todo.pop()
                            loop.add(edge)
                            for vert in edge.verts:
                                neighbors = [item for item in vert.link_edges if item in pending]
                                for item in neighbors:
                                    pending.remove(item)
                                    todo.append(item)
                        loops.append(loop)
                    if len(loops) != 2 or len(loops[0]) != len(loops[1]) or any(
                            sum(v in edge.verts for edge in edges) != 2 for v in {v for e in edges for v in e.verts}):
                        raise mv.MathPlotError('桥接需要两条边数相同、无分叉的闭合开放边环')
                    bmesh.ops.bridge_loops(bm, edges=edges, use_pairs=False)
                else:
                    faces = [face for face in bm.faces if face.select]
                    if len(faces) != 2 or set(faces[0].verts) & set(faces[1].verts):
                        raise mv.MathPlotError('孔柄需要选择两个互不接触且边数相同的面')
                    if len(faces[0].verts) != len(faces[1].verts):
                        raise mv.MathPlotError('孔柄的两端面必须有相同边数')
                    # Inset two openings first: directly bridging the original face
                    # perimeters can duplicate existing side faces (e.g. a cuboid).
                    # The inset rims remain on the original surface and the bridge
                    # forms the tunnel wall. Intersections reject the entire edit.
                    inner_rings = []
                    for face in faces:
                        outer = list(face.verts)
                        center = face.calc_center_median()
                        inner = [bm.verts.new(center+(vert.co-center)*.6) for vert in outer]
                        inner_rings.append(inner)
                        for i in range(len(outer)):
                            j = (i+1) % len(outer)
                            bm.faces.new((outer[i], outer[j], inner[j], inner[i]))
                    bmesh.ops.delete(bm, geom=faces, context='FACES_ONLY')
                    edges = [bm.edges.get((ring[i], ring[(i+1) % len(ring)]))
                             for ring in inner_rings for i in range(len(ring))]
                    bmesh.ops.bridge_loops(bm, edges=edges, use_pairs=False)
                bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
                bm.to_mesh(mesh)
            finally:
                bm.free()
        elif action == 'DUAL':
            graph = geo.Graph()
            try:
                dual = graph.node('GeometryNodeDualMesh')
                graph.link(graph.mesh_input(mesh), dual.inputs['Mesh'])
                result = graph.evaluate(dual.outputs['Dual Mesh'], 'TPMS dual copy')
            finally:
                graph.close()
            bpy.data.meshes.remove(mesh)
            mesh = result
        elif action == 'REMESH':
            temp = bpy.data.objects.new('.TPMS remesh', mesh)
            context.collection.objects.link(temp)
            try:
                modifier = temp.modifiers.new('TPMS voxel remesh', 'REMESH')
                modifier.mode = 'VOXEL'
                modifier.voxel_size = voxel
                modifier.use_smooth_shade = False
                depsgraph = context.evaluated_depsgraph_get()
                result = bpy.data.meshes.new_from_object(temp.evaluated_get(depsgraph), depsgraph=depsgraph)
            finally:
                bpy.data.objects.remove(temp, do_unlink=True)
            bpy.data.meshes.remove(mesh)
            mesh = result
        else:
            raise mv.MathPlotError('未知拓扑操作')
        report = geo.diagnose_mesh(mesh)
        if report['empty'] or report['degenerate_faces'] or report['nonmanifold_edges'] or report['self_intersections']:
            raise mv.MathPlotError('编辑结果退化、非流形或自交；旧副本保留')
        history = json.loads(obj.get('tpms_edit_history', '[]'))
        history.append({'operation': action, 'voxel_size': voxel, 'faces': report['face_count']})
        report_text, history_text = encode(report), encode(history)
        obj.data = mesh
        obj['tpms_topology_report'] = report_text
        obj['tpms_edit_history'] = history_text
        return report
    except Exception:
        obj.data = old
        for key in ('tpms_topology_report', 'tpms_edit_history'):
            if key in previous:
                obj[key] = previous[key]
            elif key in obj:
                del obj[key]
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise


class OBJECT_OT_tpms_component_action(Operator):
    bl_idname = 'object.tpms_component_action'
    bl_label = 'TPMS 组件操作'
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(items=(('INSTANCE', '共享实例', ''), ('INDEPENDENT', '独立定义副本', ''),
        ('RESET_OVERRIDES', '恢复定义参数', ''), ('PUBLISH', '发布当前参数到共享定义', ''),
        ('BAKE', '烘焙编辑副本', ''), ('ASSET', '标记组件资产', ''), ('UPDATE', '更新依赖结果', '')))

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.active_object and 'tpms_definition' in context.active_object

    def execute(self, context):
        obj, tpms = context.active_object, api()
        try:
            if self.action in {'INSTANCE', 'INDEPENDENT', 'BAKE'}:
                duplicate_component(context, obj, independent=self.action == 'INDEPENDENT', editable=self.action == 'BAKE')
            elif self.action == 'ASSET':
                obj.asset_mark()
                obj.asset_data.description = 'TPMS 参数组件；拖入后可编辑参数，绑定来源保存在组件依赖中'
            elif self.action == 'PUBLISH':
                definition = effective_definition(obj)
                source = definition_source(obj)
                overrides = obj.get('tpms_overrides', '{}')
                obj['tpms_overrides'] = '{}'
                try:
                    count = update_shared(context, obj, definition)
                except Exception:
                    obj['tpms_overrides'] = overrides
                    raise
                self.report({'INFO'}, f'已更新 {count} 个共享实例；其余实例覆盖保留')
            elif self.action == 'RESET_OVERRIDES':
                definition = tpms.validate_definition(json.loads(definition_source(obj)['tpms_shared_definition']))
                tpms.apply_definition(context, definition, obj)
            else:
                tpms.apply_definition(context, effective_definition(obj), obj)
            if not self.options.is_invoke and not bpy.app.background:
                bpy.ops.ed.undo_push(message='TPMS component action')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_bind(Operator):
    bl_idname = 'object.tpms_bind'
    bl_label = '绑定 TPMS 来源'
    bl_options = {'REGISTER', 'UNDO'}
    source_name: StringProperty(name='宿主/映射对象')
    mapping: BoolProperty(name='作为 NURBS 随形来源', default=False)
    attachment: BoolProperty(name='开放片贴附', default=False)
    clear: BoolProperty(name='解除此来源绑定', default=False)

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.active_object and 'tpms_definition' in context.active_object

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=420)

    def draw(self, context):
        self.layout.prop_search(self, 'source_name', bpy.data, 'objects')
        self.layout.prop(self, 'mapping')
        self.layout.prop(self, 'attachment')
        self.layout.prop(self, 'clear')

    def execute(self, context):
        obj, tpms = context.active_object, api()
        source = bpy.data.objects.get(self.source_name)
        key = 'tpms_mapping' if self.mapping else 'tpms_host'
        old = {name: obj[name] for name in (key, key+'_id') if name in obj}
        try:
            if source is None and not self.clear:
                raise mv.MathPlotError('请选择存在的来源对象')
            if self.clear:
                for name in (key, key+'_id'):
                    if name in obj:
                        del obj[name]
            else:
                hosts.check_dependency(obj, source)
                obj[key], obj[key+'_id'] = source, hosts.identity(source)
            definition = effective_definition(obj)
            definition['mapping_mode' if self.mapping else 'host_mode'] = (
                'NONE' if self.clear else 'SURFACE' if self.mapping else 'ATTACH' if self.attachment else 'FILL')
            tpms.apply_definition(context, definition, obj)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            for name in (key, key+'_id'):
                if name in old:
                    obj[name] = old[name]
                elif name in obj:
                    del obj[name]
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_calibrate_density(Operator):
    bl_idname = 'object.tpms_calibrate_density'
    bl_label = '标定 TPMS 材料体积分数'
    bl_options = {'REGISTER', 'UNDO'}
    target: FloatProperty(name='目标材料体积分数', default=.3, min=.01, max=.99)
    spatial: BoolProperty(name='空间渐变目标（局部单胞均匀化近似）', default=False)
    gradient: FloatVectorProperty(name='材料体积分数总变化 XYZ', size=3, default=(.2, 0, 0))

    @classmethod
    def poll(cls, context):
        return context.active_object and 'tpms_definition' in context.active_object

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        try:
            obj = context.active_object
            definition, report = (geo.calibrate_spatial_density(effective_definition(obj), self.target, self.gradient)
                                  if self.spatial else geo.calibrate_density(effective_definition(obj), self.target))
            if not report['converged']:
                raise mv.MathPlotError('密度标定未收敛，原参数保留')
            api().apply_definition(context, definition, obj)
            obj['tpms_density_calibration'] = encode(report)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_topology(Operator):
    bl_idname = 'object.tpms_topology'
    bl_label = 'TPMS 编辑副本拓扑'
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(items=tuple((name, label, '') for name, label in (
        ('BRIDGE', '桥接边环'), ('HANDLE', '连接孔柄'), ('SUBDIVIDE', '细分'),
        ('DUAL', '对偶'), ('REMESH', '体素重网格'), ('DIAGNOSE', '拓扑统计'))))
    voxel_size: FloatProperty(name='重网格体素尺寸', default=.15, min=.001, unit='LENGTH')

    @classmethod
    def poll(cls, context):
        return context.active_object and context.active_object.get('tpms_editable_copy', False)

    def execute(self, context):
        obj = context.active_object
        edit_mode = obj.mode == 'EDIT'
        try:
            if edit_mode:
                bpy.ops.object.mode_set(mode='OBJECT')
            report = (geo.diagnose_mesh(obj.data) if self.action == 'DIAGNOSE' else
                      topology_edit(context, obj, self.action, self.voxel_size))
            obj['tpms_topology_report'] = encode(report)
            self.report({'INFO'}, f"{report['face_count']} 三角面；{report['boundary_edges']} 开放边；"
                        f"{report['connected_components']} 分量")
            return {'FINISHED'}
        except (ValueError, RuntimeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            if edit_mode:
                bpy.ops.object.mode_set(mode='EDIT')


class OBJECT_OT_tpms_export(Operator):
    bl_idname = 'object.tpms_export'
    bl_label = '导出 TPMS 组件'
    filepath: StringProperty(subtype='FILE_PATH')
    format: EnumProperty(items=(('JSON', '参数与来源 JSON', ''), ('BLEND', '可编辑组件 .blend', ''),
                               ('STL', 'STL 网格', ''), ('OBJ', 'OBJ 网格', '')))

    @classmethod
    def poll(cls, context):
        return context.active_object and ('tpms_definition' in context.active_object or
                                         context.active_object.get('tpms_editable_copy'))

    def invoke(self, context, _event):
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        obj = context.active_object
        try:
            if not self.filepath:
                raise mv.MathPlotError('请指定输出文件')
            if self.format == 'JSON':
                payload = {'format': 'TPMS_COMPONENT', 'version': 1,
                           'definition': effective_definition(obj) if 'tpms_definition' in obj else
                                         json.loads(obj['tpms_origin_definition']),
                           'matrix_world': [list(row) for row in obj.matrix_world],
                           'report': json.loads(obj.get('tpms_report', obj.get('tpms_topology_report', '{}'))),
                           'sources': {key: {'name': obj[key].name, 'id': hosts.identity(obj[key], create=False),
                                            'signature': hosts.signature(obj[key])}
                                       for key in ('tpms_host', 'tpms_mapping') if obj.get(key)}}
                with open(self.filepath, 'w', encoding='utf8') as stream:
                    json.dump(payload, stream, ensure_ascii=False, indent=2, allow_nan=False)
            elif self.format == 'BLEND':
                bpy.data.libraries.write(self.filepath, {obj}, fake_user=True)
            else:
                selected = list(context.selected_objects)
                for item in selected:
                    item.select_set(False)
                obj.select_set(True)
                try:
                    if self.format == 'STL':
                        bpy.ops.wm.stl_export(filepath=self.filepath, export_selected_objects=True)
                    else:
                        bpy.ops.wm.obj_export(filepath=self.filepath, export_selected_objects=True)
                finally:
                    obj.select_set(False)
                    for item in selected:
                        item.select_set(True)
            return {'FINISHED'}
        except (ValueError, RuntimeError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_import(Operator):
    bl_idname = 'object.tpms_import'
    bl_label = '导入 TPMS 参数/组件资产'
    bl_options = {'REGISTER', 'UNDO'}
    filepath: StringProperty(subtype='FILE_PATH')

    def invoke(self, context, _event):
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        created = None
        before_objects, before_meshes = set(bpy.data.objects), set(bpy.data.meshes)
        selected, active = list(context.selected_objects), context.view_layer.objects.active
        try:
            if self.filepath.lower().endswith('.blend'):
                with bpy.data.libraries.load(self.filepath) as (source, target):
                    target.objects = source.objects
                objects = target.objects
                components_to_commit = []
                for obj in objects:
                    if obj is None:
                        continue
                    context.collection.objects.link(obj)
                    if 'tpms_shared_definition' in obj:
                        obj.hide_set(True)
                    if 'tpms_definition' in obj:
                        obj['tpms_instance_id'] = str(uuid.uuid4())
                        components_to_commit.append(obj)
                        created = obj
                if created is None:
                    raise mv.MathPlotError('文件中没有 TPMS 组件')
                for obj in objects:
                    if obj and obj.get('tpms_source_id'):
                        identifier = str(uuid.uuid4())
                        obj['tpms_source_id'] = identifier
                        for owner in objects:
                            for key in ('tpms_host', 'tpms_mapping'):
                                if owner and owner.get(key) == obj:
                                    owner[key+'_id'] = identifier
                for obj in components_to_commit:
                    committed(obj, effective_definition(obj), json.loads(obj['tpms_report']))
            else:
                with open(self.filepath, encoding='utf8') as stream:
                    payload = json.load(stream)
                if payload.get('format') != 'TPMS_COMPONENT' or payload.get('version') != 1:
                    raise mv.MathPlotError('不支持的 TPMS 参数文件')
                definition = api().validate_definition(payload['definition'])
                sources = {}
                for key, metadata in payload.get('sources', {}).items():
                    if key not in {'tpms_host', 'tpms_mapping'}:
                        raise mv.MathPlotError('未知 TPMS 来源类型')
                    matches = [obj for obj in bpy.data.objects if metadata.get('id') and
                               hosts.identity(obj, create=False) == metadata['id']]
                    if len(matches) != 1:
                        raise mv.MathPlotError('导入来源缺失或身份不唯一，请先载入宿主资产')
                    sources[key] = matches[0]
                matrix = np_matrix(payload['matrix_world'])
                # Staging is synchronous: any failure removes every new ID and
                # restores the selection before returning to the event loop.
                seed = {**definition, 'host_mode': 'NONE', 'mapping_mode': 'NONE'}
                created = api().apply_definition(context, seed)
                definition['definition_id'] = effective_definition(created)['definition_id']
                created.matrix_world = matrix
                for key, source in sources.items():
                    created[key], created[key+'_id'] = source, hosts.identity(source)
                context.view_layer.update()
                api().apply_definition(context, definition, created)
            for selected in context.selected_objects:
                selected.select_set(False)
            created.select_set(True)
            context.view_layer.objects.active = created
            return {'FINISHED'}
        except (ValueError, RuntimeError, OSError, KeyError, TypeError) as exc:
            for obj in set(bpy.data.objects)-before_objects:
                bpy.data.objects.remove(obj, do_unlink=True)
            for mesh in set(bpy.data.meshes)-before_meshes:
                if mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            for obj in selected:
                obj.select_set(True)
            context.view_layer.objects.active = active
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


def np_matrix(value):
    import numpy as np
    from mathutils import Matrix
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all() or abs(np.linalg.det(matrix[:3, :3])) < 1e-12:
        raise mv.MathPlotError('组件变换矩阵无效或奇异')
    if not np.allclose(matrix[3], [0, 0, 0, 1]):
        raise mv.MathPlotError('组件变换必须是仿射矩阵')
    return Matrix(matrix.tolist())


def refresh_stale():
    repair_scene_identities()
    for obj in list(bpy.data.objects):
        if 'tpms_definition' not in obj or obj.get('tpms_transient'):
            continue
        try:
            definition = effective_definition(obj)
            expected = source_signature(obj, definition, json.loads(obj['tpms_report']).get('quality') == 'PREVIEW')
            obj['tpms_stale'] = expected != obj.get('tpms_source_signature')
            if obj.get('tpms_auto_update') and obj['tpms_stale']:
                from . import tpms_jobs
                if obj.name not in tpms_jobs.JOBS:
                    prior = tpms_jobs.FINISHED.get(obj.name, {})
                    if not (prior.get('state') in {'FAILED', 'BUDGET_EXCEEDED'} and prior.get('signature') == expected):
                        tpms_jobs.start_job(bpy.context, obj, definition, preview=False, automatic=True)
        except (ValueError, RuntimeError, ReferenceError, KeyError) as exc:
            obj['tpms_stale'] = True
            obj['tpms_dependency_error'] = str(exc)
    return 1.0


def repair_scene_identities():
    """Blender's ordinary duplicate/asset append also copies ID properties."""
    instances, sources = set(), set()
    for obj in bpy.data.objects:
        if not obj.is_editable:
            continue
        if 'tpms_definition' in obj:
            identifier = obj.get('tpms_instance_id')
            if not identifier or identifier in instances:
                obj['tpms_instance_id'] = identifier = str(uuid.uuid4())
            instances.add(identifier)
        identifier = obj.get('tpms_source_id')
        if identifier:
            if identifier in sources:
                replacement = str(uuid.uuid4())
                obj['tpms_source_id'] = replacement
                for owner in bpy.data.objects:
                    for key in ('tpms_host', 'tpms_mapping'):
                        if owner.is_editable and owner.get(key) == obj and owner.get(key+'_id') == identifier:
                            owner[key+'_id'] = replacement
                identifier = replacement
            sources.add(identifier)


@persistent
def load_post(_dummy):
    from . import tpms_jobs
    tpms_jobs.cancel_all()
    repair_scene_identities()
    if not bpy.app.background and not bpy.app.timers.is_registered(refresh_stale):
        bpy.app.timers.register(refresh_stale, first_interval=1.0, persistent=True)


def register():
    if load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(load_post)
    # Startup registration runs under _RestrictData. Access scene IDs only from
    # load_post or a timer after the application has finished loading its file.
    if not bpy.app.background and not bpy.app.timers.is_registered(refresh_stale):
        bpy.app.timers.register(refresh_stale, first_interval=1.0, persistent=True)
    for handlers in (bpy.app.handlers.load_pre, bpy.app.handlers.exit_pre, bpy.app.handlers.save_pre):
        if cancel_pending not in handlers:
            handlers.append(cancel_pending)


def unregister():
    from . import tpms_jobs
    tpms_jobs.cancel_all()
    if load_post in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(load_post)
    if bpy.app.timers.is_registered(refresh_stale):
        bpy.app.timers.unregister(refresh_stale)
    for handlers in (bpy.app.handlers.load_pre, bpy.app.handlers.exit_pre, bpy.app.handlers.save_pre):
        if cancel_pending in handlers:
            handlers.remove(cancel_pending)


@persistent
def cancel_pending(_dummy):
    from . import tpms_jobs, tpms_interaction
    for session in list(tpms_interaction.SESSIONS.values()):
        session._close(bpy.context)
    tpms_jobs.cancel_all()


classes = (OBJECT_OT_tpms_component_action, OBJECT_OT_tpms_bind, OBJECT_OT_tpms_calibrate_density,
           OBJECT_OT_tpms_topology, OBJECT_OT_tpms_export, OBJECT_OT_tpms_import)
