# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""AM0/AM1: millimetre contracts and non-destructive physical-wall components."""

import hashlib
import json
import math
import time
import uuid

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty
from bpy.types import Operator, Panel
from mathutils import Matrix

from . import tpms, tpms_analysis as analysis, tpms_components as components
from . import tpms_geometry as geometry, tpms_hosts as hosts


VERSION = 2
DEFAULTS = {'version': VERSION, 'total_thickness_mm': 2.0, 'thickness_tolerance_mm': .1,
            'samples_per_cell': 64, 'sample_count': 96, 'seconds_budget': 180.0,
            'memory_budget_mb': 4096, 'precision_mode': 'FIXED', 'position_tolerance_mm': .25,
            'normal_tolerance_degrees': 10.0, 'volume_tolerance_percent': 3.0,
            'convergence_samples': 512}


def options(values=None):
    values = dict(values or {})
    if type(values.get('version')) is int and values['version'] == 1:
        values['version'] = VERSION
    result = {**DEFAULTS, **(values or {})}
    if (result.keys() != DEFAULTS.keys() or type(result['version']) is not int or
            result['version'] != VERSION or result['precision_mode'] not in {'FIXED', 'ADAPTIVE'}):
        raise ValueError('不支持的制造设置版本或字段')
    for key in ('total_thickness_mm', 'thickness_tolerance_mm', 'seconds_budget', 'position_tolerance_mm',
                'normal_tolerance_degrees', 'volume_tolerance_percent'):
        value = result[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(key+' 必须是有限正数')
    if result['thickness_tolerance_mm'] >= result['total_thickness_mm']:
        raise ValueError('厚度容差必须小于总壁厚')
    for key, low, high in (('samples_per_cell', 8, 64), ('sample_count', 32, 1024),
                           ('memory_budget_mb', 1, 32768), ('convergence_samples', 128, 8192)):
        if type(result[key]) is not int or not low <= result[key] <= high:
            raise ValueError(key+' 超出支持范围')
    return result


def unit_contract(context):
    unit = context.scene.unit_settings
    scale = float(unit.scale_length)
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('无效场景长度比例')
    return {'mm_per_blender_unit': scale*1000, 'scene_scale_length': scale,
            'scene_system': unit.system, 'scene_length_unit': unit.length_unit,
            'interpretation': 'SCENE_SCALE' if unit.system != 'NONE' else 'SCENE_SCALE_ASSUMPTION',
            'scene_modified': False}


def source_for(obj):
    """Resolve parameter provenance, never claim to thicken an edited NURBS surface."""
    seen = set()
    while obj is not None:
        pointer = obj.as_pointer()
        if pointer in seen:
            raise ValueError('制造来源形成循环')
        seen.add(pointer)
        if 'tpms_manufacturing' in obj:
            source = obj.get('tpms_manufacturing_source')
            if source is None or source.get('tpms_instance_id') != obj.get('tpms_manufacturing_source_id'):
                raise ValueError('制造中面来源已丢失或身份改变')
            obj = source
        elif 'tpms_reconstruction' in obj:
            from . import tpms_reconstruct
            obj = tpms_reconstruct.source_for(obj)
        elif tpms._is_component(obj):
            if tpms.read_definition(obj)['material_mode'] != 'MIDSURFACE':
                raise ValueError('请选择原始 TPMS 中面；已有材料不能再次当作中面加厚')
            return obj
        else:
            break
    raise ValueError('请选择参数化 TPMS 中面或有完整来源的重建结果')


def signature(source):
    return hashlib.sha256(components.encode({
        'instance': source.get('tpms_instance_id'), 'definition': tpms.read_definition(source),
        'mesh': components.mesh_signature(source.data),
        'matrix': [list(row) for row in source.matrix_world],
        'modifiers': [(modifier.type, modifier.show_viewport, modifier.show_render) for modifier in source.modifiers],
    }).encode()).hexdigest()


def output_signature(output):
    if output is None:
        return None
    return hashlib.sha256(components.encode({
        'mesh': components.mesh_signature(output.data), 'matrix': [list(row) for row in output.matrix_world],
        'definition': tpms.read_definition(output), 'stored_definition': output.get('tpms_definition'),
        'manufacturing': output.get('tpms_manufacturing'),
        'source_id': output.get('tpms_manufacturing_source_id'),
        'modifiers': [(modifier.type, modifier.show_viewport, modifier.show_render) for modifier in output.modifiers],
    }).encode()).hexdigest()


def prepare(context, obj, settings=None, output=None):
    settings = options(settings)
    source = source_for(obj)
    definition = tpms.read_definition(source)
    if definition['host_mode'] != 'NONE' or definition['mapping_mode'] != 'NONE':
        raise ValueError('AM1 首轮只支持无宿主、未随形中面；最终度量加厚仍在计划中')
    if source.modifiers:
        raise ValueError('来源有修改器；请保留参数中面，编辑几何的制造加厚另行绑定')
    if components.mesh_signature(source.data) != source.get('tpms_result_signature'):
        raise ValueError('来源中面已手改，不能静默从旧公式加厚')
    if json.loads(source.get('tpms_report', '{}')).get('quality') != 'FINAL':
        raise ValueError('来源为预览；请先最终重算中面')
    if components.source_signature(source, definition) != source.get('tpms_source_signature'):
        raise ValueError('来源参数或放置已过期；请先最终重算中面')
    if not source.is_editable:
        raise ValueError('需要可编辑的来源组件')
    contract = unit_contract(context)
    definition = {**definition, 'material_mode': 'DISTANCE_BAND',
                  'wall_thickness': settings['total_thickness_mm']/contract['mm_per_blender_unit'],
                  'thickness_gradient': [0.0]*3, 'samples_per_cell': settings['samples_per_cell']}
    definition = tpms.validate_definition(definition)
    hosts.check_component_metric(context, source, definition)
    if output is not None:
        if source_for(output) != source or output.modifiers:
            raise ValueError('输出与中面来源不匹配，或存在未应用的修改器')
        record = json.loads(output['tpms_manufacturing'])
        if (components.mesh_signature(output.data) != record['result_mesh_signature'] or
                [list(row) for row in output.matrix_world] != record['source_matrix_world'] or
                output.get('tpms_definition') != record['result_definition'] or
                tpms._serialize(tpms.read_definition(output)) != record['result_definition']):
            raise ValueError('制造副本已手改；请另建副本，原结果保留')
    return {'version': VERSION, 'settings': settings, 'definition': definition,
            'units': contract, 'source_name': source.name, 'source_id': source['tpms_instance_id'],
            'source_signature': signature(source), 'source_matrix_world': [list(row) for row in source.matrix_world],
            'source_definition': tpms.read_definition(source),
            'output_name': output.name if output else None,
            'output_id': output.get('tpms_manufacturing_id') if output else None,
            'output_signature': output_signature(output)}


def compute(prepared):
    from . import tpms_manufacturing_quality as quality
    prepared = {**prepared, 'settings': options(prepared['settings'])}
    return quality.refine(prepared, _compute_single)


def _compute_single(prepared):
    started = time.monotonic()
    mesh = None
    try:
        definition = prepared['definition']
        settings = options(prepared['settings'])
        mesh, report = geometry.build_mesh(definition)
        if (not report['closed_solid_validated'] or report['empty'] or report['signed_volume'] <= 0 or
                report['degenerate_faces'] or report['orientation_conflicts']):
            raise ValueError('制造距离带未形成有效闭合材料体')
        measured = analysis.thickness_report(mesh, definition, count=settings['sample_count'])
        mm = prepared['units']['mm_per_blender_unit']
        if not measured.get('applicable') or measured.get('samples', 0) < 24:
            raise ValueError('独立厚度有效样本不足；没有把未检查标为通过')
        if measured['max_absolute_error']*mm > settings['thickness_tolerance_mm']:
            raise ValueError(f"采样厚度误差 {measured['max_absolute_error']*mm:.6g} mm 超出容差")
        if time.monotonic()-started > settings['seconds_budget']:
            raise ValueError('制造时间预算耗尽，原结果保留')
        points, _faces = geometry.mesh_arrays(mesh)
        world = points@np.asarray(prepared['source_matrix_world'])[:3, :3].T + np.asarray(
            prepared['source_matrix_world'])[:3, 3]
        record = {'version': VERSION, 'process_profile': 'GEOMETRY_ONLY', 'production_ready': False,
                  'source_id': prepared['source_id'], 'source_signature': prepared['source_signature'],
                  'source_definition': prepared['source_definition'],
                  'source_matrix_world': prepared['source_matrix_world'], 'units': prepared['units'],
                  'settings': settings, 'offset_mode': 'SYMMETRIC_TOTAL_THICKNESS',
                  'result_mesh_signature': components.mesh_signature(mesh),
                  'world_bounds_mm': [(world.min(axis=0)*mm).tolist(), (world.max(axis=0)*mm).tolist()],
                  'volume_mm3': report['signed_volume']*mm**3,
                  'thickness': {**measured, 'length_units': 'MILLIMETERS',
                      **{key: measured[key]*mm for key in ('min_sampled_thickness', 'max_sampled_thickness',
                          'mean_sampled_thickness', 'max_absolute_error', 'rms_error')}},
                  'gates': {'source_material_topology': 'PASSED', 'sampled_source_thickness': 'PASSED',
                            'channels': 'NOT_RUN', 'final_geometry': 'NOT_RUN', 'process': 'NOT_RUN',
                            'export_roundtrip': 'NOT_RUN', 'physical_validation': 'NOT_RUN'},
                  'seconds': time.monotonic()-started}
        report['manufacturing'] = record
        return mesh, report
    except Exception:
        if mesh is not None and mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise


def targets(context, prepared):
    sources = [obj for obj in bpy.data.objects if obj.get('tpms_instance_id') == prepared['source_id']]
    if len(sources) != 1 or not tpms._is_component(sources[0]):
        raise ValueError('制造来源已删除或身份不唯一')
    source = sources[0]
    if signature(source) != prepared['source_signature'] or unit_contract(context) != prepared['units']:
        raise ValueError('制造来源或单位已改变，拒绝旧代次')
    output = None
    if prepared['output_id']:
        outputs = [obj for obj in bpy.data.objects if obj.get('tpms_manufacturing_id') == prepared['output_id']]
        if len(outputs) != 1 or output_signature(outputs[0]) != prepared['output_signature']:
            raise ValueError('制造输出已删除或手改，拒绝旧代次')
        output = outputs[0]
    return source, output


def publish(context, prepared, mesh, report):
    """Take ownership of mesh; a failed publication restores the previous body."""
    output = None
    blank = None
    created = False
    previous = None
    try:
        source, output = targets(context, prepared)
        if components.mesh_signature(mesh) != report['manufacturing']['result_mesh_signature']:
            raise ValueError('制造暂存网格与验收记录不匹配，原结果保留')
        created = output is None
        if created:
            blank = bpy.data.meshes.new('.TPMS manufacturing staging')
            output = bpy.data.objects.new(source.name+' Physical Wall', blank)
            context.collection.objects.link(output)
        previous = (output.data, output.matrix_world.copy(), {key: output[key] for key in output.keys()},
                    components.definition_source(output))
        definition = {**report['manufacturing'].get('evaluated_definition', prepared['definition']), 'definition_id':
                      tpms.read_definition(output)['definition_id'] if not created else str(uuid.uuid4())}
        record = {**report['manufacturing'], 'result_definition': tpms._serialize(definition)}
        report = {**report, 'manufacturing': record}
        output.matrix_world = Matrix(prepared['source_matrix_world'])
        output['tpms_manufacturing'] = components.encode(record)
        output['tpms_manufacturing_id'] = output.get('tpms_manufacturing_id') or str(uuid.uuid4())
        output['tpms_manufacturing_source'] = source
        output['tpms_manufacturing_source_id'] = prepared['source_id']
        output['tpms_manufacturing_status'] = 'GEOMETRY_CURRENT'
        if created:
            output['tpms_instance_id'] = str(uuid.uuid4())
            for material in source.data.materials:
                blank.materials.append(material)
        # Voxel evaluation can carry temporary material slots. commit_result copies
        # the source/previous slots; start with none so their polygon indices hold.
        mesh.materials.clear()
        tpms.commit_result(context, definition, mesh, report, output)
        # Selection changes only after the data and metadata have committed.
        for obj in context.selected_objects:
            obj.select_set(False)
        output.select_set(True)
        context.view_layer.objects.active = output
        return output
    except Exception:
        if output is not None:
            if previous is not None:
                new_source = output.get('tpms_definition_ref')
                if new_source != previous[3] and new_source is not None:
                    bpy.data.objects.remove(new_source, do_unlink=True)
            if created:
                bpy.data.objects.remove(output, do_unlink=True)
            elif previous is not None:
                output.data, output.matrix_world = previous[:2]
                for key in tuple(output.keys()):
                    del output[key]
                for key, value in previous[2].items():
                    output[key] = value
        # commit_result can already have disposed of its failed staging mesh.
        try:
            if mesh.users == 0:
                bpy.data.meshes.remove(mesh)
        except ReferenceError:
            pass
        raise
    finally:
        if blank is not None and blank.users == 0:
            bpy.data.meshes.remove(blank)


def create(context, obj, settings=None, output=None):
    prepared = prepare(context, obj, settings, output)
    mesh, report = compute(prepared)
    return publish(context, prepared, mesh, report)


def status(context, output):
    try:
        record = json.loads(output['tpms_manufacturing'])
        if type(record['version']) is not int or record['version'] not in {1, VERSION}:
            return 'UNSUPPORTED_VERSION'
        source = source_for(output)
        if signature(source) != record['source_signature']:
            return 'SOURCE_STALE'
        if unit_contract(context) != record['units']:
            return 'UNITS_CHANGED'
        if (output.type != 'MESH' or output.modifiers or
                components.mesh_signature(output.data) != record['result_mesh_signature'] or
                [list(row) for row in output.matrix_world] != record['source_matrix_world'] or
                output.get('tpms_definition') != record['result_definition'] or
                tpms._serialize(tpms.read_definition(output)) != record['result_definition']):
            return 'OUTPUT_EDITED'
        return 'GEOMETRY_CURRENT'
    except (ValueError, KeyError, TypeError, ReferenceError):
        return 'SOURCE_MISSING_OR_INVALID'


class OBJECT_OT_tpms_manufacture(Operator):
    bl_idname = 'object.tpms_manufacture'
    bl_label = '生成物理厚壁副本'
    bl_options = {'REGISTER', 'UNDO'}

    total_thickness_mm: FloatProperty(name='总壁厚（mm）', default=2, min=.001)
    thickness_tolerance_mm: FloatProperty(name='采样厚度容差（mm）', default=.1, min=.000001)
    samples_per_cell: IntProperty(name='每单胞分段', default=64, min=8, max=64)
    sample_count: IntProperty(name='独立厚度样本数', default=96, min=32, max=1024)
    seconds_budget: FloatProperty(name='时间预算（秒）', default=180, min=.1, max=3600)
    memory_budget_mb: IntProperty(name='内存预算（MiB）', default=4096, min=1, max=32768)
    precision_mode: EnumProperty(name='精度模式', items=(('FIXED', '固定分段', ''),
        ('ADAPTIVE', '自适应全局加密', '比较逐级网格的位置、内部法向、体积与拓扑；不满足则保留旧结果')),
        default='FIXED')
    position_tolerance_mm: FloatProperty(name='收敛位置容差（mm）', default=.25, min=.000001, precision=5)
    normal_tolerance_degrees: FloatProperty(name='内部法向收敛容差（°）', default=10, min=.01, max=180)
    volume_tolerance_percent: FloatProperty(name='体积收敛容差（%）', default=3, min=.000001, max=100)
    convergence_samples: IntProperty(name='每方向收敛样本', default=512, min=128, max=8192)

    @classmethod
    def poll(cls, context):
        if context.mode != 'OBJECT':
            return False
        try:
            source_for(context.active_object)
            return True
        except (ValueError, KeyError, TypeError, ReferenceError):
            return False

    def invoke(self, context, _event):
        obj = context.active_object
        if 'tpms_manufacturing' in obj:
            settings = options(json.loads(obj['tpms_manufacturing'])['settings'])
            for key in self.__annotations__:
                setattr(self, key, settings[key])
        else:
            source = source_for(obj)
            self.total_thickness_mm = min(tpms.read_definition(source)['cell_size'])*unit_contract(context)[
                'mm_per_blender_unit']*.1
            self.thickness_tolerance_mm = self.total_thickness_mm*.05
        return context.window_manager.invoke_props_dialog(self, width=500)

    def draw(self, context):
        units = unit_contract(context)
        source = source_for(context.active_object)
        size = np.asarray(tpms.read_definition(source)['cell_size'])*units['mm_per_blender_unit']
        self.layout.label(text=f"1 BU = {units['mm_per_blender_unit']:.6g} mm；中面会保留")
        self.layout.label(text='单胞 mm：'+' × '.join(f'{v:g}' for v in size))
        if units['scene_system'] == 'NONE':
            self.layout.label(text='场景未设单位；按当前场景比例解释，请核对尺寸', icon='INFO')
        if 'tpms_reconstruction' in context.active_object:
            self.layout.label(text='使用原始 TPMS 定义；不使用 NURBS 手改几何', icon='INFO')
        for key in self.__annotations__:
            if key in {'position_tolerance_mm', 'normal_tolerance_degrees', 'volume_tolerance_percent',
                       'convergence_samples'} and self.precision_mode == 'FIXED':
                continue
            self.layout.prop(self, key)
        if self.precision_mode == 'ADAPTIVE':
            self.layout.label(text='分段作为上限；有限采样收敛，不含封口法向与局部加密')
        self.layout.label(text='对称总厚度；有限采样验收；尚未通过打印生产验收')

    def execute(self, context):
        try:
            obj = context.active_object
            output = obj if 'tpms_manufacturing' in obj else None
            values = {key: getattr(self, key) for key in self.__annotations__}
            if bpy.app.background:
                create(context, obj, values, output)
            else:
                from . import tpms_manufacturing_jobs
                tpms_manufacturing_jobs.start(context, obj, values, output)
                self.report({'INFO'}, '厚壁副本在后台生成；原中面保留，可取消')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_manufacture_cancel(Operator):
    bl_idname = 'object.tpms_manufacture_cancel'
    bl_label = '取消厚壁生成'

    def execute(self, context):
        from . import tpms_manufacturing_jobs
        try:
            obj = context.active_object
            source = source_for(obj)
            key = obj.get('tpms_manufacturing_id') if 'tpms_manufacturing' in obj else 'CREATE:'+source['tpms_instance_id']
            tpms_manufacturing_jobs.cancel(key)
        except (ValueError, KeyError, TypeError, ReferenceError):
            pass
        return {'FINISHED'}


class OBJECT_OT_tpms_manufacture_check(Operator):
    bl_idname = 'object.tpms_manufacture_check'
    bl_label = '核对制造来源与结果'

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and 'tpms_manufacturing' in context.active_object

    def execute(self, context):
        state = status(context, context.active_object)
        context.active_object['tpms_manufacturing_status'] = state
        self.report({'INFO'}, state)
        return {'FINISHED'}


class OBJECT_OT_tpms_manufacture_audit(Operator):
    bl_idname = 'object.tpms_manufacture_audit'
    bl_label = '核验最终材料体'
    bl_options = {'REGISTER', 'UNDO'}

    require_single_material: BoolProperty(name='要求单一材料分量', default=False)
    seconds_budget: FloatProperty(name='时间预算（秒）', default=180, min=.1, max=3600)
    memory_budget_mb: IntProperty(name='内存预算（MiB）', default=4096, min=1, max=32768)

    @classmethod
    def poll(cls, context):
        return (context.mode == 'OBJECT' and context.active_object is not None and
                context.active_object.type in {'MESH', 'SURFACE'})

    def invoke(self, context, _event):
        if 'tpms_manufacturing_audit' in context.active_object:
            from . import tpms_manufacturing_audit as audit
            settings = audit.options(json.loads(context.active_object['tpms_manufacturing_audit'])['settings'])
            for key in self.__annotations__:
                setattr(self, key, settings[key])
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        self.layout.label(text='检查实际求值网格：封闭、方向、自交、材料分量与内腔')
        self.layout.label(text='不焊接近邻；厚度/孔道/受控 NURBS 三角化仍须另验')
        for key in self.__annotations__:
            self.layout.prop(self, key)

    def execute(self, context):
        from . import tpms_manufacturing_audit as audit, tpms_manufacturing_jobs as jobs
        settings = {key: getattr(self, key) for key in self.__annotations__}
        try:
            if bpy.app.background:
                audit.inspect(context, context.active_object, settings)
            else:
                jobs.start_audit(context, context.active_object, settings)
                self.report({'INFO'}, '最终材料网格在后台核验，可取消；几何保留')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_manufacture_audit_cancel(Operator):
    bl_idname = 'object.tpms_manufacture_audit_cancel'
    bl_label = '取消材料核验'

    def execute(self, context):
        from . import tpms_manufacturing_jobs as jobs
        obj = context.active_object
        if obj:
            jobs.cancel('AUDIT:'+str(obj.get('tpms_manufacturing_audit_id', '')))
        return {'FINISHED'}


class OBJECT_OT_tpms_manufacture_audit_check(Operator):
    bl_idname = 'object.tpms_manufacture_audit_check'
    bl_label = '核对最终核验记录'

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and 'tpms_manufacturing_audit' in context.active_object

    def execute(self, context):
        from . import tpms_manufacturing_audit as audit
        state = audit.status(context, context.active_object)
        context.active_object['tpms_manufacturing_audit_status'] = state
        self.report({'INFO'}, state)
        return {'FINISHED'}


class VIEW3D_PT_tpms_manufacturing(Panel):
    bl_label = 'TPMS 制造 · 物理厚壁'
    bl_idname = 'VIEW3D_PT_tpms_manufacturing'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        from . import tpms_manufacturing_jobs
        self.layout.operator_context = 'INVOKE_DEFAULT'
        self.layout.operator('object.tpms_manufacture', icon='MOD_SOLIDIFY')
        self.layout.operator('object.tpms_manufacture_cancel', icon='CANCEL')
        self.layout.operator('object.tpms_manufacture_audit', icon='CHECKMARK')
        self.layout.operator('object.tpms_manufacture_audit_cancel', icon='CANCEL')
        obj = context.active_object
        if not OBJECT_OT_tpms_manufacture.poll(context):
            self.layout.label(text='对象模式选择参数 TPMS 中面或其重建结果')
        for job in tpms_manufacturing_jobs.JOBS.values():
            self.layout.label(text='计算中：'+job['prepared']['source_name'])
        if obj is not None:
            recent = next((job for job in reversed(tuple(tpms_manufacturing_jobs.FINISHED.values()))
                           if obj.name in {job['prepared']['source_name'], job['prepared'].get('output_name'),
                                           job.get('result_name')}), None)
            if recent:
                self.layout.label(text='最近任务：'+recent['state'])
                if recent['error']:
                    self.layout.label(text=recent['error'][:70], icon='ERROR')
        if obj is not None and 'tpms_manufacturing_audit' in obj:
            box = self.layout.box()
            try:
                final = json.loads(obj['tpms_manufacturing_audit'])
                box.label(text='最终材料网格：'+obj.get('tpms_manufacturing_audit_status', 'CHECK_REQUIRED'))
                box.label(text=f"材料分量 {final['checks'].get('material_components', 0)} / "
                               f"内腔 {final['checks'].get('cavity_shells', 0)}")
                if final['errors']:
                    box.label(text=final['errors'][0][:70], icon='ERROR')
                box.operator('object.tpms_manufacture_audit_check')
            except (ValueError, KeyError, TypeError):
                box.label(text='最终材料核验记录无效', icon='ERROR')
        if obj is None or 'tpms_manufacturing' not in obj:
            return
        try:
            record = json.loads(obj['tpms_manufacturing'])
            measured = record['thickness']
            self.layout.label(text=f"总壁厚 {record['settings']['total_thickness_mm']:g} mm · 对称")
            self.layout.label(text=f"采样 {measured['min_sampled_thickness']:.4g}–"
                                   f"{measured['max_sampled_thickness']:.4g} mm / {measured['samples']} 点")
            self.layout.label(text='状态：'+obj.get('tpms_manufacturing_status', 'CHECK_REQUIRED'))
            sampling = record.get('sampling')
            if sampling:
                self.layout.label(text=f"收敛 {sampling['state']} · 实际 {sampling['evaluated_samples_per_cell']} 分段")
            self.layout.label(text='GEOMETRY_ONLY · 孔道/工艺/生产尚未验收')
            self.layout.operator('object.tpms_manufacture_check')
        except (ValueError, KeyError, TypeError):
            self.layout.label(text='制造记录无效', icon='ERROR')


@persistent
def _changed(_scene, depsgraph):
    changed = {update.id.original for update in depsgraph.updates}
    if not changed:
        return
    for obj in bpy.data.objects:
        from . import tpms_manufacturing_mesh
        relevant = tpms_manufacturing_mesh.relevant_changes(bpy.context, obj, changed) if any(
            name in obj for name in ('tpms_final_inspection', 'tpms_production_release')) else False
        if 'tpms_final_inspection' in obj:
            from . import tpms_manufacturing_inspect as inspection
            state = obj.get('tpms_final_inspection_status')
            if relevant and state in {'SCREENED', 'FAILED', 'INCOMPLETE'} and inspection.status(bpy.context, obj, depsgraph) != state:
                obj['tpms_final_inspection_status'] = 'CHECK_REQUIRED'
        if relevant and 'tpms_production_release' in obj and obj.get('tpms_production_status') in {'RELEASED', 'HOLD'}:
            from . import tpms_manufacturing_release as release
            if not release.current(bpy.context, obj, depsgraph):
                obj['tpms_production_status'] = 'CHECK_REQUIRED'
        if 'tpms_manufacturing_mesh' in obj:
            from . import tpms_manufacturing_mesh
            tpms_manufacturing_mesh.invalidate(bpy.context, obj, changed, depsgraph)
        if 'tpms_manufacturing_audit' in obj:
            from . import tpms_manufacturing_audit as audit
            state = obj.get('tpms_manufacturing_audit_status')
            upstream = obj.get('tpms_manufacturing_source')
            relevant = (obj in changed or obj.data in changed or _scene in changed or
                        (upstream is not None and (upstream in changed or upstream.data in changed or
                         upstream.get('tpms_definition_ref') in changed)))
            if relevant and state in {'PASSED', 'FAILED'} and audit.status(bpy.context, obj, depsgraph) != state:
                obj['tpms_manufacturing_audit_status'] = 'CHECK_REQUIRED'
        if 'tpms_manufacturing' not in obj:
            continue
        source = obj.get('tpms_manufacturing_source')
        if (source is None or source in changed or source.data in changed or obj in changed or
                obj.data in changed or source.get('tpms_definition_ref') in changed or
                obj.get('tpms_definition_ref') in changed or _scene in changed):
            # Writing a check result itself tags the object for an update. Only
            # invalidate real changes, not that notification or display changes.
            if (obj.get('tpms_manufacturing_status') == 'GEOMETRY_CURRENT' and
                    status(bpy.context, obj) != 'GEOMETRY_CURRENT'):
                obj['tpms_manufacturing_status'] = 'CHECK_REQUIRED'


@persistent
def _loaded(_dummy):
    for obj in bpy.data.objects:
        if 'tpms_manufacturing' in obj:
            obj['tpms_manufacturing_status'] = 'CHECK_REQUIRED'
        if 'tpms_manufacturing_audit' in obj:
            obj['tpms_manufacturing_audit_status'] = 'CHECK_REQUIRED'
        if 'tpms_manufacturing_mesh' in obj:
            obj['tpms_manufacturing_mesh_status'] = 'CHECK_REQUIRED'
        if 'tpms_final_inspection' in obj:
            obj['tpms_final_inspection_status'] = 'CHECK_REQUIRED'
        if 'tpms_production_release' in obj:
            obj['tpms_production_status'] = 'CHECK_REQUIRED'


def register():
    for handlers, handler in ((bpy.app.handlers.depsgraph_update_post, _changed),
                              (bpy.app.handlers.load_post, _loaded)):
        if handler not in handlers:
            handlers.append(handler)


def unregister():
    for handlers, handler in ((bpy.app.handlers.depsgraph_update_post, _changed),
                              (bpy.app.handlers.load_post, _loaded)):
        if handler in handlers:
            handlers.remove(handler)


from .tpms_manufacturing_mesh import classes as manufacturing_mesh_classes
from .tpms_manufacturing_inspect import classes as inspection_classes
from .tpms_manufacturing_release import classes as release_classes


classes = (OBJECT_OT_tpms_manufacture, OBJECT_OT_tpms_manufacture_cancel,
           OBJECT_OT_tpms_manufacture_check, OBJECT_OT_tpms_manufacture_audit,
           OBJECT_OT_tpms_manufacture_audit_cancel, OBJECT_OT_tpms_manufacture_audit_check,
           VIEW3D_PT_tpms_manufacturing) + manufacturing_mesh_classes + inspection_classes + release_classes
