# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Viewport-scoped native View Chips with staged preview, picking and one undo commit."""

import copy
import math
import time
import uuid

import blf
import bpy
import gpu
from bpy.types import GizmoGroup, Operator
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Matrix, Vector

from . import math_visualization as mv
from . import tpms, tpms_components as components, tpms_hosts as hosts, tpms_jobs as jobs

SESSIONS = {}


def viewport(context):
    return mv._math_pick_viewport_key(context.window, context.area)


def fields(session):
    if session._page:
        return [(key, axis, label+' '+name, .03 if key == 'location' else math.pi/180)
                for key, label in (('location', '世界位置'), ('rotation', '世界旋转 rad'))
                for axis, name in enumerate('XYZ')]
    result = [('material_mode', None, '材料模式 ←/→', 1)]
    for key, label, step in (('cell_size', '单胞长度', .02), ('cell_count', '单胞数量', 1),
                              ('phase', '相位 rad', math.pi/180)):
        result.extend((key, axis, label+' '+name, step) for axis, name in enumerate('XYZ'))
    width = 'wall_thickness' if session._definition['material_mode'] == 'DISTANCE_BAND' else 'band_width'
    result.extend((('level', None, '等值 c', .02),
                   (width, None, '物理壁厚' if width == 'wall_thickness' else '无量纲半带宽 b', .02),
                   ('samples_per_cell', None, '最终每单胞分段', 1)))
    return result


def field_value(session, field):
    key, axis, *_ = field
    if key == 'location':
        return session._work.matrix_world.translation[axis]
    if key == 'rotation':
        return session._work.matrix_world.to_euler()[axis]
    value = session._definition[key]
    return value if axis is None else value[axis]


class VIEW3D_GGT_tpms_chips(GizmoGroup):
    bl_idname = 'VIEW3D_GGT_tpms_chips'
    bl_label = 'TPMS View Chips'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'
    bl_options = {'PERSISTENT', 'SHOW_MODAL_ALL'}

    @classmethod
    def poll(cls, context):
        return viewport(context) in SESSIONS

    def setup(self, _context):
        self._chips = []
        for _ in range(13):
            chip = self.gizmos.new('GIZMO_GT_view_chip')
            chip.use_script_text = True
            chip.hide_select = True
            chip.use_draw_modal = True
            self._chips.append(chip)

    def draw_prepare(self, context):
        session = SESSIONS.get(viewport(context))
        if session is None:
            return
        items = fields(session)
        x, top, width = session.bounds()
        for i, chip in enumerate(self._chips):
            chip.hide = i >= len(items)
            if chip.hide:
                continue
            value = field_value(session, items[i])
            label = items[i][2]
            text = (session._buffer if i == session._selected and session._buffer else
                    str(value) if isinstance(value, str) else f'{value:.6g}')
            chip.text = label+'   '+text
            chip.enabled = not (items[i][0] == 'band_width' and session._definition['material_mode'] != 'FIELD_BAND')
            chip.active = i == session._selected
            chip.editing = i == session._selected and bool(session._buffer)
            chip.warn = i == session._selected and session._error
            chip.matrix_basis.translation = (x+width/2, top-42-i*26, 0)
        session._native_chip_count = len(items)


def draw_overlay(session):
    if viewport(bpy.context) != session._key:
        return
    x, top, width = session.bounds()
    bottom = top-26*len(fields(session))-95
    gpu.state.blend_set('ALPHA')
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')

    def rectangle(left, low, right, high, color):
        shader.bind()
        shader.uniform_float('color', color)
        batch_for_shader(shader, 'TRIS', {'pos': [(left, low), (right, low), (right, high),
                         (left, low), (right, high), (left, high)]}).draw(shader)

    rectangle(x, top-26, x+width, top, (.08, .2, .29, .96))
    rectangle(x, bottom, x+width, bottom+58, (.025, .035, .05, .94))
    lines = [(top-18, 'TPMS View Chip · '+('放置/方向' if session._page else '几何/材料')+' · PgUp/PgDn 切页'),
             (bottom+43, '拖动/数字 · H 宿主 · A 贴附 · M 随形 · P 放置'),
             (bottom+27, '↑↓/Tab 选字段 · Enter 最终确认 · Esc 全部取消'),
             (bottom+10, session._status)]
    for y, value in lines:
        blf.size(0, 11 if y == top-18 else 10)
        blf.color(0, 1 if session._error else .8, .65 if session._error else .91, .35 if session._error else 1, 1)
        while len(value) > 1 and blf.dimensions(0, value)[0] > width-16:
            value = value[:-2]+'…'
        blf.position(0, x+8, y, 0)
        blf.draw(0, value)
    gpu.state.blend_set('NONE')


def draw_hover(session):
    if viewport(bpy.context) != session._key or session._hover is None:
        return
    obj = session._hover[0]
    try:
        corners = [obj.matrix_world@Vector(co) for co in obj.bound_box]
    except ReferenceError:
        session._hover = None
        return
    edges = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
             (0, 4), (1, 5), (2, 6), (3, 7))
    shader = gpu.shader.from_builtin('UNIFORM_COLOR')
    shader.bind()
    shader.uniform_float('color', (1, .62, .12, 1))
    batch_for_shader(shader, 'LINES', {'pos': [corners[i] for edge in edges for i in edge]}).draw(shader)


class OBJECT_OT_tpms_chip(Operator):
    bl_idname = 'object.tpms_chip'
    bl_label = '交互编辑 TPMS'
    bl_description = '原生 Chip：材料、尺度、数量、相位、壁厚及放置；Enter 确认，Esc 取消'
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.area and context.area.type == 'VIEW_3D' and tpms._is_component(context.active_object)

    def bounds(self):
        return max(10, self._region.width-425), self._region.height-24, 360

    def invoke(self, context, _event):
        if viewport(context) in SESSIONS:
            self.report({'WARNING'}, '此视口已有 TPMS Chip 会话')
            return {'CANCELLED'}
        obj = context.active_object
        if any(session._source_name == obj.name for session in SESSIONS.values()):
            self.report({'WARNING'}, '同一组件已在另一视口编辑')
            return {'CANCELLED'}
        try:
            self._definition = tpms.read_definition(obj)
            self._original_signature = components.source_signature(obj, self._definition)
            if components.mesh_signature(obj.data) != obj.get('tpms_result_signature'):
                raise mv.MathPlotError('生成器已手工修改，请先建立编辑副本')
            self._original_revision = obj['tpms_revision']
            self._original_mesh = components.mesh_signature(obj.data)
            self._source_name, self._source_id = obj.name, obj['tpms_instance_id']
            self._original_hidden = obj.hide_get()
            self._key = viewport(context)
            self._area, self._region = context.area, next(r for r in context.area.regions if r.type == 'WINDOW')
            self._work = obj.copy()
            self._work.data = obj.data.copy()
            self._work.name = '.TPMS staged '+obj.name
            self._work['tpms_instance_id'] = str(uuid.uuid4())
            self._work['tpms_transient'] = True
            self._work['tpms_auto_update'] = False
            context.collection.objects.link(self._work)
            self._work.hide_render = True
            self._work.hide_set(True)
            self._work.hide_select = True
            self._preview, self._result = None, None
            self._selected, self._page, self._generation = 0, 0, 0
            self._buffer, self._status = '', '正在计算独立预览；原组件尚未提交'
            self._error, self._dirty, self._confirm, self._closed = False, True, False, False
            self._changed_at = time.monotonic()-.5
            self._drag, self._pick, self._hover = None, None, None
            self._native_chip_count = 0
            self._draw = bpy.types.SpaceView3D.draw_handler_add(draw_overlay, (self,), 'WINDOW', 'POST_PIXEL')
            self._draw_hover = bpy.types.SpaceView3D.draw_handler_add(draw_hover, (self,), 'WINDOW', 'POST_VIEW')
            self._timer = context.window_manager.event_timer_add(.08, window=context.window)
            SESSIONS[self._key] = self
            context.window_manager.modal_handler_add(self)
            context.workspace.status_text_set('TPMS Chip：Enter 确认，Esc 取消；H/A/M/P 视口选择来源/放置')
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}

    def _mark_dirty(self):
        self._generation += 1
        self._dirty, self._error, self._confirm = True, False, False
        self._changed_at = time.monotonic()
        jobs.cancel_job(self._work.name)
        if self._result:
            bpy.data.meshes.remove(self._result[0])
            self._result = None
        self._status = '参数已改变，等待预览…'

    def _set(self, value):
        key, axis, *_ = fields(self)[self._selected]
        candidate = copy.deepcopy(self._definition)
        if key in {'location', 'rotation'}:
            location, rotation, scale = self._work.matrix_world.decompose()
            angles = rotation.to_euler()
            (location if key == 'location' else angles)[axis] = value
            self._work.matrix_world = Matrix.LocRotScale(location, angles.to_quaternion(), scale)
            bpy.context.view_layer.update()
        else:
            if key == 'material_mode':
                modes = [item[0] for item in tpms.MATERIAL_ITEMS]
                candidate[key] = modes[int(value) % len(modes)]
            else:
                if key in {'cell_count', 'samples_per_cell'}:
                    value = int(round(value))
                if axis is None:
                    candidate[key] = value
                else:
                    candidate[key][axis] = value
            self._definition = tpms.validate_definition(candidate)
        self._mark_dirty()

    def _adjust(self, delta):
        field = fields(self)[self._selected]
        value = field_value(self, field)
        if isinstance(value, str):
            value = next(i for i, item in enumerate(tpms.MATERIAL_ITEMS) if item[0] == value)
            self._set(value+(1 if delta > 0 else -1))
        else:
            self._set(value+delta*field[3])

    def _begin(self, context, final=False):
        generation = self._generation

        def completed(_obj, mesh, report, _job):
            if self._closed or generation != self._generation:
                bpy.data.meshes.remove(mesh)
                return
            if final:
                self._result = (mesh, report)
                return
            if self._preview is None:
                self._preview = bpy.data.objects.new('.TPMS live preview', mesh)
                context.collection.objects.link(self._preview)
                self._preview.hide_render = True
                self._preview.hide_select = True
                self._preview.color = (.16, .74, .88, 1)
            else:
                old = self._preview.data
                self._preview.data = mesh
                if old.users == 0:
                    bpy.data.meshes.remove(old)
            self._preview.matrix_world = self._work.matrix_world
            source = bpy.data.objects.get(self._source_name)
            if source:
                source.hide_set(True)
            self._status = f"预览 {report['face_count']:,} 面；最终目标 {self._definition['samples_per_cell']} 分段/单胞"

        jobs.start_job(context, self._work, self._definition, preview=not final, callback=completed)
        self._dirty = False
        self._status = '正在计算最终结果，可按 Esc 取消' if final else '预览计算中，可继续修改或取消'

    def _hit(self, context, event):
        xy = (event.mouse_x-self._region.x, event.mouse_y-self._region.y)
        if not (0 <= xy[0] < self._region.width and 0 <= xy[1] < self._region.height):
            return None
        view = self._area.spaces.active.region_3d
        origin = view3d_utils.region_2d_to_origin_3d(self._region, view, xy)
        direction = view3d_utils.region_2d_to_vector_3d(self._region, view, xy)
        for _ in range(32):
            hit, point, normal, _index, obj, _matrix = context.scene.ray_cast(context.evaluated_depsgraph_get(), origin, direction)
            if not hit:
                return None
            obj = obj.original
            if obj.name not in {self._source_name, self._work.name} and obj != self._preview and obj.type in {'MESH', 'SURFACE'} and obj.visible_get():
                return obj, point, normal
            origin = point+direction*1e-4
        return None

    def _choose(self, context):
        if not self._hover:
            return
        obj, point, normal = self._hover
        if self._pick == 'P':
            self._work.matrix_world = Matrix.LocRotScale(point, normal.to_track_quat('Z', 'Y'), Vector((1, 1, 1)))
        else:
            mapping = self._pick == 'M'
            key = 'tpms_mapping' if mapping else 'tpms_host'
            source = bpy.data.objects.get(self._source_name)
            hosts.check_dependency(source, obj)
            self._work[key], self._work[key+'_id'] = obj, hosts.identity(obj)
            self._definition['mapping_mode' if mapping else 'host_mode'] = 'SURFACE' if mapping else 'ATTACH' if self._pick == 'A' else 'FILL'
        self._pick, self._hover = None, None
        context.view_layer.update()
        self._mark_dirty()

    def _commit(self, context):
        obj = bpy.data.objects.get(self._source_name)
        if not obj or obj.get('tpms_instance_id') != self._source_id:
            raise mv.MathPlotError('原组件已删除或替换')
        if (components.source_signature(obj, tpms.read_definition(obj)) != self._original_signature or
                obj['tpms_revision'] != self._original_revision or components.mesh_signature(obj.data) != self._original_mesh):
            raise mv.MathPlotError('原组件/来源在编辑期间发生变化，请取消后重试')
        keys = ('tpms_host', 'tpms_host_id', 'tpms_mapping', 'tpms_mapping_id')
        old = {key: obj[key] for key in keys if key in obj}
        matrix = obj.matrix_world.copy()
        mesh, report = self._result
        self._result = None
        try:
            for key in keys:
                if key in self._work:
                    obj[key] = self._work[key]
                elif key in obj:
                    del obj[key]
            obj.matrix_world = self._work.matrix_world
            context.view_layer.update()
            tpms.commit_result(context, self._definition, mesh, report, obj)
        except Exception:
            obj.matrix_world = matrix
            for key in keys:
                if key in old:
                    obj[key] = old[key]
                elif key in obj:
                    del obj[key]
            try:
                if mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            except ReferenceError:
                pass  # commit_result may already have disposed its staged mesh.
            raise

    def _close(self, context):
        self._closed = True
        jobs.cancel_job(self._work.name)
        SESSIONS.pop(self._key, None)
        for handle in (self._draw, self._draw_hover):
            bpy.types.SpaceView3D.draw_handler_remove(handle, 'WINDOW')
        context.window_manager.event_timer_remove(self._timer)
        for obj in (self._preview, self._work):
            if obj is not None:
                data = obj.data
                bpy.data.objects.remove(obj, do_unlink=True)
                if data.users == 0:
                    bpy.data.meshes.remove(data)
        if self._result is not None:
            bpy.data.meshes.remove(self._result[0])
            self._result = None
        obj = bpy.data.objects.get(self._source_name)
        if obj and obj.get('tpms_instance_id') == self._source_id:
            obj.hide_set(self._original_hidden)
        context.workspace.status_text_set(None)
        self._area.tag_redraw()

    def modal(self, context, event):
        if self._closed:
            return {'CANCELLED'}
        if event.type != 'TIMER' and not (self._area.x <= event.mouse_x < self._area.x+self._area.width and
                self._area.y <= event.mouse_y < self._area.y+self._area.height) and self._drag is None:
            return {'PASS_THROUGH'}
        try:
            if event.type in {'ESC', 'RIGHTMOUSE'} and event.value == 'PRESS':
                self._close(context)
                return {'CANCELLED'}
            if not bpy.data.objects.get(self._source_name) or self._area.type != 'VIEW_3D':
                self._close(context)
                return {'CANCELLED'}
            if event.type == 'TIMER':
                jobs.poll_jobs()
                done = jobs.FINISHED.get(self._work.name, {})
                if done.get('state') in {'FAILED', 'STALE', 'BUDGET_EXCEEDED'}:
                    self._status, self._error = done.get('error', '来源变化，旧计算已丢弃'), True
                if self._result is not None:
                    self._commit(context)
                    self._close(context)
                    return {'FINISHED'}
                if self._dirty and time.monotonic()-self._changed_at >= .3:
                    self._begin(context)
                self._area.tag_redraw()
                return {'RUNNING_MODAL', 'PASS_THROUGH'}
            if event.value == 'PRESS' and event.type in {'PAGE_UP', 'PAGE_DOWN'}:
                self._page = 1-self._page
                self._selected, self._buffer = 0, ''
            elif event.value == 'PRESS' and event.type in {'H', 'A', 'M', 'P'} and not self._buffer:
                self._pick = event.type
                self._status = '点击来源，橙色框为当前视口悬停对象' if self._pick != 'P' else '点击表面放置组件，并将 Z 轴对齐法向'
            elif event.type == 'MOUSEMOVE':
                if self._pick:
                    self._hover = self._hit(context, event)
                    if self._hover:
                        self._status = '点击选择 '+self._hover[0].name
                elif self._drag is not None:
                    delta = event.mouse_x-self._drag
                    self._drag = event.mouse_x
                    if delta:
                        self._adjust(delta)
            elif event.type == 'LEFTMOUSE' and event.value == 'PRESS':
                x, top, width = self.bounds()
                mx, my = event.mouse_x-self._region.x, event.mouse_y-self._region.y
                index = int((top-29-my)/26)
                if x <= mx <= x+width and 0 <= index < len(fields(self)) and my < top-29:
                    self._selected, self._buffer, self._drag = index, '', event.mouse_x
                elif self._pick:
                    self._choose(context)
            elif event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
                self._drag = None
            elif event.value == 'PRESS' and event.type in {'UP_ARROW', 'DOWN_ARROW', 'TAB'}:
                self._selected = (self._selected+(-1 if event.type == 'UP_ARROW' or event.shift else 1)) % len(fields(self))
                self._buffer = ''
            elif event.value == 'PRESS' and event.type in {'LEFT_ARROW', 'RIGHT_ARROW'}:
                self._adjust(1 if event.type == 'RIGHT_ARROW' else -1)
            elif event.value == 'PRESS' and event.type in {'RET', 'NUMPAD_ENTER'}:
                if self._buffer:
                    self._set(float(self._buffer))
                    self._buffer = ''
                else:
                    self._confirm = True
                    self._begin(context, final=True)
            elif event.value == 'PRESS' and event.type in {'BACK_SPACE', 'DEL'}:
                self._buffer = self._buffer[:-1]
            elif event.value == 'PRESS' and event.unicode and event.unicode in '0123456789.-+eE':
                self._buffer += event.unicode
            elif event.type in {'MIDDLEMOUSE', 'WHEELUPMOUSE', 'WHEELDOWNMOUSE', 'NDOF_MOTION'}:
                return {'PASS_THROUGH'}
            self._area.tag_redraw()
            return {'RUNNING_MODAL'}
        except (ValueError, RuntimeError, KeyError, ReferenceError) as exc:
            if self._result is not None:
                mesh = self._result[0]
                self._result = None
                if mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            self._error, self._dirty, self._status = True, False, str(exc)
            return {'RUNNING_MODAL'}


classes = (VIEW3D_GGT_tpms_chips, OBJECT_OT_tpms_chip)
