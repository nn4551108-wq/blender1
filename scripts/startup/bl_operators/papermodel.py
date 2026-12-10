# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Independent paper-model editing and texture commands."""

import math

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, StringProperty
from bpy.types import Menu, Operator, Panel
from bpy_extras.io_utils import ExportHelper, ImportHelper

from bl_papermodel import Document, layout, svg, texture
from bl_papermodel import blender as adapter
from bl_papermodel import display
from bl_papermodel.layout_inputs import topology

_ENUMS = {}
_ENUM_STRINGS = {}


def root_for(context):
    if context is None:
        return None
    obj = context.active_object
    while obj is not None:
        if adapter.DOCUMENT_KEY in obj:
            return obj
        obj = obj.parent
    return None


def _current(context):
    root = root_for(context)
    if root is None:
        raise ValueError('PAPER_DOCUMENT_NOT_SELECTED')
    document = adapter.load(root)
    bpy.context.view_layer.update()
    adapter._valid_source(root, document)
    return root, document


def _items(key, rows):
    # Blender retains enum string pointers; keep every returned string alive for this module.
    _ENUMS[key] = [tuple(_ENUM_STRINGS.setdefault(s, s) for s in row)
                  for row in (rows or [('NONE', '无可用项', '')])]
    return _ENUMS[key]


def edge_items(_self, context):
    root = root_for(context)
    if root is None:
        return _items('edges', [])
    document = adapter.load(root)
    uses, _groups = topology(document)
    return _items('edges', [(eid, eid+' / '+' ↔ '.join(r['face_id'] for r in rows)+' / '+document.seams[eid], '')
                           for eid, rows in uses.items()])


def piece_items(_self, context):
    root = root_for(context)
    document = adapter.load(root) if root is not None else None
    return _items('pieces', [(fid, fid, '') for fid in document.layout['placements']]
                  if document is not None and document.layout is not None else [])


def page_items(_self, context):
    root = root_for(context)
    document = adapter.load(root) if root is not None else None
    return _items('pages', [(p['id'], p['id'], '') for p in document.layout['pages']]
                  if document is not None and document.layout is not None else [])


def owner_items(self, context):
    root = root_for(context)
    if root is None:
        return _items('owners', [])
    document = adapter.load(root)
    uses, _groups = topology(document)
    return _items('owners', [(r['face_id'], r['face_id'], '') for r in uses.get(self.edge_id, [])])


def _apply(context, candidate):
    root, _old = _current(context)
    adapter.ensure(root, candidate)
    result = adapter.current_result(root)
    display.update(root, candidate, result)
    return result


def _error(operator, error):
    operator.report({'ERROR'}, str(error))
    return {'CANCELLED'}


def _pose_changed(self, context):
    root = root_for(context)
    if root is not None:
        document = adapter.load(root)
        pose = document.layout['placements'].get(self.anchor) if document.layout is not None else None
        if pose is not None:
            self.page_id = pose['page_id']
            self.x_mm, self.y_mm = pose['offset_mm']
            self.angle = pose['angle_radians']


def _tab_changed(self, context):
    root = root_for(context)
    if root is not None:
        document = adapter.load(root)
        uses, _groups = topology(document)
        rows = uses.get(self.edge_id, [])
        tab = document.layout['tabs'].get(self.edge_id) if document.layout is not None else None
        if rows:
            self.owner_face_id = tab['owner_face_id'] if tab else rows[0]['face_id']
        self.width_mm = tab['width_mm'] if tab else 2
        self.enabled = tab is not None


class PaperDocument:
    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and root_for(context) is not None


class PAPERMODEL_OT_capture(Operator):
    bl_idname = 'papermodel.capture'
    bl_label = '从网格新建纸模'
    bl_description = '显式换算为毫米并复制源网格；初始全部切开，后续在纸模侧栏接合'
    mm_per_unit: FloatProperty(name='每 Blender 单位的毫米数', default=1000, min=.000001, max=1e9,
                              description='显式单位换算，不根据视口大小猜尺寸')

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        while obj is not None:
            if (adapter.DOCUMENT_KEY in obj or adapter.SOURCE in obj or adapter.PREVIEW in obj or
                    any(str(k).startswith('packaging_') for k in obj.keys())):
                return False
            obj = obj.parent
        return context.mode == 'OBJECT' and context.active_object is not None and context.active_object.type == 'MESH'

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=480)

    def execute(self, context):
        try:
            original = context.active_object
            document = layout.attach(adapter.capture_object(original, mm_per_unit=self.mm_per_unit))
            root = adapter.create_from_document(document)
            root.location.x = original.dimensions.x+.025
            result = adapter.current_result(root)
            display.update(root, document, result)
            for obj in context.selected_objects:
                obj.select_set(False)
            root.select_set(True)
            context.view_layer.objects.active = root
            self.report({'INFO'}, '独立纸模已创建；全部切边，可在 N 侧栏接合。布局与制造验收分别记录。')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            return _error(self, error)


class PAPERMODEL_OT_open(Operator, ImportHelper):
    bl_idname = 'papermodel.open'
    bl_label = '打开独立纸模文档'
    filename_ext = '.json'
    filter_glob: StringProperty(default='*.json', options={'HIDDEN'})

    def execute(self, context):
        try:
            document = layout.attach(Document.open(self.filepath))
            root = adapter.create_from_document(document)
            display.update(root, document, adapter.current_result(root))
            for obj in context.selected_objects:
                obj.select_set(False)
            root.select_set(True)
            context.view_layer.objects.active = root
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as error:
            return _error(self, error)


class PAPERMODEL_OT_pose(PaperDocument, Operator):
    bl_idname = 'papermodel.pose'
    bl_label = '纸片位置与旋转'
    anchor: EnumProperty(name='纸片根面', items=piece_items, update=_pose_changed)
    page_id: EnumProperty(name='页面', items=page_items)
    x_mm: FloatProperty(name='X / mm', default=30, precision=4)
    y_mm: FloatProperty(name='Y / mm', default=30, precision=4)
    angle: FloatProperty(name='旋转', subtype='ANGLE', default=0)

    def invoke(self, context, _event):
        try:
            _root, document = _current(context)
            pose = document.layout['placements'][self.anchor]
            self.page_id, self.x_mm, self.y_mm, self.angle = pose['page_id'], *pose['offset_mm'], pose['angle_radians']
            return context.window_manager.invoke_props_dialog(self, width=460)
        except (ValueError, KeyError) as error:
            return _error(self, error)

    def execute(self, context):
        try:
            _root, document = _current(context)
            result = _apply(context, layout.place(document, self.anchor, page_id=self.page_id,
                                                  offset_mm=[self.x_mm, self.y_mm], angle_radians=self.angle))
            self.report({'INFO'}, '布局通过' if result['layout_validated'] else '布局未通过，可继续编辑；SVG 暂不可导出')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            return _error(self, error)


class PAPERMODEL_OT_seam(PaperDocument, Operator):
    bl_idname = 'papermodel.seam'
    bl_label = '接合或拆开纸片'
    edge_id: EnumProperty(name='源边与相邻面', items=edge_items)
    state: EnumProperty(name='操作', items=(('KEEP', '接合 / 保留为折线', ''), ('CUT', '拆开 / 设为切边', '')))

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self, width=620)

    def execute(self, context):
        try:
            _root, document = _current(context)
            _apply(context, layout.set_seam(document, self.edge_id, self.state))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            return _error(self, error)


class PAPERMODEL_OT_tab(PaperDocument, Operator):
    bl_idname = 'papermodel.tab'
    bl_label = '粘贴边所属面与宽度'
    edge_id: EnumProperty(name='源边', items=edge_items, update=_tab_changed)
    owner_face_id: EnumProperty(name='粘贴边所在面', items=owner_items)
    width_mm: FloatProperty(name='宽度 / mm', default=2, min=.0001, max=10000, precision=4)
    enabled: BoolProperty(name='生成粘贴边', default=True)

    def invoke(self, context, _event):
        _tab_changed(self, context)
        return context.window_manager.invoke_props_dialog(self, width=620)

    def execute(self, context):
        try:
            _root, document = _current(context)
            _apply(context, layout.set_tab(document, self.edge_id, self.owner_face_id, self.width_mm, enabled=self.enabled))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            return _error(self, error)


class PAPERMODEL_OT_page(PaperDocument, Operator):
    bl_idname = 'papermodel.page'
    bl_label = '页面、页边距与片间距'
    page_id: EnumProperty(name='页面', items=page_items)
    width_mm: FloatProperty(name='页宽 / mm', default=210, min=.001, max=100000)
    height_mm: FloatProperty(name='页高 / mm', default=297, min=.001, max=100000)
    margin_mm: FloatProperty(name='页边距 / mm', default=10, min=0)
    gap_mm: FloatProperty(name='片间距 / mm', default=2, min=0, max=1000)
    add_page: BoolProperty(name='追加一页（保留当前页）', default=False)

    def invoke(self, context, _event):
        try:
            _root, document = _current(context)
            page = next(p for p in document.layout['pages'] if p['id'] == self.page_id)
            self.width_mm, self.height_mm, self.margin_mm = (page[k] for k in ('width_mm', 'height_mm', 'margin_mm'))
            self.gap_mm = document.layout['piece_gap_mm']
            return context.window_manager.invoke_props_dialog(self, width=460)
        except (ValueError, KeyError) as error:
            return _error(self, error)

    def execute(self, context):
        try:
            _root, document = _current(context)
            pages = document.layout['pages']
            if self.add_page:
                i = 1
                while 'PAGE_%03d' % i in {p['id'] for p in pages}:
                    i += 1
                page = dict(id='PAGE_%03d' % i)
                pages.append(page)
            else:
                page = next(p for p in pages if p['id'] == self.page_id)
            page.update(width_mm=self.width_mm, height_mm=self.height_mm, margin_mm=self.margin_mm)
            document.layout['piece_gap_mm'] = self.gap_mm
            _apply(context, document)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, StopIteration) as error:
            return _error(self, error)


class PAPERMODEL_OT_refresh(PaperDocument, Operator):
    bl_idname = 'papermodel.refresh'
    bl_label = '检查并更新纸片'
    pack: BoolProperty(default=False, options={'HIDDEN'})

    def execute(self, context):
        try:
            _root, document = _current(context)
            candidate = layout.attach(document) if document.layout is None else layout.pack(document) if self.pack else document
            result = _apply(context, candidate)
            self.report({'INFO'}, '页面布局通过；制造及碰撞未验收' if result['layout_validated'] else
                        '布局失败：'+', '.join(d['code'] for d in result['diagnostics'][:3]))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            return _error(self, error)


class PAPERMODEL_OT_export_svg(PaperDocument, Operator, ExportHelper):
    bl_idname = 'papermodel.export_svg'
    bl_label = '导出纸模 SVG'
    filename_ext = '.svg'
    filter_glob: StringProperty(default='*.svg', options={'HIDDEN'})

    def execute(self, context):
        try:
            root, document = _current(context)
            paths = svg.export(document, self.filepath, adapter.current_result(root))
            self.report({'INFO'}, '已导出 %d 页毫米纸模 SVG' % len(paths))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as error:
            return _error(self, error)


class PAPERMODEL_OT_export_json(PaperDocument, Operator, ExportHelper):
    bl_idname = 'papermodel.export_json'
    bl_label = '另存独立纸模 JSON'
    filename_ext = '.json'
    filter_glob: StringProperty(default='*.json', options={'HIDDEN'})

    def execute(self, context):
        try:
            _root, document = _current(context)
            document.save(self.filepath)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as error:
            return _error(self, error)


class PAPERMODEL_OT_texture(PaperDocument, Operator, ImportHelper):
    bl_idname = 'papermodel.texture'
    bl_label = '载入纹理 / 重新捕获 UV'
    bl_description = '显式载入单张 RGB/RGBA PNG 和源副本的活动 UV；换图后旧纸片纹理失效'
    filter_glob: StringProperty(default='*.png', options={'HIDDEN'})
    bleed_mm: FloatProperty(name='切边外扩 / mm', default=0, min=0, max=5,
                            description='仅扩展印刷覆盖；超出页边或覆盖其他面、粘贴边时拒绝输出')
    pixels_per_mm: FloatProperty(name='每毫米像素', default=8, min=1, max=40)

    def invoke(self, context, event):
        root = root_for(context)
        document = adapter.load(root) if root is not None else None
        if document is not None and document.texture is not None and document.texture['image'] is not None:
            self.bleed_mm = document.texture['bleed_mm']
            self.pixels_per_mm = document.texture['pixels_per_mm']
        return ImportHelper.invoke(self, context, event)

    def execute(self, context):
        try:
            root, document = _current(context)
            uv = adapter.source_uv(adapter.find(root, adapter.SOURCE), document)
            if uv is None:
                raise ValueError('PAPER_TEXTURE_SOURCE_UV_MISSING')
            candidate = texture.load_image(document, self.filepath, uv=uv,
                                           bleed_mm=self.bleed_mm, pixels_per_mm=self.pixels_per_mm)
            _apply(context, candidate)
            self.report({'INFO'}, '纹理已映射；外扩只影响印刷覆盖，粘贴边留白。')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as error:
            return _error(self, error)


class PAPERMODEL_OT_texture_clear(PaperDocument, Operator):
    bl_idname = 'papermodel.texture_clear'
    bl_label = '清除纸模纹理'

    def execute(self, context):
        try:
            _root, document = _current(context)
            _apply(context, texture.clear(document))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as error:
            return _error(self, error)


class PAPERMODEL_OT_views(PaperDocument, Operator):
    bl_idname = 'papermodel.views'
    bl_label = '源模型 / 纸片双视图'

    def execute(self, context):
        try:
            root, _document = _current(context)
            window = context.window
            areas = [a for a in window.screen.areas if a.type == 'VIEW_3D']
            if len(areas) < 2:
                if context.area.type != 'VIEW_3D':
                    raise ValueError('PAPER_REQUIRES_VIEW3D')
                bpy.ops.screen.area_split(direction='VERTICAL', factor=.4)

            def configure():
                from mathutils import Matrix, Vector
                areas = sorted((a for a in window.screen.areas if a.type == 'VIEW_3D'), key=lambda a: a.x)
                source, preview = adapter.find(root, adapter.SOURCE), adapter.find(root, adapter.PREVIEW)
                annotations = [o for o in context.scene.objects if o.get(display.ANNOTATION) == root[adapter.ID_KEY]]
                for area, mesh, flat in zip(areas, (source, preview), (False, True)):
                    objects = [root, mesh]+[o for o in annotations if o.name.startswith('Paper source') != flat]
                    region = next(r for r in area.regions if r.type == 'WINDOW')
                    with context.temp_override(window=window, area=area, region=region):
                        if area.spaces.active.local_view is not None:
                            bpy.ops.view3d.localview(frame_selected=False)
                        for obj in context.selected_objects:
                            obj.select_set(False)
                        locks = [obj.hide_select for obj in objects]
                        for obj in objects:
                            obj.hide_select = False
                            obj.select_set(True)
                        context.view_layer.objects.active = root
                        bpy.ops.view3d.localview(frame_selected=False)
                    for obj, locked in zip(objects, locks):
                        obj.select_set(False)
                        obj.hide_select = locked
                    points = [mesh.matrix_world @ v.co for v in mesh.data.vertices]
                    lo = Vector(tuple(min(p[k] for p in points) for k in range(3)))
                    hi = Vector(tuple(max(p[k] for p in points) for k in range(3)))
                    space = area.spaces.active
                    space.show_region_ui = flat
                    space.show_region_toolbar = False
                    space.clip_start = .000001
                    space.shading.type, space.shading.color_type, space.shading.light = 'SOLID', 'MATERIAL', 'FLAT'
                    if adapter.load(root).texture is not None and adapter.current_result(root).get('texture_mapped'):
                        space.shading.type = 'MATERIAL'
                        space.shading.use_scene_world = False
                        space.shading.use_scene_lights = False
                    space.overlay.show_floor = space.overlay.show_axis_x = space.overlay.show_axis_y = False
                    space.overlay.show_relationship_lines = space.overlay.show_cursor = False
                    space.overlay.show_extras = False
                    rv = space.region_3d
                    rv.view_perspective, rv.view_location, rv.view_distance = 'ORTHO', (lo+hi)/2, max((hi-lo).length*1.3, .025)
                    direction = Vector((1.3, -2.2, 1.7)).normalized()
                    right = (-direction).cross(Vector((0, 0, 1))).normalized()
                    up = right.cross(-direction)
                    rv.view_rotation = (1, 0, 0, 0) if flat else Matrix((right, up, direction)).transposed().to_quaternion()
                root.select_set(True)
                context.view_layer.objects.active = root

                def avoid_sidebar():
                    from bpy_extras.view3d_utils import region_2d_to_location_3d
                    area = areas[1]
                    region = next(r for r in area.regions if r.type == 'WINDOW')
                    panel = next((r for r in area.regions if r.type == 'UI'), None)
                    if panel is not None:
                        overlap = max(0, min(region.x+region.width, panel.x+panel.width)-max(region.x, panel.x))
                        rv = area.spaces.active.region_3d
                        center = rv.view_location.copy()
                        target = region_2d_to_location_3d(region, rv,
                                                         ((region.width-overlap)/2, region.height/2), center)
                        rv.view_location = center+(center-target)
                    return None

                bpy.app.timers.register(avoid_sidebar, first_interval=.15)
                return None

            bpy.app.timers.register(configure, first_interval=.2)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as error:
            return _error(self, error)


class VIEW3D_MT_papermodel(Menu):
    bl_label = '纸模（独立文档）'

    def draw(self, _context):
        self.layout.operator_context = 'INVOKE_DEFAULT'
        self.layout.operator('papermodel.capture', text='从网格新建纸模…')
        self.layout.operator('papermodel.open', text='打开纸模文档…')
        self.layout.separator()
        self.layout.label(text='编辑、页面及输出在 N 侧栏「纸模」')


class VIEW3D_PT_papermodel(Panel):
    bl_label = '纸模 · R3-3'
    bl_space_type, bl_region_type, bl_category = 'VIEW_3D', 'UI', '纸模'

    @classmethod
    def poll(cls, context):
        return root_for(context) is not None

    def draw(self, context):
        root = root_for(context)
        ui = self.layout
        ui.label(text='独立纸模；不含纸厚、内尺寸或制造验收')
        error = root.get(adapter.ERROR)
        if error:
            box = ui.box()
            box.alert = True
            box.label(text=str(error))
        ui.operator_context = 'INVOKE_DEFAULT'
        box = ui.box()
        box.label(text='结构与引用')
        box.operator('papermodel.refresh')
        box.operator('papermodel.views')
        document = adapter.load(root)
        if document.layout is None:
            box.label(text='旧版文档：更新时显式进入纸片编辑')
            return
        box = ui.box()
        box.label(text='纸片与粘贴边')
        box.operator('papermodel.pose')
        box.operator('papermodel.seam')
        box.operator('papermodel.tab')
        box = ui.box()
        box.label(text='页面与检查')
        box.operator('papermodel.page')
        box.operator('papermodel.refresh', text='按完整片包络顺排页面').pack = True
        result = None
        try:
            result = adapter.current_result(root)
            box.label(text='布局通过' if result['layout_validated'] else '布局失败，SVG 导出被阻止', icon='CHECKMARK' if
                      result['layout_validated'] else 'ERROR')
            for diagnostic in result['diagnostics'][:4]:
                box.label(text=diagnostic['code'])
                box.label(text=' / '.join(diagnostic['patch_ids']))
        except (ValueError, KeyError, RuntimeError):
            box.label(text='源或结果失效；请检查后更新', icon='ERROR')
        if root.get('papermodel_viewport_labels_omitted', 0):
            box.label(text='视口仅显示前 256 个编号，SVG 完整')
        box = ui.box()
        box.label(text='纹理与 UV')
        box.operator('papermodel.texture')
        box.operator('papermodel.texture_clear')
        if document.texture is not None and document.texture['image'] is not None:
            box.label(text=document.texture['image']['name'], icon='IMAGE_DATA')
            box.label(text='切边外扩 %.3g mm；粘贴边留白' % document.texture['bleed_mm'])
            if result is not None and result.get('texture_mapped'):
                status = result['texture']['asset_status']
                box.label(text='源图已验证' if status == 'EXTERNAL_VERIFIED' else '使用已保存的内嵌副本')
        else:
            box.label(text='单张 PNG；需要源模型的活动 UV')
        box = ui.box()
        box.label(text='输出')
        box.operator('papermodel.export_svg')
        box.operator('papermodel.export_json')
        box.label(text='装配动画与切缝建议尚未开始')


classes = (PAPERMODEL_OT_capture, PAPERMODEL_OT_open, PAPERMODEL_OT_pose, PAPERMODEL_OT_seam,
           PAPERMODEL_OT_tab, PAPERMODEL_OT_page, PAPERMODEL_OT_refresh, PAPERMODEL_OT_export_svg,
           PAPERMODEL_OT_export_json, PAPERMODEL_OT_texture, PAPERMODEL_OT_texture_clear,
           PAPERMODEL_OT_views, VIEW3D_MT_papermodel, VIEW3D_PT_papermodel)


def register():
    adapter.register()


def unregister():
    adapter.unregister()
