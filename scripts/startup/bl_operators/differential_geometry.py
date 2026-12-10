# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Source-spline differential geometry: sampling UI, native guides and measurement export."""

import json
import math

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty
from bpy.types import Operator, Panel
from mathutils import Vector


FIELD_METRICS = {"K": 'GAUSSIAN', "H": 'MEAN', "k1": 'PRINCIPAL_1', "k2": 'PRINCIPAL_2'}


def result_for(context):
    result = context.window_manager.get("differential_geometry")
    ob = context.active_object
    return result if result and ob and result.get("source_object") == ob else None


def _sample(context, result):
    """Re-evaluate before creating/exporting: a viewport measurement is a snapshot."""
    bpy.ops.surface.differential_geometry(
        spline=int(result["spline"]), u=result["u"], v=result["v"],
        world_space=bool(result["world_space"]), reverse_normal=bool(result["reverse_normal"]),
        display_scale=result["display_scale"],
        measure_length=bool(result.get("arc_length_measured", False)),
        show_field=bool(result.get("show_field", False)),
        field_metric=FIELD_METRICS.get(result.get("field_metric_name"), 'GAUSSIAN'),
        field_resolution=int(result.get("field_resolution", 48)),
        field_range_fixed=bool(result.get("field_range_fixed", False)),
        field_min=result.get("field_min", -1.0), field_max=result.get("field_max", 1.0),
        show_curve_plot=bool(result.get("show_curve_plot", False)),
        curve_plot_resolution=int(result.get("curve_plot_resolution", 128)),
    )
    return context.window_manager["differential_geometry"]


def measurement_json(result, *, indent=None):
    snapshot = result.to_dict()
    snapshot.pop("source_object", None)
    field = bpy.context.window_manager.get("differential_field")
    if (field and result.get("show_field") and field.get("visible") and
            field.get("source_object") == result.get("source_object") and
            all(field.get(key) == result.get(key) for key in ("spline", "world_space", "reverse_normal")) and
            field.get("resolution") == result.get("field_resolution") and
            field.get("metric") == result.get("field_metric_name")):
        field_snapshot = field.to_dict()
        field_snapshot.pop("source_object", None)
        snapshot["field"] = field_snapshot
    curve_plot = bpy.context.window_manager.get("differential_curve_plot")
    if (curve_plot and result.get("show_curve_plot") and curve_plot.get("visible") and
            curve_plot.get("source_object") == result.get("source_object") and
            curve_plot.get("spline") == result.get("spline") and
            curve_plot.get("world_space") == result.get("world_space") and
            curve_plot.get("resolution") == result.get("curve_plot_resolution")):
        plot_snapshot = curve_plot.to_dict()
        plot_snapshot.pop("source_object", None)
        snapshot["curve_plot"] = plot_snapshot
    return json.dumps(snapshot, ensure_ascii=False, indent=indent, allow_nan=False)


class SURFACE_OT_differential_geometry_at(Operator):
    bl_idname = "surface.differential_geometry_at"
    bl_label = "微分几何：指定采样参数"
    bl_description = "设置源样条、归一化参数和坐标系；可以数值采样或启动交互探针"
    bl_options = {'REGISTER'}

    spline: IntProperty(name="样条序号", description="源对象中的样条，从 0 开始计数", default=0, min=0, max=32767)
    u: FloatProperty(name="U / T", default=0.5, min=0.0, max=1.0, precision=5)
    v: FloatProperty(name="V", default=0.5, min=0.0, max=1.0, precision=5)
    world_space: BoolProperty(name="世界坐标", default=True)
    reverse_normal: BoolProperty(name="反向曲面法向", default=False)
    display_scale: FloatProperty(name="标架长度", default=1.0, min=1e-6, max=1e6)
    interactive: BoolProperty(name="启动交互探针", default=True)
    measure_length: BoolProperty(name="计算曲线弧长", default=False)
    show_field: BoolProperty(name="显示曲率色图", default=False)
    field_metric: EnumProperty(name="色图标量", items=(
        ('GAUSSIAN', "K 高斯曲率", ""), ('MEAN', "H 平均曲率", ""),
        ('PRINCIPAL_1', "k1 主曲率", ""), ('PRINCIPAL_2', "k2 主曲率", ""),
    ), default='GAUSSIAN')
    field_resolution: IntProperty(name="色图分辨率", default=48, min=16, max=96)
    field_range_fixed: BoolProperty(name="固定色标范围", default=False)
    field_min: FloatProperty(name="色标最小值", default=-1.0, precision=5)
    field_max: FloatProperty(name="色标最大值", default=1.0, precision=5)
    show_curve_plot: BoolProperty(name="显示 κ/τ 曲线图", default=False)
    curve_plot_resolution: IntProperty(name="曲线图采样数", default=128, min=16, max=512)

    @classmethod
    def poll(cls, context):
        ob = context.active_object
        return ob and ob.type in {'CURVE', 'SURFACE'} and context.mode == 'OBJECT'

    def invoke(self, context, _event):
        result = result_for(context)
        if result:
            for key in ("spline", "u", "v", "world_space", "reverse_normal", "display_scale",
                        "show_field", "field_resolution", "field_range_fixed", "field_min", "field_max"):
                setattr(self, key, result[key])
            self.show_curve_plot = bool(result.get("show_curve_plot", False))
            self.curve_plot_resolution = int(result.get("curve_plot_resolution", 128))
            self.field_metric = FIELD_METRICS.get(result.get("field_metric_name"), 'GAUSSIAN')
            self.measure_length = bool(result.get("arc_length_measured", False))
        else:
            try:
                shared = json.loads(context.window_manager.get("math_dg_shared_field_range", "{}"))
                if FIELD_METRICS.get(shared.get("metric"), shared.get("metric")) == self.field_metric:
                    self.field_range_fixed = True
                    self.field_min, self.field_max = shared["minimum"], shared["maximum"]
            except (ValueError, TypeError, KeyError):
                pass
        return context.window_manager.invoke_props_dialog(self)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        for key in ("spline", "u"):
            layout.prop(self, key)
        splines = context.active_object.data.splines
        is_surface = self.spline < len(splines) and splines[self.spline].point_count_v > 1
        if is_surface:
            layout.prop(self, "v")
        layout.prop(self, "world_space")
        if is_surface:
            layout.prop(self, "reverse_normal")
        else:
            layout.prop(self, "measure_length")
        layout.prop(self, "display_scale")
        if is_surface:
            layout.separator()
            layout.prop(self, "show_field")
            column = layout.column()
            column.enabled = self.show_field
            column.prop(self, "field_metric")
            column.prop(self, "field_resolution")
            column.prop(self, "field_range_fixed")
            bounds = column.column()
            bounds.enabled = self.field_range_fixed
            bounds.prop(self, "field_min")
            bounds.prop(self, "field_max")
        else:
            layout.prop(self, "show_curve_plot")
            if self.show_curve_plot:
                layout.prop(self, "curve_plot_resolution")
        layout.separator()
        layout.prop(self, "interactive")

    def execute(self, context):
        if self.show_field and self.field_range_fixed and self.field_min < self.field_max:
            context.window_manager["math_dg_shared_field_range"] = json.dumps(
                {"metric": {value: key for key, value in FIELD_METRICS.items()}[self.field_metric],
                 "minimum": self.field_min, "maximum": self.field_max}, separators=(",", ":"))
        props = dict(spline=self.spline, u=self.u, v=self.v, world_space=self.world_space,
                     reverse_normal=self.reverse_normal, display_scale=self.display_scale,
                     measure_length=self.measure_length, show_field=self.show_field,
                     field_metric=self.field_metric, field_resolution=self.field_resolution,
                     field_range_fixed=self.field_range_fixed,
                     field_min=self.field_min, field_max=self.field_max,
                     show_curve_plot=self.show_curve_plot,
                     curve_plot_resolution=self.curve_plot_resolution)
        if self.spline >= len(context.active_object.data.splines):
            self.report({'ERROR'}, "样条序号超出源对象范围")
            return {'CANCELLED'}
        if self.interactive:
            window = context.window
            area = context.area
            if not area or area.type != 'VIEW_3D':
                self.report({'ERROR'}, "请在三维视图启动交互探针")
                return {'CANCELLED'}
            region = next((r for r in area.regions if r.type == 'WINDOW'), None)
            if region is None:
                return {'CANCELLED'}
            with context.temp_override(window=window, area=area, region=region):
                bpy.ops.surface.differential_geometry('INVOKE_DEFAULT', **props)
            return {'FINISHED'}
        return bpy.ops.surface.differential_geometry(**props)


class SURFACE_OT_differential_geometry_create(Operator):
    bl_idname = "surface.differential_geometry_create"
    bl_label = "生成微分几何辅助对象"
    bl_description = "重新测量源样条并生成可编辑的标架、切平面或曲率圆；输出是带来源记录的快照"
    bl_options = {'REGISTER', 'UNDO'}

    kind: EnumProperty(name="生成内容", items=(
        ('AUTO', "标架与切平面 / 曲率圆", "曲面生成标架与切平面；曲线生成标架和有效的曲率圆"),
        ('FRAME', "标架", "曲线 T/N/B；曲面切向/法向和有效的主方向"),
        ('TANGENT_PLANE', "切平面", "曲面采样点处的切平面"),
        ('OSCULATING', "密切圆", "空间曲线的密切圆"),
        ('PRINCIPAL_CIRCLES', "主法截曲率圆", "主曲率方向的两个法截曲率圆"),
    ), default='AUTO')

    @classmethod
    def poll(cls, context):
        return (context.mode == 'OBJECT' and result_for(context) is not None and
                context.active_object.type in {'CURVE', 'SURFACE'})

    def execute(self, context):
        try:
            result = _sample(context, result_for(context))
        except RuntimeError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        if not result["regular"]:
            self.report({'ERROR'}, "采样点退化，不能建立唯一切线或切平面")
            return {'CANCELLED'}
        source = context.active_object
        is_surface = bool(result["is_surface"])
        point = Vector(result["point"])
        scale = float(result["display_scale"])
        matrix = None if result["world_space"] else source.matrix_world

        def position(value):
            value = Vector(value)
            return matrix @ value if matrix else value

        # Validate the full requested construction before adding any objects.
        if self.kind in {'TANGENT_PLANE', 'PRINCIPAL_CIRCLES'} and not is_surface:
            self.report({'ERROR'}, "此操作需要曲面采样点")
            return {'CANCELLED'}
        if self.kind == 'OSCULATING' and (is_surface or not result["frame_defined"]):
            self.report({'ERROR'}, "密切圆需要曲率非零的规则曲线采样点")
            return {'CANCELLED'}
        if self.kind == 'PRINCIPAL_CIRCLES' and not result["directions_defined"]:
            self.report({'ERROR'}, "脐点的主方向不唯一；不能指定唯一的主法截圆")
            return {'CANCELLED'}
        polylines = []

        def vector(key):
            polylines.append([point, point + Vector(result[key]) * scale])

        if self.kind in {'AUTO', 'FRAME'}:
            if is_surface:
                for key in ("tangent_u", "tangent_v", "normal"):
                    vector(key)
                if result["directions_defined"]:
                    for key in ("principal_1", "principal_2"):
                        vector(key)
            else:
                vector("tangent")
                if result["frame_defined"]:
                    vector("normal")
                    vector("binormal")

        def circle(k, tangent, normal):
            if abs(k) <= 1e-12:
                return
            if abs(1.0 / k) > 1e6 * scale:
                raise ValueError("曲率圆半径超过显示预算；请增大标架长度或选用标架")
            tangent, normal = Vector(tangent), Vector(normal)
            center = point + normal / k
            polylines.append([
                center + (tangent * math.sin(2 * math.pi * i / 128) -
                          normal * math.cos(2 * math.pi * i / 128)) / k
                for i in range(129)
            ])

        try:
            if self.kind == 'PRINCIPAL_CIRCLES':
                for curvature, direction in (("k1", "principal_1"), ("k2", "principal_2")):
                    circle(result[curvature], result[direction], result["normal"])
            elif self.kind == 'OSCULATING' or (self.kind == 'AUTO' and not is_surface and result["frame_defined"]):
                circle(result["curvature"], result["tangent"], result["normal"])
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        make_plane = is_surface and self.kind in {'AUTO', 'TANGENT_PLANE'}
        if not polylines and not make_plane:
            self.report({'WARNING'}, "两个主曲率均为零，没有有限半径曲率圆")
            return {'CANCELLED'}

        provenance = measurement_json(result)
        created = []
        if polylines:
            data = bpy.data.curves.new("Differential Geometry Guides", 'CURVE')
            data.dimensions = '3D'
            for points in polylines:
                spline = data.splines.new('POLY')
                spline.points.add(len(points) - 1)
                for target, co in zip(spline.points, points):
                    target.co = (*position(co), 1.0)
            created.append(bpy.data.objects.new("DG Guides · " + source.name, data))
        if make_plane:
            a, b = Vector(result["tangent_u"]) * scale, Vector(result["tangent_v"]) * scale
            vertices = [position(point + x * a + y * b) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            data = bpy.data.meshes.new("Differential Tangent Plane")
            data.from_pydata(vertices, [], [(0, 1, 2, 3)])
            created.append(bpy.data.objects.new("DG Tangent Plane · " + source.name, data))
        for ob in created:
            context.collection.objects.link(ob)
            ob.display_type = 'WIRE'
            ob.show_in_front = True
            ob["dg_schema"] = 1
            ob["dg_source"] = source
            ob["dg_sample"] = provenance
            ob["dg_representation"] = 'SAMPLED_GUIDE_SNAPSHOT'
        self.report({'INFO'}, f"已生成 {len(created)} 个辅助对象；保留源对象、参数与测量快照")
        return {'FINISHED'}


class SURFACE_OT_differential_geometry_copy(Operator):
    bl_idname = "surface.differential_geometry_copy"
    bl_label = "复制微分几何测量数据"
    bl_description = "重新测量并将来源、参数、导数、曲率和状态复制为 JSON"

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and result_for(context) is not None

    def execute(self, context):
        try:
            result = _sample(context, result_for(context))
            context.window_manager.clipboard = measurement_json(result, indent=2)
        except (RuntimeError, ValueError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class VIEW3D_PT_differential_geometry(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "分析"
    bl_label = "微分几何"

    @classmethod
    def poll(cls, context):
        return SURFACE_OT_differential_geometry_at.poll(context)

    def draw(self, context):
        layout = self.layout
        layout.operator_context = 'INVOKE_REGION_WIN'
        layout.operator("surface.differential_geometry", text="交互分析探针", icon='DRIVER_DISTANCE')
        layout.operator("surface.differential_geometry_at", text="样条与采样参数…")
        result = result_for(context)
        if not result:
            layout.label(text="选择曲线 / 曲面后启动探针")
            return
        layout.separator()
        layout.label(text="源样条解析导数 · " + ("世界坐标" if result["world_space"] else "局部坐标"))
        layout.label(text=f"样条 {int(result['spline'])}   U {result['u']:.5f}   V {result['v']:.5f}")
        layout.label(text="长度单位：对应坐标中的 Blender 单位")
        layout.label(text="分析源样条；不包含修改器变形或裁剪边界")
        layout.label(text="数值为最近一次采样；生成 / 复制会重新计算")
        if result.get("show_field"):
            field = context.window_manager.get("differential_field")
            if field and field.get("source_object") == result.get("source_object"):
                mode = "固定" if field.get("range_fixed") else "自动对称"
                layout.label(text=f"曲率色图 {field['metric']} · {mode} 范围")
                layout.label(text=f"{field['valid_samples']} 有效 / {field['invalid_samples']} 未定义采样")
                if field.get("range_fixed"):
                    layout.label(text=f"色标范围 [{field['range_min']:.6g}, {field['range_max']:.6g}]")
                    layout.label(text="下次对照采样会复用此固定范围")
        if result.get("show_curve_plot"):
            plot = context.window_manager.get("differential_curve_plot")
            if plot and plot.get("source_object") == result.get("source_object"):
                layout.label(text=f"κ/τ 曲线图 · {plot['resolution']} intervals")
                layout.label(text=f"κ 有效 {plot['valid_curvature']} · τ 有效 {plot['valid_torsion']}")
        if not result["regular"]:
            layout.label(text=result["status"], icon='ERROR')
        elif result["is_surface"]:
            for label, key in (("高斯曲率 K", "K"), ("平均曲率 H", "H"), ("主曲率 k1", "k1"), ("主曲率 k2", "k2")):
                layout.label(text=f"{label}: {result[key]:.8g}")
            layout.label(text=f"I: {result['E']:.5g}, {result['F']:.5g}, {result['G']:.5g}")
            layout.label(text=f"II: {result['e']:.5g}, {result['f']:.5g}, {result['g']:.5g}")
            if not result["directions_defined"]:
                layout.label(text="脐点：主方向不唯一", icon='INFO')
            layout.label(text="II=n·Sij；外法向球面的 H 为负")
        else:
            layout.label(text=f"曲率 κ: {result['curvature']:.8g}")
            layout.label(text=(f"挠率 τ: {result['torsion']:.8g}" if result["frame_defined"] else "Frenet 法向 / 挠率未定义"))
            layout.label(text=f"参数速度: {result['speed']:.8g}")
            if result.get("arc_length_measured"):
                layout.label(text=f"整条样条弧长: {result['arc_length']:.8g}")
                layout.label(text=f"弧长误差估计: {result['arc_length_error_estimate']:.3g}")
                if not result["arc_length_converged"]:
                    layout.label(text="积分未达精度，请核对源曲线", icon='ERROR')
        if result["one_sided"]:
            layout.label(text="分段边界：此处为单侧导数", icon='ERROR')
        layout.separator()
        layout.operator("surface.differential_geometry_create", text="生成辅助几何")
        layout.operator_menu_enum("surface.differential_geometry_create", "kind", text="选择辅助几何…")
        layout.operator("surface.differential_geometry_copy", text="复制测量数据 JSON", icon='COPYDOWN')


classes = (
    SURFACE_OT_differential_geometry_at,
    SURFACE_OT_differential_geometry_create,
    SURFACE_OT_differential_geometry_copy,
    VIEW3D_PT_differential_geometry,
)
