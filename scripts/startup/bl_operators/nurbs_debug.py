import bpy
from bpy.types import Operator, Panel
from mathutils import Vector

bl_info = {
    "name": "NURBS Debug Tools",
    "author": "Augment Agent",
    "version": (0, 1, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar > Item > NURBS Debug",
    "description": "Analyze selected NURBS surfaces (grid sizes, flags, mesh conversion quality)",
    "category": "Curve",
}


def _compute_grid_counts(nu):
    # Mirror of C++ logic used in displist/curve.cc
    resolu = max(1, getattr(nu, 'resolution_u', getattr(nu, 'resolu', 1)))
    resolv = max(1, getattr(nu, 'resolution_v', getattr(nu, 'resolv', 1)))
    orderu = getattr(nu, 'order_u', getattr(nu, 'orderu', 4))
    orderv = getattr(nu, 'order_v', getattr(nu, 'orderv', 4))
    pntsu = getattr(nu, 'points_u', getattr(nu, 'pntsu', 0))
    pntsv = getattr(nu, 'points_v', getattr(nu, 'pntsv', 0))
    flagu = getattr(nu, 'use_cyclic_u', False)
    flagv = getattr(nu, 'use_cyclic_v', False)
    endpoint_u = getattr(nu, 'use_endpoint_u', False)
    endpoint_v = getattr(nu, 'use_endpoint_v', False)

    u_cyclic = bool(flagu)
    v_cyclic = bool(flagv)
    spans_u = pntsu if u_cyclic else max(pntsu - orderu + 1, 1)
    spans_v = pntsv if v_cyclic else max(pntsv - orderv + 1, 1)
    grid_u = spans_u * resolu + (0 if u_cyclic else (1 if endpoint_u else 0))
    grid_v = spans_v * resolv + (0 if v_cyclic else (1 if endpoint_v else 0))
    return grid_u, grid_v, spans_u, spans_v


def _mesh_quality_metrics(me):
    # Count faces that include the object origin (0,0,0) in local space
    origin = Vector((0.0, 0.0, 0.0))
    faces_with_origin = 0
    for p in me.polygons:
        for li in p.loop_indices:
            v = me.vertices[me.loops[li].vertex_index].co
            if v.x == 0.0 and v.y == 0.0 and v.z == 0.0:
                faces_with_origin += 1
                break
    return {
        'verts': len(me.vertices),
        'edges': len(me.edges),
        'faces': len(me.polygons),
        'faces_with_origin': faces_with_origin,
        'faces_with_origin_pct': (100.0 * faces_with_origin / len(me.polygons)) if me.polygons else 0.0,
    }


class CURVE_OT_nurbs_debug_analyze(Operator):
    bl_idname = "curve.nurbs_debug_analyze"
    bl_label = "Analyze Selected NURBS"
    bl_options = {'REGISTER', 'UNDO'}

    convert_to_mesh: bpy.props.BoolProperty(
        name="Convert To Mesh For Metrics",
        default=True,
        description="Duplicate and convert to mesh to compute quality metrics (origin faces, counts)")

    def execute(self, context):
        report_lines = []
        sel = [ob for ob in context.selected_objects if ob.type == 'SURFACE']
        if not sel:
            self.report({'INFO'}, "No SURFACE objects selected")
            return {'CANCELLED'}

        for ob in sel:
            surf = ob.data
            if not getattr(surf, 'splines', None):
                continue
            for i, sp in enumerate(surf.splines):
                if sp.type != 'NURBS':
                    continue
                grid_u, grid_v, spans_u, spans_v = _compute_grid_counts(sp)
                line = (
                    f"Object={ob.name}, Spline#{i}, U(cyc={sp.use_cyclic_u}, endpoint={sp.use_endpoint_u}, order={sp.order_u}, pnts={sp.points_u}, res={sp.resolution_u}) "
                    f"V(cyc={sp.use_cyclic_v}, endpoint={sp.use_endpoint_v}, order={sp.order_v}, pnts={sp.points_v}, res={sp.resolution_v}) "
                    f"=> spans U/V=({spans_u}/{spans_v}) grid U/V=({grid_u}/{grid_v})"
                )
                report_lines.append(line)

            if self.convert_to_mesh:
                # Duplicate and convert to mesh safely
                bpy.ops.object.select_all(action='DESELECT')
                ob.select_set(True)
                context.view_layer.objects.active = ob
                bpy.ops.object.duplicate()
                dup = context.active_object
                try:
                    bpy.ops.object.convert(target='MESH', keep_original=False)
                    me = dup.data
                    metrics = _mesh_quality_metrics(me)
                    report_lines.append(
                        f"[Mesh] {dup.name}: faces={metrics['faces']} origin_faces={metrics['faces_with_origin']} ({metrics['faces_with_origin_pct']:.2f}%)"
                    )
                finally:
                    # Delete duplicate
                    bpy.ops.object.delete(use_global=False)

        # Print to console and report to UI
        for l in report_lines:
            print(l)
        self.report({'INFO'}, f"NURBS Debug: {len(report_lines)} lines. See Window > Toggle System Console for details.")
        return {'FINISHED'}


class VIEW3D_PT_nurbs_debug(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Item'
    bl_label = 'NURBS Debug'

    @classmethod
    def poll(cls, context):
        ob = context.active_object
        return ob and ob.type in {'CURVE', 'SURFACE'}

    def draw(self, context):
        layout = self.layout
        col = layout.column(align=True)
        op = col.operator(CURVE_OT_nurbs_debug_analyze.bl_idname, text="Analyze Selected NURBS", icon='INFO')
        op.convert_to_mesh = True


def register():
    bpy.utils.register_class(CURVE_OT_nurbs_debug_analyze)
    bpy.utils.register_class(VIEW3D_PT_nurbs_debug)


def unregister():
    bpy.utils.unregister_class(VIEW3D_PT_nurbs_debug)
    bpy.utils.unregister_class(CURVE_OT_nurbs_debug_analyze)


if __name__ == "__main__":
    register()

