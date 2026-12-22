# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

from bpy_extras.view3d_utils import location_3d_to_region_2d
from modules.test_helpers import BackendType, set_view3d_context_override

def setup_symmetry_test(test_case, brush_name, use_symmetry, brush_size=10, paint_mode="SCULPT"):
    if paint_mode == "SCULPT":
        test_case._initialize(BackendType.MESH)
        brush_settings = bpy.context.tool_settings.sculpt
    elif paint_mode == "VERTEX_PAINT":
        test_case.setUp()
        brush_settings = bpy.context.tool_settings.vertex_paint
    elif paint_mode == "TEXTURE_PAINT":
        brush_settings = bpy.context.tool_settings.image_paint
    else:
        raise ValueError(f"Unsupported paint mode: {paint_mode}")

    test_case._activate_brush(brush_name)

    obj = bpy.context.active_object
    mesh = obj.data
    mesh.use_mirror_x = use_symmetry

    brush = brush_settings.brush
    brush.use_unified_size = False
    brush.size = brush_size

    return obj, mesh

def get_view3d_context():
    context_override = bpy.context.copy()
    set_view3d_context_override(context_override)

    region = context_override["region"]
    rv3d = context_override["area"].spaces.active.region_3d

    return context_override, region, rv3d

def get_front_left_vertex(mesh):
    candidates = [
        vertex for vertex in mesh.vertices
        if -0.8 < vertex.co.x < -0.5
        and -0.2 < vertex.co.z < 0.3
        and vertex.co.y < -0.4
    ]

    if not candidates:
        raise AssertionError("No suitable front-facing vertex found")

    return min(candidates, key=lambda vertex: vertex.co.y)

def project_vertex_to_screen(obj, vertex, region, rv3d):
    screen_co = location_3d_to_region_2d(
        region,
        rv3d,
        obj.matrix_world @ vertex.co,
    )

    if screen_co is None:
        raise AssertionError("Failed to project target vertex to screen")

    return screen_co

def generate_symmetry_stroke(screen_co, size=10.0, offsets=None):
    if offsets is None:
        offsets = [(float(i), 0.0) for i in range(5)]

    return [
        {
            "name": "stroke",
            "mouse": (screen_co.x + dx, screen_co.y + dy),
            "mouse_event": (screen_co.x + dx, screen_co.y + dy),
            "is_start": (i == 0),
            "location": (0, 0, 0),
            "pressure": 1.0,
            "time": 1.0,
            "size": size,
            "x_tilt": 0.0,
            "y_tilt": 0.0,
        }
        for i, (dx, dy) in enumerate(offsets)
    ]

def create_front_left_stroke(obj, mesh, size=10.0, offsets=None):
    context_override, region, rv3d = get_view3d_context()
    target_v = get_front_left_vertex(mesh)
    screen_co = project_vertex_to_screen(obj, target_v, region, rv3d)
    stroke = generate_symmetry_stroke(screen_co, size=size, offsets=offsets)
    return context_override, stroke
   
def execute_brush_stroke(context_override, operator, stroke):
    with bpy.context.temp_override(**context_override):
        return operator(
            stroke=stroke,
            override_location=True,
        )
