# SPDX-FileCopyrightText: 2025 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later */
"""
blender -b --factory-startup --python tests/python/sculpt_paint/automask_test.py -- --testdir tests/files/sculpting/
"""

__all__ = (
    "main",
)

import os
import unittest
import sys
import pathlib
import numpy as np

import bpy

sys.path.append(os.path.dirname(os.path.realpath(__file__)))
from modules.test_helpers import AttributeType, BackendType, get_attribute_data, set_view3d_context_override, generate_stroke

args = None


def get_verts_without_face_set(mesh, attr_data, face_set):
    faces = np.where(attr_data != face_set)
    verts_per_face = [list(mesh.polygons[int(idx)].vertices) for idx in faces[0]]
    verts = [v for face_verts in verts_per_face for v in face_verts]

    return list(set(verts))


def get_verts_with_face_set(mesh, attr_data, face_set):
    faces = np.where(attr_data == face_set)
    verts_per_face = [list(mesh.polygons[int(idx)].vertices) for idx in faces[0]]
    verts = [v for face_verts in verts_per_face for v in face_verts]

    return list(set(verts))


def get_verts_with_island_id(attr_data, island_id):
    verts = np.where(attr_data == island_id)

    return verts


def get_verts_without_island_id(attr_data, island_id):
    verts = np.where(attr_data != island_id)

    return verts


class BrushAutomaskTest(unittest.TestCase):
    """
    Test that automasking prevents certain vertices from being modified
    """

    def setUp(self):
        bpy.ops.wm.open_mainfile(
            filepath=str(
                args.testdir /
                "monkey_realized_island_id_and_face_set.blend"),
            load_ui=False)
        bpy.ops.object.mode_set(mode="SCULPT")
        bpy.ops.ed.undo_push()

        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Draw')
        self.assertEqual({'FINISHED'}, result)

    def test_face_set_automasking_ignores_any_non_starting_face_set(self):
        # This test mesh has 3 face sets, 1 and 2 are used for the eyes, the rest of the monkey's head is 3
        ACTIVE_FACE_SET = 3
        bpy.data.scenes[0].tool_settings.sculpt.mesh_automasking_settings.use_automasking_face_sets = True

        initial_data = get_attribute_data(BackendType.MESH, AttributeType.POSITION)

        context_override = bpy.context.copy()
        set_view3d_context_override(context_override)
        with bpy.context.temp_override(**context_override):
            bpy.ops.sculpt.brush_stroke(
                stroke=generate_stroke(
                    context_override,
                    start_percent=(0.5, 0.5)),
                override_location=True)

        new_data = get_attribute_data(BackendType.MESH, AttributeType.POSITION)

        mesh = bpy.context.active_object.data
        num_faces = mesh.attributes.domain_size('FACE')
        face_set_data = np.zeros(num_faces, dtype=np.int32)
        face_set_attribute = mesh.attributes.get(".sculpt_face_set")
        face_set_attribute.data.foreach_get('value', np.ravel(face_set_data))

        verts_with_face_set = get_verts_with_face_set(mesh, face_set_data, ACTIVE_FACE_SET)

        filtered_initial_data = initial_data[verts_with_face_set]
        filtered_new_data = new_data[verts_with_face_set]

        any_different = any([orig != new for (orig, new) in zip(filtered_initial_data, filtered_new_data)])
        self.assertTrue(any_different, "At least one position should be different from its original value")

        verts_without_face_set = get_verts_without_face_set(mesh, face_set_data, ACTIVE_FACE_SET)

        filtered_initial_data = initial_data[verts_without_face_set]
        filtered_new_data = new_data[verts_without_face_set]

        all_same = all([orig == new for (orig, new) in zip(filtered_initial_data, filtered_new_data)])
        self.assertTrue(all_same, "Vertices that are not included in the original face sets should be unchanged")

    def test_topology_automasking_ignores_any_non_starting_island(self):
        # This test mesh has 3 island ids, 0 and 1 are used for the eyes, the rest of the monkey's head is 2
        ACTIVE_ISLAND_ID = 2
        bpy.data.scenes[0].tool_settings.sculpt.mesh_automasking_settings.use_automasking_topology = True

        initial_data = get_attribute_data(BackendType.MESH, AttributeType.POSITION)

        context_override = bpy.context.copy()
        set_view3d_context_override(context_override)
        with bpy.context.temp_override(**context_override):
            bpy.ops.sculpt.brush_stroke(
                stroke=generate_stroke(
                    context_override,
                    start_percent=(0.5, 0.5)),
                override_location=True)

        new_data = get_attribute_data(BackendType.MESH, AttributeType.POSITION)

        mesh = bpy.context.active_object.data
        num_faces = mesh.attributes.domain_size('POINT')
        island_id_data = np.zeros(num_faces, dtype=np.int32)
        island_id_attribute = mesh.attributes.get("island_id")
        island_id_attribute.data.foreach_get('value', np.ravel(island_id_data))

        verts_with_island_id = get_verts_with_island_id(island_id_data, ACTIVE_ISLAND_ID)

        filtered_initial_data = initial_data[verts_with_island_id]
        filtered_new_data = new_data[verts_with_island_id]

        any_different = any([orig != new for (orig, new) in zip(filtered_initial_data, filtered_new_data)])
        self.assertTrue(any_different, "At least one position should be different from its original value")

        verts_without_island_id = get_verts_without_island_id(island_id_data, ACTIVE_ISLAND_ID)

        filtered_initial_data = initial_data[verts_without_island_id]
        filtered_new_data = new_data[verts_without_island_id]

        all_same = all([orig == new for (orig, new) in zip(filtered_initial_data, filtered_new_data)])
        self.assertTrue(all_same, "Vertices that are not part of the initial mesh island should be unchanged")


class TopologyAutomaskRadiusTest(unittest.TestCase):
    """
    Test that brushes which constrain topology automasking to the brush radius don't affect geometry
    that is only connected outside of the brush radius.

    The test mesh is a torus with a gap cut out of it, the brush covers both sides of the gap.
    """

    GAP_ANGLE = 0.3
    BRUSH_RADIUS = 0.5

    def setUp(self):
        import bmesh
        import math

        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.mesh.primitive_torus_add(
            major_segments=96, minor_segments=12, major_radius=1.0, minor_radius=0.1)
        ob = bpy.context.active_object

        bm = bmesh.new()
        bm.from_mesh(ob.data)
        gap_faces = [f for f in bm.faces if abs(math.atan2(f.calc_center_median().y,
                                                           f.calc_center_median().x)) < self.GAP_ANGLE / 2]
        bmesh.ops.delete(bm, geom=gap_faces, context='FACES')
        bm.to_mesh(ob.data)
        bm.free()

        bpy.ops.object.mode_set(mode="SCULPT")
        bpy.ops.ed.undo_push()

        bpy.data.scenes[0].tool_settings.sculpt.mesh_automasking_settings.use_automasking_topology = True

    def stroke_across_gap(self, brush_name):
        import math
        from mathutils import Vector
        from bpy_extras.view3d_utils import location_3d_to_region_2d

        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/' + brush_name)
        self.assertEqual({'FINISHED'}, result)

        context_override = bpy.context.copy()
        set_view3d_context_override(context_override)
        region = context_override["region"]
        region_3d = context_override["area"].spaces.active.region_3d

        # Start on the top of the torus, just below the gap.
        start = Vector((math.cos(-self.GAP_ANGLE), math.sin(-self.GAP_ANGLE), 0.1))
        start_2d = location_3d_to_region_2d(region, region_3d, start)
        edge_2d = location_3d_to_region_2d(region, region_3d, start + Vector((self.BRUSH_RADIUS, 0.0, 0.0)))
        brush = bpy.context.tool_settings.sculpt.brush
        brush.size = int((edge_2d - start_2d).length * 2.0)

        stroke = []
        for i in range(20):
            stroke.append({
                "name": "stroke",
                "mouse": (0.0, 0.0),
                "mouse_event": start_2d + Vector((i * 2.0, 0.0)),
                "is_start": i == 0,
                "location": (0, 0, 0),
                "pressure": 1.0,
                "time": float(i),
                "size": float(brush.size),
                "x_tilt": 0,
                "y_tilt": 0,
            })

        initial_data = get_attribute_data(BackendType.MESH, AttributeType.POSITION).reshape(-1, 3)
        with bpy.context.temp_override(**context_override):
            bpy.ops.sculpt.brush_stroke(stroke=stroke, override_location=True)
        new_data = get_attribute_data(BackendType.MESH, AttributeType.POSITION).reshape(-1, 3)

        moved = np.linalg.norm(new_data - initial_data, axis=1) > 1e-6
        # Vertices across the gap, inside of the brush radius but only connected around the torus.
        angles = np.arctan2(initial_data[:, 1], initial_data[:, 0])
        distances = np.linalg.norm(initial_data - np.array(start), axis=1)
        far_side = (angles > 0.0) & (distances < self.BRUSH_RADIUS)
        near_side = (angles < 0.0) & (distances < self.BRUSH_RADIUS)
        self.assertTrue(far_side.any(), "The brush should cover vertices on the other side of the gap")
        return moved[near_side], moved[far_side]

    def test_constrained_brushes_ignore_geometry_connected_outside_radius(self):
        for brush_name in ("Grab", "Snake Hook"):
            with self.subTest(brush=brush_name):
                self.setUp()
                moved_near, moved_far = self.stroke_across_gap(brush_name)
                self.assertTrue(moved_near.any(), "Vertices under the start of the stroke should move")
                self.assertFalse(moved_far.any(),
                                 "Vertices only connected outside of the brush radius should not move")


def main():
    global args
    import argparse

    argv = [sys.argv[0]]
    if '--' in sys.argv:
        argv += sys.argv[sys.argv.index('--') + 1:]

    parser = argparse.ArgumentParser()
    parser.add_argument('--testdir', required=True, type=pathlib.Path)

    args, remaining = parser.parse_known_args(argv)

    unittest.main(argv=remaining)


if __name__ == "__main__":
    main()
