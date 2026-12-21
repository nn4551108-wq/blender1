# SPDX-FileCopyrightText: 2025 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later */
"""
blender -b --factory-startup --python tests/python/sculpt_paint/vertex_paint_brushes_test.py -- --testdir tests/files/mesh_paint/
"""

__all__ = (
    "main",
)

import numpy as np
import math
import os
import pathlib
import unittest
import sys

import bpy

sys.path.append(os.path.dirname(os.path.realpath(__file__)))
from modules.test_helpers import set_view3d_context_override, generate_stroke

args = None


def get_attribute_data(
        attribute_name='Attribute',
        attribute_domain='CORNER',
        attribute_size=4,
        attribute_type=np.float32):
    mesh = bpy.context.object.data

    num_elements = mesh.attributes.domain_size(attribute_domain)
    attribute_data = np.zeros((num_elements * attribute_size), dtype=attribute_type)

    attribute = mesh.attributes.get(attribute_name)
    meta_attribute = 'color'

    if attribute:
        attribute.data.foreach_get(meta_attribute, np.ravel(attribute_data))

    return attribute_data


class MeshBrushTests(unittest.TestCase):
    """
    Test that none of the included brushes create NaN or inf valued vertices
    """

    def setUp(self):
        bpy.ops.wm.open_mainfile(filepath=str(args.testdir / "30k_monkey.blend"), load_ui=False)
        bpy.ops.ed.undo_push()
        bpy.ops.paint.vertex_paint_toggle()

    def _activate_brush(self, brush):
        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_vertex.blend/Brush/{}'.format(brush))
        self.assertEqual({'FINISHED'}, result)

    def _check_paint_stroke(self):
        initial_data = get_attribute_data()

        context_override = bpy.context.copy()
        set_view3d_context_override(context_override)
        with bpy.context.temp_override(**context_override):
            bpy.ops.paint.vertex_paint(stroke=generate_stroke(context_override), override_location=True)

        new_data = get_attribute_data()

        # Note, depending on if the tests are run with asserts enabled or not, the test may fail before this point
        # inside blender itself.
        all_valid = all([not math.isinf(channel) and not math.isnan(channel) for channel in new_data])
        any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
        self.assertTrue(all_valid, "All color components should be rational values")
        self.assertTrue(any_different, "At least one color component should be different from its original value")
        
    def test_paint_hard_brush_x_symmetry(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d
        from mathutils import Vector
        from mathutils.kdtree import KDTree

        def run_stroke(use_symmetry):
            self.setUp()
            self._activate_brush("Paint Hard")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = use_symmetry

            brush = bpy.context.tool_settings.vertex_paint.brush
            brush.use_unified_size = False
            brush.size = 10
            brush.use_unified_color = False
            brush.color = (1.0, 0.0, 0.0)

            initial_colors = get_attribute_data().reshape(-1, 4).copy()

            context_override = bpy.context.copy()
            set_view3d_context_override(context_override)

            region = context_override["region"]
            rv3d = context_override["area"].spaces.active.region_3d

            candidates = [
                v for v in mesh.vertices
                if -0.8 < v.co.x < -0.5
                and -0.2 < v.co.z < 0.3
                and v.co.y < -0.4
            ]
            self.assertTrue(candidates)

            target_v = min(candidates, key=lambda v: v.co.y)

            screen_co = location_3d_to_region_2d(
                region,
                rv3d,
                obj.matrix_world @ target_v.co,
            )
            self.assertIsNotNone(screen_co)

            stroke = [
                {
                    "name": "stroke",
                    "mouse": (screen_co.x + i, screen_co.y),
                    "mouse_event": (screen_co.x + i, screen_co.y),
                    "is_start": (i == 0),
                    "location": (0, 0, 0),
                    "pressure": 1.0,
                    "time": 1.0,
                    "size": 10.0,
                    "x_tilt": 0.0,
                    "y_tilt": 0.0,
                }
                for i in range(5)
            ]

            with bpy.context.temp_override(**context_override):
                result = bpy.ops.paint.vertex_paint(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn("FINISHED", result)

            return initial_colors, get_attribute_data().reshape(-1, 4).copy()

        initial_colors, without_symmetry = run_stroke(False)
        initial_with_symmetry, with_symmetry = run_stroke(True)

        np.testing.assert_allclose(initial_colors, initial_with_symmetry)

        obj = bpy.context.active_object
        mesh = obj.data

        num_verts = len(mesh.vertices)
        num_corners = len(mesh.loops)

        vert_cos = np.zeros(num_verts * 3, dtype=np.float32)
        mesh.vertices.foreach_get("co", vert_cos)
        vert_cos = vert_cos.reshape(-1, 3)

        loop_verts = np.zeros(num_corners, dtype=np.int32)
        mesh.loops.foreach_get("vertex_index", loop_verts)

        loop_xs = vert_cos[loop_verts, 0]

        diff_without = np.linalg.norm(without_symmetry - initial_colors, axis=1)
        diff_with = np.linalg.norm(with_symmetry - initial_with_symmetry, axis=1)

        left_changed_without = int(np.sum(
            (loop_xs < -1e-5) & (diff_without > 1e-5)
        ))
        right_changed_without = int(np.sum(
            (loop_xs > 1e-5) & (diff_without > 1e-5)
        ))
        right_changed_with = int(np.sum(
            (loop_xs > 1e-5) & (diff_with > 1e-5)
        ))

        self.assertGreater(left_changed_without, 0)
        self.assertEqual(right_changed_without, 0)
        self.assertGreater(right_changed_with, 0)

        vert_color_delta = np.zeros((num_verts, 4), dtype=np.float32)
        vert_counts = np.zeros(num_verts, dtype=np.int32)

        np.add.at(vert_color_delta, loop_verts, with_symmetry - initial_with_symmetry)
        np.add.at(vert_counts, loop_verts, 1)
        vert_color_delta /= np.maximum(vert_counts[:, None], 1)

        kd = KDTree(num_verts)
        for idx, co in enumerate(vert_cos):
            kd.insert(co, idx)
        kd.balance()

        max_color_err = 0.0
        checked = 0

        for idx, co in enumerate(vert_cos):
            if co[0] >= -1e-5 or np.linalg.norm(vert_color_delta[idx]) <= 1e-5:
                continue

            _, r_idx, dist = kd.find(Vector((-co[0], co[1], co[2])))
            self.assertLess(dist, 1e-4)

            self.assertGreater(np.linalg.norm(vert_color_delta[r_idx]), 1e-5)

            color_err = np.linalg.norm(
                vert_color_delta[r_idx] - vert_color_delta[idx]
            )
            max_color_err = max(max_color_err, float(color_err))
            checked += 1

        self.assertGreater(checked, 0)
        self.assertLess(max_color_err, 1e-5)

    def test_airbrush_brush_creates_valid_data(self):
        self._activate_brush("Airbrush")
        self._check_paint_stroke()

    def test_paint_hard_brush_creates_valid_data(self):
        self._activate_brush("Paint Hard")
        self._check_paint_stroke()

    def test_paint_hard_pressure_brush_creates_valid_data(self):
        self._activate_brush("Paint Hard Pressure")
        self._check_paint_stroke()

    def test_paint_soft_brush_creates_valid_data(self):
        self._activate_brush("Paint Soft")
        self._check_paint_stroke()

    def test_paint_soft_pressure_brush_creates_valid_data(self):
        self._activate_brush("Paint Soft Pressure")
        self._check_paint_stroke()

    def test_average_brush_creates_valid_data(self):
        self._activate_brush("Paint Hard")
        self._check_paint_stroke()

        self._activate_brush("Average")
        self._check_paint_stroke()

    def test_blur_brush_creates_valid_data(self):
        self._activate_brush("Paint Hard")
        self._check_paint_stroke()

        self._activate_brush("Blur")
        self._check_paint_stroke()

    def test_smear_brush_creates_valid_data(self):
        self._activate_brush("Paint Hard")
        self._check_paint_stroke()

        self._activate_brush("Smear")
        self._check_paint_stroke()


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
