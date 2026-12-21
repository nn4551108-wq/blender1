# SPDX-FileCopyrightText: 2025 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later */
"""
blender -b --factory-startup --python tests/python/sculpt_paint/sculpt_brushes_test.py -- --testdir tests/files/mesh_paint/
"""

__all__ = (
    "main",
)

import math
import os
import pathlib
import sys
import unittest

import bpy

sys.path.append(os.path.dirname(os.path.realpath(__file__)))
from modules.test_helpers import AttributeType, BackendType, COLOR_BACKEND_TYPES, MASK_BACKEND_TYPES, get_attribute_data, set_view3d_context_override, generate_stroke, generate_monkey

args = None


class MeshBrushTests(unittest.TestCase):
    """
    Test that none of the included brushes create NaN or inf valued vertices
    """

    def _initialize(self, backend):
        """
        Reset the file to the initial working state, unfortunately `setUp` does not work with subTest if using the
        latter as parameterized tests.
        """
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.ed.undo_push()
        generate_monkey(backend)
        bpy.ops.sculpt.sculptmode_toggle()

    def _activate_brush(self, brush):
        """
        Activate a specified brush
        """
        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/{}'.format(brush))
        self.assertEqual({'FINISHED'}, result)

    def _check_stroke(self, backend, attribute, *, start_over_mesh=False, opts={}):
        """
        Compare the prior and post states of a brush stroke
        """
        if start_over_mesh:
            start_percent = (0.5, 0.5)
        else:
            start_percent = (0.0, 0.0)

        initial_data = get_attribute_data(backend, attribute)

        context_override = bpy.context.copy()
        set_view3d_context_override(context_override)
        with bpy.context.temp_override(**context_override):
            bpy.ops.sculpt.brush_stroke(
                stroke=generate_stroke(
                    context_override,
                    start_percent=start_percent),
                override_location=True, **opts)

        new_data = get_attribute_data(backend, attribute)

        # Note, depending on if the tests are run with asserts enabled or not, the test may fail before this point
        # inside blender itself.
        match attribute:
            case AttributeType.POSITION:
                all_valid = all([not math.isinf(pos) and not math.isnan(pos) for pos in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All position components should be rational values")
                self.assertTrue(any_different, "At least one position should be different from its original value")
            case AttributeType.MASK:
                all_valid = all([not math.isinf(mask) and not math.isnan(mask) for mask in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All mask values should be rational values")
                self.assertTrue(any_different, "At least one mask should be different from its original value")
            case AttributeType.FACE_SET:
                all_valid = all([face_set_id == 1 or face_set_id == 2 for face_set_id in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All face set values should be 1 or 2 valued")
                self.assertTrue(any_different, "At least one face set should be different from its original value")
            case AttributeType.COLOR:
                all_valid = all([not math.isinf(channel) and not math.isnan(channel) for channel in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All color components should be rational values")
                self.assertTrue(any_different,
                                "At least one color component should be different from its original value")
            case _:
                raise Exception("Invalid attribute type")

    def test_draw_brush_x_symmetry(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d

        def run_stroke(use_symmetry):
            self._initialize(BackendType.MESH)
            self._activate_brush("Draw")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = use_symmetry

            sculpt = bpy.context.tool_settings.sculpt
            sculpt.brush.use_unified_size = False
            sculpt.brush.size = 10

            initial_positions = [vertex.co.copy() for vertex in mesh.vertices]

            context_override = bpy.context.copy()
            set_view3d_context_override(context_override)

            region = context_override["region"]
            rv3d = context_override["area"].spaces.active.region_3d

            # Find a front-facing vertex well to the left of X = 0.
            candidates = [
                v for v in mesh.vertices
                if -0.8 < v.co.x < -0.5
                and -0.2 < v.co.z < 0.3
                and v.co.y < -0.4
            ]
            self.assertTrue(candidates, "No suitable front-facing vertex found")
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
                    "mouse": (screen_co.x + i * 1.0, screen_co.y),
                    "mouse_event": (screen_co.x + i * 1.0, screen_co.y),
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
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn('FINISHED', result)

            return initial_positions, [
                vertex.co.copy() for vertex in mesh.vertices
            ]

        initial, without_symmetry = run_stroke(False)
        _, with_symmetry = run_stroke(True)

        left_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x < -1e-5 and (after - before).length > 1e-6
        )

        right_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )

        right_changed_with = sum(
            1 for before, after in zip(initial, with_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )

        max_right_disp_with = max(
            (
                (after - before).length
                for before, after in zip(initial, with_symmetry)
                if before.x > 1e-5
            ),
            default=0.0,
        )

        max_left_disp_with = max(
            (
                (after - before).length
                for before, after in zip(initial, with_symmetry)
                if before.x < -1e-5
            ),
            default=0.0,
        )

        self.assertGreater(left_changed_without, 0)
        self.assertEqual(right_changed_without, 0)
        self.assertEqual(right_changed_with, left_changed_without)
        self.assertAlmostEqual(max_right_disp_with, max_left_disp_with, places=5)
    
    def test_draw_brush_gravity_x_symmetry(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d
        from mathutils import Vector

        def run_stroke(gravity):
            self._initialize(BackendType.MESH)
            self._activate_brush("Draw")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = True

            sculpt = bpy.context.tool_settings.sculpt
            sculpt.brush.use_unified_size = False
            sculpt.brush.size = 10

            empty = bpy.data.objects.new("GravityObj", None)
            bpy.context.collection.objects.link(empty)
            empty.rotation_euler = (0.0, math.radians(45.0), 0.0)
            bpy.context.view_layer.update()

            sculpt.gravity_object = empty
            sculpt.gravity = gravity

            initial_positions = [v.co.copy() for v in mesh.vertices]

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
            self.assertTrue(candidates, "No suitable front-facing vertex found")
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
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn("FINISHED", result)

            return initial_positions, [v.co.copy() for v in mesh.vertices]

        initial, no_gravity = run_stroke(0.0)
        _, with_gravity = run_stroke(0.5)

        gravity_displacement = [
            after - before
            for after, before in zip(with_gravity, no_gravity)
        ]

        left_gravity = [
            delta for vertex, delta in zip(initial, gravity_displacement)
            if vertex.x < -1e-5
        ]

        right_gravity = [
            delta for vertex, delta in zip(initial, gravity_displacement)
            if vertex.x > 1e-5
        ]

        self.assertTrue(left_gravity)
        self.assertTrue(right_gravity)

        sum_left = sum(left_gravity, Vector((0.0, 0.0, 0.0)))
        sum_right = sum(right_gravity, Vector((0.0, 0.0, 0.0)))

        self.assertGreater(max(delta.length for delta in left_gravity), 1e-3)
        self.assertGreater(max(delta.length for delta in right_gravity), 1e-3)

        self.assertAlmostEqual(sum_right.x, -sum_left.x, places=4)
        self.assertAlmostEqual(sum_right.z, sum_left.z, places=4)
        
    def test_draw_brush_radial_z_symmetry(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d

        def run_stroke(use_radial_symmetry):
            self._initialize(BackendType.MESH)
            self._activate_brush("Draw")

            obj = bpy.context.active_object
            mesh = obj.data

            mesh.use_mirror_x = False
            mesh.use_radial_symmetry = use_radial_symmetry
            mesh.radial_symmetry[2] = 4

            sculpt = bpy.context.tool_settings.sculpt
            sculpt.brush.use_unified_size = False
            sculpt.brush.size = 10

            initial_positions = [v.co.copy() for v in mesh.vertices]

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
            self.assertTrue(candidates, "No suitable front-facing vertex found")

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
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn("FINISHED", result)

            return initial_positions, [v.co.copy() for v in mesh.vertices]

        initial, without_radial = run_stroke(False)
        _, with_radial = run_stroke(True)

        radial_displacement = [
            radial - original
            for radial, original in zip(with_radial, initial)
        ]

        quadrant_displacements = {
            (-1, -1): [],
            (1, -1): [],
            (1, 1): [],
            (-1, 1): [],
        }

        for vertex, delta in zip(initial, radial_displacement):
            if abs(vertex.x) < 1e-5 or abs(vertex.y) < 1e-5:
                continue

            quadrant = (
                1 if vertex.x > 0 else -1,
                1 if vertex.y > 0 else -1,
            )
            quadrant_displacements[quadrant].append(delta)

        for quadrant, displacements in quadrant_displacements.items():
            self.assertTrue(displacements, f"No vertices found in quadrant {quadrant}")
            self.assertGreater(
                max(delta.length for delta in displacements),
                1e-3,
                f"No additional radial deformation in quadrant {quadrant}",
            )
    
    def test_draw_brush_x_symmetry_tip_motion_normal(self):
        import math
        from bpy_extras.view3d_utils import location_3d_to_region_2d
        from mathutils import Vector
        from mathutils.kdtree import KDTree

        def run_stroke(use_symmetry):
            self._initialize(BackendType.MESH)
            self._activate_brush("Draw")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = use_symmetry

            sculpt = bpy.context.tool_settings.sculpt
            brush = sculpt.brush
            brush.use_unified_size = False
            brush.size = 10

            # Anisotropic 45 degree cube tip so that orientation depends on tip_motion_normal.
            brush.tip_roundness = 0.0
            brush.tip_scale_x = 0.25
            brush.tip_settings.angle = math.radians(45.0)

            initial_positions = [vertex.co.copy() for vertex in mesh.vertices]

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
            self.assertTrue(candidates, "No suitable front-facing vertex found")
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
                    "mouse": (screen_co.x + i * 1.0, screen_co.y),
                    "mouse_event": (screen_co.x + i * 1.0, screen_co.y),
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
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn("FINISHED", result)

            return initial_positions, [
                vertex.co.copy() for vertex in mesh.vertices
            ]

        initial, without_symmetry = run_stroke(False)
        initial_with_symmetry, with_symmetry = run_stroke(True)

        # Ensure both runs started from identical geometry
        self.assertEqual(len(initial), len(initial_with_symmetry))
        for a, b in zip(initial, initial_with_symmetry):
            self.assertLess((a - b).length, 1e-7)

        left_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x < -1e-5 and (after - before).length > 1e-6
        )
        right_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )
        right_changed_with = sum(
            1 for before, after in zip(initial_with_symmetry, with_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )

        self.assertGreater(left_changed_without, 0)
        self.assertEqual(right_changed_without, 0)
        self.assertGreater(right_changed_with, 0)

        # Build a KDTree from the original geometry
        kd = KDTree(len(initial_with_symmetry))
        for idx, co in enumerate(initial_with_symmetry):
            kd.insert(co, idx)
        kd.balance()

        max_mirror_err = 0.0

        for before, after in zip(initial_with_symmetry, with_symmetry):
            if before.x < -1e-5 and (after - before).length > 1e-6:
                d_left = after - before
                mirrored_co = Vector((-before.x, before.y, before.z))

                _, r_idx, dist = kd.find(mirrored_co)
                self.assertLess(dist, 1e-4)

                d_right = with_symmetry[r_idx] - initial_with_symmetry[r_idx]
                self.assertGreater(d_right.length, 1e-6)

                expected_d_right = Vector((-d_left.x, d_left.y, d_left.z))
                mirror_error = (d_right - expected_d_right).length
                max_mirror_err = max(max_mirror_err, mirror_error)

        self.assertLess(max_mirror_err, 1e-5)

    def test_draw_brush_x_symmetry_view_normal(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d
        from mathutils import Vector
        from mathutils.kdtree import KDTree

        def run_stroke(use_symmetry):
            self._initialize(BackendType.MESH)
            self._activate_brush("Draw")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = use_symmetry

            sculpt = bpy.context.tool_settings.sculpt
            brush = sculpt.brush
            brush.use_unified_size = False
            brush.size = 10
            brush.use_frontface = True

            initial_positions = [vertex.co.copy() for vertex in mesh.vertices]

            context_override = bpy.context.copy()
            set_view3d_context_override(context_override)

            region = context_override["region"]
            rv3d = context_override["area"].spaces.active.region_3d

            view_inv = rv3d.view_matrix.inverted()
            view_normal = (
                obj.matrix_world.inverted().to_3x3()
                @ view_inv.to_3x3()
                @ Vector((0.0, 0.0, 1.0))
            ).normalized()

            self.assertGreater(abs(view_normal.x), 0.1)

            candidates = [
                v for v in mesh.vertices
                if -0.7 < v.co.x < -0.35
                and v.co.y < -0.3
                and v.normal.dot(view_normal) > 0.3
            ]
            self.assertTrue(candidates, "No suitable front-facing vertex found")
            target_v = max(candidates, key=lambda v: v.normal.dot(view_normal))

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
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn("FINISHED", result)

            return initial_positions, [
                vertex.co.copy() for vertex in mesh.vertices
            ]

        initial, without_symmetry = run_stroke(False)
        initial_with_symmetry, with_symmetry = run_stroke(True)

        self.assertEqual(len(initial), len(initial_with_symmetry))
        for a, b in zip(initial, initial_with_symmetry):
            self.assertLess((a - b).length, 1e-7)

        left_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x < -1e-5 and (after - before).length > 1e-6
        )
        right_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )
        right_changed_with = sum(
            1 for before, after in zip(initial_with_symmetry, with_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )

        self.assertGreater(left_changed_without, 0)
        self.assertEqual(right_changed_without, 0)
        self.assertGreater(right_changed_with, 0)

        kd = KDTree(len(initial_with_symmetry))
        for idx, co in enumerate(initial_with_symmetry):
            kd.insert(co, idx)
        kd.balance()

        max_mirror_err = 0.0
        mirrored_pairs = 0

        for before, after in zip(initial_with_symmetry, with_symmetry):
            if before.x < -1e-5 and (after - before).length > 1e-6:
                d_left = after - before
                mirrored_co = Vector((-before.x, before.y, before.z))

                _, r_idx, dist = kd.find(mirrored_co)
                self.assertLess(dist, 1e-4)
                self.assertGreater(initial_with_symmetry[r_idx].x, 1e-5)

                d_right = with_symmetry[r_idx] - initial_with_symmetry[r_idx]
                self.assertGreater(d_right.length, 1e-6)

                expected_d_right = Vector((-d_left.x, d_left.y, d_left.z))
                mirror_error = (d_right - expected_d_right).length
                max_mirror_err = max(max_mirror_err, mirror_error)
                mirrored_pairs += 1

        self.assertGreater(mirrored_pairs, 0)
        self.assertLess(max_mirror_err, 1e-5)
        
    def test_grab_brush_x_symmetry(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d

        def run_stroke(use_symmetry):
            self._initialize(BackendType.MESH)
            self._activate_brush("Grab")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = use_symmetry

            sculpt = bpy.context.tool_settings.sculpt
            sculpt.brush.use_unified_size = False
            sculpt.brush.size = 10

            initial_positions = [vertex.co.copy() for vertex in mesh.vertices]

            context_override = bpy.context.copy()
            set_view3d_context_override(context_override)

            region = context_override["region"]
            rv3d = context_override["area"].spaces.active.region_3d

            # Pick a front-facing vertex well to the left of X = 0
            candidates = [
                v for v in mesh.vertices
                if -0.8 < v.co.x < -0.5
                and -0.2 < v.co.z < 0.3
                and v.co.y < -0.4
            ]
            self.assertTrue(candidates, "No suitable front-facing vertex found")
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
                    "mouse": (screen_co.x + i * 2.0, screen_co.y + i * 1.0),
                    "mouse_event": (screen_co.x + i * 2.0, screen_co.y + i * 1.0),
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
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn('FINISHED', result)
            return initial_positions, [
                vertex.co.copy() for vertex in mesh.vertices
            ]

        initial, without_symmetry = run_stroke(False)
        _, with_symmetry = run_stroke(True)

        left_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x < -1e-5 and (after - before).length > 1e-6
        )
        right_changed_without = sum(
            1 for before, after in zip(initial, without_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )

        left_disps_with = [
            after - before
            for before, after in zip(initial, with_symmetry)
            if before.x < -1e-5 and (after - before).length > 1e-6
        ]
        right_disps_with = [
            after - before
            for before, after in zip(initial, with_symmetry)
            if before.x > 1e-5 and (after - before).length > 1e-6
        ]
        
        self.assertGreater(left_changed_without, 0)
        self.assertEqual(right_changed_without, 0)
        
        self.assertTrue(left_disps_with, "No left-side vertices were deformed")
        self.assertTrue(right_disps_with, "No right-side vertices were deformed")
        
        self.assertEqual(len(left_disps_with), left_changed_without)
        self.assertEqual(len(right_disps_with), left_changed_without)

        max_left_disp = max(d.length for d in left_disps_with)
        max_right_disp = max(d.length for d in right_disps_with)
        
        self.assertAlmostEqual(max_right_disp, max_left_disp, places=5)

        avg_left_x = sum(d.x for d in left_disps_with) / len(left_disps_with)
        avg_right_x = sum(d.x for d in right_disps_with) / len(right_disps_with)

        avg_left_z = sum(d.z for d in left_disps_with) / len(left_disps_with)
        avg_right_z = sum(d.z for d in right_disps_with) / len(right_disps_with)
        
        self.assertGreater(abs(avg_left_x), 1e-4)
        self.assertAlmostEqual(avg_right_x, -avg_left_x, places=5)
        self.assertAlmostEqual(avg_right_z, avg_left_z, places=5)
        
    def test_snake_hook_brush_x_symmetry_rake_rotation(self):
        from bpy_extras.view3d_utils import location_3d_to_region_2d
        from mathutils import Vector

        def run_stroke(use_symmetry, rake_factor):
            self._initialize(BackendType.MESH)
            self._activate_brush("Snake Hook")

            obj = bpy.context.active_object
            mesh = obj.data
            mesh.use_mirror_x = use_symmetry

            sculpt = bpy.context.tool_settings.sculpt
            sculpt.brush.use_unified_size = False
            sculpt.brush.size = 12
            sculpt.brush.rake_factor = rake_factor

            initial_positions = [vertex.co.copy() for vertex in mesh.vertices]

            context_override = bpy.context.copy()
            set_view3d_context_override(context_override)

            region = context_override["region"]
            rv3d = context_override["area"].spaces.active.region_3d

            # Pick a front-facing vertex well to the left of X = 0.
            candidates = [
                v for v in mesh.vertices
                if -0.8 < v.co.x < -0.5
                and -0.2 < v.co.z < 0.3
                and v.co.y < -0.4
            ]
            self.assertTrue(candidates, "No suitable front-facing vertex found")
            target_v = min(candidates, key=lambda v: v.co.y)

            screen_co = location_3d_to_region_2d(
                region,
                rv3d,
                obj.matrix_world @ target_v.co,
            )
            self.assertIsNotNone(screen_co)

            # Compare strokes with and without symmetry and rake rotation.
            offsets = [
                (0.0, 0.0),
                (5.0, 0.0),
                (10.0, 0.0),
                (10.0, 5.0),
                (10.0, 10.0),
                (5.0, 15.0),
            ]
            stroke = [
                {
                    "name": "stroke",
                    "mouse": (screen_co.x + dx, screen_co.y + dy),
                    "mouse_event": (screen_co.x + dx, screen_co.y + dy),
                    "is_start": (i == 0),
                    "location": (0, 0, 0),
                    "pressure": 1.0,
                    "time": 1.0,
                    "size": 12.0,
                    "x_tilt": 0.0,
                    "y_tilt": 0.0,
                }
                for i, (dx, dy) in enumerate(offsets)
            ]

            with bpy.context.temp_override(**context_override):
                result = bpy.ops.sculpt.brush_stroke(
                    stroke=stroke,
                    override_location=True,
                )

            self.assertIn('FINISHED', result)
            return initial_positions, [
                vertex.co.copy() for vertex in mesh.vertices
            ]

        # Run three cases: no symmetry with rake, symmetry without rake, and symmetry with rake.
        initial, without_symm = run_stroke(False, 1.0)
        _, with_symm_no_rake = run_stroke(True, 0.0)
        _, with_symm_rake = run_stroke(True, 1.0)

        left_changed_without = sum(
            1 for before, after in zip(initial, without_symm)
            if before.x < -1e-5 and (after - before).length > 1e-6
        )
        right_changed_without = sum(
            1 for before, after in zip(initial, without_symm)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )
        right_changed_with = sum(
            1 for before, after in zip(initial, with_symm_rake)
            if before.x > 1e-5 and (after - before).length > 1e-6
        )

        self.assertGreater(left_changed_without, 0)
        self.assertEqual(right_changed_without, 0)
        self.assertEqual(right_changed_with, left_changed_without)

        # Isolate the rake rotation contribution.
        rake_effect_left = [
            after_rake - after_no_rake
            for before, after_no_rake, after_rake in zip(
                initial, with_symm_no_rake, with_symm_rake
            )
            if before.x < -1e-5
        ]
        rake_effect_right = [
            after_rake - after_no_rake
            for before, after_no_rake, after_rake in zip(
                initial, with_symm_no_rake, with_symm_rake
            )
            if before.x > 1e-5
        ]
        
        self.assertTrue(rake_effect_left, "No left-side rake effect detected")
        self.assertTrue(rake_effect_right, "No right-side rake effect detected")

        max_rake_left = max(d.length for d in rake_effect_left)
        max_rake_right = max(d.length for d in rake_effect_right)
        
        self.assertGreater(max_rake_left, 1e-3)
        self.assertGreater(max_rake_right, 1e-3)
        self.assertAlmostEqual(max_rake_right, max_rake_left, places=5)

        sum_rake_left = sum(rake_effect_left, Vector((0.0, 0.0, 0.0)))
        sum_rake_right = sum(rake_effect_right, Vector((0.0, 0.0, 0.0)))
        
        self.assertAlmostEqual(sum_rake_right.x, -sum_rake_left.x, places=4)
        self.assertAlmostEqual(sum_rake_right.y, sum_rake_left.y, places=4)
        self.assertAlmostEqual(sum_rake_right.z, sum_rake_left.z, places=4)

    def test_blob_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blob")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_clay_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Clay")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_clay_strips_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Clay Strips")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_clay_thumb_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Clay Thumb")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_crease_polish_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Crease Polish")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_crease_sharp_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Crease Sharp")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_draw_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Draw")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_draw_sharp_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Draw Sharp")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_inflate_deflate_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Inflate/Deflate")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_fill_deepen_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Fill/Deepen")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_flatten_contrast_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Flatten/Contrast")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_plateau_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Plateau")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_scrape_multiplane_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Scrape Multiplane")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_scrape_fill_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Scrape/Fill")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_smooth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Smooth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_smooth_brush_invert_mode_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Smooth")
                self._check_stroke(backend, AttributeType.POSITION, opts={"mode": 'INVERT'})

    def test_trim_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Trim")
                self._check_stroke(backend, AttributeType.POSITION)

    @unittest.skip("Asserts in blender")
    def test_boundary_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Boundary")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_elastic_grab_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Elastic Grab")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_elastic_snake_hook_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Elastic Snake Hook")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_grab_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_grab_2d_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab 2D")
                self._check_stroke(backend, AttributeType.POSITION)

    @unittest.skip("Test currently fails")
    def test_grab_silhouette_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Silhouette")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_nudge_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Nudge")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_pinch_magnify_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pinch/Magnify")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_pose_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pose")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_pull_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pull")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_relax_pinch_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Relax Pinch")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_relax_slide_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Relax Slide")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_relax_brush_smooth_mode_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Relax Slide")
                self._check_stroke(backend, AttributeType.POSITION, opts={"brush_toggle": 'SMOOTH'})

    def test_snake_hook_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Snake Hook")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_thumb_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Thumb")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_twist_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Twist")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_mask_brush_creates_valid_data(self):
        for backend in MASK_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Mask")
                self._check_stroke(backend, AttributeType.MASK)

    def test_mask_brush_smooth_mode_creates_valid_data(self):
        for backend in MASK_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Mask")
                self._check_stroke(backend, AttributeType.MASK)

                self._check_stroke(backend, AttributeType.MASK, opts={"brush_toggle": 'SMOOTH'})

    def test_face_set_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Face Set Paint")
                self._check_stroke(backend, AttributeType.FACE_SET)

    def test_face_set_brush_smooth_mode_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Face Set Paint")
                self._check_stroke(backend, AttributeType.FACE_SET)

                self._check_stroke(backend, AttributeType.POSITION, opts={"brush_toggle": 'SMOOTH'})

    def test_airbrush_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Airbrush")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blend_hard_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blend Hard")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blend_soft_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blend Soft")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blend_square_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blend Square")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_blend_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Blend")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_hard_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_hard_pressure_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard Pressure")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_soft_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Soft")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_soft_pressure_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Soft Pressure")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_square_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Square")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_sharpen_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

                self._activate_brush("Sharpen")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_smear_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

                self._activate_brush("Smear")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blur_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

                self._activate_brush("Blur")
                self._check_stroke(backend, AttributeType.COLOR)

    @unittest.skip("Asserts in blender")
    def test_bend_boundary_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Bend Boundary Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_bend_twist_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Bend/Twist Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_drag_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Drag Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_expand_contract_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Expand/Contract Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    @unittest.skip("Test currently fails")
    def test_grab_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    @unittest.skip("Brush has a typo currently in the name, 'Grab Planar Cloth '")
    def test_grab_planar_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Planar Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    @unittest.skip("Test currently fails")
    def test_grab_random_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Random Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_inflate_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Inflate Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_pinch_folds_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pinch Folds Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_pinch_point_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pinch Point Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_push_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Push Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_stretch_move_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Stretch/Move Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    @unittest.skip("Asserts in blender")
    def test_twist_boundary_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Twist Boundary Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_multires_smear_brush_creates_valid_data(self):
        self._initialize(BackendType.MULTIRES)
        self._activate_brush("Draw")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)

        self._activate_brush("Smear Multires Displacement")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)

    def test_multires_erase_brush_creates_valid_data(self):
        self._initialize(BackendType.MULTIRES)
        self._activate_brush("Draw")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)

        self._activate_brush("Erase Multires Displacement")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)


def main():
    global args
    import argparse

    argv = [sys.argv[0]]
    if '--' in sys.argv:
        argv += sys.argv[sys.argv.index('--') + 1:]

    parser = argparse.ArgumentParser()
    parser.add_argument('--testdir', required=True, type=pathlib.Path)

    args, remaining = parser.parse_known_args(argv)

    unittest.main(argv=remaining, verbosity=2)


if __name__ == "__main__":
    main()
