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

from symmetry_test_utils import (
    create_front_left_stroke,
    generate_symmetry_stroke,
    get_view3d_context,
    project_vertex_to_screen,
    setup_symmetry_test,
    execute_brush_stroke,
)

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
        def run_stroke(use_symmetry):
            obj, mesh = setup_symmetry_test(self, "Draw", use_symmetry, brush_size=10)
            initial_positions = [v.co.copy() for v in mesh.vertices]
            context_override, stroke = create_front_left_stroke(obj, mesh)

            result = execute_brush_stroke(context_override,bpy.ops.sculpt.brush_stroke,stroke,)
            self.assertIn("FINISHED", result)

            return sum(
                1 for before, after in zip(initial_positions, mesh.vertices)
                if (after.co - before).length > 1e-6
            )

        changed_without_symmetry = run_stroke(False)
        changed_with_symmetry = run_stroke(True)

        self.assertGreater(changed_without_symmetry, 0)
        self.assertAlmostEqual(changed_with_symmetry,changed_without_symmetry * 2,delta=max(2, changed_without_symmetry * 0.25),)

    def test_draw_brush_gravity_x_symmetry(self):
        def run_stroke(gravity):
            obj, mesh = setup_symmetry_test(self, "Draw", use_symmetry=True, brush_size=10)
            sculpt = bpy.context.tool_settings.sculpt
            empty = bpy.data.objects.new("GravityObj", None)
            bpy.context.collection.objects.link(empty)
            empty.rotation_euler = (0.0, math.radians(45.0), 0.0)
            bpy.context.view_layer.update()

            sculpt.gravity_object = empty
            sculpt.gravity = gravity

            initial_positions = [v.co.copy() for v in mesh.vertices]
            context_override, stroke = create_front_left_stroke(obj, mesh)

            result = execute_brush_stroke(context_override,bpy.ops.sculpt.brush_stroke,stroke,)
            self.assertIn("FINISHED", result)

            return initial_positions, [v.co.copy() for v in mesh.vertices]

        initial, no_gravity = run_stroke(0.0)
        _, with_gravity = run_stroke(0.5)

        gravity_displacement = [
            after - before
            for after, before in zip(with_gravity, no_gravity)
        ]

        left_changed = sum(
            1 for vertex, delta in zip(initial, gravity_displacement)
            if vertex.x < -1e-5 and delta.length > 1e-6
        )

        right_changed = sum(
            1 for vertex, delta in zip(initial, gravity_displacement)
            if vertex.x > 1e-5 and delta.length > 1e-6
        )

        self.assertGreater(left_changed, 0)
        self.assertAlmostEqual(right_changed, left_changed, delta=max(2, left_changed * 0.25))

    def test_draw_brush_radial_z_symmetry(self):
        def run_stroke(use_radial_symmetry):
            obj, mesh = setup_symmetry_test(self, "Draw", use_symmetry=False, brush_size=10)
            mesh.use_radial_symmetry = use_radial_symmetry
            mesh.radial_symmetry[2] = 4
            initial_positions = [v.co.copy() for v in mesh.vertices]
            context_override, stroke = create_front_left_stroke(obj, mesh)

            result = execute_brush_stroke(context_override,bpy.ops.sculpt.brush_stroke,stroke,)
            self.assertIn("FINISHED", result)

            quadrant_counts = {}
            for before, after in zip(initial_positions, mesh.vertices):
                if abs(before.x) < 1e-5 or abs(before.y) < 1e-5:
                    continue
                if (after.co - before).length > 1e-6:
                    quadrant = (1 if before.x > 0 else -1, 1 if before.y > 0 else -1)
                    quadrant_counts[quadrant] = quadrant_counts.get(quadrant, 0) + 1
            return quadrant_counts

        quadrants_without_radial = run_stroke(False)
        quadrants_with_radial = run_stroke(True)

        self.assertEqual(len(quadrants_without_radial), 1)
        self.assertEqual(len(quadrants_with_radial), 4)

    def test_draw_brush_x_symmetry_tip_motion_normal(self):
        def run_stroke(use_symmetry):
            obj, mesh = setup_symmetry_test(self, "Draw", use_symmetry, brush_size=10)
            brush = bpy.context.tool_settings.sculpt.brush

            brush.tip_roundness = 0.0
            brush.tip_scale_x = 0.25
            brush.tip_settings.angle = math.radians(45.0)

            initial_positions = [v.co.copy() for v in mesh.vertices]
            context_override, stroke = create_front_left_stroke(obj, mesh)

            result = execute_brush_stroke(context_override,bpy.ops.sculpt.brush_stroke,stroke,)
            self.assertIn("FINISHED", result)

            return sum(
                1 for before, after in zip(initial_positions, mesh.vertices)
                if (after.co - before).length > 1e-6
            )

        changed_without_symmetry = run_stroke(False)
        changed_with_symmetry = run_stroke(True)

        self.assertGreater(changed_without_symmetry, 0)
        self.assertAlmostEqual(changed_with_symmetry,changed_without_symmetry * 2,delta=max(2, changed_without_symmetry * 0.25),)

    def test_draw_brush_x_symmetry_view_normal(self):
        from mathutils import Vector

        def run_stroke(use_symmetry):
            obj, mesh = setup_symmetry_test(self, "Draw", use_symmetry, brush_size=10)
            brush = bpy.context.tool_settings.sculpt.brush
            brush.use_frontface = True
            context_override, region, rv3d = get_view3d_context()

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

            initial_positions = [v.co.copy() for v in mesh.vertices]

            screen_co = project_vertex_to_screen(obj, target_v, region, rv3d)
            stroke = generate_symmetry_stroke(screen_co)

            result = execute_brush_stroke(context_override,bpy.ops.sculpt.brush_stroke,stroke,)
            self.assertIn("FINISHED", result)

            return sum(
                1 for before, after in zip(initial_positions, mesh.vertices)
                if (after.co - before).length > 1e-6
            )

        changed_without_symmetry = run_stroke(False)
        changed_with_symmetry = run_stroke(True)

        self.assertGreater(changed_without_symmetry, 0)
        self.assertAlmostEqual(changed_with_symmetry,changed_without_symmetry * 2,delta=max(2, changed_without_symmetry * 0.25),)

    def test_grab_brush_x_symmetry(self):
        def run_stroke(use_symmetry):
            obj, mesh = setup_symmetry_test(self, "Grab", use_symmetry, brush_size=10)
            initial_positions = [v.co.copy() for v in mesh.vertices]
            context_override, stroke = create_front_left_stroke(obj,mesh,offsets=[(i * 2.0, i * 1.0) for i in range(5)],)
            
            result = execute_brush_stroke(context_override,bpy.ops.sculpt.brush_stroke,stroke,)
            self.assertIn("FINISHED", result)

            return sum(
                1 for before, after in zip(initial_positions, mesh.vertices)
                if (after.co - before).length > 1e-6
            )

        changed_without_symmetry = run_stroke(False)
        changed_with_symmetry = run_stroke(True)

        self.assertGreater(changed_without_symmetry, 0)
        self.assertAlmostEqual(changed_with_symmetry,changed_without_symmetry * 2,delta=max(2, changed_without_symmetry * 0.25),)

    def test_snake_hook_brush_x_symmetry_rake_rotation(self):
        def run_stroke(use_symmetry, rake_factor):
            obj, mesh = setup_symmetry_test(self, "Snake Hook", use_symmetry, brush_size=12,)
            bpy.context.tool_settings.sculpt.brush.rake_factor = rake_factor

            initial_positions = [v.co.copy() for v in mesh.vertices]
            offsets = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0),(10.0, 5.0), (10.0, 10.0), (5.0, 15.0),]
            context_override, stroke = create_front_left_stroke(obj, mesh, size=12.0, offsets=offsets,)
            result = execute_brush_stroke(context_override, bpy.ops.sculpt.brush_stroke, stroke,)
            self.assertIn("FINISHED", result)

            return initial_positions, [v.co.copy() for v in mesh.vertices]

        initial, without_symmetry = run_stroke(False, 1.0)
        _, with_symmetry_no_rake = run_stroke(True, 0.0)
        _, with_symmetry_rake = run_stroke(True, 1.0)

        changed = lambda positions: sum(
            1 for before, after in zip(initial, positions)
            if (after - before).length > 1e-6
        )

        changed_without = changed(without_symmetry)
        changed_with = changed(with_symmetry_rake)

        self.assertGreater(changed_without, 0)
        self.assertAlmostEqual(changed_with, changed_without * 2,delta=max(2, changed_without * 0.25),)

        rake_changes = [
            (before, (rake - no_rake).length)
            for before, no_rake, rake in zip(
                initial, with_symmetry_no_rake, with_symmetry_rake,
            )
        ]
        left = sum(1 for v, d in rake_changes if v.x < -1e-5 and d > 1e-6)
        right = sum(1 for v, d in rake_changes if v.x > 1e-5 and d > 1e-6)

        self.assertGreater(left, 0)
        self.assertAlmostEqual(right, left, delta=max(2, left * 0.25))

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
