# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: Apache-2.0

# blender --background --factory-startup --python-exit-code 1 --python tests/python/bl_mesh_uv_maps.py
import sys
import tempfile
import unittest
from pathlib import Path

import bpy


class TestUVMapMove(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.mesh = bpy.data.meshes.new("UV test")
        self.mesh.from_pydata([(0, 0, 0), (1, 0, 0), (0, 1, 0)], [], [(0, 1, 2)])
        self.obj = bpy.data.objects.new("UV test", self.mesh)
        bpy.context.collection.objects.link(self.obj)
        bpy.context.view_layer.objects.active = self.obj
        self.obj.select_set(True)

    def add_maps(self, count=3):
        for i in range(count):
            layer = self.mesh.uv_layers.new(name="Map {:d}".format(i))
            layer.uv.foreach_set("vector", [i + 0.125, i + 0.25] * len(self.mesh.loops))
            layer.pin_ensure().data.foreach_set("value", [i % 2 == 0] * len(self.mesh.loops))
            # Interleave unrelated attributes with UV maps.
            attr = self.mesh.attributes.new("Other {:d}".format(i), 'FLOAT', 'POINT')
            attr.data.foreach_set("value", [i + 0.5] * len(self.mesh.vertices))

    def snapshot(self):
        def item_value(item):
            value = item.vector if hasattr(item, "vector") else item.value
            return value if isinstance(value, (bool, int, float, str)) else tuple(value)

        return {
            attr.name: (
                attr.domain,
                attr.data_type,
                tuple(item_value(item) for item in attr.data),
            )
            for attr in self.mesh.attributes
        }

    def roles(self):
        mesh = self.mesh
        return (
            mesh.uv_layers.active.name,
            next(layer.name for layer in mesh.uv_layers if layer.active_render),
            mesh.uv_layers[mesh.uv_layer_clone_index].name,
            mesh.uv_layers[mesh.uv_layer_stencil_index].name,
            mesh.attributes.active.name if mesh.attributes.active else None,
        )

    def test_move_preserves_data_and_roles(self):
        self.add_maps()
        mesh = self.mesh
        mesh.uv_layers.active_index = 1
        mesh.uv_layers[0].active_render = True
        mesh.uv_layer_clone_index = 1
        mesh.uv_layer_stencil_index = 2
        mesh.attributes.active = mesh.attributes["Map 0"]
        before = self.snapshot()
        roles = self.roles()
        pointers = {attr.name: attr.as_pointer() for attr in mesh.attributes}
        order = list(mesh.attributes.keys())
        a, b = order.index("Map 0"), order.index("Map 1")
        order[a], order[b] = order[b], order[a]

        self.assertEqual(bpy.ops.mesh.uv_texture_move(direction='UP'), {'FINISHED'})
        self.assertEqual(list(mesh.uv_layers.keys()), ["Map 1", "Map 0", "Map 2"])
        self.assertEqual(list(mesh.attributes.keys()), order)
        self.assertEqual(mesh.uv_layers.active_index, 0)
        self.assertEqual(self.roles(), roles)
        self.assertEqual(self.snapshot(), before)
        self.assertEqual({attr.name: attr.as_pointer() for attr in mesh.attributes}, pointers)
        self.assertEqual(bpy.ops.mesh.uv_texture_move(direction='DOWN'), {'FINISHED'})
        self.assertEqual(list(mesh.uv_layers.keys()), ["Map 0", "Map 1", "Map 2"])
        self.assertEqual(self.roles(), roles)
        self.assertEqual(self.snapshot(), before)

    def test_active_attribute_source_and_unrelated(self):
        self.add_maps()
        for name in ("Map 1", "Other 1"):
            self.mesh.uv_layers.active_index = 1
            self.mesh.attributes.active = self.mesh.attributes[name]
            bpy.ops.mesh.uv_texture_move(direction='UP')
            self.assertEqual(self.mesh.attributes.active.name, name)
            bpy.ops.mesh.uv_texture_move(direction='DOWN')
            self.assertEqual(self.mesh.attributes.active.name, name)

    def test_boundaries(self):
        self.add_maps()
        self.mesh.uv_layers.active_index = 0
        before = self.snapshot()
        self.assertEqual(bpy.ops.mesh.uv_texture_move(direction='UP'), {'CANCELLED'})
        self.mesh.uv_layers.active_index = 2
        self.assertEqual(bpy.ops.mesh.uv_texture_move(direction='DOWN'), {'CANCELLED'})
        self.assertEqual(list(self.mesh.uv_layers.keys()), ["Map 0", "Map 1", "Map 2"])
        self.assertEqual(self.snapshot(), before)

    def test_poll(self):
        self.assertFalse(bpy.ops.mesh.uv_texture_move.poll())
        self.add_maps(1)
        self.assertFalse(bpy.ops.mesh.uv_texture_move.poll())
        self.mesh.uv_layers.new(name="Second")
        self.assertTrue(bpy.ops.mesh.uv_texture_move.poll())
        other_mesh = bpy.data.meshes.new("Pinned mesh")
        with bpy.context.temp_override(mesh=other_mesh):
            self.assertFalse(bpy.ops.mesh.uv_texture_move.poll())
        bpy.ops.object.mode_set(mode='EDIT')
        self.assertFalse(bpy.ops.mesh.uv_texture_move.poll())
        bpy.ops.object.mode_set(mode='OBJECT')
        bpy.context.view_layer.objects.active = None
        self.assertFalse(bpy.ops.mesh.uv_texture_move.poll())

    def test_shared_mesh_and_shape_keys(self):
        self.add_maps()
        shared = bpy.data.objects.new("Shared", self.mesh)
        bpy.context.collection.objects.link(shared)
        self.obj.shape_key_add(name="Basis")
        key = self.obj.shape_key_add(name="Shape")
        key.data[0].co.z = 2
        self.mesh.uv_layers.active_index = 1
        bpy.ops.mesh.uv_texture_move(direction='UP')
        self.assertEqual(list(shared.data.uv_layers.keys()), ["Map 1", "Map 0", "Map 2"])
        self.assertEqual(key.data[0].co.z, 2)
        self.assertEqual(len(self.mesh.vertices), 3)
        self.assertEqual(len(self.mesh.polygons), 1)

    def test_eight_maps_and_save_reload(self):
        self.add_maps(8)
        self.mesh.uv_layers.active_index = 7
        before = self.snapshot()
        for _ in range(7):
            self.assertEqual(bpy.ops.mesh.uv_texture_move(direction='UP'), {'FINISHED'})
        expected = ["Map 7"] + ["Map {:d}".format(i) for i in range(7)]
        self.assertEqual(list(self.mesh.uv_layers.keys()), expected)
        self.assertEqual(self.mesh.uv_layers.active.name, "Map 7")
        self.assertEqual(self.snapshot(), before)
        with tempfile.TemporaryDirectory() as directory:
            filepath = str(Path(directory) / "uv_order.blend")
            bpy.ops.wm.save_as_mainfile(filepath=filepath)
            bpy.ops.wm.open_mainfile(filepath=filepath)
            self.mesh = bpy.context.object.data
            self.assertEqual(list(self.mesh.uv_layers.keys()), expected)
            self.assertEqual(self.mesh.uv_layers.active.name, "Map 7")
            self.assertEqual(self.snapshot(), before)

    def test_undo_redo(self):
        self.add_maps()
        bpy.context.preferences.edit.use_global_undo = True
        self.mesh.uv_layers.active_index = 1
        bpy.ops.ed.undo_push(message="Before UV move")
        bpy.ops.mesh.uv_texture_move(direction='UP')
        # Explicitly push the result since background execution has no UI event loop.
        bpy.ops.ed.undo_push(message="After UV move")
        bpy.ops.ed.undo()
        self.mesh = bpy.context.object.data
        self.assertEqual(list(self.mesh.uv_layers.keys()), ["Map 0", "Map 1", "Map 2"])
        self.assertEqual(self.mesh.uv_layers.active_index, 1)
        bpy.ops.ed.redo()
        self.mesh = bpy.context.object.data
        self.assertEqual(list(self.mesh.uv_layers.keys()), ["Map 1", "Map 0", "Map 2"])
        self.assertEqual(self.mesh.uv_layers.active_index, 0)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]] + (sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []))
