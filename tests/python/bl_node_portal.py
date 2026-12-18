# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import argparse
import pathlib
import sys
import tempfile
import unittest

import bmesh
import bpy

args = None


def new_portal_pair(tree, clear_items=True):
    input_node = tree.nodes.new("NodePortalInput")
    output_node = tree.nodes.new("NodePortalOutput")
    input_node.pair_with_output(output_node)
    if clear_items:
        output_node.portal_items.clear()
    return input_node, output_node


def link_to_portal_input(tree, source_socket, input_node):
    tree.links.new(source_socket, input_node.inputs[-1], handle_dynamic_sockets=True)


class PortalNodeTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)

    def test_pairing(self):
        tree = bpy.data.node_groups.new("Portal", "GeometryNodeTree")
        input_node, output_node = new_portal_pair(tree)

        self.assertEqual(input_node.paired_output, output_node)
        self.assertFalse(hasattr(input_node, "hide_link"))
        self.assertFalse(hasattr(output_node, "hide_link"))

    def test_default_geometry_item(self):
        tree = bpy.data.node_groups.new("Portal Default", "GeometryNodeTree")
        input_node, output_node = new_portal_pair(tree, clear_items=False)
        tree.update_tag()

        self.assertEqual(len(output_node.portal_items), 1)
        self.assertEqual(output_node.portal_items[0].socket_type, 'GEOMETRY')
        self.assertEqual(input_node.inputs[0].bl_idname, "NodeSocketGeometry")
        self.assertEqual(output_node.outputs[0].bl_idname, "NodeSocketGeometry")

    def test_dynamic_socket_types(self):
        tree = bpy.data.node_groups.new("Portal", "GeometryNodeTree")
        input_node, output_node = new_portal_pair(tree)

        geometry = tree.nodes.new("GeometryNodeMeshCube")
        value = tree.nodes.new("ShaderNodeValue")
        link_to_portal_input(tree, geometry.outputs["Mesh"], input_node)
        link_to_portal_input(tree, value.outputs[0], input_node)
        tree.update_tag()

        self.assertEqual(len(input_node.inputs), 3)
        self.assertEqual(len(output_node.outputs), 3)
        self.assertEqual(
            [socket.bl_idname for socket in input_node.inputs[:-1]],
            ["NodeSocketGeometry", "NodeSocketFloat"])
        self.assertEqual(
            [socket.bl_idname for socket in output_node.outputs[:-1]],
            ["NodeSocketGeometry", "NodeSocketFloat"])
        self.assertEqual(
            [socket.identifier for socket in input_node.inputs[:-1]],
            [socket.identifier for socket in output_node.outputs[:-1]])

        # Links can also create sockets from the output side.
        output_tree = bpy.data.node_groups.new("Portal Output", "GeometryNodeTree")
        output_input, output_output = new_portal_pair(output_tree)
        set_position = output_tree.nodes.new("GeometryNodeSetPosition")
        output_tree.links.new(
            output_output.outputs[-1],
            set_position.inputs["Geometry"],
            handle_dynamic_sockets=True)
        output_tree.update_tag()

        self.assertEqual(len(output_input.inputs), 2)
        self.assertEqual(len(output_output.outputs), 2)
        self.assertEqual(output_input.inputs[0].bl_idname, "NodeSocketGeometry")
        self.assertEqual(output_output.outputs[0].bl_idname, "NodeSocketGeometry")
        self.assertTrue(set_position.inputs["Geometry"].is_linked)

        shader_tree = bpy.data.node_groups.new("Portal Shader", "ShaderNodeTree")
        shader_input, shader_output = new_portal_pair(shader_tree)
        rgb = shader_tree.nodes.new("ShaderNodeRGB")
        emission = shader_tree.nodes.new("ShaderNodeEmission")
        link_to_portal_input(shader_tree, rgb.outputs["Color"], shader_input)
        shader_tree.links.new(shader_output.outputs[0], emission.inputs["Color"])
        shader_tree.update_tag()

        self.assertEqual(shader_input.inputs[0].bl_idname, "NodeSocketColor")
        self.assertEqual(shader_output.outputs[0].bl_idname, "NodeSocketColor")

    def test_structure_type_inference(self):
        tree = bpy.data.node_groups.new("Portal Structure Type", "GeometryNodeTree")
        tree.interface.new_socket(name="Offset", in_out='INPUT', socket_type='NodeSocketVector')
        group_input = tree.nodes.new("NodeGroupInput")
        input_node, output_node = new_portal_pair(tree)
        set_position = tree.nodes.new("GeometryNodeSetPosition")

        link_to_portal_input(tree, group_input.outputs["Offset"], input_node)
        tree.links.new(output_node.outputs[0], set_position.inputs["Offset"])
        tree.update_tag()

        self.assertEqual(input_node.inputs[0].inferred_structure_type, "FIELD")
        self.assertEqual(output_node.outputs[0].inferred_structure_type, "FIELD")
        self.assertEqual(group_input.outputs["Offset"].inferred_structure_type, "FIELD")

    def test_geometry_field_passthrough(self):
        tree = bpy.data.node_groups.new("Portal Field", "GeometryNodeTree")
        tree.interface.new_socket(name="Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
        tree.interface.new_socket(name="Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')

        group_input = tree.nodes.new("NodeGroupInput")
        group_output = tree.nodes.new("NodeGroupOutput")
        position = tree.nodes.new("GeometryNodeInputPosition")
        input_node, output_node = new_portal_pair(tree)
        geometry_input, geometry_output = new_portal_pair(tree)
        set_position = tree.nodes.new("GeometryNodeSetPosition")

        link_to_portal_input(tree, group_input.outputs["Geometry"], geometry_input)
        tree.links.new(geometry_output.outputs[0], set_position.inputs["Geometry"])
        link_to_portal_input(tree, position.outputs["Position"], input_node)
        tree.links.new(output_node.outputs[0], set_position.inputs["Offset"])
        tree.links.new(set_position.outputs["Geometry"], group_output.inputs["Geometry"])
        tree.update_tag()

        mesh = bpy.data.meshes.new("Cube")
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0)
        bm.to_mesh(mesh)
        bm.free()

        obj = bpy.data.objects.new("Cube", mesh)
        bpy.context.collection.objects.link(obj)
        modifier = obj.modifiers.new("GeometryNodes", "NODES")
        modifier.node_group = tree
        bpy.context.view_layer.update()

        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        evaluated_mesh = evaluated.to_mesh()
        try:
            self.assertEqual(len(evaluated_mesh.vertices), 8)
            for vertex in evaluated_mesh.vertices:
                # The position field is passed through Portal and used as offset.
                self.assertAlmostEqual(abs(vertex.co.x), 1.0, places=5)
        finally:
            evaluated.to_mesh_clear()

    def test_shader_inline_passthrough(self):
        material = bpy.data.materials.new("Portal")
        tree = material.node_tree
        tree.nodes.clear()

        rgb = tree.nodes.new("ShaderNodeRGB")
        input_node, output_node = new_portal_pair(tree)
        emission = tree.nodes.new("ShaderNodeEmission")
        output = tree.nodes.new("ShaderNodeOutputMaterial")

        link_to_portal_input(tree, rgb.outputs["Color"], input_node)
        tree.links.new(output_node.outputs[0], emission.inputs["Color"])
        tree.links.new(emission.outputs["Emission"], output.inputs["Surface"])
        tree.update_tag()

        inlined = bpy.types.InlineShaderNodes.from_material(material)
        inlined_tree = inlined.node_tree
        self.assertNotIn("NodePortalInput", [node.bl_idname for node in inlined_tree.nodes])
        self.assertNotIn("NodePortalOutput", [node.bl_idname for node in inlined_tree.nodes])
        inlined_emission = next(node for node in inlined_tree.nodes if node.bl_idname == "ShaderNodeEmission")
        self.assertTrue(inlined_emission.inputs["Color"].is_linked)
        self.assertEqual(inlined_emission.inputs["Color"].links[0].from_node.bl_idname, "ShaderNodeRGB")

    def test_compositor_render_passthrough(self):
        blend_path = args.testdir / "compositor/input/node_value.blend"
        bpy.ops.wm.open_mainfile(filepath=str(blend_path))
        scene = bpy.context.scene
        tree = scene.compositing_node_group
        value_node = tree.nodes["Value"]
        group_output = tree.nodes["Group Output"]

        with tempfile.TemporaryDirectory() as tempdir:
            tempdir = pathlib.Path(tempdir)
            scene.render.compositor_device = 'CPU'

            scene.render.filepath = str(tempdir / "original.png")
            bpy.ops.render.render(write_still=True)
            original = bpy.data.images.load(str(tempdir / "original.png"))

            for link in list(tree.links):
                if link.from_node == value_node and link.to_node == group_output:
                    tree.links.remove(link)
            input_node, output_node = new_portal_pair(tree)
            link_to_portal_input(tree, value_node.outputs["Value"], input_node)
            tree.links.new(output_node.outputs[0], group_output.inputs["Image"])
            tree.update_tag()

            self.assertEqual(input_node.inputs[0].bl_idname, "NodeSocketFloat")
            self.assertEqual(output_node.outputs[0].bl_idname, "NodeSocketFloat")

            scene.render.filepath = str(tempdir / "portal.png")
            bpy.context.view_layer.update()
            bpy.ops.render.render(write_still=True)
            rendered = bpy.data.images.load(str(tempdir / "portal.png"))

            self.assertEqual(tuple(original.size), tuple(rendered.size))
            for original_value, render_value in zip(original.pixels, rendered.pixels):
                self.assertAlmostEqual(original_value, render_value, places=4)

    def test_pairing_selection_copy(self):
        blend_path = args.testdir / "node_group/link_drag_search.blend"
        bpy.ops.wm.open_mainfile(filepath=str(blend_path))
        tree = bpy.data.node_groups["Geometry Nodes"]
        for node in list(tree.nodes):
            tree.nodes.remove(node)

        input_node, output_node = new_portal_pair(tree)
        geometry = tree.nodes.new("GeometryNodeMeshCube")
        link_to_portal_input(tree, geometry.outputs["Mesh"], input_node)
        input_node.select = True
        output_node.select = False

        window = bpy.context.window or bpy.context.window_manager.windows[0]
        screen = window.screen
        area = next(area for area in screen.areas
                    if area.type == 'NODE_EDITOR' and area.spaces[0].tree_type == 'GeometryNodeTree')
        region = next(region for region in area.regions if region.type == 'WINDOW')
        space = area.spaces[0]
        space.node_tree = tree
        tree.nodes.active = input_node
        context_override = bpy.context.copy()
        context_override.update({
            "window": window,
            "screen": screen,
            "area": area,
            "region": region,
            "space_data": space,
            "selected_nodes": [input_node],
            "active_node": input_node,
        })

        with bpy.context.temp_override(**context_override):
            bpy.ops.node.duplicate()

        inputs = [node for node in tree.nodes if node.bl_idname == "NodePortalInput"]
        outputs = [node for node in tree.nodes if node.bl_idname == "NodePortalOutput"]
        self.assertEqual(len(inputs), 2)
        self.assertEqual(len(outputs), 2)
        for node in inputs:
            self.assertIsNotNone(node.paired_output)
            self.assertIn(node.paired_output, outputs)
            self.assertEqual(node.inputs[0].bl_idname, "NodeSocketGeometry")
            self.assertEqual(node.paired_output.outputs[0].bl_idname, "NodeSocketGeometry")

        for node in tree.nodes:
            node.select = False
        input_node.select = True
        context_override["selected_nodes"] = [input_node]
        with bpy.context.temp_override(**context_override):
            bpy.ops.node.clipboard_copy()
        context_override["selected_nodes"] = []
        with bpy.context.temp_override(**context_override):
            bpy.ops.node.clipboard_paste()

        inputs = [node for node in tree.nodes if node.bl_idname == "NodePortalInput"]
        outputs = [node for node in tree.nodes if node.bl_idname == "NodePortalOutput"]
        self.assertEqual(len(inputs), 3)
        self.assertEqual(len(outputs), 3)
        for node in inputs:
            self.assertIsNotNone(node.paired_output)
            self.assertIn(node.paired_output, outputs)
            self.assertEqual(node.inputs[0].bl_idname, "NodeSocketGeometry")
            self.assertEqual(node.paired_output.outputs[0].bl_idname, "NodeSocketGeometry")


def main():
    global args
    if '--' in sys.argv:
        argv = [sys.argv[0]] + sys.argv[sys.argv.index('--') + 1:]
    else:
        argv = sys.argv

    parser = argparse.ArgumentParser()
    parser.add_argument('--testdir', required=True, type=pathlib.Path)
    args, remaining = parser.parse_known_args(argv)
    unittest.main(argv=remaining)


if __name__ == "__main__":
    main()
