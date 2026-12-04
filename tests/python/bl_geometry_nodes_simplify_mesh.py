# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
Tests for the Simplify Mesh geometry node.

  blender -b --factory-startup --python tests/python/bl_geometry_nodes_simplify_mesh.py
"""

__all__ = (
    "main",
)

import math
import sys
import unittest

import bpy


# -----------------------------------------------------------------------------
# Utilities

def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


class SimplifyTree:
    """A node group: Group Input -> [before] -> Simplify Mesh -> [after] -> Group Output."""

    def __init__(self):
        self.tree = bpy.data.node_groups.new("Simplify", 'GeometryNodeTree')
        self.tree.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
        self.tree.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
        self.nodes = self.tree.nodes
        self.links = self.tree.links
        self.group_in = self.nodes.new('NodeGroupInput')
        self.group_out = self.nodes.new('NodeGroupOutput')
        self.simplify = self.nodes.new('GeometryNodeSimplifyMesh')
        self.links.new(self.group_in.outputs[0], self.simplify.inputs["Mesh"])
        self.links.new(self.simplify.outputs["Mesh"], self.group_out.inputs[0])

    def set_inputs(self, **inputs):
        for name, value in inputs.items():
            self.simplify.inputs[name.replace("_", " ")].default_value = value

    def link_value(self, socket_name, value, node_type='ShaderNodeValue'):
        """Link a value node, which is not limited to the range of the socket."""
        node = self.nodes.new(node_type)
        if node_type == 'FunctionNodeInputInt':
            node.integer = value
        elif node_type == 'FunctionNodeInputBool':
            node.boolean = value
        else:
            node.outputs[0].default_value = value
        self.links.new(node.outputs[0], self.simplify.inputs[socket_name])

    def evaluate(self, obj):
        mod = obj.modifiers.new("Simplify", 'NODES')
        mod.node_group = self.tree
        depsgraph = bpy.context.evaluated_depsgraph_get()
        mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph))
        obj.modifiers.remove(mod)
        return mesh


def simplify(obj, **inputs):
    tree = SimplifyTree()
    tree.set_inputs(**inputs)
    return tree.evaluate(obj)


def target_for(obj, ratio):
    """The Target input (an index count) that keeps about this share of the triangles."""
    return 3 * max(1, round(triangle_count(obj.data) * ratio))


def add_uv_sphere(segments=64, rings=32):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=segments, ring_count=rings, calc_uvs=True)
    return bpy.context.active_object


def add_mesh_object(verts, faces, edges=()):
    mesh = bpy.data.meshes.new("Input")
    mesh.from_pydata(verts, list(edges), faces)
    obj = bpy.data.objects.new("Input", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def triangle_count(mesh):
    return sum(len(poly.vertices) - 2 for poly in mesh.polygons)


# -----------------------------------------------------------------------------
# Tests

class SimplifyMeshTestBase(unittest.TestCase):

    def setUp(self):
        clear_scene()

    def assertValid(self, mesh, msg=None):
        """The topology is valid. Non-finite positions are only copied from the input."""
        for vert in mesh.vertices:
            if not all(math.isfinite(c) for c in vert.co):
                vert.co = (0.0, 0.0, 0.0)
        self.assertFalse(mesh.validate(verbose=False, clean_customdata=False), msg)


class SimplifyMeshTest(SimplifyMeshTestBase):

    def test_target_reached(self):
        obj = add_uv_sphere()
        target = target_for(obj, 0.25)
        mesh = simplify(obj, Target=target, Error=1.0)
        self.assertValid(mesh)
        self.assertLessEqual(triangle_count(mesh), target // 3)
        self.assertGreater(triangle_count(mesh), 0.8 * target // 3)

    def test_error_limits_reduction(self):
        obj = add_uv_sphere()
        target = target_for(obj, 0.05)
        loose = simplify(obj, Target=target, Error=1.0)
        strict = simplify(obj, Target=target, Error=0.0001)
        self.assertGreater(triangle_count(strict), triangle_count(loose))

    def test_all_vertices_locked(self):
        obj = add_uv_sphere(16, 8)
        tree = SimplifyTree()
        tree.set_inputs(Target=3, Error=1.0)
        tree.link_value("Lock Vertex", True, 'FunctionNodeInputBool')
        mesh = tree.evaluate(obj)
        self.assertEqual(len(mesh.polygons), len(obj.data.polygons))

    def test_options(self):
        obj = add_uv_sphere(32, 16)
        target = target_for(obj, 0.2)
        for name in ("Regularize", "Permissive", "Absolute Error"):
            mesh = simplify(obj, Target=target, Error=1.0, **{name.replace(" ", "_"): True})
            self.assertValid(mesh, name)
            self.assertLessEqual(triangle_count(mesh), triangle_count(obj.data), name)

    def test_instances(self):
        obj = add_uv_sphere(32, 16)
        tree = SimplifyTree()
        tree.set_inputs(Target=target_for(obj, 0.25), Error=1.0)
        to_instance = tree.nodes.new('GeometryNodeGeometryToInstance')
        realize = tree.nodes.new('GeometryNodeRealizeInstances')
        tree.links.new(tree.group_in.outputs[0], to_instance.inputs[0])
        tree.links.new(to_instance.outputs[0], tree.simplify.inputs["Mesh"])
        tree.links.new(tree.simplify.outputs["Mesh"], realize.inputs[0])
        tree.links.new(realize.outputs[0], tree.group_out.inputs[0])
        mesh = tree.evaluate(obj)
        self.assertAlmostEqual(triangle_count(mesh) / triangle_count(obj.data), 0.25, delta=0.03)

    def test_other_geometry_types_pass_through(self):
        bpy.ops.object.add(type='MESH')
        obj = bpy.context.active_object
        tree = SimplifyTree()
        points = tree.nodes.new('GeometryNodePoints')
        points.inputs["Count"].default_value = 10
        tree.links.new(points.outputs[0], tree.simplify.inputs["Mesh"])
        to_mesh = tree.nodes.new('GeometryNodePointsToVertices')
        tree.links.new(tree.simplify.outputs["Mesh"], to_mesh.inputs[0])
        tree.links.new(to_mesh.outputs[0], tree.group_out.inputs[0])
        mesh = tree.evaluate(obj)
        self.assertEqual(len(mesh.vertices), 10)


class SimplifyMeshCornerCaseTest(SimplifyMeshTestBase):

    def test_no_faces(self):
        for edges in ((), ((0, 1), (1, 2))):
            obj = add_mesh_object([(0, 0, 0), (1, 0, 0), (1, 1, 0)], [], edges)
            mesh = simplify(obj, Target=3, Error=1.0)
            self.assertValid(mesh)
            self.assertEqual(len(mesh.polygons), 0)

    def test_empty_mesh(self):
        obj = add_mesh_object([], [])
        mesh = simplify(obj, Target=3, Error=1.0)
        self.assertEqual(len(mesh.vertices), 0)

    def test_non_finite_positions(self):
        obj = add_uv_sphere(16, 8)
        obj.data.vertices[3].co = (math.nan, 0.0, 0.0)
        obj.data.vertices[7].co = (math.inf, -math.inf, 0.0)
        mesh = simplify(obj, Target=target_for(obj, 0.3), Error=1.0)
        self.assertValid(mesh)

    def test_all_vertices_at_one_point(self):
        obj = add_uv_sphere(16, 8)
        for vert in obj.data.vertices:
            vert.co = (1.0, 2.0, 3.0)
        mesh = simplify(obj, Target=target_for(obj, 0.3), Error=1.0)
        self.assertValid(mesh)

    def test_non_manifold(self):
        """Three faces on one edge, and a face with flipped winding."""
        obj = add_mesh_object(
            [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (1, 1, 1)],
            [(0, 1, 2), (1, 0, 3), (0, 1, 4), (2, 1, 5), (1, 2, 5)])
        mesh = simplify(obj, Target=3, Error=1.0)
        self.assertValid(mesh)

    def test_out_of_range_linked_values(self):
        obj = add_uv_sphere(32, 16)
        tris = triangle_count(obj.data)
        cases = (("Target", -5, 'FunctionNodeInputInt'), ("Target", 0, 'FunctionNodeInputInt'),
                 ("Error", -1.0, 'ShaderNodeValue'), ("Error", math.nan, 'ShaderNodeValue'),
                 ("Error", math.inf, 'ShaderNodeValue'))
        for socket, value, node_type in cases:
            tree = SimplifyTree()
            tree.set_inputs(Target=target_for(obj, 0.3), Error=1.0)
            tree.link_value(socket, value, node_type)
            mesh = tree.evaluate(obj)
            self.assertValid(mesh, f"{socket}={value}")
            self.assertLessEqual(triangle_count(mesh), tris, f"{socket}={value}")


def main():
    # Run with `--` arguments passed to unittest, for example `-- -k Selection`.
    argv = [sys.argv[0]]
    if "--" in sys.argv:
        argv += sys.argv[sys.argv.index("--") + 1:]
    unittest.main(argv=argv)


if __name__ == "__main__":
    main()
