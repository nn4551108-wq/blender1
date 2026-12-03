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
import bmesh
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.interpolate import poly_3d_calc
from mathutils.kdtree import KDTree

# Share of the length of marked lines that must remain with Protect Seams.
MARKED_LENGTH_KEPT = 0.85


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

    def link_value(self, socket_name, value):
        """Link a Value node, which is not limited to the range of the socket."""
        node = self.nodes.new('ShaderNodeValue')
        node.outputs[0].default_value = value
        self.links.new(node.outputs[0], self.simplify.inputs[socket_name])

    def link_selection_x_positive(self):
        """Select faces whose center has a positive X coordinate."""
        position = self.nodes.new('GeometryNodeInputPosition')
        separate = self.nodes.new('ShaderNodeSeparateXYZ')
        compare = self.nodes.new('FunctionNodeCompare')
        compare.data_type = 'FLOAT'
        compare.operation = 'GREATER_THAN'
        compare.inputs["B"].default_value = 0.0
        self.links.new(position.outputs[0], separate.inputs[0])
        self.links.new(separate.outputs["X"], compare.inputs["A"])
        self.links.new(compare.outputs[0], self.simplify.inputs["Selection"])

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


def add_uv_sphere(segments=64, rings=32):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=segments, ring_count=rings, calc_uvs=True)
    return bpy.context.active_object


def add_monkey(levels=2):
    bpy.ops.mesh.primitive_monkey_add(calc_uvs=True)
    obj = bpy.context.active_object
    mod = obj.modifiers.new("Subdivision", 'SUBSURF')
    mod.levels = levels
    bpy.ops.object.modifier_apply(modifier=mod.name)
    return obj


def add_mesh_object(verts, faces, edges=()):
    mesh = bpy.data.meshes.new("Input")
    mesh.from_pydata(verts, list(edges), faces)
    obj = bpy.data.objects.new("Input", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def add_marks(obj):
    """Mark seams where the UVs are discontinuous and sharp edges where faces meet at more than 40 degrees."""
    me = obj.data
    uv = me.uv_layers.active.data
    vert_uvs = {}
    for loop in me.loops:
        vert_uvs.setdefault(loop.vertex_index, set()).add(tuple(round(c, 6) for c in uv[loop.index].uv))
    edge_faces = {}
    for poly in me.polygons:
        for key in poly.edge_keys:
            edge_faces.setdefault(tuple(sorted(key)), []).append(poly)
    seam = me.attributes.new("uv_seam", 'BOOLEAN', 'EDGE')
    sharp = me.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
    for edge in me.edges:
        key = tuple(sorted(edge.vertices))
        faces = edge_faces.get(key, [])
        seam.data[edge.index].value = all(len(vert_uvs[v]) > 1 for v in key)
        sharp.data[edge.index].value = len(faces) == 2 and faces[0].normal.angle(faces[1].normal) > 0.7


def line_stats(mesh, name):
    """(marked edges, line ends, total length) of the lines marked by a boolean edge attribute."""
    degree = {}
    count = 0
    length = 0.0
    for edge, value in zip(mesh.edges, mesh.attributes[name].data):
        if value.value:
            count += 1
            a, b = edge.vertices
            length += (mesh.vertices[a].co - mesh.vertices[b].co).length
            for v in (a, b):
                degree[v] = degree.get(v, 0) + 1
    return count, sum(1 for d in degree.values() if d == 1), length


def triangle_count(mesh):
    return sum(len(p.vertices) - 2 for p in mesh.polygons)


def mesh_hash(mesh, uv_name=None):
    co = [tuple(round(c, 5) for c in v.co) for v in mesh.vertices]
    uv_layer = mesh.uv_layers[uv_name] if uv_name else mesh.uv_layers.active
    uv = [tuple(round(c, 5) for c in d.uv) for d in uv_layer.data] if uv_layer else []
    return hash((tuple(co), tuple(uv), tuple(tuple(p.vertices) for p in mesh.polygons)))


def nonmanifold_edge_count(mesh):
    bm = bmesh.new()
    bm.from_mesh(mesh)
    count = sum(1 for e in bm.edges if len(e.link_faces) > 2)
    bm.free()
    return count


def position_tree(mesh):
    kd = KDTree(len(mesh.vertices))
    for v in mesh.vertices:
        kd.insert(v.co, v.index)
    kd.balance()
    return kd


def uv_surface_lookup(mesh):
    """Function mapping a UV to the 3D point of the original surface with that UV (nearest to a hint)."""
    uv_layer = mesh.uv_layers.active.data
    mesh.calc_loop_triangles()
    uv_verts, tris, tri_points = [], [], []
    for tri in mesh.loop_triangles:
        i = len(uv_verts)
        for loop in tri.loops:
            uv = uv_layer[loop].uv
            uv_verts.append(Vector((uv.x, uv.y, 0.0)))
        tris.append((i, i + 1, i + 2))
        tri_points.append([mesh.vertices[v].co.copy() for v in tri.vertices])
    bvh = BVHTree.FromPolygons(uv_verts, tris, epsilon=0.0)

    def lookup(uv, near):
        best = None
        for (loc, _nor, index, _dist) in bvh.find_nearest_range(Vector((uv.x, uv.y, 0.0)), 1e-4):
            weights = poly_3d_calc([uv_verts[k] for k in tris[index]], loc)
            p = sum((w * q for w, q in zip(weights, tri_points[index])), Vector())
            if best is None or (p - near).length < (best - near).length:
                best = p
        return best
    return lookup


class MeshTestCase(unittest.TestCase):

    def setUp(self):
        clear_scene()

    def assertValid(self, mesh, msg=None):
        """
        The topology is valid. Non-finite positions and out of range material indices are not
        checked: they are copied from inputs that have them.
        """
        coords = [0.0] * (len(mesh.vertices) * 3)
        mesh.vertices.foreach_get("co", coords)
        mesh.vertices.foreach_set("co", [c if math.isfinite(c) else 0.0 for c in coords])
        if "material_index" in mesh.attributes:
            mesh.attributes.remove(mesh.attributes["material_index"])
        # `validate` returns true when it had to correct something.
        self.assertFalse(mesh.validate(verbose=False), msg)


# -----------------------------------------------------------------------------
# Tests: behavior shared with the Decimate modifier's Preserve Texture method

class SimplifyMeshTest(MeshTestCase):

    def test_reaches_ratio(self):
        obj = add_uv_sphere()
        tris = triangle_count(obj.data)
        for ratio in (0.5, 0.2, 0.05):
            mesh = simplify(obj, Ratio=ratio)
            self.assertAlmostEqual(triangle_count(mesh) / tris, ratio, delta=0.01)
            self.assertEqual(nonmanifold_edge_count(mesh), 0)
            self.assertValid(mesh)

    def test_ratio_one_keeps_mesh(self):
        obj = add_uv_sphere()
        mesh = simplify(obj, Ratio=1.0)
        self.assertEqual(mesh_hash(mesh), mesh_hash(obj.data))

    def test_uvs_exact_at_original_vertices(self):
        """With Preserve Vertex Positions every vertex and every corner UV is an original one."""
        obj = add_monkey()
        orig = obj.data
        kd = position_tree(orig)
        orig_uvs = {}
        for loop, data in zip(orig.loops, orig.uv_layers.active.data):
            orig_uvs.setdefault(loop.vertex_index, []).append(data.uv.copy())
        mesh = simplify(obj, Ratio=0.2, Preserve_Vertex_Positions=True)
        for loop, data in zip(mesh.loops, mesh.uv_layers.active.data):
            co, index, dist = kd.find(mesh.vertices[loop.vertex_index].co)
            self.assertLess(dist, 1e-6)
            self.assertTrue(any((data.uv - uv).length < 1e-6 for uv in orig_uvs[index]))

    def test_seam_sides_stay_on_the_same_point(self):
        """Both UVs of a seam vertex stand for the same point of the original surface."""
        obj = add_uv_sphere()
        lookup = uv_surface_lookup(obj.data)
        for ratio in (0.3, 0.1):
            mesh = simplify(obj, Ratio=ratio)
            uvs_of_vert = {}
            for loop, data in zip(mesh.loops, mesh.uv_layers.active.data):
                uvs = uvs_of_vert.setdefault(loop.vertex_index, [])
                if not any((data.uv - uv).length < 1e-5 for uv in uvs):
                    uvs.append(data.uv.copy())
            checked = 0
            for vert, uvs in uvs_of_vert.items():
                if len(uvs) < 2:
                    continue
                co = mesh.vertices[vert].co
                points = [p for p in (lookup(uv, co) for uv in uvs) if p is not None]
                for p in points[1:]:
                    self.assertLess((p - points[0]).length, 1e-4)
                checked += 1
            self.assertGreater(checked, 10)

    def test_symmetry(self):
        obj = add_monkey()
        for axis_input, axis in (('X', 0),):
            mesh = simplify(obj, Ratio=0.2, Symmetry=True, Axis=axis_input)
            kd = position_tree(mesh)
            for v in mesh.vertices:
                mirrored = v.co.copy()
                mirrored[axis] = -mirrored[axis]
                self.assertLess(kd.find(mirrored)[2], 1e-5)
            self.assertEqual(nonmanifold_edge_count(mesh), 0)
            self.assertValid(mesh)

    def test_symmetry_axis_is_used(self):
        """
        The monkey is only symmetric in X. Over other axes no face has a mirrored face, so they are
        all kept, and the result must still be valid.
        """
        obj = add_monkey(levels=1)
        x = simplify(obj, Ratio=0.3, Symmetry=True, Axis='X')
        self.assertLess(triangle_count(x), triangle_count(obj.data))
        for axis in ('Y', 'Z'):
            mesh = simplify(obj, Ratio=0.3, Symmetry=True, Axis=axis)
            self.assertValid(mesh, axis)
            self.assertNotEqual(mesh_hash(mesh), mesh_hash(x))

    def test_triangulate_option(self):
        bpy.ops.mesh.primitive_grid_add(x_subdivisions=40, y_subdivisions=40, calc_uvs=True)
        obj = bpy.context.active_object
        joined = simplify(obj, Ratio=0.6)
        triangulated = simplify(obj, Ratio=0.6, Triangulate=True)
        self.assertTrue(all(len(p.vertices) == 3 for p in triangulated.polygons))
        self.assertTrue(any(len(p.vertices) == 4 for p in joined.polygons))
        self.assertEqual(triangle_count(joined), triangle_count(triangulated))

    def test_protect_seams(self):
        """With Protect Seams the marked lines keep their ends (no breaks) and their length."""
        obj = add_monkey(levels=1)
        add_marks(obj)
        original = {name: line_stats(obj.data, name) for name in ("uv_seam", "sharp_edge")}
        for ratio in (0.5, 0.2):
            kept = simplify(obj, Ratio=ratio, Protect_Seams=True)
            self.assertEqual(nonmanifold_edge_count(kept), 0)
            for name, (_count, ends, length) in original.items():
                _count_kept, ends_kept, length_kept = line_stats(kept, name)
                self.assertLessEqual(ends_kept, ends, f"{name} at {ratio}")
                self.assertGreater(length_kept, MARKED_LENGTH_KEPT * length, f"{name} at {ratio}")

    def test_uv_weight_changes_result(self):
        obj = add_monkey(levels=1)
        a = simplify(obj, Ratio=0.2, UV_Weight=0.0)
        b = simplify(obj, Ratio=0.2, UV_Weight=10.0)
        self.assertNotEqual(mesh_hash(a), mesh_hash(b))

    def test_uv_weight_typed_above_soft_range(self):
        """Dragging stops at 10, typed values go up to 100 like in the Decimate modifier."""
        obj = add_monkey(levels=1)
        at_soft_max = simplify(obj, Ratio=0.2, UV_Weight=10.0)
        typed = simplify(obj, Ratio=0.2, UV_Weight=50.0)
        at_max = simplify(obj, Ratio=0.2, UV_Weight=100.0)
        above_max = simplify(obj, Ratio=0.2, UV_Weight=1000.0)
        self.assertNotEqual(mesh_hash(at_soft_max), mesh_hash(typed))
        self.assertEqual(mesh_hash(at_max), mesh_hash(above_max))

    def test_loose_geometry_and_attributes(self):
        obj = add_uv_sphere()
        me = obj.data
        attribute = me.attributes.new("weight", 'FLOAT', 'POINT')
        for i, value in enumerate(attribute.data):
            value.value = float(i)
        bm = bmesh.new()
        bm.from_mesh(me)
        a = bm.verts.new((3.0, 0.0, 0.0))
        b = bm.verts.new((4.0, 0.0, 0.0))
        bm.edges.new((a, b))
        bm.verts.new((5.0, 0.0, 0.0))
        bm.to_mesh(me)
        bm.free()
        mesh = simplify(obj, Ratio=0.2, Preserve_Vertex_Positions=True)
        loose = [v for v in mesh.vertices if v.co.x > 2.5]
        self.assertEqual(len(loose), 3)
        orig_value = {tuple(round(c, 6) for c in v.co): me.attributes["weight"].data[v.index].value
                      for v in me.vertices}
        values = mesh.attributes["weight"].data
        for v in mesh.vertices:
            self.assertEqual(values[v.index].value, orig_value[tuple(round(c, 6) for c in v.co)])


# -----------------------------------------------------------------------------
# Tests: geometry nodes specific

class SimplifyMeshNodeTest(MeshTestCase):

    def test_selection_keeps_other_faces(self):
        obj = add_uv_sphere()
        orig = obj.data
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.2)
        tree.link_selection_x_positive()
        mesh = tree.evaluate(obj)
        self.assertValid(mesh)
        self.assertEqual(nonmanifold_edge_count(mesh), 0)

        def unselected_faces(m):
            return sorted(tuple(sorted(tuple(round(c, 5) for c in m.vertices[v].co) for v in p.vertices))
                          for p in m.polygons if p.center.x <= 0.0)
        self.assertEqual(unselected_faces(mesh), unselected_faces(orig))
        selected_before = sum(len(p.vertices) - 2 for p in orig.polygons if p.center.x > 0.0)
        selected_after = sum(len(p.vertices) - 2 for p in mesh.polygons if p.center.x > 0.0)
        self.assertAlmostEqual(selected_after / selected_before, 0.2, delta=0.02)

    def test_selection_with_triangulate_keeps_unselected_faces(self):
        obj = add_uv_sphere()
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.3, Triangulate=True)
        tree.link_selection_x_positive()
        mesh = tree.evaluate(obj)
        quads_before = sum(1 for p in obj.data.polygons if len(p.vertices) == 4 and p.center.x <= 0.0)
        quads_after = sum(1 for p in mesh.polygons if len(p.vertices) == 4)
        self.assertEqual(quads_before, quads_after)

    def test_selection_with_symmetry(self):
        """A selection on one side only: the result must stay valid and closed."""
        obj = add_monkey(levels=1)
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.3, Symmetry=True, Axis='X')
        tree.link_selection_x_positive()
        mesh = tree.evaluate(obj)
        self.assertValid(mesh)
        self.assertEqual(nonmanifold_edge_count(mesh), 0)
        boundary = sum(1 for e in bmesh_edges(mesh) if e == 1)
        self.assertEqual(boundary, sum(1 for e in bmesh_edges(obj.data) if e == 1))

    def test_empty_selection(self):
        obj = add_uv_sphere()
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.2)
        value = tree.nodes.new('FunctionNodeInputBool')
        value.boolean = False
        tree.links.new(value.outputs[0], tree.simplify.inputs["Selection"])
        mesh = tree.evaluate(obj)
        self.assertEqual(mesh_hash(mesh), mesh_hash(obj.data))

    def test_anonymous_uv_map(self):
        """A UV map only known as a field (anonymous attribute) must keep its seams like a named one."""
        bpy.ops.object.add(type='MESH')
        obj = bpy.context.active_object

        def build(store_before):
            tree = SimplifyTree()
            tree.set_inputs(Ratio=0.2)
            sphere = tree.nodes.new('GeometryNodeMeshUVSphere')
            sphere.inputs["Segments"].default_value = 48
            sphere.inputs["Rings"].default_value = 24
            store = tree.nodes.new('GeometryNodeStoreNamedAttribute')
            store.data_type = 'FLOAT2'
            store.domain = 'CORNER'
            store.inputs["Name"].default_value = "UVMap"
            tree.links.new(sphere.outputs["UV Map"], store.inputs["Value"])
            if store_before:
                tree.links.new(sphere.outputs["Mesh"], store.inputs["Geometry"])
                tree.links.new(store.outputs["Geometry"], tree.simplify.inputs["Mesh"])
                tree.links.new(tree.simplify.outputs["Mesh"], tree.group_out.inputs[0])
            else:
                tree.links.new(sphere.outputs["Mesh"], tree.simplify.inputs["Mesh"])
                tree.links.new(tree.simplify.outputs["Mesh"], store.inputs["Geometry"])
                tree.links.new(store.outputs["Geometry"], tree.group_out.inputs[0])
            return tree.evaluate(obj)

        named = build(store_before=True)
        anonymous = build(store_before=False)
        self.assertEqual(mesh_hash(named, "UVMap"), mesh_hash(anonymous, "UVMap"))

    def test_instances(self):
        obj = add_uv_sphere(32, 16)
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.25)
        to_instance = tree.nodes.new('GeometryNodeGeometryToInstance')
        realize = tree.nodes.new('GeometryNodeRealizeInstances')
        tree.links.new(tree.group_in.outputs[0], to_instance.inputs[0])
        tree.links.new(to_instance.outputs[0], tree.simplify.inputs["Mesh"])
        tree.links.new(tree.simplify.outputs["Mesh"], realize.inputs[0])
        tree.links.new(realize.outputs[0], tree.group_out.inputs[0])
        mesh = tree.evaluate(obj)
        self.assertAlmostEqual(triangle_count(mesh) / triangle_count(obj.data), 0.25, delta=0.02)

    def test_out_of_range_linked_values(self):
        """Values from links are not limited to the socket range."""
        obj = add_uv_sphere(32, 16)
        tris = triangle_count(obj.data)
        for socket, value in (("Ratio", -1.0), ("Ratio", 5.0), ("Ratio", math.nan), ("UV Weight", -3.0),
                              ("UV Weight", 1e30), ("UV Weight", math.inf), ("UV Weight", math.nan)):
            tree = SimplifyTree()
            tree.set_inputs(Ratio=0.3)
            tree.link_value(socket, value)
            mesh = tree.evaluate(obj)
            self.assertValid(mesh, f"{socket}={value}")
            self.assertLessEqual(triangle_count(mesh), tris, f"{socket}={value}")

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


def bmesh_edges(mesh):
    """Number of faces of every edge."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    counts = [len(e.link_faces) for e in bm.edges]
    bm.free()
    return counts


# -----------------------------------------------------------------------------
# Tests: inputs that could crash or give invalid meshes

def option_sets():
    for symmetry in (False, True):
        for triangulate in (False, True):
            for keep in (False, True):
                yield {"Symmetry": symmetry, "Triangulate": triangulate, "Preserve_Vertex_Positions": keep,
                       "Protect_Seams": True}


class SimplifyMeshCornerCaseTest(MeshTestCase):

    def check_all_options(self, obj, ratios=(0.5, 0.0)):
        for props in option_sets():
            for ratio in ratios:
                mesh = simplify(obj, Ratio=ratio, **props)
                self.assertValid(mesh, f"{props} {ratio}")

    def test_empty_mesh(self):
        bpy.ops.object.add(type='MESH')
        self.check_all_options(bpy.context.active_object)

    def test_only_vertices_and_loose_edges(self):
        obj = add_mesh_object([(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)], [], edges=[(0, 1)])
        self.check_all_options(obj)
        self.assertEqual(len(simplify(obj, Ratio=0.0).vertices), 4)

    def test_single_triangle_and_quad(self):
        self.check_all_options(add_mesh_object([(0, 0, 0), (1, 0, 0), (0, 1, 0)], [(0, 1, 2)]))
        self.check_all_options(add_mesh_object([(1, 0, 0), (2, 0, 0), (2, 1, 0), (1, 1, 0)], [(0, 1, 2, 3)]))

    def test_non_manifold(self):
        """Three faces on one edge and a face with flipped winding."""
        verts = [(0, 0, 0), (0, 0, 1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0.5)]
        self.check_all_options(self.add_raw_triangles(verts, [(0, 1, 2), (0, 1, 3), (1, 0, 4), (2, 4, 5)]))

    def test_duplicate_faces(self):
        """Faces on the same vertices are invalid in Blender, but must not crash."""
        verts = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)]
        obj = self.add_raw_triangles(verts, [(0, 1, 2), (0, 1, 2), (2, 1, 0), (1, 3, 2)])
        for props in option_sets():
            simplify(obj, Ratio=0.0, **props)

    @staticmethod
    def add_raw_triangles(verts, faces):
        """A mesh object with the triangles as given, without the checks of `from_pydata`."""
        mesh = bpy.data.meshes.new("Input")
        mesh.vertices.add(len(verts))
        mesh.vertices.foreach_set("co", [c for v in verts for c in v])
        mesh.loops.add(len(faces) * 3)
        mesh.loops.foreach_set("vertex_index", [i for f in faces for i in f])
        mesh.polygons.add(len(faces))
        mesh.polygons.foreach_set("loop_start", [i * 3 for i in range(len(faces))])
        mesh.update(calc_edges=True)
        obj = bpy.data.objects.new("Input", mesh)
        bpy.context.collection.objects.link(obj)
        return obj

    def test_degenerate_positions(self):
        """All vertices at one point, and NaN / infinite positions."""
        for value in (0.0, math.nan, math.inf):
            clear_scene()
            obj = add_uv_sphere(16, 8)
            if value == 0.0:
                coords = [0.0] * (len(obj.data.vertices) * 3)
            else:
                coords = [0.0] * (len(obj.data.vertices) * 3)
                obj.data.vertices.foreach_get("co", coords)
                coords[0:9] = [value] * 9
            obj.data.vertices.foreach_set("co", coords)
            obj.data.update()
            self.check_all_options(obj, ratios=(0.3,))

    def test_degenerate_uvs(self):
        """All UVs at one point (zero UV area), and UV islands of almost no area."""
        for scale in (0.0, 1e-20):
            clear_scene()
            obj = add_uv_sphere(32, 16)
            uv = obj.data.uv_layers.active.data
            for data in uv:
                data.uv = data.uv * scale
            self.check_all_options(obj, ratios=(0.3,))

    def test_many_uv_maps_and_corner_attributes(self):
        """More UV maps than the simplifier has attribute slots for (any 2D vector on corners is one)."""
        obj = add_uv_sphere(32, 16)
        uv = [0.0] * (len(obj.data.loops) * 2)
        obj.data.uv_layers.active.data.foreach_get("uv", uv)
        for i in range(20):
            attribute = obj.data.attributes.new(f"UV{i}", 'FLOAT2', 'CORNER')
            attribute.data.foreach_set("vector", [c * (i + 1) for c in uv])
        obj.data.attributes.new("color", 'FLOAT_COLOR', 'CORNER')
        obj.data.attributes.new("matrix", 'FLOAT4X4', 'CORNER')
        obj.data.attributes.new("flags", 'INT8', 'CORNER')
        self.check_all_options(obj, ratios=(0.3,))

    def test_material_indices(self):
        obj = add_uv_sphere(32, 16)
        material_index = obj.data.attributes.new("material_index", 'INT', 'FACE')
        for i, value in enumerate(material_index.data):
            value.value = (-5, 0, 3, 1000)[i % 4]
        self.check_all_options(obj, ratios=(0.3,))

    def test_custom_normals_and_vertex_groups(self):
        obj = add_monkey(levels=1)
        obj.data.normals_split_custom_set_from_vertices([v.normal for v in obj.data.vertices])
        group = obj.vertex_groups.new(name="Group")
        group.add([v.index for v in obj.data.vertices if v.co.x > 0.0], 0.5, 'REPLACE')
        mesh = simplify(obj, Ratio=0.3)
        self.assertValid(mesh)
        self.assertTrue(mesh.has_custom_normals)
        self.assertGreater(sum(1 for v in mesh.vertices if v.groups), 0)


def main():
    argv = [sys.argv[0]]
    if '--' in sys.argv:
        argv += sys.argv[sys.argv.index('--') + 1:]
    unittest.main(argv=argv)


if __name__ == "__main__":
    main()
