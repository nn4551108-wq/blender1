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

    def link_selection_x_greater(self, value):
        """Select faces whose center has an X coordinate greater than `value`."""
        position = self.nodes.new('GeometryNodeInputPosition')
        separate = self.nodes.new('ShaderNodeSeparateXYZ')
        compare = self.nodes.new('FunctionNodeCompare')
        compare.data_type = 'FLOAT'
        compare.operation = 'GREATER_THAN'
        compare.inputs["B"].default_value = value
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


def triangles_for(obj, ratio):
    """The number of triangles that Ratio asks for."""
    return round(triangle_count(obj.data) * ratio)


def add_uv_sphere(segments=64, rings=32):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=segments, ring_count=rings, calc_uvs=True)
    return bpy.context.active_object


def add_mesh_object(verts, faces, edges=()):
    mesh = bpy.data.meshes.new("Input")
    mesh.from_pydata(verts, list(edges), faces)
    obj = bpy.data.objects.new("Input", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def add_monkey(levels=1):
    bpy.ops.mesh.primitive_monkey_add(calc_uvs=True)
    obj = bpy.context.active_object
    mod = obj.modifiers.new("Subdivision", 'SUBSURF')
    mod.levels = levels
    bpy.ops.object.modifier_apply(modifier=mod.name)
    return obj


def triangle_count(mesh):
    return sum(len(poly.vertices) - 2 for poly in mesh.polygons)


def add_index_attribute(obj):
    """Store the index of every vertex, to trace result vertices back to the input."""
    attribute = obj.data.attributes.new("orig_index", 'INT', 'POINT')
    attribute.data.foreach_set("value", list(range(len(obj.data.vertices))))


def vertex_uvs(mesh, vert_ids=None):
    """The set of (input vertex, UV) pairs of the corners of a mesh."""
    uv = mesh.uv_layers.active.data
    result = set()
    for loop in mesh.loops:
        vert = vert_ids[loop.vertex_index] if vert_ids else loop.vertex_index
        result.add((vert, tuple(round(c, 6) for c in uv[loop.index].uv)))
    return result


def uv_islands(mesh):
    """Island of every (vertex, UV) pair: connected through faces and shared (vertex, UV) pairs."""
    uv = mesh.uv_layers.active.data
    parent = {}

    def find(key):
        parent.setdefault(key, key)
        while parent[key] != key:
            parent[key] = parent[parent[key]]
            key = parent[key]
        return key

    for poly in mesh.polygons:
        keys = [(mesh.loops[i].vertex_index, tuple(round(c, 6) for c in uv[i].uv)) for i in poly.loop_indices]
        for key in keys[1:]:
            parent[find(key)] = find(keys[0])
    return {key: find(key) for key in list(parent)}


def cross_island_faces(mesh, islands):
    """Result faces whose corners come from different UV islands of the input."""
    ids = [0] * len(mesh.vertices)
    mesh.attributes["orig_index"].data.foreach_get("value", ids)
    uv = mesh.uv_layers.active.data
    count = 0
    for poly in mesh.polygons:
        face_islands = {islands[(ids[mesh.loops[i].vertex_index], tuple(round(c, 6) for c in uv[i].uv))]
                        for i in poly.loop_indices}
        count += len(face_islands) > 1
    return count


def mark_uv_seams(mesh):
    """Set `uv_seam` on edges where the faces on both sides have different UVs."""
    uv = mesh.uv_layers.active.data
    sides = {}
    for poly in mesh.polygons:
        loops = list(poly.loop_indices)
        for i, loop in enumerate(loops):
            nxt = loops[(i + 1) % len(loops)]
            a, b = mesh.loops[loop].vertex_index, mesh.loops[nxt].vertex_index
            uvs = {a: tuple(uv[loop].uv), b: tuple(uv[nxt].uv)}
            key = (min(a, b), max(a, b))
            sides.setdefault(key, []).append((uvs[key[0]], uvs[key[1]]))
    seam = mesh.attributes.new("uv_seam", 'BOOLEAN', 'EDGE')
    for edge in mesh.edges:
        values = sides.get(tuple(sorted(edge.vertices)), [])
        seam.data[edge.index].value = len(values) > 1 and any(v != values[0] for v in values[1:])


def marked_lines(mesh, name):
    """The number of edges with the boolean edge attribute and the number of ends of their lines."""
    degree = {}
    marked = [edge for edge, item in zip(mesh.edges, mesh.attributes[name].data) if item.value]
    for edge in marked:
        for vert in edge.vertices:
            degree[vert] = degree.get(vert, 0) + 1
    return len(marked), sum(1 for d in degree.values() if d == 1)


def mesh_hash(mesh, uv_name=None):
    co = [tuple(round(c, 5) for c in v.co) for v in mesh.vertices]
    uv_layer = mesh.uv_layers[uv_name] if uv_name else mesh.uv_layers.active
    uv = [tuple(round(c, 5) for c in d.uv) for d in uv_layer.data] if uv_layer else []
    return hash((tuple(co), tuple(uv), tuple(tuple(p.vertices) for p in mesh.polygons)))


def face_keys(mesh, faces=None):
    """The faces as sets of rounded vertex positions, comparable between meshes."""
    faces = mesh.polygons if faces is None else faces
    return {frozenset(tuple(round(c, 5) for c in mesh.vertices[v].co) for v in poly.vertices) for poly in faces}


def faces_without_vertices(mesh):
    used = {v for poly in mesh.polygons for v in poly.vertices}
    return len(mesh.vertices) - len(used)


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

    def test_ratio_reached(self):
        obj = add_uv_sphere()
        target = triangles_for(obj, 0.25)
        # The default Error does not stop the simplification before Ratio is reached.
        mesh = simplify(obj, Ratio=0.25)
        self.assertValid(mesh)
        self.assertLessEqual(triangle_count(mesh), target)
        self.assertGreater(triangle_count(mesh), 0.8 * target)

    def test_error_limits_reduction(self):
        obj = add_uv_sphere()
        loose = simplify(obj, Ratio=0.05, Error=1.0)
        strict = simplify(obj, Ratio=0.05, Error=0.0001)
        self.assertGreater(triangle_count(strict), triangle_count(loose))

    def test_all_vertices_locked(self):
        obj = add_uv_sphere(16, 8)
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.0, Error=1.0)
        tree.link_value("Lock Vertex", True, 'FunctionNodeInputBool')
        mesh = tree.evaluate(obj)
        self.assertEqual(len(mesh.polygons), len(obj.data.polygons))

    def test_options(self):
        obj = add_uv_sphere(32, 16)
        for name, value in (("Regularize", True), ("Keep UV Islands", False), ("Absolute Error", True)):
            mesh = simplify(obj, Ratio=0.2, Error=1.0, **{name.replace(" ", "_"): value})
            self.assertValid(mesh, name)
            self.assertLessEqual(triangle_count(mesh), triangle_count(obj.data), name)

    def test_instances(self):
        obj = add_uv_sphere(32, 16)
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.25, Error=1.0)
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


class SimplifyMeshAttributeTest(SimplifyMeshTestBase):

    def test_uvs_are_input_uvs(self):
        """Every result corner has a UV that its vertex had in the input."""
        obj = add_monkey()
        add_index_attribute(obj)
        mesh = simplify(obj, Ratio=0.2, Error=1.0)
        self.assertEqual(mesh.uv_layers.active.name, obj.data.uv_layers.active.name)
        ids = [0] * len(mesh.vertices)
        mesh.attributes["orig_index"].data.foreach_get("value", ids)
        self.assertTrue(vertex_uvs(mesh, ids) <= vertex_uvs(obj.data))

    def test_uv_rounding_noise(self):
        """UVs that differ only by rounding noise at a vertex are not seams."""
        obj = add_uv_sphere(32, 16)
        uv = obj.data.uv_layers.active.uv
        for i, value in enumerate(uv):
            offset = 4e-6 if i % 2 else -4e-6
            value.vector = (value.vector.x + offset, value.vector.y - offset)
        mesh = simplify(obj, Ratio=0.1)
        self.assertValid(mesh)
        self.assertLessEqual(triangle_count(mesh), triangles_for(obj, 0.1))

    def test_faces_stay_in_uv_islands(self):
        """With Keep UV Islands, no face takes its corners from different UV islands."""
        obj = add_monkey()
        add_index_attribute(obj)
        islands = uv_islands(obj.data)
        for ratio in (0.5, 0.2, 0.05):
            mesh = simplify(obj, Ratio=ratio, Error=1.0)
            self.assertEqual(cross_island_faces(mesh, islands), 0, f"ratio {ratio}")

    def test_no_new_loose_vertices(self):
        obj = add_uv_sphere()
        mesh = simplify(obj, Ratio=0.1, Error=1.0)
        self.assertValid(mesh)
        self.assertEqual(faces_without_vertices(mesh), 0)
        self.assertLess(len(mesh.vertices), len(obj.data.vertices))

    def test_loose_geometry_kept(self):
        obj = add_uv_sphere(16, 8)
        me = obj.data
        verts_num = len(me.vertices)
        me.vertices.add(3)
        me.vertices[-3].co = (3.0, 0.0, 0.0)
        me.vertices[-2].co = (4.0, 0.0, 0.0)
        me.vertices[-1].co = (5.0, 0.0, 0.0)
        me.edges.add(1)
        me.edges[-1].vertices = (verts_num, verts_num + 1)
        weight = me.attributes.new("weight", 'FLOAT', 'POINT')
        weight.data.foreach_set("value", [float(i) for i in range(len(me.vertices))])
        me.update()
        mesh = simplify(obj, Ratio=0.3, Error=1.0)
        self.assertValid(mesh)
        loose = {tuple(round(c, 5) for c in v.co): mesh.attributes["weight"].data[v.index].value
                 for v in mesh.vertices if v.co.x > 2.0}
        self.assertEqual(loose, {(3.0, 0.0, 0.0): verts_num, (4.0, 0.0, 0.0): verts_num + 1,
                                 (5.0, 0.0, 0.0): verts_num + 2})
        loose_edges = {tuple(sorted(round(mesh.vertices[v].co.x, 5) for v in e.vertices))
                       for e in mesh.edges if mesh.vertices[e.vertices[0]].co.x > 2.0}
        self.assertEqual(loose_edges, {(3.0, 4.0)})

    def test_face_and_edge_attributes(self):
        """
        Materials stay on their faces and edges of the input keep their flags. A new edge is only
        marked when it replaces a line of marked edges, so both its vertices were on marked edges.
        """
        obj = add_monkey()
        me = obj.data
        me.materials.append(bpy.data.materials.new("A"))
        me.materials.append(bpy.data.materials.new("B"))
        for poly in me.polygons:
            poly.material_index = int(poly.center.x > 0.0)
        sharp = me.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
        sharp.data.foreach_set("value", [i % 3 == 0 for i in range(len(me.edges))])
        sharp_input = {tuple(sorted(e.vertices)) for e, s in zip(me.edges, sharp.data) if s.value}
        input_edges = {tuple(sorted(e.vertices)) for e in me.edges}
        sharp_verts = {v for key in sharp_input for v in key}
        add_index_attribute(obj)
        mesh = simplify(obj, Ratio=0.2, Error=1.0)
        self.assertEqual(len(mesh.materials), 2)
        self.assertEqual({p.material_index for p in mesh.polygons}, {0, 1})
        for poly in mesh.polygons:
            if abs(poly.center.x) > 0.1:
                self.assertEqual(poly.material_index, int(poly.center.x > 0.0))
        ids = [0] * len(mesh.vertices)
        mesh.attributes["orig_index"].data.foreach_get("value", ids)
        for edge, value in zip(mesh.edges, mesh.attributes["sharp_edge"].data):
            key = tuple(sorted(ids[v] for v in edge.vertices))
            if key in input_edges:
                self.assertEqual(value.value, key in sharp_input)
            elif value.value:
                self.assertTrue(set(key) <= sharp_verts)

    def test_anonymous_uv_map(self):
        """A UV map only known as a field (anonymous attribute) keeps its seams like a named one."""
        bpy.ops.object.add(type='MESH')
        obj = bpy.context.active_object

        def build(store_before):
            tree = SimplifyTree()
            tree.set_inputs(Ratio=0.2, Error=1.0)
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
        # 48 * 2 * 22 + 2 * 48 = 2208 triangles, a fifth of them is 442.
        self.assertEqual(triangle_count(named), 442)
        self.assertEqual(mesh_hash(named, "UVMap"), mesh_hash(anonymous, "UVMap"))


class SimplifyMeshUVWeightTest(SimplifyMeshTestBase):

    @staticmethod
    def add_plane_with_curved_uvs():
        """A flat grid whose UVs change non-linearly in X, so only the UVs tell the vertices apart."""
        size = 24
        verts = [(x / size, y / size, 0.0) for y in range(size + 1) for x in range(size + 1)]
        faces = [(y * (size + 1) + x, y * (size + 1) + x + 1, (y + 1) * (size + 1) + x + 1, (y + 1) * (size + 1) + x)
                 for y in range(size) for x in range(size)]
        obj = add_mesh_object(verts, faces)
        uv = obj.data.uv_layers.new(name="UVMap")
        for loop in obj.data.loops:
            co = obj.data.vertices[loop.vertex_index].co
            uv.data[loop.index].uv = (co.x ** 3, co.y)
        return obj

    @staticmethod
    def max_uv_error(obj, mesh):
        """Largest difference between the UVs of the input and the result at the input vertices."""
        from mathutils import Vector
        from mathutils.geometry import barycentric_transform, intersect_point_tri_2d
        uv = mesh.uv_layers.active.data
        mesh.calc_loop_triangles()
        tris = [([mesh.vertices[v].co for v in tri.vertices], [uv[c].uv for c in tri.loops])
                for tri in mesh.loop_triangles]
        worst = 0.0
        for vert in obj.data.vertices:
            for cos, uvs in tris:
                if intersect_point_tri_2d(vert.co.xy, cos[0].xy, cos[1].xy, cos[2].xy):
                    mapped = barycentric_transform(vert.co, *cos, *(Vector((u.x, u.y, 0.0)) for u in uvs))
                    worst = max(worst, abs(mapped.x - vert.co.x ** 3))
                    break
        return worst

    def test_uv_weight_reduces_texture_distortion(self):
        obj = self.add_plane_with_curved_uvs()
        ignored = simplify(obj, Ratio=0.1, Error=1.0, UV_Weight=0.0)
        weighted = simplify(obj, Ratio=0.1, Error=1.0, UV_Weight=4.0)
        self.assertValid(weighted)
        self.assertLessEqual(triangle_count(weighted), triangles_for(obj, 0.1))
        self.assertLess(self.max_uv_error(obj, weighted), self.max_uv_error(obj, ignored) * 0.5)


class SimplifyMeshSelectionTest(SimplifyMeshTestBase):

    def test_unselected_faces_kept(self):
        """Unselected faces stay exactly as they are, Ratio applies to the selected triangles."""
        obj = add_monkey()
        selected = [p for p in obj.data.polygons if p.center.x > 0.001]
        unselected = [p for p in obj.data.polygons if p.center.x <= 0.001]
        selected_tris = sum(len(p.vertices) - 2 for p in selected)
        target = round(selected_tris * 0.25)
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.25, Error=1.0)
        tree.link_selection_x_greater(0.001)
        mesh = tree.evaluate(obj)
        self.assertValid(mesh)
        result = face_keys(mesh)
        kept = face_keys(obj.data, unselected)
        self.assertTrue(kept <= result)
        simplified_tris = sum(len(p.vertices) - 2 for p in mesh.polygons
                              if frozenset(tuple(round(c, 5) for c in mesh.vertices[v].co)
                                           for v in p.vertices) not in kept)
        self.assertLessEqual(simplified_tris, target)
        self.assertGreater(simplified_tris, 0.8 * target)
        self.assertEqual(faces_without_vertices(mesh), 0)

    def test_vertex_group_selection(self):
        """
        A vertex group as selection: the weights are averaged on the faces, so faces with any
        vertex in the group are simplified. The others are kept, and so is the group.
        """
        obj = add_monkey()
        group = obj.vertex_groups.new(name="Group")
        group.add([v.index for v in obj.data.vertices if v.co.x > 0.3], 1.0, 'REPLACE')
        in_group = {v.index for v in obj.data.vertices if v.co.x > 0.3}
        unselected = [p for p in obj.data.polygons if not set(p.vertices) & in_group]
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.05, Error=1.0)
        named = tree.nodes.new('GeometryNodeInputNamedAttribute')
        named.data_type = 'FLOAT'
        named.inputs["Name"].default_value = "Group"
        tree.links.new(named.outputs["Attribute"], tree.simplify.inputs["Selection"])
        mesh = tree.evaluate(obj)
        self.assertValid(mesh)
        self.assertTrue(face_keys(obj.data, unselected) <= face_keys(mesh))
        self.assertLess(len(mesh.polygons), len(obj.data.polygons))
        self.assertEqual(faces_without_vertices(mesh), 0)
        result_group = {tuple(round(c, 5) for c in v.co) for v in mesh.vertices if len(v.groups) > 0}
        self.assertEqual(result_group, {tuple(round(c, 5) for c in v.co) for v in mesh.vertices if v.co.x > 0.3})

    def test_empty_selection(self):
        obj = add_monkey()
        tree = SimplifyTree()
        tree.set_inputs(Ratio=0.0, Error=1.0)
        tree.link_selection_x_greater(100.0)
        mesh = tree.evaluate(obj)
        self.assertEqual(mesh_hash(mesh), mesh_hash(obj.data))


class SimplifyMeshProtectedTest(SimplifyMeshTestBase):

    def protected_tree(self, attribute, **inputs):
        tree = SimplifyTree()
        tree.set_inputs(Error=1.0, **inputs)
        named = tree.nodes.new('GeometryNodeInputNamedAttribute')
        named.data_type = 'BOOLEAN'
        named.inputs["Name"].default_value = attribute
        tree.links.new(named.outputs["Attribute"], tree.simplify.inputs["Protected Edges"])
        return tree

    def add_sphere_with_line(self, keep_vertex):
        """A UV sphere with `sharp_edge` on the equator edges whose vertices pass `keep_vertex`."""
        obj = add_uv_sphere(32, 16)
        mesh = obj.data
        sharp = mesh.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
        on_line = [abs(v.co.z) < 1e-5 and keep_vertex(v.co) for v in mesh.vertices]
        for edge in mesh.edges:
            sharp.data[edge.index].value = all(on_line[v] for v in edge.vertices)
        return obj

    @staticmethod
    def faces_across_equator(mesh):
        return sum(1 for poly in mesh.polygons
                   if min(mesh.vertices[v].co.z for v in poly.vertices) < -1e-5 and
                   max(mesh.vertices[v].co.z for v in poly.vertices) > 1e-5)

    def test_protected_line_inside_uv_island(self):
        """A protected line where the UVs are not split stays a line: no face crosses it."""
        obj = self.add_sphere_with_line(lambda co: True)
        unprotected = simplify(obj, Ratio=0.1, Error=1.0)
        self.assertGreater(self.faces_across_equator(unprotected), 0)
        protected = self.protected_tree("sharp_edge", Ratio=0.1).evaluate(obj)
        self.assertValid(protected)
        self.assertEqual(self.faces_across_equator(protected), 0)
        self.assertLess(triangle_count(protected), triangle_count(obj.data) * 0.3)
        # New edges along the line are still marked, so the ring stays closed.
        marked, ends = marked_lines(protected, "sharp_edge")
        self.assertGreaterEqual(marked, 3)
        self.assertEqual(ends, 0)

    def test_protected_line_ends_kept(self):
        """The ends of an open protected line do not move, so the line does not get shorter."""
        obj = self.add_sphere_with_line(lambda co: co.y > -1e-5)
        ends = [v.co.copy() for v in obj.data.vertices if abs(v.co.z) < 1e-5 and abs(v.co.y) < 1e-5]
        self.assertEqual(len(ends), 2)
        protected = self.protected_tree("sharp_edge", Ratio=0.1).evaluate(obj)
        self.assertValid(protected)
        for end in ends:
            self.assertTrue(any((v.co - end).length < 1e-5 for v in protected.vertices), f"{end}")
        self.assertEqual(marked_lines(protected, "sharp_edge")[1], 2)

    def test_protected_seams_without_keep_uv_islands(self):
        """Without Keep UV Islands, faces merge across UV seams, but not across protected ones."""
        obj = add_monkey()
        mark_uv_seams(obj.data)
        add_index_attribute(obj)
        islands = uv_islands(obj.data)
        for ratio in (0.2, 0.05):
            strict = simplify(obj, Ratio=ratio, Error=1.0)
            unprotected = simplify(obj, Ratio=ratio, Error=1.0, Keep_UV_Islands=False)
            self.assertNotEqual(mesh_hash(unprotected), mesh_hash(strict), f"ratio {ratio}")
            protected = self.protected_tree("uv_seam", Ratio=ratio, Keep_UV_Islands=False).evaluate(obj)
            self.assertValid(protected)
            self.assertEqual(cross_island_faces(protected, islands), 0, f"ratio {ratio}")


class SimplifyMeshCornerCaseTest(SimplifyMeshTestBase):

    def test_no_faces(self):
        for edges in ((), ((0, 1), (1, 2))):
            obj = add_mesh_object([(0, 0, 0), (1, 0, 0), (1, 1, 0)], [], edges)
            mesh = simplify(obj, Ratio=0.0, Error=1.0)
            self.assertValid(mesh)
            self.assertEqual(len(mesh.polygons), 0)

    def test_empty_mesh(self):
        obj = add_mesh_object([], [])
        mesh = simplify(obj, Ratio=0.0, Error=1.0)
        self.assertEqual(len(mesh.vertices), 0)

    def test_non_finite_positions(self):
        obj = add_uv_sphere(16, 8)
        obj.data.vertices[3].co = (math.nan, 0.0, 0.0)
        obj.data.vertices[7].co = (math.inf, -math.inf, 0.0)
        mesh = simplify(obj, Ratio=0.3, Error=1.0)
        self.assertValid(mesh)

    def test_all_vertices_at_one_point(self):
        obj = add_uv_sphere(16, 8)
        for vert in obj.data.vertices:
            vert.co = (1.0, 2.0, 3.0)
        mesh = simplify(obj, Ratio=0.3, Error=1.0)
        self.assertValid(mesh)

    def test_non_manifold(self):
        """Three faces on one edge, and a face with flipped winding."""
        obj = add_mesh_object(
            [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (1, 1, 1)],
            [(0, 1, 2), (1, 0, 3), (0, 1, 4), (2, 1, 5), (1, 2, 5)])
        mesh = simplify(obj, Ratio=0.0, Error=1.0)
        self.assertValid(mesh)

    def test_out_of_range_linked_values(self):
        obj = add_uv_sphere(32, 16)
        tris = triangle_count(obj.data)
        cases = (("Ratio", -5.0, 'ShaderNodeValue'), ("Ratio", 2.0, 'ShaderNodeValue'),
                 ("Ratio", math.nan, 'ShaderNodeValue'),
                 ("Error", -1.0, 'ShaderNodeValue'), ("Error", math.nan, 'ShaderNodeValue'),
                 ("Error", math.inf, 'ShaderNodeValue'))
        for socket, value, node_type in cases:
            tree = SimplifyTree()
            tree.set_inputs(Ratio=0.3, Error=1.0)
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
