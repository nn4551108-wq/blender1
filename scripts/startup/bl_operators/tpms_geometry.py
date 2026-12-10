# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Native field graphs, bounded volume extraction and independent mesh diagnostics.

Density fields are positive inside. Only Mesh to SDF Grid creates a signed distance
grid; an arbitrary TPMS function is never tagged as an SDF.
"""

import ast
import math
import time

import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from . import math_visualization as mv

MAX_GRID_POINTS = 20_000_000
MAX_RESULT_FACES = 4_000_000
MAX_INTERSECTION_PAIRS = 2_000_000
_BINARY = {ast.Add: 'ADD', ast.Sub: 'SUBTRACT', ast.Mult: 'MULTIPLY',
           ast.Div: 'DIVIDE', ast.Pow: 'POWER', ast.Mod: 'FLOORED_MODULO'}
_FUNCTIONS = {'sin': 'SINE', 'cos': 'COSINE', 'tan': 'TANGENT', 'asin': 'ARCSINE',
              'acos': 'ARCCOSINE', 'atan': 'ARCTANGENT', 'atan2': 'ARCTAN2',
              'sqrt': 'SQRT', 'abs': 'ABSOLUTE', 'exp': 'EXPONENT', 'log': 'LOGARITHM',
              'floor': 'FLOOR', 'ceil': 'CEIL', 'min': 'MINIMUM', 'max': 'MAXIMUM'}


def array_expression(node, env):
    """Evaluate the native expression subset in bounded NumPy batches, without eval."""
    if isinstance(node, ast.Expression):
        return array_expression(node.body, env)
    if isinstance(node, ast.Constant):
        return float(node.value)
    if isinstance(node, ast.Name):
        return env[node.id] if node.id in env else {'pi': math.pi, 'e': math.e, 'tau': math.tau}[node.id]
    if isinstance(node, ast.UnaryOp):
        a = array_expression(node.operand, env)
        return -a if isinstance(node.op, ast.USub) else a
    if isinstance(node, ast.BinOp) and type(node.op) in _BINARY:
        a, b = array_expression(node.left, env), array_expression(node.right, env)
        return {ast.Add: np.add, ast.Sub: np.subtract, ast.Mult: np.multiply,
                ast.Div: np.divide, ast.Pow: np.power, ast.Mod: np.mod}[type(node.op)](a, b)
    if isinstance(node, ast.Call) and node.func.id in _FUNCTIONS:
        args = [array_expression(arg, env) for arg in node.args]
        name = node.func.id
        if name in {'min', 'max'}:
            result = args[0]
            for arg in args[1:]:
                result = (np.minimum if name == 'min' else np.maximum)(result, arg)
            return result
        fn = {'sin': np.sin, 'cos': np.cos, 'tan': np.tan, 'asin': np.arcsin,
              'acos': np.arccos, 'atan': np.arctan, 'atan2': np.arctan2,
              'sqrt': np.sqrt, 'abs': np.abs, 'exp': np.exp, 'log': np.log,
              'floor': np.floor, 'ceil': np.ceil}[name]
        return fn(args[0]) / np.log(args[1]) if name == 'log' and len(args) == 2 else fn(*args)
    raise mv.MathPlotError('原生 TPMS 后端不支持该表达式节点；可用四则、幂和常见三角/数学函数')


def field_values(definition, points):
    p = np.asarray(points, dtype=np.float64)
    parameters = mv.resolve_parameters(definition['parameters'])
    q, _ = mapped_coordinates(definition, p)
    q = q * (math.tau / np.asarray(definition['cell_size'])) + np.asarray(definition['phase'])
    expression = mv.compile_expression(definition['expression'], {'x', 'y', 'z'} | parameters.keys())
    with np.errstate(all='ignore'):
        values = array_expression(expression, {**parameters, **dict(zip('xyz', q.T))})
    values = np.broadcast_to(np.asarray(values, dtype=np.float64), (len(p),)).copy()
    if not np.all(np.isfinite(values)):
        raise mv.MathPlotError('TPMS 场在采样域内存在未定义或非有限值')
    half = np.asarray(definition['cell_size']) * np.asarray(definition['cell_count']) / 2.0
    normalized = p / np.maximum(half * 2.0, 1e-12)
    values -= definition['level'] + normalized @ np.asarray(definition['level_gradient'])
    return values


def mapped_coordinates(definition, points):
    """Pull back into a continuously bent/twisted volume, with an analytic Jacobian."""
    points = np.asarray(points, dtype=np.float64)
    k = definition['twist_rate']
    if not k:
        return points.copy(), np.ones(len(points))
    angle = -k * points[:, 2]
    c, s = np.cos(angle), np.sin(angle)
    return np.column_stack((c * points[:, 0] - s * points[:, 1],
                            s * points[:, 0] + c * points[:, 1], points[:, 2])), np.ones(len(points))


def band_sampling_report(definition, step):
    """Flag unresolved field bands without changing the user's final target."""
    half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
    seeds = np.array(np.meshgrid(*(np.linspace(-h, h, 9) for h in half), indexing='ij')).reshape(3, -1).T
    h = min(definition['cell_size'])*1e-5
    gradient = np.column_stack([(field_values(definition, seeds+np.eye(3)[axis]*h)-
        field_values(definition, seeds-np.eye(3)[axis]*h))/(2*h) for axis in range(3)])
    width = definition['band_width']+(seeds/(2*half))@np.asarray(definition['band_gradient'])
    lengths = 2*width/np.maximum(np.linalg.norm(gradient, axis=1), 1e-20)
    estimate = float(np.min(lengths))
    return {'method': 'SAMPLED_LINEARIZED_TWO_LEVEL_SEPARATION', 'samples': len(seeds),
            'minimum_separation_length_estimate': estimate,
            'minimum_separation_voxels_estimate': estimate/float(max(step)),
            'possibly_underresolved': estimate < float(max(step))*3,
            'physical_wall_thickness_certified': False, 'final_target_automatically_changed': False}


class Graph:
    def __init__(self):
        self.tree = bpy.data.node_groups.new('.TPMS native field', 'GeometryNodeTree')
        self.tree.interface.new_socket(name='Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
        self.output = self.node('NodeGroupOutput')
        self.temporary_objects = []
        self.temporary_meshes = []
        self.position = self.node('GeometryNodeInputPosition').outputs['Position']
        split = self.node('ShaderNodeSeparateXYZ')
        self.link(self.position, split.inputs[0])
        self.xyz = list(split.outputs)
        self.inverse_mapping = None
        self.cyclic_axes = ()

    def configure_inverse(self, definition, mapping, axes):
        self.inverse_mapping = definition
        self.cyclic_axes = axes
        x, y, z = self.xyz
        radius, minor = definition['mapping_radius'], definition['mapping_minor_radius']
        rho = self.op('SQRT', self.op('ADD', self.op('MULTIPLY', x, x), self.op('MULTIPLY', y, y)))
        u = self.op('MULTIPLY', self.op('ARCTAN2', y, x), radius)
        if mapping['mode'] == 'CYLINDER':
            self.xyz = [u, z, self.op('SUBTRACT', rho, radius)]
        else:
            radial = self.op('SUBTRACT', rho, radius)
            v = self.op('MULTIPLY', self.op('ARCTAN2', z, radial), minor)
            distance = self.op('SQRT', self.op('ADD', self.op('MULTIPLY', radial, radial), self.op('MULTIPLY', z, z)))
            self.xyz = [u, v, self.op('SUBTRACT', distance, minor)]

    def world_half(self, half):
        if self.inverse_mapping is None:
            return half
        d = self.inverse_mapping
        if d['mapping_mode'] == 'CYLINDER':
            return np.array([d['mapping_radius']+half[2], d['mapping_radius']+half[2], half[1]])
        radius = d['mapping_radius']+d['mapping_minor_radius']+half[2]
        return np.array([radius, radius, d['mapping_minor_radius']+half[2]])

    def node(self, kind):
        return self.tree.nodes.new(kind)

    def link(self, value, socket):
        if isinstance(value, (float, int, np.floating)):
            socket.default_value = float(value)
        else:
            self.tree.links.new(value, socket)

    def op(self, operation, *values):
        node = self.node('ShaderNodeMath')
        node.operation = operation
        for value, socket in zip(values, node.inputs):
            self.link(value, socket)
        return node.outputs[0]

    def expr(self, node, env):
        if isinstance(node, ast.Expression):
            return self.expr(node.body, env)
        if isinstance(node, ast.Constant):
            return float(node.value)
        if isinstance(node, ast.Name):
            return env[node.id] if node.id in env else {'pi': math.pi, 'e': math.e, 'tau': math.tau}[node.id]
        if isinstance(node, ast.UnaryOp):
            value = self.expr(node.operand, env)
            return self.op('MULTIPLY', value, -1) if isinstance(node.op, ast.USub) else value
        if isinstance(node, ast.BinOp) and type(node.op) in _BINARY:
            return self.op(_BINARY[type(node.op)], self.expr(node.left, env), self.expr(node.right, env))
        if isinstance(node, ast.Call) and node.func.id in _FUNCTIONS:
            args = [self.expr(arg, env) for arg in node.args]
            name = node.func.id
            if name in {'min', 'max'}:
                result = args[0]
                for value in args[1:]:
                    result = self.op(_FUNCTIONS[name], result, value)
                return result
            if name == 'log' and len(args) == 1:
                args.append(math.e)
            return self.op(_FUNCTIONS[name], *args)
        raise mv.MathPlotError('TPMS 原生表达式包含不支持的节点')

    def field(self, definition):
        parameters = mv.resolve_parameters(definition['parameters'])
        xyz = self.xyz[:]
        if definition['twist_rate']:
            a = self.op('MULTIPLY', xyz[2], -definition['twist_rate'])
            c, s = self.op('COSINE', a), self.op('SINE', a)
            xyz = [self.op('SUBTRACT', self.op('MULTIPLY', c, xyz[0]), self.op('MULTIPLY', s, xyz[1])),
                   self.op('ADD', self.op('MULTIPLY', s, xyz[0]), self.op('MULTIPLY', c, xyz[1])), xyz[2]]
        env = dict(parameters)
        for axis, value, size, phase in zip('xyz', xyz, definition['cell_size'], definition['phase']):
            env[axis] = self.op('ADD', self.op('MULTIPLY', value, math.tau / size), phase)
        expression = mv.compile_expression(definition['expression'], set(env))
        field = self.op('SUBTRACT', self.expr(expression, env), definition['level'])
        return self.op('SUBTRACT', field, self.gradient(definition, 'level_gradient', 0.0))

    def gradient(self, definition, key, base):
        result = base
        for value, gradient, size, count in zip(self.xyz, definition[key],
                                               definition['cell_size'], definition['cell_count']):
            if gradient:
                result = self.op('ADD', result, self.op('MULTIPLY', value, gradient / (size * count)))
        return result

    def box(self, half):
        result = None
        for axis, (value, size) in enumerate(zip(self.xyz, half)):
            if axis in self.cyclic_axes:
                continue
            inside = self.op('SUBTRACT', float(size), self.op('ABSOLUTE', value))
            result = inside if result is None else self.op('MINIMUM', result, inside)
        return result

    def volume_mesh(self, density, half, step):
        half = self.world_half(half)
        volume = self.node('GeometryNodeVolumeCube')
        volume.inputs['Background'].default_value = -1.0
        # Unequal fractional offsets avoid entire lattice edges landing on analytic
        # nodal zero sets (OpenVDB dual contours otherwise contain collapsed quads).
        offsets = (.1732050808, .3790490039, .6139406135)
        low = [-float(v) - (2+o)*h for v, h, o in zip(half, step, offsets)]
        high = [float(v) + (2-o)*h for v, h, o in zip(half, step, offsets)]
        volume.inputs['Min'].default_value = low
        volume.inputs['Max'].default_value = high
        resolution = [int(round((b - a) / h)) + 1 for a, b, h in zip(low, high, step)]
        if math.prod(resolution) > MAX_GRID_POINTS:
            raise mv.MathPlotError(f'TPMS 原生体采样超过预算 {MAX_GRID_POINTS:,}，最终目标未降低')
        for axis, count in zip('XYZ', resolution):
            volume.inputs['Resolution ' + axis].default_value = count
        self.link(density, volume.inputs['Density'])
        mesh = self.node('GeometryNodeVolumeToMesh')
        mesh.inputs['Threshold'].default_value = 0.0
        mesh.inputs['Adaptivity'].default_value = 0.0
        self.link(volume.outputs['Volume'], mesh.inputs['Volume'])
        return mesh.outputs['Mesh'], resolution

    def mesh_input(self, mesh):
        obj = bpy.data.objects.new('.TPMS field source', mesh)
        bpy.context.scene.collection.objects.link(obj)
        self.temporary_objects.append(obj)
        node = self.node('GeometryNodeObjectInfo')
        node.inputs['Object'].default_value = obj
        node.transform_space = 'ORIGINAL'
        return node.outputs['Geometry']

    def sdf(self, mesh, voxel, band):
        width = max(3, math.ceil(band / voxel) + 3)
        if width > 100:
            raise mv.MathPlotError('距离场窄带超过 100 体素预算，请调整尺寸/壁厚或采样')
        node = self.node('GeometryNodeMeshToSDFGrid')
        self.link(mesh, node.inputs['Mesh'])
        node.inputs['Voxel Size'].default_value = voxel
        node.inputs['Band Width'].default_value = width
        sample = self.node('GeometryNodeSampleGrid')
        self.link(node.outputs['SDF Grid'], sample.inputs['Grid'])
        self.link(self.position, sample.inputs['Position'])
        return sample.outputs['Value']

    def host_inside(self, mesh, voxel, band):
        # OpenVDB's mesh-to-level-set fill treats disconnected nested shells as
        # filled components. Compose each oriented shell explicitly to retain voids.
        shells = split_shells(mesh)
        self.temporary_meshes.extend(item[0] for item in shells)
        result = None
        for shell, volume in sorted(shells, key=lambda item: -abs(item[1])):
            sdf = self.sdf(self.mesh_input(shell), voxel, band)
            if volume > 0:
                inside = self.op('MULTIPLY', sdf, -1)
                result = inside if result is None else self.op('MAXIMUM', result, inside)
            else:
                if result is None:
                    raise mv.MathPlotError('宿主内腔缺少外层材料壳')
                result = self.op('MINIMUM', result, sdf)
        return result

    def evaluate(self, geometry, name='TPMS Material'):
        self.link(geometry, self.output.inputs['Geometry'])
        data = bpy.data.meshes.new('.TPMS evaluation')
        obj = bpy.data.objects.new('.TPMS evaluation', data)
        bpy.context.scene.collection.objects.link(obj)
        modifier = obj.modifiers.new('TPMS native field', 'NODES')
        modifier.node_group = self.tree
        try:
            depsgraph = bpy.context.evaluated_depsgraph_get()
            mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph), depsgraph=depsgraph)
            mesh.name = name
            return mesh
        finally:
            bpy.data.objects.remove(obj, do_unlink=True)
            bpy.data.meshes.remove(data)

    def close(self):
        for obj in self.temporary_objects:
            bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.node_groups.remove(self.tree)
        for mesh in self.temporary_meshes:
            if mesh.users == 0:
                bpy.data.meshes.remove(mesh)


def mesh_arrays(mesh):
    mesh.calc_loop_triangles()
    points = np.empty(len(mesh.vertices) * 3, dtype=np.float64)
    mesh.vertices.foreach_get('co', points)
    faces = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int32)
    mesh.loop_triangles.foreach_get('vertices', faces)
    return points.reshape(-1, 3), faces.reshape(-1, 3)


def split_shells(mesh):
    bm = bmesh.new()
    results = []
    try:
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        pending = set(bm.faces)
        while pending:
            stack, faces = [pending.pop()], []
            while stack:
                face = stack.pop()
                faces.append(face)
                for edge in face.edges:
                    for neighbor in edge.link_faces:
                        if neighbor in pending:
                            pending.remove(neighbor)
                            stack.append(neighbor)
            vertices = list({v for face in faces for v in face.verts})
            indices = {v: i for i, v in enumerate(vertices)}
            volume = math.fsum(face.verts[0].co.dot(face.verts[i].co.cross(face.verts[i+1].co))/6
                              for face in faces for i in range(1, len(face.verts)-1))
            data = bpy.data.meshes.new('.TPMS oriented shell')
            data.from_pydata([v.co[:] for v in vertices], [],
                             [[indices[v] for v in (face.verts if volume > 0 else reversed(face.verts))] for face in faces])
            results.append((data, volume))
            if len(results) > 128:
                raise mv.MathPlotError('宿主边界壳超过 128 个的计算预算，原结果保留')
        return results
    except Exception:
        for data, _ in results:
            bpy.data.meshes.remove(data)
        raise
    finally:
        bm.free()


def _intersection_count(points, faces, budget):
    """BVH broad phase and strict segment/triangle plus coplanar SAT narrow phase."""
    if not len(faces):
        return 0, 0
    bvh = BVHTree.FromPolygons(points.tolist(), faces.tolist(), all_triangles=True)
    overlaps = bvh.overlap(bvh)
    if len(overlaps) > budget * 8:
        raise mv.MathPlotError('自交候选超过诊断预算，保留原结果')
    pairs = [(a, b) for a, b in overlaps if a < b and not set(faces[a]) & set(faces[b])]
    if len(pairs) > budget:
        raise mv.MathPlotError('自交窄相检查超过预算，保留原结果')
    total = 0
    eps = max(float(np.ptp(points, axis=0).max()), 1e-12) * 1e-8
    for start in range(0, len(pairs), 16384):
        batch = np.asarray(pairs[start:start + 16384])
        a, b = points[faces[batch[:, 0]]], points[faces[batch[:, 1]]]
        hit = np.zeros(len(batch), dtype=bool)
        for one, other in ((a, b), (b, a)):
            e1, e2 = other[:, 1] - other[:, 0], other[:, 2] - other[:, 0]
            for i in range(3):
                origin, direction = one[:, i], one[:, (i + 1) % 3] - one[:, i]
                h = np.cross(direction, e2)
                det = np.einsum('ij,ij->i', e1, h)
                safe = np.abs(det) > eps ** 3
                inv = np.divide(1.0, det, out=np.zeros_like(det), where=safe)
                s = origin - other[:, 0]
                u = inv * np.einsum('ij,ij->i', s, h)
                q = np.cross(s, e1)
                v = inv * np.einsum('ij,ij->i', direction, q)
                t = inv * np.einsum('ij,ij->i', e2, q)
                hit |= safe & (u >= -1e-7) & (v >= -1e-7) & (u + v <= 1 + 1e-7) & (t > 1e-7) & (t < 1-1e-7)
        normal = np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0])
        length = np.linalg.norm(normal, axis=1)
        distance = np.abs(np.einsum('ij,ikj->ik', normal, b - a[:, None, 0]))
        coplanar = np.all(distance <= eps * length[:, None], axis=1)
        for index in np.flatnonzero(coplanar & ~hit):
            drop = np.argmax(np.abs(normal[index]))
            aa, bb = np.delete(a[index], drop, axis=1), np.delete(b[index], drop, axis=1)
            separated = False
            for tri in (aa, bb):
                for i in range(3):
                    edge = tri[(i + 1) % 3] - tri[i]
                    axis = np.array((-edge[1], edge[0]))
                    av, bv = aa @ axis, bb @ axis
                    if min(av.max(), bv.max()) - max(av.min(), bv.min()) <= eps * np.linalg.norm(axis):
                        separated = True
                        break
                if separated:
                    break
            hit[index] = not separated
        total += int(hit.sum())
    return total, len(pairs)


def diagnose_mesh(mesh, *, self_intersections=True):
    points, faces = mesh_arrays(mesh)
    if len(faces) > MAX_RESULT_FACES:
        raise mv.MathPlotError('TPMS 结果三角数超过预算，保留原结果')
    if not len(faces):
        return {'vertices': len(points), 'face_count': 0, 'boundary_edges': 0,
                'nonmanifold_edges': 0, 'nonmanifold_vertices': 0, 'degenerate_faces': 0,
                'duplicate_faces': 0, 'orientation_conflicts': 0, 'connected_components': 0,
                'components': [], 'signed_volume': 0.0, 'closed_manifold': False,
                'self_intersections': 0, 'intersection_candidates': 0, 'empty': True}
    triangles = points[faces]
    cross = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    scale = max(float(np.ptp(points, axis=0).max()), 1e-12)
    degenerate = int((np.linalg.norm(cross, axis=1) <= scale * scale * 1e-14).sum())
    duplicate = len(faces) - len(np.unique(np.sort(faces, axis=1), axis=0))
    directed = np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    undirected = np.sort(directed, axis=1)
    _, inverse, counts = np.unique(undirected, axis=0, return_inverse=True, return_counts=True)
    signs = np.where(directed[:, 0] < directed[:, 1], 1, -1)
    signed_counts = np.bincount(inverse, weights=signs, minlength=len(counts))
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    bad_vertices = sum(not vert.is_manifold and not vert.is_boundary for vert in bm.verts if vert.link_faces)
    visited, components = set(), []
    for face in bm.faces:
        if face.index in visited:
            continue
        stack, component = [face], []
        visited.add(face.index)
        while stack:
            current = stack.pop()
            component.append(current)
            for edge in current.edges:
                for neighbor in edge.link_faces:
                    if neighbor.index not in visited:
                        visited.add(neighbor.index)
                        stack.append(neighbor)
        verts = {vert for item in component for vert in item.verts}
        edges = {edge for item in component for edge in item.edges}
        closed = all(len(edge.link_faces) == 2 for edge in edges)
        volume = math.fsum(item.verts[0].co.dot(item.verts[1].co.cross(item.verts[2].co)) / 6
                           for item in component) if all(len(item.verts) == 3 for item in component) else None
        if volume is None:
            # Triangulated loop data supplies an independent total; component sums use fan triangles.
            volume = math.fsum(item.verts[0].co.dot(item.verts[i].co.cross(item.verts[i+1].co)) / 6
                               for item in component for i in range(1, len(item.verts)-1))
        euler = len(verts) - len(edges) + len(component)
        components.append({'closed': closed, 'euler': euler,
                           'genus': (2-euler)//2 if closed and (2-euler) % 2 == 0 else None,
                           'signed_volume': volume if closed else None, 'faces': len(component)})
    bm.free()
    intersections, candidates = (_intersection_count(points, faces, MAX_INTERSECTION_PAIRS)
                                 if self_intersections else (None, None))
    boundary = int((counts == 1).sum())
    nonmanifold = int((counts > 2).sum())
    conflicts = int(((counts == 2) & (signed_counts != 0)).sum())
    volume = float(np.einsum('ij,ij->i', triangles[:, 0],
                            np.cross(triangles[:, 1], triangles[:, 2])).sum() / 6)
    return {'vertices': len(points), 'face_count': len(faces), 'boundary_edges': boundary,
            'nonmanifold_edges': nonmanifold, 'nonmanifold_vertices': bad_vertices,
            'degenerate_faces': degenerate, 'duplicate_faces': int(duplicate),
            'orientation_conflicts': conflicts, 'connected_components': len(components),
            'components': components, 'signed_volume': volume,
            'closed_manifold': not (boundary or nonmanifold or bad_vertices or degenerate or duplicate or conflicts),
            'self_intersections': intersections, 'intersection_candidates': candidates, 'empty': False}


def native_midsurface(definition, *, preview=False, margin=0.0):
    graph = Graph()
    try:
        n = max(4, definition['samples_per_cell']//3) if preview else definition['samples_per_cell']
        step = np.asarray(definition['cell_size']) / n
        half = np.asarray(definition['cell_size']) * np.asarray(definition['cell_count']) / 2 + margin
        geometry, resolution = graph.volume_mesh(graph.field(definition), half, step)
        mesh = graph.evaluate(geometry, 'TPMS native midsurface')
        # Discard the artificial outside-volume caps, then cut to the requested open box.
        bm = bmesh.new()
        bm.from_mesh(mesh)
        for axis in range(3):
            for sign in (-1, 1):
                normal, origin = Vector((0, 0, 0)), Vector((0, 0, 0))
                normal[axis], origin[axis] = sign, sign * float(half[axis])
                bmesh.ops.bisect_plane(bm, geom=list(bm.verts)+list(bm.edges)+list(bm.faces),
                                      dist=float(min(step))*1e-6, plane_co=origin, plane_no=normal,
                                      clear_outer=True, clear_inner=False)
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        bm.to_mesh(mesh)
        bm.free()
        mesh.update()
        if mesh.polygons:
            centers = np.empty(len(mesh.polygons)*3)
            normals = np.empty(len(mesh.polygons)*3)
            mesh.polygons.foreach_get('center', centers)
            mesh.polygons.foreach_get('normal', normals)
            centers, normals = centers.reshape(-1, 3), normals.reshape(-1, 3)
            eps = float(min(step))*1e-3
            signs = field_values(definition, centers+eps*normals)-field_values(definition, centers-eps*normals)
            bm = bmesh.new()
            bm.from_mesh(mesh)
            bm.faces.ensure_lookup_table()
            bmesh.ops.reverse_faces(bm, faces=[face for face, sign in zip(bm.faces, signs) if sign < 0])
            bm.to_mesh(mesh)
            bm.free()
            mesh.update()
        return mesh, resolution
    finally:
        graph.close()


def boolean_mesh(first, second, operation='INTERSECT'):
    graph = Graph()
    try:
        node = graph.node('GeometryNodeMeshBoolean')
        node.operation = operation
        node.solver = 'MANIFOLD'
        if operation == 'DIFFERENCE':
            graph.link(graph.mesh_input(first), node.inputs['Mesh 1'])
            graph.link(graph.mesh_input(second), node.inputs['Mesh 2'])
        else:
            graph.link(graph.mesh_input(first), node.inputs['Mesh'])
            graph.link(graph.mesh_input(second), node.inputs['Mesh'])
        return graph.evaluate(node.outputs['Mesh'], 'TPMS native boolean')
    finally:
        graph.close()


def build_periodic_mapping(definition, mapping, axes, *, preview=False, host_mesh=None):
    """Evaluate a continuous inverse chart in world space, without material end caps."""
    if definition['material_mode'] == 'MIDSURFACE':
        raise mv.MathPlotError('周期闭合随形需要材料模式；开放中面请使用非周期图册')
    if definition['preset'] == 'CUSTOM' or definition['twist_rate'] or any(
            definition[key][axis] for key in ('level_gradient', 'band_gradient', 'thickness_gradient') for axis in axes):
        raise mv.MathPlotError('周期闭合需要已知周期预设且接缝方向没有渐变或扭转')
    if mapping['mode'] not in {'CYLINDER', 'TORUS'}:
        raise mv.MathPlotError('周期 NURBS 带暂需非周期单片；闭合圆柱/环面请使用解析体映射')
    return build_mesh(definition, preview=preview, host_mesh=host_mesh,
                      inverse_mapping={**mapping, 'periodic_axes': axes})


def combine_mapped_host(mesh, host_mesh, definition, step):
    """Compose shell/attachment in the final metric after mapping a material."""
    graph = Graph()
    try:
        points, _ = mesh_arrays(mesh)
        host_points, _ = mesh_arrays(host_mesh)
        if not len(points):
            raise mv.MathPlotError('随形材料为空，无法建立宿主组合')
        step = np.full(3, float(min(step)))
        half = np.maximum(np.max(np.abs(points), axis=0), step)
        inside = graph.host_inside(mesh, float(min(step)), max(step)*6)
        if definition['host_mode'] == 'ATTACH':
            proximity = graph.node('GeometryNodeProximity')
            graph.link(graph.mesh_input(host_mesh), proximity.inputs['Geometry'])
            host_inside = graph.op('SUBTRACT', definition['attachment_thickness']/2,
                                   proximity.outputs['Distance'])
        else:
            # The outer shell belongs to the complete evaluated host, including
            # regions outside the mapped chart; only the lattice uses that chart.
            half = np.maximum(half, np.max(np.abs(host_points), axis=0))
            host_inside = graph.host_inside(host_mesh, float(min(step)),
                max(definition['shell_thickness']*2, max(step)*6))
            shell = graph.op('SUBTRACT', definition['shell_thickness'], host_inside)
            depth = graph.op('SUBTRACT', host_inside,
                max(0, definition['shell_thickness']-definition['connection_overlap']))
            inside = graph.op('MAXIMUM', graph.op('MINIMUM', inside, depth), shell)
        inside = graph.op('MINIMUM', inside, host_inside)
        geometry, resolution = graph.volume_mesh(inside, half+step*2, step)
        return graph.evaluate(geometry, 'TPMS mapped host material'), resolution
    finally:
        graph.close()


def build_mesh(definition, *, preview=False, host_mesh=None, mapping=None, domain_half=None, inverse_mapping=None):
    """Evaluate native C++ fields and OpenVDB; return an owned mesh and truthful report."""
    started = time.perf_counter()
    if mapping is not None and domain_half is None:
        from . import tpms_hosts as hosts
        axes = hosts.cyclic_axes(definition, mapping)
        if axes:
            return build_periodic_mapping(definition, mapping, axes, preview=preview, host_mesh=host_mesh)
    mode = definition['material_mode']
    if mode == 'MIDSURFACE' and host_mesh is not None:
        raise mv.MathPlotError('宿主填充/贴附需要材料模式；中面没有材料区域')
    n = max(8, definition['samples_per_cell']//2) if preview else definition['samples_per_cell']
    if preview and mode == 'FIELD_BAND':
        # Undersampling a narrow dimensionless band produces floating fragments.
        # Keep its preview at least 16 segments when the saved target allows it.
        n = min(definition['samples_per_cell'], max(n, 16))
    step = np.asarray(definition['cell_size']) / n
    if inverse_mapping:
        step[:] = min(step)
    half = np.asarray(definition['cell_size']) * np.asarray(definition['cell_count']) / 2
    if domain_half is not None:
        half = np.asarray(domain_half, dtype=float)
    final_step = np.asarray(definition['cell_size']) / definition['samples_per_cell']
    minimum_wall = definition['wall_thickness'] - sum(abs(v) for v in definition['thickness_gradient']) / 2
    if mode == 'DISTANCE_BAND' and (minimum_wall <= 0 or max(final_step) * 3 > minimum_wall):
        raise mv.MathPlotError('物理薄壁至少需要 3 个最终体素；请提高分段或增加最小壁厚')
    field_domain = validate_field_domain(definition, half, final_step)
    if mode == 'MIDSURFACE':
        mesh, resolution = native_midsurface(definition, preview=preview)
        report = {'representation': 'MIDSURFACE_MESH', 'material_volume_defined': False,
                  'physical_thickness_defined': False, 'sdf_reconstruction': None}
    else:
        graph = Graph()
        if inverse_mapping:
            graph.configure_inverse(definition, inverse_mapping, inverse_mapping['periodic_axes'])
        source = None
        try:
            field = graph.field(definition)
            if mode == 'NEGATIVE':
                inside = graph.op('MULTIPLY', field, -1)
            elif mode == 'POSITIVE':
                inside = field
            elif mode == 'FIELD_BAND':
                width = graph.gradient(definition, 'band_gradient', definition['band_width'])
                inside = graph.op('SUBTRACT', width, graph.op('ABSOLUTE', field))
            else:
                # A larger nodal labyrinth is closed outside the target domain before
                # Mesh to SDF Grid; those artificial caps are farther away than the band.
                margin = max(definition['wall_thickness'] * 2, max(step) * 6)
                source_half = half + margin
                validate_field_domain(definition, source_half, step)
                source_density = graph.op('MINIMUM', graph.field(definition), graph.box(source_half))
                source_geometry, _ = graph.volume_mesh(source_density, source_half, step)
                nearest_distance = (definition['preset'] == 'CUSTOM' or definition['level'] != 0 or
                                    any(definition['level_gradient']) or definition['twist_rate'] != 0)
                if nearest_distance:
                    proximity = graph.node('GeometryNodeProximity')
                    graph.link(source_geometry, proximity.inputs['Geometry'])
                    distance = proximity.outputs['Distance']
                else:
                    sdf = graph.sdf(source_geometry, float(min(step)), margin)
                    distance = graph.op('ABSOLUTE', sdf)
                wall = graph.gradient(definition, 'thickness_gradient', definition['wall_thickness'])
                inside = graph.op('SUBTRACT', graph.op('MULTIPLY', wall, 0.5), distance)
            inside = graph.op('MINIMUM', inside, graph.box(half))
            if host_mesh is not None and mapping is None:
                if definition['host_mode'] == 'ATTACH':
                    proximity = graph.node('GeometryNodeProximity')
                    graph.link(graph.mesh_input(host_mesh), proximity.inputs['Geometry'])
                    host_inside = graph.op('SUBTRACT', definition['attachment_thickness']/2,
                                           proximity.outputs['Distance'])
                else:
                    host_inside = graph.host_inside(host_mesh, float(min(step)),
                        max(definition['shell_thickness']*2, max(step)*6))
                if definition['host_mode'] == 'FILL' and definition['shell_thickness']:
                    shell = graph.op('SUBTRACT', definition['shell_thickness'], host_inside)
                    # The fill has an explicit overlap into the shell's inner margin.
                    fill_depth = graph.op('SUBTRACT', host_inside,
                                         max(0, definition['shell_thickness']-definition['connection_overlap']))
                    inside = graph.op('MAXIMUM', graph.op('MINIMUM', inside, fill_depth), shell)
                inside = graph.op('MINIMUM', inside, host_inside)
                inside = graph.op('MINIMUM', inside, graph.box(half))
            geometry, resolution = graph.volume_mesh(inside, half, step)
            mesh = graph.evaluate(geometry)
        finally:
            graph.close()
        report = {'representation': 'MATERIAL_MESH', 'material_volume_defined': True,
                  'physical_thickness_defined': mode == 'DISTANCE_BAND',
                  'sdf_reconstruction': ({'method': 'NATIVE_NEAREST_BOUNDARY_DISTANCE' if nearest_distance else 'OPENVDB_MESH_TO_LEVEL_SET',
                     'sign': 'unsigned_distance' if nearest_distance else 'negative_inside',
                     'voxel_size': float(min(step)), 'source': 'EXTENDED_NODAL_LABYRINTH',
                     'source_margin': margin, 'distance_error_certified': False,
                     'length_error_estimate': float(np.linalg.norm(step))*2} if mode == 'DISTANCE_BAND' else None)}
    try:
        if mapping is not None:
            from . import tpms_hosts
            report['mapping'] = tpms_hosts.map_mesh(mesh, definition, mapping)
            if host_mesh is not None:
                if mode == 'MIDSURFACE':
                    raise mv.MathPlotError('宿主实体组合需要材料模式；中面不作为闭合材料布尔输入')
                if definition['host_mode'] == 'ATTACH' or definition['shell_thickness']:
                    clipped, resolution = combine_mapped_host(mesh, host_mesh, definition, step)
                    step = np.full(3, float(min(step)))
                    report['host_clip'] = 'MAPPED_MATERIAL_SDF_WITH_HOST_SHELL_OR_ATTACHMENT'
                    report['mapped_host_resampling_error_estimate'] = float(np.linalg.norm(step))*2
                    report['mapped_shell_scope'] = 'WHOLE_EVALUATED_HOST' if definition['host_mode'] == 'FILL' else None
                else:
                    clipped = boolean_mesh(mesh, host_mesh)
                    report['host_clip'] = 'NATIVE_MANIFOLD_MESH_BOOLEAN_AFTER_MAPPING'
                bpy.data.meshes.remove(mesh)
                mesh = clipped
        if inverse_mapping is not None:
            from . import tpms_hosts as hosts
            report['mapping'] = hosts.mapping_diagnostics(definition, inverse_mapping)
            report['mapping'].update(method='NATIVE_INVERSE_ANALYTIC_VOLUME_FIELD',
                periodic_axes=inverse_mapping['periodic_axes'], seam_method='CONTINUOUS_PERIODIC_FIELD_NO_END_CAPS',
                physical_thickness_after_mapping='RECONSTRUCTED_IN_MAPPED_METRIC' if mode == 'DISTANCE_BAND' else 'DEFORMED_BY_RECORDED_METRIC')
        report['periodicity'] = ('NOT_VERIFIED' if definition['preset'] == 'CUSTOM' else
            'CONTINUOUS_GRADED_FIELD' if definition['twist_rate'] or any(definition['level_gradient']) or
            any(definition['band_gradient']) or any(definition['thickness_gradient']) else 'ANALYTIC_2PI_AXES')
        report['gradient_transition'] = {'formula': 'GLOBAL_CONTINUOUS_PHYSICAL_COORDINATES',
            'level_total_change': definition['level_gradient'], 'band_total_change': definition['band_gradient'],
            'thickness_total_change': definition['thickness_gradient'], 'twist_rate': definition['twist_rate'],
            'twist_jacobian_determinant': 1.0, 'strict_minimality_preserved': False}
        diagnostics = diagnose_mesh(mesh)
        if report['material_volume_defined'] and not diagnostics['empty']:
            if not diagnostics['closed_manifold'] or diagnostics['self_intersections']:
                raise mv.MathPlotError('TPMS 材料拓扑/自交检查未通过，原结果保留：'+str(diagnostics))
        report.update(diagnostics)
        if mode == 'FIELD_BAND':
            report['field_band_sampling'] = band_sampling_report(definition, step)
        if inverse_mapping is not None:
            report['mapping']['seam_boundary_edges'] = diagnostics['boundary_edges']
        if report['material_volume_defined']:
            report['material_components'] = sum(item['signed_volume'] > 0 for item in diagnostics['components'])
            report['enclosed_cavity_shells'] = sum(item['signed_volume'] < 0 for item in diagnostics['components'])
        report.update({'quality': 'PREVIEW' if preview else 'FINAL', 'backend': 'NATIVE_GEOMETRY_NODES_OPENVDB',
                       'field_domain_diagnostics': field_domain,
                       'sampling_resolution': resolution, 'grid_points': math.prod(resolution),
                       'voxel_steps': list(map(float, step)), 'material_mode': mode,
                       'closed_solid_validated': bool(report['material_volume_defined'] and
                           diagnostics['closed_manifold'] and diagnostics['self_intersections'] == 0),
                       'position_error_certified': False, 'coordinate_space': 'component_local_length',
                       'formula_coordinates': 'cell_angles_radians', 'field_residual_estimate': None,
                       'surface_model': 'CUSTOM_FIELD_NOT_CERTIFIED' if definition['preset'] == 'CUSTOM' else
                                        'TRIGONOMETRIC_NODAL_APPROXIMATION',
                       'wall_resolution_voxels': float(minimum_wall/max(step)) if mode == 'DISTANCE_BAND' else None,
                       'sampling_position_error_estimate': float(np.linalg.norm(step)),
                       'seconds': time.perf_counter()-started})
        if mesh.polygons:
            mesh.polygons.foreach_set('use_smooth', np.ones(len(mesh.polygons), dtype=bool))
            # Keep large planar cap interiors flat; smooth curved material boundaries.
            if mode != 'MIDSURFACE' and mapping is None:
                centers = np.empty(len(mesh.polygons)*3)
                normals = np.empty(len(mesh.polygons)*3)
                mesh.polygons.foreach_get('center', centers)
                mesh.polygons.foreach_get('normal', normals)
                cap = np.any((np.abs(np.abs(centers.reshape(-1, 3))-half) < min(step)*1e-4) &
                             (np.abs(normals.reshape(-1, 3)) > .9999), axis=1)
                mesh.polygons.foreach_set('use_smooth', ~cap)
        return mesh, report
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise


def validate_field_domain(definition, half, step):
    resolution = np.ceil(half*2/step).astype(int)+5
    if math.prod(map(int, resolution)) > MAX_GRID_POINTS:
        raise mv.MathPlotError('TPMS 最终体格点超过原生预算，参数未降低')
    # One bounded slab at a time; no bpy call occurs per field sample.
    axes = [np.linspace(-v-2*h, v+2*h, int(n)) for v, h, n in zip(half, step, resolution)]
    yz = np.array(np.meshgrid(axes[1], axes[2], indexing='ij')).reshape(2, -1).T
    batch_x = max(1, 131072 // len(yz))
    minimum, maximum = math.inf, -math.inf
    for start in range(0, len(axes[0]), batch_x):
        xs = axes[0][start:start+batch_x]
        points = np.column_stack((np.repeat(xs, len(yz)), np.tile(yz, (len(xs), 1))))
        values = field_values(definition, points)
        minimum, maximum = min(minimum, float(values.min())), max(maximum, float(values.max()))
        if definition['material_mode'] in {'DISTANCE_BAND', 'MIDSURFACE'}:
            zeros = points[values == 0][:64]
            if len(zeros):
                h = min(definition['cell_size'])*1e-5
                gradient = np.column_stack([(field_values(definition, zeros+np.eye(3)[axis]*h)-
                    field_values(definition, zeros-np.eye(3)[axis]*h))/(2*h) for axis in range(3)])
                scale = max(abs(minimum), abs(maximum), 1e-30)/max(definition['cell_size'])
                if np.any(np.linalg.norm(gradient, axis=1) <= scale*1e-8):
                    raise mv.MathPlotError('TPMS 零水平集采样梯度奇异，不能构造正规中面/物理薄壁')
    return {'minimum_sampled_field': minimum, 'maximum_sampled_field': maximum,
            'zero_bracketed_in_samples': minimum <= 0 <= maximum,
            'singular_zero_samples_detected': 0, 'continuous_regularity_certified': False,
            'rule': 'BATCH_GRID_FINITE_VALUES_AND_EXACT_ZERO_GRADIENT_PROBES'}


def native_distances(mesh, points):
    """Native batched nearest triangle distance, not one bpy operation per sample."""
    graph = Graph()
    data = bpy.data.meshes.new('.TPMS distance samples')
    output = None
    try:
        data.vertices.add(len(points))
        data.vertices.foreach_set('co', np.asarray(points, dtype=np.float32).ravel())
        proximity = graph.node('GeometryNodeProximity')
        graph.link(graph.mesh_input(mesh), proximity.inputs['Geometry'])
        store = graph.node('GeometryNodeStoreNamedAttribute')
        store.data_type = 'FLOAT'
        store.domain = 'POINT'
        store.inputs['Name'].default_value = 'tpms_distance'
        graph.link(graph.mesh_input(data), store.inputs['Geometry'])
        graph.link(proximity.outputs['Distance'], store.inputs['Value'])
        output = graph.evaluate(store.outputs['Geometry'])
        values = np.empty(len(points), dtype=float)
        output.attributes['tpms_distance'].data.foreach_get('value', values)
        return values
    finally:
        graph.close()
        if output:
            bpy.data.meshes.remove(output)
        bpy.data.meshes.remove(data)


def calibrate_density(definition, target, *, resolution=24, tolerance=0.015, _return_samples=False):
    """Bounded, reproducible volume-fraction calibration with coarse/fine quadrature."""
    mode = definition['material_mode']
    if mode == 'MIDSURFACE':
        raise mv.MathPlotError('中面没有材料体积分数，请先选择材料模式')
    if definition['host_mode'] != 'NONE' or definition['mapping_mode'] != 'NONE':
        raise mv.MathPlotError('体积分数标定作用于未绑定的局部组件；宿主/随形后的体积请使用结果报告')
    if not 0 < target < 1:
        raise mv.MathPlotError('目标材料体积分数必须介于 0 与 1')
    half = np.asarray(definition['cell_size']) * np.asarray(definition['cell_count']) / 2
    base = {**definition, 'level': 0.0}
    samples, solutions = [], []
    source = None
    try:
        if mode == 'DISTANCE_BAND':
            source, _ = native_midsurface(definition, margin=max(definition['cell_size']))
        for count in (resolution, resolution*2):
            axes = [(np.arange(count)+0.5)/count * 2*v-v for v in half]
            points = np.array(np.meshgrid(*axes, indexing='ij')).reshape(3, -1).T
            if source is not None:
                values = 2*native_distances(source, points)-(points/(2*half))@np.asarray(definition['thickness_gradient'])
            else:
                values = field_values(base, points)
                if mode == 'FIELD_BAND':
                    values = np.abs(values-definition['level'])-(points/(2*half))@np.asarray(definition['band_gradient'])
            quantile = 1-target if mode == 'POSITIVE' else target
            solutions.append(float(np.quantile(values, quantile)))
            samples.append(values)
    finally:
        if source is not None:
            bpy.data.meshes.remove(source)
    estimates = [float(np.mean(values >= solutions[-1]) if mode == 'POSITIVE' else
                       np.mean(values <= solutions[-1])) for values in samples]
    result = dict(definition)
    key = 'wall_thickness' if mode == 'DISTANCE_BAND' else 'band_width' if mode == 'FIELD_BAND' else 'level'
    result[key] = solutions[-1]
    error = abs(solutions[1]-solutions[0])
    report = {'target_material_fraction': target, 'estimated_material_fraction': estimates[-1],
                    'parameter': key, 'value': solutions[-1], 'parameter_refinement_difference': error,
                    'coarse_material_fraction_at_solution': estimates[0],
                    'fraction_sampling_error_estimate': abs(estimates[-1]-estimates[0]),
                    'converged': abs(estimates[-1]-target) <= tolerance and abs(estimates[-1]-estimates[0]) <= tolerance,
                    'rule': 'MIDPOINT_NATIVE_DISTANCE_QUANTILE' if source is not None else 'MIDPOINT_VOLUME_QUANTILE',
                    'resolutions': [resolution, resolution*2],
                    'scope': 'UNBOUND_COMPONENT_WITHOUT_HOST', 'continuous_error_certified': False}
    return (result, report, samples) if _return_samples else (result, report)


def calibrate_spatial_density(definition, target, gradient):
    """Fit an affine parameter field to a homogenized unit-cell density target."""
    gradient = np.asarray(gradient, dtype=float)
    if gradient.shape != (3,) or not np.isfinite(gradient).all() or not (
            0 < target-np.sum(np.abs(gradient))/2 <= target+np.sum(np.abs(gradient))/2 < 1):
        raise mv.MathPlotError('空间材料体积分数目标必须始终介于 0 与 1')
    if definition['preset'] == 'CUSTOM' or definition['twist_rate']:
        raise mv.MathPlotError('空间孔隙率标定需要未扭转的周期预设；自定义场请使用场带/厚度渐变')
    base = {**definition, 'cell_count': [1, 1, 1], 'level_gradient': [0, 0, 0],
            'band_gradient': [0, 0, 0], 'thickness_gradient': [0, 0, 0]}
    calibrated, report, samples = calibrate_density(base, target, _return_samples=True)
    parameter = report['parameter']
    output = dict(definition)
    output[parameter] = calibrated[parameter]
    changes = []
    for value in gradient:
        if abs(value) < 1e-12:
            changes.append(0.0)
            continue
        sign = -1 if definition['material_mode'] == 'POSITIVE' else 1
        qplus = target+value/2 if sign > 0 else 1-target-value/2
        qminus = target-value/2 if sign > 0 else 1-target+value/2
        changes.append(float(np.quantile(samples[1], qplus)-np.quantile(samples[1], qminus)))
    key = {'level': 'level_gradient', 'band_width': 'band_gradient',
           'wall_thickness': 'thickness_gradient'}[parameter]
    output[key] = changes
    # Verify fitted parameter values against independently integrated cell fractions
    # at additional spatial stations, not just the two calibration endpoints.
    errors = []
    validation = np.sort(samples[0])
    for coordinate in np.array(np.meshgrid(*([[-.5, 0, .5]]*3), indexing='ij')).reshape(3, -1).T:
        desired = float(target+coordinate@gradient)
        requested = output[parameter]+float(coordinate@np.asarray(changes))
        fraction = float(np.searchsorted(validation, requested, side='right')/len(validation))
        if definition['material_mode'] == 'POSITIVE':
            fraction = 1-fraction
        errors.append(abs(fraction-desired))
    report.update(target_gradient_material_fraction=gradient.tolist(),
        target_gradient_porosity=(-gradient).tolist(), parameter_gradient=changes,
        maximum_cell_fraction_fit_error_estimate=max(errors), stations=len(errors),
        converged=bool(report['converged'] and max(errors) <= .03),
        scope='HOMOGENIZED_LOCAL_UNIT_CELL_NOT_POINTWISE_POROSITY',
        actual_local_material_fraction_certified=False,
        rule='AFFINE_PARAMETER_FIT_TO_NUMERIC_CELL_QUANTILES')
    return output, report


classes = ()
