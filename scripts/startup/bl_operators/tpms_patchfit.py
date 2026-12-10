# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Conforming quad atlases and boundary-constrained polynomial NURBS fitting.

All lengths are in the source object's local coordinates. Validation uses points
which are distinct from the fitting samples. Bounds in reports are *sampled*
estimates, never continuous Hausdorff or global injectivity certificates.
"""

import math
import time
from collections import defaultdict

import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree


class ReconstructionError(ValueError):
    def __init__(self, stage, message, report=None):
        super().__init__(f'{stage}: {message}')
        self.stage = stage
        self.report = report or {}


class Budget:
    def __init__(self, patches=4096, controls=147456, seconds=120, cancelled=None):
        self.patches = patches
        self.controls = controls
        self.seconds = seconds
        self.start = time.monotonic()
        self.cancelled = cancelled

    def check(self, count=0):
        if self.cancelled and self.cancelled():
            raise ReconstructionError('CANCELLED', 'Reconstruction cancelled; previous result retained')
        if time.monotonic()-self.start > self.seconds:
            raise ReconstructionError('BUDGET', 'Time budget exceeded; previous result retained',
                                      getattr(self, 'report', {}))
        if count > self.patches or count*36 > self.controls:
            raise ReconstructionError('BUDGET', f'{count} patches / {count*36} controls exceed budget',
                                      getattr(self, 'report', {}))


def unit(v):
    v = np.asarray(v, dtype=float)
    return v/np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-30)


def topology(points, faces):
    """Combinatorial invariants, oriented edge uses, and boundary cycles."""
    uses = defaultdict(list)
    links = defaultdict(set)
    vertices = set()
    for f, face in enumerate(faces):
        if len(face) < 3 or len(set(face)) != len(face):
            raise ReconstructionError('AUDIT', 'Repeated vertex or collapsed polygon')
        vertices.update(face)
        for i, a in enumerate(face):
            b = face[(i+1) % len(face)]
            uses[tuple(sorted((a, b)))].append((f, i, a, b))
    boundary = defaultdict(list)
    for edge, rows in uses.items():
        if len(rows) > 2 or (len(rows) == 2 and rows[0][2:] != rows[1][2:][::-1]):
            raise ReconstructionError('AUDIT', 'Nonmanifold or inconsistently oriented edge')
        if len(rows) == 2:
            a, b = (row[0] for row in rows)
            links[a].add(b)
            links[b].add(a)
        else:
            a, b = edge
            boundary[a].append(b)
            boundary[b].append(a)
    if any(len(neighbors) != 2 for neighbors in boundary.values()):
        raise ReconstructionError('AUDIT', 'Pinched or branching boundary')
    unseen = set(range(len(faces)))
    components = []
    while unseen:
        stack, found = [min(unseen)], set()
        while stack:
            f = stack.pop()
            if f in found:
                continue
            found.add(f)
            unseen.discard(f)
            stack.extend(links[f]-found)
        vs = {v for f in found for v in faces[f]}
        es = [e for e, rows in uses.items() if rows[0][0] in found]
        bv = vs & boundary.keys()
        loops, visited = 0, set()
        for v in sorted(bv):
            if v in visited:
                continue
            loops += 1
            todo = [v]
            while todo:
                w = todo.pop()
                if w in visited:
                    continue
                visited.add(w)
                todo.extend(boundary[w])
        chi = len(vs)-len(es)+len(found)
        genus = (2-loops-chi)/2
        if genus < 0 or int(genus) != genus:
            raise ReconstructionError('AUDIT', 'Nonorientable or invalid component Euler characteristic')
        components.append({'euler': chi, 'boundary_loops': loops, 'genus': int(genus),
                           'closed': loops == 0})
    if len(vertices) != len(points):
        raise ReconstructionError('AUDIT', 'Loose vertices are not surface topology')
    return {'components': sorted(components, key=lambda v: (v['euler'], v['boundary_loops'])),
            'vertices': len(vertices), 'edges': len(uses), 'faces': len(faces),
            'boundary_edges': len(boundary), 'uses': uses}


def signature(top):
    return top['components']


def quadrangulate(points, faces, labels):
    """Barycentric dual quads: a disk per corner, with an explicit source map.

    The result is a topological atlas, not the final surface geometry. Curved
    patches are fitted after projecting this atlas to the source.
    """
    nodes = [list(p) for p in points]
    edges, quads, tags = {}, [], []
    for face, label in zip(faces, labels):
        center = len(nodes)
        nodes.append(np.mean(np.asarray(points)[list(face)], axis=0).tolist())
        mids = []
        for i, a in enumerate(face):
            b = face[(i+1) % len(face)]
            key = tuple(sorted((a, b)))
            if key not in edges:
                edges[key] = len(nodes)
                nodes.append(((np.asarray(points[a])+points[b])/2).tolist())
            mids.append(edges[key])
        for i, a in enumerate(face):
            quads.append([a, mids[i], center, mids[i-1]])
            tags.append(label)
    return np.asarray(nodes), np.asarray(quads), tags


def refine(points, quads, labels):
    return quadrangulate(points, quads, labels)


def bernstein(t, degree=5):
    t = np.asarray(t, dtype=float)
    return np.stack([math.comb(degree, i)*t**i*(1-t)**(degree-i)
                     for i in range(degree+1)], axis=-1)


def evaluate(net, uv):
    uv = np.asarray(uv, dtype=float)
    u, v = uv.T
    bu, bv = bernstein(u), bernstein(v)
    p = np.einsum('si,sj,jic->sc', bu, bv, net)
    du = 5*np.einsum('si,sj,jic->sc', bernstein(u, 4), bv, np.diff(net, axis=1))
    dv = 5*np.einsum('si,sj,jic->sc', bu, bernstein(v, 4), np.diff(net, axis=0))
    return p, du, dv


def edge_indices(side):
    return ([[(0, i) for i in range(6)], [(i, 5) for i in range(6)],
             [(5, i) for i in range(5, -1, -1)], [(i, 0) for i in range(5, -1, -1)]][side])


def side_uv(side, t):
    t = np.asarray(t)
    z, o = np.zeros(len(t)), np.ones(len(t))
    return np.stack([(t, z), (o, t), (1-t, o), (z, 1-t)][side], axis=-1)


def shape_operator(net, coords):
    """Independently finite-differenced operator in world tangent coordinates."""
    coords = np.asarray(coords)
    _, du, dv = evaluate(net, coords)
    dn, h = [], 1e-5
    for axis in range(2):
        delta = np.eye(2)[axis]*h
        _, u1, v1 = evaluate(net, coords+delta)
        _, u0, v0 = evaluate(net, coords-delta)
        dn.append((unit(np.cross(u1, v1))-unit(np.cross(u0, v0)))/(2*h))
    return -np.stack(dn, axis=-1)@np.linalg.pinv(np.stack((du, dv), axis=-1))


class Projector:
    """Mesh reference with optional continuous field and cap constraints.

    A label is (kind, value): FIELD level, PLANE signed axis index, or MESH.
    Intersections of labels constrain edges; no boundary may drift off its cap.
    """
    def __init__(self, points, triangles, field=None, gradient=None):
        self.points = np.asarray(points)
        self.triangles = np.asarray(triangles)
        self.bvh = BVHTree.FromPolygons(points.tolist(), triangles.tolist(), all_triangles=True)
        tri = self.points[self.triangles]
        self.face_normals = unit(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]))
        self.corner_angles = np.column_stack([
            np.arccos(np.clip(np.einsum('ij,ij->i', unit(tri[:, (k+1) % 3]-tri[:, k]),
                                       unit(tri[:, (k+2) % 3]-tri[:, k])), -1, 1))
            for k in range(3)])
        self.field, self.gradient = field, gradient
        self.minimum, self.maximum = self.points.min(axis=0), self.points.max(axis=0)
        self.scale = float(np.ptp(self.points, axis=0).max())
        self.vertex_normals = np.zeros_like(self.points)
        for k in range(3):
            np.add.at(self.vertex_normals, self.triangles[:, k], self.face_normals*self.corner_angles[:, k, None])
        self.vertex_normals = unit(self.vertex_normals)
        self.triangle_groups = None
        self.group_bvhs = {}
        self.group_normals = {}
        self.group_trees = {}
        self.group_radii = {}
        self.group_planes = {}

    def set_mesh_groups(self, groups):
        self.triangle_groups = np.asarray(groups)
        for group in sorted(set(groups)):
            indices = np.flatnonzero(self.triangle_groups == group)
            self.group_bvhs[group] = (BVHTree.FromPolygons(self.points.tolist(),
                self.triangles[indices].tolist(), all_triangles=True), indices)
            normals = np.zeros_like(self.points)
            for k in range(3):
                np.add.at(normals, self.triangles[indices, k],
                          self.face_normals[indices]*self.corner_angles[indices, k, None])
            self.group_normals[group] = unit(normals)
            vertices = np.flatnonzero(np.linalg.norm(normals, axis=1) > 1e-15)
            tree = KDTree(len(vertices))
            for vertex in vertices:
                tree.insert(self.points[vertex], int(vertex))
            tree.balance()
            self.group_trees[group] = tree
            tri = self.points[self.triangles[indices]]
            lengths = np.linalg.norm(np.roll(tri, -1, axis=1)-tri, axis=2)
            self.group_radii[group] = max(self.scale*1e-7, min(float(np.median(lengths)), self.scale*.1))
            normal = self.face_normals[indices[0]]
            if np.max(np.linalg.norm(self.face_normals[indices]-normal, axis=1)) < 1e-6:
                self.group_planes[group] = (tri[0, 0], normal)

    def mesh_implicit(self, points, group):
        """Local point-plane MLS with its analytic gradient.

        A facet position and an independently interpolated normal are generally
        incompatible on irregular meshes. This explicit smooth reference uses
        the same implicit function for projection and normals. Its bias against
        the original mesh is reported; the original two-way distance budget and
        topology/intersection gates still apply to the final fitted surface.
        """
        points = np.asarray(points)
        if group in self.group_planes:
            origin, normal = self.group_planes[group]
            return (points-origin)@normal, np.tile(normal, (len(points), 1))
        tree = self.group_trees[group]
        bandwidth = self.group_radii[group]
        radius = 5*bandwidth
        neighbors = [[row[1] for row in tree.find_range(point, radius)] for point in points]
        if any(not row for row in neighbors):
            missing = next(i for i, row in enumerate(neighbors) if not row)
            raise ReconstructionError('PARAMETERIZE', 'Mesh reference is undersampled near this chart',
                {'support': group, 'point': points[missing].tolist(), 'radius': radius})
        width = max(len(row) for row in neighbors)
        indices = np.asarray([row+[row[0]]*(width-len(row)) for row in neighbors])
        mask = np.asarray([[True]*len(row)+[False]*(width-len(row)) for row in neighbors])
        delta = points[:, None, :]-self.points[indices]
        normals = self.group_normals[group][indices]
        square = np.sum(delta*delta, axis=-1)
        distance = np.sqrt(square)
        s = distance/bandwidth
        t = np.clip(s-4, 0, 1)
        # Gaussian point-plane MLS, smoothly tapered to zero from four to five
        # bandwidths. Fixed compact support avoids K-nearest discontinuities.
        taper = (1-t)**4*(4*t+1)
        gaussian = np.exp(-s*s/2)*mask
        weights = gaussian*taper
        total = np.maximum(weights.sum(axis=1), 1e-30)
        distances = np.sum(delta*normals, axis=-1)
        value = np.sum(weights*distances, axis=1)/total
        radial = gaussian*(-taper/(bandwidth*bandwidth)-
                           20*t*(1-t)**3/(bandwidth*np.maximum(distance, 1e-30)))
        dw = radial[:, :, None]*delta
        gradient = np.sum(weights[:, :, None]*normals+
            (distances-value[:, None])[:, :, None]*dw, axis=1)/total[:, None]
        return value, gradient

    def mesh_reference_report(self):
        distances, angles = [], []
        step = max(1, math.ceil(len(self.triangles)/512))
        for i in range(0, len(self.triangles), step):
            group = int(self.triangle_groups[i])
            triangle = self.triangles[i]
            center = self.points[triangle].mean(axis=0)[None, :]
            value, gradient = self.mesh_implicit(center, group)
            distances.append(float(abs(value[0])/max(np.linalg.norm(gradient[0]), 1e-30)))
            original = unit(self.group_normals[group][triangle].sum(axis=0))
            angles.append(float(np.degrees(np.arccos(np.clip(original@unit(gradient)[0], -1, 1)))))
        return {'method': 'FEATURE_CONSTRAINED_POINT_PLANE_MLS', 'normal_estimator': 'ANGLE_WEIGHTED',
                'kernel': 'GAUSSIAN_WITH_C2_COMPACT_TAPER', 'neighbors': 'ALL_IN_FIXED_SUPPORT',
                'support_radii': [5*r for r in self.group_radii.values()],
                'source_centroid_samples': len(distances),
                'max_source_position_bias_estimate': max(distances, default=0),
                'max_source_normal_change_degrees': max(angles, default=0),
                'normal_target_scope': 'MLS_GRADIENT_NOT_FACET_NORMAL', 'continuous_bias_certified': False}

    def nearest(self, points):
        return [self.bvh.find_nearest(Vector(p)) for p in points]

    def project(self, points, labels):
        p = np.array(points, dtype=float, copy=True).reshape(-1, 3)
        labels = set(labels)
        planes = [(int(v)//2, self.minimum[int(v)//2] if int(v) % 2 == 0 else
                   self.maximum[int(v)//2]) for kind, v in labels if kind == 'PLANE']
        levels = {v for kind, v in labels if kind == 'FIELD'}
        if len(levels) > 1:
            raise ReconstructionError('PARAMETERIZE', 'Different material levels meet; refine the source')
        free = np.ones(3)
        for axis, value in planes:
            p[:, axis], free[axis] = value, 0
        if levels and self.field:
            level = next(iter(levels))
            for _ in range(12):
                value = self.field(p)-level
                g = self.gradient(p)*free
                square = np.einsum('ij,ij->i', g, g)
                if np.any((square < 1e-20) & (np.abs(value) > 1e-8)):
                    raise ReconstructionError('PARAMETERIZE', 'Singular constrained field gradient')
                step = g*(value/np.maximum(square, 1e-30))[:, None]
                lengths = np.linalg.norm(step, axis=1)
                step *= np.minimum(1, self.scale*.08/np.maximum(lengths, 1e-30))[:, None]
                p -= step
                if np.max(np.abs(value), initial=0) < 1e-10:
                    break
            if np.max(np.abs(self.field(p)-level), initial=0) > 1e-7:
                raise ReconstructionError('PARAMETERIZE', 'Boundary projection did not converge')
        elif any(kind == 'MESH' for kind, value in labels):
            groups = {int(value) for kind, value in labels if kind == 'MESH'}
            first = min(groups)
            if first not in self.group_planes:
                tree = self.group_bvhs[first][0]
                vertices = self.group_trees[first]
                for i, point in enumerate(p):
                    if vertices.find(point)[2] > 4*self.group_radii[first]:
                        p[i] = tree.find_nearest(Vector(point))[0]
                for axis, value in planes:
                    p[:, axis] = value
            # All incident supports must meet at the *same* projected point.
            # Projecting to the old polyline after smoothing the two surfaces
            # would make their boundary positions and tangent planes disagree.
            for _ in range(24):
                values = [self.mesh_implicit(p, group) for group in sorted(groups)]
                value = np.stack([row[0] for row in values], axis=-1)
                if np.max(np.abs(value), initial=0) < self.scale*1e-10:
                    break
                gradient = np.stack([row[1] for row in values], axis=1)*free
                step = np.einsum('ijk,ik->ij', np.linalg.pinv(gradient, rcond=1e-10), value)
                lengths = np.linalg.norm(step, axis=1)
                limit = min([self.scale*.08]+[1.5*self.group_radii[group]
                                              for group in groups if group not in self.group_planes])
                step *= np.minimum(1, limit/np.maximum(lengths, 1e-30))[:, None]
                p -= step
            if any(np.max(np.abs(self.mesh_implicit(p, group)[0]), initial=0) > self.scale*1e-7
                   for group in groups):
                raise ReconstructionError('PARAMETERIZE', 'Mesh feature intersection did not converge',
                    {'supports': sorted(groups), 'maximum_residual': max(float(np.abs(
                        self.mesh_implicit(p, group)[0]).max()) for group in groups)})
        return p

    def normals(self, points, label):
        kind, value = label
        if kind == 'FIELD' and self.gradient:
            return unit(self.gradient(points))
        if kind == 'PLANE':
            normal = np.eye(3)[int(value)//2]*(1 if int(value) % 2 else -1)
            return np.tile(normal, (len(points), 1))
        if int(value) in self.group_trees:
            return unit(self.mesh_implicit(points, int(value))[1])
        bvh, indices = self.group_bvhs.get(int(value), (self.bvh, None))
        rows = [bvh.find_nearest(Vector(p)) for p in points]
        normals = self.group_normals.get(int(value), self.vertex_normals)
        result = []
        for point, _normal, index, _distance in rows:
            if indices is not None:
                index = indices[index]
            tri = self.points[self.triangles[index]]
            a, b = tri[1]-tri[0], tri[2]-tri[0]
            weights = np.linalg.lstsq(np.stack((a, b), axis=1), np.asarray(point)-tri[0], rcond=None)[0]
            result.append((1-weights.sum())*normals[self.triangles[index, 0]]+
                          weights[0]*normals[self.triangles[index, 1]]+
                          weights[1]*normals[self.triangles[index, 2]])
        return unit(result)

    def tangent(self, direction, point, labels):
        normals = [self.normals([point], label)[0] for label in set(labels)]
        matrix = np.asarray(normals)
        return direction-matrix.T@np.linalg.lstsq(matrix@matrix.T, matrix@direction, rcond=1e-10)[0]


def project_atlas(points, quads, labels, projector):
    at = defaultdict(set)
    for quad, label in zip(quads, labels):
        for node in quad:
            at[int(node)].add(label)
    # A source cropping boundary is also a constraint for its edge and vertices.
    top = topology(points, quads)
    tol = projector.scale*2e-6
    for edge, uses in top['uses'].items():
        if len(uses) != 1:
            continue
        for axis in range(3):
            for side, value in enumerate((projector.minimum[axis], projector.maximum[axis])):
                if all(abs(points[v, axis]-value) < tol for v in edge):
                    for v in edge:
                        at[v].add(('PLANE', axis*2+side))
    result = points.copy()
    for node, constraints in at.items():
        result[node] = projector.project([points[node]], constraints)[0]
    return result, at, top


def fit_atlas(points, quads, labels, projector, budget):
    budget.check(len(quads))
    points, constraints, top = project_atlas(points, quads, labels, projector)
    curves = {}
    sample_t = np.linspace(0, 1, 11)
    basis = bernstein(sample_t)
    for index, (key, uses) in enumerate(top['uses'].items()):
        if index % 64 == 0:
            budget.check(len(quads))
        a, b = key
        p, q = points[a], points[b]
        edge_labels = {labels[row[0]] for row in uses} | (constraints[a] & constraints[b])
        # Endpoint tangents lie in every incident support's tangent plane.
        c = np.zeros((6, 3))
        c[0], c[5] = p, q
        c[1] = p+projector.tangent(q-p, p, edge_labels)/5
        c[4] = q-projector.tangent(q-p, q, edge_labels)/5
        target = projector.project(p[None, :]*(1-sample_t[:, None])+q*sample_t[:, None], edge_labels)
        rhs = target-basis[:, [0, 1, 4, 5]]@c[[0, 1, 4, 5]]
        c[[2, 3]] = np.linalg.lstsq(basis[:, [2, 3]], rhs, rcond=None)[0]
        curves[key] = c

    fitting_t = np.linspace(0, 1, 9)[1:-1]
    uv = np.asarray([(u, v) for v in fitting_t for u in fitting_t])
    full_basis = (bernstein(uv[:, 1])[:, :, None]*bernstein(uv[:, 0])[:, None, :]).reshape(-1, 36)
    inside = [j*6+i for j in range(1, 5) for i in range(1, 5)]
    boundary = [i for i in range(36) if i not in inside]
    # Flatten controls in (v,u,xyz) order; vector constraints couple coordinates.
    position_matrix = np.kron(full_basis[:, inside], np.eye(3))
    nets = []
    for f, (quad, label) in enumerate(zip(quads, labels)):
        if f % 16 == 0:
            budget.check(len(quads))
        net = np.zeros((6, 6, 3))
        for side in range(4):
            a, b = int(quad[side]), int(quad[(side+1) % 4])
            curve = curves[tuple(sorted((a, b)))]
            if a > b:
                curve = curve[::-1]
            for (j, i), point in zip(edge_indices(side), curve):
                net[j, i] = point
        u, v = uv[:, 0, None], uv[:, 1, None]
        p0, p1, p2, p3 = points[quad]
        target = projector.project((1-v)*((1-u)*p0+u*p1)+v*((1-u)*p3+u*p2), [label])
        rhs = (target-full_basis[:, boundary]@net.reshape(36, 3)[boundary]).ravel()
        matrices, right = [position_matrix], [rhs]
        for side in range(4):
            st = np.linspace(0, 1, 13)
            e_uv = side_uv(side, st)
            edge, du, dv = evaluate(net, e_uv)
            tangent = [du, dv, -du, -dv][side]
            normals = projector.normals(projector.project(edge, [label]), label)
            # The reference normal is made perpendicular to the *same* edge tangent.
            normals = unit(np.cross(tangent, np.cross(normals, tangent)))
            b = bernstein(st)
            row_basis = np.zeros((len(st), 36))
            for k, (j, i) in enumerate(edge_indices(side)):
                jj, ii = [(1, i), (j, 4), (4, i), (j, 1)][side]
                row_basis[:, jj*6+ii] += b[:, k]
                row_basis[:, j*6+i] -= b[:, k]
            matrix = (row_basis[:, inside, None]*normals[:, None, :]).reshape(len(st), 48)
            known = row_basis[:, boundary]@net.reshape(36, 3)[boundary]
            matrices.append(matrix*30)
            right.append(-np.einsum('ij,ij->i', known, normals)*30)
        matrix, vector = np.concatenate(matrices), np.concatenate(right)
        solution = np.linalg.lstsq(matrix, vector, rcond=1e-11)[0].reshape(16, 3)
        net.reshape(36, 3)[inside] = solution
        nets.append(net)
    return np.asarray(nets), points, top


def validate(nets, quads, labels, projector, budget, continuity='G1', g2_tolerance=.1):
    # Shifted, non-fitting grid; endpoints are checked separately on every seam.
    t = (np.arange(7)+.38196601125)/7
    uv = np.asarray([(u, v) for v in t for u in t])
    positions, normal_error, mesh_error, folded = [], [], [], []
    field_error = []
    sampled_points, sampled_faces, node_map = [], [], {}
    # A welded tessellation catches topology, volume and intersection regressions.
    grid = np.linspace(0, 1, 5)
    guv = np.asarray([(u, v) for v in grid for u in grid])
    for f, (net, label, quad) in enumerate(zip(nets, labels, quads)):
        if f % 16 == 0:
            budget.check(len(nets))
        p, du, dv = evaluate(net, uv)
        reference = projector.project(p, [label])
        n = unit(np.cross(du, dv))
        rn = projector.normals(reference, label)
        dot = np.einsum('ij,ij->i', n, rn)
        # Fix the reference sense from the declared chart boundary, not from
        # the fitted interior (which could itself have reversed).
        corners = net[[0, 0, 5, 5], [0, 5, 5, 0]]
        boundary_normal = np.cross(corners, np.roll(corners, -1, axis=0)).sum(axis=0)
        sign = 1 if np.dot(boundary_normal, rn[len(rn)//2]) >= 0 else -1
        folded.append(bool(np.any(dot*sign <= 0) or
                           np.any(np.linalg.norm(np.cross(du, dv), axis=1) < projector.scale**2*1e-14)))
        positions.append(float(np.max(np.linalg.norm(p-reference, axis=1))))
        normal_error.append(float(np.degrees(np.arccos(np.clip(dot*sign, -1, 1))).max()))
        mesh_error.append(max(row[3] for row in projector.nearest(p)))
        if label[0] == 'FIELD':
            field_error.append(float(np.max(np.abs(projector.field(p)-label[1]))))
        tess, _, _ = evaluate(net, guv)
        indices = []
        for j in range(5):
            for i in range(5):
                # Topological keys weld only declared seams, never nearby channels.
                if (i, j) in {(0, 0), (4, 0), (4, 4), (0, 4)}:
                    corner = {(0, 0): 0, (4, 0): 1, (4, 4): 2, (0, 4): 3}[(i, j)]
                    key = ('v', int(quad[corner]))
                elif j in {0, 4} or i in {0, 4}:
                    side = 0 if j == 0 else 1 if i == 4 else 2 if j == 4 else 3
                    a, b = int(quad[side]), int(quad[(side+1) % 4])
                    k = [i, j, 4-i, 4-j][side]
                    key = ('e', min(a, b), max(a, b), k if a < b else 4-k)
                else:
                    key = ('f', f, i, j)
                if key not in node_map:
                    node_map[key] = len(sampled_points)
                    sampled_points.append(tess[j*5+i].tolist())
                indices.append(node_map[key])
        for j in range(4):
            for i in range(4):
                a = j*5+i
                sampled_faces.extend([[indices[a], indices[a+1], indices[a+6]],
                                      [indices[a], indices[a+6], indices[a+5]]])
    top = topology(np.empty((int(quads.max())+1, 3)), quads)
    gaps, angles, curvature_jumps = [], [], []
    sharp = 0
    for key, uses in top['uses'].items():
        if len(uses) != 2:
            continue
        (fa, sa, a, b), (fb, sb, c, d) = uses
        st = np.linspace(0, 1, 23)
        pa, au, av = evaluate(nets[fa], side_uv(sa, st))
        pb, bu, bv = evaluate(nets[fb], side_uv(sb, st[::-1]))
        gaps.append(float(np.linalg.norm(pa-pb, axis=1).max()))
        if labels[fa] != labels[fb]:
            sharp += 1
            continue
        na, nb = unit(np.cross(au, av)), unit(np.cross(bu, bv))
        angles.append(float(np.degrees(np.arccos(np.clip(np.einsum('ij,ij->i', na, nb), -1, 1))).max()))
        if continuity == 'G2':
            operators = [shape_operator(nets[fa], side_uv(sa, st)),
                         shape_operator(nets[fb], side_uv(sb, st[::-1]))]
            curvature_jumps.append(float(np.linalg.norm(operators[0]-operators[1], axis=(1, 2)).max()))
    return {'position_error': max(positions, default=0), 'normal_error_degrees': max(normal_error, default=0),
            'mesh_distance_error': max(mesh_error, default=0), 'field_residual': max(field_error, default=0),
            'folded_patches': sum(folded), 'g0_gap': max(gaps, default=0),
            'failed_chart_indices': [i for i, value in enumerate(folded) if value],
            'g1_angle_degrees': max(angles, default=0), 'smooth_seams': len(angles), 'sharp_seams': sharp,
            'g2_curvature_jump': max(curvature_jumps, default=0) if continuity == 'G2' else None,
            'g2_satisfied': max(curvature_jumps, default=0) <= g2_tolerance if continuity == 'G2' else None,
            'validation_points_per_patch': len(uv), 'seam_samples': 23,
            'continuous_error_certified': False,
            'per_patch_position': positions, 'per_patch_normal': normal_error}, sampled_points, sampled_faces


classes = ()
