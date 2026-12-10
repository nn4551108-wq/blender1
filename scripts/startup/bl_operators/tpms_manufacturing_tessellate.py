# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Private manufacturing subdivision in world millimetres, without viewport data.

Bezier position and normal bounds use convex hulls in floating point. They are
conservative numerical tests, not interval-arithmetic certificates. Shared
vertices are identified by topology and dyadic parameters, never proximity.
"""

import math
import time
from collections import defaultdict

import numpy as np

from . import tpms_patchfit as fit


class Budget:
    def __init__(self, settings):
        self.settings = settings
        self.started = time.monotonic()
        self.next_memory_check = self.started

    def check(self, triangles=0):
        if triangles > self.settings['triangle_budget']:
            raise ValueError('制造三角数预算耗尽，原结果保留')
        now = time.monotonic()
        if now-self.started > self.settings['seconds_budget']:
            raise ValueError('制造网格时间预算耗尽，原结果保留')
        if now >= self.next_memory_check:
            from . import tpms_jobs
            if tpms_jobs.peak_memory_bytes() > self.settings['memory_budget_mb']*1024**2:
                raise ValueError('制造网格内存预算耗尽，原结果保留')
            self.next_memory_check = now+.25


def world_metric(prepared):
    return np.asarray(prepared['matrix_world'])[:3, :3].T*prepared['units']['mm_per_blender_unit']


def triangle_normals(points, faces):
    tri = points[faces]
    normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    length = np.linalg.norm(normals, axis=1)
    if not len(length) or np.any(length <= 1e-30):
        raise ValueError('制造网格存在退化三角形')
    return normals/length[:, None]


def max_edge(points, faces):
    return max(float(np.linalg.norm(points[faces[:, a]]-points[faces[:, b]], axis=1).max())
               for a, b in ((0, 1), (1, 2), (2, 0)))


def mesh_subdivide(points, faces, prepared, budget):
    """Conforming edge bisection, retaining each source triangle as reference."""
    settings = prepared['settings']
    metric = world_metric(prepared)
    original_normals = triangle_normals(points@metric, faces)
    parents = np.arange(len(faces), dtype=np.int32)
    rounds = 0
    while True:
        budget.check(len(faces))
        edges = np.unique(np.sort(np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]],
                                                  faces[:, [2, 0]])), axis=1), axis=0)
        lengths = np.linalg.norm((points[edges[:, 0]]-points[edges[:, 1]])@metric, axis=1)
        split = edges[lengths > settings['max_edge_mm']*(1-1e-6)]
        if not len(split):
            break
        if rounds >= settings['max_depth']:
            raise ValueError('制造细分上限内不能满足最大边长')
        mids = {tuple(edge): len(points)+i for i, edge in enumerate(split)}
        points = np.concatenate((points, (points[split[:, 0]]+points[split[:, 1]])*.5))
        children, ancestry = [], []
        for index, face in enumerate(faces):
            if index % 2048 == 0:
                budget.check(len(children))
            v = list(map(int, face))
            m = [mids.get(tuple(sorted((v[i], v[(i+1) % 3])))) for i in range(3)]
            count = sum(value is not None for value in m)
            if count in {1, 2}:
                start = m.index(next(value for value in m if value is not None)) if count == 1 else (m.index(None)+1) % 3
                v, m = v[start:]+v[:start], m[start:]+m[:start]
            a, b, c = v
            x, y, z = m
            rows = ([v] if count == 0 else [(a, x, c), (x, b, c)] if count == 1 else
                    [(a, x, y), (a, y, c), (x, b, y)] if count == 2 else
                    [(a, x, z), (x, b, y), (z, y, c), (x, y, z)])
            children.extend(rows)
            ancestry.extend([parents[index]]*len(rows))
        faces = np.asarray(children, dtype=np.int32)
        parents = np.asarray(ancestry, dtype=np.int32)
        rounds += 1
    rounded = points.astype(np.float32).astype(float)
    position_error = float(np.linalg.norm((rounded-points)@metric, axis=1).max())
    normals = triangle_normals(rounded@metric, faces)
    angles = np.degrees(np.arccos(np.clip(np.einsum('ij,ij->i', normals, original_normals[parents]), -1, 1)))
    normal_error = float(angles.max())
    edge = max_edge(rounded@metric, faces)
    if (position_error > settings['position_tolerance_mm'] or normal_error > settings['normal_tolerance_degrees'] or
            edge > settings['max_edge_mm']):
        raise ValueError('制造网格存储精度不能满足位置、法向或边长目标')
    return rounded, faces, parents, {
        'reference': 'ACTUAL_EVALUATED_SOURCE_TRIANGLES', 'subdivision_rounds': rounds,
        'position_bound_mm': position_error, 'normal_bound_degrees': normal_error,
        'max_edge_mm': edge, 'implicit_field_error': 'NOT_CHECKED',
        'continuous_error_certified': False, 'proximity_welding': False,
        'position_method': 'AFFINE_SOURCE_TRIANGLE_PLUS_FLOAT32_ROUNDING',
        'normal_method': 'SOURCE_TRIANGLE_ANCESTRY', 'local_refinement': True}


def split_net(net):
    def half(values, axis):
        rows = np.moveaxis(values, axis, 0).copy()
        left, right = [rows[0]], [rows[-1]]
        for _ in range(5):
            rows = (rows[:-1]+rows[1:])*.5
            left.append(rows[0])
            right.append(rows[-1])
        return np.moveaxis(np.asarray(left), 0, axis), np.moveaxis(np.asarray(right[::-1]), 0, axis)

    left, right = half(net, 1)
    bl, tl = half(left, 0)
    br, tr = half(right, 0)
    return bl, br, tr, tl


def position_bound(net):
    """Bound any triangle interpolant in this leaf, including a centre fan.

    S differs from its corner bilinear patch B by at most E (Bezier hull).
    Interpolating vertices on S adds E; the bilinear interpolation residual on
    any UV triangle is at most |twist|/4, by the covariance bound on [0,1]^2.
    """
    u, v = np.meshgrid(np.linspace(0, 1, 6), np.linspace(0, 1, 6))
    p00, p10, p01, p11 = net[0, 0], net[0, -1], net[-1, 0], net[-1, -1]
    bilinear = ((1-u)*(1-v))[..., None]*p00 + (u*(1-v))[..., None]*p10 + (
        (1-u)*v)[..., None]*p01 + (u*v)[..., None]*p11
    error = float(np.linalg.norm(net-bilinear, axis=2).max())
    reserve = np.finfo(float).eps*4096*max(1.0, float(np.abs(net).max()))
    return 2*error+float(np.linalg.norm(p11-p10-p01+p00))*.25+reserve


def _normal_products():
    indices, weights = [], []
    for av in range(6):
        for au in range(5):
            for bv in range(5):
                for bu in range(6):
                    indices.append((av+bv)*10+au+bu)
                    weights.append(math.comb(5, av)*math.comb(4, bv)/math.comb(9, av+bv)*
                                   math.comb(4, au)*math.comb(5, bu)/math.comb(9, au+bu))
    return np.asarray(indices), np.asarray(weights)


_NORMAL_INDICES, _NORMAL_WEIGHTS = _normal_products()


def normal_controls(net):
    """Degree (9,9) Bernstein coefficients of du cross dv."""
    du = 5*np.diff(net, axis=1).reshape(30, 3)
    dv = 5*np.diff(net, axis=0).reshape(30, 3)
    products = np.cross(du[:, None, :], dv[None, :, :]).reshape(900, 3)*_NORMAL_WEIGHTS[:, None]
    return np.stack([np.bincount(_NORMAL_INDICES, weights=products[:, axis], minlength=100)
                     for axis in range(3)], axis=-1)


def normal_directions(net):
    coefficients = normal_controls(net)
    lengths = np.linalg.norm(coefficients, axis=1)
    if lengths.min() <= max(1e-30, lengths.max()*1e-12):
        return None
    return coefficients/lengths[:, None]


def patch_subdivide(patches, prepared, budget):
    settings = prepared['settings']
    metric = world_metric(prepared)
    nets = [np.asarray(patch['net'], dtype=float) for patch in patches]
    grid = 2**(settings['max_depth']+1)
    leaves = []
    pending = [(p, 0, 0, grid, 0, net@metric) for p, net in enumerate(nets)]
    threshold = math.cos(math.radians(settings['normal_tolerance_degrees']*.45))

    def children(leaf):
        p, x, y, size, depth, net = leaf
        if depth >= settings['max_depth']:
            raise ValueError('NURBS 制造细分上限内不能满足位置、法向或边长目标')
        half = size//2
        return [(p, x+dx*half, y+dy*half, half, depth+1, child)
                for (dx, dy), child in zip(((0, 0), (1, 0), (1, 1), (0, 1)), split_net(net))]

    while True:
        while pending:
            budget.check(4*(len(leaves)+len(pending)))
            leaf = pending.pop()
            net = leaf[-1]
            directions = normal_directions(net)
            centre = fit.evaluate(net, [[.5, .5]])
            normal = np.cross(centre[1][0], centre[2][0])
            length = np.linalg.norm(normal)
            good = (position_bound(net) <= settings['position_tolerance_mm']*.85 and
                    np.linalg.norm(np.ptp(net.reshape(-1, 3), axis=0)) <= settings['max_edge_mm']*.999 and
                    directions is not None and length > 1e-30 and
                    float((directions@(normal/length)).min()) >= threshold)
            if good:
                leaves.append(leaf)
            else:
                pending.extend(children(leaf))

        # Leaf boundary vertices include every neighbouring split. Shared outer
        # edges collect both patches' parameters before any triangles are made.
        horizontal, vertical, seams = defaultdict(set), defaultdict(set), defaultdict(set)
        for p, x, y, size, _depth, _net in leaves:
            for u, v in ((x, y), (x+size, y), (x+size, y+size), (x, y+size)):
                horizontal[p, v].add(u)
                vertical[p, u].add(v)
                for side, t in _outer(u, v, grid):
                    edge = patches[p]['edges'][side]
                    seams[edge['key']].add(t if edge['a'] < edge['b'] else grid-t)
        for p, patch in enumerate(patches):
            for side, edge in enumerate(patch['edges']):
                for canonical in seams[edge['key']]:
                    t = canonical if edge['a'] < edge['b'] else grid-canonical
                    u, v = ((t, 0), (grid, t), (grid-t, grid), (0, grid-t))[side]
                    horizontal[p, v].add(u)
                    vertical[p, u].add(v)

        vertices, keys, triangles, owners, ranges = [], {}, [], [], []
        displacements, rounding = [], []
        for leaf_index, (p, x, y, size, _depth, _net) in enumerate(leaves):
            budget.check(len(triangles))
            boundary = ([(u, y) for u in sorted(horizontal[p, y]) if x <= u < x+size] +
                        [(x+size, v) for v in sorted(vertical[p, x+size]) if y <= v < y+size] +
                        [(u, y+size) for u in sorted(horizontal[p, y+size], reverse=True) if x < u <= x+size] +
                        [(x, v) for v in sorted(vertical[p, x], reverse=True) if y < v <= y+size])
            coords = [(x+size//2, y+size//2), *boundary]
            values = fit.evaluate(nets[p], np.asarray(coords)/grid)[0]
            indices, delta, rounded_delta = [], 0.0, 0.0
            for (u, v), point in zip(coords, values):
                outer = _outer(u, v, grid)
                if u in {0, grid} and v in {0, grid}:
                    corner = ((0, 0), (grid, 0), (grid, grid), (0, grid)).index((u, v))
                    key = ('V', patches[p]['edges'][corner]['a'])
                elif outer:
                    side, t = outer[0]
                    edge = patches[p]['edges'][side]
                    key = ('E', edge['key'], t if edge['a'] < edge['b'] else grid-t)
                else:
                    key = ('P', p, u, v)
                if key not in keys:
                    keys[key] = len(vertices)
                    vertices.append(point.astype(np.float32).astype(float))
                stored = vertices[keys[key]]
                delta = max(delta, float(np.linalg.norm((stored-point)@metric)))
                rounded_delta = max(rounded_delta, float(np.linalg.norm((point.astype(np.float32)-point)@metric)))
                indices.append(keys[key])
            first = len(triangles)
            for i in range(len(boundary)):
                triangles.append((indices[0], indices[i+1], indices[(i+1) % len(boundary)+1]))
                owners.append(p)
            ranges.append((first, len(triangles)))
            displacements.append(delta)
            rounding.append(rounded_delta)
        budget.check(len(triangles))
        points = np.asarray(vertices)
        faces = np.asarray(triangles, dtype=np.int32)
        normals = triangle_normals(points@metric, faces)
        failed, worst_normal, worst_position = set(), 0.0, 0.0
        for index, leaf in enumerate(leaves):
            budget.check()
            start, end = ranges[index]
            directions = normal_directions(leaf[-1])
            dots = normals[start:end]@directions.T
            angle = math.degrees(math.acos(float(np.clip(dots.min(), -1, 1))))
            bound = position_bound(leaf[-1])+displacements[index]
            worst_normal, worst_position = max(worst_normal, angle), max(worst_position, bound)
            if angle > settings['normal_tolerance_degrees'] or bound > settings['position_tolerance_mm']:
                failed.add(index)
        edge = max_edge(points@metric, faces)
        if not failed and edge <= settings['max_edge_mm']:
            return points, faces, np.asarray(owners, dtype=np.int32), {
                'reference': 'CURRENT_TPMS_BEZIER_CONTROLS', 'patches': len(patches), 'leaves': len(leaves),
                'min_leaf_depth': min(leaf[4] for leaf in leaves), 'max_leaf_depth': max(leaf[4] for leaf in leaves),
                'position_bound_mm': worst_position, 'normal_bound_degrees': worst_normal, 'max_edge_mm': edge,
                'shared_vertex_displacement_mm': max(displacements), 'float32_rounding_mm': max(rounding),
                'position_method': 'BEZIER_HULL_BILINEAR_RESIDUAL_PLUS_VERTEX_DISPLACEMENT',
                'normal_method': 'BERNSTEIN_DU_CROSS_DV_CONE_PER_TRIANGLE',
                'arithmetic': 'FLOAT64_NOT_INTERVAL', 'continuous_error_certified': False,
                'position_numeric_reserve': '4096_EPS_TIMES_MAX_ABSOLUTE_CONTROL_MM_OR_ONE',
                'proximity_welding': False, 'local_refinement': True, 'shared_edges': len(seams)}
        if not failed:
            raise ValueError('共享边存储后不能满足最大边长，原结果保留')
        kept = []
        for index, leaf in enumerate(leaves):
            if index in failed:
                pending.extend(children(leaf))
            else:
                kept.append(leaf)
        leaves = kept


def _outer(u, v, grid):
    return [(side, t) for side, t, active in ((0, u, v == 0), (1, v, u == grid),
                                             (2, grid-u, v == grid), (3, grid-v, u == 0)) if active]
