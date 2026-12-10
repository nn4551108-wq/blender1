# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Feature-preserving quad atlases for field materials with exact planar caps.

The atlas is independently compared with the audited Route A source.
"""

import math

import bpy
import numpy as np

from . import tpms_patchfit as fit


def _dual_negative(projector, definition, budget, resolution):
    """Feature-constrained surface nets for F <= 0 in the exact domain."""
    intervals = np.asarray(definition['cell_count'])*resolution
    step = (projector.maximum-projector.minimum)/intervals
    dimensions = intervals+2
    axes = [lo+(np.arange(int(n)+2)-.5)*h for lo, h, n in
            zip(projector.minimum, step, intervals)]
    grid = np.stack(np.meshgrid(*axes, indexing='ij'), axis=-1)
    if grid.size//3 > 262144:
        raise fit.ReconstructionError('BUDGET', 'Dual atlas seed exceeds 262144 lattice points')
    scale = math.tau/min(definition['cell_size'])

    def terms(points):
        columns = [-projector.field(points)]
        for axis in range(3):
            columns.extend(((points[:, axis]-projector.minimum[axis])*scale,
                            (projector.maximum[axis]-points[:, axis])*scale))
        return np.stack(columns, axis=-1)

    densities = terms(grid.reshape(-1, 3)).min(axis=1).reshape(tuple(dimensions))
    inside = densities > 0
    edges = []
    cells = {}
    offsets = (
        ((0, -1, -1), (0, 0, -1), (0, 0, 0), (0, -1, 0)),
        ((-1, 0, -1), (-1, 0, 0), (0, 0, 0), (0, 0, -1)),
        ((-1, -1, 0), (0, -1, 0), (0, 0, 0), (-1, 0, 0)))
    for axis in range(3):
        a, b = [slice(None)]*3, [slice(None)]*3
        a[axis], b[axis] = slice(None, -1), slice(1, None)
        indices = np.argwhere(inside[tuple(a)] != inside[tuple(b)])
        if not len(indices):
            continue
        end = indices+np.eye(3, dtype=int)[axis]
        first, last = grid[tuple(indices.T)], grid[tuple(end.T)]
        positive = inside[tuple(indices.T)]
        lo, hi = np.zeros(len(indices)), np.ones(len(indices))
        for _ in range(27):
            mid = (lo+hi)/2
            p = first+(last-first)*mid[:, None]
            same = (terms(p).min(axis=1) > 0) == positive
            lo = np.where(same, mid, lo)
            hi = np.where(same, hi, mid)
        points = first+(last-first)*((lo+hi)/2)[:, None]
        supports = np.argmin(np.abs(terms(points)), axis=1)
        for index, point, support, forward in zip(indices, points, supports, positive):
            key = tuple(map(int, index))
            label = ('FIELD', 0.0) if support == 0 else ('PLANE', int(support)-1)
            normal = projector.normals([point], label)[0]
            cell_keys = [tuple(key[i]+delta[i] for i in range(3)) for delta in offsets[axis]]
            if any(any(c < 0 or c >= int(dimensions[i])-1 for i, c in enumerate(cell)) for cell in cell_keys):
                raise fit.ReconstructionError('SEED', 'A surface reached the exterior sampling layer')
            for cell in cell_keys:
                cells.setdefault(cell, []).append((point, normal, label))
            edges.append((cell_keys if forward else cell_keys[::-1], label))
    vertices, mapping = [], {}
    for i, (key, rows) in enumerate(sorted(cells.items())):
        if i % 64 == 0:
            budget.check()
        p = np.asarray([r[0] for r in rows])
        center = p.mean(axis=0)
        # A nearly planar QEF can move a vertex to a distant cell corner. After
        # offset projection this makes adjacent quads concave. Surface-net
        # centroids retain the cell order; support projection restores the field.
        solution = center
        lower = grid[key]
        solution = np.clip(solution, lower, lower+step)
        labels = {r[2] for r in rows}
        solution = projector.project([solution], labels)[0]
        mapping[key] = len(vertices)
        vertices.append(solution)
    faces = [[mapping[c] for c in row] for row, label in edges]
    labels = [label for row, label in edges]
    return np.asarray(vertices), faces, labels


def dual_material_seed(definition, projector, budget, resolution=12):
    mode = definition['material_mode']
    if mode == 'POSITIVE':
        original = projector.field
        original_gradient = projector.gradient
        projector.field = lambda p: -original(p)
        projector.gradient = lambda p: -original_gradient(p)
        try:
            points, faces, labels = _dual_negative(projector, definition, budget, resolution)
        finally:
            projector.field, projector.gradient = original, original_gradient
    else:
        points, faces, labels = _dual_negative(projector, definition, budget, resolution)
    if mode == 'FIELD_BAND':
        faces = [face for face, label in zip(faces, labels) if label[0] == 'FIELD']
        used = sorted({v for face in faces for v in face})
        mapping = {old: new for new, old in enumerate(used)}
        points = points[used]
        faces = [[mapping[v] for v in face] for face in faces]
        width = definition['band_width']
        quads = np.asarray(faces, dtype=int)
        lower, _, top = fit.project_atlas(points, quads, [('FIELD', -width)]*len(faces), projector)
        upper, _, _ = fit.project_atlas(points, quads, [('FIELD', width)]*len(faces), projector)
        count = len(points)
        points = np.concatenate((lower, upper))
        labels = [('FIELD', -width)]*len(faces)+[('FIELD', width)]*len(faces)
        output = [list(reversed(face)) for face in faces]+[[v+count for v in face] for face in faces]
        for edge, uses in top['uses'].items():
            if len(uses) != 1:
                continue
            f, s, a, b = uses[0]
            cap = None
            for axis in range(3):
                for side, bound in enumerate((projector.minimum[axis], projector.maximum[axis])):
                    if np.max(np.abs(points[[a, b], axis]-bound)) < projector.scale*1e-6:
                        cap = ('PLANE', axis*2+side)
            if cap is None:
                raise fit.ReconstructionError('SEED', 'Midfield boundary is not on a domain cap')
            output.append([b+count, a+count, a, b])
            labels.append(cap)
        faces = output
    mesh = bpy.data.meshes.new('.TPMS feature quad material atlas')
    mesh.from_pydata(points.tolist(), [], faces)
    mesh.update()
    mesh['tpms_quad_atlas'] = True
    return mesh, labels


classes = ()
