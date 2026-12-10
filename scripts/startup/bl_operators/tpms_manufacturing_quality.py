# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Bounded global refinement and independent, sampled inter-mesh convergence."""

import math
import time

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from . import tpms_geometry as geometry


def preflight(definition, settings, mm):
    """Keep native limits; the memory figure is an estimate, not a guarantee."""
    maximum = settings['samples_per_cell']
    needed = math.ceil(3*max(definition['cell_size'])/definition['wall_thickness']-1e-9)
    if settings['precision_mode'] == 'ADAPTIVE':
        levels = sorted({maximum//4, maximum//2, maximum})
        levels = [level for level in levels if level >= max(8, needed)]
        if len(levels) < 2:
            raise ValueError('自适应需要至少两级有效采样；当前分段上限不足，不能验证收敛')
    else:
        levels = [maximum]
    stages = []
    for level in levels:
        step = np.asarray(definition['cell_size'])/level
        half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
        margin = max(definition['wall_thickness']*2, max(step)*6)
        # Both the final material and extended source labyrinth have native grids.
        grids = [math.prod(math.ceil(2*v/h)+5 for v, h in zip(bounds, step))
                 for bounds in (half, half+margin)]
        estimate = 128*1024**2+sum(grids)*64
        if max(grids) > geometry.MAX_GRID_POINTS:
            raise ValueError(f'制造预估体格点 {max(grids):,} 超过原生预算；目标未降低')
        if estimate > settings['memory_budget_mb']*1024**2:
            raise ValueError('制造预估内存超过预算；请减少单胞或调整明确的预算')
        stages.append({'samples_per_cell': level, 'maximum_voxel_mm': float(max(step)*mm),
                       'grid_points_upper_estimate': max(grids), 'memory_estimate_bytes': estimate})
    return stages


def topology_key(report):
    return sorted((row['closed'], row['euler'], row['genus'], row['signed_volume'] > 0)
                  for row in report['components'])


def surface_samples(mesh, count):
    """Deterministic area-distributed seeds, independent of lattice vertices."""
    points, faces = geometry.mesh_arrays(mesh)
    triangles = points[faces]
    normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    areas = np.linalg.norm(normals, axis=1)
    cumulative = np.cumsum(areas)
    if not len(cumulative) or cumulative[-1] <= 0:
        raise ValueError('独立收敛采样没有有效三角面')
    ids = np.arange(count, dtype=float)+.379049
    indices = np.searchsorted(cumulative, ids/count*cumulative[-1])
    u, v = np.sqrt((ids*.754877666)%1), (ids*.569840291)%1
    weights = np.column_stack((1-u, u*(1-v), u*v))
    seeds = np.einsum('ij,ijk->ik', weights, triangles[indices])
    normal = normals[indices]/areas[indices, None]
    # Extreme vertices supplement area seeds for positional checks only.
    extrema = np.unique(np.concatenate((points.argmin(axis=0), points.argmax(axis=0))))
    return points, faces, seeds, normal, points[extrema]


def compare(first, second, definition, mm, count, previous_level):
    half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
    # Both meshes carry voxelized cap transitions. Use the coarser grid so
    # a coarse cap cannot masquerade as an interior normal on the finer grid.
    margin = max(definition['cell_size'])/min(previous_level, definition['samples_per_cell'])*2
    data = [surface_samples(mesh, count) for mesh in (first, second)]
    trees = [BVHTree.FromPolygons(item[0].tolist(), item[1].tolist(), all_triangles=True) for item in data]
    position, angle, normal_samples = 0.0, 0.0, 0
    for index in (0, 1):
        item, tree = data[index], trees[1-index]
        for point, normal in zip(item[2], item[3]):
            nearest, other_normal, _face, distance = tree.find_nearest(Vector(point))
            if nearest is None:
                raise ValueError('独立收敛距离查询失败')
            position = max(position, distance*mm)
            # Crease/cap corner nearest points have ambiguous normals. Their
            # positions remain checked; normal scope is explicitly interior only.
            if np.all(np.abs(point) < half-margin) and np.all(np.abs(nearest) < half-margin):
                angle = max(angle, math.degrees(math.acos(float(np.clip(normal@np.asarray(other_normal), -1, 1)))))
                normal_samples += 1
        for point in item[4]:
            nearest, _normal, _face, distance = tree.find_nearest(Vector(point))
            if nearest is None:
                raise ValueError('独立边界位置查询失败')
            position = max(position, distance*mm)
    return {'method': 'BIDIRECTIONAL_AREA_SAMPLES_BVH', 'position_error_estimate_mm': position,
            'interior_normal_error_estimate_degrees': angle, 'normal_samples': normal_samples,
            'area_samples_per_direction': count, 'cap_normal_scope': 'NOT_CHECKED',
            'cap_normal_exclusion_mm': margin*mm,
            'continuous_error_certified': False, 'global_minimum_certified': False}


def refine(prepared, build):
    settings, definition = prepared['settings'], prepared['definition']
    mm = prepared['units']['mm_per_blender_unit']
    stages = preflight(definition, settings, mm)
    started = time.monotonic()
    previous, current = None, None
    previous_report, previous_level = None, None
    attempts = []
    try:
        for stage in stages:
            if time.monotonic()-started >= settings['seconds_budget']:
                raise ValueError('制造累计时间预算耗尽，原结果保留')
            level = stage['samples_per_cell']
            print('TPMS_MANUFACTURING_REFINEMENT_BEGIN '+str(level), flush=True)
            candidate = {**definition, 'samples_per_cell': level}
            try:
                current, report = build({**prepared, 'definition': candidate})
            except ValueError as exc:
                attempts.append({**stage, 'state': 'FAILED', 'error': str(exc)})
                if settings['precision_mode'] != 'ADAPTIVE':
                    raise
                if previous is not None:
                    bpy.data.meshes.remove(previous)
                    previous = previous_report = None
                continue
            attempt = {**stage, 'state': 'MEASURED', 'volume_mm3': report['manufacturing']['volume_mm3'],
                       'thickness_max_error_mm': report['manufacturing']['thickness']['max_absolute_error']}
            converged = settings['precision_mode'] == 'FIXED'
            if previous is not None:
                measured = compare(previous, current, candidate, mm, settings['convergence_samples'],
                                   previous_level)
                volume_delta = abs(report['signed_volume']-previous_report['signed_volume'])/max(
                    abs(report['signed_volume']), 1e-30)*100
                stable_topology = topology_key(report) == topology_key(previous_report)
                converged = (stable_topology and measured['normal_samples'] >= 16 and
                             measured['position_error_estimate_mm'] <= settings['position_tolerance_mm'] and
                             measured['interior_normal_error_estimate_degrees'] <= settings['normal_tolerance_degrees'] and
                             volume_delta <= settings['volume_tolerance_percent'])
                attempt.update(comparison=measured, volume_delta_percent=volume_delta,
                               topology_stable=stable_topology)
            attempts.append(attempt)
            if time.monotonic()-started >= settings['seconds_budget']:
                raise ValueError('制造累计时间预算耗尽，原结果保留')
            if converged:
                report['manufacturing']['sampling'] = {
                    'mode': settings['precision_mode'], 'state': 'PASSED' if previous is not None else 'NOT_RUN',
                    'evaluated_samples_per_cell': level, 'requested_maximum': settings['samples_per_cell'],
                    'attempts': attempts, 'local_refinement': 'NOT_RUN', 'chunking': 'NOT_RUN',
                    'continuous_error_certified': False}
                report['manufacturing']['gates']['sampled_mesh_convergence'] = (
                    'PASSED' if previous is not None else 'NOT_RUN')
                report['manufacturing']['evaluated_definition'] = candidate
                report['manufacturing']['seconds'] = time.monotonic()-started
                owned, current = current, None
                return owned, report
            if previous is not None:
                bpy.data.meshes.remove(previous)
            previous, current, previous_report, previous_level = current, None, report, level
        last = attempts[-1]
        comparison = last.get('comparison')
        if comparison is not None:
            detail = (f"位置 {comparison['position_error_estimate_mm']:.6g}/"
                      f"{settings['position_tolerance_mm']:g} mm，内部法向 "
                      f"{comparison['interior_normal_error_estimate_degrees']:.6g}/"
                      f"{settings['normal_tolerance_degrees']:g}°，体积变化 "
                      f"{last['volume_delta_percent']:.6g}/{settings['volume_tolerance_percent']:g}%，"
                      f"拓扑{'稳定' if last['topology_stable'] else '改变'}，"
                      f"内部法向样本 {comparison['normal_samples']}")
        else:
            detail = last.get('error', '有效相邻级别不足')
        raise ValueError(f'制造自适应未收敛（{last["samples_per_cell"]} 分段）：{detail}；原结果保留')
    finally:
        for mesh in (previous, current):
            if mesh is not None and mesh.users == 0:
                bpy.data.meshes.remove(mesh)
