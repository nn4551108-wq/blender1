# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Independent audit of actual evaluated material geometry, never the old formula."""

import hashlib
import json
import math
import time
import uuid

import bpy
import numpy as np

from . import tpms_components as components, tpms_geometry as geometry, tpms_hosts as hosts


VERSION = 1
DEFAULTS = {'version': VERSION, 'require_single_material': False, 'seconds_budget': 180.0,
            'memory_budget_mb': 4096}


def options(values=None):
    result = {**DEFAULTS, **(values or {})}
    if (result.keys() != DEFAULTS.keys() or type(result['version']) is not int or
            result['version'] != VERSION or type(result['require_single_material']) is not bool):
        raise ValueError('最终材料核验设置无效')
    seconds, memory = result['seconds_budget'], result['memory_budget_mb']
    if (type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds <= 0 or
            type(memory) is not int or not 1 <= memory <= 32768):
        raise ValueError('最终材料核验预算无效')
    return result


def snapshot(context, obj, depsgraph=None):
    if obj is None or obj.type not in {'MESH', 'SURFACE'} or obj.mode != 'OBJECT':
        raise ValueError('对象模式选择实际材料网格或 NURBS 曲面')
    depsgraph = depsgraph if depsgraph is not None else context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph), depsgraph=depsgraph)
    # No proximity welding: it could close an intentional narrow channel.
    mesh.update()
    return mesh


def signature(context, obj, mesh=None, depsgraph=None):
    from . import tpms_manufacturing as manufacturing
    owned = mesh is None
    mesh = snapshot(context, obj, depsgraph) if owned else mesh
    try:
        upstream = manufacturing.status(context, obj) if 'tpms_manufacturing' in obj else 'NOT_BOUND'
        edges = np.empty(len(mesh.edges)*2, dtype=np.int32)
        mesh.edges.foreach_get('vertices', edges)
        record = {'mesh': components.mesh_signature(mesh), 'edges': hashlib.sha256(edges.tobytes()).hexdigest(),
                  'matrix': [list(row) for row in obj.matrix_world],
                  'units': manufacturing.unit_contract(context), 'upstream_status': upstream,
                  'manufacturing_record': obj.get('tpms_manufacturing'), 'type': obj.type}
        if 'tpms_implicit_source_id' in obj:
            from . import tpms_implicit
            record['implicit_source'] = {'state': tpms_implicit.final_status(context, obj),
                                         'snapshot': obj.get('tpms_implicit_snapshot'),
                                         'precision': obj.get('tpms_implicit_material_report')}
        return hashlib.sha256(components.encode(record).encode()).hexdigest()
    finally:
        if owned:
            bpy.data.meshes.remove(mesh)


def prepare(context, obj, settings=None):
    from . import tpms_manufacturing as manufacturing
    settings = options(settings)
    if obj is not None and 'tpms_implicit_source_id' in obj:
        from . import tpms_implicit
        if tpms_implicit.final_status(context, obj) != 'CURRENT':
            raise ValueError('隐式精算来源已过期；请重新精算后核验')
    mesh = snapshot(context, obj)
    try:
        if not obj.is_editable:
            raise ValueError('最终材料核验需要可编辑对象以保存记录')
        identity = obj.get('tpms_manufacturing_audit_id') or str(uuid.uuid4())
        prepared = {'kind': 'AUDIT', 'version': VERSION, 'source_name': obj.name, 'source_id': identity,
                    'source_signature': signature(context, obj, mesh), 'settings': settings,
                    'units': manufacturing.unit_contract(context),
                    'matrix_world': [list(row) for row in obj.matrix_world], 'source_type': obj.type,
                    'upstream_status': manufacturing.status(context, obj) if 'tpms_manufacturing' in obj else 'NOT_BOUND'}
        obj['tpms_manufacturing_audit_id'] = identity
        return mesh, prepared
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise


def compute(mesh, prepared):
    started = time.monotonic()
    settings = options(prepared['settings'])
    points, faces = geometry.mesh_arrays(mesh)
    errors, checks = [], {}
    report = None
    if not len(points) or not len(faces) or not np.isfinite(points).all():
        errors.append('EMPTY_OR_NONFINITE_GEOMETRY')
    else:
        used = np.unique(faces)
        used_edges = set(map(tuple, np.sort(np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]],
                                                          faces[:, [2, 0]])), axis=1)))
        loose_edges = sum(tuple(sorted(edge.vertices)) not in used_edges for edge in mesh.edges)
        checks.update(unused_vertices=int(len(points)-len(used)), loose_edges=int(loose_edges))
        if checks['unused_vertices'] or loose_edges:
            errors.append('LOOSE_GEOMETRY')
        report = geometry.diagnose_mesh(mesh)
        for key in ('boundary_edges', 'nonmanifold_edges', 'nonmanifold_vertices', 'degenerate_faces',
                    'duplicate_faces', 'orientation_conflicts', 'self_intersections'):
            if report[key]:
                errors.append(key.upper())
        if not report['closed_manifold'] or report['signed_volume'] <= 0:
            errors.append('NOT_POSITIVE_CLOSED_MATERIAL')
        positive = sum(row['signed_volume'] > 0 for row in report['components'] if row['signed_volume'] is not None)
        negative = sum(row['signed_volume'] < 0 for row in report['components'] if row['signed_volume'] is not None)
        checks.update(material_components=positive, cavity_shells=negative, nesting='NOT_RUN')
        if settings['require_single_material'] and positive != 1:
            errors.append('MULTIPLE_MATERIAL_COMPONENTS')
        if not errors:
            try:
                hosts.validate_host_nesting(mesh)
                checks['nesting'] = 'PASSED'
            except ValueError as exc:
                checks['nesting'] = 'FAILED'
                errors.append('INVALID_SHELL_NESTING: '+str(exc))
    mm = prepared['units']['mm_per_blender_unit']
    transform = np.asarray(prepared['matrix_world'])
    metric = transform[:3, :3]
    determinant = float(np.linalg.det(metric))
    if not np.isfinite(transform).all() or determinant <= 0:
        errors.append('NONFINITE_OR_REFLECTED_TRANSFORM')
    elapsed = time.monotonic()-started
    if elapsed > settings['seconds_budget']:
        raise ValueError('最终材料核验时间预算耗尽，旧报告保留')
    world = points@metric.T+transform[:3, 3] if len(points) and np.isfinite(points).all() else None
    return {'version': VERSION, 'state': 'FAILED' if errors else 'PASSED', 'errors': errors,
            'source_signature': prepared['source_signature'], 'source_id': prepared['source_id'],
            'source_type': prepared['source_type'], 'units': prepared['units'], 'settings': settings,
            'upstream_status': prepared['upstream_status'], 'checks': checks, 'diagnostics': report,
            'representation': 'ACTUAL_EVALUATED_MESH', 'proximity_welding': False,
            'world_bounds_mm': [(world.min(axis=0)*mm).tolist(), (world.max(axis=0)*mm).tolist()]
                if world is not None and np.isfinite(world).all() else None,
            'volume_mm3': report['signed_volume']*determinant*mm**3 if report is not None else None,
            'continuous_nurbs_certified': False, 'production_ready': False,
            'gates': {'final_mesh_topology': 'FAILED' if errors else 'PASSED', 'thickness': 'NOT_RUN',
                      'channels': 'NOT_RUN', 'controlled_tessellation': 'NOT_RUN', 'process': 'NOT_RUN',
                      'export_roundtrip': 'NOT_RUN', 'physical_validation': 'NOT_RUN'}, 'seconds': elapsed}


def target(context, prepared):
    objects = [obj for obj in bpy.data.objects if obj.get('tpms_manufacturing_audit_id') == prepared['source_id']]
    if len(objects) != 1 or signature(context, objects[0]) != prepared['source_signature']:
        raise ValueError('最终材料或单位已变更/删除，旧代次核验不能发布')
    return objects[0]


def publish(context, prepared, report):
    obj = target(context, prepared)
    if report['source_signature'] != prepared['source_signature']:
        raise ValueError('最终材料报告与暂存几何不匹配')
    encoded = components.encode(report)
    obj['tpms_manufacturing_audit'] = encoded
    obj['tpms_manufacturing_audit_status'] = report['state']
    return obj


def inspect(context, obj, settings=None):
    mesh, prepared = prepare(context, obj, settings)
    try:
        report = compute(mesh, prepared)
        publish(context, prepared, report)
        return report
    finally:
        bpy.data.meshes.remove(mesh)


def status(context, obj, depsgraph=None):
    try:
        report = json.loads(obj['tpms_manufacturing_audit'])
        if type(report['version']) is not int or report['version'] != VERSION:
            return 'UNSUPPORTED_VERSION'
        return report['state'] if signature(context, obj, depsgraph=depsgraph) == report['source_signature'] else 'STALE'
    except (ValueError, RuntimeError, KeyError, TypeError, ReferenceError):
        return 'SOURCE_MISSING_OR_INVALID'
