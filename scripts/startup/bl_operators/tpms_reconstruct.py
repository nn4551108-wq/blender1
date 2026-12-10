# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Route B: audited mesh/field to an editable, sewn native patch network."""

import hashlib
import json
import math
import os
import time
import uuid

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Operator, Panel

from . import tpms, tpms_components as components
from . import tpms_geometry as geo, tpms_hosts as hosts, tpms_patchfit as fit


VERSION = 1
DEFAULTS = {'version': VERSION, 'position_tolerance': .02, 'source_tolerance': .08,
            'normal_tolerance_degrees': 12.0, 'seam_tolerance': 1e-5,
            'continuity': 'G1', 'g1_tolerance_degrees': 5.0, 'g2_tolerance': .1,
            'patch_budget': 4096, 'control_budget': 147456, 'seconds_budget': 120.0,
            'seed_faces': 384, 'refinement_rounds': 2, 'periodic': False}


def options(values=None):
    result = {**DEFAULTS, **(values or {})}
    if result.keys() != DEFAULTS.keys() or result['version'] != VERSION:
        raise fit.ReconstructionError('OPTIONS', 'Unsupported reconstruction settings')
    for key in ('position_tolerance', 'source_tolerance', 'normal_tolerance_degrees',
                'seam_tolerance', 'g1_tolerance_degrees', 'g2_tolerance', 'seconds_budget'):
        value = result[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise fit.ReconstructionError('OPTIONS', f'{key} must be finite and positive')
    for key, lower, upper in (('patch_budget', 1, 65536), ('control_budget', 36, 2359296),
                               ('seed_faces', 4, 100000), ('refinement_rounds', 0, 5)):
        value = result[key]
        if type(value) is not int or not lower <= value <= upper:
            raise fit.ReconstructionError('OPTIONS', f'{key} outside supported budget')
    if result['continuity'] not in {'G0', 'G1', 'G2'} or type(result['periodic']) is not bool:
        raise fit.ReconstructionError('OPTIONS', 'Invalid continuity or periodic setting')
    return result


def arrays(mesh):
    points = np.zeros((len(mesh.vertices), 3))
    mesh.vertices.foreach_get('co', points.ravel())
    return points, [list(p.vertices) for p in mesh.polygons]


def snapshot(context, source):
    """Evaluate a mesh without proximity-welding distinct narrow channels."""
    depsgraph = context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(source.evaluated_get(depsgraph), depsgraph=depsgraph)
    mesh.update()
    return mesh


def audit(mesh, budget):
    budget.check()
    points, faces = arrays(mesh)
    if not len(points) or not faces or not np.isfinite(points).all():
        raise fit.ReconstructionError('AUDIT', 'Empty or nonfinite source')
    top = fit.topology(points, faces)
    report = geo.diagnose_mesh(mesh)
    for key in ('nonmanifold_edges', 'nonmanifold_vertices', 'degenerate_faces',
                'duplicate_faces', 'orientation_conflicts', 'self_intersections'):
        if report.get(key):
            raise fit.ReconstructionError('AUDIT', f'Source has {key}: {report[key]}', report)
    budget.check()
    return points, faces, top, report


def labels_for(projector, points, faces, definition):
    if definition is None or not projector.field:
        if projector.triangle_groups is None:
            return [('MESH', 0)]*len(faces)
        rows = projector.nearest([points[face].mean(axis=0) for face in faces])
        return [('MESH', int(projector.triangle_groups[row[2]])) for row in rows]
    mode = definition['material_mode']
    levels = ([0.0] if mode in {'MIDSURFACE', 'NEGATIVE', 'POSITIVE'} else
              [-definition['band_width'], definition['band_width']])
    result = []
    for face in faces:
        polygon = points[face]
        center = polygon.mean(axis=0)[None, :]
        value = float(projector.field(center)[0])
        magnitude = max(float(np.linalg.norm(projector.gradient(center))), 1e-12)
        level = min(levels, key=lambda level: abs(value-level))
        label, distance = ('FIELD', level), abs(value-level)/magnitude
        if mode != 'MIDSURFACE':
            for axis in range(3):
                for side, bound in enumerate((projector.minimum[axis], projector.maximum[axis])):
                    candidate = float(np.mean(np.abs(polygon[:, axis]-bound)))
                    if candidate < distance:
                        label, distance = ('PLANE', axis*2+side), candidate
        result.append(label)
    return result


def seed_mesh(context, mesh, target, preserve_boundary, labels=None):
    """Decimation is only a seed proposal. Its topology and final errors are audited."""
    if len(mesh.polygons) <= target or preserve_boundary:
        return mesh.copy()
    obj = bpy.data.objects.new('.TPMS reconstruction seed', mesh.copy())
    context.scene.collection.objects.link(obj)
    try:
        if labels:
            points, faces = arrays(obj.data)
            top = fit.topology(points, faces)
            locked = set()
            for edge, uses in top['uses'].items():
                if len({labels[row[0]] for row in uses}) > 1:
                    locked.update(edge)
            group = None
            if locked:
                group = obj.vertex_groups.new(name='TPMS movable seed vertices')
                movable = [i for i in range(len(points)) if i not in locked]
                if movable:
                    group.add(movable, 1.0, 'REPLACE')
            mapping = list(dict.fromkeys(labels))
            support = obj.data.attributes.new('tpms_support', 'INT', 'FACE')
            support.data.foreach_set('value', [mapping.index(label) for label in labels])
        decimate = obj.modifiers.new('Atlas seed', 'DECIMATE')
        decimate.ratio = max(.001, target/len(mesh.polygons))
        decimate.use_collapse_triangulate = True
        if labels and group:
            decimate.vertex_group = group.name
            decimate.vertex_group_factor = 1.0
        depsgraph = context.evaluated_depsgraph_get()
        result = bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph), depsgraph=depsgraph)
    finally:
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(data)
    return result


def quad_seed(context, mesh, target):
    """A native QuadriFlow proposal for ill-conditioned edited/host charts."""
    obj = bpy.data.objects.new('.TPMS quad reparameterization', mesh.copy())
    context.scene.collection.objects.link(obj)
    active, selected = context.view_layer.objects.active, list(context.selected_objects)
    try:
        for item in selected:
            item.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
        status = bpy.ops.object.quadriflow_remesh(use_mesh_symmetry=False, use_preserve_sharp=True,
            use_preserve_boundary=True, target_faces=max(64, target), seed=0)
        if status != {'FINISHED'}:
            raise fit.ReconstructionError('PARAMETERIZE', 'Native quad reparameterization failed')
        result = obj.data.copy()
        result['tpms_quad_atlas'] = all(len(p.vertices) == 4 for p in result.polygons)
        return result
    finally:
        data = obj.data
        bpy.data.objects.remove(obj, do_unlink=True)
        if not data.users:
            bpy.data.meshes.remove(data)
        context.view_layer.objects.active = active
        for item in selected:
            item.select_set(True)


def seed_condition(points, faces):
    triangles = np.asarray([[face[0], face[k], face[k+1]]
                            for face in faces for k in range(1, len(face)-1)])
    tri = points[triangles]
    square = np.sum((np.roll(tri, -1, axis=1)-tri)**2, axis=(1, 2))
    quality = 2*math.sqrt(3)*np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)
    poor = int(np.count_nonzero(quality/np.maximum(square, 1e-30) < .05))
    return {'skinny_triangles': poor, 'triangles': len(triangles),
            'reparameterize': poor > max(8, .01*len(triangles))}


def _projector(mesh, definition):
    points, triangles = geo.mesh_arrays(mesh)
    continuous = (definition is not None and definition['mapping_mode'] == 'NONE' and
                  definition['host_mode'] == 'NONE' and definition['material_mode'] != 'DISTANCE_BAND' and
                  not any(definition['band_gradient']))
    field = None
    if continuous:
        parameters = tpms.math_vis.resolve_parameters(definition['parameters'])
        expression = tpms.math_vis.compile_expression(definition['expression'], {'x', 'y', 'z'} | parameters.keys())
        sizes = np.asarray(definition['cell_size'])
        phase = np.asarray(definition['phase'])
        extent = sizes*np.asarray(definition['cell_count'])

        def field(p):
            q, _ = geo.mapped_coordinates(definition, p)
            q = q*(math.tau/sizes)+phase
            with np.errstate(all='ignore'):
                values = geo.array_expression(expression, {**parameters, **dict(zip('xyz', q.T))})
            values = np.broadcast_to(values, (len(p),)).copy()
            values -= definition['level']+(p/extent)@np.asarray(definition['level_gradient'])
            if not np.isfinite(values).all():
                raise fit.ReconstructionError('FIELD', 'Undefined continuous reference')
            return values
    h = min(definition['cell_size'])*1e-5 if continuous else None
    gradient = (lambda p: np.column_stack([(field(p+np.eye(3)[i]*h)-field(p-np.eye(3)[i]*h))/(2*h)
                                          for i in range(3)])) if continuous else None
    projector = fit.Projector(points, triangles, field, gradient)
    if continuous:
        projector.minimum = -extent/2
        projector.maximum = extent/2
    else:
        # Preserve actual sharp features of edited/host meshes as named supports.
        adjacency = {}
        for index, tri in enumerate(triangles):
            for i, a in enumerate(tri):
                key = tuple(sorted((int(a), int(tri[(i+1) % 3]))))
                adjacency.setdefault(key, []).append(index)
        links = {i: set() for i in range(len(triangles))}
        for rows in adjacency.values():
            if (len(rows) == 2 and
                    np.dot(projector.face_normals[rows[0]], projector.face_normals[rows[1]]) > math.cos(math.pi/4)):
                links[rows[0]].add(rows[1])
                links[rows[1]].add(rows[0])
        groups = np.full(len(triangles), -1, dtype=int)
        group = 0
        for first in range(len(triangles)):
            if groups[first] >= 0:
                continue
            stack = [first]
            while stack:
                i = stack.pop()
                if groups[i] >= 0:
                    continue
                groups[i] = group
                stack.extend(links[i])
            group += 1
        projector.set_mesh_groups(groups.tolist())
    return projector


def _periodic_report(points, quads, nets, top, projector, definition, opts):
    if not opts['periodic']:
        return {'requested': False, 'pairs': [], 'validated': False}
    if definition is None or definition['preset'] == 'CUSTOM' or definition['mapping_mode'] != 'NONE' or \
            any(definition[k] != [0.0]*3 for k in ('level_gradient', 'band_gradient', 'thickness_gradient')):
        raise fit.ReconstructionError('PERIODIC', 'Periodicity requires an unmapped, homogeneous known TPMS preset')
    tol = opts['seam_tolerance']
    pairs, maximum, maximum_angle, maximum_curvature = [], 0.0, 0.0, 0.0
    boundary = [rows[0] for rows in top['uses'].values() if len(rows) == 1]
    for axis in range(3):
        sides = [[], []]
        for row in boundary:
            f, s, a, b = row
            for side, value in enumerate((projector.minimum[axis], projector.maximum[axis])):
                if np.max(np.abs(points[[a, b], axis]-value)) <= tol:
                    sides[side].append(row)
        remaining = list(sides[1])
        for fa, sa, a, b in sides[0]:
            pa, au, av = fit.evaluate(nets[fa], fit.side_uv(sa, np.linspace(0, 1, 23)))
            pa[:, axis] += projector.maximum[axis]-projector.minimum[axis]
            best = None
            for row in remaining:
                fb, sb, c, d = row
                pb, _, _ = fit.evaluate(nets[fb], fit.side_uv(sb, np.linspace(0, 1, 23)))
                direct = float(np.linalg.norm(pa-pb, axis=1).max())
                reverse = float(np.linalg.norm(pa-pb[::-1], axis=1).max())
                candidate = (min(direct, reverse), row, reverse < direct)
                if best is None or candidate[0] < best[0]:
                    best = candidate
            if best is None or best[0] > tol:
                raise fit.ReconstructionError('PERIODIC', 'Cut boundary correspondence is not within tolerance')
            maximum = max(maximum, best[0])
            fb, sb = best[1][:2]
            st = np.linspace(0, 1, 23)
            _, bu, bv = fit.evaluate(nets[fb], fit.side_uv(sb, st[::-1] if best[2] else st))
            dot = np.einsum('ij,ij->i', fit.unit(np.cross(au, av)), fit.unit(np.cross(bu, bv)))
            angle = float(np.degrees(np.arccos(np.clip(dot, -1, 1))).max())
            maximum_angle = max(maximum_angle, angle)
            if opts['continuity'] != 'G0' and angle > opts['g1_tolerance_degrees']:
                raise fit.ReconstructionError('PERIODIC', 'Translated cut tangent planes exceed the G1 target')
            if opts['continuity'] == 'G2':
                a = fit.shape_operator(nets[fa], fit.side_uv(sa, st))
                b = fit.shape_operator(nets[fb], fit.side_uv(sb, st[::-1] if best[2] else st))
                jump = float(np.linalg.norm(a-b, axis=(1, 2)).max())
                maximum_curvature = max(maximum_curvature, jump)
                if jump > opts['g2_tolerance']:
                    raise fit.ReconstructionError('PERIODIC', 'Translated cut curvature exceeds the G2 target',
                                                  {'g2_satisfied': False, 'curvature_jump': jump})
            remaining.remove(best[1])
            pairs.append({'axis': axis, 'a': [fa, sa], 'b': list(best[1][:2]), 'reversed': best[2]})
        if remaining:
            raise fit.ReconstructionError('PERIODIC', 'Unmatched periodic boundary segments')
    if not pairs:
        raise fit.ReconstructionError('PERIODIC', 'No periodic cuts were found')
    return {'requested': True, 'pairs': pairs, 'maximum_position_gap': maximum, 'validated': True,
            'maximum_normal_angle_degrees': maximum_angle,
            'g1_validated': maximum_angle <= opts['g1_tolerance_degrees'],
            'maximum_curvature_jump': maximum_curvature if opts['continuity'] == 'G2' else None,
            'g2_validated': True if opts['continuity'] == 'G2' else None,
            'physical_seams_sewn': False, 'meaning': 'TRANSLATED_CUT_CORRESPONDENCE'}


def _wall_report(projector, definition, points, faces, nets, labels):
    if not projector.field or definition['material_mode'] != 'FIELD_BAND':
        return {'applicable': False, 'global_minimum_certified': False}
    selected = [i for i, label in enumerate(labels) if label[0] == 'FIELD']
    selected = selected[::max(1, len(selected)//96)][:96]
    centers = np.asarray([fit.evaluate(nets[i], [[.371, .619]])[0][0] for i in selected])
    seeds = projector.project(centers, [('FIELD', 0.0)])
    normals = projector.normals(seeds, ('FIELD', 0.0))
    bvh = fit.BVHTree.FromPolygons(points, faces, all_triangles=True)
    measured, deviations = [], []
    for seed, normal in zip(seeds, normals):
        if np.min(np.r_[seed-projector.minimum, projector.maximum-seed]) < projector.scale*.08:
            continue
        widths = []
        for tree in (bvh, projector.bvh):
            a = tree.ray_cast(fit.Vector(seed), fit.Vector(normal), projector.scale)
            b = tree.ray_cast(fit.Vector(seed), fit.Vector(-normal), projector.scale)
            if a[0] is not None and b[0] is not None and min(a[3], b[3]) > projector.scale*1e-7:
                widths.append(a[3]+b[3])
        if len(widths) == 2:
            measured.append(widths[0])
            deviations.append(abs(widths[0]-widths[1]))
    return {'applicable': True, 'samples': len(measured),
            'min_sampled_thickness': min(measured, default=None),
            'max_source_thickness_deviation': max(deviations, default=None),
            'method': 'INDEPENDENT_MIDFIELD_BIDIRECTIONAL_RAYS',
            'length_units': 'COMPONENT_LOCAL', 'field_band_is_length': False,
            'global_minimum_certified': False}


def compute(context, source, settings=None, cancelled=None):
    """Produce owned control data. This function never mutates the source/output."""
    opts = options(settings)
    budget = fit.Budget(opts['patch_budget'], opts['control_budget'], opts['seconds_budget'], cancelled)
    if source is None or source.type != 'MESH' or source.mode != 'OBJECT':
        raise fit.ReconstructionError('SOURCE', 'Select a mesh or TPMS component in Object mode')
    definition = tpms.read_definition(source) if tpms._is_component(source) else None
    if definition:
        current = components.source_signature(source, definition)
        if source.get('tpms_source_signature') and source['tpms_source_signature'] != current:
            raise fit.ReconstructionError('SOURCE', 'Component is stale; rebuild Route A before reconstructing')
    mesh = snapshot(context, source)
    seed, support = None, None
    try:
        points, faces, source_top, source_report = audit(mesh, budget)
        source_hash = components.mesh_signature(mesh)
        projector = _projector(mesh, definition)
        support_labels = None
        if projector.field and definition['material_mode'] != 'MIDSURFACE':
            from . import tpms_reconstruct_seed
            support, support_labels = tpms_reconstruct_seed.dual_material_seed(definition, projector, budget)
        else:
            support = mesh.copy()
        support_points, support_faces = arrays(support)
        if fit.signature(fit.topology(support_points, support_faces)) != fit.signature(source_top):
            raise fit.ReconstructionError('SOURCE', 'Support projection changed a component, handle or boundary')
        source_labels = support_labels or labels_for(projector, support_points, support_faces, definition)
        condition = seed_condition(support_points, support_faces)
        nonplanar_mesh = (not projector.field and any(
            np.min(projector.face_normals[projector.triangle_groups == group]@
                   projector.face_normals[np.flatnonzero(projector.triangle_groups == group)[0]]) < .999
            for group in projector.group_trees))
        reparameterized = (not projector.field and not opts['periodic'] and
                           (condition['reparameterize'] or
                            (nonplanar_mesh and len(support_faces) > opts['seed_faces'])))
        if reparameterized:
            seed = quad_seed(context, support, opts['seed_faces'])
        else:
            seed = support.copy() if support.get('tpms_quad_atlas') else seed_mesh(
                context, support, opts['seed_faces'], opts['periodic'], source_labels)
        seed_points, seed_faces = arrays(seed)
        try:
            seed_top = fit.topology(seed_points, seed_faces)
            if fit.signature(seed_top) != fit.signature(source_top):
                raise fit.ReconstructionError('SEED', 'Seed topology differs')
        except fit.ReconstructionError:
            bpy.data.meshes.remove(seed)
            seed = support.copy()
            seed_points, seed_faces = support_points, support_faces
        attribute = seed.attributes.get('tpms_support')
        if attribute:
            mapping = list(dict.fromkeys(source_labels))
            labels = [mapping[item.value] for item in attribute.data]
        else:
            labels = source_labels if len(seed_faces) == len(support_faces) else labels_for(
                projector, seed_points, seed_faces, definition)
        if seed.get('tpms_quad_atlas'):
            nodes, quads = seed_points, np.asarray(seed_faces, dtype=int)
        else:
            nodes, quads, labels = fit.quadrangulate(seed_points, seed_faces, labels)
        attempts = []
        for refinement in range(opts['refinement_rounds']+1):
            budget.check(len(quads))
            if fit.signature(fit.topology(nodes, quads)) != fit.signature(source_top):
                raise fit.ReconstructionError('ATLAS', 'Atlas changed source topology')
            nets, nodes, top = fit.fit_atlas(nodes, quads, labels, projector, budget)
            stored_nets = nets.astype(np.float32).astype(float)
            control_rounding = float(np.linalg.norm(stored_nets-nets, axis=-1).max())
            nets = stored_nets
            quality, tess_points, tess_faces = fit.validate(
                nets, quads, labels, projector, budget, opts['continuity'], opts['g2_tolerance'])
            satisfied = (quality['position_error'] <= opts['position_tolerance'] and
                         quality['mesh_distance_error'] <= opts['source_tolerance'] and
                         quality['normal_error_degrees'] <= opts['normal_tolerance_degrees'] and
                         quality['folded_patches'] == 0 and quality['g0_gap'] <= opts['seam_tolerance'] and
                         (opts['continuity'] == 'G0' or quality['g1_angle_degrees'] <= opts['g1_tolerance_degrees']) and
                         (opts['continuity'] != 'G2' or quality['g2_satisfied']))
            attempts.append({'refinement': refinement, 'patches': len(nets), 'satisfied': bool(satisfied),
                             **{k: v for k, v in quality.items() if not k.startswith('per_patch')}})
            budget.report = {'attempts': attempts}
            if satisfied:
                break
            if refinement == opts['refinement_rounds']:
                raise fit.ReconstructionError('FIT', 'Position/normal/fold/continuity target not met',
                                              {'attempts': attempts, 'quality': quality})
            if not projector.field and quality['folded_patches'] and not reparameterized:
                proposal = quad_seed(context, support, opts['seed_faces'])
                bpy.data.meshes.remove(seed)
                seed = proposal
                seed_points, seed_faces = arrays(seed)
                if fit.signature(fit.topology(seed_points, seed_faces)) != fit.signature(source_top):
                    raise fit.ReconstructionError('PARAMETERIZE', 'Quad proposal changed source topology')
                labels = labels_for(projector, seed_points, seed_faces, definition)
                if seed.get('tpms_quad_atlas'):
                    nodes, quads = seed_points, np.asarray(seed_faces, dtype=int)
                else:
                    nodes, quads, labels = fit.quadrangulate(seed_points, seed_faces, labels)
                reparameterized = True
                continue
            nodes, quads, labels = fit.refine(nodes, quads, labels)
        periodic = _periodic_report(nodes, quads, nets, top, projector, definition, opts)
        tess = bpy.data.meshes.new('.TPMS reconstruction validation')
        try:
            tess.from_pydata(tess_points, [], tess_faces)
            tess.update()
            validated = geo.diagnose_mesh(tess)
            if fit.signature(fit.topology(np.asarray(tess_points), tess_faces)) != fit.signature(source_top):
                raise fit.ReconstructionError('VERIFY', 'Fitted tessellation changed topology')
            for key in ('nonmanifold_edges', 'nonmanifold_vertices', 'degenerate_faces',
                        'duplicate_faces', 'orientation_conflicts', 'self_intersections'):
                if validated.get(key):
                    raise fit.ReconstructionError('VERIFY', f'Fitted surface has {key}', validated)
            # Reverse distance uses source samples independently of the fitting grid.
            reverse_bvh = fit.BVHTree.FromPolygons(tess_points, tess_faces, all_triangles=True)
            source_samples = points[::max(1, len(points)//2048)]
            reverse_error = max(reverse_bvh.find_nearest(fit.Vector(p))[3] for p in source_samples)
            if reverse_error > opts['source_tolerance']:
                raise fit.ReconstructionError('VERIFY', f'Reverse source distance {reverse_error:g} exceeds budget')
        finally:
            bpy.data.meshes.remove(tess)
        reference_error = 0.0
        if projector.field:
            source_labels = labels_for(projector, points, faces, definition)
            for face, label in zip(faces, source_labels):
                p = points[face].mean(axis=0)[None, :]
                reference_error = max(reference_error, float(np.linalg.norm(p-projector.project(p, [label]))))
        report = {'version': VERSION, 'representation': 'NURBS_PATCH_NETWORK', 'satisfied': True,
                  'source_signature': source_hash, 'source_topology': fit.signature(source_top),
                  'output_topology': fit.signature(top), 'source_audit': source_report,
                  'source_sampling_error_estimate': reference_error if projector.field else None,
                  'source_error_method': 'TRIANGLE_CENTROID_TO_CONTINUOUS_FIELD' if projector.field else 'MESH_IS_REFERENCE',
                  'normal_reference': 'FIELD_GRADIENT' if projector.field else 'FEATURE_CONSTRAINED_MLS_GRADIENT',
                  'mesh_reference': None if projector.field else projector.mesh_reference_report(),
                  'reverse_mesh_error_estimate': float(reverse_error), 'independent_tessellation': validated,
                  'patches': len(nets), 'control_points': int(nets.size//3), 'degree': 5,
                  'control_storage': 'FLOAT32_VALIDATED', 'maximum_control_rounding': control_rounding,
                  'parameterization': 'ORIENTED_CONFORMING_QUAD_ATLAS', 'quality': quality,
                  'atlas_signature': hashlib.sha256(quads.astype('<i8').tobytes()+
                       components.encode(labels).encode()).hexdigest(),
                  'thickness': _wall_report(projector, definition, tess_points, tess_faces, nets, labels),
                  'seed_method': 'FEATURE_CONSTRAINED_DUAL_ATLAS' if support_labels else 'AUDITED_MESH_DECIMATION',
                  'native_quad_reparameterization': reparameterized,
                  'seed_condition': condition,
                  'periodic': periodic, 'attempts': attempts,
                  'source_definition': definition, 'settings': opts,
                  'source_matrix_world': [list(row) for row in source.matrix_world],
                  'seconds': time.monotonic()-budget.start, 'global_injectivity_certified': False,
                  'physical_minimum_thickness_certified': False}
        budget.check(len(nets))
        return {'nets': nets, 'nodes': nodes, 'quads': quads, 'labels': labels, 'report': report,
                'source_hash': source_hash, 'settings': opts}
    finally:
        if seed:
            bpy.data.meshes.remove(seed)
        if support:
            bpy.data.meshes.remove(support)
        bpy.data.meshes.remove(mesh)


def _control_object(context, result):
    data = bpy.data.meshes.new('.TPMS NURBS control archive')
    data.from_pydata(result['nets'].reshape(-1, 3).tolist(), [], [])
    data.update()
    attribute = data.attributes.new('tpms_corner', 'INT', 'POINT')
    values = np.zeros(len(data.vertices), dtype=np.int32)
    for i, quad in enumerate(result['quads']):
        values[i*36:i*36+4] = quad
    attribute.data.foreach_set('value', values)
    data['tpms_patch_order'] = 6
    data['tpms_patch_archive_version'] = VERSION
    archive = bpy.data.objects.new('.TPMS NURBS replay source', data)
    context.scene.collection.objects.link(archive)
    archive.hide_render = True
    archive.hide_set(True)
    archive['tpms_control_archive'] = True
    archive['tpms_archive_signature'] = components.mesh_signature(data)
    return archive


def _remove(obj):
    data = obj.data
    bpy.data.objects.remove(obj, do_unlink=True)
    if data and not data.users:
        (bpy.data.curves if isinstance(data, bpy.types.Curve) else bpy.data.meshes).remove(data)


def native_report(data):
    return {'kind': data.sheet_kind, 'faces': len(data.sheet_faces),
            'coedges': len(data.sheet_edges), 'curves': len(data.sheet_curves),
            'vertices': len(data.sheet_verts), 'tags': len(data.sheet_tags),
            'history_steps': len(data.hist_steps), 'open_loops': data.sheet_open_loops,
            'maximum_edge_samples': max((curve.sample_count for curve in data.sheet_curves), default=0),
            'reconstruction_edge_chord_budget_fraction': .25}


def commit(context, source, result, output=None):
    try:
        bpy.ops.surface.tpms_patch_network_import.get_rna_type()
    except KeyError:
        raise fit.ReconstructionError('NATIVE', 'This Blender build needs the TPMS CurveSheet import operator')
    source_id = hosts.identity(source)
    if output and len(output.data.hist_steps) > 1:
        previous = json.loads(output['tpms_reconstruction'])
        if previous.get('atlas_signature') != result['report']['atlas_signature']:
            raise fit.ReconstructionError('HISTORY', 'Atlas connectivity changed; downstream references need rebinding')
    source_mesh = snapshot(context, source)
    try:
        if components.mesh_signature(source_mesh) != result['source_hash']:
            raise fit.ReconstructionError('SOURCE', 'Source changed during reconstruction')
    finally:
        bpy.data.meshes.remove(source_mesh)
    archive = _control_object(context, result)
    made = output
    backup = None
    old_selected, old_active = list(context.selected_objects), context.view_layer.objects.active
    properties = dict(output.items()) if output else {}
    old_archive = output.get('tpms_reconstruction_archive') if output else None
    try:
        if output is None:
            data = bpy.data.curves.new(source.name+' NURBS', 'SURFACE')
            data.dimensions = '3D'
            made = bpy.data.objects.new(source.name+' NURBS', data)
            context.collection.objects.link(made)
        else:
            backup = output.data.copy()
        with context.temp_override(active_object=made, object=made, selected_objects=[made]):
            status = bpy.ops.surface.tpms_patch_network_import(
                controls_object_name=archive.name, tolerance=result['settings']['seam_tolerance'],
                require_solid=all(row['closed'] for row in result['report']['source_topology']),
                replace_base=output is not None)
        if status != {'FINISHED'}:
            raise fit.ReconstructionError('NATIVE', 'Native reconstruction/history validation failed')
        report = dict(result['report'])
        report['representation'] = 'CURVESHEET_SOLID' if made.data.sheet_kind == 2 else 'NURBS_PATCH_NETWORK'
        report['native'] = native_report(made.data)
        report['quality_scope'] = 'RECONSTRUCTION_BASE_BEFORE_DOWNSTREAM'
        made['tpms_reconstruction'] = components.encode(report)
        made['tpms_reconstruction_settings'] = components.encode(result['settings'])
        made['tpms_reconstruction_source'] = source
        made['tpms_reconstruction_source_id'] = source_id
        made['tpms_reconstruction_archive'] = archive
        made['tpms_reconstruction_status'] = 'CURRENT'
        made['tpms_reconstruction_id'] = properties.get('tpms_reconstruction_id', str(uuid.uuid4()))
        made['tpms_reconstruction_revision'] = int(properties.get('tpms_reconstruction_revision', 0))+1
        made.matrix_world = source.matrix_world.copy()
        archive.matrix_world = source.matrix_world.copy()
        for obj in context.selected_objects:
            obj.select_set(False)
        made.select_set(True)
        context.view_layer.objects.active = made
        if backup:
            bpy.data.curves.remove(backup)
            backup = None
        if old_archive and old_archive != archive:
            _remove(old_archive)
        return made
    except Exception:
        if backup is not None:
            failed = output.data
            output.data = backup
            if not failed.users:
                bpy.data.curves.remove(failed)
            for key in list(output.keys()):
                del output[key]
            for key, value in properties.items():
                output[key] = value
        if made and made != output:
            _remove(made)
        _remove(archive)
        for obj in old_selected:
            obj.select_set(True)
        context.view_layer.objects.active = old_active
        raise


def publish(context, source, filepath, report, output=None):
    """Publish a complete worker-validated sheet, retaining existing tool identities."""
    before = set(bpy.data.objects)
    staged = None
    archive = None
    succeeded = False
    try:
        with bpy.data.libraries.load(filepath) as (_, incoming):
            incoming.objects = [report['worker_output_name']]
        staged = incoming.objects[0]
        if staged is None:
            raise fit.ReconstructionError('NATIVE', 'Worker returned no native surface')
        archive = staged.get('tpms_reconstruction_archive')
        if archive is None:
            raise fit.ReconstructionError('NATIVE', 'Worker returned no replay archive')
        for obj in (staged, archive):
            context.collection.objects.link(obj)
        archive.hide_set(True)
        with context.temp_override(active_object=staged, object=staged, selected_objects=[staged]):
            status = bpy.ops.surface.tpms_patch_network_publish(
                destination_object_name=output.name if output else '')
        if status != {'FINISHED'}:
            raise fit.ReconstructionError('HISTORY', 'Worker result could not be published')
        made = output if output else staged
        revision = int(made.get('tpms_reconstruction_revision', 0)) if output else 0
        result_id = made.get('tpms_reconstruction_id') or str(uuid.uuid4())
        old_archive = made.get('tpms_reconstruction_archive') if output else None
        for key in staged.keys():
            made[key] = staged[key]
        made['tpms_reconstruction_source'] = source
        made['tpms_reconstruction_source_id'] = hosts.identity(source)
        made['tpms_reconstruction_revision'] = revision+1
        made['tpms_reconstruction_id'] = result_id
        made['tpms_reconstruction_status'] = 'CURRENT'
        made.matrix_world = source.matrix_world.copy()
        archive.matrix_world = source.matrix_world.copy()
        for obj in context.selected_objects:
            obj.select_set(False)
        made.select_set(True)
        context.view_layer.objects.active = made
        if old_archive and old_archive != archive:
            _remove(old_archive)
        succeeded = True
        return made
    finally:
        keep = {archive, staged if output is None else None} if succeeded else set()
        for obj in set(bpy.data.objects)-before-keep:
            _remove(obj)


def reconstruct(context, source, settings=None, output=None, cancelled=None):
    return commit(context, source, compute(context, source, settings, cancelled), output)


def source_for(output):
    source = output.get('tpms_reconstruction_source')
    if source is None or source.get('tpms_source_id') != output.get('tpms_reconstruction_source_id'):
        raise fit.ReconstructionError('SOURCE', 'Reconstruction source identity is missing or changed')
    return source


def status(context, output):
    try:
        source = source_for(output)
        mesh = snapshot(context, source)
        try:
            signature = components.mesh_signature(mesh)
        finally:
            bpy.data.meshes.remove(mesh)
        report = json.loads(output['tpms_reconstruction'])
        definition = tpms.read_definition(source) if tpms._is_component(source) else None
        current = (signature == report['source_signature'] and definition == report['source_definition'] and
                   [list(row) for row in source.matrix_world] == report['source_matrix_world'])
        return 'CURRENT' if current else 'STALE'
    except (ValueError, KeyError, ReferenceError):
        return 'SOURCE_MISSING'


def export_result(context, output, filepath, format='BLEND'):
    if 'tpms_reconstruction' not in output:
        raise fit.ReconstructionError('EXPORT', 'Select a reconstructed NURBS body')
    archive = output.get('tpms_reconstruction_archive')
    if archive is None:
        raise fit.ReconstructionError('EXPORT', 'The reconstruction control archive is missing')
    if format == 'BLEND':
        ids = {output, archive}
        source = output.get('tpms_reconstruction_source')
        if source:
            ids.add(source)
        bpy.data.libraries.write(bpy.path.abspath(filepath), ids, fake_user=True)
    elif format == 'JSON':
        record = {'version': VERSION, 'report': json.loads(output['tpms_reconstruction']),
                  'source_state_at_export': status(context, output),
                  'editable_geometry_format': 'BLEND', 'nurbs_exchange_step_iges': False}
        with open(bpy.path.abspath(filepath), 'w', encoding='utf8') as stream:
            json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
    elif format == 'OBJ':
        selected, active = list(context.selected_objects), context.view_layer.objects.active
        try:
            for obj in selected:
                obj.select_set(False)
            output.select_set(True)
            context.view_layer.objects.active = output
            bpy.ops.wm.obj_export(filepath=bpy.path.abspath(filepath), export_selected_objects=True)
        finally:
            output.select_set(False)
            for obj in selected:
                obj.select_set(True)
            context.view_layer.objects.active = active
    else:
        raise fit.ReconstructionError('EXPORT', 'Supported outputs: editable BLEND, diagnostic JSON, evaluated OBJ')


class OBJECT_OT_tpms_reconstruct_export(Operator):
    bl_idname = 'object.tpms_reconstruct_export'
    bl_label = '输出 NURBS 重建结果'
    filepath: StringProperty(subtype='FILE_PATH')
    format: EnumProperty(name='格式', items=(('BLEND', '可编辑 .blend', ''), ('JSON', '来源/参数/误差 .json', ''),
                                           ('OBJ', '求值网格 .obj', '')), default='BLEND')

    @classmethod
    def poll(cls, context):
        return context.active_object and 'tpms_reconstruction' in context.active_object

    def invoke(self, context, _event):
        self.filepath = bpy.path.clean_name(context.active_object.name)+'.'+self.format.lower()
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        try:
            export_result(context, context.active_object, self.filepath, self.format)
        except (ValueError, RuntimeError, OSError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_reconstruct_check(Operator):
    bl_idname = 'object.tpms_reconstruct_check'
    bl_label = '核对重建来源'

    def execute(self, context):
        obj = context.active_object
        obj['tpms_reconstruction_status'] = status(context, obj)
        self.report({'INFO'}, obj['tpms_reconstruction_status'])
        return {'FINISHED'}


class OBJECT_OT_tpms_reconstruct(Operator):
    bl_idname = 'object.tpms_reconstruct'
    bl_label = '重建 NURBS / CurveSheet'
    bl_options = {'REGISTER', 'UNDO'}

    position_tolerance: FloatProperty(name='位置误差（局部长度）', default=.02, min=1e-6)
    source_tolerance: FloatProperty(name='来源网格距离预算', default=.08, min=1e-6)
    seam_tolerance: FloatProperty(name='G0 缝合误差（局部长度）', default=1e-5, min=1e-7, precision=6)
    normal_tolerance_degrees: FloatProperty(name='法向误差 °', default=12, min=.01, max=90)
    continuity: EnumProperty(name='接缝目标', items=[(v, v, '') for v in ('G0', 'G1', 'G2')], default='G1')
    g1_tolerance_degrees: FloatProperty(name='G1 角误差 °', default=5, min=.001, max=45)
    g2_tolerance: FloatProperty(name='G2 曲率差（局部长度⁻¹）', default=.1, min=1e-8)
    patch_budget: IntProperty(name='片数预算', default=4096, min=1, max=65536)
    control_budget: IntProperty(name='控制点预算', default=147456, min=36, max=2359296)
    seconds_budget: FloatProperty(name='时间预算（秒）', default=120, min=.1, max=3600)
    seed_faces: IntProperty(name='初始片网种子面数', default=384, min=4, max=100000)
    refinement_rounds: IntProperty(name='最多重新分片轮数', default=2, min=0, max=5)
    periodic: BoolProperty(name='验证周期裁切对应', default=False)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return context.mode == 'OBJECT' and obj is not None and (obj.type == 'MESH' or 'tpms_reconstruction' in obj)

    def invoke(self, context, _event):
        obj = context.active_object
        if obj.get('tpms_reconstruction_settings'):
            for key, value in json.loads(obj['tpms_reconstruction_settings']).items():
                if hasattr(self, key):
                    setattr(self, key, value)
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, _context):
        self.layout.label(text='独立采样验收；失败保留上次曲面。G2 未满足会拒绝提交。')
        for key in ('position_tolerance', 'source_tolerance', 'normal_tolerance_degrees', 'continuity',
                    'seam_tolerance', 'g1_tolerance_degrees', 'g2_tolerance', 'patch_budget',
                    'control_budget', 'seed_faces', 'refinement_rounds', 'seconds_budget', 'periodic'):
            self.layout.prop(self, key)

    def execute(self, context):
        output = context.active_object if 'tpms_reconstruction' in context.active_object else None
        try:
            source = source_for(output) if output else context.active_object
            values = {key: getattr(self, key) for key in self.__annotations__}
            if not bpy.app.background:
                from . import tpms_reconstruct_jobs
                tpms_reconstruct_jobs.start(context, source, values, output)
                self.report({'INFO'}, 'NURBS 重建已在后台开始，可取消；验收后原子提交')
                return {'FINISHED'}
            result = reconstruct(context, source, values, output)
            report = json.loads(result['tpms_reconstruction'])
            self.report({'INFO'}, f"{report['patches']} NURBS patches / {report['control_points']} controls")
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class VIEW3D_PT_tpms_reconstruction(Panel):
    bl_label = 'TPMS 路线 B · NURBS'
    bl_idname = 'VIEW3D_PT_tpms_reconstruction'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and (obj.type == 'MESH' or 'tpms_reconstruction' in obj)

    def draw(self, context):
        self.layout.operator_context = 'INVOKE_DEFAULT'
        self.layout.operator('object.tpms_reconstruct', icon='SURFACE_DATA')
        self.layout.operator('object.tpms_reconstruct_cancel', icon='CANCEL')
        obj = context.active_object
        source = obj.get('tpms_reconstruction_source') if 'tpms_reconstruction' in obj else obj
        if source and source.get('tpms_reconstruction_job'):
            self.layout.label(text=source['tpms_reconstruction_job'][:64])
        if obj.get('tpms_reconstruction'):
            try:
                r = json.loads(obj['tpms_reconstruction'])
                self.layout.label(text=f"{r['representation']} · {r['patches']} 片")
                q = r['quality']
                self.layout.label(text=f"位置 {q['position_error']:.4g} · 法向 {q['normal_error_degrees']:.3g}°")
                self.layout.label(text=f"G0 {q['g0_gap']:.3g} · G1 {q['g1_angle_degrees']:.3g}°")
                self.layout.label(text='采样估计；控制网可编辑；来源采用显式重建')
                if r.get('mesh_reference'):
                    self.layout.label(text='网格法向参考：MLS 梯度；原网格距离另行验收')
                    self.layout.label(text=f"参考平滑偏差估计 {r['mesh_reference']['max_source_position_bias_estimate']:.4g}")
                self.layout.label(text='来源状态：'+obj.get('tpms_reconstruction_status', 'UNKNOWN'))
                self.layout.operator('object.tpms_reconstruct_check', text='核对来源')
                self.layout.operator('surface.history_replay', text='原生构造历史重放')
                self.layout.operator_menu_enum('object.tpms_reconstruct_export', 'format', text='输出重建结果')
            except (ValueError, KeyError):
                self.layout.label(text='重建记录无效', icon='ERROR')


@persistent
def _source_changes(_scene, depsgraph):
    changed = {update.id.original for update in depsgraph.updates}
    if not changed:
        return
    for output in bpy.data.objects:
        if 'tpms_reconstruction' not in output:
            continue
        source = output.get('tpms_reconstruction_source')
        if source is None or hosts.identity(source, create=False) != output.get('tpms_reconstruction_source_id'):
            state = 'SOURCE_MISSING'
        elif source in changed or source.data in changed:
            state = output.get('tpms_reconstruction_status', 'CURRENT')
            if state not in {'STALE', 'SOURCE_MISSING'}:
                state = 'CHECK_REQUIRED'
        else:
            continue
        if output.get('tpms_reconstruction_status') != state:
            output['tpms_reconstruction_status'] = state


@persistent
def _loaded(_unused):
    for obj in bpy.data.objects:
        if 'tpms_reconstruction' in obj:
            obj['tpms_reconstruction_status'] = 'CHECK_REQUIRED'


def register():
    if _source_changes not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(_source_changes)
    if _loaded not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_loaded)


def unregister():
    if _source_changes in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(_source_changes)
    if _loaded in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_loaded)


classes = (OBJECT_OT_tpms_reconstruct, OBJECT_OT_tpms_reconstruct_export,
           OBJECT_OT_tpms_reconstruct_check, VIEW3D_PT_tpms_reconstruction)
