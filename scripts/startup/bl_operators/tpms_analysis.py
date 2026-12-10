# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Physical-coordinate field DG, independent thickness rays and section diagnostics."""

import json
import math

import bpy
import numpy as np
from bpy.props import EnumProperty, FloatProperty, FloatVectorProperty
from bpy.types import Operator
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from . import math_visualization as mv
from . import tpms_geometry as geo


def derivatives(definition, points, step=None):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    h = step or min(definition['cell_size'])*2e-4
    center = geo.field_values(definition, points)
    gradient = np.zeros((len(points), 3))
    hessian = np.zeros((len(points), 3, 3))
    for i in range(3):
        delta = np.eye(3)[i]*h
        plus, minus = geo.field_values(definition, points+delta), geo.field_values(definition, points-delta)
        gradient[:, i] = (plus-minus)/(2*h)
        hessian[:, i, i] = (plus-2*center+minus)/(h*h)
        for j in range(i):
            other = np.eye(3)[j]*h
            mixed = (geo.field_values(definition, points+delta+other)-
                     geo.field_values(definition, points+delta-other)-
                     geo.field_values(definition, points-delta+other)+
                     geo.field_values(definition, points-delta-other))/(4*h*h)
            hessian[:, i, j] = hessian[:, j, i] = mixed
    return center, gradient, hessian


def field_dg(definition, point):
    point = np.asarray(point, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise mv.MathPlotError('TPMS DG 查询需要三个有限长度坐标')
    h = min(definition['cell_size'])*2e-4
    value, gradient, hessian = derivatives(definition, [point], h/2)
    _, _, coarse = derivatives(definition, [point], h)
    gradient, hessian = gradient[0], hessian[0]
    length = float(np.linalg.norm(gradient))
    if length < 1e-12:
        raise mv.MathPlotError('TPMS 场梯度奇异，法向和曲率未定义')
    normal = gradient/length
    first = np.cross(normal, np.eye(3)[np.argmin(np.abs(normal))])
    first /= np.linalg.norm(first)
    second = np.cross(normal, first)
    tangent = np.stack((first, second), axis=1)
    shape = -tangent.T@hessian@tangent/length
    values, vectors = np.linalg.eigh(shape)
    k1, k2 = float(values[1]), float(values[0])
    directions = tangent@vectors[:, ::-1]
    return {'source_type': 'tpms_implicit_field', 'source_method': 'physical_field_gradient_hessian',
            'coordinate_space': 'object_local', 'point': point.tolist(), 'normal': normal.tolist(),
            'K': k1*k2, 'H': (k1+k2)/2, 'k1': k1, 'k2': k2,
            'gaussian_curvature': k1*k2, 'mean_curvature': (k1+k2)/2,
            'principal_curvatures': [k1, k2], 'principal_directions': directions.T.tolist(),
            'first_fundamental_form': {'E': 1.0, 'F': 0.0, 'G': 1.0},
            'second_fundamental_form': {'e': float(shape[0, 0]), 'f': float(shape[0, 1]),
                                        'g': float(shape[1, 1])},
            'field_residual': float(value[0]), 'gradient_magnitude': length,
            'finite_difference_step': h/2, 'derivative_order': 2, 'valid': True,
            'confidence': 'APPROXIMATE', 'minimality_certified': False,
            'error_estimate': float(np.max(np.abs(hessian-coarse[0]))/length)}


def query(obj, *, point=None, vertex_index=None, neighborhood_rings=2, _topology=None, **_kwargs):
    from . import tpms
    definition = tpms.read_definition(obj)
    if definition['material_mode'] == 'MIDSURFACE' and definition['mapping_mode'] == 'NONE':
        if point is None and vertex_index is not None and 0 <= vertex_index < len(obj.data.vertices):
            point = obj.data.vertices[vertex_index].co
        if point is None:
            raise mv.MathPlotError('TPMS 场 DG 需要三维点或中面顶点')
        return field_dg(definition, point)
    from . import math_visualization_dg as dg
    if vertex_index is None:
        if point is None or not obj.data.vertices:
            raise mv.MathPlotError('材料边界/随形结果需要查询点或顶点')
        vertex_index = min(range(len(obj.data.vertices)), key=lambda i: (obj.data.vertices[i].co-Vector(point)).length_squared)
    result = dg.estimate_mesh_surface_dg(obj, vertex_index, neighborhood_rings=neighborhood_rings,
                                        _topology=_topology)
    result['source_type'] = 'tpms_material_or_mapped_mesh'
    result['field_dg_available'] = False
    return result


def thickness_report(mesh, definition, *, count=96):
    """Normal-ray estimates at independently projected midpoints; never a global minimum."""
    if definition['material_mode'] != 'DISTANCE_BAND' or definition['mapping_mode'] != 'NONE':
        return {'applicable': False, 'reason': 'REQUIRES_UNMAPPED_PHYSICAL_DISTANCE_BAND'}
    points, faces = geo.mesh_arrays(mesh)
    if not len(faces):
        return {'applicable': True, 'samples': 0, 'reason': 'EMPTY'}
    half = np.asarray(definition['cell_size'])*np.asarray(definition['cell_count'])/2
    # Deterministic quasi-uniform seeds independent of extraction lattice nodes.
    ids = np.arange(count*6, dtype=float)+.5
    seeds = np.column_stack(((ids*.754877666)%1, (ids*.569840291)%1, (ids*.438579021)%1))
    seeds = (seeds*2-1)*half*.85
    h = min(definition['cell_size'])*1e-4
    for _ in range(10):
        values = geo.field_values(definition, seeds)
        gradient = np.column_stack([(geo.field_values(definition, seeds+np.eye(3)[i]*h)-
                    geo.field_values(definition, seeds-np.eye(3)[i]*h))/(2*h) for i in range(3)])
        norm2 = np.sum(gradient*gradient, axis=1)
        delta = values[:, None]*gradient/np.maximum(norm2[:, None], 1e-20)
        delta *= np.minimum(1, min(half)*.3/np.maximum(np.linalg.norm(delta, axis=1), 1e-20))[:, None]
        seeds -= delta
    values, gradient, _ = derivatives(definition, seeds, h)
    norms = np.linalg.norm(gradient, axis=1)
    near = np.abs(values)/np.maximum(norms, 1e-12) < h
    widths = definition['wall_thickness']+(seeds/(2*half))@np.asarray(definition['thickness_gradient'])
    valid = near & (norms > 1e-8) & (np.max((np.abs(seeds)+widths[:, None]*.65)/half, axis=1) < 1)
    bvh = BVHTree.FromPolygons(points.tolist(), faces.tolist(), all_triangles=True)
    measured, expected = [], []
    for index in np.flatnonzero(valid)[:count]:
        normal = gradient[index]/norms[index]
        a = bvh.ray_cast(Vector(seeds[index]), Vector(normal), float(widths[index]*1.5))
        b = bvh.ray_cast(Vector(seeds[index]), Vector(-normal), float(widths[index]*1.5))
        if a[0] is not None and b[0] is not None:
            measured.append(a[3]+b[3])
            expected.append(widths[index])
    if not measured:
        return {'applicable': True, 'samples': 0, 'unmet': True,
                'reason': 'NO_INTERIOR_TWO_SIDED_RAYS', 'global_minimum_certified': False}
    error = np.asarray(measured)-expected
    return {'applicable': True, 'samples': len(measured), 'min_sampled_thickness': min(measured),
            'max_sampled_thickness': max(measured), 'mean_sampled_thickness': float(np.mean(measured)),
            'max_absolute_error': float(np.max(np.abs(error))), 'rms_error': float(np.sqrt(np.mean(error**2))),
            'method': 'PROJECTED_MIDFIELD_BIDIRECTIONAL_NORMAL_RAYS', 'length_units': 'COMPONENT_LOCAL',
            'global_minimum_certified': False}


def section_segments(mesh, normal, offset):
    normal = np.asarray(normal, dtype=float)
    if not np.isfinite(normal).all() or np.linalg.norm(normal) < 1e-12:
        raise mv.MathPlotError('断面法向必须非零且有限')
    normal /= np.linalg.norm(normal)
    points, faces = geo.mesh_arrays(mesh)
    triangles = points[faces]
    distance = triangles@normal-offset
    segments, coplanar = {}, {}
    eps = max(float(np.ptp(points, axis=0).max())*1e-8, 1e-10) if len(points) else 1e-10

    def add_segment(a, b):
        if np.linalg.norm(a-b) <= eps:
            return
        key = tuple(sorted((tuple(np.rint(a/eps).astype(int)), tuple(np.rint(b/eps).astype(int)))))
        segments[key] = [a.tolist(), b.tolist()]
        if len(segments) > 200000:
            raise mv.MathPlotError('断面超过 200000 线段预算')

    candidates = np.flatnonzero((np.min(distance, axis=1) <= eps) & (np.max(distance, axis=1) >= -eps))
    for index in candidates:
        triangle, d = triangles[index], distance[index]
        if np.max(np.abs(d)) <= eps:
            for a, b in ((0, 1), (1, 2), (2, 0)):
                key = tuple(sorted((int(faces[index, a]), int(faces[index, b]))))
                coplanar[key] = coplanar.get(key, 0)+1
            continue
        crossing = []
        for vertex in np.flatnonzero(np.abs(d) <= eps):
            crossing.append(triangle[vertex])
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if d[i]*d[j] < 0 and abs(d[i]) > eps and abs(d[j]) > eps:
                crossing.append(triangle[i]+(triangle[j]-triangle[i])*(d[i]/(d[i]-d[j])))
        if len(crossing) == 2:
            add_segment(*crossing)
    for (a, b), count in coplanar.items():
        if count == 1:
            add_segment(points[a], points[b])
    return list(segments.values())


def section_curve(context, source, segments, name, role):
    data = bpy.data.curves.new(name, 'CURVE')
    try:
        data.dimensions = '3D'
        for segment in segments:
            spline = data.splines.new('POLY')
            spline.points.add(1)
            for point, co in zip(spline.points, segment):
                point.co = (*co, 1)
        result = bpy.data.objects.new(name, data)
        context.collection.objects.link(result)
        result.matrix_world = source.matrix_world
        result['tpms_section_source'] = source
        result['tpms_section_role'] = role
        result.color = (1, .45, .1, 1) if role == 'HOST' else (.1, .65, 1, 1)
        result.show_in_front = True
        return result
    except Exception:
        if data.users == 0:
            bpy.data.curves.remove(data)
        raise


class OBJECT_OT_tpms_diagnostics(Operator):
    bl_idname = 'object.tpms_diagnostics'
    bl_label = 'TPMS 分析与断面'
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(items=(('THICKNESS', '厚度/场诊断', ''), ('SECTION', '宿主与填充断面', ''),
                                 ('DG', '场/边界微分几何', '')), default='THICKNESS')
    normal: FloatVectorProperty(name='断面法向/查询点', default=(0, 0, 1), size=3)
    offset: FloatProperty(name='断面偏置', default=.037, unit='LENGTH')

    @classmethod
    def poll(cls, context):
        return context.active_object and 'tpms_definition' in context.active_object

    def execute(self, context):
        from . import tpms, tpms_hosts as hosts
        obj = context.active_object
        created = []
        try:
            definition = tpms.read_definition(obj)
            if self.action == 'THICKNESS':
                report = thickness_report(obj.data, definition)
            elif self.action == 'DG':
                report = query(obj, point=self.normal)
            else:
                segments = section_segments(obj.data, self.normal, self.offset)
                report = {'segments': len(segments), 'normal': list(self.normal), 'offset': self.offset}
                if definition['host_mode'] != 'NONE':
                    host = hosts.evaluated_snapshot(context, hosts.source_for(obj), obj.matrix_world.inverted())
                    try:
                        report['host_segments'] = section_segments(host, self.normal, self.offset)
                    finally:
                        bpy.data.meshes.remove(host)
                created.append(section_curve(context, obj, segments, 'TPMS material section', 'MATERIAL'))
                if 'host_segments' in report:
                    created.append(section_curve(context, obj, report['host_segments'], 'TPMS host section', 'HOST'))
                report['section_objects'] = [item.name for item in created]
            obj['tpms_analysis'] = json.dumps(report, ensure_ascii=False, allow_nan=False)
            self.report({'INFO'}, str(report)[:220])
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            for item in created:
                data = item.data
                bpy.data.objects.remove(item, do_unlink=True)
                if data.users == 0:
                    bpy.data.curves.remove(data)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


classes = (OBJECT_OT_tpms_diagnostics,)
