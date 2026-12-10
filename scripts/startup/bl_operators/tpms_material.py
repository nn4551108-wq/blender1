# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""NT2.5/2.6 material composition, persistent surface assets and mesh handoff.

Numerical projection, blending, refinement and material measurement live in C++.
Selection assets bind evaluated triangle identities and never infer new faces.
"""

import copy
import hashlib
import json
import math
import uuid

import bpy
import numpy as np
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Operator, Panel
from mathutils import Matrix, Vector

from . import tpms_implicit as core

MASK_KEY = 'tpms_skin_masks_v1'
TRANSITIONS = [('ZERO', '零过渡', ''), ('FIXED', '固定过渡宽度', ''), ('FADE', '渐消权重', '')]


def digest(value):
    return hashlib.sha256(core.encode(value).encode('utf8')).hexdigest()


def settings(value=None, *, feature_mm=0):
    value = copy.deepcopy(value or {})
    result = dict(version=1, skin_thickness_mm=value.get('shell_mm', value.get('shell_thickness', 0)),
                  overlap_mm=value.get('overlap_mm', value.get('connection_overlap', .1)),
                  blend_radius_mm=0., skin_mask=None, edge_transition='ZERO', transition_width_mm=0.,
                  ports_mm=[])
    result.update({k: value[k] for k in result if k in value})
    if result['version'] != 1 or result['edge_transition'] not in {x[0] for x in TRANSITIONS}:
        raise ValueError('Unsupported material contract version or edge transition')
    for key in ('skin_thickness_mm', 'overlap_mm', 'blend_radius_mm', 'transition_width_mm'):
        x = result[key]
        if type(x) not in (int, float) or not math.isfinite(x) or x < 0:
            raise ValueError(key + ' must be a finite nonnegative length in mm')
    if result['skin_mask'] is not None and not isinstance(result['skin_mask'], dict):
        raise ValueError('SkinMask must be an explicit captured asset')
    if result['skin_mask'] is not None and (result['skin_mask'].get('version') != 1 or
            not result['skin_mask'].get('triangles') or not result['skin_mask'].get('host_signature')):
        raise ValueError('SkinMask requires a captured version, host signature and face identities')
    if result['skin_mask'] and result['skin_thickness_mm'] <= 0:
        raise ValueError('Local skin requires a positive thickness')
    if result['edge_transition'] != 'ZERO' and result['transition_width_mm'] <= 0:
        raise ValueError('Fixed/fade edge transition requires a positive width')
    if not isinstance(result['ports_mm'], list) or len(result['ports_mm']) > 64:
        raise ValueError('At most 64 named material ports are supported')
    names = set()
    for port in result['ports_mm']:
        if (not isinstance(port, dict) or set(port) != {'name', 'position'} or
                not isinstance(port['name'], str) or not port['name'] or port['name'] in names or
                not isinstance(port['position'], (list, tuple)) or len(port['position']) != 3 or any(
                type(v) not in (int, float) or not math.isfinite(v) for v in port['position'])):
            raise ValueError('Material port needs a name and finite XYZ millimeter position')
        names.add(port['name'])
    if result['blend_radius_mm']:
        core.native.material_limits(result['skin_thickness_mm'], result['overlap_mm'],
                                    feature_mm, result['blend_radius_mm'])
    result['safe_radius_mm'] = min(result['skin_thickness_mm'], result['overlap_mm'], feature_mm/2)
    return result


def compose(nodes, root, host, value, mm, feature_mm):
    """Retain the old zero-radius graph and its node identities exactly."""
    s = settings(value, feature_mm=feature_mm)
    if not host:
        if s['blend_radius_mm'] or s['skin_mask']:
            raise ValueError('Blended/local skin requires a closed bound host')
        return root, s

    def add(name, op, kind, inputs=(), parameters=(), **extra):
        nodes.append(core.node(name, op, kind, inputs, parameters, **extra))
        return name

    if s['skin_thickness_mm']:
        thickness = s['skin_thickness_mm']/mm
        add('shell_depth', 'CONSTANT', 'LENGTH', parameters=[thickness])
        add('shell_inner', 'ADD', 'LENGTH', ['host_distance', 'shell_depth'])
        shell = add('shell_band', 'NEGATE', 'LENGTH', ['shell_inner']) if s['skin_mask'] else add(
            'shell', 'NEGATE', 'LENGTH', ['shell_inner'])
        offset = max(0, s['skin_thickness_mm']-s['overlap_mm'])/mm
        if s['skin_mask']:
            asset = s['skin_mask']
            if asset.get('version') != 1 or not asset.get('triangles') or not asset.get('host_signature'):
                raise ValueError('SkinMask asset is missing version, host signature or face identities')
            add('skin_mask', 'SKIN_MASK', 'LENGTH', parameters=[0, 0, 0, value.get('distance_resolution', 64)],
                resource='HOST_SKIN', source_key=digest(asset))
            width = s['transition_width_mm']/mm
            if s['edge_transition'] == 'ZERO':
                shell = add('shell', 'MAX', 'LENGTH', [shell, 'skin_mask'])
                # Unselected surfaces keep their exposed lattice boundary. Selected
                # surfaces use the same overlap clipping as the whole skin.
                weight = add('skin_weight', 'PARAMETER_MAP', 'SCALAR', ['skin_mask'],
                             [-max(thickness*.01, 1e-7), 0, 1, 0, 0])
            else:
                weight = add('skin_weight', 'PARAMETER_MAP', 'SCALAR', ['skin_mask'],
                             [-width, 0, 1, 0, int(s['edge_transition'] == 'FADE')])
                add('local_depth', 'MULTIPLY', 'LENGTH', ['shell_depth', weight])
                add('local_inner', 'ADD', 'LENGTH', ['host_distance', 'local_depth'])
                shell = add('local_band', 'NEGATE', 'LENGTH', ['local_inner'])
                shell = add('shell', 'MAX', 'LENGTH', [shell, 'skin_mask'])
            add('overlap', 'CONSTANT', 'LENGTH', parameters=[offset])
            add('local_overlap', 'MULTIPLY', 'LENGTH', ['overlap', weight])
            add('fill_inner', 'ADD', 'LENGTH', ['host_distance', 'local_overlap'])
        else:
            add('overlap', 'CONSTANT', 'LENGTH', parameters=[offset])
            add('fill_inner', 'ADD', 'LENGTH', ['host_distance', 'overlap'])
        add('fill', 'MAX', 'REGION', [root, 'fill_inner'])
        if s['blend_radius_mm']:
            root = add('shell_fill', 'ROUND_UNION', 'REGION', ['fill', shell],
                       [s['blend_radius_mm']/mm, thickness, s['overlap_mm']/mm, feature_mm/mm])
        else:
            root = add('shell_fill', 'MIN', 'REGION', ['fill', shell])
    root = add('host_clip', 'MAX', 'REGION', [root, 'host_distance'])
    return root, s


def attach_contract(graph, s, *, binding=None):
    nodes = {n['id']: n for n in graph['nodes']}
    signatures = {}

    def signature(name):
        if name not in signatures:
            n = nodes[name]
            signatures[name] = digest(dict(node=n, inputs=[signature(x) for x in n['inputs']]))
        return signatures[name]

    sources = {key: signature(name) for key, name in (
        ('Host', 'host_distance'), ('Skin', 'shell'), ('Blend', 'shell_fill'), ('SkinMask', 'skin_mask'))
        if name in nodes}
    if 'fill' in nodes:
        sources['Core'] = signature(nodes['fill']['inputs'][0])
    graph['material_contract'] = dict(version=1, units='mm', settings=s, node_signatures=sources,
        source_signature=digest([sources, graph['millimeters_per_unit'], binding]),
        overlap_semantics='CORE_PENETRATION_INTO_SKIN',
        blend_status='BLEND_APPROXIMATE' if s['blend_radius_mm'] else 'SHARP_UNION',
        support='CLOSED_EVALUATED_MESH_OR_ANALYTIC_HOST',
        surface_lattice=False, production_ready=False)
    return graph


def selection_signature(host):
    """Include geometry, modifiers and selection metadata, excluding transient selection."""
    from . import tpms_hosts
    geometry_signature = tpms_hosts.signature(host)
    graph = bpy.context.evaluated_depsgraph_get()
    evaluated = host.evaluated_get(graph)
    mesh = evaluated.to_mesh()
    try:
        slots = [p.material_index for p in mesh.polygons]
        groups = [[(g.group, round(g.weight, 7)) for g in v.groups] for v in mesh.vertices]
        attributes = [(a.name, a.data_type, a.domain) for a in mesh.attributes]
        material = [m.name if m else None for m in mesh.materials]
        modifiers = []
        for modifier in host.modifiers:
            values = {}
            for prop in modifier.bl_rna.properties:
                if prop.identifier in {'rna_type', 'name'} or prop.is_readonly:
                    continue
                value = getattr(modifier, prop.identifier)
                if prop.type in {'BOOLEAN', 'INT', 'FLOAT', 'STRING', 'ENUM'}:
                    values[prop.identifier] = (list(value) if getattr(prop, 'is_array', False) else
                                               sorted(value) if isinstance(value, set) else value)
                elif prop.type == 'POINTER' and isinstance(value, bpy.types.ID):
                    values[prop.identifier] = [value.name_full, value.library.filepath if value.library else None]
            modifiers.append([modifier.type, values])
        return digest([geometry_signature, slots, groups, attributes, material, modifiers,
                       [g.name for g in host.vertex_groups]])
    finally:
        evaluated.to_mesh_clear()


def capture(host, *, name='SkinMask', mode='FACES', faces=None, material_index=0,
            vertex_group='', axis=2, normal_min=.7, position_min=-1e30, position_max=1e30,
            distance_center=(0, 0, 0), distance_min=0., distance_max=1e30, tolerance=1e-6,
            regions=None):
    from . import tpms_hosts
    if host is None or host.type != 'MESH':
        raise ValueError('SkinMask first version requires a closed Blender Mesh host')
    if axis not in (0, 1, 2) or tolerance <= 0 or not math.isfinite(tolerance):
        raise ValueError('Invalid selection axis/tolerance')
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in
            (normal_min, position_min, position_max, distance_min, distance_max, *distance_center)) or
            len(distance_center) != 3 or not -1 <= normal_min <= 1 or
            position_min > position_max or distance_min < 0 or distance_min > distance_max):
        raise ValueError('SkinMask rule needs finite ordered ranges and a finite XYZ distance center')
    host.update_from_editmode()
    host_id = tpms_hosts.identity(host)
    host_signature = selection_signature(host)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    evaluated = host.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    try:
        mesh.calc_loop_triangles()
        ids = set()
        if mode == 'FACES':
            ids = set(faces or [])
        elif mode == 'SELECTED':
            if host.modifiers:
                raise ValueError(
                    'Interactive face capture requires applied modifiers; use evaluated rules or materials')
            ids = {p.index for p in host.data.polygons if p.select}
        elif mode == 'MATERIAL':
            ids = {p.index for p in mesh.polygons if p.material_index == material_index}
        elif mode == 'VERTEX_GROUP':
            group = host.vertex_groups.get(vertex_group)
            if group is None:
                raise ValueError('SkinMask vertex group is missing')
            verts = {v.index for v in mesh.vertices if any(g.group == group.index and g.weight > tolerance
                                                         for g in v.groups)}
            ids = {p.index for p in mesh.polygons if any(v in verts for v in p.vertices)}
        elif mode in {'NORMAL', 'TOP_BOTTOM', 'POSITION', 'DISTANCE'}:
            center = np.asarray(distance_center, dtype=float)
            for p in mesh.polygons:
                coordinate = p.center[axis]
                normal = p.normal[axis]
                distance = float(np.linalg.norm(np.asarray(p.center)-center))
                if ((mode == 'NORMAL' and normal >= normal_min-tolerance) or
                    (mode == 'TOP_BOTTOM' and abs(normal) >= abs(normal_min)-tolerance) or
                    (mode == 'POSITION' and position_min-tolerance <= coordinate <= position_max+tolerance) or
                    (mode == 'DISTANCE' and distance_min-tolerance <= distance <= distance_max+tolerance)):
                    ids.add(p.index)
        else:
            raise ValueError('Unknown SkinMask selection rule')
        if not ids or any(type(i) is not int or i < 0 or i >= len(mesh.polygons) for i in ids):
            raise ValueError('SkinMask selection is empty or contains invalid evaluated face identities')
        triangles = [t.index for t in mesh.loop_triangles if t.polygon_index in ids]
        edge_counts = {}
        triangle_set = set(triangles)
        for t in mesh.loop_triangles:
            if t.index in triangle_set:
                for a, b in zip(t.vertices, (*t.vertices[1:], t.vertices[0])):
                    edge = tuple(sorted((a, b)))
                    edge_counts[edge] = edge_counts.get(edge, 0)+1
        named = regions or {name: sorted(ids)}
        for label, region in named.items():
            if not label or not set(region) <= ids:
                raise ValueError('Named regions must contain captured face identities')
        overlap, relations = [], []
        rows = list(named.items())
        for i, (a, fa) in enumerate(rows):
            for b, fb in rows[i+1:]:
                shared = sorted(set(fa) & set(fb))
                if shared:
                    overlap.append(dict(a=a, b=b, faces=shared))
                va = {v for f in fa for v in mesh.polygons[f].vertices}
                vb = {v for f in fb for v in mesh.polygons[f].vertices}
                ea = {tuple(sorted(edge)) for f in fa for edge in mesh.polygons[f].edge_keys}
                eb = {tuple(sorted(edge)) for f in fb for edge in mesh.polygons[f].edge_keys}
                bounds = []
                for vertices in (va, vb):
                    points = np.asarray([mesh.vertices[v].co for v in vertices])
                    bounds.append((points.min(axis=0), points.max(axis=0)))
                gap = np.maximum(0, np.maximum(bounds[0][0]-bounds[1][1], bounds[1][0]-bounds[0][1]))
                relations.append(dict(a=a, b=b, shared_vertices=len(va & vb), shared_edges=len(ea & eb),
                    state='OVERLAP' if shared else 'ADJACENT' if va & vb else 'DISCONNECTED',
                    bounds_gap_lower_bound_host_units=float(np.linalg.norm(gap))))
        asset = dict(version=1, asset_id=str(uuid.uuid4()), name=name,
            host_id=host_id, host_signature=host_signature,
            faces=sorted(ids), triangles=triangles, face_count=len(mesh.polygons),
            triangle_count=len(mesh.loop_triangles), regions=named,
            tolerance=tolerance, rule=dict(mode=mode, material_index=material_index,
                vertex_group=vertex_group, axis=axis, normal_min=normal_min,
                position_min=position_min, position_max=position_max,
                distance_center=list(distance_center), distance_min=distance_min, distance_max=distance_max),
            diagnostics=dict(boundary_edges=sum(n == 1 for n in edge_counts.values()),
                region_overlaps=overlap, region_relations=relations, unselected_faces=len(mesh.polygons)-len(ids),
                gaps='UNSELECTED_FACES_REMAIN_OPEN', projection='CONTINUOUS_HOST_FACE_SET_DISTANCE_DIFFERENCE'))
    finally:
        evaluated.to_mesh_clear()
    library = json.loads(host.get(MASK_KEY, '{}'))
    library[asset['asset_id']] = asset
    host[MASK_KEY] = core.encode(library)
    host['tpms_active_skin_mask'] = asset['asset_id']
    return asset


def validate_asset(host, asset):
    from . import tpms_hosts
    if (host is None or tpms_hosts.identity(host, create=False) != asset['host_id'] or
            selection_signature(host) != asset['host_signature']):
        raise ValueError(
            'SkinMask is stale after host topology, modifier or face-identity change; recapture explicitly')
    library = json.loads(host.get(MASK_KEY, '{}'))
    if library.get(asset['asset_id']) != asset:
        raise ValueError('SkinMask asset is missing or was replaced; rebind explicitly')


def prepare_payload(obj, graph, result, cached):
    contract = graph.get('material_contract') or graph.get('material_ancestry')
    if not contract:
        return
    s = contract['settings']
    asset = s.get('skin_mask')
    if asset:
        validate_asset(obj.get('tpms_implicit_host'), asset)
        for item in result['nodes']:
            if item.get('resource') == 'HOST_SKIN':
                if cached is None:
                    raise ValueError('SkinMask requires the matching host distance resource')
                item.update(vertices=cached['vertices'], triangles=cached['triangles'],
                            face_indices=np.asarray(asset['triangles'], dtype=np.int32).tobytes(),
                            source_key=cached['source_key']+':'+digest(asset))


def update(obj, value, *, schedule=True):
    from . import tpms_implicit_design as design, tpms_lattice_design as lattice
    old = core.read_graph(obj)
    s = settings(value, feature_mm=old.get('material_contract', {}).get('core_minimum_feature_mm',
                 old.get('minimum_feature', 0)*old['millimeters_per_unit']))
    host = obj.get('tpms_implicit_host')
    if s['skin_mask']:
        validate_asset(host, s['skin_mask'])
    if 'nt2_settings' in old:
        values = copy.deepcopy(old['nt2_settings'])
        values.update(material=s, shell_mm=s['skin_thickness_mm'], overlap_mm=s['overlap_mm'],
                      blend_radius_mm=s['blend_radius_mm'])
        graph = design.build(values, mm_per_unit=old['millimeters_per_unit'], host=host.name if host else None,
                             calibration=old.get('density_calibration'), graph_id=old['graph_id'])
    elif 'lattice_settings' in old:
        values = copy.deepcopy(old['lattice_settings'])
        values.update(material=s, shell_mm=s['skin_thickness_mm'], overlap_mm=s['overlap_mm'],
                      blend_radius_mm=s['blend_radius_mm'])
        graph = lattice.build_network(values, mm_per_unit=old['millimeters_per_unit'],
                                      host=host.name if host else None, graph_id=old['graph_id'])
    elif 'source_definition' in old:
        definition = copy.deepcopy(old['source_definition'])
        mm = old['millimeters_per_unit']
        definition.update(shell_thickness=s['skin_thickness_mm']/mm,
                          connection_overlap=s['overlap_mm']/mm)
        graph = core.from_definition(definition, mm_per_unit=mm,
                                    distance_resolution=old['distance_resolution'],
                                    host=host.name if host else None, material_settings=s)
    else:
        raise ValueError('This graph has no regenerable TPMS or beam material source')
    if 'precision' in old:
        graph['precision'] = copy.deepcopy(old['precision'])
    core.set_graph(obj, graph, schedule=schedule)
    return graph


def measure(graph, handle, mesh, *, report=None, mesh_data=None):
    s = graph['material_contract']['settings']
    mm = graph['millimeters_per_unit']
    ports = np.asarray([p['position'] for p in s['ports_mm']], dtype=np.float64).reshape(-1, 3)/mm
    report = dict(report) if report is not None else core.native.inspect_material(handle, mesh, 32, ports.tobytes())
    flags = np.frombuffer(report.pop('triangle_risk_flags'), np.int32)
    walls = np.frombuffer(report.pop('triangle_wall'), np.float64)
    if mesh_data is not None:
        if len(flags) != len(mesh_data.polygons) or len(walls) != len(flags):
            raise ValueError('Material risk face identities do not match the final mesh')
        mesh_data.attributes.new('tpms_material_risk', 'INT', 'FACE').data.foreach_set('value', flags)
        mesh_data.attributes.new('tpms_material_wall_mm', 'FLOAT', 'FACE').data.foreach_set(
            'value', np.where(walls >= 0, walls*mm, -1))
    risks = report['risks']
    risks['wall_reference_mm'] = risks.pop('wall_reference')*mm
    risks.update(method='ACTUAL_MESH_NORMAL_RAYS_SHARP_DIHEDRALS_AND_OPEN_HOST_CORE_CAPS',
        sharp_angle_degrees=60, thin_position_allowance_mm=2*mesh['step']*mm,
        total_triangles=len(flags), unsampled_faces=int(np.count_nonzero(flags & 16)),
        flags=dict(thin=1, sharp=2, dangling_end_candidate=4, isolated_material=8,
                   wall_not_sampled=16, wall_ray_unresolved=32),
        dangling_state='GEOMETRIC_CANDIDATES_REQUIRING_SUPPORT_AND_STRENGTH_REVIEW',
        global_minimum_certified=False)
    for key in ('target_radius', 'radius_residual_max', 'radius_residual_mean', 'circle_residual_max',
                 'blend_region_width', 'skin_min', 'skin_max', 'overlap_min', 'overlap_max',
                 'void_position_allowance', 'host_deviation_max', 'host_position_allowance'):
        report[key+'_mm'] = report.pop(key)*mm
    report.update(version=1, scope='ACTUAL_FINAL_MESH_SAMPLED', continuous_error_certified=False,
        units='mm', source_signature=graph['material_contract']['source_signature'],
        radius_method='ACTUAL_MESH_TWO_RING_NORMAL_SECTION_LEAST_SQUARES_CIRCLES',
        skin_method='ACTUAL_MESH_NORMAL_RAY_MATERIAL_INTERVAL_AT_NOMINALLY_ISOLATED_SKIN',
        skin_measurement_limit='CORE_OR_BLEND_CONNECTIONS_CAN_EXTEND_THE_MATERIAL_INTERVAL',
        overlap_method='COMPILED_CORE_FILL_NORMAL_RAY_BISECTION_WITHIN_NOMINAL_SKIN',
        blend_region_width_kind='OPERAND_DISTANCE_SUPPORT_2R_NOT_SPATIAL_MEASUREMENT',
        requested_skin_mm=s['skin_thickness_mm'], requested_overlap_mm=s['overlap_mm'],
        side_state='OPEN_SIDES_NOT_SUITABLE_FOR_FULLY_ENCLOSED_APPEARANCE' if s['skin_mask'] else 'WHOLE_SKIN',
        skin_mask=s['skin_mask']['diagnostics'] if s['skin_mask'] else None,
        ports=[dict(name=p['name'], component=c, state='BLOCKED' if c == -2 else
                    'OUTSIDE_INSPECTION_DOMAIN' if c == -3 else
                    'EXTERIOR_CONNECTED' if c in report['exterior_components'] else 'CLOSED_VOID')
               for p, c in zip(s['ports_mm'], report['port_components'])],
        cavity_shells=report['topology']['cavity_shells'],
        subvoxel_cavities=report['topology']['cavity_shells'] > report['closed_voids'],
        thin_sharp_and_dangling='SAMPLED_FACE_FLAGS_AVAILABLE',
        isolated_material_components=max(0, report['topology']['material_components']-1),
        global_bottlenecks='NOT_CERTIFIED', manufacturing_inspection='REQUIRED', production_ready=False)
    for prefix, samples in (('radius_residual', 'radius_samples'), ('skin', 'skin_samples'),
                            ('overlap', 'overlap_samples')):
        if not report[samples]:
            for key in tuple(report):
                if key.startswith(prefix+'_') and key.endswith('_mm'):
                    report[key] = None
    if report['outside_host_vertices']:
        raise ValueError('Material mesh exceeds host clipping tolerance; previous final result retained')
    if s['blend_radius_mm'] and report['topology']['material_components'] != 1:
        raise ValueError('Blended material is disconnected; previous final result retained')
    return report


def risk_heatmap(context, source):
    """An independent colored view of the exact mesh inspected in the worker."""
    final = source.get('tpms_implicit_final_object') if core.is_design(source) else source
    if final is None or 'tpms_material_risk' not in final.data.attributes:
        raise ValueError('Generate a measured final material mesh before viewing risk faces')
    if 'tpms_implicit_source_id' in final and core.final_status(context, final) != 'CURRENT':
        raise ValueError('Final material risk faces are stale; rerun final mesh inspection')
    if 'tpms_edit_source' in final and edit_status(final) != 'CURRENT':
        raise ValueError('Edited copies require a fresh manufacturing wall/risk inspection')
    mesh = final.data.copy()
    flags = np.empty(len(mesh.polygons), dtype=np.int32)
    mesh.attributes['tpms_material_risk'].data.foreach_get('value', flags)
    colors = mesh.color_attributes.new(name='TPMS Material Risks', type='FLOAT_COLOR', domain='CORNER')
    for polygon in mesh.polygons:
        flag = flags[polygon.index]
        color = ((1, .03, .01, 1) if flag & (1 | 8) else (1, .45, .01, 1) if flag & (2 | 4) else
                 (.3, .3, .3, 1) if flag & (16 | 32) else (.03, .35, 1, 1))
        for i in polygon.loop_indices:
            colors.data[i].color = color
    obj = bpy.data.objects.new(final.name+' Material Risk Heatmap', mesh)
    context.collection.objects.link(obj)
    obj.matrix_world = final.matrix_world.copy()
    obj['tpms_heatmap_source'] = final
    obj['tpms_material_report'] = final.get('tpms_material_report', '{}')
    obj['production_ready'] = False
    for selected in context.selected_objects:
        selected.select_set(False)
    obj.select_set(True)
    context.view_layer.objects.active = obj
    if context.area and context.area.type == 'VIEW_3D':
        context.space_data.shading.color_type = 'VERTEX'
    return obj


def bake(context, source):
    final = source.get('tpms_implicit_final_object') if core.is_design(source) else source
    if final is None or core.final_status(context, final) != 'CURRENT':
        raise ValueError('Bake requires a current measured final mesh')
    mesh = final.data.copy()
    obj = bpy.data.objects.new(final.name+' Edit Copy', mesh)
    context.collection.objects.link(obj)
    obj.matrix_world = final.matrix_world
    obj['tpms_edit_source'] = final['tpms_implicit_source']
    obj['tpms_edit_source_id'] = final['tpms_implicit_source_id']
    obj['tpms_edit_snapshot'] = final['tpms_implicit_snapshot']
    obj['tpms_edit_graph'] = final['tpms_implicit_source_graph']
    obj['tpms_edit_material_report'] = final.get('tpms_material_report', '{}')
    obj['tpms_edit_mesh_signature'] = final['tpms_implicit_mesh_signature']
    obj['tpms_edit_matrix'] = core.encode([list(row) for row in obj.matrix_world])
    obj['tpms_editable_copy'] = True
    obj['production_ready'] = False
    for selected in context.selected_objects:
        selected.select_set(False)
    obj.select_set(True)
    context.view_layer.objects.active = obj
    return obj


def edit_status(obj):
    source = obj.get('tpms_edit_source')
    try:
        if source is None or core.runtime_key(source) != obj['tpms_edit_source_id']:
            return 'SOURCE_MISSING'
        if core.encode(core.source_token(source)) != obj['tpms_edit_snapshot']:
            return 'SOURCE_STALE'
        from . import tpms_components
        if (obj.modifiers or tpms_components.mesh_signature(obj.data) != obj['tpms_edit_mesh_signature'] or
                core.encode([list(row) for row in obj.matrix_world]) != obj.get('tpms_edit_matrix')):
            return 'MANUALLY_EDITED'
        return 'CURRENT'
    except Exception:
        return 'SOURCE_INVALID'


def host_fit(context, host, cells=4):
    """Fit a rigid, millimeter design domain to the evaluated host in world space."""
    if host is None or host.type != 'MESH' or core.is_design(host):
        raise ValueError('Select a closed Mesh host before creating skin and core')
    if type(cells) is not int or not 1 <= cells <= 16:
        raise ValueError('Host design needs between 1 and 16 cells on the longest axis')
    host.update_from_editmode()
    context.view_layer.update()
    evaluated = host.evaluated_get(context.evaluated_depsgraph_get())
    corners = [evaluated.matrix_world @ Vector(p) for p in evaluated.bound_box]
    lower = np.min(corners, axis=0)
    upper = np.max(corners, axis=0)
    dimensions = upper-lower
    if not np.isfinite(dimensions).all() or min(dimensions) <= 0:
        raise ValueError('Skin and core require a closed host with positive XYZ dimensions')
    mm = core.millimeters_per_unit(context.scene)
    if not math.isfinite(mm) or mm <= 0:
        raise ValueError('Scene length scale must be positive and finite')
    cell_mm = float(max(dimensions))*mm*1.04/cells
    feature_mm = min(cell_mm, float(min(dimensions))*mm)
    return dict(center=((lower+upper)/2).tolist(), dimensions_mm=(dimensions*mm).tolist(),
                domain_size_mm=(dimensions*mm*1.04).tolist(),
                cell_mm=cell_mm, core_mm=.16*feature_mm, skin_mm=.14*feature_mm,
                overlap_mm=.08*feature_mm, final_step_mm=.032*feature_mm)


def create_from_host(context, host, *, preset='GYROID', cells=4, local_skin=False,
                     section=False, hide_host=True):
    from . import tpms_implicit_design as design
    if context.mode != 'OBJECT':
        raise ValueError('Return to Object Mode before creating skin and core')
    fit = host_fit(context, host, cells)
    asset = None
    if local_skin:
        asset = json.loads(host.get(MASK_KEY, '{}')).get(host.get('tpms_active_skin_mask'))
        if asset is None:
            raise ValueError('Save the host skin region first, or disable local skin')
        validate_asset(host, asset)
    counts = [max(1, math.ceil(x/fit['cell_mm']-1e-8)) for x in fit['domain_size_mm']]
    s = design.defaults(preset, cell_size_mm=[fit['cell_mm']]*3, cell_count=counts,
                        domain_size_mm=fit['domain_size_mm'],
                        phase=[.17, .31, .23], shell_mm=fit['skin_mm'],
                        overlap_mm=fit['overlap_mm'], distance_resolution=64,
                        final_step_mm=fit['final_step_mm'], material=dict(skin_mask=asset,
                            edge_transition='FIXED' if asset else 'ZERO',
                            transition_width_mm=fit['cell_mm']*.2 if asset else 0.))
    s['inputs']['thickness'] = design.constant(fit['core_mm'])
    graph = design.build(s, mm_per_unit=core.millimeters_per_unit(context.scene), host=host.name)
    obj = core.create_design(context, graph, host=host, name=host.name+' Skin and Core',
                             matrix=Matrix.Translation(Vector(fit['center'])), frame_view=False)
    obj['tpms_implicit_section'] = section
    obj['tpms_implicit_display_tolerance_mm'] = fit['cell_mm']*.0002
    obj['tpms_material_preview_regions'] = True
    if hide_host:
        host.hide_set(True)
    return obj


class OBJECT_OT_tpms_material_from_host(Operator):
    bl_idname = 'object.tpms_material_from_host'
    bl_label = '从宿主创建蒙皮与芯部'
    bl_description = '按所选宿主的尺寸、位置和场景单位创建完整隐式设计，保持当前视角'
    bl_options = {'REGISTER', 'UNDO'}

    preset: EnumProperty(name='芯部公式', items=tuple(x for x in core.tpms.PRESET_ITEMS if x[0] != 'CUSTOM'))
    cells: IntProperty(name='最长轴单胞数量', default=4, min=1, max=16)
    local_skin: BoolProperty(name='使用宿主已保存的留皮面区', default=False)
    section: BoolProperty(name='剖切预览，显示内部芯部（仅显示）', default=False)
    hide_host: BoolProperty(name='隐藏原宿主显示结果', default=True)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return context.mode == 'OBJECT' and obj is not None and obj.type == 'MESH' and not core.is_design(obj)

    def invoke(self, context, event):
        host = context.active_object
        self.local_skin = bool(host.get('tpms_active_skin_mask'))
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, context):
        layout = self.layout
        for key in self.__annotations__:
            layout.prop(self, key)
        try:
            fit = host_fit(context, context.active_object, self.cells)
            layout.label(text='宿主尺寸 %.4g × %.4g × %.4g mm' % tuple(fit['dimensions_mm']))
            layout.label(text='单胞 %.4g / 芯厚 %.4g / 皮厚 %.4g mm' % (
                fit['cell_mm'], fit['core_mm'], fit['skin_mm']))
            layout.label(text='创建后可在“蒙皮、重叠与融合半径”中调整')
        except ValueError as exc:
            layout.label(text=str(exc), icon='ERROR')

    def execute(self, context):
        try:
            create_from_host(context, context.active_object, preset=self.preset, cells=self.cells,
                             local_skin=self.local_skin, section=self.section, hide_host=self.hide_host)
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, '已按宿主原尺寸创建蒙皮与芯部；视角保持不变，可手动开启剖切预览')
        return {'FINISHED'}


class OBJECT_OT_tpms_skin_capture(Operator):
    bl_idname = 'object.tpms_skin_capture'
    bl_label = '保存宿主留皮面区'
    bl_options = {'REGISTER', 'UNDO'}

    name: StringProperty(name='面区名称', default='SkinMask')
    mode: EnumProperty(name='来源', items=[(x, label, '') for x, label in (
        ('TOP_BOTTOM', '上下面'), ('SELECTED', '已选面快照'), ('FACES', '面索引'),
        ('MATERIAL', '材质区'), ('VERTEX_GROUP', '顶点组相邻面'), ('NORMAL', '法向规则'),
        ('POSITION', '位置范围'), ('DISTANCE', '距离范围'))])
    faces: StringProperty(name='面索引（逗号分隔）', default='')
    material_index: IntProperty(name='材质索引', default=0, min=0)
    vertex_group: StringProperty(name='顶点组')
    axis: EnumProperty(name='轴', items=[(str(i), a, '') for i, a in enumerate('XYZ')], default='2')
    normal_min: FloatProperty(name='法向阈值', default=.7, min=-1, max=1)
    position_min: FloatProperty(name='最小位置', default=-1000)
    position_max: FloatProperty(name='最大位置', default=1000)
    distance_max: FloatProperty(name='距原点半径', default=1, min=.00001)

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self, width=440)

    def draw(self, context):
        for key in ('name', 'mode'):
            self.layout.prop(self, key)
        keys = {'FACES': ('faces',), 'MATERIAL': ('material_index',), 'VERTEX_GROUP': ('vertex_group',),
                'NORMAL': ('axis', 'normal_min'), 'TOP_BOTTOM': ('axis', 'normal_min'),
                'POSITION': ('axis', 'position_min', 'position_max'), 'DISTANCE': ('distance_max',)}
        for key in keys.get(self.mode, ()):
            self.layout.prop(self, key)

    def execute(self, context):
        try:
            obj = context.active_object
            host = obj.get('tpms_implicit_host') if core.is_design(obj) else obj
            asset = capture(host, name=self.name, mode=self.mode,
                            faces=[int(x.strip()) for x in self.faces.split(',') if x.strip()],
                            material_index=self.material_index, vertex_group=self.vertex_group, axis=int(self.axis),
                            normal_min=self.normal_min, position_min=self.position_min, position_max=self.position_max,
                            distance_max=self.distance_max)
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, '已保存 %d 个面；面区本身不改变外形，请创建或更新蒙皮与芯部' % len(asset['faces']))
        return {'FINISHED'}


class OBJECT_OT_tpms_material_edit(Operator):
    bl_idname = 'object.tpms_material_edit'
    bl_label = '蒙皮、重叠与融合半径'
    bl_options = {'REGISTER', 'UNDO'}

    skin_thickness_mm: FloatProperty(name='蒙皮厚度 mm', default=.4, min=0)
    overlap_mm: FloatProperty(name='芯部伸入蒙皮 mm', default=.2, min=0)
    blend_radius_mm: FloatProperty(name='目标融合半径 mm', default=0, min=0, precision=4)
    local_skin: BoolProperty(name='使用宿主已保存的留皮面区', default=False)
    edge_transition: EnumProperty(name='面区终止边', items=TRANSITIONS)
    transition_width_mm: FloatProperty(name='边界过渡宽度 mm', default=.2, min=0)
    ports_json: StringProperty(name='命名端口 JSON（mm）', default='[]')
    preview_regions: BoolProperty(name='预览融合/风险区域', default=True)

    @classmethod
    def poll(cls, context):
        return core.is_design(context.active_object)

    def invoke(self, context, event):
        graph = core.read_graph(context.active_object)
        s = graph.get('material_contract', {}).get('settings')
        if s is None:
            s = settings(graph.get('nt2_settings', {}),
                         feature_mm=graph.get('minimum_feature', 0)*graph['millimeters_per_unit'])
        for key in ('skin_thickness_mm', 'overlap_mm', 'blend_radius_mm', 'edge_transition', 'transition_width_mm'):
            setattr(self, key, s[key])
        self.local_skin = bool(s['skin_mask'])
        self.ports_json = core.encode(s['ports_mm'])
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, context):
        for key in self.__annotations__:
            self.layout.prop(self, key)
        graph = core.read_graph(context.active_object)
        feature = graph.get('material_contract', {}).get('core_minimum_feature_mm',
                    graph['minimum_feature']*graph['millimeters_per_unit'])
        self.layout.label(text='安全上限 %.5g mm' % min(self.skin_thickness_mm, self.overlap_mm, feature/2))

    def execute(self, context):
        try:
            obj = context.active_object
            asset = None
            if self.local_skin:
                host = obj.get('tpms_implicit_host')
                if host is None:
                    raise ValueError('Local skin needs a bound host')
                asset = json.loads(host.get(MASK_KEY, '{}')).get(host.get('tpms_active_skin_mask'))
                if asset is None:
                    raise ValueError('Capture the host SkinMask explicitly before enabling local skin')
            values = {k: getattr(self, k) for k in ('skin_thickness_mm', 'overlap_mm', 'blend_radius_mm',
                                                    'edge_transition', 'transition_width_mm')}
            values.update(skin_mask=asset, ports_mm=json.loads(self.ports_json))
            update(obj, values)
            obj['tpms_material_preview_regions'] = self.preview_regions
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_material_copy(Operator):
    bl_idname = 'object.tpms_material_copy'
    bl_label = '烘焙独立拓扑编辑副本'
    bl_options = {'REGISTER', 'UNDO'}
    action: EnumProperty(items=[('BAKE', '烘焙副本', ''), ('MANUFACTURE', '副本制造复验', ''),
                               ('STATS', '拓扑统计', ''), ('DUAL', '建立对偶副本', ''),
                               ('RISKS', '最终网格风险面热力图', '')])

    def execute(self, context):
        try:
            obj = context.active_object
            if self.action == 'BAKE':
                bake(context, obj)
            elif self.action == 'RISKS':
                risk_heatmap(context, obj)
            elif 'tpms_edit_source' not in obj:
                raise ValueError('Select an independent topology edit copy')
            elif self.action == 'MANUFACTURE':
                from . import tpms_manufacturing_mesh
                if bpy.app.background:
                    tpms_manufacturing_mesh.create(context, obj)
                else:
                    from . import tpms_manufacturing_jobs
                    tpms_manufacturing_jobs.start_mesh(context, obj, tpms_manufacturing_mesh.options())
            elif self.action == 'STATS':
                from . import tpms_geometry
                obj['tpms_edit_topology'] = core.encode(tpms_geometry.diagnose_mesh(obj.data))
            elif self.action == 'DUAL':
                if obj.modifiers:
                    raise ValueError('Apply edit-copy modifiers before creating a dual')
                from . import tpms_components
                dual = obj.copy()
                dual.data = obj.data.copy()
                context.collection.objects.link(dual)
                try:
                    tpms_components.topology_edit(context, dual, 'DUAL')
                    dual['production_ready'] = False
                except Exception:
                    mesh = dual.data
                    bpy.data.objects.remove(dual, do_unlink=True)
                    if not mesh.users:
                        bpy.data.meshes.remove(mesh)
                    raise
                for selected in context.selected_objects:
                    selected.select_set(False)
                dual.select_set(True)
                context.view_layer.objects.active = dual
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class VIEW3D_PT_tpms_material(Panel):
    bl_label = 'TPMS · 蒙皮与芯部'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        obj, layout = context.active_object, self.layout
        layout.operator_context = 'INVOKE_DEFAULT'
        if obj is None:
            return
        if core.is_design(obj):
            layout.operator('object.tpms_skin_capture')
            layout.operator('object.tpms_material_edit')
            layout.prop(obj, '["tpms_implicit_section"]', text='剖切预览（仅显示）')
            c = core.read_graph(obj).get('material_contract')
            if c:
                s = c['settings']
                layout.label(text='皮厚 %.4g / 重叠 %.4g mm' % (s['skin_thickness_mm'], s['overlap_mm']))
                layout.label(text='融合 %.4g / 上限 %.4g mm' % (s['blend_radius_mm'], s['safe_radius_mm']))
                layout.label(text='局部留皮 · 侧面开放' if s['skin_mask'] else '整圈蒙皮')
                output = obj.get('tpms_implicit_final_object')
                current = output is not None and core.final_status(context, output) == 'CURRENT'
                r = json.loads(output.get('tpms_material_report', '{}')) if current else {}
                if output is not None and not current:
                    layout.label(text='最终网格报告已过期，请重新精算')
                layout.label(text=r.get('blend_status', c['blend_status']))
                if r:
                    layout.label(text='闭腔 %d / 材料块 %d' % (r['closed_voids'], r['topology']['material_components']))
                    risks = r.get('risks', {})
                    layout.label(text='薄区 %d / 尖角 %d / 开放端 %d' % (
                        risks.get('thin_faces', 0), risks.get('sharp_faces', 0), risks.get('open_core_end_faces', 0)))
                    layout.operator('object.tpms_material_copy', text='最终网格风险面热力图').action = 'RISKS'
            layout.operator('object.tpms_material_copy').action = 'BAKE'
        elif 'tpms_edit_source' in obj:
            layout.label(text=edit_status(obj))
            for action, label in (('STATS', '更新拓扑统计'), ('DUAL', '建立对偶副本'), ('MANUFACTURE', '副本制造复验')):
                layout.operator('object.tpms_material_copy', text=label).action = action
            for action, label in (('BRIDGE', '桥接所选边环'), ('HANDLE', '连接所选面孔柄'),
                                  ('SUBDIVIDE', '细分'), ('REMESH', '体素重网格')):
                layout.operator('object.tpms_topology', text=label).action = action
            layout.label(text='Tab 选择面/边后操作；制造状态需要重新检查')
        elif obj.type == 'MESH':
            layout.operator('object.tpms_material_from_host')
            layout.label(text='保存面区只记录选择；创建后才生成材料')
            layout.operator('object.tpms_skin_capture')


classes = (OBJECT_OT_tpms_material_from_host, OBJECT_OT_tpms_skin_capture, OBJECT_OT_tpms_material_edit,
           OBJECT_OT_tpms_material_copy, VIEW3D_PT_tpms_material)
