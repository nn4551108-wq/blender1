# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Persistent implicit design graphs; numerical work lives in GEO_implicit_field.

Objects store versioned graphs, not their preview meshes. Native handles, shaders and
distance textures are disposable caches. All bpy changes happen on the main thread.
"""

import ast
import copy
import json
import math
import time
import uuid
from itertools import count

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.props import EnumProperty, FloatProperty, IntProperty
from bpy.types import Operator, Panel
from mathutils import Vector

from . import math_visualization as mv
from . import tpms

try:
    import _bpy_implicit as native
except ImportError:
    native = None

RUNTIMES = {}
RETIRED = []
RESOURCE_CACHE = {}
HOST_SIGNATURE_CACHE = {}
KEYMAPS = []
SCHEMA_VERSION = 1
GRAPH_KEY = 'tpms_implicit_graph'
MAX_SERIALIZED_BYTES = 16 * 1024 * 1024


def encode(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False)


def millimeters_per_unit(scene):
    return scene.unit_settings.scale_length * 1000.0


def is_design(obj):
    return obj is not None and obj.type == 'MESH' and GRAPH_KEY in obj


def read_graph(obj):
    graph = json.loads(obj[GRAPH_KEY])
    if graph.get('schema_version') != SCHEMA_VERSION:
        raise ValueError('Unsupported implicit design version')
    return graph


def node(identifier, operation, type_name, inputs=(), parameters=(), **extra):
    return dict(id=identifier, op=operation, type=type_name, inputs=list(inputs),
                parameters=list(parameters), **extra)


def from_definition(definition, *, mm_per_unit=1.0, distance_resolution=32, host=None, material_settings=None):
    """Deterministic legacy adapter. Unsupported maps fail before any publication."""
    d = tpms.validate_definition(definition)
    if d['mapping_mode'] != 'NONE' or d['twist_rate']:
        raise ValueError('Mapped/twisted sources require their existing precise backend; implicit adapter not yet validated')
    half = np.asarray(d['cell_size']) * np.asarray(d['cell_count']) / 2
    dimensions = half * 2
    nodes = []
    preset = d['preset']
    if preset != 'CUSTOM':
        nodes.append(node('formula', preset, 'SCALAR', parameters=[
            *(math.tau / np.asarray(d['cell_size'])), *d['phase'], d['level'],
            *(np.asarray(d['level_gradient']) / dimensions)]))
    else:
        # Safe AST lowering creates native typed operations, never an eval callback.
        parameters = mv.resolve_parameters(d['parameters'])
        expression = mv.compile_expression(d['expression'], {'x', 'y', 'z'} | parameters.keys())
        nodes.append(node('position', 'POSITION', 'VECTOR'))
        env = {}
        for axis, name in enumerate('xyz'):
            nodes.extend((node('position_' + name, 'COMPONENT', 'LENGTH', ['position'], [axis]),
                          node('cell_' + name, 'CONSTANT', 'LENGTH', parameters=[d['cell_size'][axis] / math.tau]),
                          node('angle_' + name, 'RATIO', 'SCALAR', ['position_' + name, 'cell_' + name]),
                          node('phase_' + name, 'CONSTANT', 'SCALAR', parameters=[d['phase'][axis]]),
                          node('q_' + name, 'ADD', 'SCALAR', ['angle_' + name, 'phase_' + name])))
            env[name] = 'q_' + name

        identifiers = count()

        def emit(item):
            if isinstance(item, ast.Expression):
                return emit(item.body)
            identifier = 'expr_' + str(next(identifiers))
            if isinstance(item, ast.Constant):
                nodes.append(node(identifier, 'CONSTANT', 'SCALAR', parameters=[float(item.value)]))
            elif isinstance(item, ast.Name):
                if item.id in env:
                    return env[item.id]
                value = parameters.get(item.id, {'pi': math.pi, 'tau': math.tau, 'e': math.e}.get(item.id))
                if value is None:
                    raise ValueError('Unknown formula parameter')
                nodes.append(node(identifier, 'CONSTANT', 'SCALAR', parameters=[value]))
            elif isinstance(item, ast.UnaryOp):
                source = emit(item.operand)
                nodes.append(node(identifier, 'NEGATE' if isinstance(item.op, ast.USub) else 'ADD',
                                  'SCALAR', [source] if isinstance(item.op, ast.USub) else [source, constant(0)]))
            elif isinstance(item, ast.BinOp) and type(item.op) in {ast.Add, ast.Sub, ast.Mult, ast.Div}:
                left, right = emit(item.left), emit(item.right)
                nodes.append(node(identifier, {ast.Add: 'ADD', ast.Sub: 'SUBTRACT', ast.Mult: 'MULTIPLY',
                                               ast.Div: 'DIVIDE'}[type(item.op)], 'SCALAR', [left, right]))
            elif isinstance(item, ast.Call) and isinstance(item.func, ast.Name) and item.func.id in {'sin', 'cos', 'abs', 'min', 'max'}:
                inputs = [emit(arg) for arg in item.args]
                nodes.append(node(identifier, item.func.id.upper(), 'SCALAR', inputs))
            else:
                raise ValueError('Implicit custom formula supports arithmetic, sin/cos/abs/min/max; use existing backend for other functions')
            return identifier

        def constant(value):
            identifier = 'constant_' + str(len(nodes))
            nodes.append(node(identifier, 'CONSTANT', 'SCALAR', parameters=[value]))
            return identifier

        formula = emit(expression)
        nodes.append(node('level', 'CONSTANT', 'SCALAR', parameters=[d['level']]))
        nodes.append(node('formula', 'SUBTRACT', 'SCALAR', [formula, 'level']))
        if any(d['level_gradient']):
            raise ValueError('Custom level gradient must be expressed in the formula in this adapter')
    mode = d['material_mode']
    minimum_feature = 0.0
    if mode == 'MIDSURFACE':
        root = 'formula'
    elif mode in {'NEGATIVE', 'POSITIVE'}:
        # Scalar material signs have no millimeter interpretation. The explicit
        # scale node only converts the region indicator for bounded display.
        nodes.append(node('indicator', 'REGION_FROM_SCALAR', 'REGION', ['formula'],
                          [1 if mode == 'NEGATIVE' else -1]))
        root = 'indicator'
    elif mode == 'FIELD_BAND':
        nodes.extend((node('absolute', 'ABS', 'SCALAR', ['formula']),
                      node('band', 'CONSTANT', 'SCALAR', parameters=[d['band_width']]),
                      node('band_difference', 'SUBTRACT', 'SCALAR', ['absolute', 'band']),
                      node('material', 'REGION_FROM_SCALAR', 'REGION', ['band_difference'], [1])))
        root = 'material'
        if any(d['band_gradient']):
            raise ValueError('Graded field bands require an explicit parameter-field graph')
    else:
        periodic = preset != 'CUSTOM' and not any(d['level_gradient'])
        nodes.extend((node('surface_distance', 'SURFACE_DISTANCE', 'LENGTH', ['formula'],
                           [*(d['cell_size'] if periodic else [0, 0, 0]), distance_resolution]),
                      node('distance_absolute', 'ABS', 'LENGTH', ['surface_distance']),
                      node('half_thickness', 'CONSTANT', 'LENGTH', parameters=[d['wall_thickness'] / 2])))
        thickness = 'half_thickness'
        if any(d['thickness_gradient']):
            nodes.append(node('position', 'POSITION', 'VECTOR'))
            for axis, name in enumerate('xyz'):
                coefficient = d['thickness_gradient'][axis] / dimensions[axis] / 2
                if coefficient:
                    nodes.extend((node('p_' + name, 'COMPONENT', 'LENGTH', ['position'], [axis]),
                                  node('slope_' + name, 'CONSTANT', 'SCALAR', parameters=[coefficient]),
                                  node('delta_' + name, 'MULTIPLY', 'LENGTH', ['p_' + name, 'slope_' + name]),
                                  node('thickness_' + name, 'ADD', 'LENGTH', [thickness, 'delta_' + name])))
                    thickness = 'thickness_' + name
        nodes.append(node('material', 'SUBTRACT', 'REGION', ['distance_absolute', thickness]))
        root = 'material'
        minimum_feature = d['wall_thickness'] - sum(abs(v) for v in d['thickness_gradient']) / 2
    if host is not None:
        if mode == 'MIDSURFACE' or d['host_mode'] != 'FILL':
            raise ValueError('Implicit host adapter requires material fill and a closed host')
        nodes.append(node('host_distance', 'MESH_DISTANCE', 'LENGTH', parameters=[0, 0, 0, distance_resolution],
                          resource='HOST', source_key=host))
    from . import tpms_material
    core_feature_mm = minimum_feature * mm_per_unit
    material_values = dict(skin_thickness_mm=d['shell_thickness'] * mm_per_unit,
                           overlap_mm=d['connection_overlap'] * mm_per_unit,
                           distance_resolution=distance_resolution)
    material_values.update(material_settings or {})
    root, material = tpms_material.compose(nodes, root, host, material_values,
                                           mm_per_unit, core_feature_mm)
    if host is not None and material['skin_thickness_mm']:
        skin = material['skin_thickness_mm'] / mm_per_unit
        minimum_feature = min(minimum_feature, skin) if minimum_feature else skin
    graph = dict(schema_version=SCHEMA_VERSION, graph_id=d['definition_id'], root=root, nodes=nodes,
                 minimum=(-half).tolist(), maximum=half.tolist(), millimeters_per_unit=mm_per_unit,
                 minimum_feature=minimum_feature, clip=mode != 'MIDSURFACE',
                 source_definition=d, source_kind='LEGACY_TPMS', distance_resolution=distance_resolution,
                 final_step=min(d['cell_size']) / d['samples_per_cell'])
    tpms_material.attach_contract(graph, material)
    graph['material_contract']['core_minimum_feature_mm'] = core_feature_mm
    return graph


def runtime_key(obj):
    return obj.get('tpms_implicit_id')


def source_token(obj):
    graph = read_graph(obj)
    material = (graph.get('material_contract') or graph.get('material_ancestry', {})).get('settings', {})
    if material.get('skin_mask'):
        from . import tpms_material
        tpms_material.validate_asset(obj.get('tpms_implicit_host'), material['skin_mask'])
    return (obj[GRAPH_KEY], obj.get('tpms_implicit_revision', 0), resource_signature(obj),
            encode([list(row) for row in obj.matrix_world]), millimeters_per_unit(bpy.context.scene))


def final_status(context, output):
    """An immutable result binds the graph AND external dependencies, never just mesh bytes."""
    try:
        source = output.get('tpms_implicit_source')
        if source is None or not is_design(source):
            return 'SOURCE_MISSING'
        if (runtime_key(source) != output['tpms_implicit_source_id'] or
                sum(runtime_key(item) == runtime_key(source) for item in context.scene.objects) != 1):
            return 'SOURCE_IDENTITY_INVALID'
        metric_check(source, read_graph(source))
        from . import tpms_material
        graph = read_graph(source)
        material = (graph.get('material_contract') or graph.get('material_ancestry', {})).get('settings', {})
        if material.get('skin_mask'):
            tpms_material.validate_asset(source.get('tpms_implicit_host'), material['skin_mask'])
        if encode(source_token(source)) != output['tpms_implicit_snapshot']:
            return 'SOURCE_STALE'
        from . import tpms_components
        if (output.type != 'MESH' or output.modifiers or
                tpms_components.mesh_signature(output.data) != output['tpms_implicit_mesh_signature'] or
                encode([list(row) for row in output.matrix_world]) != source_token(source)[3]):
            return 'RESULT_EDITED'
        return 'CURRENT'
    except (ValueError, KeyError, TypeError, ReferenceError, AttributeError):
        return 'SOURCE_INVALID'


def identity_objects(scene):
    """Blender duplicate makes an independent instance, including when its data is linked."""
    seen = set()
    objects = sorted((obj for obj in scene.objects if is_design(obj)),
                     key=lambda obj: RUNTIMES.get(runtime_key(obj), {}).get('name') != obj.name)
    for obj in objects:
        identifier = runtime_key(obj)
        if not identifier or identifier in seen:
            obj['tpms_implicit_id'] = str(uuid.uuid4())
            for key in ('tpms_implicit_final_object', 'tpms_implicit_statistics'):
                if key in obj:
                    del obj[key]
            obj['tpms_implicit_display_revision'] = -1
            obj['tpms_implicit_final_revision'] = -1
            obj['tpms_implicit_checks_current'] = False
        seen.add(runtime_key(obj))
    return objects


def object_for(identifier, state):
    obj = bpy.data.objects.get(state.get('name', ''))
    if obj is None or runtime_key(obj) != identifier:
        obj = next((item for item in bpy.context.scene.objects if is_design(item) and
                    runtime_key(item) == identifier), None)
        if obj is not None:
            state['name'] = obj.name
    return obj


def metric_check(obj, graph):
    from . import tpms_implicit_design
    tpms_implicit_design.binding_check(obj, graph)
    if not np.allclose(np.asarray(obj.scale), np.ones(3), atol=1e-6) or not np.allclose(np.asarray(obj.matrix_world.to_3x3()).T @ np.asarray(obj.matrix_world.to_3x3()),
                       np.eye(3), atol=1e-6) or obj.matrix_world.determinant() <= 0:
        raise ValueError('Implicit physical fields require an applied positive rigid object transform')
    if not math.isclose(graph['millimeters_per_unit'], millimeters_per_unit(bpy.context.scene), rel_tol=1e-7):
        raise ValueError('Scene unit changed; rebind the implicit design before recomputing')


def resource_signature(obj):
    host = obj.get('tpms_implicit_host')
    if host is None:
        return None
    if host.name not in bpy.context.scene.objects:
        raise ValueError('Implicit host is missing from the current scene')
    if host == obj:
        raise ValueError('Implicit host dependency cycle')
    pending, visited = [host], set()
    while pending:
        source = pending.pop()
        if source == obj:
            raise ValueError('Implicit host dependency cycle')
        if source in visited:
            continue
        visited.add(source)
        for key in ('tpms_implicit_host', 'tpms_implicit_source', 'tpms_host', 'tpms_mapping'):
            if source.get(key) is not None:
                pending.append(source[key])
    if 'tpms_implicit_source_id' in host and final_status(bpy.context, host) != 'CURRENT':
        raise ValueError('Implicit host is a stale final result; recompute its source first')
    # Hash actual source only during snapshot preparation, never on every draw.
    from . import tpms_hosts
    pointer = host.as_pointer()
    signature = HOST_SIGNATURE_CACHE.get(pointer)
    if signature is None:
        signature = tpms_hosts.signature(host)
        HOST_SIGNATURE_CACHE[pointer] = signature
    return tpms_hosts.identity(host, create=False) + ':' + signature + encode([list(row) for row in obj.matrix_world])


def payload(obj, graph):
    metric_check(obj, graph)
    from . import tpms_implicit_design
    tpms_implicit_design.validate_density_source(graph)
    result = copy.deepcopy(graph)
    host_nodes = [item for item in result['nodes'] if item.get('resource') == 'HOST']
    cached = None
    if host_nodes:
        signature = resource_signature(obj)
        if signature is None:
            raise ValueError('Missing implicit host reference')
        material_source = graph.get('material_contract') or graph.get('material_ancestry', {})
        local_skin = bool(material_source.get('settings', {}).get('skin_mask'))
        cache_key = signature + (':FACE_IDENTITIES' if local_skin else '')
        cached = RESOURCE_CACHE.get(cache_key)
        if cached is None:
            from . import tpms_hosts
            host = obj.get('tpms_implicit_host')
            if local_skin:
                depsgraph = bpy.context.evaluated_depsgraph_get()
                mesh = bpy.data.meshes.new_from_object(host.evaluated_get(depsgraph), depsgraph=depsgraph)
                mesh.transform(obj.matrix_world.inverted() @ host.matrix_world)
                mesh.update()
            else:
                mesh = tpms_hosts.evaluated_snapshot(bpy.context, host, obj.matrix_world.inverted())
            try:
                from . import tpms_geometry
                diagnosis = tpms_geometry.diagnose_mesh(mesh)
                if not diagnosis['closed_manifold'] or diagnosis['self_intersections'] or diagnosis['orientation_conflicts']:
                    raise ValueError('Implicit host failed independent closed material validation')
                tpms_hosts.validate_host_nesting(mesh)
                mesh.calc_loop_triangles()
                vertices = np.empty(len(mesh.vertices) * 3, dtype=np.float64)
                mesh.vertices.foreach_get('co', vertices)
                triangles = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int32)
                mesh.loop_triangles.foreach_get('vertices', triangles)
                cached = dict(vertices=vertices.tobytes(), triangles=triangles.tobytes(), source_key=signature)
                cached['conversion_report'] = dict(source_type=host.type, vertices=len(vertices) // 3,
                    triangles=len(triangles) // 3, representation='EVALUATED_TRIANGLE_SNAPSHOT',
                    source_surface_tessellation_error='UNKNOWN' if host.type == 'SURFACE' else 'RELATIVE_TO_EVALUATED_MESH',
                    coincident_vertex_merge='TPMS_HOST_SNAPSHOT_POLICY', continuous_error_certified=False)
                if len(RESOURCE_CACHE) >= 4:
                    RESOURCE_CACHE.clear()
                RESOURCE_CACHE[cache_key] = cached
            finally:
                bpy.data.meshes.remove(mesh)
        for item in host_nodes:
            item.update(cached)
        result['resource_reports'] = [cached['conversion_report']]
    from . import tpms_material
    tpms_material.prepare_payload(obj, graph, result, cached)
    radius = graph.get('material_contract', {}).get('settings', {}).get('blend_radius_mm', 0)
    if radius:
        diagonal = float(np.linalg.norm(np.asarray(graph['maximum'])-graph['minimum']))
        needed = max(8, math.ceil(.6*diagonal*graph['millimeters_per_unit']/radius))
        if needed > 128:
            raise ValueError('Blend radius is below the safe host distance resolution; increase the radius or reduce the domain')
        for item in result['nodes']:
            if item['op'] in {'MESH_DISTANCE', 'SKIN_MASK'}:
                item['parameters'][3] = max(item['parameters'][3], needed)
    for item in result['nodes']:
        if item['op'] == 'GRID' and isinstance(item['grid']['values'], list):
            item['grid']['values'] = np.asarray(item['grid']['values'], dtype=np.float32).tobytes()
    return result


def request(obj, *, final=False, step=None):
    if native is None:
        raise RuntimeError('This Blender executable does not contain the C++ implicit field runtime')
    bpy.context.view_layer.update()
    graph = read_graph(obj)
    identifier = runtime_key(obj)
    state = RUNTIMES.setdefault(identifier, {})
    previous = state.get('final_graph' if final else 'graph')
    if state.get('job') is not None:
        native.cancel(state['job'])
        RETIRED.append(state.pop('job'))
    started = time.perf_counter()
    source = payload(obj, graph)
    comparison_step = 0
    if final:
        # Precision distance reconstruction is independent of display resolution.
        for item in source['nodes']:
            if item['op'] in {'SURFACE_DISTANCE', 'MESH_DISTANCE', 'BEAM_NETWORK'}:
                item['parameters'][3] = max(item['parameters'][3], 64)
    mesh_step = (graph['final_step'] if step is None else step) if final else 0
    if final:
        comparison_step = mesh_step * 1.25
        if graph['minimum_feature'] > 0:
            comparison_step = min(comparison_step, graph['minimum_feature'] / 3)
        if not math.isfinite(mesh_step) or mesh_step <= 0 or comparison_step <= mesh_step:
            raise ValueError('Two final resolutions require a positive step smaller than minimum feature / 3; requested quality retained')
    token = source_token(obj)
    submit_start = time.perf_counter()
    material = graph.get('material_contract', {}).get('settings', {})
    inspect_material = final and any(n['id'] == 'host_distance' for n in graph['nodes'])
    ports = np.asarray([p['position'] for p in material.get('ports_mm', [])], dtype=np.float64).reshape(-1, 3)
    job = native.submit(source, previous, mesh_step, 300.0, 1024**3, 4000000, comparison_step,
                        bool(inspect_material), (ports / graph['millimeters_per_unit']).tobytes())
    state.update(job=job, submit_seconds=time.perf_counter() - submit_start,
                 token=token, name=obj.name, final=final, started=started, request_time=started,
                 prepare_seconds=submit_start - started, error=None, cancelled=False)
    state['resource_reports'] = source.get('resource_reports', [])
    state['source_dirty'] = False
    obj['tpms_implicit_status'] = 'FINAL_RUNNING' if final else 'DISPLAY_RUNNING'
    obj['tpms_implicit_checks_current'] = False
    if not bpy.app.timers.is_registered(poll):
        bpy.app.timers.register(poll, first_interval=0.01)
    return state


def mesh_from_result(result, name):
    vertices = np.frombuffer(result['vertices'], dtype=np.float64).reshape(-1, 3)
    triangles = np.frombuffer(result['triangles'], dtype=np.int32).reshape(-1, 3)
    mesh = bpy.data.meshes.new(name)
    try:
        mesh.vertices.add(len(vertices))
        mesh.loops.add(triangles.size)
        mesh.polygons.add(len(triangles))
        mesh.vertices.foreach_set('co', vertices.ravel().astype(np.float32))
        mesh.loops.foreach_set('vertex_index', triangles.ravel())
        mesh.polygons.foreach_set('loop_start', np.arange(len(triangles), dtype=np.int32) * 3)
        mesh.polygons.foreach_set('loop_total', np.full(len(triangles), 3, dtype=np.int32))
        mesh.update(calc_edges=True)
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise
    return mesh


def precise_result(obj, result):
    """Publish after worker convergence. Actual-mesh audit is the manufacturing handoff."""
    from . import tpms_components, tpms_jobs
    graph = read_graph(obj)
    mm = graph['millimeters_per_unit']
    comparison = result['comparison']
    limits = graph.get('precision', dict(position_tolerance_mm=0.05, volume_tolerance_percent=2.0))
    for value in limits.values():
        if not math.isfinite(value) or value <= 0:
            raise ValueError('Final precision tolerances must be finite and positive')
    if graph.get('transition_contract') and comparison['fine']['material_components'] != 1:
        raise ValueError('Transition material is disconnected at the requested sampling; adjust thickness/phase/width and rerun final mesh checks')
    adjustment = result['mesh']['statistics'].get('vertex_adjustment_error', 0)
    if ((comparison['sampled_position_error'] + adjustment) * mm > limits['position_tolerance_mm'] or
            comparison['volume_delta_percent'] > limits['volume_tolerance_percent'] or
            (graph['clip'] and (not comparison['topology_stable'] or comparison['fine']['signed_volume'] <= 0))):
        raise ValueError('Final sampled convergence failed; refine the requested final step. ' + encode(comparison))
    started = time.perf_counter()
    mesh = mesh_from_result(result['mesh'], obj.name + ' Precise')
    output = None
    try:
        output = bpy.data.objects.new(obj.name + ' Final', mesh)
        bpy.context.collection.objects.link(output)
        output.matrix_world = obj.matrix_world
        output['tpms_implicit_source'] = obj
        output['tpms_implicit_source_id'] = runtime_key(obj)
        output['tpms_implicit_source_graph'] = obj[GRAPH_KEY]
        output['tpms_implicit_source_revision'] = obj['tpms_implicit_revision']
        output['tpms_implicit_snapshot'] = encode(source_token(obj))
        output['tpms_implicit_mesh_signature'] = tpms_components.mesh_signature(mesh)
        output['tpms_implicit_statistics'] = encode(result['mesh']['statistics'])
        vertices = np.frombuffer(result['mesh']['vertices'], dtype=np.float64).reshape(-1, 3)
        storage_error = float(np.linalg.norm(vertices - vertices.astype(np.float32).astype(float), axis=1).max(initial=0))
        report = dict(comparison=comparison, limits=limits,
                      source_distance_position_error_estimate_mm=result['mesh']['statistics']['source_position_error_estimate'] * mm,
                      host_conversion=result.get('resource_reports', []),
                      sampled_mesh_position_error_mm=comparison['sampled_position_error'] * mm,
                      float32_storage_shift_mm=storage_error * mm,
                      native_vertex_adjustment_error_mm=result['mesh']['statistics'].get('vertex_adjustment_error', 0) * mm,
                      continuous_error_certified=False, global_minimum_certified=False,
                      self_intersections='NOT_RUN', independent_material_audit='REQUIRED_AT_MANUFACTURING_HANDOFF',
                      peak_process_memory_bytes=tpms_jobs.peak_memory_bytes(),
                      dispatch_seconds=result['dispatch_seconds'], worker_seconds=result['worker_seconds'],
                      publish_seconds=time.perf_counter() - started)
        output['tpms_implicit_material_report'] = encode(report)
        if graph.get('material_contract') and any(n['id'] == 'host_distance' for n in graph['nodes']):
            from . import tpms_material
            output['tpms_material_report'] = encode(tpms_material.measure(
                graph, result['graph'], result['mesh'], report=result.get('material'), mesh_data=mesh))
        output['production_ready'] = False
        output.hide_set(True)
        obj['tpms_implicit_final_revision'] = obj['tpms_implicit_revision']
        obj['tpms_implicit_final_object'] = output
        obj['tpms_implicit_status'] = 'FINAL_GEOMETRY_CURRENT'
    except Exception:
        if output is not None:
            bpy.data.objects.remove(output, do_unlink=True)
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise


def poll():
    for job in list(RETIRED):
        if native.finished(job):
            RETIRED.remove(job)
    for identifier, state in list(RUNTIMES.items()):
        job = state.get('job')
        if state.get('source_dirty') and time.perf_counter() >= state.get('update_after', 0):
            source = object_for(identifier, state)
            state['source_dirty'] = False
            if source is not None and is_design(source):
                try:
                    request(source)
                except Exception as exc:
                    source['tpms_implicit_status'] = 'SOURCE_INVALID'
                    source['tpms_implicit_error'] = str(exc)
            continue
        if job is None:
            continue
        transfer_start = time.perf_counter()
        result = native.poll(job)
        if result is None:
            continue
        state.pop('job', None)
        state['transfer_seconds'] = time.perf_counter() - transfer_start
        obj = object_for(identifier, state)
        try:
            if obj is None or runtime_key(obj) != identifier:
                continue
            token = source_token(obj)
            if state['token'] != token:
                obj['tpms_implicit_status'] = 'STALE_RESULT_DISCARDED'
                continue
            if 'error' in result:
                raise ValueError(result['error'])
            if state['final']:
                result['resource_reports'] = state.get('resource_reports', [])
                precise_result(obj, result)
                state['final_graph'] = result['graph']
            else:
                program = native.shader(result['graph'])
                from . import tpms_implicit_view
                display = tpms_implicit_view.prepare(program, state.get('display')) if not bpy.app.background else None
                state.update(graph=result['graph'], display=display, program=program,
                             compiled_graph=obj[GRAPH_KEY], display_revision=obj['tpms_implicit_revision'],
                             ready_seconds=time.perf_counter() - state['started'])
                obj['tpms_implicit_display_revision'] = obj['tpms_implicit_revision']
                obj['tpms_implicit_status'] = 'DISPLAY_CURRENT'
                obj['tpms_implicit_statistics'] = encode(native.statistics(result['graph']))
                if 'tpms_implicit_error' in obj:
                    del obj['tpms_implicit_error']
            state['total_seconds'] = time.perf_counter() - state['started']
            state['dispatch_seconds'] = result['dispatch_seconds']
            state['worker_seconds'] = result['worker_seconds']
            for screen in bpy.data.screens:
                for area in screen.areas:
                    if area.type == 'VIEW_3D':
                        area.tag_redraw()
        except Exception as exc:
            state['error'] = str(exc)
            if obj is not None:
                obj['tpms_implicit_status'] = 'CANCELLED_PREVIOUS_RETAINED' if state.get('cancelled') else 'FAILED_PREVIOUS_RETAINED'
                obj['tpms_implicit_error'] = str(exc)
    return 0.01 if RETIRED or any(state.get('job') or state.get('source_dirty') for state in RUNTIMES.values()) else None


def set_graph(obj, graph, *, schedule=True):
    graph = copy.deepcopy(graph)
    if graph.get('material_contract') and obj.get('tpms_implicit_host'):
        from . import tpms_hosts, tpms_material
        host = obj['tpms_implicit_host']
        for item in graph['nodes']:
            if item.get('resource') == 'HOST':
                item['source_key'] = tpms_hosts.identity(host)
        contract = graph['material_contract']
        binding = dict(id=tpms_hosts.identity(host), signature=tpms_hosts.signature(host))
        tpms_material.attach_contract(graph, contract['settings'], binding=binding)
        graph['material_contract'].update(core_minimum_feature_mm=contract.get('core_minimum_feature_mm', 0),
            host_binding=binding)
    text = encode(graph)
    if len(text.encode('utf8')) > MAX_SERIALIZED_BYTES:
        raise ValueError('Implicit saved graph exceeds its storage budget')
    metric_check(obj, graph)
    old = obj.get(GRAPH_KEY)
    old_revision, old_status = obj.get('tpms_implicit_revision', 0), obj.get('tpms_implicit_status', 'WAITING')
    obj[GRAPH_KEY] = text
    obj['tpms_implicit_revision'] = obj.get('tpms_implicit_revision', 0) + 1
    obj['tpms_implicit_checks_current'] = False
    obj['tpms_implicit_status'] = 'DISPLAY_STALE'
    if schedule:
        try:
            request(obj)
        except Exception:
            if old is not None:
                obj[GRAPH_KEY] = old
                obj['tpms_implicit_revision'] = old_revision
                obj['tpms_implicit_status'] = old_status
            raise
    if obj.type == 'MESH' and len(obj.data.vertices) == 8 and not obj.data.polygons:
        lo, hi = graph['minimum'], graph['maximum']
        coordinates = np.asarray([(x, y, z) for z in (lo[2], hi[2]) for y in (lo[1], hi[1])
                                  for x in (lo[0], hi[0])], dtype=np.float32)
        current = np.empty(24, dtype=np.float32)
        obj.data.vertices.foreach_get('co', current)
        if not np.array_equal(current, coordinates.ravel()):
            obj.data.vertices.foreach_set('co', coordinates.ravel())
            obj.data.update()


def set_thickness(obj, millimeters, *, schedule=True):
    graph = read_graph(obj)
    if 'nt2_settings' in graph:
        from . import tpms_implicit_design as parameters
        s = graph['nt2_settings']
        if s['mode'] != 'SHEET' or s['sides'] != 'CENTER' or s['inputs']['thickness']['kind'] != 'CONSTANT':
            raise ValueError('Thickness drag requires direct constant total thickness mode')
        parameters.set_input(obj, 'thickness', parameters.constant(millimeters), schedule=schedule)
        return
    value = millimeters / graph['millimeters_per_unit']
    if not math.isfinite(value) or value <= 0:
        raise ValueError('Thickness must be a positive finite millimeter value')
    for item in graph['nodes']:
        if item['id'] == 'half_thickness':
            item['parameters'][0] = value / 2
            break
    else:
        raise ValueError('Graph has no constant thickness parameter')
    d = graph.get('source_definition', {})
    graph['minimum_feature'] = value - sum(abs(v) for v in d.get('thickness_gradient', ())) / 2
    if d.get('shell_thickness', 0):
        graph['minimum_feature'] = min(graph['minimum_feature'], d['shell_thickness'])
    if graph['minimum_feature'] <= 0:
        raise ValueError('Thickness gradient leaves a nonpositive minimum feature')
    if graph.get('source_definition'):
        graph['source_definition']['wall_thickness'] = value
        if graph.get('material_contract'):
            host = obj.get('tpms_implicit_host')
            rebuilt = from_definition(graph['source_definition'], mm_per_unit=graph['millimeters_per_unit'],
                                      distance_resolution=graph['distance_resolution'],
                                      host=host.name if host else None,
                                      material_settings=graph['material_contract']['settings'])
            if 'precision' in graph:
                rebuilt['precision'] = graph['precision']
            graph = rebuilt
    set_graph(obj, graph, schedule=schedule)


def create_design(context, graph, *, host=None, name='Implicit TPMS', matrix=None, frame_view=True):
    from . import tpms_implicit_view
    minimum, maximum = graph['minimum'], graph['maximum']
    vertices = [(x, y, z) for z in (minimum[2], maximum[2]) for y in (minimum[1], maximum[1])
                for x in (minimum[0], maximum[0])]
    mesh = bpy.data.meshes.new(name + ' Bounds')
    mesh.from_pydata(vertices, [(0, 1), (0, 2), (1, 3), (2, 3), (4, 5), (4, 6), (5, 7), (6, 7),
                              (0, 4), (1, 5), (2, 6), (3, 7)], [])
    obj = bpy.data.objects.new(name, mesh)
    context.collection.objects.link(obj)
    obj.location = context.scene.cursor.location
    if matrix is not None:
        obj.matrix_world = matrix
    obj.display_type = 'WIRE'
    obj.hide_render = True
    obj['tpms_implicit_id'] = str(uuid.uuid4())
    obj['tpms_implicit_revision'] = 0
    obj['tpms_implicit_display_revision'] = -1
    obj['tpms_implicit_final_revision'] = -1
    obj['tpms_implicit_section'] = False
    obj['tpms_implicit_section_offset'] = 0.0
    if host is not None:
        from . import tpms_hosts
        tpms_hosts.identity(host)
        obj['tpms_implicit_host'] = host
    try:
        set_graph(obj, graph)
    except Exception:
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(mesh)
        raise
    for selected in context.selected_objects:
        selected.select_set(False)
    obj.select_set(True)
    context.view_layer.objects.active = obj
    tpms_implicit_view.ensure_draw()
    if not bpy.app.background and context.area and context.area.type == 'VIEW_3D':
        context.view_layer.update()
        space = context.space_data
        if frame_view:
            space.clip_start = min(space.clip_start, min(b-a for a,b in zip(graph['minimum'],graph['maximum']))/100)
        if space.local_view:
            obj.local_view_set(space, True)
        elif frame_view:
            # A millimeter design is entirely inside the factory two-meter cube
            # at scale 1. Use reversible local view, preserving all object data
            # and hide flags, when another solid's bounds enclose this design.
            corners = np.asarray([obj.matrix_world @ Vector(v) for v in obj.bound_box])
            for other in context.visible_objects:
                if other == obj or other.type != 'MESH' or not other.data.polygons or other.display_type in {'WIRE','BOUNDS'}:
                    continue
                bounds = np.asarray([other.matrix_world @ Vector(v) for v in other.bound_box])
                if np.all(bounds.min(axis=0) <= corners.min(axis=0)) and np.all(bounds.max(axis=0) >= corners.max(axis=0)):
                    region = next((r for r in context.area.regions if r.type == 'WINDOW'), None)
                    with context.temp_override(region=region):
                        bpy.ops.view3d.localview(frame_selected=False)
                    obj['tpms_implicit_local_view_hint'] = True
                    break
        if frame_view:
            region = next((r for r in context.area.regions if r.type == 'WINDOW'), None)
            with context.temp_override(region=region):
                bpy.ops.view3d.view_selected(use_all_regions=False)
    return obj


class OBJECT_OT_tpms_implicit_add(Operator):
    bl_idname = 'object.tpms_implicit_add'
    bl_label = '添加隐式 TPMS 设计'
    bl_options = {'REGISTER', 'UNDO'}

    cells: IntProperty(name='单胞数量 XYZ', default=10, min=1, max=64)
    cell_mm: FloatProperty(name='单胞长度 mm', default=2.0, min=0.001)
    thickness_mm: FloatProperty(name='总壁厚 mm（0 = 按公式建议）', default=0, min=0)
    preset: EnumProperty(name='类型', items=tuple(x for x in tpms.PRESET_ITEMS if x[0] != 'CUSTOM'), default='GYROID')

    def execute(self, context):
        try:
            scale = millimeters_per_unit(context.scene)
            d = tpms.new_definition(self.preset, material_mode='DISTANCE_BAND',
                                    cell_size=[self.cell_mm / scale] * 3, cell_count=[self.cells] * 3,
                                    wall_thickness=(self.thickness_mm or tpms.recommended_wall_mm(self.preset, self.cell_mm)) / scale,
                                    samples_per_cell=12)
            create_design(context, from_definition(d, mm_per_unit=scale))
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}

    def invoke(self, context, _event):
        return context.window_manager.invoke_props_dialog(self)

    def draw(self, context):
        for name in ('preset', 'cell_mm', 'cells', 'thickness_mm'):
            self.layout.prop(self, name)
        if self.thickness_mm == 0:
            self.layout.label(text='初始建议壁厚 %.4g mm' % tpms.recommended_wall_mm(self.preset, self.cell_mm))


class OBJECT_OT_tpms_implicit_from_component(Operator):
    bl_idname = 'object.tpms_implicit_from_component'
    bl_label = '建立隐式设计副本'
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return tpms._is_component(context.active_object)

    def execute(self, context):
        source = context.active_object
        try:
            d = tpms.read_definition(source)
            d['definition_id'] = str(uuid.uuid4())
            host = source.get('tpms_host') if d['host_mode'] != 'NONE' else None
            graph = from_definition(d, mm_per_unit=millimeters_per_unit(context.scene),
                                    host=host.name if host else None)
            create_design(context, graph, host=host, name=source.name + ' Implicit', matrix=source.matrix_world)
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_implicit_recommended_wall(Operator):
    bl_idname = 'object.tpms_implicit_recommended_wall'
    bl_label = '使用当前公式的建议壁厚'
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        if not is_design(context.active_object):
            return False
        graph = read_graph(context.active_object)
        settings = graph.get('nt2_settings')
        return (settings is not None and settings['mode'] == 'SHEET' and settings['sides'] == 'CENTER'
                and settings['inputs']['thickness']['kind'] == 'CONSTANT') or bool(graph.get('source_definition'))

    def execute(self, context):
        try:
            obj = context.active_object
            graph = read_graph(obj)
            settings = graph.get('nt2_settings')
            if settings:
                cell = graph.get('mapping_contract', {}).get('minimum_cell_mm', min(settings['cell_size_mm']))
                preset = settings['preset']
            else:
                d = graph['source_definition']
                cell = min(d['cell_size']) * graph['millimeters_per_unit']
                preset = d['preset']
            if preset == 'CUSTOM':
                raise ValueError('Custom formulas require an explicit physical wall')
            wall = tpms.recommended_wall_mm(preset, cell)
            set_thickness(obj, wall)
            self.report({'INFO'}, '已应用建议壁厚 %.4g mm；精算网格后可继续实体编辑' % wall)
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_implicit_action(Operator):
    bl_idname = 'object.tpms_implicit_action'
    bl_label = '隐式设计操作'
    bl_options = {'REGISTER', 'UNDO'}

    action: EnumProperty(items=[(name, label, '') for name, label in (
        ('REBUILD', '重建显示'), ('FINAL', '精算独立网格'), ('CANCEL', '取消计算'),
        ('SECTION', '切换剖面'), ('BIND', '绑定宿主'), ('UNBIND', '解除宿主'))])

    @classmethod
    def poll(cls, context):
        return is_design(context.active_object)

    def execute(self, context):
        obj = context.active_object
        try:
            if self.action == 'CANCEL':
                state = RUNTIMES.get(runtime_key(obj), {})
                if state.get('job'):
                    native.cancel(state['job'])
                    state['cancelled'] = True
                obj['tpms_implicit_status'] = 'CANCELLING'
            elif self.action == 'SECTION':
                obj['tpms_implicit_section'] = not obj.get('tpms_implicit_section', False)
            elif self.action in {'BIND', 'UNBIND'}:
                host = next((item for item in context.selected_objects if item != obj), None) if self.action == 'BIND' else None
                if self.action == 'BIND' and host is None:
                    raise ValueError('Select a closed host and make the implicit design active')
                graph = read_graph(obj)
                d = graph.get('source_definition')
                if d is None and 'nt2_settings' not in graph and 'lattice_settings' not in graph:
                    raise ValueError('Use explicit host-distance nodes for custom field graphs')
                if d is not None:
                    d['host_mode'] = 'FILL' if host else 'NONE'
                previous_host = obj.get('tpms_implicit_host')
                try:
                    if host:
                        from . import tpms_hosts
                        tpms_hosts.identity(host)
                        obj['tpms_implicit_host'] = host
                    elif 'tpms_implicit_host' in obj:
                        del obj['tpms_implicit_host']
                    if 'nt2_settings' in graph:
                        from . import tpms_implicit_design as parameters
                        parameters.rebuild(obj, graph['nt2_settings'])
                    elif 'lattice_settings' in graph:
                        from . import tpms_lattice_design
                        tpms_lattice_design.rebuild_network(obj, graph['lattice_settings'])
                    else:
                        set_graph(obj, from_definition(d, mm_per_unit=graph['millimeters_per_unit'],
                                                   distance_resolution=graph['distance_resolution'],
                                                   host=host.name if host else None,
                                                   material_settings=graph.get('material_contract', {}).get('settings')))
                except Exception:
                    if previous_host is not None:
                        obj['tpms_implicit_host'] = previous_host
                    elif 'tpms_implicit_host' in obj:
                        del obj['tpms_implicit_host']
                    raise
            else:
                request(obj, final=self.action == 'FINAL')
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        for area in context.screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()
        return {'FINISHED'}


class OBJECT_OT_tpms_implicit_manufacture(Operator):
    bl_idname = 'object.tpms_implicit_manufacture'
    bl_label = '交接当前精算网格到制造检查'
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return is_design(context.active_object) and context.active_object.get('tpms_implicit_final_object') is not None

    def execute(self, context):
        try:
            output = context.active_object['tpms_implicit_final_object']
            if final_status(context, output) != 'CURRENT':
                raise ValueError('Precise result is stale; recompute before manufacturing handoff')
            from . import tpms_manufacturing_mesh as controlled
            if bpy.app.background:
                controlled.create(context, output)
            else:
                from . import tpms_manufacturing_jobs as jobs
                jobs.start_mesh(context, output, controlled.options())
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_implicit_finalize(Operator):
    bl_idname = 'object.tpms_implicit_finalize'
    bl_label = '精算隐式设计'
    bl_options = {'REGISTER', 'UNDO'}

    step_mm: FloatProperty(name='最终最大采样步长 mm', default=0.08, min=0.00001, precision=5)
    position_tolerance_mm: FloatProperty(name='两级采样位置差 mm', default=0.05, min=0.000001, precision=5)
    volume_tolerance_percent: FloatProperty(name='两级体积差 %', default=2.0, min=0.00001)

    @classmethod
    def poll(cls, context):
        return is_design(context.active_object)

    def invoke(self, context, event):
        graph = read_graph(context.active_object)
        self.step_mm = graph['final_step'] * graph['millimeters_per_unit']
        if graph['minimum_feature'] > 0:
            self.step_mm = min(self.step_mm, graph['minimum_feature'] * graph['millimeters_per_unit'] / 4)
        settings = graph.get('precision', {})
        self.position_tolerance_mm = settings.get('position_tolerance_mm', 0.05)
        self.volume_tolerance_percent = settings.get('volume_tolerance_percent', 2.0)
        return context.window_manager.invoke_props_dialog(self, width=440)

    def draw(self, context):
        for name in self.__annotations__:
            self.layout.prop(self, name)
        self.layout.label(text='拓扑变化或预算不足会拒绝；目标步长保持不变')
        self.layout.label(text='有限采样对照；实际材料核验在制造交接时执行')

    def execute(self, context):
        original = context.active_object.get(GRAPH_KEY)
        revision = context.active_object.get('tpms_implicit_revision', 0)
        try:
            obj = context.active_object
            graph = read_graph(obj)
            graph['final_step'] = self.step_mm / graph['millimeters_per_unit']
            graph['precision'] = dict(position_tolerance_mm=self.position_tolerance_mm,
                                      volume_tolerance_percent=self.volume_tolerance_percent)
            set_graph(obj, graph, schedule=False)
            request(obj, final=True)
        except Exception as exc:
            if original is not None:
                context.active_object[GRAPH_KEY] = original
                context.active_object['tpms_implicit_revision'] = revision
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class VIEW3D_OT_tpms_implicit_pick(Operator):
    bl_idname = 'view3d.tpms_implicit_pick'
    bl_label = '选取隐式表面（Alt 点击）'
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.area is not None and context.area.type == 'VIEW_3D'

    def invoke(self, context, event):
        from bpy_extras import view3d_utils
        mouse = (event.mouse_region_x, event.mouse_region_y)
        origin = view3d_utils.region_2d_to_origin_3d(context.region, context.region_data, mouse)
        direction = view3d_utils.region_2d_to_vector_3d(context.region, context.region_data, mouse).normalized()
        best, selected = math.inf, None
        for obj in context.visible_objects:
            if not is_design(obj):
                continue
            state = RUNTIMES.get(runtime_key(obj), {})
            if state.get('graph') is None or obj.get('tpms_implicit_status') in {'SOURCE_INVALID', 'SOURCE_STALE'}:
                continue
            try:
                metric_check(obj, read_graph(obj))
                inverse = obj.matrix_world.inverted()
                local_origin, local_direction = inverse @ origin, inverse.to_3x3() @ direction
                eps = 0.004 / read_graph(obj)['millimeters_per_unit']
                hit = None
                if obj.get('tpms_implicit_section'):
                    offset = obj.get('tpms_implicit_section_offset', 0)
                    if local_origin.z > offset:
                        if local_direction.z >= -1e-12:
                            continue
                        local_origin += local_direction * ((offset - local_origin.z) / local_direction.z)
                        sample = native.query(state['graph'], np.asarray([local_origin], dtype=np.float64).tobytes())
                        if np.frombuffer(sample['valid'], dtype=np.uint8)[0] and np.frombuffer(sample['values'], dtype=np.float64)[0] < 0:
                            hit = (tuple(local_origin), None)
                if hit is None:
                    hit = native.ray_cast(state['graph'], local_origin, local_direction, eps)
                if hit is None or (obj.get('tpms_implicit_section') and hit[0][2] > obj.get('tpms_implicit_section_offset', 0) + eps):
                    continue
                distance = (obj.matrix_world @ Vector(hit[0]) - origin).dot(direction)
                if 0 <= distance < best:
                    best, selected = distance, obj
            except (ValueError, RuntimeError):
                continue
        if selected is None:
            return {'PASS_THROUGH'}
        if not event.shift:
            for item in context.selected_objects:
                item.select_set(False)
        selected.select_set(True)
        context.view_layer.objects.active = selected
        context.area.tag_redraw()
        return {'FINISHED'}


class OBJECT_OT_tpms_implicit_edit(Operator):
    bl_idname = 'object.tpms_implicit_edit'
    bl_label = '编辑隐式壁厚'
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}

    thickness_mm: FloatProperty(name='总壁厚 mm', default=0.6, min=0.001)

    @classmethod
    def poll(cls, context):
        try:
            graph = read_graph(context.active_object) if is_design(context.active_object) else {}
            if 'nt2_settings' in graph:
                s = graph['nt2_settings']
                return s['mode'] == 'SHEET' and s['sides'] == 'CENTER' and s['inputs']['thickness']['kind'] == 'CONSTANT'
            return is_design(context.active_object) and any(
                item['id'] == 'half_thickness' for item in read_graph(context.active_object)['nodes'])
        except (ValueError, KeyError):
            return False

    def execute(self, context):
        try:
            set_thickness(context.active_object, self.thickness_mm)
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}

    def invoke(self, context, event):
        self._obj = context.active_object
        self._original = self._obj[GRAPH_KEY]
        self._revision = self._obj['tpms_implicit_revision']
        graph = read_graph(self._obj)
        if 'nt2_settings' in graph:
            current = graph['nt2_settings']['inputs']['thickness']['value'] / graph['millimeters_per_unit']
        else:
            current = next(item['parameters'][0] * 2 for item in graph['nodes'] if item['id'] == 'half_thickness')
        self.thickness_mm = current * graph['millimeters_per_unit']
        self._initial = self.thickness_mm
        self._start_x = event.mouse_x
        self._timer = context.window_manager.event_timer_add(0.02, window=context.window)
        self._pending = None
        self._buffer = ''
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def finish(self, context):
        context.window_manager.event_timer_remove(self._timer)
        context.workspace.status_text_set(None)

    def modal(self, context, event):
        try:
            if self._obj.name not in context.scene.objects:
                self.finish(context)
                return {'CANCELLED'}
            if event.type in {'ESC', 'RIGHTMOUSE'} and event.value == 'PRESS':
                self._obj[GRAPH_KEY] = self._original
                self._obj['tpms_implicit_revision'] = self._revision
                request(self._obj)
                self.finish(context)
                return {'CANCELLED'}
            if event.type in {'RET', 'NUMPAD_ENTER', 'LEFTMOUSE'} and event.value == 'PRESS':
                if self._buffer:
                    set_thickness(self._obj, float(self._buffer))
                elif self._pending is not None:
                    set_thickness(self._obj, self._pending)
                self.finish(context)
                return {'FINISHED'}
            if event.type == 'MOUSEMOVE':
                self._pending = max(0.001, self._initial + (event.mouse_x - self._start_x) * 0.002)
            elif event.type == 'TIMER' and self._pending is not None:
                set_thickness(self._obj, self._pending)
                self.thickness_mm = self._pending
                self._pending = None
            elif event.value == 'PRESS' and event.type in {'BACK_SPACE', 'DEL'}:
                self._buffer = self._buffer[:-1]
            elif event.value == 'PRESS' and event.unicode and event.unicode in '0123456789.eE+-':
                self._buffer += event.unicode
            elif event.type in {'MIDDLEMOUSE', 'WHEELUPMOUSE', 'WHEELDOWNMOUSE'}:
                return {'PASS_THROUGH'}
            context.workspace.status_text_set('隐式壁厚 %.3f mm · 拖动/输入 · Enter 确认 · Esc 恢复 %s' %
                                              (self.thickness_mm, self._buffer))
            context.area.tag_redraw()
            return {'RUNNING_MODAL'}
        except Exception as exc:
            self.report({'WARNING'}, str(exc))
            return {'RUNNING_MODAL'}


class VIEW3D_PT_tpms_implicit(Panel):
    bl_label = 'TPMS · 隐式设计'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        layout = self.layout
        layout.operator('object.tpms_implicit_add')
        if tpms._is_component(context.active_object):
            layout.operator('object.tpms_implicit_from_component')
        obj = context.active_object
        if not is_design(obj):
            return
        layout.label(text=obj.get('tpms_implicit_status', 'WAITING'))
        if obj.get('tpms_implicit_local_view_hint'):
            layout.label(text='已进入局部视图；小键盘 / 返回场景')
        stats = json.loads(obj.get('tpms_implicit_statistics', '{}'))
        fraction = stats.get('sampled_material_fraction', -1)
        if fraction >= 0:
            layout.label(text='有限采样材料占比 %.1f%%' % (fraction*100))
        if fraction >= .98:
            layout.label(text='孔隙接近封满：请减小壁厚或增大单胞', icon='ERROR')
            if OBJECT_OT_tpms_implicit_recommended_wall.poll(context):
                layout.operator('object.tpms_implicit_recommended_wall')
        elif fraction == 0:
            layout.label(text='采样未发现材料：请检查参数并精算复核', icon='ERROR')
        layout.label(text='图版本 %d / 显示 %d / 精算 %d' % (
            obj.get('tpms_implicit_revision', 0), obj.get('tpms_implicit_display_revision', -1),
            obj.get('tpms_implicit_final_revision', -1)))
        if any(n['id'] == 'half_thickness' for n in read_graph(obj)['nodes']):
            layout.operator('object.tpms_implicit_edit')
        layout.label(text='隐式对象保留边框；编辑实体请先精算网格')
        if context.mode == 'EDIT_MESH':
            layout.label(text='当前编辑边框；Tab 返回隐式设计视图')
        layout.label(text='Alt 点击表面选取；边框可常规选取')
        for action, label in (('SECTION', '切换 Z 剖面'), ('REBUILD', '重建隐式显示'),
                              ('BIND', '绑定选中宿主'), ('UNBIND', '解除宿主'),
                              ('CANCEL', '取消计算')):
            layout.operator('object.tpms_implicit_action', text=label).action = action
        layout.operator('object.tpms_implicit_finalize')
        if obj.get('tpms_implicit_final_object') is not None:
            layout.operator('object.tpms_implicit_manufacture')
        layout.label(text='预览为距离采样近似；生产检查独立执行')
        if obj.get('tpms_implicit_error'):
            layout.label(text=obj['tpms_implicit_error'][:65], icon='ERROR')


def clear():
    if native:
        for state in RUNTIMES.values():
            if state.get('job'):
                native.cancel(state['job'])
                RETIRED.append(state['job'])
    RUNTIMES.clear()
    RESOURCE_CACHE.clear()
    HOST_SIGNATURE_CACHE.clear()
    if RETIRED and not bpy.app.timers.is_registered(poll):
        bpy.app.timers.register(poll, first_interval=0.01, persistent=True)


@persistent
def load_pre(_):
    clear()


@persistent
def load_post(_):
    if not native:
        return
    for obj in identity_objects(bpy.context.scene):
        if is_design(obj):
            try:
                request(obj)
            except Exception as exc:
                obj['tpms_implicit_status'] = 'FAILED_PREVIOUS_RETAINED'
                obj['tpms_implicit_error'] = str(exc)
    from . import tpms_implicit_view
    tpms_implicit_view.ensure_draw()


@persistent
def undo_post(_):
    HOST_SIGNATURE_CACHE.clear()
    load_post(None)


@persistent
def dependency_update(scene, depsgraph):
    if native is None:
        return
    for obj in identity_objects(scene):
        if runtime_key(obj) not in RUNTIMES:
            RUNTIMES[runtime_key(obj)] = dict(name=obj.name, source_dirty=True, update_after=time.perf_counter() + 0.05)
    changed = {update.id.original for update in depsgraph.updates
               if update.is_updated_geometry or update.is_updated_transform}
    for identifier, state in tuple(RUNTIMES.items()):
        obj = object_for(identifier, state)
        if obj is None or not is_design(obj):
            if state.get('job'):
                native.cancel(state['job'])
                RETIRED.append(state['job'])
            RUNTIMES.pop(identifier, None)
            continue
        host = obj.get('tpms_implicit_host')
        try:
            graph = read_graph(obj)
        except (ValueError, KeyError):
            obj['tpms_implicit_status'] = 'SOURCE_INVALID'
            continue
        missing = any(item.get('resource') == 'HOST' for item in graph['nodes']) and host is None
        host_changed = host is not None and (host in changed or host.data in changed)
        if host_changed:
            HOST_SIGNATURE_CACHE.pop(host.as_pointer(), None)
        units_changed = not math.isclose(graph['millimeters_per_unit'], millimeters_per_unit(scene), rel_tol=1e-7)
        transform_changed = obj in changed and state.get('token') and state['token'][3] != encode([list(row) for row in obj.matrix_world])
        if missing or units_changed:
            obj['tpms_implicit_status'] = 'SOURCE_INVALID'
            obj['tpms_implicit_checks_current'] = False
            obj['tpms_implicit_error'] = 'Host removed or scene units changed; explicit rebind required'
            if state.get('job'):
                native.cancel(state['job'])
        elif host_changed or transform_changed:
            obj['tpms_implicit_status'] = 'SOURCE_STALE'
            obj['tpms_implicit_checks_current'] = False
            state['source_dirty'] = True
            state['update_after'] = time.perf_counter() + 0.05
            if not bpy.app.timers.is_registered(poll):
                bpy.app.timers.register(poll, first_interval=0.05)
    if (RETIRED or any(state.get('source_dirty') for state in RUNTIMES.values())) and not bpy.app.timers.is_registered(poll):
        bpy.app.timers.register(poll, first_interval=0.05)


def register():
    for handlers, function in ((bpy.app.handlers.load_pre, load_pre), (bpy.app.handlers.load_post, load_post),
                               (bpy.app.handlers.depsgraph_update_post, dependency_update),
                               (bpy.app.handlers.undo_post, undo_post), (bpy.app.handlers.redo_post, undo_post)):
        if function not in handlers:
            handlers.append(function)
    from . import tpms_implicit_view
    tpms_implicit_view.ensure_draw()
    config = bpy.context.window_manager.keyconfigs.addon
    if config is not None:
        keymap = config.keymaps.new(name='3D View', space_type='VIEW_3D')
        item = keymap.keymap_items.new('view3d.tpms_implicit_pick', 'LEFTMOUSE', 'PRESS', alt=True)
        KEYMAPS.append((keymap, item))


def unregister():
    clear()
    for keymap, item in KEYMAPS:
        keymap.keymap_items.remove(item)
    KEYMAPS.clear()
    for handlers, function in ((bpy.app.handlers.load_pre, load_pre), (bpy.app.handlers.load_post, load_post),
                               (bpy.app.handlers.depsgraph_update_post, dependency_update),
                               (bpy.app.handlers.undo_post, undo_post), (bpy.app.handlers.redo_post, undo_post)):
        if function in handlers:
            handlers.remove(function)
    from . import tpms_implicit_view
    tpms_implicit_view.remove_draw()


classes = (OBJECT_OT_tpms_implicit_add, OBJECT_OT_tpms_implicit_from_component,
           OBJECT_OT_tpms_implicit_recommended_wall,
           OBJECT_OT_tpms_implicit_action, OBJECT_OT_tpms_implicit_manufacture, OBJECT_OT_tpms_implicit_finalize,
           VIEW3D_OT_tpms_implicit_pick,
           OBJECT_OT_tpms_implicit_edit, VIEW3D_PT_tpms_implicit)
