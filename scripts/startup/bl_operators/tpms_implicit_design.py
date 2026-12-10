# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""NT2 parameter contracts, reusable graph templates and editing adapters.

Python owns persistence and Blender IDs. Formula evaluation, distance reconstruction,
bounded maps, grid smoothing, calibration sampling and geometry run in C++.
"""

import copy
import hashlib
import json
import math
import uuid
from pathlib import Path

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty, StringProperty
from bpy.types import Operator, Panel

from . import tpms
from . import tpms_implicit as core

FORMULA_VERSION = 'nodal-v1'
LIBRARY_KEY = 'tpms_implicit_templates_v1'
INPUT_NAMES = ('thickness', 'offset', 'minus', 'plus', 'level', 'band', 'porosity')
LENGTH_INPUTS = {'thickness', 'offset', 'minus', 'plus'}
PORT_ITEMS = [(x, x, '') for x in INPUT_NAMES]
PRESETS = tuple(x for x in tpms.PRESET_ITEMS if x[0] != 'CUSTOM')
CALIBRATIONS = {}
LIBRARY_CACHE = {}


def digest(value):
    return hashlib.sha256(core.encode(value).encode('utf8')).hexdigest()


def constant(value):
    return dict(kind='CONSTANT', value=float(value))


def defaults(preset='GYROID', **values):
    wall = tpms.recommended_wall_mm(preset, min(values.get('cell_size_mm', [2.0]*3)))
    result = dict(version=1, preset='SCHWARZ_D' if preset == 'DIAMOND' else preset,
                  cell_size_mm=[2.0]*3, cell_count=[10]*3, phase=[0.0]*3,
                  mode='SHEET', sides='CENTER', caps=True, shell_mm=0.0, overlap_mm=0.1,
                  distance_resolution=32, final_step_mm=0.08, blend_radius_mm=0.,
                  inputs=dict(thickness=constant(wall), offset=constant(0), minus=constant(wall/2),
                              plus=constant(wall/2), level=constant(0), band=constant(0.35),
                              porosity=constant(0.7)))
    result.update(copy.deepcopy(values))
    if 'final_step_mm' not in values and result['mode'] == 'SHEET':
        feature = (field_bounds(result['inputs']['minus'])[0]+field_bounds(result['inputs']['plus'])[0]
                   if result['sides'] == 'TWO_SIDED' else field_bounds(result['inputs']['thickness'])[0])
        result['final_step_mm'] = min(result['final_step_mm'], feature/4)
    return result


def finite(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(label + ' must be a finite number')
    return float(value)


def field_bounds(field):
    kind = field.get('kind')
    if kind == 'CONSTANT':
        v = finite(field['value'], 'constant')
        return v, v
    if kind == 'BLEND':
        a, b = field_bounds(field['a']), field_bounds(field['b'])
        weight = field_bounds(field['weight'])
        if weight[0] < 0 or weight[1] > 1:
            raise ValueError('Blend weight must remain in [0,1]')
        return min(a[0], b[0]), max(a[1], b[1])
    if kind == 'LINEAR':
        a, b = field_bounds(field['a']), field_bounds(field['b'])
        wa, wb = finite(field['wa'], 'field coefficient'), finite(field['wb'], 'field coefficient')
        aa, bb = sorted(v*wa for v in a), sorted(v*wb for v in b)
        return aa[0]+bb[0], aa[1]+bb[1]
    if kind not in {'POSITION', 'DISTANCE', 'HOST_DISTANCE', 'GRID'}:
        raise ValueError('Unknown parameter-field kind: ' + str(kind))
    lo, hi = [finite(x, 'output range') for x in field['output_range']]
    a, b = [finite(x, 'input range') for x in field['input_range']]
    if b <= a:
        raise ValueError('Parameter field needs a strictly increasing input range')
    if kind == 'GRID':
        grid = field['grid']
        shape = grid['size']
        if len(shape) != 3 or any(type(n) is not int or not 2 <= n <= 512 for n in shape):
            raise ValueError('Imported scalar grid needs three integer dimensions in [2,512]')
        if len(grid['values']) != math.prod(shape):
            raise ValueError('Imported scalar grid values disagree with its ZYX dimensions')
        for value in grid['values']:
            finite(value, 'imported scalar grid')
        for key in ('origin_mm', 'step_mm'):
            if len(grid[key]) != 3:
                raise ValueError('Grid origin and step require XYZ')
            for value in grid[key]:
                finite(value, key)
        if min(grid['step_mm']) <= 0:
            raise ValueError('Grid spacing must be positive')
    if kind == 'DISTANCE':
        if len(field.get('center_mm', [0]*3)) != 3 or finite(field.get('radius_mm', 1), 'radius') <= 0:
            raise ValueError('Distance sphere needs an XYZ center and positive radius')
    return min(lo, hi), max(lo, hi)


def validate(settings):
    s = copy.deepcopy(settings)
    if s.get('version') != 1 or s['preset'] not in tpms.PRESET_EXPRESSIONS:
        raise ValueError('Unsupported design/formula version')
    if s['mode'] not in {'SHEET', 'FIELD_BAND', 'DENSITY'} or s['sides'] not in {'CENTER', 'TWO_SIDED'}:
        raise ValueError('Unsupported material/side mode')
    for key in ('cell_size_mm', 'cell_count', 'phase'):
        if len(s[key]) != 3:
            raise ValueError(key + ' needs XYZ')
        for v in s[key]:
            finite(v, key)
    if min(s['cell_size_mm']) <= 0 or any(type(v) is not int or not 1 <= v <= 64 for v in s['cell_count']):
        raise ValueError('Invalid cell size/count')
    if 'domain_size_mm' in s:
        domain = s['domain_size_mm']
        if (not isinstance(domain, (list, tuple)) or len(domain) != 3 or
                any(finite(v, 'domain_size_mm') <= 0 for v in domain)):
            raise ValueError('Design domain needs three positive millimeter dimensions')
    if type(s['distance_resolution']) is not int or not 8 <= s['distance_resolution'] <= 128:
        raise ValueError('Distance resolution must be an integer in [8,128]')
    # The same distance reconstruction is used by calibration and final extraction.
    # A coarse display calibration must never be silently applied to a finer final source.
    if s['mode'] == 'DENSITY':
        s['distance_resolution'] = max(64, s['distance_resolution'])
    for name in INPUT_NAMES:
        bounds = field_bounds(s['inputs'][name])
        if name in {'thickness', 'band'} and bounds[0] <= 0:
            raise ValueError(name + ' must remain strictly positive')
        if name in {'minus', 'plus'} and bounds[0] < 0:
            raise ValueError('Two-sided lengths must be nonnegative')
        if name == 'porosity' and (bounds[0] <= 0 or bounds[1] >= 1):
            raise ValueError('Porosity must remain strictly between zero and one')
    if s['sides'] == 'TWO_SIDED' and field_bounds(s['inputs']['minus'])[0] + field_bounds(s['inputs']['plus'])[0] <= 0:
        raise ValueError('Two-sided total thickness must stay positive')
    if s['mode'] == 'DENSITY' and s['sides'] != 'CENTER':
        raise ValueError('Density and direct two-sided thickness are exclusive modes')
    s.setdefault('blend_radius_mm', 0.)
    for key in ('shell_mm', 'overlap_mm', 'final_step_mm', 'blend_radius_mm'):
        if finite(s[key], key) < 0 or key == 'final_step_mm' and s[key] == 0:
            raise ValueError('Invalid ' + key)
    return s


class Builder:
    def __init__(self, mm_per_unit):
        self.mm = mm_per_unit
        self.nodes = []

    def add(self, name, op, type_name, inputs=(), parameters=(), **kw):
        self.nodes.append(core.node(name, op, type_name, inputs, parameters, **kw))
        return name

    def field(self, name, value, type_name='SCALAR', depth=0):
        if depth > 8:
            raise ValueError('Parameter-field nesting budget exceeded')
        field_bounds(value)
        scale = 1/self.mm if type_name == 'LENGTH' else 1
        kind = value['kind']
        if kind == 'CONSTANT':
            return self.add(name, 'CONSTANT', type_name, parameters=[value['value']*scale])
        if kind == 'BLEND':
            a = self.field(name+'_a', value['a'], type_name, depth+1)
            b = self.field(name+'_b', value['b'], type_name, depth+1)
            w = self.field(name+'_weight', value['weight'], 'SCALAR', depth+1)
            return self.add(name, 'MIX', type_name, [a, b, w])
        if kind == 'LINEAR':
            a = self.field(name+'_a', value['a'], type_name, depth+1)
            b = self.field(name+'_b', value['b'], type_name, depth+1)
            wa = self.add(name+'_wa', 'CONSTANT', 'SCALAR', parameters=[value['wa']])
            wb = self.add(name+'_wb', 'CONSTANT', 'SCALAR', parameters=[value['wb']])
            aa = self.add(name+'_scaled_a', 'MULTIPLY', type_name, [a, wa])
            bb = self.add(name+'_scaled_b', 'MULTIPLY', type_name, [b, wb])
            return self.add(name, 'ADD', type_name, [aa, bb])
        spatial = kind in {'POSITION', 'DISTANCE', 'HOST_DISTANCE'}
        if kind == 'POSITION':
            axis = value.get('axis', 2)
            if type(axis) is not int or axis not in (0, 1, 2):
                raise ValueError('Position axis must be 0,1,2')
            position = self.add(name+'_position', 'POSITION', 'VECTOR')
            source = self.add(name+'_source', 'COMPONENT', 'LENGTH', [position], [axis])
        elif kind == 'DISTANCE':
            center = [finite(v, 'distance center')/self.mm for v in value.get('center_mm', [0]*3)]
            radius = finite(value.get('radius_mm', 1), 'distance radius')/self.mm
            source = self.add(name+'_source', 'SPHERE', 'DISTANCE', parameters=[*center, radius])
        elif kind == 'HOST_DISTANCE':
            source = 'host_distance'
        else:
            grid = copy.deepcopy(value['grid'])
            grid['origin'] = [v/self.mm for v in grid['origin_mm']]
            grid['step'] = [v/self.mm for v in grid['step_mm']]
            del grid['origin_mm'], grid['step_mm']
            iterations = value.get('smooth_iterations', 0)
            if type(iterations) is not int or not 0 <= iterations <= 16:
                raise ValueError('Smoothing iterations must be an integer in [0,16]')
            source = self.add(name+'_source', 'GRID', 'SCALAR', parameters=[iterations], grid=grid,
                              source_key=digest(value['grid']))
        a, b = value['input_range']
        lo, hi = value['output_range']
        return self.add(name, 'PARAMETER_MAP', type_name, [source],
                        [a/self.mm if spatial else a, b/self.mm if spatial else b,
                         lo*scale, hi*scale, int(bool(value.get('smooth', True)))])


def calibration_key(settings):
    s = validate(settings)
    if s.get('mapping'):
        raise ValueError('Mapped cell density needs a separate physical-space calibration')
    if s['inputs']['level']['kind'] != 'CONSTANT' or s['inputs']['offset']['kind'] != 'CONSTANT':
        raise ValueError('Density calibration v1 requires constant formula level and physical offset')
    return dict(formula=s['preset'], expression=tpms.PRESET_EXPRESSIONS[s['preset']],
                formula_version=FORMULA_VERSION, period_radians=math.tau,
                cell_size_mm=s['cell_size_mm'], phase=s['phase'],
                level=s['inputs']['level']['value'], offset_mm=s['inputs']['offset']['value'],
                mapping='CARTESIAN_FIXED', distance_resolution=s['distance_resolution'],
                material='PHYSICAL_DISTANCE_CENTER_SHEET', units='mm')


def make_calibration(settings, resolution=40, knots=65):
    """Finite midpoint volume calibration, explicitly separate from global porosity."""
    key = calibration_key(settings)
    cache_key = digest([key, resolution, knots])
    if cache_key in CALIBRATIONS:
        return copy.deepcopy(CALIBRATIONS[cache_key])
    b = Builder(1.0)
    size = key['cell_size_mm']
    b.add('formula', key['formula'], 'SCALAR', parameters=[*(math.tau/x for x in size),
          *key['phase'], key['level']])
    b.add('distance', 'SURFACE_DISTANCE', 'LENGTH', ['formula'], [*size, key['distance_resolution']])
    b.add('offset', 'CONSTANT', 'LENGTH', parameters=[key['offset_mm']])
    b.add('center', 'SUBTRACT', 'LENGTH', ['distance', 'offset'])
    b.add('magnitude', 'ABS', 'LENGTH', ['center'])
    graph = dict(schema_version=1, graph_id='density-calibration', nodes=b.nodes, root='magnitude',
                 minimum=[-x/2 for x in size], maximum=[x/2 for x in size],
                 millimeters_per_unit=1.0, clip=False)
    handle = core.native.compile(graph)
    table = core.native.calibrate(handle, resolution, knots)
    reference = core.native.calibrate(handle, min(128, resolution+13), knots)
    error = max(abs(a-b) for a,b in zip(table[1::2], reference[1::2]))
    result = dict(version=1, key=key, table=table, resolution=resolution,
                  comparison_resolution=min(128, resolution+13),
                  sampled_half_width_delta_mm=error, certified_global_porosity=False,
                  scope='local periodic cell; graded fields use a local approximation')
    result['signature'] = digest(result)
    CALIBRATIONS[cache_key] = result
    return copy.deepcopy(result)


def checked_calibration(settings, record):
    if not record or record.get('key') != calibration_key(settings):
        raise ValueError('Density calibration is missing or inapplicable to this formula/size/level/offset/mapping')
    unsigned = {k:v for k,v in record.items() if k != 'signature'}
    if record.get('signature') != digest(unsigned):
        raise ValueError('Density calibration content changed; recalibrate')
    return record


def density_source_signature(graph):
    nodes = {n['id']:n for n in graph['nodes']}
    selected = set()
    def visit(identifier):
        if identifier in selected:
            return
        selected.add(identifier)
        for source in nodes[identifier]['inputs']:
            visit(source)
    for identifier in ('surface_distance', 'offset', 'half_thickness'):
        if identifier == 'half_thickness':
            # The lookup input is editable; its curve and source-distance contract are frozen.
            continue
        visit(identifier)
    return digest(dict(source=[nodes[n] for n in sorted(selected)],
                       curve=nodes['half_thickness']['curve'], mm=graph['millimeters_per_unit']))


def validate_density_source(graph):
    if graph.get('density_calibration'):
        if graph.get('density_source_signature') != density_source_signature(graph):
            raise ValueError('Density source/formula/offset/table changed in the field graph; recalibration is required')


def build(settings, *, mm_per_unit=1.0, host=None, calibration=None, graph_id=None):
    s = validate(settings)
    if s.get('mapping'):
        from . import tpms_lattice_design
        return tpms_lattice_design.build_mapped(s, mm_per_unit=mm_per_unit, host=host,
                                               calibration=calibration, graph_id=graph_id)
    mm = finite(mm_per_unit, 'millimeters per unit')
    if mm <= 0:
        raise ValueError('Millimeters per unit must be positive')
    b = Builder(mm)
    size = [x/mm for x in s['cell_size_mm']]
    half = ([x/(2*mm) for x in s['domain_size_mm']] if 'domain_size_mm' in s else
            [a*n/2 for a,n in zip(size, s['cell_count'])])
    def check_domain(field):
        if field['kind'] in {'BLEND', 'LINEAR'}:
            for name in (('a', 'b', 'weight') if field['kind'] == 'BLEND' else ('a', 'b')):
                check_domain(field[name])
        elif field['kind'] == 'HOST_DISTANCE' and not host:
            raise ValueError('A host-distance parameter field requires a bound host')
        elif field['kind'] == 'GRID':
            grid = field['grid']
            for axis in range(3):
                if (grid['origin_mm'][axis] > -half[axis]*mm + 1e-8 or
                        grid['origin_mm'][axis] + grid['step_mm'][axis]*(grid['size'][axis]-1) < half[axis]*mm - 1e-8):
                    raise ValueError('Imported scalar grid must cover the complete design domain; extrapolation is disabled')
    active = ['level', 'band'] if s['mode'] == 'FIELD_BAND' else (
        ['level', 'minus', 'plus'] if s['sides'] == 'TWO_SIDED' else
        ['level', 'offset', 'porosity' if s['mode'] == 'DENSITY' else 'thickness'])
    for name in active:
        check_domain(s['inputs'][name])
    if host:
        b.add('host_distance', 'MESH_DISTANCE', 'LENGTH', parameters=[0,0,0,s['distance_resolution']],
              resource='HOST', source_key=str(host))
    level = b.field('level', s['inputs']['level'])
    b.add('base_formula', s['preset'], 'SCALAR', parameters=[*(math.tau/x for x in size), *s['phase']])
    b.add('formula', 'SUBTRACT', 'SCALAR', ['base_formula', level])
    minimum_feature = 0
    if s['mode'] == 'FIELD_BAND':
        band = b.field('band', s['inputs']['band'])
        b.add('magnitude', 'ABS', 'SCALAR', ['formula'])
        b.add('indicator', 'SUBTRACT', 'SCALAR', ['magnitude', band])
        root = b.add('material', 'REGION_FROM_SCALAR', 'REGION', ['indicator'], [min(size)/math.tau])
    else:
        # A constant level stays inside the verified preset to preserve periodic caching.
        if s['inputs']['level']['kind'] == 'CONSTANT':
            b.nodes = [n for n in b.nodes if n['id'] not in {'formula','base_formula'}]
            b.add('formula', s['preset'], 'SCALAR', [level], parameters=[*(math.tau/x for x in size),
                  *s['phase']])
            period = size
        else:
            period = [0,0,0]
        b.add('surface_distance', 'SURFACE_DISTANCE', 'LENGTH', ['formula'], [*period,s['distance_resolution']])
        if s['sides'] == 'TWO_SIDED':
            b.field('minus', s['inputs']['minus'], 'LENGTH')
            lower = b.add('lower', 'NEGATE', 'LENGTH', ['minus'])
            upper = b.field('plus', s['inputs']['plus'], 'LENGTH')
            minimum_feature = (field_bounds(s['inputs']['minus'])[0]+field_bounds(s['inputs']['plus'])[0])/mm
        else:
            offset = b.field('offset', s['inputs']['offset'], 'LENGTH')
            if s['mode'] == 'DENSITY':
                record = checked_calibration(s, calibration)
                b.field('porosity', s['inputs']['porosity'])
                b.add('one', 'CONSTANT', 'SCALAR', parameters=[1])
                b.add('density', 'SUBTRACT', 'SCALAR', ['one','porosity'])
                table = [v/mm if i%2 else v for i,v in enumerate(record['table'])]
                thickness = b.add('half_thickness', 'LOOKUP', 'LENGTH', ['density'], curve=table)
                pmax = field_bounds(s['inputs']['porosity'])[1]
                rho = 1-pmax
                import numpy as np
                minimum_feature = 2*float(np.interp(rho, table[::2], table[1::2]))
            else:
                total = b.field('thickness', s['inputs']['thickness'], 'LENGTH')
                b.add('half', 'CONSTANT', 'SCALAR', parameters=[0.5])
                thickness = b.add('half_thickness', 'MULTIPLY', 'LENGTH', [total,'half'])
                minimum_feature = field_bounds(s['inputs']['thickness'])[0]/mm
            lower = b.add('lower', 'SUBTRACT', 'LENGTH', [offset, thickness])
            upper = b.add('upper', 'ADD', 'LENGTH', [offset, thickness])
        root = b.add('material', 'SHEET', 'REGION', ['surface_distance', lower, upper])
    from . import tpms_material
    core_feature_mm = minimum_feature*mm
    material_values = dict(s, **s.get('material', {}))
    material_values.update(skin_thickness_mm=s['shell_mm'], overlap_mm=s['overlap_mm'],
                           blend_radius_mm=s['blend_radius_mm'])
    root, material = tpms_material.compose(b.nodes, root, host, material_values, mm, core_feature_mm)
    if host and material['skin_thickness_mm']:
        minimum_feature = min(minimum_feature, material['skin_thickness_mm']/mm) if minimum_feature else material['skin_thickness_mm']/mm
    graph = dict(schema_version=1, graph_id=graph_id or str(uuid.uuid4()), root=root, nodes=b.nodes,
                 minimum=[-x for x in half], maximum=half, millimeters_per_unit=mm,
                 minimum_feature=minimum_feature, clip=bool(s['caps']),
                 final_step=s['final_step_mm']/mm, distance_resolution=s['distance_resolution'],
                 source_kind='NT2_TPMS', nt2_settings=s,
                 formula_contract=dict(version=FORMULA_VERSION, expression=tpms.PRESET_EXPRESSIONS[s['preset']],
                                       period_radians=math.tau, phase=s['phase'], nodal_approximation=True))
    if s['mode'] == 'DENSITY':
        graph['density_calibration'] = copy.deepcopy(calibration)
        graph['density_source_signature'] = density_source_signature(graph)
    tpms_material.attach_contract(graph, material)
    graph['material_contract']['core_minimum_feature_mm'] = core_feature_mm
    return graph


def convert_sides(settings, target):
    s = validate(settings)
    if s['mode'] != 'SHEET' or target not in {'CENTER', 'TWO_SIDED'}:
        raise ValueError('Equivalent side conversion requires direct physical sheet mode')
    if s['sides'] == target:
        return s
    def linear(a, b, wa, wb):
        if a['kind'] == b['kind'] == 'CONSTANT':
            return constant(a['value']*wa+b['value']*wb)
        return dict(kind='LINEAR', a=copy.deepcopy(a), b=copy.deepcopy(b), wa=wa, wb=wb)
    p = s['inputs']
    if target == 'TWO_SIDED':
        p['minus'] = linear(p['thickness'], p['offset'], .5, -1)
        p['plus'] = linear(p['thickness'], p['offset'], .5, 1)
    else:
        p['thickness'] = linear(p['minus'], p['plus'], 1, 1)
        p['offset'] = linear(p['plus'], p['minus'], .5, -.5)
    s['sides'] = target
    # An offset sheet entirely to one side cannot be represented by two nonnegative
    # distances about the original reference. Reject rather than change geometry.
    return validate(s)


def rebuild(obj, settings, *, calibration=None, schedule=True):
    old = core.read_graph(obj)
    graph = build(settings, mm_per_unit=old['millimeters_per_unit'],
                  host=obj.get('tpms_implicit_host').name if obj.get('tpms_implicit_host') else None,
                  calibration=calibration or old.get('density_calibration'), graph_id=old['graph_id'])
    for key in ('template_binding', 'precision'):
        if key in old:
            graph[key] = copy.deepcopy(old[key])
    if 'template_binding' in graph:
        previous = old['nt2_settings']
        structural = set(settings) - {'inputs', 'final_step_mm'}
        if any(previous.get(k) != settings[k] for k in structural):
            graph.pop('template_binding')
        else:
            for name in INPUT_NAMES:
                if previous['inputs'][name] != settings['inputs'][name]:
                    graph['template_binding']['overrides'][name] = copy.deepcopy(settings['inputs'][name])
    core.set_graph(obj, graph, schedule=schedule)
    return graph


def set_input(obj, name, field, *, schedule=True):
    graph = core.read_graph(obj)
    if name not in INPUT_NAMES or 'nt2_settings' not in graph:
        raise ValueError('Design has no such named input')
    s = graph['nt2_settings']
    if s['mode'] == 'DENSITY' and name in {'thickness','minus','plus'}:
        raise ValueError('Density mode is exclusive with direct thickness input; switch material mode first')
    s['inputs'][name] = copy.deepcopy(field)
    return rebuild(obj, s, schedule=schedule)


def library(scene=None):
    scene = scene or bpy.context.scene
    text = scene.get(LIBRARY_KEY, '{"version":1,"templates":{},"subgraphs":{}}')
    cached = LIBRARY_CACHE.get(scene.as_pointer())
    if cached and cached[0] == text:
        return copy.deepcopy(cached[1])
    result = json.loads(text)
    if result.get('version') != 1:
        raise ValueError('Unsupported implicit template library version')
    LIBRARY_CACHE.clear()
    LIBRARY_CACHE[scene.as_pointer()] = (text, result, {k:digest(v) for k,v in result['templates'].items()})
    return copy.deepcopy(result)


def write_library(value, scene=None):
    text = core.encode(value)
    if len(text.encode('utf8')) > core.MAX_SERIALIZED_BYTES:
        raise ValueError('Template library exceeds storage budget')
    (scene or bpy.context.scene)[LIBRARY_KEY] = text


def binding_check(obj, graph):
    binding = graph.get('template_binding')
    if binding:
        scene = bpy.context.scene
        cached = LIBRARY_CACHE.get(scene.as_pointer())
        if not cached or cached[0] != scene.get(LIBRARY_KEY, ''):
            library(scene)
            cached = LIBRARY_CACHE[scene.as_pointer()]
        if cached[2].get(binding['id']) != binding['signature']:
            raise ValueError('Shared design template was removed or changed; synchronize or detach explicitly')


def save_template(obj, name):
    graph = core.read_graph(obj)
    if 'nt2_settings' not in graph:
        raise ValueError('Template inputs require an NT2 parameter design')
    data = library()
    identifier = str(uuid.uuid4())
    graph.pop('template_binding', None)
    data['templates'][identifier] = dict(name=name, graph=graph,
        host_required=any(n.get('resource') == 'HOST' for n in graph['nodes']),
        section=[obj.get('tpms_implicit_section', False), obj.get('tpms_implicit_section_offset', 0.0)],
        display_tolerance_mm=obj.get('tpms_implicit_display_tolerance_mm', 0.004),
        named_inputs={name:dict(type='LENGTH_MM' if name in LENGTH_INPUTS else 'SCALAR',
                               default=copy.deepcopy(graph['nt2_settings']['inputs'][name])) for name in INPUT_NAMES})
    write_library(data)
    graph['template_binding'] = dict(id=identifier, signature=digest(data['templates'][identifier]), overrides={})
    core.set_graph(obj, graph)
    return identifier


def instantiate(identifier, *, host=None, overrides=None, name=None):
    record = library()['templates'].get(identifier)
    if record is None:
        raise ValueError('Template does not exist')
    if record['host_required'] and host is None:
        raise ValueError('This template requires an explicitly selected host')
    base = record['graph']
    settings = copy.deepcopy(base['nt2_settings'])
    overrides = copy.deepcopy(overrides or {})
    if set(overrides)-set(INPUT_NAMES):
        raise ValueError('Unknown named template override')
    settings['inputs'].update(overrides)
    graph = build(settings, mm_per_unit=base['millimeters_per_unit'], host=host.name if host else None,
                  calibration=base.get('density_calibration'))
    graph['template_binding'] = dict(id=identifier, signature=digest(record), overrides=overrides)
    obj = core.create_design(bpy.context, graph, host=host, name=name or record['name']+' Instance')
    if 'section' in record:
        obj['tpms_implicit_section'], obj['tpms_implicit_section_offset'] = record['section']
    obj['tpms_implicit_display_tolerance_mm'] = record.get('display_tolerance_mm', 0.004)
    return obj


def update_template(obj):
    graph = core.read_graph(obj)
    binding = graph.get('template_binding')
    if not binding:
        raise ValueError('Save a shared template first')
    data = library()
    record = data['templates'][binding['id']]
    base = copy.deepcopy(graph)
    base.pop('template_binding', None)
    record['graph'] = base
    record['section'] = [obj.get('tpms_implicit_section', False), obj.get('tpms_implicit_section_offset', 0.0)]
    record['display_tolerance_mm'] = obj.get('tpms_implicit_display_tolerance_mm', 0.004)
    record['named_inputs'] = {name:dict(type='LENGTH_MM' if name in LENGTH_INPUTS else 'SCALAR',
                                      default=copy.deepcopy(base['nt2_settings']['inputs'][name])) for name in INPUT_NAMES}
    signature = digest(record)
    # Build every instance before mutating any instance or library.
    pending = []
    for target in bpy.context.scene.objects:
        if not core.is_design(target):
            continue
        old = json.loads(target[core.GRAPH_KEY])
        link = old.get('template_binding')
        if not link or link['id'] != binding['id']:
            continue
        overrides = {} if target == obj else copy.deepcopy(link['overrides'])
        settings = copy.deepcopy(base['nt2_settings'])
        settings['inputs'].update(overrides)
        host = target.get('tpms_implicit_host')
        if record['host_required'] and host is None:
            raise ValueError('A shared instance has lost its required host')
        new = build(settings, mm_per_unit=old['millimeters_per_unit'], host=host.name if host else None,
                    calibration=base.get('density_calibration'), graph_id=old['graph_id'])
        new['template_binding'] = dict(id=binding['id'], signature=signature, overrides=overrides)
        core.metric_check(target, {k:v for k,v in new.items() if k != 'template_binding'})
        core.encode(new)
        pending.append((target,new))
    previous_library = bpy.context.scene.get(LIBRARY_KEY)
    snapshots = [(target, target[core.GRAPH_KEY], target.get('tpms_implicit_revision', 0)) for target, _ in pending]
    try:
        write_library(data)
        for target,new in pending:
            core.set_graph(target, new, schedule=False)
        for target,_ in pending:
            core.request(target)
    except Exception:
        if previous_library is None:
            del bpy.context.scene[LIBRARY_KEY]
        else:
            bpy.context.scene[LIBRARY_KEY] = previous_library
        for target,text,revision in snapshots:
            core.set_graph(target, json.loads(text), schedule=False)
            target['tpms_implicit_revision'] = revision
            target['tpms_implicit_status'] = 'DISPLAY_STALE'
            state = core.RUNTIMES.get(core.runtime_key(target), {})
            if state.get('job'):
                core.native.cancel(state['job'])
        raise


def detach(obj):
    graph = json.loads(obj[core.GRAPH_KEY])
    graph.pop('template_binding', None)
    core.set_graph(obj, graph)


def save_subgraph(obj, name, output=None):
    graph = core.read_graph(obj)
    output = output or graph['root']
    nodes = {n['id']:n for n in graph['nodes']}
    closure = set()
    def visit(identifier):
        if identifier in closure:
            return
        if identifier not in nodes:
            raise ValueError('Unknown subgraph output')
        closure.add(identifier)
        for dependency in nodes[identifier]['inputs']:
            visit(dependency)
    visit(output)
    selected = [copy.deepcopy(n) for n in graph['nodes'] if n['id'] in closure]
    if any(n.get('resource') for n in selected):
        raise ValueError('Reusable subgraphs require explicit field data; host IDs belong to design templates')
    data = library()
    identifier = str(uuid.uuid4())
    data['subgraphs'][identifier] = dict(name=name, nodes=selected, output=output,
        named_inputs=[n['id'] for n in selected if n['op'] == 'CONSTANT'],
        millimeters_per_unit=graph['millimeters_per_unit'])
    write_library(data)
    return identifier


def insert_subgraph(obj, identifier, prefix, overrides=None):
    record = library()['subgraphs'][identifier]
    graph = core.read_graph(obj)
    if not prefix or not math.isclose(record['millimeters_per_unit'], graph['millimeters_per_unit']):
        raise ValueError('Subgraph needs a nonempty prefix and matching physical units')
    existing = {n['id'] for n in graph['nodes']}
    if any(prefix+n['id'] in existing for n in record['nodes']):
        raise ValueError('Subgraph node identities collide')
    overrides = overrides or {}
    if set(overrides)-set(record['named_inputs']):
        raise ValueError('Unknown subgraph named input override')
    for item in copy.deepcopy(record['nodes']):
        original = item['id']
        item['id'] = prefix+original
        item['inputs'] = [prefix+x for x in item['inputs']]
        if original in overrides:
            item['parameters'] = overrides[original]
        graph['nodes'].append(item)
    graph.setdefault('subgraph_instances', []).append(dict(definition=identifier, signature=digest(record),
                                                          prefix=prefix, overrides=overrides))
    graph.pop('nt2_settings', None)
    graph.pop('lattice_settings', None)
    graph.pop('network_contract', None)
    graph.pop('mapping_contract', None)
    graph.pop('template_binding', None)
    core.set_graph(obj, graph)
    return prefix+record['output']


def edit_connection(obj, target, socket, source, *, output=False):
    graph = core.read_graph(obj)
    identifiers = {n['id'] for n in graph['nodes']}
    if source not in identifiers:
        raise ValueError('Source node does not exist')
    if output:
        graph['root'] = source
    else:
        node = next(n for n in graph['nodes'] if n['id'] == target)
        if not 0 <= socket < len(node['inputs']):
            raise ValueError('Input socket does not exist')
        node['inputs'][socket] = source
    # Native compile validates units, cycles and even unreachable nodes before publication.
    core.native.compile(core.payload(obj, graph))
    graph.pop('nt2_settings', None)
    graph.pop('lattice_settings', None)
    graph.pop('network_contract', None)
    graph.pop('mapping_contract', None)
    graph.pop('template_binding', None)
    core.set_graph(obj, graph)


def import_grid(path, *, input_range, output_range, smooth_iterations=0):
    """Versioned dense scalar JSON interchange; no extrapolation or silent unit inference."""
    if Path(path).stat().st_size > core.MAX_SERIALIZED_BYTES:
        raise ValueError('Imported parameter grid exceeds storage budget')
    data = json.loads(Path(path).read_text(encoding='utf8'))
    if data.get('version') != 1 or data.get('units') != 'mm' or data.get('layout') != 'ZYX_SCALAR':
        raise ValueError('Grid requires version 1, mm coordinates and ZYX_SCALAR layout')
    grid = {k:data[k] for k in ('origin_mm','step_mm','size','values')}
    return dict(kind='GRID', grid=grid, input_range=input_range, output_range=output_range,
                smooth_iterations=smooth_iterations, smooth=True)


def export_library(path):
    Path(path).write_text(json.dumps(library(), ensure_ascii=False, indent=2), encoding='utf8')


def import_library(path):
    if Path(path).stat().st_size > core.MAX_SERIALIZED_BYTES:
        raise ValueError('Imported template library exceeds storage budget')
    data = json.loads(Path(path).read_text(encoding='utf8'))
    if data.get('version') != 1 or not isinstance(data.get('templates'), dict) or not isinstance(data.get('subgraphs'), dict):
        raise ValueError('Invalid template library')
    current = library()
    for category in ('templates','subgraphs'):
        for identifier, record in data[category].items():
            if identifier in current[category] and current[category][identifier] != record:
                raise ValueError('Template ID conflict; refusing to replace an existing definition')
            if category == 'templates':
                validate(record['graph']['nt2_settings'])
            current[category][identifier] = record
    write_library(current)


class OBJECT_OT_tpms_parameter_design(Operator):
    bl_idname = 'object.tpms_parameter_design'
    bl_label = 'TPMS 参数、偏移与非对称薄壁'
    bl_options = {'REGISTER', 'UNDO'}

    create: BoolProperty(name='建立新设计', default=False, options={'HIDDEN'})
    preset: EnumProperty(name='公式', items=PRESETS, default='GYROID')
    mode: EnumProperty(name='材料参数', items=[('SHEET','直接厚度',''),('DENSITY','孔隙率目标',''),
                                            ('FIELD_BAND','无量纲场带','')])
    sides: EnumProperty(name='厚度方式', items=[('CENTER','偏移 + 总厚度',''),('TWO_SIDED','负侧 / 正侧','')])
    cell_mm: FloatProperty(name='单胞长度 mm（XYZ）', default=2, min=0.001)
    cells: IntProperty(name='单胞数量（XYZ）', default=10, min=1, max=64)
    thickness_mm: FloatProperty(name='总厚度 mm（0 = 按公式建议）', default=0, min=0)
    offset_mm: FloatProperty(name='物理中面偏移 mm', default=0)
    minus_mm: FloatProperty(name='负侧厚度 mm（-1 = 建议）', default=-1, min=-1)
    plus_mm: FloatProperty(name='正侧厚度 mm（-1 = 建议）', default=-1, min=-1)
    level: FloatProperty(name='公式等值（无量纲）', default=0)
    band: FloatProperty(name='场带半宽（无量纲）', default=0.35, min=0.00001)
    porosity: FloatProperty(name='局部单胞孔隙率目标', default=0.7, min=0.001, max=0.999)
    caps: BoolProperty(name='在设计域边界封口', default=True)
    shell_mm: FloatProperty(name='宿主保壳 mm', default=0, min=0)
    overlap_mm: FloatProperty(name='壳连接重叠 mm', default=0.1, min=0)
    resolution: IntProperty(name='距离场分辨率', default=32, min=8, max=128)
    recalibrate: BoolProperty(name='重新标定（公式 / 尺寸 / 偏移改变时）', default=False)

    def invoke(self, context, event):
        obj = context.active_object
        if not self.create and core.is_design(obj):
            graph = core.read_graph(obj)
            s = graph.get('nt2_settings')
            if not s:
                self.report({'ERROR'}, '请先通过“添加参数设计”创建 NT2 设计')
                return {'CANCELLED'}
            self.preset, self.mode, self.sides = s['preset'], s['mode'], s['sides']
            self.cell_mm, self.cells = s['cell_size_mm'][0], s['cell_count'][0]
            self.caps, self.shell_mm, self.overlap_mm = s['caps'], s['shell_mm'], s['overlap_mm']
            self.resolution = s['distance_resolution']
            for port, attr in (('thickness','thickness_mm'),('offset','offset_mm'),('minus','minus_mm'),
                               ('plus','plus_mm'),('level','level'),('band','band'),('porosity','porosity')):
                field = s['inputs'][port]
                if field['kind'] == 'CONSTANT':
                    setattr(self, attr, field['value'])
        return context.window_manager.invoke_props_dialog(self, width=480)

    def draw(self, context):
        layout = self.layout
        for name in ('preset','mode','sides'):
            layout.prop(self, name)
        if self.create:
            layout.prop(self,'cell_mm')
            layout.prop(self,'cells')
        else:
            layout.label(text='已连接的参数场保持连接；用“连接参数场”修改')
        for name in ('level',):
            layout.prop(self,name)
        if self.mode == 'FIELD_BAND':
            layout.prop(self,'band')
        elif self.sides == 'TWO_SIDED' and self.mode == 'SHEET':
            layout.prop(self,'minus_mm')
            layout.prop(self,'plus_mm')
        else:
            layout.prop(self,'offset_mm')
            layout.prop(self,'porosity' if self.mode == 'DENSITY' else 'thickness_mm')
            if self.mode == 'SHEET' and self.thickness_mm == 0:
                layout.label(text='初始建议厚度 %.4g mm' % tpms.recommended_wall_mm(self.preset, self.cell_mm))
        for name in ('caps','shell_mm','overlap_mm','resolution'):
            layout.prop(self,name)
        if self.mode == 'DENSITY':
            layout.prop(self,'recalibrate')
            layout.label(text='局部周期标定；宿主裁切后的整体孔隙率需复验')

    def execute(self, context):
        try:
            obj = context.active_object
            old = core.read_graph(obj) if not self.create and core.is_design(obj) else None
            s = copy.deepcopy(old['nt2_settings']) if old else defaults(self.preset,
                cell_size_mm=[self.cell_mm]*3, cell_count=[self.cells]*3)
            s.update(preset=self.preset, mode=self.mode, sides=self.sides, caps=self.caps,
                     shell_mm=self.shell_mm, overlap_mm=self.overlap_mm, distance_resolution=self.resolution)
            for port, attr in (('thickness','thickness_mm'),('offset','offset_mm'),('minus','minus_mm'),
                               ('plus','plus_mm'),('level','level'),('band','band'),('porosity','porosity')):
                if s['inputs'][port]['kind'] == 'CONSTANT':
                    value = getattr(self,attr)
                    if port == 'thickness' and value == 0:
                        value = tpms.recommended_wall_mm(self.preset, min(s['cell_size_mm']))
                    elif port in {'minus', 'plus'} and value < 0:
                        value = tpms.recommended_wall_mm(self.preset, min(s['cell_size_mm']))/2
                    s['inputs'][port] = constant(value)
            calibration = old.get('density_calibration') if old else None
            if s['mode'] == 'DENSITY':
                if self.recalibrate or calibration is None:
                    calibration = make_calibration(s)
                checked_calibration(s,calibration)
            if old:
                rebuild(obj,s,calibration=calibration)
            else:
                mm = core.millimeters_per_unit(context.scene)
                core.create_design(context,build(s,mm_per_unit=mm,calibration=calibration),name='TPMS Parameter Design')
        except Exception as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_convert_sides(Operator):
    bl_idname = 'object.tpms_convert_sides'
    bl_label = '等价转换总厚度 / 两侧厚度'
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        try:
            obj = context.active_object
            s = core.read_graph(obj)['nt2_settings']
            rebuild(obj, convert_sides(s, 'TWO_SIDED' if s['sides'] == 'CENTER' else 'CENTER'))
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_parameter_connect(Operator):
    bl_idname = 'object.tpms_parameter_connect'
    bl_label = '连接参数场'
    bl_options = {'REGISTER','UNDO'}

    port: EnumProperty(name='命名输入',items=PORT_ITEMS,default='thickness')
    kind: EnumProperty(name='场来源',items=[('CONSTANT','常量',''),('POSITION','位置',''),
        ('DISTANCE','到球面的有向距离',''),('HOST_DISTANCE','到宿主面的有向距离',''),
        ('GRID','导入规则标量网格',''),('SUBGRAPH','已保存的参数子图','')])
    axis: EnumProperty(name='坐标轴',items=[('0','X',''),('1','Y',''),('2','Z','')],default='2')
    value: FloatProperty(name='常量',default=0.6)
    input_min: FloatProperty(name='输入下界（空间场用 mm）',default=-10)
    input_max: FloatProperty(name='输入上界',default=10)
    output_min: FloatProperty(name='输出下界（长度参数用 mm）',default=0.4)
    output_max: FloatProperty(name='输出上界',default=0.8)
    radius_mm: FloatProperty(name='参考球半径 mm',default=2,min=0.001)
    smooth: BoolProperty(name='平滑夹紧映射',default=True)
    smooth_iterations: IntProperty(name='导入网格平滑次数',default=0,min=0,max=16)
    filepath: StringProperty(name='标量场 JSON',subtype='FILE_PATH')
    subgraph: StringProperty(name='参数子图 ID')
    blend: BoolProperty(name='与当前参数场混合',default=False)
    weight: FloatProperty(name='新场混合权重',default=0.5,min=0,max=1)

    @classmethod
    def poll(cls,context):
        return core.is_design(context.active_object) and 'nt2_settings' in core.read_graph(context.active_object)

    def invoke(self,context,event):
        return context.window_manager.invoke_props_dialog(self,width=480)

    def draw(self,context):
        for name in ('port','kind'):
            self.layout.prop(self,name)
        if self.kind == 'CONSTANT':
            self.layout.prop(self,'value')
        elif self.kind == 'SUBGRAPH':
            self.layout.prop(self,'subgraph')
        else:
            if self.kind == 'POSITION': self.layout.prop(self,'axis')
            if self.kind == 'DISTANCE': self.layout.prop(self,'radius_mm')
            if self.kind == 'GRID':
                self.layout.prop(self,'filepath')
                self.layout.prop(self,'smooth_iterations')
            for name in ('input_min','input_max','output_min','output_max','smooth'):
                self.layout.prop(self,name)
        self.layout.prop(self,'blend')
        if self.blend: self.layout.prop(self,'weight')

    def execute(self,context):
        try:
            if self.kind == 'CONSTANT':
                field = constant(self.value)
            elif self.kind == 'SUBGRAPH':
                field = copy.deepcopy(library()['subgraphs'][self.subgraph]['parameter_field'])
            elif self.kind == 'GRID':
                field = import_grid(self.filepath,input_range=[self.input_min,self.input_max],
                                    output_range=[self.output_min,self.output_max],smooth_iterations=self.smooth_iterations)
            else:
                field = dict(kind=self.kind, axis=int(self.axis),radius_mm=self.radius_mm,
                             input_range=[self.input_min,self.input_max], output_range=[self.output_min,self.output_max],
                             smooth=self.smooth)
            obj = context.active_object
            if self.blend:
                previous = core.read_graph(obj)['nt2_settings']['inputs'][self.port]
                field = dict(kind='BLEND',a=previous,b=field,weight=constant(self.weight))
            set_input(obj,self.port,field)
        except Exception as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_design_template(Operator):
    bl_idname = 'object.tpms_design_template'
    bl_label = '隐式模板与子图'
    bl_options = {'REGISTER','UNDO'}

    action: EnumProperty(name='操作',items=[(a,b,'') for a,b in (
        ('SAVE','保存共享设计模板'),('INSTANCE','建立模板实例'),('UPDATE','更新共享模板'),
        ('DETACH','解除模板共享'),('SUBGRAPH','保存可复用子图'),('PARAMETER','保存参数场子图'),
        ('INSERT','插入子图副本'),('EXPORT','导出模板库'),('IMPORT','导入模板库'))])
    name: StringProperty(name='名称 / 插入前缀',default='TPMS Template')
    identifier: StringProperty(name='模板 / 子图 ID')
    output: StringProperty(name='子图输出节点（空为设计输出）')
    port: EnumProperty(name='参数场输入',items=PORT_ITEMS)
    filepath: StringProperty(name='模板库 JSON',subtype='FILE_PATH')

    def invoke(self,context,event):
        if core.is_design(context.active_object):
            graph = core.read_graph(context.active_object)
            self.identifier = graph.get('template_binding',{}).get('id','')
        return context.window_manager.invoke_props_dialog(self,width=480)

    def draw(self,context):
        self.layout.prop(self,'action')
        if self.action in {'SAVE','SUBGRAPH','PARAMETER','INSERT'}: self.layout.prop(self,'name')
        if self.action in {'INSTANCE','INSERT'}: self.layout.prop(self,'identifier')
        if self.action == 'SUBGRAPH': self.layout.prop(self,'output')
        if self.action == 'PARAMETER': self.layout.prop(self,'port')
        if self.action in {'EXPORT','IMPORT'}: self.layout.prop(self,'filepath')

    def execute(self,context):
        try:
            obj = context.active_object
            if self.action == 'SAVE':
                self.identifier = save_template(obj,self.name)
            elif self.action == 'INSTANCE':
                host = next((x for x in context.selected_objects if x != obj and not core.is_design(x)),None)
                instantiate(self.identifier,host=host)
            elif self.action == 'UPDATE': update_template(obj)
            elif self.action == 'DETACH': detach(obj)
            elif self.action == 'SUBGRAPH': self.identifier = save_subgraph(obj,self.name,self.output or None)
            elif self.action == 'INSERT': insert_subgraph(obj,self.identifier,self.name)
            elif self.action == 'PARAMETER':
                data = library()
                self.identifier = str(uuid.uuid4())
                data['subgraphs'][self.identifier] = dict(name=self.name,
                    parameter_field=copy.deepcopy(core.read_graph(obj)['nt2_settings']['inputs'][self.port]))
                write_library(data)
            elif self.action == 'EXPORT': export_library(self.filepath)
            else: import_library(self.filepath)
            if self.identifier: self.report({'INFO'}, self.identifier)
        except Exception as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_graph_connect(Operator):
    bl_idname = 'object.tpms_graph_connect'
    bl_label = '编辑隐式图连接'
    bl_options = {'REGISTER','UNDO'}

    target: StringProperty(name='目标节点 ID')
    socket: IntProperty(name='输入序号',default=0,min=0,max=2)
    source: StringProperty(name='来源节点 ID')
    output: BoolProperty(name='设为整个设计的输出',default=False)

    def invoke(self,context,event):
        return context.window_manager.invoke_props_dialog(self,width=480)

    def execute(self,context):
        try: edit_connection(context.active_object,self.target,self.socket,self.source,output=self.output)
        except Exception as exc:
            self.report({'ERROR'},str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_design_view(Operator):
    bl_idname = 'object.tpms_design_view'
    bl_label = '剖面与显示质量'
    bl_options = {'REGISTER','UNDO'}

    section: BoolProperty(name='Z 剖面',default=True)
    offset_mm: FloatProperty(name='剖面位置 mm',default=0)
    tolerance_mm: FloatProperty(name='显示步长尺度 mm',default=0.004,min=0.0002,max=0.1)

    def invoke(self,context,event):
        obj=context.active_object
        self.section=obj.get('tpms_implicit_section',False)
        self.offset_mm=obj.get('tpms_implicit_section_offset',0)*core.read_graph(obj)['millimeters_per_unit']
        self.tolerance_mm=obj.get('tpms_implicit_display_tolerance_mm',0.004)
        return context.window_manager.invoke_props_dialog(self,width=400)

    def execute(self,context):
        obj=context.active_object
        obj['tpms_implicit_section']=self.section
        obj['tpms_implicit_section_offset']=self.offset_mm/core.read_graph(obj)['millimeters_per_unit']
        obj['tpms_implicit_display_tolerance_mm']=self.tolerance_mm
        for area in context.screen.areas:
            if area.type == 'VIEW_3D': area.tag_redraw()
        return {'FINISHED'}


class VIEW3D_PT_tpms_parameter_design(Panel):
    bl_label = 'TPMS · 参数场与模板'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self,context):
        layout=self.layout
        layout.operator('object.tpms_parameter_design',text='添加参数设计').create=True
        obj=context.active_object
        if not core.is_design(obj): return
        graph=core.read_graph(obj)
        if 'nt2_settings' in graph:
            s=graph['nt2_settings']
            layout.label(text=s['preset']+' · '+s['mode']+' · '+s['sides'])
            layout.operator('object.tpms_parameter_design',text='编辑参数与偏移')
            if s['mode'] == 'SHEET':
                layout.operator('object.tpms_convert_sides')
            layout.operator('object.tpms_parameter_connect')
            for name,field in s['inputs'].items():
                row=layout.row()
                row.label(text=name+' ← '+field['kind'])
                if field['kind']=='CONSTANT': row.label(text='%.4g'%field['value'])
            if s['mode']=='SHEET' and s['sides']=='CENTER' and s['inputs']['thickness']['kind']=='CONSTANT':
                layout.operator('object.tpms_implicit_edit',text='拖动总壁厚')
        layout.operator('object.tpms_design_view')
        layout.operator('object.tpms_design_template')
        binding=graph.get('template_binding')
        if binding:
            layout.label(text='共享模板 '+binding['id'][:12])
            layout.label(text='实例覆盖: '+', '.join(binding['overrides']))
        box=layout.box()
        box.label(text='已保存模板 / 子图')
        data=library()
        for category in ('templates','subgraphs'):
            for identifier,record in data[category].items():
                row=box.row()
                row.label(text=record['name'])
                if category == 'templates':
                    op=row.operator('object.tpms_design_template',text='建立实例')
                    op.action,op.identifier='INSTANCE',identifier
                elif 'parameter_field' in record:
                    op=row.operator('object.tpms_parameter_connect',text='连接')
                    op.kind,op.subgraph='SUBGRAPH',identifier
                else:
                    op=row.operator('object.tpms_design_template',text='插入')
                    op.action,op.identifier,op.name='INSERT',identifier,'copy_'+identifier[:8]+'_'
        box=layout.box()
        box.label(text='组合图：节点 ID · 类型 ← 输入')
        for n in graph['nodes']:
            box.label(text=n['id']+' ['+n['type']+'] ← '+', '.join(n['inputs']))
        layout.operator('object.tpms_graph_connect')
        layout.operator('object.tpms_open_graph')


classes=(OBJECT_OT_tpms_parameter_design,OBJECT_OT_tpms_convert_sides,OBJECT_OT_tpms_parameter_connect,OBJECT_OT_tpms_design_template,
         OBJECT_OT_tpms_graph_connect,OBJECT_OT_tpms_design_view,VIEW3D_PT_tpms_parameter_design)
