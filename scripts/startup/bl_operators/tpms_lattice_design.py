# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later

"""NT3--5 first iteration. Python persists settings; C++ builds maps and networks.

Mapped formulas are reconstructed in physical space before a length is applied.
Networks retain nodes and edges; display uses bounded native distance textures.
"""

import copy
import math
import uuid

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, IntProperty
from bpy.types import Operator, Panel

from . import tpms, tpms_implicit as core, tpms_implicit_design as parameters

FAMILIES = ('GYROID', 'SCHWARZ_P', 'SCHWARZ_D', 'LIDINOID', 'NEOVIUS', 'SPLIT_P')
KINDS = [('CYLINDER', '圆柱壳 TPMS', ''), ('SPHERE', '避极球壳 TPMS', ''),
         ('BCC', 'BCC 梁晶格', ''), ('OCTET', 'Octet 梁晶格', ''), ('VORONOI', 'Voronoi 杆泡沫', '')]


def mapping_defaults(kind='CYLINDER', **overrides):
    result = dict(version=1, kind=kind, inner_mm=2., outer_mm=4., height_mm=4.,
                  azimuth_cells=8, polar_cells=1, polar_min=.55, polar_max=math.pi-.55,
                  radial_cell_mm=2., radial_ratio=1., axial_cell_mm=2., axial_ratio=1.)
    result.update(overrides)
    return result


def checked_mapping(mapping):
    m = copy.deepcopy(mapping)
    if m.get('version') != 1 or m['kind'] not in {'CYLINDER', 'SPHERE'}:
        raise ValueError('Unsupported volume cell map')
    for name in ('inner_mm', 'outer_mm', 'height_mm', 'radial_cell_mm', 'radial_ratio',
                 'axial_cell_mm', 'axial_ratio', 'polar_min', 'polar_max'):
        parameters.finite(m[name], name)
    if not 0 < m['inner_mm'] < m['outer_mm'] or min(m['height_mm'], m['radial_cell_mm'], m['axial_cell_mm']) <= 0:
        raise ValueError('Mapped shell requires positive, ordered radii, cell sizes and height; axis/center excluded')
    if any(not .5 <= m[k] <= 2 for k in ('radial_ratio', 'axial_ratio')):
        raise ValueError('First map iteration supports end/start cell-size ratios in [0.5,2]')
    if type(m['azimuth_cells']) is not int or not 3 <= m['azimuth_cells'] <= 128:
        raise ValueError('Full-turn closure requires an integer azimuth count in [3,128]')
    if type(m['polar_cells']) is not int or not 1 <= m['polar_cells'] <= 64 or not 0 < m['polar_min'] < m['polar_max'] < math.pi:
        raise ValueError('Spherical chart requires ordered polar angles strictly inside (0,pi), and integer polar count')
    return m


def build_mapped(settings, *, mm_per_unit=1., host=None, calibration=None, graph_id=None):
    s = parameters.validate(settings)
    m = checked_mapping(s['mapping'])
    if s['mode'] == 'DENSITY':
        raise ValueError('Cartesian density calibration cannot be reused on mapped cells')
    if s['mode'] != 'SHEET':
        raise ValueError('Mapped design first iteration supports physical sheets; raw mapped field bands are not distance walls')
    if s['inputs']['level']['kind'] != 'CONSTANT':
        raise ValueError('Mapped TPMS first iteration requires a constant formula level')
    mm = parameters.finite(mm_per_unit, 'millimeters per unit')
    if mm <= 0:
        raise ValueError('Millimeters per unit must be positive')
    sphere = m['kind'] == 'SPHERE'
    extent = [2*m['outer_mm'], 2*m['outer_mm'], 2*m['outer_mm'] if sphere else m['height_mm']]
    angular_cell = math.tau*m['inner_mm']/m['azimuth_cells']
    if sphere:
        angular_cell *= min(math.sin(m['polar_min']), math.sin(m['polar_max']))
    minimum_cell = min(m['radial_cell_mm']*min(1,m['radial_ratio']), angular_cell,
                       m['inner_mm']*(m['polar_max']-m['polar_min'])/m['polar_cells'] if sphere else
                       m['axial_cell_mm']*min(1,m['axial_ratio']))
    if s['preset'] in {'LIDINOID','SPLIT_P'}:
        minimum_cell /= 2
    if 1.2*max(extent)/s['distance_resolution'] > minimum_cell/10:
        raise ValueError('Mapped formula is undersampled: need >=10 source samples per smallest physical cell')
    base = copy.deepcopy(s)
    base.pop('mapping')
    base.update(cell_size_mm=extent, cell_count=[1]*3)
    graph = parameters.build(base, mm_per_unit=mm, host=host, graph_id=graph_id)
    p = [FAMILIES.index(s['preset']), m['inner_mm']/mm, m['outer_mm']/mm,
         m['polar_min'] if sphere else -m['height_mm']/2/mm,
         m['polar_max'] if sphere else m['height_mm']/2/mm,
         m['azimuth_cells'], m['radial_cell_mm']/mm, m['radial_cell_mm']*m['radial_ratio']/mm,
         m['polar_cells'] if sphere else m['axial_cell_mm']/mm,
         0 if sphere else m['axial_cell_mm']*m['axial_ratio']/mm,
         *s['phase'], s['inputs']['level']['value'], 0, 2 if sphere else 1]
    source = next(n for n in graph['nodes'] if n['id'] in {'formula', 'base_formula'})
    if s['mode'] == 'FIELD_BAND':
        p[13] = 0  # The existing formula SUBTRACT node owns the constant level.
    source.update(op='SPHERICAL_TPMS' if sphere else 'CYLINDRICAL_TPMS', inputs=[], parameters=p)
    if s['mode'] != 'FIELD_BAND':
        distance = next(n for n in graph['nodes'] if n['id'] == 'surface_distance')
        distance['parameters'] = [0,0,0,s['distance_resolution']]
    else:
        # Field bands remain explicitly dimensionless. They are not physical walls.
        next(n for n in graph['nodes'] if n['id'] == 'material')['parameters'] = [minimum_cell/mm/math.tau]
    graph['nodes'].extend((core.node('map_domain','MAPPED_DOMAIN','REGION',parameters=p),
                           core.node('mapped_clip','MAX','REGION',[graph['root'],'map_domain'])))
    maximum_radial = m['radial_cell_mm']*max(1,m['radial_ratio'])
    jacobian_lower = (math.tau**2*m['azimuth_cells']*m['polar_cells'] /
                      (maximum_radial*(m['polar_max']-m['polar_min'])*m['outer_mm']**2) if sphere else
                      math.tau**2*m['azimuth_cells'] /
                      (maximum_radial*m['axial_cell_mm']*max(1,m['axial_ratio'])*m['outer_mm']))
    graph.update(root='mapped_clip', nt2_settings=s, source_kind='NT3_MAPPED_TPMS',
                 mapping_contract=dict(version=1, units='mm', axis_and_poles_excluded=True,
                     full_turn_integer_phase=True, grading='INTEGRATED_1D_FREQUENCY',
                     thickness='PHYSICAL_SPACE_RECONSTRUCTION', minimum_cell_mm=minimum_cell,
                     phase_jacobian_determinant_lower_rad3_per_mm3=jacobian_lower,
                     global_distance_certified=False))
    graph['formula_contract']['mapping'] = m
    return graph


def network_defaults(kind='BCC', **overrides):
    result = dict(version=1, kind=kind, cell_mm=2., cells=2, extent_mm=4., sites=8, seed=17,
                  minimum_spacing_mm=.45, radius=parameters.constant(.2), source_radius_mm=.2,
                  distance_resolution=96, final_step_mm=.04, shell_mm=0., overlap_mm=.1, blend_radius_mm=0.)
    result.update(copy.deepcopy(overrides))
    return result


def checked_network(settings):
    s = copy.deepcopy(settings)
    if s.get('version') != 1 or s['kind'] not in {'BCC', 'OCTET', 'VORONOI'}:
        raise ValueError('Unsupported lattice network')
    for name in ('cell_mm','extent_mm','minimum_spacing_mm','source_radius_mm','final_step_mm'):
        if parameters.finite(s[name],name) <= 0:
            raise ValueError(name+' must be positive')
    if type(s['cells']) is not int or not 1 <= s['cells'] <= 8 or type(s['sites']) is not int or not 4 <= s['sites'] <= 64:
        raise ValueError('First network iteration supports 1..8 cells per axis or 4..64 Voronoi sites')
    if type(s['seed']) is not int or not 0 <= s['seed'] <= 2147483647:
        raise ValueError('Seed must be an integer in [0,2147483647]')
    if type(s['distance_resolution']) is not int or not 8 <= s['distance_resolution'] <= 128:
        raise ValueError('Network resolution must be an integer in [8,128]')
    if parameters.field_bounds(s['radius'])[0] <= 0:
        raise ValueError('Beam radius must stay strictly positive')
    if parameters.finite(s['shell_mm'],'shell') < 0 or parameters.finite(s['overlap_mm'],'overlap') < 0:
        raise ValueError('Shell/overlap must be nonnegative')
    return s


def build_network(settings, *, mm_per_unit=1., host=None, graph_id=None):
    s = checked_network(settings)
    mm = parameters.finite(mm_per_unit,'millimeters per unit')
    if mm <= 0:
        raise ValueError('Millimeters per unit must be positive')
    extent = s['extent_mm'] if s['kind'] == 'VORONOI' else s['cell_mm']*s['cells']
    minimum_radius = parameters.field_bounds(s['radius'])[0]
    if 1.2*extent/s['distance_resolution'] > min(minimum_radius,s['source_radius_mm'])/2:
        raise ValueError('Thin struts are undersampled: increase source resolution or radius, or reduce extent')
    if s['final_step_mm']*3 >= 2*minimum_radius:
        raise ValueError('Final step must be smaller than one third of minimum beam diameter')
    topology = core.native.network({'BCC':0,'OCTET':1,'VORONOI':2}[s['kind']],
        s['extent_mm'] if s['kind']=='VORONOI' else s['cell_mm'],
        s['sites'] if s['kind']=='VORONOI' else s['cells'],s['seed'],s['minimum_spacing_mm'])
    b = parameters.Builder(mm)
    source = b.add('network_distance','BEAM_NETWORK','LENGTH',parameters=[s['source_radius_mm']/mm,0,0,s['distance_resolution']],
                   vertices=[[v/mm for v in p] for p in topology['vertices']], edges=topology['edges'],
                   source_key=parameters.digest(topology))
    if host:
        b.add('host_distance','MESH_DISTANCE','LENGTH',parameters=[0,0,0,s['distance_resolution']],
              resource='HOST',source_key=str(host))
    if s['radius']['kind']=='GRID':
        grid = s['radius']['grid']
        for axis in range(3):
            if grid['origin_mm'][axis] > -extent/2 or grid['origin_mm'][axis]+grid['step_mm'][axis]*(grid['size'][axis]-1) < extent/2:
                raise ValueError('Radius grid must cover the complete network domain')
    radius = b.field('radius',s['radius'],'LENGTH')
    b.add('reference_radius','CONSTANT','LENGTH',parameters=[s['source_radius_mm']/mm])
    b.add('centerline_distance','ADD','LENGTH',[source,'reference_radius'])
    root = b.add('network_material','SUBTRACT','REGION',['centerline_distance',radius])
    feature = 2*minimum_radius
    from . import tpms_material
    material_values = dict(s, **s.get('material', {}))
    material_values.update(skin_thickness_mm=s['shell_mm'], overlap_mm=s['overlap_mm'],
                           blend_radius_mm=s.get('blend_radius_mm', 0))
    root, material = tpms_material.compose(b.nodes, root, host, material_values, mm, feature)
    if host and material['skin_thickness_mm']:
        feature = min(feature, material['skin_thickness_mm'])
    graph = dict(schema_version=1, graph_id=graph_id or str(uuid.uuid4()),root=root,nodes=b.nodes,
                 minimum=[-extent/2/mm]*3,maximum=[extent/2/mm]*3,millimeters_per_unit=mm,
                 minimum_feature=feature/mm,clip=True,final_step=s['final_step_mm']/mm,
                 distance_resolution=s['distance_resolution'],lattice_settings=s,
                 source_kind='NT5_VORONOI' if s['kind']=='VORONOI' else 'NT4_BEAM',
                 network_contract=dict(version=1,units='mm',kind=s['kind'],section='CIRCULAR',
                     vertices=topology['vertices'],edges=topology['edges'],sites=topology['sites'],
                     seed=s['seed'] if s['kind']=='VORONOI' else None,
                     node_connection='CAPSULE_UNION',ideal_beam_joints=False,
                     boundary_edges_included=True,manufacturing_certified=False))
    tpms_material.attach_contract(graph, material)
    graph['material_contract']['core_minimum_feature_mm'] = 2*minimum_radius
    return graph


def rebuild_network(obj,settings,*,schedule=True):
    old=core.read_graph(obj)
    host=obj.get('tpms_implicit_host')
    graph=build_network(settings,mm_per_unit=old['millimeters_per_unit'],host=host.name if host else None,graph_id=old['graph_id'])
    if 'precision' in old:
        graph['precision']=copy.deepcopy(old['precision'])
    core.set_graph(obj,graph,schedule=schedule)


def blend_graphs(a,b,*,axis=2,center_mm=0,width_mm=2):
    """Physical region interpolation; publish combinations only after mesh checks.

    Both sources must cover the same box and units. Host snapshots and calibrated
    density sources require an explicit frozen handoff in a later iteration.
    """
    if type(axis) is not int or axis not in (0,1,2) or parameters.finite(width_mm,'blend width') <= 0:
        raise ValueError('Blend needs XYZ axis and positive width')
    parameters.finite(center_mm,'blend center')
    for graph in (a,b):
        if graph.get('density_calibration') or any(n.get('resource') for n in graph['nodes']):
            raise ValueError('First transition iteration requires self-contained, uncalibrated source graphs')
        root=next(n for n in graph['nodes'] if n['id']==graph['root'])
        if root['type']!='REGION':
            raise ValueError('Transitions require two physical material REGION outputs')
    if any(a[k]!=b[k] for k in ('minimum','maximum','millimeters_per_unit','clip')):
        raise ValueError('Transition source domains, units and cap policy must match')
    graph = {k:copy.deepcopy(a[k]) for k in ('schema_version','minimum','maximum','millimeters_per_unit','clip')}
    graph.update(graph_id=str(uuid.uuid4()),nodes=[],root='blend_material',
                 minimum_feature=min(a['minimum_feature'],b['minimum_feature']),
                 final_step=min(a['final_step'],b['final_step']),source_kind='NT5_TRANSITION',
                 transition_contract=dict(version=1,axis=axis,center_mm=center_mm,width_mm=width_mm,
                     sources=[a['graph_id'],b['graph_id']],connectivity='REQUIRES_FINAL_MESH_CHECK',
                     local_minimum_certified=False))
    for prefix,source in (('a_',a),('b_',b)):
        for node in source['nodes']:
            node=copy.deepcopy(node)
            node['id']=prefix+node['id'];node['inputs']=[prefix+i for i in node['inputs']]
            graph['nodes'].append(node)
    mm=a['millimeters_per_unit']
    graph['nodes'].extend((core.node('blend_position','POSITION','VECTOR'),
        core.node('blend_axis','COMPONENT','LENGTH',['blend_position'],[axis]),
        core.node('blend_weight','PARAMETER_MAP','SCALAR',['blend_axis'],
                  [(center_mm-width_mm/2)/mm,(center_mm+width_mm/2)/mm,0,1,1]),
        core.node('blend_material','MIX','REGION',['a_'+a['root'],'b_'+b['root'],'blend_weight'])))
    if len(graph['nodes'])>192:
        raise ValueError('Transition exceeds native node budget')
    return graph


class OBJECT_OT_tpms_lattice_design(Operator):
    bl_idname='object.tpms_lattice_design'
    bl_label='单元图 / 梁 / Voronoi 晶格'
    bl_options={'REGISTER','UNDO'}

    edit: BoolProperty(default=False,options={'HIDDEN'})
    kind: EnumProperty(name='晶格类型',items=KINDS)
    preset: EnumProperty(name='TPMS 公式',items=parameters.PRESETS)
    inner_mm: FloatProperty(name='内半径 mm',default=2,min=.01)
    outer_mm: FloatProperty(name='外半径 mm',default=4,min=.01)
    height_mm: FloatProperty(name='轴向高度 mm',default=4,min=.01)
    azimuth_cells: IntProperty(name='整圈周向单胞数',default=8,min=3,max=128)
    polar_cells: IntProperty(name='极角方向单胞数',default=1,min=1,max=64)
    polar_min: FloatProperty(name='起始极角 rad',default=.55,min=.001,max=math.pi-.001)
    polar_max: FloatProperty(name='结束极角 rad',default=math.pi-.55,min=.001,max=math.pi-.001)
    radial_cell_mm: FloatProperty(name='径向起点单胞 mm',default=2,min=.01)
    radial_ratio: FloatProperty(name='径向终点 / 起点尺寸',default=1,min=.5,max=2)
    axial_cell_mm: FloatProperty(name='轴向起点单胞 mm',default=2,min=.01)
    axial_ratio: FloatProperty(name='轴向终点 / 起点尺寸',default=1,min=.5,max=2)
    wall_mm: FloatProperty(name='物理壁厚 mm',default=.24,min=.001)
    cell_mm: FloatProperty(name='单胞长度 mm',default=2,min=.01)
    cells: IntProperty(name='单胞数量 XYZ',default=2,min=1,max=8)
    extent_mm: FloatProperty(name='立方设计域边长 mm',default=4,min=.01)
    sites: IntProperty(name='种子点数',default=8,min=4,max=64)
    seed: IntProperty(name='随机种子',default=17,min=0)
    minimum_spacing_mm: FloatProperty(name='种子最小间距 mm',default=.45,min=.001)
    radius_mm: FloatProperty(name='圆杆半径 mm',default=.2,min=.001)
    resolution: IntProperty(name='物理距离场分辨率',default=128,min=8,max=128)

    def invoke(self,context,event):
        if self.edit:
            graph=core.read_graph(context.active_object)
            if 'lattice_settings' in graph:
                s=graph['lattice_settings'];self.kind=s['kind'];self.resolution=s['distance_resolution']
                for name in ('cell_mm','cells','extent_mm','sites','seed','minimum_spacing_mm'):
                    setattr(self,name,s[name])
                self.radius_mm=s['radius']['value'] if s['radius']['kind']=='CONSTANT' else parameters.field_bounds(s['radius'])[0]
            elif graph.get('nt2_settings',{}).get('mapping'):
                s=graph['nt2_settings'];m=s['mapping'];self.kind=m['kind'];self.preset=s['preset'];self.resolution=s['distance_resolution']
                for name in mapping_defaults():
                    if name not in {'version','kind'}:setattr(self,name,m[name])
                self.wall_mm=parameters.field_bounds(s['inputs']['thickness'])[0]
            else:
                self.report({'ERROR'},'当前对象没有单元图或梁网络设置')
                return {'CANCELLED'}
        return context.window_manager.invoke_props_dialog(self,width=470)

    def draw(self,context):
        layout=self.layout
        layout.prop(self,'kind')
        if self.kind in {'CYLINDER','SPHERE'}:
            for name in ('preset','inner_mm','outer_mm','azimuth_cells','radial_cell_mm','radial_ratio'):
                layout.prop(self,name)
            for name in (('polar_min','polar_max','polar_cells') if self.kind=='SPHERE' else ('height_mm','axial_cell_mm','axial_ratio')):
                layout.prop(self,name)
            layout.prop(self,'wall_mm');layout.label(text='整圈相位闭合；排除轴线、球心与极点')
        else:
            for name in (('extent_mm','sites','seed','minimum_spacing_mm') if self.kind=='VORONOI' else ('cell_mm','cells')):
                layout.prop(self,name)
            layout.prop(self,'radius_mm');layout.label(text='圆截面杆；保留节点与边拓扑')
        layout.prop(self,'resolution')
        layout.label(text='导出前需精算并检查最小特征')

    def execute(self,context):
        try:
            obj=context.active_object
            old=core.read_graph(obj) if self.edit and core.is_design(obj) else None
            mm=old['millimeters_per_unit'] if old else core.millimeters_per_unit(context.scene)
            host=obj.get('tpms_implicit_host') if old else None
            if self.kind in {'CYLINDER','SPHERE'}:
                s=copy.deepcopy(old['nt2_settings']) if old and 'nt2_settings' in old else parameters.defaults(self.preset)
                s.update(preset=self.preset,distance_resolution=self.resolution,final_step_mm=min(.04,self.wall_mm/5))
                s['mapping']=mapping_defaults(**{name:getattr(self,name) for name in mapping_defaults() if name!='version'})
                if s['inputs']['thickness']['kind']=='CONSTANT':s['inputs']['thickness']=parameters.constant(self.wall_mm)
                graph=parameters.build(s,mm_per_unit=mm,host=host.name if host else None)
            else:
                s=copy.deepcopy(old['lattice_settings']) if old and 'lattice_settings' in old else network_defaults(self.kind)
                s.update(kind=self.kind,distance_resolution=self.resolution,**{name:getattr(self,name) for name in
                    ('cell_mm','cells','extent_mm','sites','seed','minimum_spacing_mm')})
                if s['radius']['kind']=='CONSTANT':s['radius']=parameters.constant(self.radius_mm)
                s['source_radius_mm']=min(s['source_radius_mm'],parameters.field_bounds(s['radius'])[0])
                s['final_step_mm']=min(.04,parameters.field_bounds(s['radius'])[0]/3)
                graph=build_network(s,mm_per_unit=mm,host=host.name if host else None)
            if old:
                graph['graph_id']=old['graph_id']
                if 'precision' in old:graph['precision']=old['precision']
                core.set_graph(obj,graph)
            else:
                core.create_design(context,graph,name='Lattice '+self.kind)
        except Exception as exc:
            self.report({'ERROR'},str(exc));return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_lattice_radius(Operator):
    bl_idname='object.tpms_lattice_radius'
    bl_label='连接圆杆半径场'
    bl_options={'REGISTER','UNDO'}
    axis: EnumProperty(name='方向',items=[('0','X',''),('1','Y',''),('2','Z','')],default='2')
    low_mm: FloatProperty(name='起点半径 mm',default=.2,min=.001)
    high_mm: FloatProperty(name='终点半径 mm',default=.3,min=.001)
    def invoke(self,context,event):return context.window_manager.invoke_props_dialog(self)
    def execute(self,context):
        try:
            obj=context.active_object;g=core.read_graph(obj);s=copy.deepcopy(g['lattice_settings']);mm=g['millimeters_per_unit'];axis=int(self.axis)
            s['radius']=dict(kind='POSITION',axis=axis,input_range=[g['minimum'][axis]*mm,g['maximum'][axis]*mm],
                             output_range=[self.low_mm,self.high_mm],smooth=True)
            rebuild_network(obj,s)
        except Exception as exc:
            self.report({'ERROR'},str(exc));return {'CANCELLED'}
        return {'FINISHED'}


class OBJECT_OT_tpms_lattice_transition(Operator):
    bl_idname='object.tpms_lattice_transition'
    bl_label='渐变组合两个隐式设计'
    bl_options={'REGISTER','UNDO'}
    axis: EnumProperty(name='过渡方向',items=[('0','X',''),('1','Y',''),('2','Z','')],default='2')
    center_mm: FloatProperty(name='过渡中心 mm',default=0)
    width_mm: FloatProperty(name='过渡宽度 mm',default=2,min=.001)
    def invoke(self,context,event):return context.window_manager.invoke_props_dialog(self)
    def execute(self,context):
        try:
            a=context.active_object
            b=next(o for o in context.selected_objects if o!=a and core.is_design(o))
            if any(abs(x-y)>1e-6 for rowa,rowb in zip(a.matrix_world,b.matrix_world) for x,y in zip(rowa,rowb)):
                raise ValueError('Transition source object transforms must match')
            graph=blend_graphs(core.read_graph(a),core.read_graph(b),axis=int(self.axis),center_mm=self.center_mm,width_mm=self.width_mm)
            obj=core.create_design(context,graph,name='Lattice Transition',matrix=a.matrix_world)
            # Reversible visibility change prevents overlapping opaque source draws.
            a.hide_set(True);b.hide_set(True)
            obj['tpms_transition_sources_hidden']=True
        except Exception as exc:
            self.report({'ERROR'},str(exc));return {'CANCELLED'}
        return {'FINISHED'}


class VIEW3D_PT_tpms_lattice_design(Panel):
    bl_label='晶格 · 单元图 / 梁 / 泡沫'
    bl_idname='VIEW3D_PT_tpms_lattice_design'
    bl_space_type='VIEW_3D';bl_region_type='UI';bl_category='Math'
    def draw(self,context):
        layout=self.layout
        layout.operator('object.tpms_lattice_design',text='添加晶格设计')
        obj=context.active_object
        if not core.is_design(obj):return
        graph=core.read_graph(obj)
        if 'lattice_settings' in graph or graph.get('nt2_settings',{}).get('mapping'):
            layout.operator('object.tpms_lattice_design',text='编辑晶格 / 单元图').edit=True
        if 'lattice_settings' in graph:
            contract=graph['network_contract']
            layout.label(text='%s · %d 节点 / %d 杆' % (contract['kind'],len(contract['vertices']),len(contract['edges'])))
            layout.operator('object.tpms_lattice_radius')
        if 'mapping_contract' in graph:
            layout.label(text='一维频率积分；物理空间壁厚')
        if len([o for o in context.selected_objects if core.is_design(o)])==2:
            layout.operator('object.tpms_lattice_transition')
        if 'transition_contract' in graph:
            layout.label(text='连接性与过渡区细节需最终网格复核')


classes=(OBJECT_OT_tpms_lattice_design,OBJECT_OT_tpms_lattice_radius,
         OBJECT_OT_tpms_lattice_transition,VIEW3D_PT_tpms_lattice_design)
