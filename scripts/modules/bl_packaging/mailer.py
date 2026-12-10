# SPDX-License-Identifier: GPL-2.0-or-later
"""Frozen solid-board mailer: rolled walls, integral lid and real ear slots.

Mechanical closures are an explicitly versioned Region/Document contract. They
are not GLUE joints and do not imply snap-through or calibrated retention force.
Dimension expressions are solved only by the existing native sketch solver.
"""
import math

TEMPLATE = 'MAILER_ROLL_WALL_EAR_SLOT_SOLID_V1'
KEY = 'mailer_closures'
CONTRACT = {
    'schema': 'MAILER_CAPTURE_AND_EAR_SLOT_V1',
    'material': 'SOLID_BOARD', 'retention_calibrated': False,
    'lid_ears': {'EAR_LEFT': 'BRIDGE_LEFT', 'EAR_RIGHT': 'BRIDGE_RIGHT'},
    'captured_tabs': {
        'DUST_FRONT_LEFT': ['LEFT', 'RETURN_LEFT'],
        'DUST_BACK_LEFT': ['LEFT', 'RETURN_LEFT'],
        'DUST_FRONT_RIGHT': ['RIGHT', 'RETURN_RIGHT'],
        'DUST_BACK_RIGHT': ['RIGHT', 'RETURN_RIGHT'],
    },
    'lid_layer': ['LID', 'BRIDGE_LEFT', 'BRIDGE_RIGHT'],
    'front_layer': ['SKIRT', 'FRONT'],
    'bearing_patch': 'INSET_RECTANGLES_V1',
    'complete_tab_backing_required': False,
    'closure_model': 'GEOMETRIC_INSERTION_AND_CAPTURE_ONLY',
}
PRIMARY = (
    ('OUTER_WIDTH', 100., 'mm'), ('OUTER_LENGTH', 140., 'mm'), ('OUTER_HEIGHT', 40., 'mm'),
    ('THICKNESS', .4, 'mm'), ('COMPRESSED_CALIPER', .2, 'mm'), ('BEND_WIDTH', 1., 'mm'),
    ('FIT_CLEARANCE', .3, 'mm'), ('EAR_WIDTH', 20., 'mm'), ('EAR_DEPTH', 12., 'mm'),
    ('DUST_DEPTH', 12., 'mm'), ('SKIRT_DEPTH', 12., 'mm'), ('BEVEL', 3., 'mm'),
)
# Construction seeds for the baseline, never an alternative expression evaluator.
DERIVED = (
    ('BEND_SHIFT', .236619772368, 'compressed_caliper/2+2*bend_width/pi-bend_width/2'),
    ('BASE_WIDTH', 99.5267604553, 'outer_width-2*bend_shift'),
    ('BASE_LENGTH', 138.8267604553, 'outer_length-2*bend_shift-thickness-fit_clearance'),
    ('BACK_DEPTH', 39.5267604553, 'outer_height-2*bend_shift'),
    ('SIDE_DEPTH', 38.8267604553, 'back_depth-thickness-fit_clearance'),
    ('BRIDGE_WIDTH', 3.4, '2*bend_width+2*thickness+2*fit_clearance'),
    ('RETURN_DEPTH', 38.3633802276, 'side_depth+bend_shift-thickness-fit_clearance'),
    ('ROLL_END', 42.2267604553, 'side_depth+bridge_width'),
    ('RETURN_END', 80.5901406829, 'roll_end+return_depth'),
    ('EAR_X', 1.736619772368, 'bridge_width/2-thickness/2+bend_shift'),
    ('CORNER_CLEARANCE', 1.8, 'bend_width+2*thickness'),
    ('LID_SPAN', 139.5267604553, 'base_length+thickness+fit_clearance'),
    ('LID_Y', 178.3535209106, 'base_length+back_depth'),
    ('SKIRT_Y', 317.8802813659, 'lid_y+lid_span'),
    ('EAR_Y0', 237.7669011383, 'lid_y+base_length/2-ear_width/2'),
    ('EAR_Y1', 257.7669011383, 'lid_y+base_length/2+ear_width/2'),
    ('SLOT_HALF_WIDTH', .5, 'thickness/2+fit_clearance'),
    ('SLOT_HALF_LENGTH', 24., 'ear_width/2+ear_depth+2*bend_width'),
    ('USABLE_WIDTH', 92.2535209105, 'base_width-2*bridge_width-2*bend_shift'),
    ('USABLE_LENGTH', 138.5, 'base_length+2*bend_shift-2*thickness'),
    ('USABLE_HEIGHT', 39.2, 'outer_height-2*thickness'),
    ('CAPTURE_GAP', 1.336619772368, 'ear_x-thickness'),
)


def topology():
    result = {'BASE_FRONT': ('BASE', 'FRONT', 1), 'BASE_BACK': ('BASE', 'BACK', 1)}
    for side in ('LEFT', 'RIGHT'):
        result['BASE_'+side] = ('BASE', side, 3)
        result[side+'_BRIDGE'] = (side, 'BRIDGE_'+side, 4)
        result[side+'_RETURN'] = ('BRIDGE_'+side, 'RETURN_'+side, 4)
        result['LID_'+side] = ('LID', 'EAR_'+side, 5)
        for end in ('FRONT', 'BACK'):
            result[end+'_'+side] = (end, 'DUST_'+end+'_'+side, 2)
    result.update(BACK_LID=('BACK', 'LID', 6), LID_SKIRT=('LID', 'SKIRT', 5))
    return result


def make(overrides=None, object_id=None):
    from copy import deepcopy
    from . import structures, templates
    from .document import Boundary
    p = templates._parameters(PRIMARY, DERIVED, overrides)
    doc = structures._document(TEMPLATE, p, object_id)
    structures.process(doc)
    v = {key: row.value for key, row in p.items()}
    h, b, gap = v['THICKNESS'], v['BEND_WIDTH'], v['FIT_CLEARANCE']
    q = b+2*h
    if (v['OUTER_WIDTH'] <= 6*(2*b+2*h+2*gap) or
            v['OUTER_LENGTH'] <= v['EAR_WIDTH']+2*v['EAR_DEPTH']+8*b+4*q or
            v['OUTER_HEIGHT'] <= max(v['EAR_DEPTH'], v['SKIRT_DEPTH'])+6*q or
            v['DUST_DEPTH'] <= 2*q+v['BEVEL'] or
            2*v['DUST_DEPTH']+4*q >= v['OUTER_LENGTH'] or
            2*v['BEVEL'] >= min(v['EAR_WIDTH'], v['EAR_DEPTH']) or
            gap >= b or gap < .05):
        raise ValueError('MAILER_CLEARANCE_RANGE_UNSUPPORTED')
    # Tuple arithmetic constructs expression text and seed guesses only.
    seeds = dict((name.lower(), value) for name, value, _ in PRIMARY+DERIVED)
    def n(name):
        return name, seeds[name]
    def add(a, b):
        return a[0]+'+'+b[0], a[1]+b[1]
    def sub(a, b):
        return a[0]+'-('+b[0]+')', a[1]-b[1]
    def neg(a):
        return '-('+a[0]+')', -a[1]
    def xy(a, b):
        return a[0], b[0], a[1], b[1]
    zero=('0',0.)
    f,g,d,db,B,R,e,q = map(n, ('base_width','base_length','side_depth','back_depth',
                              'bridge_width','return_depth','ear_x','corner_clearance'))
    fq,ge,f_e = sub(f,q),sub(g,q),sub(f,e)
    regions = {'BASE': [xy(zero,q),xy(q,zero),xy(fq,zero),xy(f,q),xy(f,ge),xy(fq,g),xy(q,g),xy(zero,ge)]}
    creases = {'BASE_FRONT': (xy(q,zero),xy(fq,zero),'BASE','FRONT'),
               'BASE_BACK': (xy(q,g),xy(fq,g),'BASE','BACK')}
    for side,sgn,x in (('LEFT',-1,zero),('RIGHT',1,f)):
        outward = sub if sgn<0 else add
        xq,xd,xb,xr = outward(x,q),outward(x,d),outward(x,n('roll_end')),outward(x,n('return_end'))
        regions[side] = [xy(x,q),xy(xq,zero),xy(outward(xd,neg(q)),zero),xy(xd,q),
                         xy(xd,ge),xy(outward(xd,neg(q)),g),xy(xq,g),xy(x,ge)]
        regions['BRIDGE_'+side]=[xy(xd,q),xy(xb,q),xy(xb,ge),xy(xd,ge)]
        regions['RETURN_'+side]=[xy(xb,q),xy(outward(xr,neg(q)),q),xy(xr,add(q,q)),
                                xy(xr,sub(ge,q)),xy(outward(xr,neg(q)),ge),xy(xb,ge)]
        creases['BASE_'+side]=(xy(x,q),xy(x,ge),'BASE',side)
        creases[side+'_BRIDGE']=(xy(xd,q),xy(xd,ge),side,'BRIDGE_'+side)
        creases[side+'_RETURN']=(xy(xb,q),xy(xb,ge),'BRIDGE_'+side,'RETURN_'+side)
    for end,sgn,y,depth in (('FRONT',-1,zero,d),('BACK',1,g,db)):
        outward = sub if sgn<0 else add
        low,high,tip = outward(y,q),outward(y,sub(d,q)),outward(y,depth)
        if end == 'BACK':
            tip = n('lid_y')  # Shared topological vertex, not merely an equal expression value.
        regions[end]=[xy(q,y),xy(fq,y),xy(f_e,low),xy(f_e,high),xy(f_e,tip),
                      xy(e,tip),xy(e,high),xy(e,low)]
        for side,x,outward_x in (('LEFT',e,sub),('RIGHT',f_e,add)):
            a,bb=xy(x,low),xy(x,high)
            regions['DUST_'+end+'_'+side]=[a,bb,
                xy(outward_x(x,n('dust_depth')),outward(y,sub(sub(d,q),n('bevel')))),
                xy(outward_x(x,n('dust_depth')),outward(y,add(q,n('bevel'))))]
            creases[end+'_'+side]=(a,bb,end,'DUST_'+end+'_'+side)
    yl,yf,y0,y1=map(n,('lid_y','skirt_y','ear_y0','ear_y1'))
    regions['LID']=[xy(e,yl),xy(f_e,yl),xy(f_e,y0),xy(f_e,y1),xy(f_e,yf),xy(e,yf),xy(e,y1),xy(e,y0)]
    creases['BACK_LID']=(xy(e,yl),xy(f_e,yl),'BACK','LID')
    regions['SKIRT']=[xy(e,yf),xy(f_e,yf),xy(sub(f_e,n('bevel')),add(yf,n('skirt_depth'))),
                      xy(add(e,n('bevel')),add(yf,n('skirt_depth')))]
    creases['LID_SKIRT']=(xy(e,yf),xy(f_e,yf),'LID','SKIRT')
    for side,x,outward in (('LEFT',e,sub),('RIGHT',f_e,add)):
        a,bb=xy(x,y0),xy(x,y1)
        regions['EAR_'+side]=[a,bb,xy(outward(x,n('ear_depth')),sub(y1,n('bevel'))),
                              xy(outward(x,n('ear_depth')),add(y0,n('bevel')))]
        creases['LID_'+side]=(a,bb,'LID','EAR_'+side)
    bundle=structures._finish(doc,regions,creases)
    doc.extensions[KEY]=deepcopy(CONTRACT)
    spec=bundle['owners']['DIELINE']
    points,lines=list(spec['points']),list(spec['lines'])
    for side in ('LEFT','RIGHT'):
        # Slot coordinates belong to the original flat BRIDGE, not to the display mesh.
        center = '-side_depth-bridge_width/2' if side=='LEFT' else 'base_width+side_depth+bridge_width/2'
        seed = -d[1]-B[1]/2 if side=='LEFT' else f[1]+d[1]+B[1]/2
        xs=[(center+'-slot_half_width',seed-.5),(center+'+slot_half_width',seed+.5)]
        ys=[('base_length/2-slot_half_length',g[1]/2-24),('base_length/2+slot_half_length',g[1]/2+24)]
        loop=[]
        for a,bb in zip((xy(xs[0],ys[0]),xy(xs[1],ys[0]),xy(xs[1],ys[1]),xy(xs[0],ys[1])),
                        (xy(xs[1],ys[0]),xy(xs[1],ys[1]),xy(xs[0],ys[1]),xy(xs[0],ys[0]))):
            role='CUT_SLOT_'+side+'_'+str(len(loop))
            start=len(points)
            points.extend((a,bb))
            lines.append((role,start,start+1))
            doc.boundaries[role]=Boundary(role,'CUT','DIELINE',a[2:],bb[2:],region_roles=('BRIDGE_'+side,))
            loop.append(role)
        doc.regions['BRIDGE_'+side].metadata['cutout_loops']=[loop]
        doc.regions['EAR_'+side].metadata['mechanical_target']='BRIDGE_'+side
    spec['points'],spec['lines']=points,tuple(lines)
    return bundle


def validate(document, report):
    from .validation import cutouts, near, polygon, _inside
    if document.extensions.get(KEY) != CONTRACT:
        report('MAILER_CLOSURE_CONTRACT','邮寄盒夹持与插槽必须保留显式版本化合同')
    expected_parameters={name:(unit,'') for name,_value,unit in PRIMARY}
    expected_parameters.update({name:('mm',expression) for name,_value,expression in DERIVED})
    if set(document.parameters)!=set(expected_parameters) or any(
            (document.parameters[k].unit,document.parameters[k].expression)!=value
            for k,value in expected_parameters.items() if k in document.parameters):
        report('MAILER_DIMENSION_CONTRACT','尺寸基准或原生派生表达式发生变化')
        return
    try:
        expected=make({key:document.parameters[key].value for key,_v,_u in PRIMARY})['document']
    except ValueError:
        report('MAILER_PARAMETER_RANGE','尺寸、工艺或净空超出冻结支持范围')
        return
    if set(document.boundaries)!=set(expected.boundaries) or any(
            region.boundary_roles!=expected.regions[role].boundary_roles
            for role,region in document.regions.items() if role in expected.regions):
        report('MAILER_BOUNDARY_TOPOLOGY','刀线压线或区域环发生变化')
    expected_roles={'BASE','FRONT','BACK','LID','SKIRT'}
    for side in ('LEFT','RIGHT'):
        expected_roles.update((side,'BRIDGE_'+side,'RETURN_'+side,'EAR_'+side,
                               'DUST_FRONT_'+side,'DUST_BACK_'+side))
    if set(document.regions)!=expected_roles or len(document.joints)!=16:
        report('MAILER_REGION_TOPOLOGY','必须保留连体盖、卷折双壁、中间带及真实插耳')
    p={k:row.value for k,row in document.parameters.items()}
    for role,region in document.regions.items():
        if role in ('EAR_LEFT','EAR_RIGHT') and region.metadata!={'mechanical_target':'BRIDGE_'+role[4:]}:
            report('MAILER_INSERT_TARGET','插耳目标发生变化',(role,))
        if role not in ('BRIDGE_LEFT','BRIDGE_RIGHT'):
            if region.metadata.get('cutout_loops'):
                report('MAILER_UNDECLARED_CUTOUT','槽口只能位于冻结的卷折中间带',(role,))
            continue
        loops=region.metadata.get('cutout_loops',())
        wanted=['CUT_SLOT_'+role[7:]+'_'+str(i) for i in range(4)]
        if len(loops)!=1 or list(loops[0])!=wanted:
            report('MAILER_SLOT_TOPOLOGY','真实槽口四条 CUT 引用不完整',(role,))
            continue
        center=(-p['SIDE_DEPTH']-p['BRIDGE_WIDTH']/2 if role=='BRIDGE_LEFT' else
                p['BASE_WIDTH']+p['SIDE_DEPTH']+p['BRIDGE_WIDTH']/2)
        dx,dy=p['SLOT_HALF_WIDTH'],p['SLOT_HALF_LENGTH']
        cy=p['BASE_LENGTH']/2
        target=[(center-dx,cy-dy),(center+dx,cy-dy),(center+dx,cy+dy),(center-dx,cy+dy)]
        try:
            ring=cutouts(document,role)[0]
        except ValueError:
            report('MAILER_SLOT_COORDINATES','槽口边界未闭合',(role,))
            continue
        if len(ring)!=4 or any(not near(a,b) for a,b in zip(ring,target)) or not all(
                _inside(point,polygon(document,role)) for point in ring):
            report('MAILER_SLOT_COORDINATES','插槽坐标或所在面板不符',(role,))
        if dx*2 >= p['BRIDGE_WIDTH']-p['BEND_WIDTH']-.0001:
            report('MAILER_SLOT_CROSSES_CREASE','插槽必须落在双设计折线之间的刚片上',(role,))
    report('MAILER_RETENTION_UNCALIBRATED','只验证几何插接和夹持；未验证锁扣保持力或瓦楞压溃',severity='WARNING')


def angle(t, joint):
    from .finite_crease import _smooth
    return math.pi/2*_smooth(6*t-(joint.metadata['order']-1))


def subtract(document, role, parts):
    from .validation import cutouts
    from .folding import _native
    holes=[[(*p,0.) for p in loop] for loop in cutouts(document,role)]
    return [list(tuple(p[:2]) for p in patch) for patch in _native.subtract_polygons(
        [[(*p,0.) for p in part] for part in parts], holes)]


def critical_pairs():
    pairs=[('SKIRT','FRONT'),('LID','BRIDGE_LEFT'),('LID','BRIDGE_RIGHT')]
    for side in ('LEFT','RIGHT'):
        pairs.extend((('EAR_'+side,'BRIDGE_'+side),('RETURN_'+side,'BASE')))
        for end in ('FRONT','BACK'):
            pairs.extend((('DUST_'+end+'_'+side,side),('DUST_'+end+'_'+side,'RETURN_'+side)))
    return pairs


def bearing_patch(document,state,role,rect,side):
    """Check a declared contact block is real retained material before measuring it."""
    from . import finite_crease, folding, thickness
    x0,y0,x1,y1=rect
    if x1<=x0 or y1<=y0:
        raise ValueError('MAILER_BEARING_PATCH_INVALID')
    points=[(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
    source=finite_crease.rigid_polygons(document,role,document.parameters['BEND_WIDTH'].value)
    missing=folding._native.subtract_polygons([[(*p,0.) for p in points]],
                                               [[(*p,0.) for p in part] for part in source])
    if sum(finite_crease._area(part) for part in missing)>1e-8:
        raise ValueError('MAILER_BEARING_PATCH_NOT_IN_MATERIAL: '+role)
    solid=thickness.prism('BEARING',points,state['transforms'][role],document.parameters['THICKNESS'].value)
    return [[solid['vertices'][i] for i in solid['faces'][side]]]


def assembly(document,state):
    """Measure real finite solids; no corrected poses or overlap exemptions."""
    from . import folding, structures
    from .validation import cutouts
    p={key:row.value for key,row in document.parameters.items()}
    patches=lambda role,side:structures._patches(state,role,side)
    dimensions=[]
    vertices=[p for solid in state['solids'].values() for p in solid['vertices']]
    for axis,key in enumerate(('OUTER_WIDTH','OUTER_LENGTH','OUTER_HEIGHT')):
        measured=max(v[axis] for v in vertices)-min(v[axis] for v in vertices)
        nominal=p[key]
        dimensions.append({'parameter':key,'nominal_mm':nominal,'measured_mm':measured,
                           'max_residual_mm':abs(measured-nominal),'passed':abs(measured-nominal)<=.0001})
    for key,a,sidea,b,sideb in (('USABLE_WIDTH','RETURN_LEFT',0,'RETURN_RIGHT',0),
                               ('USABLE_LENGTH','FRONT',1,'BACK',1),('USABLE_HEIGHT','BASE',1,'LID',1)):
        measured=folding._native.measure_layer_contact(patches(a,sidea),patches(b,sideb),p[key],.0001)
        dimensions.append({'parameter':key,'nominal_mm':p[key],'measured_mm':measured['min_signed_gap_mm'],
                           'max_residual_mm':measured['max_gap_residual_mm'],
                           'passed':measured['opposed_normal_dot'] < -1+1e-8 and
                           measured['min_signed_gap_mm']>0 and measured['max_gap_residual_mm']<=.0001})
    closure={}
    for side in ('LEFT','RIGHT'):
        for end in ('FRONT','BACK'):
            role='DUST_'+end+'_'+side
            for label,source_side,target,target_side in (
                    ('OUTER_WALL',0,side,1),('RETURN_WALL',1,'RETURN_'+side,1)):
                closure[role+'_'+label]=folding._native.measure_layer_contact(
                    patches(role,source_side),patches(target,target_side),p['CAPTURE_GAP'],.0001)
                full=closure[role+'_'+label]
                # The hinge foot intentionally extends past the return wall's end relief.
                # The frozen inset block must be completely backed; full-tab plane gaps and
                # every solid remain checked as well, without an overlap allowlist.
                x=p['EAR_X'] if side=='LEFT' else p['BASE_WIDTH']-p['EAR_X']
                offsets=(2*p['CORNER_CLEARANCE'],p['DUST_DEPTH']-p['BEVEL'])
                xs=[x+(-1 if side=='LEFT' else 1)*v for v in offsets]
                y=0. if end=='FRONT' else p['BASE_LENGTH']
                ys=[y+(-1 if end=='FRONT' else 1)*v for v in (
                    p['CORNER_CLEARANCE']+p['BEVEL'],p['SIDE_DEPTH']-p['CORNER_CLEARANCE']-p['BEVEL'])]
                rect=(min(xs),min(ys),max(xs),max(ys))
                bearing=folding._native.measure_layer_contact(bearing_patch(document,state,role,rect,source_side),
                    patches(target,target_side),p['CAPTURE_GAP'],.0001)
                closure[role+'_'+label]={'full_tab_plane_measurement':full,'bearing_block':bearing,
                    'bearing_rect_flat_mm':rect,'geometric_contact_passed':bearing['geometric_contact_passed'] and
                    full['opposed_normal_dot'] < -1+1e-8 and full['max_gap_residual_mm']<=.0001}
        return_points=[v for solid in state['solids'].values() if solid.get('region_role')=='RETURN_'+side
                       for v in solid['vertices']]
        gap=min(v[2] for v in return_points)-p['THICKNESS']
        closure['RETURN_'+side+'_BASE']={'geometric_contact_passed':abs(gap-p['FIT_CLEARANCE'])<=.0001,
                                         'gap_mm':gap,'nominal_gap_mm':p['FIT_CLEARANCE']}
        bridge='BRIDGE_'+side
        hole=[folding.point(state['transforms'][bridge],xy) for xy in cutouts(document,bridge)[0]]
        low=[min(v[i] for v in hole) for i in range(3)]
        high=[max(v[i] for v in hole) for i in range(3)]
        points=[v for solid in state['solids'].values() if solid.get('region_role')=='EAR_'+side
                for v in solid['vertices']]
        elo=[min(v[i] for v in points) for i in range(3)]
        ehi=[max(v[i] for v in points) for i in range(3)]
        margins=[elo[0]-low[0],high[0]-ehi[0],elo[1]-low[1],high[1]-ehi[1]]
        depth=low[2]-p['THICKNESS']-elo[2]
        closure['EAR_'+side+'_SLOT']={'geometric_contact_passed':min(margins)>=p['FIT_CLEARANCE']-.0001
                                      and depth>p['THICKNESS'] and ehi[2]>=low[2]-p['THICKNESS'],
                                      'planar_clearances_mm':margins,'insertion_depth_mm':depth,
                                      'slot_region':bridge,'kind':'GEOMETRIC_INSERTION_ONLY',
                                      'retention_calibrated':False}
        hi=p['BRIDGE_WIDTH']-p['BEND_WIDTH']/2-p['FIT_CLEARANCE']
        lo=hi-p['BEND_WIDTH']/4
        d=p['SIDE_DEPTH']
        xs=[-d-hi,-d-lo] if side=='LEFT' else [p['BASE_WIDTH']+d+lo,p['BASE_WIDTH']+d+hi]
        rect=(min(xs),2*p['CORNER_CLEARANCE'],max(xs),3*p['CORNER_CLEARANCE'])
        closure['LID_'+bridge]=folding._native.measure_layer_contact(
            bearing_patch(document,state,bridge,rect,0),patches('LID',1),p['FIT_CLEARANCE'],.0001)
        closure['LID_'+bridge]['bearing_rect_flat_mm']=rect
    rect=(p['EAR_X']+p['BEVEL'],p['SKIRT_Y']+p['SKIRT_DEPTH']/2,
          p['BASE_WIDTH']-p['EAR_X']-p['BEVEL'],p['SKIRT_Y']+p['SKIRT_DEPTH']-p['BEND_WIDTH'])
    closure['SKIRT_FRONT']=folding._native.measure_layer_contact(
        bearing_patch(document,state,'SKIRT',rect,1),patches('FRONT',0),p['FIT_CLEARANCE'],.0001)
    closure['SKIRT_FRONT']['bearing_rect_flat_mm']=rect
    return closure,dimensions
