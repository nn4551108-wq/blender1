# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Versioned structural contracts, separate from the frozen tuck-carton topology.

Only native sketch constraints evaluate dimension expressions. Numeric values in a
template are construction seeds. Fold geometry uses the existing C++ finite strip.
"""

import math
from uuid import uuid4

from .document import Document, Joint

SLEEVE = 'SLEEVE_GLUE_LEFT_OPEN_ENDS_V1'
TRAY = 'TRAY_FOUR_GLUE_CORNERS_V1'
MAILER = 'MAILER_ROLL_WALL_EAR_SLOT_SOLID_V1'
TEMPLATES = frozenset((SLEEVE, TRAY, MAILER))
PROCESS = 'SOLID_BOARD_FINITE_STRIP_V1'


def selected(document):
    from . import mounted
    return document.template_id in TEMPLATES or mounted.selected(document)


def root_role(document):
    return 'FRONT' if document.template_id == SLEEVE else 'BASE'


def topology(template_id):
    from . import mounted
    if template_id in mounted.TEMPLATES:
        return topology(TRAY)
    if template_id == MAILER:
        from . import mailer
        return mailer.topology()
    if template_id == SLEEVE:
        return {'GLUE_ROOT': ('FRONT', 'GLUE_FLAP', 1),
                'FRONT_RIGHT': ('FRONT', 'RIGHT', 1),
                'RIGHT_BACK': ('RIGHT', 'BACK', 1),
                'BACK_LEFT': ('BACK', 'LEFT', 1)}
    if template_id == TRAY:
        result = {'BASE_NORTH': ('BASE', 'NORTH', 1), 'BASE_SOUTH': ('BASE', 'SOUTH', 1),
                  'BASE_LEFT': ('BASE', 'LEFT', 3), 'BASE_RIGHT': ('BASE', 'RIGHT', 3)}
        for end in ('NORTH', 'SOUTH'):
            for side in ('LEFT', 'RIGHT'):
                result[end+'_'+side] = (end, 'TAB_'+end+'_'+side, 2)
        return result
    raise ValueError('STRUCTURAL_TEMPLATE_UNSUPPORTED')


def process(document):
    expected = {'schema': PROCESS, 'material_structure': 'SOLID_BOARD',
                'calibration': 'UNCALIBRATED', 'glue_layer_mm': 0.,
                'model': 'CONSTANT_CURVATURE_COMPRESSED_MID'}
    if document.extensions.get('structural_process') != expected:
        raise ValueError('STRUCTURAL_PROCESS_UNSUPPORTED')
    p = document.parameters
    h, c, width = (p[key].value for key in ('THICKNESS', 'COMPRESSED_CALIPER', 'BEND_WIDTH'))
    if not 0 < c <= h or width/math.pi < h/2+1e-8:
        raise ValueError('FINITE_CREASE_RADIUS_OR_CALIPER_INVALID')
    return h, c, width


def _document(template_id, parameters, object_id):
    doc = Document(object_id or uuid4().hex, template_id, parameters=parameters)
    doc.extensions['structural_process'] = {
        'schema': PROCESS, 'material_structure': 'SOLID_BOARD',
        'calibration': 'UNCALIBRATED', 'glue_layer_mm': 0.,
        'model': 'CONSTANT_CURVATURE_COMPRESSED_MID',
    }
    return doc


def _finish(doc, regions, creases):
    """Preserve half-strip end caps as actual cut edges, not collision exemptions."""
    from . import templates
    points, indices, cuts, region_edges = [], {}, [], {}

    def index(point):
        key = point[:2]
        if key not in indices:
            indices[key] = len(points)
            points.append(point)
        return indices[key]

    for role, ring in regions.items():
        area = sum(a[2]*b[3]-b[2]*a[3] for a, b in zip(ring, ring[1:]+ring[:1]))

        def cap(point):
            for a, b in zip(ring, ring[1:]+ring[:1]):
                if point not in (a, b) or not any(
                        (a == c and b == d) or (a == d and b == c)
                        for c, d, _parent, _child in creases.values()):
                    continue
                length = math.hypot(b[2]-a[2], b[3]-a[3])
                normal = (-(b[3]-a[3])/length, (b[2]-a[2])/length)
                normal = tuple(round(n*(1 if area > 0 else -1)) for n in normal)
                expressions = tuple(point[i]+('+' if n > 0 else '-')+'bend_width/2' if n else point[i]
                                    for i, n in enumerate(normal))
                return (*expressions, point[2]+normal[0]/2, point[3]+normal[1]/2)
            return point

        edges = []
        for i, (a, b) in enumerate(zip(ring, ring[1:]+ring[:1])):
            match = next((key for key, (c, d, _parent, _child) in creases.items()
                          if (a == c and b == d) or (a == d and b == c)), None)
            if match:
                edges.append('CREASE_'+match)
                continue
            ca, cb = cap(a), cap(b)
            key = 'CUT_'+role+'_'+str(i).zfill(2)
            for name, start, end in ((key+'_CAP_A', a, ca), (key, ca, cb), (key+'_CAP_B', cb, b)):
                if start != end:
                    cuts.append((name, index(start), index(end)))
                    edges.append(name)
        region_edges[role] = edges
    lines = [('CREASE_'+key, index(a), index(b)) for key, (a, b, _p, _c) in creases.items()]
    hinges = [('CREASE_'+key, parent, child) for key, (_a, _b, parent, child) in creases.items()]
    bundle = templates._finish(doc, points, cuts, lines, region_edges, hinges)
    for key, (_parent, _child, order) in topology(doc.template_id).items():
        doc.joints['HINGE_'+key].metadata['order'] = order
    return bundle


def sleeve(overrides=None, object_id=None):
    from .templates import _parameters
    parameters = _parameters((
        ('ITEM_WIDTH', 80., 'mm'), ('ITEM_HEIGHT', 50., 'mm'), ('ITEM_LENGTH', 110., 'mm'),
        ('SLIDE_CLEARANCE', .6, 'mm'), ('AXIAL_LENGTH', 120., 'mm'),
        ('THICKNESS', .4, 'mm'), ('COMPRESSED_CALIPER', .2, 'mm'), ('BEND_WIDTH', 1., 'mm'),
        ('GLUE_WIDTH', 12., 'mm'), ('GLUE_BEVEL', 4., 'mm'),
    ), (
        ('SEAM_OCCUPANCY', .4, 'thickness'),
        ('INNER_LENGTH', 81.6, 'item_width+2*slide_clearance+seam_occupancy'),
        ('INNER_WIDTH', 51.2, 'item_height+2*slide_clearance'),
        ('BEND_SHIFT', .236619772368, 'compressed_caliper/2+2*bend_width/pi-bend_width/2'),
        ('SPAN_LENGTH', 81.1267604553, 'inner_length+thickness-2*bend_shift'),
        ('BACK_SPAN', 81.5267604553, 'span_length+thickness'),
        ('SPAN_WIDTH', 51.5267604553, 'inner_width+2*thickness-2*bend_shift'),
        ('X_BACK', 132.653520911, 'span_length+span_width'),
        ('X_LEFT', 214.180281366, 'x_back+back_span'),
        ('X_END', 265.707041821, 'x_left+span_width'),
        ('CORNER_CLEARANCE', 1.8, 'bend_width+2*thickness'),
    ), overrides)
    doc = _document(SLEEVE, parameters, object_id)
    process(doc)
    p = {k: v.value for k, v in parameters.items()}
    if (p['GLUE_WIDTH']+2*(p['BEND_WIDTH']+2*p['THICKNESS']) >= p['ITEM_HEIGHT'] or
            2*(p['GLUE_BEVEL']+p['BEND_WIDTH']+2*p['THICKNESS']) >= p['AXIAL_LENGTH'] or
            p['ITEM_LENGTH'] > p['AXIAL_LENGTH']):
        raise ValueError('SLEEVE_CLEARANCE_CONSUMES_PANEL')
    # Expressions below intentionally retain default seeds for every size.
    def xy(x, y):
        return (x[0], y[0], x[1], y[1])
    q, y0, y1, yend = ('corner_clearance', 1.8), ('0', 0.), ('axial_length-corner_clearance', 118.2), ('axial_length', 120.)
    xs = [('0', 0.), ('span_length', 81.1267604553), ('x_back', 132.653520911),
          ('x_left', 214.180281366), ('x_end', 265.707041821)]
    regions = {}
    for role, a, b in zip(('FRONT', 'RIGHT', 'BACK', 'LEFT'), xs, xs[1:]):
        aq, bq = (a[0]+'+corner_clearance', a[1]+1.8), (b[0]+'-corner_clearance', b[1]-1.8)
        regions[role] = [xy(a, q), xy(aq, y0), xy(bq, y0), xy(b, q),
                         xy(b, y1), xy(bq, yend), xy(aq, yend), xy(a, y1)]
    regions['GLUE_FLAP'] = [xy(xs[0], q), xy(xs[0], y1),
                            ('-glue_width', 'axial_length-corner_clearance-glue_bevel', -12., 114.2),
                            ('-glue_width', 'corner_clearance+glue_bevel', -12., 5.8)]
    creases = {key: (xy(xs[i], q), xy(xs[i], y1), parent, child)
               for key, i, parent, child in (('GLUE_ROOT', 0, 'FRONT', 'GLUE_FLAP'),
                                            ('FRONT_RIGHT', 1, 'FRONT', 'RIGHT'),
                                            ('RIGHT_BACK', 2, 'RIGHT', 'BACK'),
                                            ('BACK_LEFT', 3, 'BACK', 'LEFT'))}
    bundle = _finish(doc, regions, creases)
    doc.joints['GLUE_MAIN'] = Joint('GLUE_MAIN', 'GLUE', ('GLUE_FLAP', 'LEFT'),
                                   surface_sides=('OUTER', 'INNER'),
                                   metadata={'target_side': 'INNER', 'flat_target_shift_parameter': 'X_END'})
    for b in doc.boundaries.values():
        if b.kind == 'CUT' and b.region_roles[0] != 'GLUE_FLAP':
            b.is_opening = b.start_mm[1] == b.end_mm[1] and b.start_mm[1] in (0., 120.)
    return bundle


def tray(overrides=None, object_id=None):
    from .templates import _parameters
    parameters = _parameters((
        ('OUTER_WIDTH',80.,'mm'), ('OUTER_LENGTH',110.,'mm'), ('OUTER_HEIGHT',50.,'mm'),
        ('THICKNESS',.4,'mm'), ('COMPRESSED_CALIPER',.2,'mm'), ('BEND_WIDTH',1.,'mm'),
        ('TAB_DEPTH',12.,'mm'), ('TAB_BEVEL',3.,'mm'),
    ), (
        ('BEND_SHIFT',.236619772368,'compressed_caliper/2+2*bend_width/pi-bend_width/2'),
        ('BASE_WIDTH',79.5267604553,'outer_width-2*bend_shift'),
        ('BASE_LENGTH',109.526760455,'outer_length-2*bend_shift'),
        ('WALL_DEPTH',49.7633802276,'outer_height-bend_shift'),
        ('CORNER_CLEARANCE',1.8,'bend_width+2*thickness'),
    ),overrides)
    doc=_document(TRAY,parameters,object_id)
    process(doc)
    p={k:v.value for k,v in parameters.items()}
    if (2*p['TAB_DEPTH']+4*p['BEND_WIDTH']>=p['OUTER_LENGTH'] or
            2*(p['BEND_WIDTH']+2*p['THICKNESS']+p['TAB_BEVEL'])>=p['OUTER_HEIGHT'] or
            p['OUTER_WIDTH']<=4*(p['BEND_WIDTH']+2*p['THICKNESS'])):
        raise ValueError('TRAY_CORNER_CLEARANCE_INVALID')
    f,g,d,q=79.5267604553,109.526760455,49.7633802276,1.8
    regions={
        'BASE':[('0','corner_clearance',0,q),('corner_clearance','0',q,0),
                ('base_width-corner_clearance','0',f-q,0),('base_width','corner_clearance',f,q),
                ('base_width','base_length-corner_clearance',f,g-q),
                ('base_width-corner_clearance','base_length',f-q,g),
                ('corner_clearance','base_length',q,g),('0','base_length-corner_clearance',0,g-q)],
        'LEFT':[('0','corner_clearance',0,q),('-corner_clearance','0',-q,0),
                ('-wall_depth','0',-d,0),('-wall_depth','base_length',-d,g),
                ('-corner_clearance','base_length',-q,g),('0','base_length-corner_clearance',0,g-q)],
        'RIGHT':[('base_width','corner_clearance',f,q),('base_width+corner_clearance','0',f+q,0),
                 ('base_width+wall_depth','0',f+d,0),('base_width+wall_depth','base_length',f+d,g),
                 ('base_width+corner_clearance','base_length',f+q,g),
                 ('base_width','base_length-corner_clearance',f,g-q)],
    }
    creases={'BASE_LEFT':(regions['BASE'][0],regions['BASE'][7],'BASE','LEFT'),
             'BASE_RIGHT':(regions['BASE'][3],regions['BASE'][4],'BASE','RIGHT'),
             'BASE_NORTH':(regions['BASE'][6],regions['BASE'][5],'BASE','NORTH'),
             'BASE_SOUTH':(regions['BASE'][1],regions['BASE'][2],'BASE','SOUTH')}
    for end,sy,y in (('NORTH',1,g),('SOUTH',-1,0)):
        ye='base_length' if sy==1 else '0'
        low=ye+('+' if sy==1 else '-')+'corner_clearance'
        high=ye+('+' if sy==1 else '-')+'wall_depth'+('-' if sy==1 else '+')+'corner_clearance'
        tip=ye+('+' if sy==1 else '-')+'wall_depth'
        regions[end]=[(x,yy,sx,vy) for x,yy,sx,vy in (
            ('corner_clearance',ye,q,y),('base_width-corner_clearance',ye,f-q,y),
            ('base_width-thickness',low,f-.4,y+sy*q),('base_width-thickness',high,f-.4,y+sy*(d-q)),
            ('base_width-corner_clearance',tip,f-q,y+sy*d),('corner_clearance',tip,q,y+sy*d),
            ('thickness',high,.4,y+sy*(d-q)),('thickness',low,.4,y+sy*q))]
        for side,i,j,xe,x,sign in (('LEFT',7,6,'thickness',.4,-1),
                                  ('RIGHT',2,3,'base_width-thickness',f-.4,1)):
            a,b=regions[end][i],regions[end][j]
            regions['TAB_'+end+'_'+side]=[a,b,
                (xe+('+' if sign==1 else '-')+'tab_depth',high+('-' if sy==1 else '+')+'tab_bevel',x+sign*12,y+sy*(d-q-3)),
                (xe+('+' if sign==1 else '-')+'tab_depth',low+('+' if sy==1 else '-')+'tab_bevel',x+sign*12,y+sy*(q+3))]
            creases[end+'_'+side]=(a,b,end,'TAB_'+end+'_'+side)
    bundle=_finish(doc,regions,creases)
    for end in ('NORTH','SOUTH'):
        for side in ('LEFT','RIGHT'):
            key='GLUE_'+end+'_'+side
            doc.joints[key]=Joint(key,'GLUE',('TAB_'+end+'_'+side,side),surface_sides=('OUTER','INNER'),
                                   metadata={'target_side':'INNER','assembly_order':'TABS_BEFORE_SIDE_WALLS'})
    return bundle


def make(template_id, overrides=None, object_id=None):
    if template_id == MAILER:
        from . import mailer
        return mailer.make(overrides, object_id)
    if template_id == SLEEVE:
        return sleeve(overrides, object_id)
    if template_id == TRAY:
        return tray(overrides, object_id)
    raise ValueError('STRUCTURAL_TEMPLATE_UNSUPPORTED')


def validate(document, report):
    process(document)
    expected = topology(document.template_id)
    hinges = {key: joint for key, joint in document.joints.items() if joint.kind == 'HINGE'}
    if set(hinges) != {'HINGE_'+key for key in expected}:
        report('STRUCTURAL_HINGE_TOPOLOGY', '铰链集合与冻结结构不符')
    for key, (parent, child, order) in expected.items():
        joint = hinges.get('HINGE_'+key)
        if joint is None:
            continue
        if (tuple(joint.region_roles) != (parent, child) or
                joint.metadata != {'fold_side': 'INNER', 'target_angle': math.pi/2, 'order': order} or
                joint.boundary_roles != ('CREASE_'+key,) or
                set(document.boundaries['CREASE_'+key].region_roles) != {parent, child}):
            report('STRUCTURAL_HINGE_CONTRACT', '折向、层序或压线邻接发生变化', (joint.role,))
    if document.template_id == SLEEVE:
        glue = document.joints.get('GLUE_MAIN')
        if (glue is None or glue.region_roles != ('GLUE_FLAP', 'LEFT') or
                glue.surface_sides != ('OUTER', 'INNER')):
            report('GLUE_SIDE', '套筒糊口外面必须贴左壁内面')
        if len(document.regions) != 5 or len(document.joints) != 5:
            report('STRUCTURAL_REGION_TOPOLOGY', '套筒仅四壁、糊口和两个开口')
    elif document.template_id == TRAY:
        if len(document.regions) != 9 or len(document.joints) != 12:
            report('STRUCTURAL_REGION_TOPOLOGY', '托盘必须保留底、四壁和四个角部糊口')
        for end in ('NORTH','SOUTH'):
            for side in ('LEFT','RIGHT'):
                key='GLUE_'+end+'_'+side
                joint=document.joints.get(key)
                if (joint is None or joint.kind!='GLUE' or
                        joint.region_roles!=('TAB_'+end+'_'+side,side) or
                        joint.surface_sides!=('OUTER','INNER')):
                    report('GLUE_SIDE','托盘角襟片 OUTER 必须贴侧壁 INNER',(key,))
    elif document.template_id == MAILER:
        from . import mailer
        mailer.validate(document, report)
    report('STRUCTURAL_UNCALIBRATED', '实心纸板有限压痕几何；材料力学与制造未经校准', severity='WARNING')


def tree(document):
    from .validation import validate as validate_document
    if any(issue.severity == 'ERROR' for issue in validate_document(document)):
        raise ValueError('STRUCTURAL_DOCUMENT_INVALID')
    pending = [document.joints['HINGE_'+key] for key in topology(document.template_id)]
    reached, result = {root_role(document)}, []
    while pending:
        ready = [joint for joint in pending if joint.region_roles[0] in reached]
        if not ready:
            raise ValueError('STRUCTURAL_TREE_CYCLIC')
        for joint in ready:
            if joint.region_roles[1] in reached:
                raise ValueError('STRUCTURAL_TREE_AMBIGUOUS')
            reached.add(joint.region_roles[1])
            result.append(joint)
            pending.remove(joint)
    if reached != set(document.regions):
        raise ValueError('STRUCTURAL_TREE_INCOMPLETE')
    return result


def angle(document, t, joint):
    from .finite_crease import _smooth
    if document.template_id == MAILER:
        from . import mailer
        return mailer.angle(t, joint)
    if document.template_id == SLEEVE:
        return math.pi/2*_smooth(t)
    return math.pi/2*_smooth(3*t-(joint.metadata['order']-1))


def _patches(state, role, side):
    return [[solid['vertices'][i] for i in solid['faces'][side]]
            for solid in state['solids'].values() if solid.get('region_role') == role]


def evaluate(document, t):
    from . import finite_crease, folding
    state = finite_crease.geometry(document, t)
    collision = finite_crease.collisions(state['solids'])
    closure, dimensions = {}, []
    if document.template_id == SLEEVE:
        glue = folding._native.measure_layer_contact(_patches(state, 'GLUE_FLAP', 0),
                                                     _patches(state, 'LEFT', 1), 0., .0001)
        closure['GLUE_MAIN'] = glue
        for parameter, a, b in (('INNER_LENGTH', 'LEFT', 'RIGHT'), ('INNER_WIDTH', 'FRONT', 'BACK')):
            value = document.parameters[parameter].value
            measured = folding._native.measure_layer_contact(_patches(state, a, 1), _patches(state, b, 1), value, .0001)
            dimensions.append({'parameter': parameter, 'nominal_mm': value,
                               'measured_mm': measured['min_signed_gap_mm'],
                               'max_residual_mm': measured['max_gap_residual_mm'],
                               'passed': measured['opposed_normal_dot'] < -1+1e-8 and
                               measured['min_signed_gap_mm'] > 0 and measured['max_gap_residual_mm'] <= .0001})
    elif document.template_id == TRAY:
        for key,joint in document.joints.items():
            if joint.kind=='GLUE':
                closure[key]=folding._native.measure_layer_contact(_patches(state,joint.region_roles[0],0),
                    _patches(state,joint.region_roles[1],1),0.,.0001)
        vertices=[p for solid in state['solids'].values() for p in solid['vertices']]
        for axis,parameter in enumerate(('OUTER_WIDTH','OUTER_LENGTH','OUTER_HEIGHT')):
            measured=max(p[axis] for p in vertices)-min(p[axis] for p in vertices)
            nominal=document.parameters[parameter].value
            dimensions.append({'parameter':parameter,'nominal_mm':nominal,'measured_mm':measured,
                               'max_residual_mm':abs(measured-nominal),'passed':abs(measured-nominal)<=.0001})
    elif document.template_id == MAILER:
        from . import mailer
        if t == 1.:
            closure,dimensions=mailer.assembly(document,state)
        else:
            closure={'FINAL_POSE_ONLY':{'geometric_contact_passed':False,'evaluated_at_t':1.}}
    state['closure'] = closure
    state['collision'] = collision
    collision['assembly'] = {'contacts': closure, 'inner_reference_dimensions': dimensions,
                             'max_attachment_error_mm': state['max_attachment_error_mm'],
                             'material_calibration': 'UNCALIBRATED', 'manufacturing_validated': False}
    if document.template_id == SLEEVE and t == 1:
        collision['assembly']['item_envelope'] = item_envelope(document, state)
    collision['assembly']['passed'] = (collision['passed'] and all(row['passed'] for row in dimensions) and
                                       all(row['geometric_contact_passed'] for row in closure.values()) and
                                       state['max_attachment_error_mm'] <= .0001 and
                                       collision['assembly'].get('item_envelope', {}).get('passed', True))
    return state


def item_envelope(document, state=None):
    """Check a real rectangular item against every finite strip and glued layer."""
    from . import finite_crease, folding, thickness
    state = state or finite_crease.geometry(document, 1.)
    p = {key: row.value for key, row in document.parameters.items()}
    left = _patches(state, 'LEFT', 1)[0][0][0]
    right = _patches(state, 'RIGHT', 1)[0][0][0]
    bottom = p['THICKNESS']
    roof = _patches(state, 'BACK', 1)[0][0][2]
    margin = p['SLIDE_CLEARANCE']
    x, y, z = left+p['SEAM_OCCUPANCY']+margin, (p['AXIAL_LENGTH']-p['ITEM_LENGTH'])/2, bottom+margin
    w, length, height = p['ITEM_WIDTH'], p['ITEM_LENGTH'], p['ITEM_HEIGHT']
    matrix = tuple(tuple(float(i == j) if j < 3 else (x,y,z)[i] for j in range(4))
                   for i in range(3))+((0.,0.,0.,1.),)
    item = thickness.prism('ITEM_ENVELOPE', [(0,0),(w,0),(w,length),(0,length)], matrix, height)
    solids = list(state['solids'].values())+[item]
    contacts = folding._native.contacts(solids, .0001)
    penetration = [row for row in contacts if len(solids)-1 in row[:2] and row[2]['kind'] != 'TOUCHING']
    gaps = [x-(left+p['SEAM_OCCUPANCY']), right-(x+w), z-bottom, roof-(z+height)]
    return {'basis': 'RECTANGULAR_ITEM_AND_GLUE_INTRUSION', 'dimensions_mm': [w,length,height],
            'origin_mm': [x,y,z], 'required_per_side_mm': margin, 'actual_side_gaps_mm': gaps,
            'checked_solids': len(solids)-1, 'penetration_pairs': len(penetration),
            'passed': not penetration and min(gaps) >= margin-.0001 and y >= 0,
            'capacity_claim': False}


def verify_path(document, *, continuous=True):
    """All-solid discrete audit plus explicitly scoped native continuous pairs."""
    from . import finite_crease, folding
    final = evaluate(document, 1.)['collision']
    failures, max_attachment = [], 0.
    samples = [i/60 for i in range(61)]
    if document.template_id == MAILER:
        samples=sorted(set(samples+[i/6+offset for i in range(7) for offset in (-.0001,.0001)
                                    if 0<=i/6+offset<=1]))
    for t in samples:
        state = finite_crease.geometry(document, t)
        collision = finite_crease.collisions(state['solids'])
        max_attachment = max(max_attachment, state['max_attachment_error_mm'])
        if not collision['passed']:
            failures.append({'t': t, 'collisions': collision['collisions']})
    result = {'method': 'ALL_FINITE_SOLIDS_DISCRETE_V1', 'sample_count': len(samples),
              'source_fingerprint': finite_crease.fingerprint(document),
              'sampled_passed': not failures, 'final_passed': final['assembly']['passed'],
              'failures': failures, 'max_attachment_error_mm': max_attachment,
              'continuous_collision_proven': False, 'smooth_shell_proven': False,
              'calibration': 'UNCALIBRATED'}
    if continuous:
        h,c,width,joints,sources = finite_crease._context(document)
        roles = [root_role(document)]+[j.region_roles[1] for j in joints]
        panels = [dict(s,node=roles.index(s['region_role'])) for s in sources.values()]
        keys = list(sources)
        owners = [s['region_role'] for s in sources.values()]
        pairs=set()
        declared=[joint.region_roles for joint in document.joints.values() if joint.kind=='GLUE']
        if document.template_id == MAILER:
            from . import mailer
            declared=mailer.critical_pairs()
        for source,target in declared:
            for i,a in enumerate(owners):
                for j,b in enumerate(owners):
                    if a==source and b==target:
                        pairs.add(tuple(sorted((i,j))))
        pairs=sorted(pairs)
        stages=[]
        boundaries=(tuple(i/6 for i in range(7)) if document.template_id==MAILER else
                    (0.,1.) if document.template_id==SLEEVE else (0.,1/3,2/3,1.))
        for start,end in zip(boundaries,boundaries[1:]):
            steps=[]
            for joint in joints:
                line=document.boundaries[joint.boundary_roles[0]]
                steps.append((roles.index(joint.region_roles[0]),(*line.start_mm,0.),(*line.end_mm,0.),
                    folding.child_side(document,joint),angle(document,start,joint),width,h,c))
            rows=folding._native.finite_crease_sweep(steps,[angle(document,end,j) for j in joints],
                                                    panels,pairs,8,.0001,50000)
            stages.append({'start':start,'end':end,'rows':rows})
        result['continuous']={'scope':('DECLARED_MAILER_MECHANICAL_RIGID_PIECES' if document.template_id==MAILER
                                       else 'DECLARED_GLUE_SOURCE_TARGET_RIGID_PIECES'),'pair_count':len(pairs),
            'stages':stages,'critical_pairs_proven':bool(pairs) and
            all(row['status']=='PROVEN' for stage in stages for row in stage['rows'])}
        if document.template_id == MAILER:
            result['continuous'].update(piece_roles=keys,declared_region_pairs=declared)
    return result
