# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""A single-web topology. It is not inferred from two-film or gusset documents."""

import math
from uuid import uuid4

from .document import Boundary, Document, Joint, Region

TEMPLATE = 'SINGLE_WEB_LAP_BOTTOM_SEAL_V1'
LABEL = '单膜筒状袋 · 搭接纵封'
PRIMARY = ('POUCH_WIDTH', 'POUCH_HEIGHT', 'LAP_WIDTH', 'SEAL_WIDTH', 'LAYOUT_GAP')


def selected(document):
    return document.template_id == TEMPLATE


def dimensions(document):
    return tuple(document.parameters[k].value for k in PRIMARY[:4])


def _check(w, h, lap, seal):
    if not all(math.isfinite(v) and 0 < v <= 100000 for v in (w, h, lap, seal)) or w <= 5*lap or h <= seal+1:
        raise ValueError('TUBE_DIMENSIONS_UNSUPPORTED')


def seals(document):
    w, h, lap, seal = dimensions(document)
    c = w-lap
    return {
        'SEAL_LONGITUDINAL': Joint('SEAL_LONGITUDINAL', 'HEAT_SEAL', ('WEB', 'WEB'),
            surface_sides=('OUTER', 'INNER'), areas_mm=((0., 0., lap, h), (c, 0., w, h)),
            metadata={'reverse_u': False, 'purpose': 'LAP_NOT_FIN_SEAL', 'layer_stack': ['WEB_START', 'WEB_END']}),
        'SEAL_BOTTOM': Joint('SEAL_BOTTOM', 'HEAT_SEAL', ('WEB', 'WEB'),
            surface_sides=('INNER', 'INNER'), areas_mm=((0., 0., c/2, seal), (c/2, 0., c, seal)),
            metadata={'reverse_u': True, 'purpose': 'FOLDED_FLAT_BOTTOM',
                      'lap_corner': 'DESIGNED_EXTRA_PLY', 'layer_stack': ['WEB_FRONT_HALF', 'WEB_BACK_HALF']}),
    }


def make(overrides=None, object_id=None):
    from .templates import _parameters
    parameters = _parameters(tuple(zip(PRIMARY, (300, 220, 12, 8, 20), ('mm',)*5)), (
        ('CIRCUMFERENCE', 288, 'pouch_width-lap_width'),
        ('HALF_CIRCUMFERENCE', 144, 'circumference/2'),
        ('TUBE_RADIUS', 288/(2*math.pi), 'circumference/6.283185307179586'),
    ), overrides)
    doc = Document(object_id or uuid4().hex, TEMPLATE, dimension_basis='OUTER_CUT', parameters=parameters)
    _check(*dimensions(doc))
    w, h, lap, seal = dimensions(doc)
    points = (('0', '0', 0., 0.), ('pouch_width', '0', w, 0.),
              ('pouch_width', 'pouch_height', w, h), ('0', 'pouch_height', 0., h))
    lines = tuple(('EDGE_WEB_'+str(i), i, (i+1)%4) for i in range(4))
    for key, a, b in lines:
        doc.boundaries[key] = Boundary(key, 'CUT', 'WEB', points[a][2:], points[b][2:],
                                       region_roles=('WEB',), is_opening=a == 2)
    doc.regions['WEB'] = Region('WEB', 'WEB', tuple(key for key,a,b in lines),
        uv_source={'space': 'DIELINE_MM', 'owner_role': 'WEB'},
        metadata={'layout_offset_mm': [0., 0.], 'opening': 'TOP', 'flat_outer_normal_z': 1,
                  'film_reference': True, 'single_continuous_web': True})
    doc.joints.update(seals(doc))
    return {'document': doc, 'owners': {'WEB': {'points': points, 'lines': lines, 'display_offset_mm': (0.,0.)}}}


def synchronize(document, objects):
    for role, joint in seals(document).items():
        document.joints[role].areas_mm = joint.areas_mm


def validate(document, report):
    from . import softbag
    try:
        _check(*dimensions(document))
        if set(document.regions) != {'WEB'} or set(document.joints) != set(seals(document)):
            raise ValueError('TUBE_INDEPENDENT_TOPOLOGY_REQUIRED')
        for role, expected in seals(document).items():
            actual = document.joints[role]
            if (actual.kind != expected.kind or tuple(actual.region_roles) != expected.region_roles or
                    tuple(actual.surface_sides) != expected.surface_sides or
                    actual.metadata != expected.metadata or
                    len(actual.areas_mm) != 2 or any(math.dist(a,b)>1e-4 for a,b in zip(actual.areas_mm,expected.areas_mm))):
                raise ValueError('TUBE_SEAL_PAIR_SIDE_OR_AREA_INVALID: '+role)
        w,h,lap,s = dimensions(document)
        if set(document.boundaries) != {'EDGE_WEB_'+str(i) for i in range(4)}:
            raise ValueError('TUBE_WEB_BOUNDARIES_INVALID')
        expected = ((0.,0.), (w,0.), (w,h), (0.,h))
        for i in range(4):
            b = document.boundaries['EDGE_WEB_'+str(i)]
            if (math.dist(b.start_mm,expected[i]) > 1e-4 or math.dist(b.end_mm,expected[(i+1)%4]) > 1e-4 or
                    b.is_opening != (i == 2) or b.owner_role != 'WEB' or b.kind != 'CUT'):
                raise ValueError('TUBE_WEB_CUT_OR_OPENING_INVALID')
        if softbag.configuration(document)['condition'] != 'SEALED':
            raise ValueError('TUBE_FIXED_APPEARANCE_ONLY')
        report('TUBE_UNCALIBRATED', '单膜搭接纵封；底封三层角部需工艺验证，未校准外观', severity='WARNING')
    except (KeyError, ValueError, TypeError) as error:
        report('TUBE_CONTRACT_INVALID', str(error))


def points(document, owner, samples):
    from .folding import _native
    if owner != 'WEB':
        raise ValueError('TUBE_OWNER_INVALID')
    return _native.single_web_points(*dimensions(document), [(*p[:2],0.) for p in samples])


def geometry(document, segments=48):
    from mathutils import Vector
    from .folding import _native
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('TUBE_STRUCTURE_INVALID')
    if type(segments) is not int or not 16 <= segments <= 128:
        raise ValueError('TUBE_SEGMENT_BUDGET')
    w,h,lap,s = dimensions(document)
    c = w-lap
    xs = sorted(set([0., lap, c/2, c]+[c*i/segments for i in range(segments+1)]))
    ys = sorted(set([0., s, h]+[s+(h-s)*i/segments for i in range(segments+1)]))
    src = [(x,y) for y in ys for x in xs]
    state = dict(vertices=points(document,'WEB',src), source_mm=src, faces=[], owners=[],
                 seal_masks=[], back_owners=[], back_source_mm=[])
    nx = len(xs)
    for j in range(len(ys)-1):
        for i in range(nx-1):
            bottom = ys[j+1] <= s+1e-8
            if bottom and xs[i] >= c/2-1e-8:
                continue
            a = j*nx+i
            for f in ((a,a+1,a+nx+1),(a,a+nx+1,a+nx)):
                # Zero-area pole faces are not manufactured material or collision witnesses.
                v = [Vector(state['vertices'][k]) for k in f]
                if (v[1]-v[0]).cross(v[2]-v[0]).length < 1e-10:
                    continue
                mask = int(xs[i+1] <= lap+1e-8) | (int(bottom)*4)
                state['faces'].append(f)
                state['owners'].append(0)
                state['seal_masks'].append(mask)
                state['back_owners'].append(0)
                state['back_source_mm'].append([(c-x,y) if bottom else (x+c,y) if mask & 1 else (x,y)
                                                 for x,y in (src[k] for k in f)])
    state['self_intersections'] = _native.softbag_intersections(state['vertices'],state['faces'])
    if state['self_intersections']:
        raise ValueError('TUBE_DISCRETE_INTERSECTION: '+str(state['self_intersections']))
    return state


def report(document, state):
    from mathutils import Vector
    w,h,lap,s = dimensions(document)
    c=w-lap
    error,orientation_error=0.,0.
    for role,joint in document.joints.items():
        a,b=joint.areas_mm
        pairs=[(i/8,j/8) for i in range(9) for j in range(9)]
        aa=[(a[0]+(a[2]-a[0])*u,a[1]+(a[3]-a[1])*v) for u,v in pairs]
        bb=[(b[0]+(b[2]-b[0])*(1-u if joint.metadata['reverse_u'] else u),b[1]+(b[3]-b[1])*v) for u,v in pairs]
        error=max(error,*(math.dist(x,y) for x,y in zip(points(document,'WEB',aa),points(document,'WEB',bb))))
        normals=[]
        for rect,side in zip(joint.areas_mm,joint.surface_sides):
            x,y=(rect[0]+rect[2])/2,(rect[1]+rect[3])/2
            p,px,py=map(Vector,points(document,'WEB',[(x,y),(x+1e-5,y),(x,y+1e-5)]))
            n=(px-p).cross(py-p).normalized()
            normals.append(n*(-1 if side=='INNER' else 1))
        orientation_error=max(orientation_error,abs(1+normals[0].dot(normals[1])))
    return dict(model=TEMPLATE,backend='CPP_SINGLE_WEB_V1',appearance_preview=True,material_calibration='UNCALIBRATED',
                reference_film_count=1,reference_size_mm=[w,h],longitudinal_seal='OUTER_TO_INNER_LAP',
                seal_width_mm=s,lap_width_mm=lap,open_top_perimeter_mm=c,open_top_center_gap_mm=2*c/(2*math.pi),
                paired_seal_max_distance_mm=error,paired_surface_opposition_error=orientation_error,
                discrete_triangle_intersections=state['self_intersections'],
                appearance_geometry_passed=error < 1e-4 and orientation_error < 1e-4 and state['self_intersections']==0,
                lower_transition_inextensibility_proven=False,continuous_surface_certified=False,
                manufacturing_validated=False,fill_capacity=None,pressure_pa=None,gas_quantity=None,
                seal_strength_n=None,top_cap_faces=0,vertex_count=len(state['vertices']),face_count=len(state['faces']))


def mapper(document):
    w,h,_lap,_seal=dimensions(document)
    def mapped(role, vertices):
        samples=[]
        pairs=list(zip(vertices,vertices[1:]))
        if len(vertices)>2:pairs.append((vertices[-1],vertices[0]))
        for a,b in pairs:
            n=max(1,min(4096,math.ceil(math.dist(a[:2],b[:2])/2)))
            samples.extend((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(n))
        if len(vertices)==2:samples.append(vertices[-1][:2])
        # Opening arrows extend beyond the reference cut. Clamp only the display
        # marks, as for the existing pouch mapper; reference and UV data stay exact.
        return points(document,role,[(max(0.,min(w,x)),max(0.,min(h,y))) for x,y in samples])
    return mapped
