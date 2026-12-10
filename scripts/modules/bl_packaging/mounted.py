# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later
"""Four real connections on one finite-crease tray, checked as a complete assembly."""

from copy import deepcopy
import math

from . import structures
from .document import Boundary, Joint
from .folding import IDENTITY, _native, point, inverse_point
from .validation import TOLERANCE_MM, cutouts, polygon

STAPLE = 'TRAY_FOUR_PREPUNCHED_STAPLES_V1'
LOCK = 'TRAY_FOUR_CAPPED_FOLD_EAR_LOCKS_V1'
TEMPLATES = frozenset((STAPLE, LOCK))
LABELS = {STAPLE: '开口托盘 · 四角预冲孔钉合', LOCK: '开口托盘 · 四角挡帽折耳锁销'}
BASE = dict(OUTER_WIDTH=80., OUTER_LENGTH=110., OUTER_HEIGHT=50., THICKNESS=.4,
            COMPRESSED_CALIPER=.2, BEND_WIDTH=1., TAB_DEPTH=12., TAB_BEVEL=3.)
DEFAULTS = {
    STAPLE: BASE | dict(STAPLE_PITCH=12., WIRE_SIZE=.6, HOLE_CLEARANCE=.05, LEG_LENGTH=4.8),
    LOCK: BASE | dict(NECK_WIDTH=8., HEAD_WIDTH=16., HEAD_DEPTH=3., SLOT_LENGTH=10.,
                      SLOT_WIDTH=6., CAP_WIDTH=14., CAP_DEPTH=8.),
}


def selected(document):
    return document.template_id in TEMPLATES


def _values(document):
    return {k: v.value for k, v in document.parameters.items()}


def locations(document):
    p = _values(document)
    f, g, d, h, a = (p['BASE_WIDTH'], p['BASE_LENGTH'], p['WALL_DEPTH'], p['THICKNESS'], p['TAB_DEPTH']/2)
    result = {}
    for end, sy in (('SOUTH', -1), ('NORTH', 1)):
        for side, sx in (('LEFT', 1), ('RIGHT', -1)):
            name = end+'_'+side
            result[name] = dict(tab='TAB_'+name, wall=side, sign=sx,
                tab_xy=(h-a if sx > 0 else f-h+a, sy*d/2+(g if sy > 0 else 0)),
                wall_xy=(-d/2 if sx > 0 else f+d/2, a if sy < 0 else g-a))
    return result


def make(template, overrides=None, object_id=None):
    from .templates import _parameters
    if template not in TEMPLATES:
        raise ValueError('MOUNTED_TEMPLATE_UNSUPPORTED')
    extra = {k: v for k, v in DEFAULTS[template].items() if k not in BASE}
    supplied = dict(overrides or {})
    parameters = _parameters(tuple((k, v, 'mm') for k, v in extra.items()), (),
                             {k: v for k, v in supplied.items() if k in extra})
    if supplied.keys()-DEFAULTS[template].keys():
        raise ValueError('MOUNTED_UNKNOWN_DIMENSION')
    bundle = structures.tray({k: v for k, v in supplied.items() if k in BASE}, object_id)
    doc = bundle['document']
    doc.template_id = template
    doc.parameters.update(parameters)
    doc.parameters.update(_parameters((), (('MOUNT_INSET', 6., 'tab_depth/2'),
                                            ('MOUNT_HEIGHT', 24., 'wall_depth/2')), None))
    spec = bundle['owners']['DIELINE']
    spec['points'], spec['lines'] = list(spec['points']), list(spec['lines'])
    p = _values(doc)
    # Construction seeds only. Every final hole coordinate is a native sketch expression.
    if template == STAPLE:
        if not (p['WIRE_SIZE']+2*p['HOLE_CLEARANCE'] < p['TAB_DEPTH']/3 and
                p['LEG_LENGTH']-2*p['THICKNESS'] > p['WIRE_SIZE']/2+p['HOLE_CLEARANCE'] and
                2*(p['LEG_LENGTH']-2*p['THICKNESS']) < p['STAPLE_PITCH']-p['WIRE_SIZE']):
            raise ValueError('MOUNTED_STAPLE_CAPTURE_INVALID')
        doc.parameters.update(_parameters((), (('HOLE_HALF', .35, 'wire_size/2+hole_clearance'),), None))
        half_u = half_v = 'hole_half'
        shifts = ['-staple_pitch/2', '+staple_pitch/2']
        span = p['STAPLE_PITCH']+p['WIRE_SIZE']+2*p['HOLE_CLEARANCE']
    else:
        n, hw, sl, sw, h = (p[k] for k in ('NECK_WIDTH', 'HEAD_WIDTH', 'SLOT_LENGTH', 'SLOT_WIDTH', 'THICKNESS'))
        if not (n+h+.0002 < sl < hw-2*h and (hw-n)/2+h/2+.0002 < sw < p['TAB_DEPTH']-1 and
                p['CAP_WIDTH'] > sl+2*h and sw < p['CAP_DEPTH'] < p['TAB_DEPTH']-1 and p['HEAD_DEPTH'] > h):
            raise ValueError('MOUNTED_LOCK_CAPTURE_INVALID')
        half_u, half_v, shifts = 'slot_length/2', 'slot_width/2', ['']
        span = max(hw, p['CAP_WIDTH'])
    if span+2*(p['BEND_WIDTH']+2*p['THICKNESS']+p['TAB_BEVEL']) >= p['OUTER_HEIGHT']:
        raise ValueError('MOUNTED_FASTENER_OUTSIDE_RIGID_TAB')

    for name, row in locations(doc).items():
        end, side = name.split('_')
        sx, sy = row['sign'], 1 if end == 'NORTH' else -1
        for region, xe, ye in (
            (row['tab'], 'thickness-mount_inset' if sx > 0 else 'base_width-thickness+mount_inset',
             'base_length+mount_height' if sy > 0 else '-mount_height'),
            (side, '-mount_height' if sx > 0 else 'base_width+mount_height',
             'base_length-mount_inset' if sy > 0 else 'mount_inset')):
            tab = region.startswith('TAB')
            loops = doc.regions[region].metadata.setdefault('cutout_loops', [])
            for index, shift in enumerate(shifts):
                xx, yy = xe+(shift if not tab else ''), ye+(shift if tab else '')
                rx, ry = (half_v, half_u) if tab else (half_u, half_v)
                ring = [(xx+'-('+rx+')', yy+'-('+ry+')'), (xx+'+('+rx+')', yy+'-('+ry+')'),
                        (xx+'+('+rx+')', yy+'+('+ry+')'), (xx+'-('+rx+')', yy+'+('+ry+')')]
                start = len(spec['points'])
                spec['points'].extend((x, y, *row['tab_xy' if tab else 'wall_xy']) for x, y in ring)
                keys = []
                for i in range(4):
                    key = 'CUT_MOUNT_'+name+'_'+('TAB' if tab else 'WALL')+'_'+str(index)+'_'+str(i)
                    spec['lines'].append((key, start+i, start+(i+1)%4))
                    # Nondegenerate placeholder. Synchronization replaces all coordinates before validation.
                    doc.boundaries[key] = Boundary(key, 'CUT', 'DIELINE', (i, 0), (i, 1), region_roles=(region,))
                    keys.append(key)
                loops.append(keys)
        del doc.joints['GLUE_'+name]
        key = ('STAPLE_' if template == STAPLE else 'LOCK_')+name
        doc.joints[key] = Joint(key, 'STAPLE' if template == STAPLE else 'LOCK', (row['wall'], row['tab']),
            surface_sides=('INNER', 'OUTER'), metadata={
                'process': 'PREPUNCHED_SQUARE_WIRE' if template == STAPLE else 'CAPPED_FOLD_EAR_PIN',
                'layer_stack': [row['wall'], row['tab']], 'normal': 'TOWARD_TRAY_INTERIOR',
                'installation': 'AFTER_TRAY_FOLD', 'mount': name})
    return bundle


def view(document):
    """Read-only structural geometry adapter; its glue records are never acceptance results."""
    doc = deepcopy(document)
    doc.template_id = structures.TRAY
    doc.joints = {k: j for k, j in doc.joints.items() if j.kind == 'HINGE'}
    for name, row in locations(doc).items():
        key = 'GLUE_'+name
        doc.joints[key] = Joint(key, 'GLUE', (row['tab'], row['wall']), surface_sides=('OUTER', 'INNER'),
            metadata={'target_side': 'INNER', 'assembly_order': 'TABS_BEFORE_SIDE_WALLS'})
    return doc


def synchronize(document, objects):
    pass  # One unchanged DIELINE owner; native constraints update every endpoint.


def validate(document, report):
    try:
        p = _values(document)
        expected = make(document.template_id, {k: p[k] for k in DEFAULTS[document.template_id]}, document.object_id)['document']
        if document.joints != expected.joints or set(document.boundaries) != set(expected.boundaries):
            raise ValueError('MOUNTED_JOINT_SIDE_LAYER_OR_HOLE_SET_INVALID')
        if document.extensions.get('structural_process') != expected.extensions['structural_process']:
            raise ValueError('MOUNTED_PROCESS_INVALID')
        for role, region in expected.regions.items():
            if document.regions.get(role) != region:
                # Region records contain no numeric derived positions.
                raise ValueError('MOUNTED_REGION_OR_HOLE_REFERENCE_INVALID: '+role)
        for key, parameter in expected.parameters.items():
            actual = document.parameters[key]
            if actual.expression != parameter.expression or actual.unit != parameter.unit:
                raise ValueError('MOUNTED_PARAMETER_FORMULA_INVALID')
        # Check actual solved holes too: being somewhere inside a wall does not
        # establish that a fastener is installed at the frozen mounting location.
        for name, row in locations(document).items():
            for role, center in ((row['tab'], row['tab_xy']), (row['wall'], row['wall_xy'])):
                tab = role.startswith('TAB')
                if document.template_id == STAPLE:
                    u = v = p['WIRE_SIZE']/2+p['HOLE_CLEARANCE']
                    offsets = (-p['STAPLE_PITCH']/2, p['STAPLE_PITCH']/2)
                else:
                    u, v, offsets = p['SLOT_LENGTH']/2, p['SLOT_WIDTH']/2, (0.,)
                for index, offset in enumerate(offsets):
                    x, y = center
                    x, y = (x, y+offset) if tab else (x+offset, y)
                    rx, ry = (v, u) if tab else (u, v)
                    corners = [(x-rx, y-ry), (x+rx, y-ry), (x+rx, y+ry), (x-rx, y+ry)]
                    for i in range(4):
                        key = 'CUT_MOUNT_'+name+'_'+('TAB' if tab else 'WALL')+'_'+str(index)+'_'+str(i)
                        boundary = document.boundaries[key]
                        if (boundary.kind != 'CUT' or boundary.owner_role != 'DIELINE' or
                                boundary.region_roles != (role,) or
                                math.dist(boundary.start_mm, corners[i]) > TOLERANCE_MM or
                                math.dist(boundary.end_mm, corners[(i+1)%4]) > TOLERANCE_MM):
                            raise ValueError('MOUNTED_HOLE_ENDPOINT_INVALID: '+key)
        structures.validate(view(document), report)
        from .validation import _inside
        for role in document.regions:
            for ring in cutouts(document, role):
                if not all(_inside(q, polygon(document, role)) for q in ring):
                    raise ValueError('MOUNTED_HOLE_OUTSIDE_PANEL')
        report('MOUNTED_UNCALIBRATED', '完整托盘几何；保持力、刺入与锁销工艺未经校准', severity='WARNING')
    except (KeyError, ValueError, TypeError) as error:
        report('MOUNTED_CONTRACT_INVALID', str(error))


def frames(document, state):
    from .folding import direction
    result = {}
    for name, row in locations(document).items():
        matrix = state['transforms'][row['wall']]
        origin = point(matrix, row['wall_xy'])
        n = direction(matrix, (0., 0., 1.))
        # Local U runs up, V makes a right-handed frame U x V = N.
        u, v = (0., 0., 1.), (n[1], -n[0], 0.)
        result[name] = tuple((u[i], v[i], n[i], origin[i]) for i in range(3))+((0., 0., 0., 1.),)
    return result


def hardware(document, angle=0., delta=(0., 0., 0.)):
    from . import connections
    from .thickness import prism
    p = _values(document)
    if document.template_id == STAPLE:
        coupon = connections.make(connections.STAPLE, {k: p[k] for k in
            ('THICKNESS', 'STAPLE_PITCH', 'WIRE_SIZE', 'HOLE_CLEARANCE', 'LEG_LENGTH')})['document']
        raw = [s for s in connections._raw(coupon) if s['component'] == 'FASTENER']
        center = (30., 8.)
    else:
        coupon = connections.make(connections.LOCK, {k: p[k] for k in
            ('THICKNESS', 'NECK_WIDTH', 'HEAD_WIDTH', 'HEAD_DEPTH', 'SLOT_LENGTH', 'SLOT_WIDTH')} |
            {'NECK_HEIGHT': 2*p['THICKNESS']})['document']
        raw = [s for s in connections._raw(coupon, angle, delta) if s['component'] == 'T_TAB']
        center = (30., 20.)
        cap = prism('CAP', connections._rect((30-p['CAP_WIDTH']/2, 20-p['CAP_DEPTH']/2,
                                            30+p['CAP_WIDTH']/2, 20+p['CAP_DEPTH']/2)), IDENTITY, p['THICKNESS'])
        cap = connections._shift(cap, (delta[0], delta[1], 2*p['THICKNESS']+delta[2]))
        cap.update(part='CAP', component='FASTENER')
        raw.append(cap)
    return [s | {'vertices': [(q[0]-center[0], q[1]-center[1], q[2]) for q in s['vertices']]} for s in raw]


def raw(document):
    from . import finite_crease
    state = finite_crease.geometry(document, 1.)
    solids = []
    for key, s in state['solids'].items():
        role = s.get('region_role') or document.joints[s['joint_role']].region_roles[0]
        solids.append(s | dict(part=key, component='BODY', region_role=role))
    for name, matrix in frames(document, state).items():
        row = locations(document)[name]
        for s in hardware(document):
            solids.append(s | dict(vertices=[point(matrix, q) for q in s['vertices']],
                part=name+'_'+s['part'], component='FASTENER', mount=name, region_role=row['wall'],
                flat_mm=[row['wall_xy']]*len(s['vertices'])))
    return state, solids


def report(document, state, solids):
    from . import connections
    p, mounts = _values(document), {}
    h = p['THICKNESS']
    for name, matrix in frames(document, state).items():
        row = locations(document)[name]
        groups = {}
        for group, items in (
                ('A', [s for s in solids if s['component'] == 'BODY' and s['region_role'] == row['wall']]),
                ('B', [s for s in solids if s['component'] == 'BODY' and s['region_role'] == row['tab']]),
                ('F', [s for s in solids if s.get('mount') == name])):
            groups[group] = [s | {'vertices': [inverse_point(matrix, q) for q in s['vertices']]} for s in items]
        a, b, fixed = (groups[k] for k in ('A', 'B', 'F'))
        expected_parts = ({'CROWN', 'LEG_LEFT', 'LEG_RIGHT', 'FOOT_LEFT', 'FOOT_RIGHT'} if document.template_id == STAPLE
                          else {'HEAD_CORE', 'NECK', 'CAP', 'EAR_LEFT_0', 'EAR_RIGHT_0'})
        required = {s['part'].removeprefix(name+'_') for s in fixed} == expected_parts
        parts = {s['part'].removeprefix(name+'_'): [s] for s in fixed}
        patches = []
        targets = [('FOOT_LEFT', 0., True, a), ('FOOT_RIGHT', 0., True, a), ('CROWN', 2*h, False, b)] if document.template_id == STAPLE else [
            ('EAR_LEFT_0', 0., True, a), ('EAR_RIGHT_0', 0., True, a), ('CAP', 2*h, False, b)]
        if document.template_id == STAPLE:
            d, pitch, c = p['WIRE_SIZE'], p['STAPLE_PITCH'], p['HOLE_CLEARANCE']
            holes = [(x-d/2-c, -d/2-c, x+d/2+c, d/2+c) for x in (-pitch/2, pitch/2)]
        else:
            holes = [(-p['SLOT_LENGTH']/2, -p['SLOT_WIDTH']/2, p['SLOT_LENGTH']/2, p['SLOT_WIDTH']/2)]
        for part, z, upward, target in targets:
            source = connections._surface(parts.get(part, []), z, upward, TOLERANCE_MM)
            source = _native.subtract_rectangles(source, holes) if source else []
            target = connections._surface(target, z, not upward, TOLERANCE_MM)
            patches.append(_native.measure_layer_contact(source, target, 0., TOLERANCE_MM) if source and target else
                           {'geometric_contact_passed': False})
        capture = [bool(fixed and a and _native.translation_sweep(fixed, a, (0., 0., -2*h))),
                   bool(fixed and b and _native.translation_sweep(fixed, b, (0., 0., 2*h)))]
        mounts[name] = dict(required_parts_present=required, layer_contacts=patches,
                            normal_extraction_blocked=capture,
                            passed=required and all(capture) and all(c['geometric_contact_passed'] for c in patches))
    contacts = _native.contacts(solids, TOLERANCE_MM)
    penetration = [dict(parts=[solids[i]['part'], solids[j]['part']], **r) for i, j, r in contacts if r['kind'] == 'PENETRATION']
    vertices = [q for s in solids if s['component'] == 'BODY' for q in s['vertices']]
    dims = [max(q[i] for q in vertices)-min(q[i] for q in vertices) for i in range(3)]
    dimension_error = max(abs(dims[i]-p[k]) for i, k in enumerate(('OUTER_WIDTH', 'OUTER_LENGTH', 'OUTER_HEIGHT')))
    return dict(model=document.template_id, backend='CPP_CONVEX_V1', independent_connection_coupon=False,
        complete_tray_assembly=True, connection_count=4, connections=mounts,
        penetration_count=len(penetration), penetrations=penetration, body_outer_mm=dims,
        body_dimension_max_error_mm=dimension_error, all_pair_solid_checks=True,
        allowed_penetration_pairs=[], checked_pairs=len(solids)*(len(solids)-1)//2,
        assembly_geometry_passed=not penetration and all(r['passed'] for r in mounts.values()) and
            dimension_error <= TOLERANCE_MM and state['max_attachment_error_mm'] <= TOLERANCE_MM,
        material_calibration='UNCALIBRATED', holding_force_n=None, manufacturing_validated=False,
        piercing_simulated=False, installation='AFTER_BODY_FOLD', continuous_path_certified=False)


def evaluate(document):
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('MOUNTED_STRUCTURE_INVALID')
    state, solids = raw(document)
    result = report(document, state, solids)
    if not result['assembly_geometry_passed']:
        raise ValueError('MOUNTED_ASSEMBLY_FAILED: '+str(result))
    return dict(solids=solids, report=result)


def verify_path(document):
    from . import connections
    evaluate(document)
    body = structures.verify_path(document, continuous=False)
    result = dict(available=True, body_sampled_path_passed=body['sampled_passed'], body_samples=body['sample_count'],
                  continuous_path_certified=False, installation_after_body_fold=True,
                  staple_clinching_simulated=False, connection_path_available=document.template_id == LOCK)
    sampled = body['sampled_passed']
    if document.template_id == LOCK:
        state, solids = raw(document)
        h, depth, ear = (document.parameters[k].value for k in ('THICKNESS', 'HEAD_DEPTH', 'HEAD_WIDTH'))
        ear = (ear-document.parameters['NECK_WIDTH'].value)/2
        travel = depth+2*h+1
        rows = {}
        for name, matrix in frames(document, state).items():
            sign = 1 if name in {'SOUTH_LEFT', 'NORTH_RIGHT'} else -1
            offset = -sign*(ear-h/2)/2
            fixed = [s | {'vertices': [inverse_point(matrix, q) for q in s['vertices']]}
                     for s in solids if s['component'] == 'BODY']
            moving = hardware(document, sign*math.pi/2, (0., offset, 0.))
            insertion = _native.translation_sweep(fixed, [connections._shift(s, (0., 0., travel)) for s in moving], (0., 0., -travel))
            counts = []
            for i in range(17):
                moving = hardware(document, sign*(1-i/16)*math.pi/2, (0., offset, 0.))
                counts.append(sum(r['kind'] == 'PENETRATION' for a, b, r in _native.contacts(fixed+moving, TOLERANCE_MM)))
            moving = hardware(document, 0., (0., offset, 0.))
            centering = _native.translation_sweep(fixed, moving, (0., -offset, 0.))
            rows[name] = dict(insertion_continuous_passed=not insertion, centering_continuous_passed=not centering,
                              ear_unfolding_samples=17, sample_penetrations=counts)
            sampled = sampled and not insertion and not centering and not any(counts)
        result['connections'] = rows
    result['sampled_path_passed'] = sampled
    return result
