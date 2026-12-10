# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""5E: a removable, uncalibrated roll-top tin-tie feature on the two-film host.

Only inputs live in the six-object document. Geometry consumes the same native mapping
as markers and checks. Appearance pitch is deliberately independent of film caliper.
"""

from copy import deepcopy
import math

from .document import Joint

ROLE = 'ROLL_TOP_MAIN'
SCHEMA = 'ROLL_TOP_TIN_TIE_V1'
DEFAULTS = dict(zone_height_mm=36., core_radius_mm=2., radial_pitch_mm=1., turns=1.,
                wire_offset_mm=8., wire_width_mm=3., wire_thickness_mm=.3,
                end_extension_mm=15., end_bend_radius_mm=2., progress=1.)


def selected(document):
    return ROLE in document.joints


def configuration(document):
    joints = [j for j in document.joints.values() if j.kind == 'ROLL_TOP']
    if not selected(document):
        if joints:
            raise ValueError('ROLL_ROLE_INVALID')
        return None
    from .templates import POUCH
    j = document.joints[ROLE]
    c = j.metadata
    if (len(joints) != 1 or document.template_id != POUCH or j.kind != 'ROLL_TOP' or
            tuple(j.region_roles) != ('FRONT', 'BACK') or j.boundary_roles or j.areas_mm or
            tuple(j.surface_sides) != ('INNER', 'INNER') or
            not isinstance(c, dict) or set(c) != set(DEFAULTS) | {'schema', 'wire_attachment'} or
            c['schema'] != SCHEMA or c['wire_attachment'] != ['FRONT', 'OUTER']):
        raise ValueError('ROLL_TOPOLOGY_INVALID')
    for k in DEFAULTS:
        v = c[k]
        if isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) or abs(v) > 100000:
            raise ValueError('ROLL_NUMBER_INVALID: '+k)
    w, h, s = (document.parameters[k].value for k in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))
    z, r, p, n = (c[k] for k in ('zone_height_mm', 'core_radius_mm', 'radial_pitch_mm', 'turns'))
    if (not 0 < z < h-s or r <= 0 or p <= 0 or not 0 < n <= 3 or not 0 <= c['progress'] <= 1 or
            not 0 < c['wire_thickness_mm'] < p or c['wire_width_mm'] <= 0 or
            c['end_bend_radius_mm'] <= c['wire_thickness_mm'] or
            c['end_extension_mm'] <= math.pi*c['end_bend_radius_mm'] or
            not c['wire_width_mm']/2 < c['wire_offset_mm'] < z-c['wire_width_mm']/2):
        raise ValueError('ROLL_CONFIGURATION_UNSUPPORTED')
    b = p/(2*math.pi)
    primitive = lambda x: .5*(x*math.hypot(x, b)+b*b*math.asinh(x/b))
    length = (primitive(r+p*n)-primitive(r))/b
    if length > z+1e-8:
        raise ValueError('ROLL_ZONE_ARC_INSUFFICIENT')
    from . import softbag
    if softbag.configuration(document)['condition'] != 'SEALED':
        raise ValueError('ROLL_FIXED_APPEARANCE_ONLY')
    return {k: c[k] for k in DEFAULTS}


def with_config(document, changes=None, *, enabled=True):
    candidate = deepcopy(document)
    if type(enabled) is not bool:
        raise ValueError('ROLL_ENABLED_INVALID')
    if not enabled:
        candidate.joints.pop(ROLE, None)
        return candidate
    current = configuration(document) or DEFAULTS
    changes = dict(changes or {})
    if changes.keys()-DEFAULTS.keys():
        raise ValueError('ROLL_UNKNOWN_INPUT')
    candidate.joints[ROLE] = Joint(ROLE, 'ROLL_TOP', ('FRONT', 'BACK'), surface_sides=('INNER', 'INNER'),
        metadata=dict(schema=SCHEMA, wire_attachment=['FRONT', 'OUTER'], **(current | changes)))
    configuration(candidate)
    from . import softbag
    if softbag.configuration(candidate)['condition'] != 'SEALED':
        raise ValueError('ROLL_FIXED_APPEARANCE_ONLY')
    return candidate


def native_config(document):
    c = configuration(document)
    if c is None:
        raise ValueError('ROLL_FEATURE_MISSING')
    return c | dict(zip(('width', 'height', 'seal'), (document.parameters[k].value for k in
                   ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))))


def points(document, role, samples):
    from .folding import _native
    if role not in ('FRONT', 'BACK', 'TIN_TIE'):
        raise ValueError('ROLL_OWNER_INVALID')
    return _native.roll_top_points(native_config(document), ('FRONT', 'BACK', 'TIN_TIE').index(role),
                                  [tuple(p) if len(p) == 3 else (*p, 0.) for p in samples])['points']


def guides(document):
    c = configuration(document)
    w, h = (document.parameters[k].value for k in ('POUCH_WIDTH', 'POUCH_HEIGHT'))
    e, d, b = (c[k] for k in ('end_extension_mm', 'wire_offset_mm', 'wire_width_mm'))
    return {'ROLL_ZONE': (0., h-c['zone_height_mm'], w, h),
            'TIN_TIE_PLACEMENT': (-e, h-d-b/2, w+e, h-d+b/2)}


def geometry(document, segments=24):
    from .folding import _native
    from .validation import validate
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate(document)):
        raise ValueError('ROLL_STRUCTURE_INVALID')
    c = native_config(document)
    w, h, s, y0 = c['width'], c['height'], c['seal'], c['height']-c['zone_height_mm']
    if type(segments) is not int or not 8 <= segments <= 64:
        raise ValueError('ROLL_SEGMENT_BUDGET')
    info = _native.roll_top_points(c, 0, [])
    xs = sorted(set([0., s, w-s, w]+[w*i/segments for i in range(segments+1)]))
    begin = h-info['rolled_arc_mm']
    ys = sorted(set([0., s, y0, begin, h]+[y0*i/segments for i in range(segments+1)]+
                    [y0+(h-y0)*i/128 for i in range(129)]))
    source = [(x, y) for y in ys for x in xs]
    state = dict(vertices=[], source_mm=[], faces=[], owners=[], seal_masks=[], components=[], grid_x=xs, grid_y=ys)
    nx, ny = len(xs), len(ys)
    gathered = c['progress'] >= .2
    for owner, role in enumerate(('FRONT', 'BACK')):
        start = len(state['vertices'])
        state['vertices'].extend(points(document, role, source))
        state['source_mm'].extend(source)
        for j in range(ny-1):
            for i in range(nx-1):
                mask = int(xs[i+1] <= s+1e-8) | (int(xs[i] >= w-s-1e-8)*2) | (int(ys[j+1] <= s+1e-8)*4)
                if owner and (mask or gathered and ys[j] >= y0-1e-8):
                    continue
                a = start+j*nx+i
                quad = (a, a+1, a+nx+1, a+nx)
                if not owner:
                    quad = quad[::-1]
                for face in ((quad[0], quad[1], quad[2]), (quad[0], quad[2], quad[3])):
                    state['faces'].append(face)
                    state['owners'].append(owner)
                    state['seal_masks'].append(mask)
                    state['components'].append(0)
    # The tin tie is a closed, finite rectangular ribbon, never a film heat seal.
    e, b, thick = c['end_extension_mm'], c['wire_width_mm'], c['wire_thickness_mm']
    xx = sorted(set([-e+e*i/64 for i in range(65)]+[w*i/segments for i in range(segments+1)]+
                    [w+e*i/64 for i in range(65)]))
    # Subdivide across ribbon width as well as length: a single chord across a
    # 3 mm ribbon on a 2 mm roll would cut through the film it is attached to.
    across = 12
    cross = [(-b/2+b*i/across, -thick/2) for i in range(across+1)]
    cross += [(-b/2+b*i/across, thick/2) for i in range(across, -1, -1)]
    nc = len(cross)
    src = [(x, dy, dz) for x in xx for dy, dz in cross]
    start = len(state['vertices'])
    state['vertices'].extend(points(document, 'TIN_TIE', src))
    state['source_mm'].extend((x, h-c['wire_offset_mm']+dy) for x, dy, dz in src)
    quads = [(i*nc+k, i*nc+(k+1)%nc, (i+1)*nc+(k+1)%nc, (i+1)*nc+k)
              for i in range(len(xx)-1) for k in range(nc)]
    for offset in (0, nc*(len(xx)-1)):
        quads += [tuple(offset+k for k in (i, i+1, nc-2-i, nc-1-i)) for i in range(across)]
    for q in quads:
        for tri in ((q[0], q[1], q[2]), (q[0], q[2], q[3])):
            state['faces'].append(tuple(start+i for i in tri))
            state['owners'].append(0)
            state['seal_masks'].append(0)
            state['components'].append(1)
    state['self_intersections'] = _native.softbag_intersections(state['vertices'], state['faces'])
    if state['self_intersections']:
        raise ValueError('ROLL_DISCRETE_INTERSECTION: '+str(state['self_intersections']))
    return state


def report(document, state):
    from .folding import _native
    c = native_config(document)
    info = _native.roll_top_points(c, 0, [])
    n = 4096
    y = c['height']-info['rolled_arc_mm']
    sample = points(document, 'FRONT', [(c['width']/2, y+info['rolled_arc_mm']*i/n) for i in range(n+1)])
    arc = sum(math.dist(a, b) for a, b in zip(sample, sample[1:]))
    seal_error = 0.
    for joint in document.joints.values():
        if joint.kind == 'HEAT_SEAL':
            r = joint.areas_mm[0]
            uv = [(r[0]+(r[2]-r[0])*i/4, r[1]+(r[3]-r[1])*j/8) for i in range(5) for j in range(9)]
            seal_error = max(seal_error, *(math.dist(a, b) for a, b in zip(points(document, 'FRONT', uv), points(document, 'BACK', uv))))
    lips = [points(document, role, [(c['width']/2, c['height'])])[0] for role in ('FRONT', 'BACK')]
    return dict(model=SCHEMA, backend='CPP_ROLL_TOP_V1', appearance_preview=True,
                material_calibration='UNCALIBRATED', manufacturing_validated=False,
                pressure_pa=None, gas_quantity=None, fill_capacity=None, holding_force_n=None,
                hermetic_seal=False, roll_progress=c['progress'], roll_angle_rad=info['angle_rad'],
                roll_required_arc_mm=info['required_arc_mm'], neutral_rolled_arc_mm=info['rolled_arc_mm'],
                neutral_arc_polyline_mm=arc, neutral_arc_error_mm=abs(arc-info['rolled_arc_mm']),
                paired_seal_max_distance_mm=seal_error, open_top_center_gap_mm=math.dist(*lips),
                source_top_remains_open=True, mouth_gathered_in_preview=c['progress'] >= .2,
                gathered_films_displayed_once=True, wire_attachment=['FRONT', 'OUTER'],
                wire_end_bend_is_geometric=True, wire_holding_calibrated=False,
                lower_transition_inextensibility_proven=False, radial_pitch_is_caliper=False,
                discrete_triangle_intersections=state['self_intersections'],
                continuous_surface_certified=False, appearance_geometry_passed=seal_error < 1e-4 and
                abs(arc-info['rolled_arc_mm']) < 1e-4 and state['self_intersections'] == 0,
                vertex_count=len(state['vertices']), face_count=len(state['faces']))


def set_configuration(root, changes=None, *, enabled=True):
    from . import blender as adapter, preview
    doc = preview.valid_document(root)
    candidate = with_config(doc, changes, enabled=enabled)
    with preview.suspended():
        # Build first: any failed candidate leaves the original JSON and mesh intact.
        preview.refresh(root, candidate)
        adapter.attach(root, candidate)
        root[preview.ENABLED] = True
    preview.redraw()
    return candidate
