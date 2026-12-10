# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Explicit, uncalibrated geometric clearance recipe; dimensions use the sketch solver.

See memo/packaging_compensation_coordinates_v1.md and the independent numeric CSVs.
This is a configuration of the existing carton, never an implicit migration of its frozen dieline.
"""

import math
from uuid import uuid4

from .document import Document

PROFILE = 'FINITE_CREASE_CLEARANCE_V1'
REVERSE_PROFILE = 'REVERSE_FINITE_CREASE_CLEARANCE_V1'
SCHEMA = 'PACKAGING_COMPENSATION_V1'
TOLERANCE_MM = 0.0001


def selected(document):
    from . import templates
    value = document.extensions.get('assembly_compensation')
    if value is None:
        if document.template_id == templates.REVERSE_CARTON:
            raise ValueError('COMPENSATION_PROFILE_REQUIRED: reverse tuck uses its own frozen dieline')
        return None
    expected = {templates.CARTON: PROFILE, templates.REVERSE_CARTON: REVERSE_PROFILE}.get(document.template_id)
    if (expected is None or not isinstance(value, dict) or value.get('schema') != SCHEMA or
            value.get('profile_id') != expected or
            value.get('revision') != 1):
        raise ValueError('COMPENSATION_PROFILE_INVALID')
    return expected


def carton(overrides=None, object_id=None, *, template_id=None):
    from . import templates
    template_id = template_id or templates.CARTON
    if template_id not in templates.CARTON_TEMPLATES:
        raise ValueError('COMPENSATION_TEMPLATE_UNSUPPORTED')
    reverse = template_id == templates.REVERSE_CARTON
    parameters = templates._parameters((
        ('INNER_LENGTH', 80, 'mm'), ('INNER_WIDTH', 50, 'mm'), ('INNER_HEIGHT', 120, 'mm'),
        ('THICKNESS', .4, 'mm'), ('GLUE_WIDTH', 12, 'mm'), ('TUCK_DEPTH', 15, 'mm'),
        ('TUCK_CHAMFER', 4, 'mm'), ('DUST_DEPTH', 22, 'mm'), ('DUST_CHAMFER', 3, 'mm'),
        ('GLUE_BEVEL', 4, 'mm'), ('CALIPER_COEFF', 0, 'factor'), ('BEND_WIDTH', 1, 'mm'),
        ('COMPRESSED_CALIPER', .2, 'mm'),
    ), (
        ('BEND_SHIFT', .236619772368, 'compressed_caliper/2+2*bend_width/pi-bend_width/2'),
        ('SPAN_LENGTH', 79.926760455265, 'inner_length+thickness-2*bend_shift'),
        ('BACK_SPAN', 80.326760455265, 'span_length+thickness'),
        ('SPAN_WIDTH', 50.326760455265, 'inner_width+2*thickness-2*bend_shift'),
        ('SPAN_HEIGHT', 120.326760455265, 'inner_height+2*thickness-2*bend_shift'),
        ('LID_DEPTH', 49.926760455265, 'span_width-thickness'),
        ('CORNER_CLEARANCE', 1.8, 'bend_width+2*thickness'),
        ('INSERT_RELIEF', 16.8, 'corner_clearance+tuck_depth'),
        ('X_BACK', 130.253520910530, 'span_length+span_width'),
        ('X_LEFT', 210.580281365795, 'x_back+back_span'),
        ('X_END', 260.907041821060, 'x_left+span_width'),
    ), overrides)
    p = {key: value.value for key, value in parameters.items()}
    # A 180 degree temporary tuck pre-fold must leave room for the full-thickness shoulders.
    if p['COMPRESSED_CALIPER'] > p['THICKNESS']:
        raise ValueError('COMPRESSED_CALIPER_EXCEEDS_NOMINAL')
    if p['BEND_WIDTH']/math.pi < p['THICKNESS']/2+1e-8:
        raise ValueError('FINITE_CREASE_RADIUS_TOO_SMALL: BEND_WIDTH/pi >= THICKNESS/2 + 1e-8 mm required')
    if (2*p['DUST_DEPTH'] >= p['INNER_LENGTH'] or
            p['TUCK_DEPTH']+2*(p['BEND_WIDTH']+2*p['THICKNESS'])+2*p['DUST_CHAMFER'] >= p['INNER_WIDTH'] or
            2*(p['BEND_WIDTH']+2*p['THICKNESS']+p['TUCK_CHAMFER']) >= p['INNER_LENGTH'] or
            p['GLUE_WIDTH'] >= p['INNER_WIDTH']-p['TUCK_DEPTH'] or
            2*(p['BEND_WIDTH']+2*p['THICKNESS']+p['GLUE_BEVEL']) >= p['INNER_HEIGHT']):
        raise ValueError('COMPENSATION_CLEARANCE_CONSUMES_PANEL')
    doc = Document(object_id or uuid4().hex, template_id, parameters=parameters)
    doc.extensions['assembly_compensation'] = {
        'schema': SCHEMA, 'revision': 1, 'profile_id': REVERSE_PROFILE if reverse else PROFILE,
        'calibration': 'UNCALIBRATED', 'dimension_basis': 'INNER_REFERENCE_PLANES',
        'crease_model': 'CONSTANT_CURVATURE_COMPRESSED_MID',
        'compression_transition': 'OUTER_ALIGNED_STEP_SHOULDERS',
        'source': 'packaging_reverse_tuck_coordinates_v1.md' if reverse else 'packaging_compensation_coordinates_v1.md',
    }
    # Each coordinate is (native expression, initial guess). Seeds are not recomputed in Python.
    def v(expression, seed):
        return (expression, seed)

    f, xb, xl, xe = 79.926760455265, 130.253520910530, 210.580281365795, 260.907041821060
    h, d, q, n = 120.326760455265, 49.926760455265, 1.8, 16.8
    xy = lambda x, y: (x[0], y[0], x[1], y[1])
    zero = v('0', 0)
    low, high = v('corner_clearance', q), v('span_height-corner_clearance', h-q)
    floor, roof = v('thickness', .4), v('span_height-thickness', h-.4)
    top = v('span_height', h)
    x0, xf, xback, xleft, xend = zero, v('span_length', f), v('x_back', xb), v('x_left', xl), v('x_end', xe)
    fq = v('span_length-corner_clearance', f-q)
    lid_top, lid_bottom = v('span_height+lid_depth', h+d), v('-lid_depth', -d)
    regions = {
        'FRONT': [xy(x0, low), xy(low, zero), xy(fq, zero), xy(xf, low), xy(xf, high),
                  xy(fq, top), xy(low, top), xy(x0, high)],
        'RIGHT': [xy(xf, low), xy(v('span_length+corner_clearance', f+q), floor),
                  xy(v('x_back-insert_relief', xb-n), floor), xy(v('x_back-corner_clearance', xb-q), floor),
                  xy(xback, low), xy(xback, high), xy(v('x_back-corner_clearance', xb-q), roof),
                  xy(v('x_back-insert_relief', xb-n), roof), xy(v('span_length+corner_clearance', f+q), roof),
                  xy(xf, high)],
        'BACK': [xy(xback, low), xy(v('x_back+corner_clearance', xb+q), zero),
                 xy(v('x_left-corner_clearance', xl-q), zero), xy(xleft, low), xy(xleft, high),
                 xy(v('x_left-corner_clearance', xl-q), top), xy(v('x_back+corner_clearance', xb+q), top),
                 xy(xback, high)],
        'LEFT': [xy(xleft, low), xy(v('x_left+corner_clearance', xl+q), floor),
                 xy(v('x_left+insert_relief', xl+n), floor), xy(v('x_end-corner_clearance', xe-q), floor),
                 xy(xend, low), xy(xend, high), xy(v('x_end-corner_clearance', xe-q), roof),
                 xy(v('x_left+insert_relief', xl+n), roof), xy(v('x_left+corner_clearance', xl+q), roof),
                 xy(xleft, high)],
        'GLUE_FLAP': [xy(x0, low), xy(x0, high),
                      xy(v('-glue_width', -12), v('span_height-corner_clearance-glue_bevel', h-q-4)),
                      xy(v('-glue_width', -12), v('corner_clearance+glue_bevel', q+4))],
        'LID_TOP': [xy(low, top), xy(fq, top),
                    xy(xf, v('span_height+corner_clearance', h+q)),
                    xy(xf, v('span_height+lid_depth-corner_clearance', h+d-q)),
                    xy(fq, lid_top), xy(low, lid_top),
                    xy(x0, v('span_height+lid_depth-corner_clearance', h+d-q)),
                    xy(x0, v('span_height+corner_clearance', h+q))],
        'TUCK_TOP': [xy(low, lid_top), xy(fq, lid_top),
                     xy(v('span_length-corner_clearance-tuck_chamfer', f-q-4),
                        v('span_height+lid_depth+tuck_depth', h+d+15)),
                     xy(v('corner_clearance+tuck_chamfer', q+4),
                        v('span_height+lid_depth+tuck_depth', h+d+15))],
        'LID_BOTTOM': [xy(low, zero), xy(fq, zero), xy(xf, v('-corner_clearance', -q)),
                       xy(xf, v('-lid_depth+corner_clearance', -d+q)), xy(fq, lid_bottom), xy(low, lid_bottom),
                       xy(x0, v('-lid_depth+corner_clearance', -d+q)), xy(x0, v('-corner_clearance', -q))],
        'TUCK_BOTTOM': [xy(low, lid_bottom), xy(fq, lid_bottom),
                        xy(v('span_length-corner_clearance-tuck_chamfer', f-q-4),
                           v('-lid_depth-tuck_depth', -d-15)),
                        xy(v('corner_clearance+tuck_chamfer', q+4), v('-lid_depth-tuck_depth', -d-15))],
    }
    creases = {
        'GLUE_ROOT': (xy(x0, low), xy(x0, high), 'FRONT', 'GLUE_FLAP'),
        'FRONT_RIGHT': (xy(xf, low), xy(xf, high), 'FRONT', 'RIGHT'),
        'RIGHT_BACK': (xy(xback, low), xy(xback, high), 'RIGHT', 'BACK'),
        'BACK_LEFT': (xy(xleft, low), xy(xleft, high), 'BACK', 'LEFT'),
        'LID_TOP': (xy(low, top), xy(fq, top), 'FRONT', 'LID_TOP'),
        'TUCK_TOP': (xy(low, lid_top), xy(fq, lid_top), 'LID_TOP', 'TUCK_TOP'),
        'LID_BOTTOM': (xy(low, zero), xy(fq, zero), 'FRONT', 'LID_BOTTOM'),
        'TUCK_BOTTOM': (xy(low, lid_bottom), xy(fq, lid_bottom), 'LID_BOTTOM', 'TUCK_BOTTOM'),
    }
    if reverse:
        # BACK carries an extra caliper for the glued seam. Its lid must retain FRONT's span,
        # with a real cut setback at the LEFT end, rather than a corrective mesh translation.
        for role in ('LID_BOTTOM', 'TUCK_BOTTOM'):
            regions[role] = [('x_back+'+x, y, xb+sx, sy) for x, y, sx, sy in regions[role]]
        a, b = regions['LID_BOTTOM'][:2]
        regions['BACK'][2] = b
        creases['LID_BOTTOM'] = (a, b, 'BACK', 'LID_BOTTOM')
        a, b = regions['TUCK_BOTTOM'][:2]
        creases['TUCK_BOTTOM'] = (a, b, 'LID_BOTTOM', 'TUCK_BOTTOM')
        regions['RIGHT'][2] = xy(v('span_length+insert_relief', f+n), floor)
        regions['LEFT'][2] = xy(v('x_end-insert_relief', xe-n), floor)
    for end, y, sign in (('TOP', roof, 1), ('BOTTOM', floor, -1)):
        tip = v('span_height-thickness+dust_depth', h-.4+22) if sign == 1 else v('thickness-dust_depth', .4-22)
        spans = (
            ('RIGHT', v('span_length+corner_clearance', f+q), v('x_back-insert_relief', xb-n),
             v('span_length+corner_clearance+dust_chamfer', f+q+3), v('x_back-insert_relief-dust_chamfer', xb-n-3)),
            ('LEFT', v('x_left+insert_relief', xl+n), v('x_end-corner_clearance', xe-q),
             v('x_left+insert_relief+dust_chamfer', xl+n+3), v('x_end-corner_clearance-dust_chamfer', xe-q-3)),
        )
        if reverse and end == 'BOTTOM':
            spans = (
                ('RIGHT', v('span_length+insert_relief', f+n), v('x_back-corner_clearance', xb-q),
                 v('span_length+insert_relief+dust_chamfer', f+n+3), v('x_back-corner_clearance-dust_chamfer', xb-q-3)),
                ('LEFT', v('x_left+corner_clearance', xl+q), v('x_end-insert_relief', xe-n),
                 v('x_left+corner_clearance+dust_chamfer', xl+q+3), v('x_end-insert_relief-dust_chamfer', xe-n-3)),
            )
        for side, a, b, at, bt in spans:
            role = 'DUST_'+end+'_'+side
            regions[role] = [xy(a, y), xy(b, y), xy(bt, tip), xy(at, tip)]
            creases[role] = (xy(a, y), xy(b, y), side, role)
    points, indexes = [], {}

    def index(point):
        key = point[:2]
        if key not in indexes:
            indexes[key] = len(points)
            points.append(point)
        return indexes[key]

    cuts, region_boundaries = [], {}
    for role, ring in regions.items():
        area = sum(a[2]*b[3]-b[2]*a[3] for a, b in zip(ring, ring[1:]+ring[:1]))

        def cap(point):
            for a, b in zip(ring, ring[1:]+ring[:1]):
                if point not in (a, b):
                    continue
                if not any((a == c and b == d) or (a == d and b == c)
                           for c, d, _p, _c in creases.values()):
                    continue
                length = math.hypot(b[2]-a[2], b[3]-a[3])
                normal = (-(b[3]-a[3])/length, (b[2]-a[2])/length)
                normal = tuple(round(n*(1 if area > 0 else -1)) for n in normal)
                expressions = tuple(point[i]+('+' if n > 0 else '-')+'bend_width/2' if n else point[i]
                                    for i, n in enumerate(normal))
                return (*expressions, point[2]+normal[0]/2, point[3]+normal[1]/2)
            return point

        boundaries = []
        for i, (a, b) in enumerate(zip(ring, ring[1:]+ring[:1])):
            match = next((key for key, (c, d, _p, _c) in creases.items()
                          if (a == c and b == d) or (a == d and b == c)), None)
            if match is not None:
                boundaries.append('CREASE_'+match)
            else:
                boundary = 'CUT_'+role+'_'+str(i).zfill(2)
                ca, cb = cap(a), cap(b)
                for key, start, end in ((boundary+'_CAP_A', a, ca), (boundary, ca, cb),
                                         (boundary+'_CAP_B', cb, b)):
                    if start != end:
                        boundaries.append(key)
                        cuts.append((key, index(start), index(end)))
        region_boundaries[role] = boundaries
    lines = [('CREASE_'+key, index(a), index(b)) for key, (a, b, _p, _c) in creases.items()]
    hinges = [('CREASE_'+key, parent, child) for key, (_a, _b, parent, child) in creases.items()]
    bundle = templates._finish(doc, points, cuts, lines, region_boundaries, hinges)
    from .document import Joint
    doc.joints['GLUE_MAIN'] = Joint('GLUE_MAIN', 'GLUE', ('GLUE_FLAP', 'LEFT'), surface_sides=('OUTER', 'INNER'),
                                   metadata={'target_side': 'INNER', 'flat_target_shift_parameter': 'X_END'})
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        doc.regions[role].metadata = {'closure_target': templates.tuck_target(template_id, role), 'target_side': 'INNER'}
    synchronize(doc)
    return bundle


def synchronize(document):
    """Bind native sketch carriers to the material/process input, never a second formula evaluator."""
    if selected(document) is None:
        return
    from . import manufacturing
    if document.extensions.get('material_layers') is None:
        document.extensions['material_layers'] = manufacturing.material_defaults()
    document.extensions['material_layers']['compressed_caliper_mm'] = document.parameters['COMPRESSED_CALIPER'].value
    if document.extensions.get('manufacturing_spec') is None:
        document.extensions['manufacturing_spec'] = manufacturing.process_catalog_defaults()
    spec = document.extensions['manufacturing_spec']
    key = spec['default_crease_profile']
    if key is None:
        key = 'CREASE_DEFAULT'
        spec['default_crease_profile'] = key
        spec['crease_profiles'][key] = manufacturing.process_defaults(key)
        spec['crease_profiles'][key].update(name='Uncalibrated finite crease geometry',
                                            tool_kind='STANDARD_CREASE', axis_mode='COMPRESSED_MID')
    spec['crease_profiles'][key]['bend_zone_width_mm'] = document.parameters['BEND_WIDTH'].value
