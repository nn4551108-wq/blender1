# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""An explicit upper-lid feature, not a new carton family or a fracture simulation.

All coordinates are native sketch expressions. Cutout loops carry real CUT UIDs;
the retained starter tab is part of LID_TOP, not a separately moving rigid panel.
"""

from .document import Boundary, Diagnostic

PROFILE = 'LID_TEAR_STRIP_V1'
COUNT = 10
MIN_SUPPORT_FRACTION = .9  # Geometric scope guard only, not a calibrated strength criterion.
PRIMARY = (
    ('OPEN_STRIP_WIDTH', 6., 'mm'), ('OPEN_NOTCH_DEPTH', 2., 'mm'),
    ('OPEN_NOTCH_HALF_HEIGHT', .5, 'mm'), ('OPEN_EDGE_MARGIN', 4., 'mm'),
    ('OPEN_BRIDGE', 2., 'mm'), ('OPEN_KERF', .2, 'mm'), ('OPEN_TAPE_WIDTH', 3., 'mm'),
)
DERIVED = (
    ('OPEN_Y_MID', 145.290140682897, 'span_height+lid_depth/2'),
    ('OPEN_Y_LOW', 142.290140682897, 'open_y_mid-open_strip_width/2'),
    ('OPEN_Y_HIGH', 148.290140682897, 'open_y_mid+open_strip_width/2'),
    ('OPEN_PITCH', 7.192676045527, '(span_length-2*open_edge_margin)/10'),
    ('OPEN_CUT_LENGTH', 5.192676045527, 'open_pitch-open_bridge'),
    ('OPEN_TAPE_END', 75.926760455265, 'span_length-open_edge_margin'),
)
CONTRACT = {
    'schema': 'PACKAGING_EASY_OPEN_V1', 'profile_id': PROFILE, 'revision': 1,
    'region': 'LID_TOP', 'tape_side': 'INNER', 'tape_model': 'PLACEMENT_ONLY_ZERO_THICKNESS',
    'tab_model': 'RETAINED_LID_MATERIAL', 'calibration': 'UNCALIBRATED',
    'tear_animation': False, 'fracture_calibrated': False,
}


def selected(document):
    value = document.extensions.get('easy_open')
    if value is None:
        if any(k.startswith('OPEN_') for k in document.parameters):
            raise ValueError('EASY_OPEN_PROFILE_MISSING')
        return None
    if value != CONTRACT:
        raise ValueError('EASY_OPEN_PROFILE_INVALID')
    return PROFILE


def augment(bundle, overrides=None):
    """Extend an explicit compensated template before creating any sketch geometry."""
    from . import compensation, templates
    document = bundle['document']
    if document.template_id not in templates.CARTON_TEMPLATES or not compensation.selected(document):
        raise ValueError('EASY_OPEN_REQUIRES_FINITE_CARTON')
    document.parameters.update(templates._parameters(PRIMARY, DERIVED, overrides))
    document.extensions['easy_open'] = dict(CONTRACT)
    spec = bundle['owners']['DIELINE']
    points, lines = list(spec['points']), list(spec['lines'])

    def vertex(x, y, sx=0., sy=145.):
        points.append((x, y, sx, sy))
        return len(points)-1

    def line(role, a, b):
        lines.append((role, a, b))
        document.boundaries[role] = Boundary(role, 'CUT', 'DIELINE', tuple(points[a][2:]),
                                             tuple(points[b][2:]), region_roles=('LID_TOP',))
        return role

    # Replace only the straight free side of LID_TOP, preserving its two corner chamfers.
    old = 'CUT_LID_TOP_06'
    previous = next(row for row in lines if row[0] == old)
    lines.remove(previous)
    a, b = previous[1:]
    path = [a]
    for name in ('high', 'low'):
        center = 'open_y_'+name
        path += [vertex('0', center+'+open_notch_half_height'),
                 vertex('open_notch_depth', center, 2.),
                 vertex('0', center+'-open_notch_half_height')]
    path.append(b)
    contour = []
    for i, (a, b) in enumerate(zip(path, path[1:])):
        contour.append(line(old if i == 0 else 'CUT_OPEN_NOTCH_'+str(i).zfill(2), a, b))
    lid = document.regions['LID_TOP']
    outer = list(lid.boundary_roles)
    index = outer.index(old)
    outer[index:index+1] = contour
    lid.boundary_roles = tuple(outer)
    holes = []
    for row in ('LOW', 'HIGH'):
        for i in range(COUNT):
            x = 'open_edge_margin+{:d}*open_pitch'.format(i)
            end = 'open_edge_margin+{:d}*open_pitch-open_bridge'.format(i+1)
            y = 'open_y_'+row.lower()
            ring = [vertex(x, y+'-open_kerf/2'), vertex(end, y+'-open_kerf/2'),
                    vertex(end, y+'+open_kerf/2'), vertex(x, y+'+open_kerf/2')]
            holes.append(tuple(line('CUT_OPEN_'+row+'_'+str(i).zfill(2)+'_'+str(j), p, q)
                               for j, (p, q) in enumerate(zip(ring, ring[1:]+ring[:1]))))
    lid.metadata['cutout_loops'] = holes
    spec['points'], spec['lines'] = points, tuple(lines)
    return bundle


def cut_roles(document):
    return {role for loop in document.regions['LID_TOP'].metadata.get('cutout_loops', ()) for role in loop}


def rectangles(document):
    """Use solved boundary coordinates; never reevaluate sketch expressions."""
    from .validation import cutouts
    return [(min(p[0] for p in loop), min(p[1] for p in loop),
             max(p[0] for p in loop), max(p[1] for p in loop)) for loop in cutouts(document, 'LID_TOP')]


def subtract(document, patches, *, notches=False):
    """Subtract declared material holes in native code, preserving every remaining convex piece."""
    from .folding import _native
    if _native is None or not hasattr(_native, 'subtract_polygons'):
        raise ValueError('PACKAGING_CPP_CUTOUT_KERNEL_UNAVAILABLE')
    from .validation import cutouts
    holes = [[(*p, 0.) for p in ring] for ring in cutouts(document, 'LID_TOP')]
    if notches:
        # Only the declared triangular free-edge removals are excluded from the bearing contract.
        # Source material, source solid collisions and all other missing coverage remain checked.
        for first in (1, 4):
            a = document.boundaries['CUT_OPEN_NOTCH_'+str(first).zfill(2)]
            b = document.boundaries['CUT_OPEN_NOTCH_'+str(first+1).zfill(2)]
            holes.append([(*p, 0.) for p in (a.start_mm, a.end_mm, b.end_mm)])
    return _native.subtract_polygons(patches, holes)


def guides(document):
    p = {k: v.value for k, v in document.parameters.items()}
    mid, width = p['OPEN_Y_MID'], p['OPEN_TAPE_WIDTH']
    return {'tape_rect_mm': (p['OPEN_EDGE_MARGIN'], mid-width/2, p['OPEN_TAPE_END'], mid+width/2),
            'tab_rect_mm': (0., p['OPEN_Y_LOW']+p['OPEN_NOTCH_HALF_HEIGHT'], p['OPEN_NOTCH_DEPTH'],
                            p['OPEN_Y_HIGH']-p['OPEN_NOTCH_HALF_HEIGHT']),
            'tape_side': 'INNER', 'tape_model': 'PLACEMENT_ONLY_ZERO_THICKNESS'}


def validate(document):
    from . import compensation, templates
    from .validation import cutouts, near, polygon, _inside
    issues = []

    def error(code, message):
        issues.append(Diagnostic(code, 'ERROR', message, ('LID_TOP',), source='EASY_OPEN'))

    try:
        if not selected(document):
            from . import connections, mailer, spout
            # These templates have their own strict hole/slot coordinate validators.
            if document.template_id != mailer.TEMPLATE and not connections.selected(document) and not spout.selected(document) and any(
                    r.metadata.get('cutout_loops') for r in document.regions.values()):
                error('EASY_OPEN_UNDECLARED_CUTOUT', '孔洞必须属于显式易开配置')
            return issues
        if document.template_id not in templates.CARTON_TEMPLATES or not compensation.selected(document):
            raise ValueError('EASY_OPEN_REQUIRES_FINITE_CARTON')
        p = {k: v.value for k, v in document.parameters.items()}
        expected = templates._parameters(PRIMARY, DERIVED, {k: p[k] for k, _v, _u in PRIMARY})
        if any(document.parameters[k].expression != v.expression for k, v in expected.items()):
            raise ValueError('EASY_OPEN_EXPRESSION_DRIFT')
        if (p['OPEN_KERF'] >= p['OPEN_STRIP_WIDTH'] or p['OPEN_CUT_LENGTH'] <= .1 or
                p['OPEN_NOTCH_DEPTH'] >= p['OPEN_EDGE_MARGIN'] or
                p['OPEN_TAPE_WIDTH'] >= p['OPEN_STRIP_WIDTH']-p['OPEN_KERF'] or
                2*p['OPEN_NOTCH_HALF_HEIGHT'] >= p['OPEN_STRIP_WIDTH'] or
                p['OPEN_Y_LOW']-p['OPEN_NOTCH_HALF_HEIGHT'] <= p['SPAN_HEIGHT']+p['CORNER_CLEARANCE'] or
                p['OPEN_Y_HIGH']+p['OPEN_NOTCH_HALF_HEIGHT'] >=
                p['SPAN_HEIGHT']+p['LID_DEPTH']-p['CORNER_CLEARANCE']):
            raise ValueError('EASY_OPEN_CLEARANCE_INVALID')
        loops = cutouts(document, 'LID_TOP')
        if len(loops) != 2*COUNT:
            raise ValueError('EASY_OPEN_CUTOUT_TOPOLOGY')
        outer = polygon(document, 'LID_TOP')
        for row_index, row in enumerate(('LOW', 'HIGH')):
            for i in range(COUNT):
                y = p['OPEN_Y_'+row]
                x = p['OPEN_EDGE_MARGIN']+i*p['OPEN_PITCH']
                end = p['OPEN_EDGE_MARGIN']+(i+1)*p['OPEN_PITCH']-p['OPEN_BRIDGE']
                wanted = [(x, y-p['OPEN_KERF']/2), (end, y-p['OPEN_KERF']/2),
                          (end, y+p['OPEN_KERF']/2), (x, y+p['OPEN_KERF']/2)]
                roles = document.regions['LID_TOP'].metadata['cutout_loops'][row_index*COUNT+i]
                names = tuple('CUT_OPEN_'+row+'_'+str(i).zfill(2)+'_'+str(j) for j in range(4))
                if tuple(roles) != names or any(not near(a, b) for a, b in zip(loops[row_index*COUNT+i], wanted)):
                    raise ValueError('EASY_OPEN_CUTOUT_GEOMETRY')
                if any(not _inside(v, outer) for v in wanted):
                    raise ValueError('EASY_OPEN_CUTOUT_OUTSIDE')
        path = [(0., p['SPAN_HEIGHT']+p['LID_DEPTH']-p['CORNER_CLEARANCE'])]
        for name in ('HIGH', 'LOW'):
            y = p['OPEN_Y_'+name]
            path.extend(((0., y+p['OPEN_NOTCH_HALF_HEIGHT']), (p['OPEN_NOTCH_DEPTH'], y),
                         (0., y-p['OPEN_NOTCH_HALF_HEIGHT'])))
        path.append((0., p['SPAN_HEIGHT']+p['CORNER_CLEARANCE']))
        for i, (a, b) in enumerate(zip(path, path[1:])):
            boundary = document.boundaries['CUT_OPEN_NOTCH_'+str(i).zfill(2) if i else 'CUT_LID_TOP_06']
            if not near(boundary.start_mm, a) or not near(boundary.end_mm, b):
                raise ValueError('EASY_OPEN_NOTCH_GEOMETRY')
    except (ValueError, KeyError, TypeError, IndexError) as exc:
        error(str(exc).strip("'"), '易开配置无效，拒绝生成或导出')
    if not issues and document.extensions.get('easy_open'):
        issues.append(Diagnostic('EASY_OPEN_UNCALIBRATED', 'WARNING',
                                 '易开切口几何；胶带仅标位置，撕裂力与材料断裂未校准',
                                 ('LID_TOP',), source='EASY_OPEN'))
    return issues
