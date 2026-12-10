# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Frozen 2D templates. Coordinate strings are consumed by the native sketch solver.

Numeric coordinates below are initial guesses, not a second expression evaluator.
The independent acceptance coordinates live in tests/packaging/fixtures.
"""

import math
from uuid import uuid4

from .document import Boundary, Document, Joint, Parameter, Region


CARTON = 'STRAIGHT_TUCK_DUST_GLUE_LEFT_V1'
REVERSE_CARTON = 'REVERSE_TUCK_DUST_GLUE_LEFT_V1'
CARTON_TEMPLATES = frozenset((CARTON, REVERSE_CARTON))
POUCH = 'THREE_SIDE_SEAL_TWO_FILMS_V1'


def tuck_target(template_id, role):
    if template_id not in CARTON_TEMPLATES or role not in {'TUCK_TOP', 'TUCK_BOTTOM'}:
        raise ValueError('TUCK_TARGET_UNSUPPORTED')
    return 'FRONT' if template_id == REVERSE_CARTON and role == 'TUCK_BOTTOM' else 'BACK'


def hinge_pairs(template_id):
    """Frozen topology, independent of editable document metadata."""
    if template_id not in CARTON_TEMPLATES:
        raise ValueError('HINGE_TEMPLATE_UNSUPPORTED')
    result = {'GLUE_ROOT': ('FRONT', 'GLUE_FLAP'), 'FRONT_RIGHT': ('FRONT', 'RIGHT'),
              'RIGHT_BACK': ('RIGHT', 'BACK'), 'BACK_LEFT': ('BACK', 'LEFT')}
    for end in ('TOP', 'BOTTOM'):
        parent = 'BACK' if template_id == REVERSE_CARTON and end == 'BOTTOM' else 'FRONT'
        result['LID_'+end] = (parent, 'LID_'+end)
        result['TUCK_'+end] = ('LID_'+end, 'TUCK_'+end)
        for side in ('LEFT', 'RIGHT'):
            result['DUST_'+end+'_'+side] = (side, 'DUST_'+end+'_'+side)
    return result


def _parameters(primary, derived, overrides):
    supplied = dict(overrides or {})
    unknown = supplied.keys() - {name for name, _value, _unit in primary}
    if unknown:
        raise ValueError("Only named driving dimensions can be edited: " + ', '.join(sorted(unknown)))
    result = {}
    for name, value, unit in primary:
        value = supplied.get(name, value)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(name + " must be finite")
        if name == 'CALIPER_COEFF':
            if value != 0:
                raise ValueError("CALIBRATION_REQUIRED: CALIPER_COEFF must stay zero without calibration data")
        elif value <= 0:
            raise ValueError(name + " must be positive")
        result[name] = Parameter(name, float(value), unit=unit)
    for name, seed, expression in derived:
        result[name] = Parameter(name, float(seed), expression)
    return result


def _finish(document, points, cuts, creases, region_boundaries, hinges):
    for kind, rows in (('CUT', cuts), ('CREASE', creases)):
        for role, start, end in rows:
            document.boundaries[role] = Boundary(
                role, kind, 'DIELINE', tuple(points[start][2:]), tuple(points[end][2:]))
    for role, boundaries in region_boundaries.items():
        document.regions[role] = Region(
            role, 'DIELINE', tuple(boundaries), uv_source={'space': 'DIELINE_MM', 'owner_role': 'DIELINE'})
    for boundary in document.boundaries.values():
        boundary.region_roles = tuple(
            region.role for region in document.regions.values() if boundary.role in region.boundary_roles)
    for crease, parent, child in hinges:
        role = 'HINGE_' + crease.removeprefix('CREASE_')
        order = 1 if child in {'RIGHT', 'BACK', 'LEFT', 'GLUE_FLAP'} else 2 if child.startswith('DUST_') else 3
        document.joints[role] = Joint(role, 'HINGE', (parent, child), (crease,), metadata={
            'fold_side': 'INNER', 'target_angle': math.pi/2, 'order': order,
        })
    return {'document': document, 'owners': {'DIELINE': {
        'points': points, 'lines': tuple(cuts) + tuple(creases), 'display_offset_mm': (0.0, 0.0),
    }}}


def carton(overrides=None, object_id=None):
    parameters = _parameters((
        ('INNER_LENGTH', 80, 'mm'), ('INNER_WIDTH', 50, 'mm'), ('INNER_HEIGHT', 120, 'mm'),
        ('THICKNESS', 0.4, 'mm'), ('GLUE_WIDTH', 12, 'mm'), ('TUCK_DEPTH', 15, 'mm'),
        ('TUCK_CHAMFER', 4, 'mm'), ('DUST_DEPTH', 22, 'mm'), ('DUST_CHAMFER', 3, 'mm'),
        ('GLUE_BEVEL', 4, 'mm'), ('CALIPER_COEFF', 0, 'factor'),
    ), (
        ('SPAN_LENGTH', 80, 'inner_length+caliper_coeff*thickness'),
        ('SPAN_WIDTH', 50, 'inner_width+caliper_coeff*thickness'),
        ('SPAN_HEIGHT', 120, 'inner_height+caliper_coeff*thickness'),
        ('X_BACK', 130, 'span_length+span_width'),
        ('X_LEFT', 210, '2*span_length+span_width'),
        ('X_END', 260, '2*(span_length+span_width)'),
    ), overrides)
    value = lambda role: parameters[role].value
    if 2*value('TUCK_CHAMFER') >= value('INNER_LENGTH'):
        raise ValueError("Tuck chamfers consume the tongue width")
    if 2*value('DUST_DEPTH') >= value('INNER_LENGTH'):
        raise ValueError("Dust flaps require 2*DUST_DEPTH < INNER_LENGTH")
    if 2*value('DUST_CHAMFER') >= value('INNER_WIDTH'):
        raise ValueError("Dust chamfers consume the flap width")
    if 2*value('GLUE_BEVEL') >= value('INNER_HEIGHT') or value('GLUE_WIDTH') >= value('INNER_WIDTH'):
        raise ValueError("Glue flap does not fit the specified body")
    doc = Document(object_id or uuid4().hex, CARTON, parameters=parameters)
    # (x expression, y expression, x initial guess, y initial guess).
    points = (
        ('0', '0', 0, 0),
        ('0', '-span_width', 0, -50),
        ('tuck_chamfer', '-span_width-tuck_depth', 4, -65),
        ('span_length-tuck_chamfer', '-span_width-tuck_depth', 76, -65),
        ('span_length', '-span_width', 80, -50),
        ('span_length', '0', 80, 0),
        ('span_length+dust_chamfer', '-dust_depth', 83, -22),
        ('x_back-dust_chamfer', '-dust_depth', 127, -22),
        ('x_back', '0', 130, 0),
        ('x_left', '0', 210, 0),
        ('x_left+dust_chamfer', '-dust_depth', 213, -22),
        ('x_end-dust_chamfer', '-dust_depth', 257, -22),
        ('x_end', '0', 260, 0),
        ('x_end', 'span_height', 260, 120),
        ('x_end-dust_chamfer', 'span_height+dust_depth', 257, 142),
        ('x_left+dust_chamfer', 'span_height+dust_depth', 213, 142),
        ('x_left', 'span_height', 210, 120),
        ('x_back', 'span_height', 130, 120),
        ('x_back-dust_chamfer', 'span_height+dust_depth', 127, 142),
        ('span_length+dust_chamfer', 'span_height+dust_depth', 83, 142),
        ('span_length', 'span_height', 80, 120),
        ('span_length', 'span_height+span_width', 80, 170),
        ('span_length-tuck_chamfer', 'span_height+span_width+tuck_depth', 76, 185),
        ('tuck_chamfer', 'span_height+span_width+tuck_depth', 4, 185),
        ('0', 'span_height+span_width', 0, 170),
        ('0', 'span_height', 0, 120),
        ('-glue_width', 'span_height-glue_bevel', -12, 116),
        ('-glue_width', 'glue_bevel', -12, 4),
    )
    cut_roles = (
        'LID_BOTTOM_LEFT', 'TUCK_BOTTOM_LEFT', 'TUCK_BOTTOM_TIP', 'TUCK_BOTTOM_RIGHT', 'LID_BOTTOM_RIGHT',
        'DUST_BOTTOM_RIGHT_LEFT', 'DUST_BOTTOM_RIGHT_TIP', 'DUST_BOTTOM_RIGHT_RIGHT', 'BACK_BOTTOM',
        'DUST_BOTTOM_LEFT_LEFT', 'DUST_BOTTOM_LEFT_TIP', 'DUST_BOTTOM_LEFT_RIGHT', 'LEFT_OUTER',
        'DUST_TOP_LEFT_RIGHT', 'DUST_TOP_LEFT_TIP', 'DUST_TOP_LEFT_LEFT', 'BACK_TOP',
        'DUST_TOP_RIGHT_RIGHT', 'DUST_TOP_RIGHT_TIP', 'DUST_TOP_RIGHT_LEFT', 'LID_TOP_RIGHT',
        'TUCK_TOP_RIGHT', 'TUCK_TOP_TIP', 'TUCK_TOP_LEFT', 'LID_TOP_LEFT', 'GLUE_TOP', 'GLUE_OUTER', 'GLUE_BOTTOM',
    )
    cuts = tuple(('CUT_' + role, index, (index+1) % len(points)) for index, role in enumerate(cut_roles))
    creases = (
        ('CREASE_GLUE_ROOT', 0, 25), ('CREASE_FRONT_RIGHT', 5, 20),
        ('CREASE_RIGHT_BACK', 8, 17), ('CREASE_BACK_LEFT', 9, 16),
        ('CREASE_LID_TOP', 25, 20), ('CREASE_TUCK_TOP', 24, 21),
        ('CREASE_DUST_TOP_RIGHT', 20, 17), ('CREASE_DUST_TOP_LEFT', 16, 13),
        ('CREASE_LID_BOTTOM', 0, 5), ('CREASE_TUCK_BOTTOM', 1, 4),
        ('CREASE_DUST_BOTTOM_RIGHT', 5, 8), ('CREASE_DUST_BOTTOM_LEFT', 9, 12),
    )
    regions = {
        'FRONT': ('CREASE_GLUE_ROOT', 'CREASE_FRONT_RIGHT', 'CREASE_LID_TOP', 'CREASE_LID_BOTTOM'),
        'RIGHT': ('CREASE_FRONT_RIGHT', 'CREASE_RIGHT_BACK', 'CREASE_DUST_TOP_RIGHT', 'CREASE_DUST_BOTTOM_RIGHT'),
        'BACK': ('CREASE_RIGHT_BACK', 'CREASE_BACK_LEFT', 'CUT_BACK_TOP', 'CUT_BACK_BOTTOM'),
        'LEFT': ('CREASE_BACK_LEFT', 'CUT_LEFT_OUTER', 'CREASE_DUST_TOP_LEFT', 'CREASE_DUST_BOTTOM_LEFT'),
        'GLUE_FLAP': ('CREASE_GLUE_ROOT', 'CUT_GLUE_TOP', 'CUT_GLUE_OUTER', 'CUT_GLUE_BOTTOM'),
        'LID_TOP': ('CREASE_LID_TOP', 'CUT_LID_TOP_RIGHT', 'CREASE_TUCK_TOP', 'CUT_LID_TOP_LEFT'),
        'TUCK_TOP': ('CREASE_TUCK_TOP', 'CUT_TUCK_TOP_RIGHT', 'CUT_TUCK_TOP_TIP', 'CUT_TUCK_TOP_LEFT'),
        'LID_BOTTOM': ('CREASE_LID_BOTTOM', 'CUT_LID_BOTTOM_LEFT', 'CREASE_TUCK_BOTTOM', 'CUT_LID_BOTTOM_RIGHT'),
        'TUCK_BOTTOM': ('CREASE_TUCK_BOTTOM', 'CUT_TUCK_BOTTOM_LEFT', 'CUT_TUCK_BOTTOM_TIP', 'CUT_TUCK_BOTTOM_RIGHT'),
    }
    for suffix in ('TOP_RIGHT', 'TOP_LEFT', 'BOTTOM_RIGHT', 'BOTTOM_LEFT'):
        regions['DUST_' + suffix] = (
            'CREASE_DUST_' + suffix, 'CUT_DUST_' + suffix + '_LEFT',
            'CUT_DUST_' + suffix + '_TIP', 'CUT_DUST_' + suffix + '_RIGHT',
        )
    hinges = (
        ('CREASE_GLUE_ROOT', 'FRONT', 'GLUE_FLAP'), ('CREASE_FRONT_RIGHT', 'FRONT', 'RIGHT'),
        ('CREASE_RIGHT_BACK', 'RIGHT', 'BACK'), ('CREASE_BACK_LEFT', 'BACK', 'LEFT'),
        ('CREASE_LID_TOP', 'FRONT', 'LID_TOP'), ('CREASE_TUCK_TOP', 'LID_TOP', 'TUCK_TOP'),
        ('CREASE_LID_BOTTOM', 'FRONT', 'LID_BOTTOM'), ('CREASE_TUCK_BOTTOM', 'LID_BOTTOM', 'TUCK_BOTTOM'),
        ('CREASE_DUST_TOP_RIGHT', 'RIGHT', 'DUST_TOP_RIGHT'),
        ('CREASE_DUST_BOTTOM_RIGHT', 'RIGHT', 'DUST_BOTTOM_RIGHT'),
        ('CREASE_DUST_TOP_LEFT', 'LEFT', 'DUST_TOP_LEFT'),
        ('CREASE_DUST_BOTTOM_LEFT', 'LEFT', 'DUST_BOTTOM_LEFT'),
    )
    bundle = _finish(doc, points, cuts, creases, regions, hinges)
    doc.joints['GLUE_MAIN'] = Joint('GLUE_MAIN', 'GLUE', ('GLUE_FLAP', 'LEFT'),
                                   surface_sides=('OUTER', 'INNER'),
                                   metadata={'target_side': 'INNER', 'flat_target_shift_parameter': 'X_END'})
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        doc.regions[role].metadata = {'closure_target': 'BACK', 'target_side': 'INNER'}
    return bundle


def pouch(overrides=None, object_id=None):
    parameters = _parameters((
        ('POUCH_WIDTH', 150, 'mm'), ('POUCH_HEIGHT', 220, 'mm'), ('SEAL_WIDTH', 8, 'mm'),
        ('LAYOUT_GAP', 20, 'mm'),
    ), (
        ('RIGHT_SEAL_START', 142, 'pouch_width-seal_width'),
        ('UNSEALED_NOMINAL_WIDTH', 134, 'pouch_width-2*seal_width'),
        ('UNSEALED_NOMINAL_HEIGHT', 212, 'pouch_height-seal_width'),
        ('BACK_DISPLAY_OFFSET', 170, 'pouch_width+layout_gap'),
    ), overrides)
    if 2*parameters['SEAL_WIDTH'].value >= parameters['POUCH_WIDTH'].value:
        raise ValueError("Seal widths consume the membrane width")
    if parameters['SEAL_WIDTH'].value >= parameters['POUCH_HEIGHT'].value:
        raise ValueError("Bottom seal consumes the membrane height")
    doc = Document(object_id or uuid4().hex, POUCH, dimension_basis='OUTER_CUT', parameters=parameters)
    owners = {}
    for owner in ('FRONT', 'BACK'):
        roles = []
        lines = []
        points = (('0', '0', 0, 0), ('pouch_width', '0', 150, 0),
                  ('pouch_width', 'pouch_height', 150, 220), ('0', 'pouch_height', 0, 220))
        for index, suffix in enumerate(('BOTTOM', 'RIGHT', 'TOP', 'LEFT')):
            role = 'CUT_' + owner + '_' + suffix
            roles.append(role)
            lines.append((role, index, (index+1) % 4))
            doc.boundaries[role] = Boundary(
                role, 'CUT', owner, tuple(points[index][2:]), tuple(points[(index+1) % 4][2:]),
                region_roles=(owner,), is_opening=suffix == 'TOP')
        doc.regions[owner] = Region(
            owner, owner, tuple(roles), uv_source={'space': 'DIELINE_MM', 'owner_role': owner},
            metadata={'layout_offset_mm': [0.0 if owner == 'FRONT' else 170.0, 0.0], 'opening': 'TOP'})
        owners[owner] = {'points': points, 'lines': lines,
                         'display_offset_mm': (0.0 if owner == 'FRONT' else 170.0, 0.0)}
    for role, rect in (
        ('SEAL_LEFT', (0, 0, 8, 220)), ('SEAL_RIGHT', (142, 0, 150, 220)),
        ('SEAL_BOTTOM', (0, 0, 150, 8)),
    ):
        doc.joints[role] = Joint(role, 'HEAT_SEAL', ('FRONT', 'BACK'), surface_sides=('INNER', 'INNER'),
                                 areas_mm=(rect, rect), metadata={'corner_overlap': 'DESIGNED'})
    return {'document': doc, 'owners': owners}


def make(template_id, overrides=None, object_id=None, *, compensation_profile=None, easy_open_profile=None):
    from . import connections
    if template_id in connections.TEMPLATES:
        if compensation_profile is not None or easy_open_profile is not None:
            raise ValueError('CONNECTION_PROFILE_UNSUPPORTED')
        return connections.make(template_id, overrides, object_id)
    from . import tube
    if template_id == tube.TEMPLATE:
        if compensation_profile is not None or easy_open_profile is not None:
            raise ValueError('TUBE_PAPER_PROFILE_UNSUPPORTED')
        return tube.make(overrides, object_id)
    from . import softbag, structures
    if template_id in softbag.TEMPLATES:
        if compensation_profile is not None or easy_open_profile is not None:
            raise ValueError('SOFTBAG_PAPER_PROFILE_UNSUPPORTED')
        return softbag.make(template_id, overrides, object_id)
    if template_id in structures.TEMPLATES:
        if compensation_profile is not None or easy_open_profile is not None:
            raise ValueError('STRUCTURAL_PROFILE_UNSUPPORTED')
        return structures.make(template_id, overrides, object_id)
    if easy_open_profile is not None:
        from . import easy_open
        if easy_open_profile != easy_open.PROFILE:
            raise ValueError('EASY_OPEN_PROFILE_UNSUPPORTED')
        values = dict(overrides or {})
        feature_values = {k: values.pop(k) for k, _v, _u in easy_open.PRIMARY if k in values}
        bundle = make(template_id, values, object_id, compensation_profile=compensation_profile)
        return easy_open.augment(bundle, feature_values)
    if compensation_profile is not None or template_id == REVERSE_CARTON:
        from . import compensation
        expected = compensation.REVERSE_PROFILE if template_id == REVERSE_CARTON else compensation.PROFILE
        if template_id not in CARTON_TEMPLATES or compensation_profile not in (None, expected):
            raise ValueError('COMPENSATION_PROFILE_UNSUPPORTED')
        return compensation.carton(overrides, object_id, template_id=template_id)
    if template_id == CARTON:
        return carton(overrides, object_id)
    if template_id == POUCH:
        return pouch(overrides, object_id)
    raise ValueError("Unsupported frozen template: " + str(template_id))
