# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Frozen reference films and seal topology, separate from disposable appearance meshes.

These are explicitly selected multi-film mockup variants, not manufacturing standards.
Derived driving dimensions are evaluated by the existing native sketch constraints.
"""

from copy import deepcopy
import math
from uuid import uuid4

from .document import Boundary, Document, Joint, Region

SIDE = 'SIDE_GUSSET_FOUR_FILMS_V1'
BOTTOM = 'BOTTOM_GUSSET_THREE_FILMS_V1'
STAND = 'RECTANGULAR_BASE_STAND_UP_THREE_FILMS_V1'
ARC = 'ARC_SEAL_BOTTOM_GUSSET_THREE_FILMS_V1'
ZIPPER = 'THREE_SEAL_SINGLE_TC_ZIPPER_V1'
SPOUT = 'THREE_SEAL_FRONT_FLANGE_OPEN_SPOUT_V1'
TEMPLATES = frozenset((SIDE, BOTTOM, STAND, ARC, ZIPPER, SPOUT))
PRIMARY = ('POUCH_WIDTH', 'POUCH_HEIGHT', 'GUSSET_WIDTH', 'SEAL_WIDTH', 'LAYOUT_GAP')
LABELS = {SIDE: '侧风琴褶袋 · 四膜片', BOTTOM: '底褶袋 · 独立底膜', STAND: '自立外观袋 · 矩形独立底膜',
          ARC: '弧封底褶袋 · 独立底膜', ZIPPER: '三边封袋 · 单轨 T/C 拉链',
          SPOUT: '三边封袋 · 前膜开孔吸嘴（未加盖）'}
CONFIG_KEY = 'softbag_preview'
CONDITIONS = ('SEALED', 'INFLATED_APPEARANCE', 'VACUUM_APPEARANCE')


def configuration(document):
    value = document.extensions.get(CONFIG_KEY)
    if value is None:
        return dict(schema='SOFTBAG_APPEARANCE_V1', condition='SEALED', amount=0., calibration='UNCALIBRATED')
    if not isinstance(value, dict) or set(value) != {'schema', 'condition', 'amount', 'calibration'}:
        raise ValueError('SOFTBAG_CONDITION_FIELDS_INVALID')
    amount = value['amount']
    if (value['schema'] != 'SOFTBAG_APPEARANCE_V1' or value['calibration'] != 'UNCALIBRATED' or
            value['condition'] not in CONDITIONS or isinstance(amount, bool) or
            not isinstance(amount, (int, float)) or not math.isfinite(amount) or not 0 <= amount <= 1 or
            value['condition'] == 'SEALED' and amount != 0):
        raise ValueError('SOFTBAG_CONDITION_INVALID')
    return deepcopy(value)


def with_condition(document, condition, amount=0.):
    if document.template_id == SPOUT and (condition != 'SEALED' or amount != 0):
        raise ValueError('SPOUT_FIXED_HOST_ONLY')
    if document.template_id == ZIPPER and (condition != 'SEALED' or amount != 0):
        raise ValueError('ZIPPER_FIXED_HOST_ONLY')
    if document.template_id == ARC and (condition != 'SEALED' or amount != 0):
        raise ValueError('ARC_BOTTOM_FIXED_APPEARANCE_ONLY')
    from . import tube
    if tube.selected(document) and (condition != 'SEALED' or amount != 0):
        raise ValueError('TUBE_FIXED_APPEARANCE_ONLY')
    from . import roll_top
    if roll_top.selected(document) and (condition != 'SEALED' or amount != 0):
        raise ValueError('ROLL_FIXED_APPEARANCE_ONLY: remove the roll-top before switching conditions')
    if not is_film(document):
        raise ValueError('SOFTBAG_CONDITION_FILM_ONLY')
    candidate = deepcopy(document)
    candidate.extensions[CONFIG_KEY] = dict(schema='SOFTBAG_APPEARANCE_V1', condition=condition,
                                           amount=amount, calibration='UNCALIBRATED')
    configuration(candidate)
    if condition == 'SEALED':
        candidate.extensions.pop(CONFIG_KEY)
    return candidate


def set_condition(root, condition, amount=0.):
    from . import blender as adapter, preview
    document = preview.valid_document(root)
    candidate = with_condition(document, condition, amount)
    text = candidate.dumps()
    with preview.suspended():
        preview.refresh(root, candidate)
        root[adapter.DOCUMENT_KEY] = text
        root[preview.ENABLED] = True
    preview.redraw()
    return candidate


def selected(document):
    return document.template_id in TEMPLATES


def is_film(document):
    from .templates import POUCH
    from . import tube
    return selected(document) or document.template_id == POUCH or tube.selected(document)


def owner_roles(document):
    if document.template_id == SPOUT:
        from . import spout
        return spout.OWNERS
    if document.template_id == ZIPPER:
        from . import zipper
        return zipper.OWNERS
    from .templates import POUCH
    if document.template_id == POUCH:
        return ('FRONT', 'BACK')
    return ('FRONT', 'BACK', 'GUSSET_LEFT', 'GUSSET_RIGHT') if document.template_id == SIDE else (
        'FRONT', 'BACK', 'BOTTOM')


def dimensions(document):
    return tuple(document.parameters[k].value for k in PRIMARY[:4])


def _check_dimensions(w, h, g, s):
    # A bounded preview domain, not a material or machine capability envelope.
    if not all(math.isfinite(v) for v in (w, h, g, s)) or not (0 < 2*s < g < w and h > 2*g):
        raise ValueError('SOFTBAG_DIMENSIONS: require 0 < 2*seal < gusset < width and height > 2*gusset')


def _film(doc, owner, xroles, yroles, offset):
    """One native sketch per film. Two regions share a design pleat where applicable."""
    p = doc.parameters
    axes = [[(expr, p[key].value if key else 0.) for expr, key in roles] for roles in (xroles, yroles)]
    xs, ys = axes
    points = tuple((x[0], y[0], x[1], y[1]) for y in ys for x in xs)
    nx = len(xs)
    lines, regions = [], {}
    if nx == 3:
        paths = {'A': (0, 1, 4, 3), 'B': (1, 2, 5, 4)}
    elif len(ys) == 3:
        paths = {'A': (0, 1, 3, 2), 'B': (2, 3, 5, 4)}
    else:
        paths = {'': (0, 1, 3, 2)}
    pairs = {}
    for suffix, ring in paths.items():
        role = owner+'_'+suffix if suffix else owner
        region_lines = []
        for a, b in zip(ring, (*ring[1:], ring[0])):
            pair = tuple(sorted((a, b)))
            if pair not in pairs:
                key = 'EDGE_'+owner+'_'+str(len(pairs))
                pairs[pair] = key
                lines.append((key, a, b))
            region_lines.append(pairs[pair])
        regions[role] = region_lines
    for key, a, b in lines:
        adjacent = tuple(role for role, keys in regions.items() if key in keys)
        crease = len(adjacent) == 2
        doc.boundaries[key] = Boundary(
            key, 'CREASE' if crease else 'CUT', owner, tuple(points[a][2:]), tuple(points[b][2:]),
            region_roles=adjacent, is_opening=owner != 'BOTTOM' and not crease and
            points[a][3] == points[b][3] == ys[-1][1])
        if crease:
            doc.joints['PLEAT_'+owner] = Joint(
                'PLEAT_'+owner, 'HINGE', adjacent, (key,), metadata={
                    'purpose': 'REFERENCE_PLEAT', 'fold_side': 'OUTER', 'order': 0,
                    'global_pleat_direction': 'INTO_BAG_INTERIOR',
                    'kinematics': 'FILM_REFERENCE_ONLY', 'bottom_intersection': 'DECLARED_LAYER_STACK'})
    for role, keys in regions.items():
        doc.regions[role] = Region(
            role, owner, tuple(keys), uv_source={'space': 'DIELINE_MM', 'owner_role': owner},
            metadata={'layout_offset_mm': [offset, 0.], 'opening': 'NONE' if owner == 'BOTTOM' else 'TOP',
                      'flat_outer_normal_z': -1 if owner == 'FRONT' else 1,
                      'film_reference': True})
        if doc.template_id == STAND and owner == 'BOTTOM':
            doc.regions[role].metadata['base_style'] = 'RECTANGULAR_BOTTOM_WITH_SEAL_SKIRT'
    return {'points': points, 'lines': tuple(lines), 'display_offset_mm': (offset, 0.)}


def _seals(doc):
    """Explicit contact blocks, including the otherwise easily missed OUTER/OUTER pair."""
    w, h, g, s = dimensions(doc)
    rows = {}

    def add(name, a, b, ar, br, reverse_u=False, reverse_v=False, outer=False, stack=()):
        key = 'WELD_'+name
        rows[key] = Joint(key, 'HEAT_SEAL', (a, b),
                          surface_sides=('OUTER', 'OUTER') if outer else ('INNER', 'INNER'),
                          areas_mm=(tuple(ar), tuple(br)), metadata={
                              'reverse_u': reverse_u, 'reverse_v': reverse_v,
                              'design_overlap': 'DECLARED_INTERSECTING_SEAL_BANDS',
                              'layer_stack': list(stack),
                              'material_requirement': 'BOTH_SIDES_SEALABLE_UNVERIFIED' if outer else
                              'INNER_SEALABLE_UNVERIFIED'})

    if doc.template_id != SIDE:
        for side, x0, x1 in (('LEFT', 0, s), ('RIGHT', w-s, w)):
            stack = ('FRONT', 'BOTTOM_A', 'BOTTOM_B', 'BACK')
            a, b = (x0, 0, x1, g/2), (x0, g/2, x1, g)
            add('SIDE_'+side+'_1', 'FRONT', 'BOTTOM_A', a, a, stack=stack)
            add('SIDE_'+side+'_2', 'BOTTOM_A', 'BOTTOM_B', a, b, reverse_v=True, outer=True, stack=stack)
            add('SIDE_'+side+'_3', 'BOTTOM_B', 'BACK', b, a, reverse_v=True, stack=stack)
            add('SIDE_'+side+'_UPPER', 'FRONT', 'BACK', (x0, g/2, x1, h), (x0, g/2, x1, h),
                stack=('FRONT', 'BACK'))
        add('BASE_FRONT', 'FRONT', 'BOTTOM_A', (0, 0, w, s), (0, 0, w, s))
        add('BASE_BACK', 'BACK', 'BOTTOM_B', (0, 0, w, s), (0, g-s, w, g), reverse_v=True)
        return rows

    add('FRONT_LEFT', 'FRONT', 'GUSSET_LEFT_A', (0, 0, s, h), (0, 0, s, h))
    add('BACK_LEFT', 'BACK', 'GUSSET_LEFT_B', (0, 0, s, h), (g-s, 0, g, h), True)
    add('FRONT_RIGHT', 'FRONT', 'GUSSET_RIGHT_B', (w-s, 0, w, h), (g-s, 0, g, h))
    add('BACK_RIGHT', 'BACK', 'GUSSET_RIGHT_A', (w-s, 0, w, h), (0, 0, s, h), True)
    for side in ('LEFT', 'RIGHT'):
        owner = 'GUSSET_'+side
        left = side == 'LEFT'
        first, second = (owner+'_A', owner+'_B') if left else (owner+'_B', owner+'_A')
        a, b = ((0, 0, g/2, s), (g/2, 0, g, s)) if left else ((g/2, 0, g, s), (0, 0, g/2, s))
        target = (0, 0, g/2, s) if left else (w-g/2, 0, w, s)
        stack = ('FRONT', first, second, 'BACK')
        add('BOTTOM_'+side+'_1', 'FRONT', first, target, a, stack=stack)
        add('BOTTOM_'+side+'_2', first, second, a, b, True, outer=True, stack=stack)
        add('BOTTOM_'+side+'_3', second, 'BACK', b, target, True, stack=stack)
    add('BOTTOM_CENTER', 'FRONT', 'BACK', (g/2, 0, w-g/2, s), (g/2, 0, w-g/2, s),
        stack=('FRONT', 'BACK'))
    return rows


def _offsets(document):
    p = document.parameters
    return {'FRONT': 0., 'BACK': p['BACK_DISPLAY_OFFSET'].value, **(
        {'GUSSET_LEFT': p['LEFT_DISPLAY_OFFSET'].value, 'GUSSET_RIGHT': p['RIGHT_DISPLAY_OFFSET'].value}
        if document.template_id == SIDE else {'BOTTOM': p['BOTTOM_DISPLAY_OFFSET'].value})}


def _owners(doc):
    xp = (('0', None), ('pouch_width', 'POUCH_WIDTH'))
    yp = (('0', None), ('pouch_height', 'POUCH_HEIGHT'))
    gx = (('0', None), ('gusset_half', 'GUSSET_HALF'), ('gusset_width', 'GUSSET_WIDTH'))
    offsets = _offsets(doc)
    return {owner: _film(doc, owner, gx if owner.startswith('GUSSET') else xp,
                         gx if owner == 'BOTTOM' else yp, offsets[owner]) for owner in owner_roles(doc)}


def make(template_id, overrides=None, object_id=None):
    if template_id == SPOUT:
        from . import spout
        return spout.make(overrides, object_id)
    if template_id == ZIPPER:
        from . import zipper
        return zipper.make(overrides, object_id)
    if template_id == ARC:
        from . import arc_bottom
        return arc_bottom.make(overrides, object_id)
    from .templates import _parameters
    if template_id not in TEMPLATES:
        raise ValueError('SOFTBAG_TEMPLATE_UNSUPPORTED')
    derived = (
        ('GUSSET_HALF', 20, 'gusset_width/2'),
        ('RIGHT_SEAL_START', 142, 'pouch_width-seal_width'),
        ('BACK_DISPLAY_OFFSET', 170, 'pouch_width+layout_gap'),
    ) + ((('LEFT_DISPLAY_OFFSET', 340, '2*(pouch_width+layout_gap)'),
          ('RIGHT_DISPLAY_OFFSET', 400, '2*pouch_width+gusset_width+3*layout_gap')) if template_id == SIDE else
         (('BOTTOM_DISPLAY_OFFSET', 340, '2*(pouch_width+layout_gap)'),))
    if template_id == STAND:
        derived += (('BASE_CENTRAL_SPAN', 67, '(pouch_width-2*seal_width)/2'),
                    ('BASE_UNSEALED_DEPTH', 24, 'gusset_width-2*seal_width'))
    params = _parameters(tuple(zip(PRIMARY, (150, 220, 40, 8, 20), ('mm',)*5)), derived, overrides)
    doc = Document(object_id or uuid4().hex, template_id, dimension_basis='OUTER_CUT', parameters=params)
    _check_dimensions(*dimensions(doc))
    owners = _owners(doc)
    doc.joints.update(_seals(doc))
    return {'document': doc, 'owners': owners}


def synchronize(document, objects):
    if document.template_id == SPOUT:
        from . import spout
        return spout.synchronize(document, objects)
    if document.template_id == ZIPPER:
        from . import zipper
        return zipper.synchronize(document, objects)
    if document.template_id == ARC:
        from . import arc_bottom
        return arc_bottom.synchronize(document, objects)
    """Only invoked after the native solver has committed its named dimensions."""
    offsets = _offsets(document)
    for key, row in _seals(document).items():
        document.joints[key].areas_mm = row.areas_mm
    for region in document.regions.values():
        offset = offsets[region.owner_role]
        region.metadata['layout_offset_mm'] = [offset, 0.]
        objects[region.owner_role].location.x = offset*objects[region.owner_role].scale.x


def validate(document, report):
    if document.template_id == SPOUT:
        from . import spout
        return spout.validate(document, report)
    if document.template_id == ZIPPER:
        from . import zipper
        return zipper.validate(document, report)
    if document.template_id == ARC:
        from . import arc_bottom
        return arc_bottom.validate(document, report)
    try:
        _check_dimensions(*dimensions(document))
        driving = {key: document.parameters[key].value for key in PRIMARY}
        expected = make(document.template_id, driving)['document']
        # Freeze the expression contract; this is a validator, not another expression solver.
        if set(document.parameters) != set(expected.parameters):
            raise ValueError('SOFTBAG_PARAMETER_CONTRACT')
        for key, row in expected.parameters.items():
            if row.expression != document.parameters[key].expression:
                raise ValueError('SOFTBAG_EXPRESSION_CONTRACT')
        expected_keys = (set(expected.boundaries), set(expected.regions), set(expected.joints))
        if expected_keys != (set(document.boundaries), set(document.regions), set(document.joints)):
            raise ValueError('SOFTBAG_TOPOLOGY: all bottom layer contacts and design pleats are required')
        w, h, g, s = dimensions(document)
        p = document.parameters
        expected_derived = {'GUSSET_HALF': g/2, 'RIGHT_SEAL_START': w-s,
                            'BACK_DISPLAY_OFFSET': w+driving['LAYOUT_GAP']}
        if document.template_id == SIDE:
            expected_derived.update(LEFT_DISPLAY_OFFSET=2*(w+driving['LAYOUT_GAP']),
                                    RIGHT_DISPLAY_OFFSET=2*w+g+3*driving['LAYOUT_GAP'])
        else:
            expected_derived['BOTTOM_DISPLAY_OFFSET'] = 2*(w+driving['LAYOUT_GAP'])
        if document.template_id == STAND:
            expected_derived.update(BASE_CENTRAL_SPAN=(w-2*s)/2, BASE_UNSEALED_DEPTH=g-2*s)
        if document.status == 'SOLVED_2D' and any(abs(p[k].value-v) > 1e-4 for k, v in expected_derived.items()):
            raise ValueError('SOFTBAG_DERIVED_DIMENSION_MISMATCH')
        # Rebuild only the expected topology using already solved parameters for point seeds.
        expected.parameters = deepcopy(document.parameters)
        expected.boundaries.clear()
        expected.regions.clear()
        expected.joints.clear()
        _owners(expected)
        expected.joints.update(_seals(expected))
        for key, target in expected.boundaries.items():
            actual = document.boundaries[key]
            if (actual.kind, actual.owner_role, actual.region_roles, actual.is_opening) != (
                    target.kind, target.owner_role, target.region_roles, target.is_opening):
                report('SOFTBAG_BOUNDARY_CONTRACT', '参考膜片边界语义已变更', (key,))
            if document.status == 'SOLVED_2D' and any(math.dist(a, b) > 1e-4 for a, b in (
                    (actual.start_mm, target.start_mm), (actual.end_mm, target.end_mm))):
                report('SOFTBAG_REFERENCE_ENDPOINT', '端点偏离冻结参考膜片', (key,))
        for key, target in expected.regions.items():
            actual = document.regions[key]
            if (actual.owner_role, actual.boundary_roles, actual.metadata, actual.uv_source) != (
                    target.owner_role, target.boundary_roles, target.metadata, target.uv_source):
                report('SOFTBAG_REGION_CONTRACT', '膜片朝向、平面布局或来源已变更', (key,))
        for key, target in expected.joints.items():
            actual = document.joints[key]
            if (actual.kind, actual.region_roles, actual.boundary_roles, actual.surface_sides, actual.metadata) != (
                    target.kind, target.region_roles, target.boundary_roles, target.surface_sides, target.metadata):
                report('SOFTBAG_PAIR_OR_LAYER_CONTRACT', '配对、面侧、褶向或层序不符合冻结表', (key,))
            if len(actual.areas_mm) != len(target.areas_mm) or any(
                    max(abs(a-b) for a, b in zip(ar, br)) > 1e-4
                    for ar, br in zip(actual.areas_mm, target.areas_mm)):
                report('SOFTBAG_SEAL_MISALIGNED', '封区错位、越界或未覆盖声明的接触块', (key,))
        report('SOFTBAG_DOUBLE_SIDE_SEAL_UNVERIFIED',
               '多层褶底包含 OUTER/OUTER 封合；需双面可封材料，尚未验证', severity='WARNING')
        report('SOFTBAG_APPEARANCE_UNCALIBRATED', '外观预览；未校准膜材、封合强度或灌装容量', severity='WARNING')
    except (KeyError, ValueError, TypeError) as error:
        report('SOFTBAG_CONTRACT_INVALID', str(error))


def native_config(document):
    w, h, g, s = dimensions(document)
    cfg = configuration(document)
    return dict(variant={SIDE: 0, BOTTOM: 1, STAND: 2}[document.template_id],
                width=w, height=h, gusset=g, seal=s,
                condition=CONDITIONS.index(cfg['condition']), amount=cfg['amount'])


def points(document, owner, samples):
    if document.template_id == SPOUT:
        from . import spout
        return spout.points(document, owner, samples)
    if document.template_id == ZIPPER:
        from . import zipper
        return zipper.points(document, owner, samples)
    if document.template_id == ARC:
        from . import arc_bottom
        return arc_bottom.points(document, owner, samples)
    from .folding import _native
    if owner in document.regions:
        owner = document.regions[owner].owner_role
    return _native.softbag_points(native_config(document), owner_roles(document).index(owner),
                                  [(*p[:2], 0.) for p in samples])


def geometry(document, segments=24):
    if document.template_id == SPOUT:
        from . import spout
        return spout.geometry(document, segments)
    if document.template_id == ZIPPER:
        from . import zipper
        return zipper.geometry(document, segments)
    if document.template_id == ARC:
        from . import arc_bottom
        return arc_bottom.geometry(document, segments)
    from .folding import _native
    from .validation import validate as validate_document
    if document.status != 'SOLVED_2D' or any(d.severity == 'ERROR' for d in validate_document(document)):
        raise ValueError('SOFTBAG_STRUCTURE_INVALID')
    if _native is None or not hasattr(_native, 'softbag_preview'):
        raise ValueError('SOFTBAG_CPP_KERNEL_UNAVAILABLE')
    state = _native.softbag_preview(native_config(document), segments)
    measured = report(document, state)
    if not measured['appearance_geometry_passed']:
        raise ValueError('SOFTBAG_APPEARANCE_GEOMETRY_FAILED: '+str(measured))
    return state


def report(document, state):
    if document.template_id == SPOUT:
        return state['spout_report']
    if document.template_id == ZIPPER:
        return state['zipper_report']
    if document.template_id == ARC:
        from . import arc_bottom
        return arc_bottom.report(document, state)
    from mathutils import Vector
    w, h, g, s = dimensions(document)
    error, orientation_error = 0., 0.
    for joint in document.joints.values():
        if joint.kind != 'HEAT_SEAL':
            continue
        samples = [[], []]
        for i in range(5):
            for j in range(5):
                for k, r in enumerate(joint.areas_mm):
                    u = 1-i/4 if k and joint.metadata['reverse_u'] else i/4
                    v = 1-j/4 if k and joint.metadata['reverse_v'] else j/4
                    samples[k].append((r[0]+(r[2]-r[0])*u, r[1]+(r[3]-r[1])*v))
        a, b = [points(document, owner, xy) for owner, xy in zip(joint.region_roles, samples)]
        error = max(error, *(math.dist(p, q) for p, q in zip(a, b)))
        normals = []
        for role, r, side in zip(joint.region_roles, joint.areas_mm, joint.surface_sides):
            owner = document.regions[role].owner_role
            x, y = (r[0]+r[2])/2, (r[1]+r[3])/2
            p, px, py = map(Vector, points(document, owner, [(x, y), (x+1e-5, y), (x, y+1e-5)]))
            normal = (px-p).cross(py-p).normalized()
            sign = document.regions[role].metadata['flat_outer_normal_z']
            normals.append(normal*sign*(-1 if side == 'INNER' else 1))
        orientation_error = max(orientation_error, abs(1+normals[0].dot(normals[1])))
    lips = [points(document, owner, [(w/2, h)])[0] for owner in ('FRONT', 'BACK')]
    gap = math.dist(*lips)
    result = dict(model='CPP_MULTI_FILM_REFERENCE_APPEARANCE_V1', backend='CPP_SOFTBAG_V1',
                template=document.template_id, appearance_preview=True, material_calibration='UNCALIBRATED',
                thin_shell_solved=False, manufacturing_validated=False, inextensibility_proven=False,
                film_caliper_mm=None, volume_mm3=None, fill_capacity=None, unsealed_is_capacity=False,
                reference_size_mm=[w, h], seal_width_mm=s, gusset_width_mm=g,
                paired_seal_max_distance_mm=error, paired_surface_opposition_error=orientation_error,
                open_top_center_gap_mm=gap, top_cap_faces=0,
                max_sampled_stretch_ratio=state['max_stretch_ratio'],
                max_sampled_compression_ratio=state['max_compression_ratio'],
                preview_stretch_limit_ratio=1., preview_compression_limit_ratio=.999,
                strain_limits_are_material_limits=False,
                discrete_triangle_intersections=state['self_intersections'],
                intersection_scope='RENDERED_TRIANGLES_WITH_DUPLICATE_WELD_SHEETS_REMOVED',
                continuous_surface_certified=False, double_side_sealable_material_verified=False,
                appearance_geometry_passed=(error <= 1e-4 and orientation_error <= 1e-4 and gap > 1e-4 and
                                            state['self_intersections'] == 0 and
                                            state['max_stretch_ratio'] <= 1. and
                                            state['max_compression_ratio'] <= .999),
                vertex_count=len(state['vertices']), face_count=len(state['faces']),
                condition=configuration(document)['condition'], appearance_amount=configuration(document)['amount'],
                pressure_pa=None, gas_quantity=None, material_strain_acceptance=None,
                wrinkles_in_reference=False, design_pleats_are_reference=True)
    if document.template_id == STAND:
        area, normal_error = 0., 0.
        for face, owner in zip(state['faces'], state['owners']):
            if owner != 2 or not all(abs(state['vertices'][i][1]-s) < 1e-7 for i in face):
                continue
            a, b, c = (Vector(state['vertices'][i]) for i in face)
            n = (b-a).cross(c-a)
            area += n.length/2
            normal_error = max(normal_error, abs(n.normalized().dot(Vector((0, -1, 0)))-1))
        expected = document.parameters['BASE_CENTRAL_SPAN'].value*document.parameters['BASE_UNSEALED_DEPTH'].value
        result.update(base_style='RECTANGULAR_BOTTOM_WITH_SEAL_SKIRT', flat_base_area_mm2=area,
                      expected_flat_base_area_mm2=expected, flat_base_normal_error=normal_error,
                      base_plane_local_y_mm=s, support_plane_local_y_mm=0., seal_skirt_height_mm=s,
                      standing_stability_calibrated=False)
        result['appearance_geometry_passed'] &= area > 0 and abs(area-expected) < 1e-3 and normal_error < 1e-4
    return result


def mapper(document):
    if document.template_id == SPOUT:
        from . import spout
        return spout.mapper(document)
    if document.template_id == ZIPPER:
        from . import zipper
        return zipper.mapper(document)
    if document.template_id == ARC:
        from . import arc_bottom
        return arc_bottom.mapper(document)
    """The overlay uses exactly the mesh kernel, including reference pleat direction."""
    def mapped(role, vertices):
        samples = []
        pairs = list(zip(vertices, vertices[1:]))
        closed = len(vertices) > 2
        if closed:
            pairs.append((vertices[-1], vertices[0]))
        for a, b in pairs:
            count = max(1, math.ceil(math.dist(a[:2], b[:2])/2))
            samples.extend(tuple(a[k]+(b[k]-a[k])*i/count for k in (0, 1)) for i in range(count))
        if not closed:
            samples.append(vertices[-1][:2])
        owner = document.regions[role].owner_role
        w, h, g, s = dimensions(document)
        width = w if owner in ('FRONT', 'BACK', 'BOTTOM') else g
        height = g if owner == 'BOTTOM' else h
        return points(document, owner, [(max(0., min(width, x)), max(0., min(height, y))) for x, y in samples])
    return mapped
