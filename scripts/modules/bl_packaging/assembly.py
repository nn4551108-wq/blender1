# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Derived assembly intent and candidate interference diagnoses; never a second solver.

Nominal zero gap is a geometric review target, not a calibrated manufacturing clearance.
The frozen v0.1 dieline, compensation coefficient and six persistent object types are unchanged.
"""

import math

from . import folding, manufacturing, templates
from .validation import polygon


PROFILE = 'STRAIGHT_TUCK_THICKNESS_REVIEW_V1'
TOLERANCE_MM = 1e-6
CATEGORIES = {
    'CREASE_LOCAL_MODEL': ('压痕局部近似', '完整硬板在压痕附近相交；需要独立的压痕局部模型'),
    'HINGE_OUTSIDE_LOCAL_BAND': ('铰链板非局部穿透', '交叠超出压痕局部带或两侧转轴错位，必须检查装配关系'),
    'BODY_SEAM_CLOSURE': ('盒身自由边闭合', '零厚度闭合线与有厚度盒身的闭合基准尚未协调'),
    'GLUE_LAYER': ('糊口层序', '糊口应位于 LEFT 内侧；现有变换没有留出叠层位置'),
    'LID_DUST_LAYER': ('盖翼与防尘翼层序', '防尘翼应位于盖翼内侧；两片硬板仍占用同一层'),
    'INSERT_BACK_CLEARANCE': ('插舌背面净空', '插舌应进入 BACK 内侧；舌长、层位和压痕损失需要共同复核'),
    'INSERT_FRONT_CLEARANCE': ('插舌正面净空', '反插下插舌应进入 FRONT 内侧；舌长、层位和压痕损失需要共同复核'),
    'INSERT_DUST_EDGE': ('插舌与防尘翼边缘', '设计插入范围内仍有实体穿透，尚未形成边缘净空'),
    'INSERT_SIDE_CLEARANCE': ('插舌侧边净空', '插舌侧边与侧壁的厚度净空需要复核'),
    'LID_WALL_EDGE_CLEARANCE': ('盖翼与盒壁边缘', '盖翼跨距和盒壁厚度尚未统一闭合基准'),
    'DUST_WALL_EDGE_CLEARANCE': ('防尘翼与前后壁边缘', '防尘翼端部、倒角和盒壁厚度净空需要复核'),
    'GLUE_END_CLEARANCE': ('糊口端部净空', '糊口上下端与盖翼或防尘翼的局部让位需要复核'),
    'UNCLASSIFIED': ('尚未归因', '需要补充角色关系和几何证据，不能扩大豁免范围'),
}


def contract(document):
    """Versioned review policy, derived from existing roles; no persistence or material defaults."""
    if document.template_id not in templates.CARTON_TEMPLATES:
        raise ValueError('ASSEMBLY_VARIANT_UNSUPPORTED')
    glue = document.joints['GLUE_MAIN']
    if (tuple(glue.region_roles) != ('GLUE_FLAP', 'LEFT') or tuple(glue.surface_sides) != ('OUTER', 'INNER') or
            glue.metadata.get('target_side') != 'INNER'):
        raise ValueError('ASSEMBLY_GLUE_INTENT_INVALID')
    for role in ('TUCK_TOP', 'TUCK_BOTTOM'):
        if (document.regions[role].metadata.get('closure_target') != templates.tuck_target(document.template_id, role) or
                document.regions[role].metadata.get('target_side') != 'INNER'):
            raise ValueError('ASSEMBLY_INSERT_INTENT_INVALID')
    folding.tree(document)
    contacts = [{'id': glue.role, 'source': glue.region_roles[0], 'target': glue.region_roles[1],
                 'source_side': glue.surface_sides[0], 'target_side': glue.surface_sides[1], 'kind': 'SURFACE_CONTACT',
                 'target_patch': 'GLUE_FLAP translated by X_END on LEFT'}]
    stacks = [{'id': 'GLUE_LAYER', 'outside_to_inside': ['LEFT', 'GLUE_FLAP']}]
    for end in ('TOP', 'BOTTOM'):
        tuck, lid = 'TUCK_'+end, 'LID_'+end
        target = templates.tuck_target(document.template_id, tuck)
        contacts.append({'id': tuck+'_'+target, 'source': tuck, 'target': target,
                         'source_side': 'OUTER', 'target_side': 'INNER', 'kind': 'SURFACE_CONTACT',
                         'target_patch': 'Finite '+target+' face; insertion footprint must remain inside'})
        stacks.append({'id': tuck+'_LAYER', 'outside_to_inside': [target, tuck]})
        for side in ('LEFT', 'RIGHT'):
            dust = 'DUST_'+end+'_'+side
            contacts.append({'id': dust+'_LID', 'source': dust, 'target': lid,
                             'source_side': 'OUTER', 'target_side': 'INNER', 'kind': 'SURFACE_CONTACT',
                             'target_patch': 'Finite '+lid+' face; dust footprint must remain inside'})
            contacts.append({'id': tuck+'_DUST_'+side, 'source': tuck, 'target': dust,
                             'source_side': 'OUTER', 'target_side': 'INNER', 'kind': 'EDGE_CLEARANCE',
                             'target_patch': target+'-adjacent dust edge band; not a contact plane'})
        stacks.append({'id': lid+'_LAYER', 'outside_to_inside': [lid, ['DUST_'+end+'_LEFT',
                                                                     'DUST_'+end+'_RIGHT']]})
    contacts.append({'id': 'BODY_FREE_EDGE', 'source': 'FRONT', 'target': 'LEFT',
                     'source_side': 'EDGE', 'target_side': 'EDGE', 'kind': 'BODY_EDGE_CLOSURE',
                     'target_patch': 'FRONT x=0 edge and LEFT X_END free edge'})
    spec = document.extensions.get('manufacturing_spec') or manufacturing.process_catalog_defaults()
    for rule in contacts:
        rule['nominal_gap_mm'] = spec['nominal_contact_gap_mm'] if rule['kind'] == 'SURFACE_CONTACT' else None
        rule['manufacturing_clearance_mm'] = None
        rule['volume_penetration_allowed'] = False
    creases = manufacturing.profiles(document)
    configured = any(row['configured'] for row in creases.values())
    process = {'status': 'PER_HINGE_CONFIGURED' if configured else 'UNSPECIFIED',
               'line_basis': 'ONE_DESIGN_REFERENCE_PER_HINGE', 'profiles': creases,
               'material_structure': manufacturing.material(document)['structure'],
               'compressed_caliper_mm': manufacturing.material(document)['compressed_caliper_mm'],
               'processing_pass_count': None, 'track_offsets_mm': None, 'tool_width_mm': None,
               'channel_width_mm': None, 'channel_depth_mm': None, 'inside_loss_mm': None, 'outside_gain_mm': None}
    profile = 'REVERSE_TUCK_THICKNESS_REVIEW_V1' if document.template_id == templates.REVERSE_CARTON else PROFILE
    return {'profile_id': profile, 'variant_id': document.template_id, 'unit': 'mm',
            'reference_surface': 'OUTER_Z0_PAPER_TO_INNER', 'root': 'FRONT',
            'crease_axis': 'PER_HINGE_PROCESS_AXIS' if configured else 'MID_CALIPER_APPROXIMATION',
            'crease_band_radius': 'ONE_CALIPER_UNCALIBRATED', 'crease_process': process,
            'dimension_compensation': 'UNCHANGED', 'material_calibration': 'UNCALIBRATED',
            'contacts': contacts, 'layer_stacks': stacks, 'source_of_intent': 'EXISTING_REGION_AND_JOINT_ROLES'}


def classify(document, item, *, local_crease=False):
    """Role-based candidate cause; this is explicitly not proof of a manufacturing root cause."""
    pair = set(item['regions'])
    tuck = next((role for role in pair if role.startswith('TUCK_')), None)
    dust = next((role for role in pair if role.startswith('DUST_')), None)
    lid = next((role for role in pair if role.startswith('LID_')), None)
    if local_crease:
        category = 'CREASE_LOCAL_MODEL'
    elif any(pair == set(j.region_roles) for j in document.joints.values() if j.kind == 'HINGE'):
        category = 'HINGE_OUTSIDE_LOCAL_BAND'
    elif pair == {'FRONT', 'LEFT'}:
        category = 'BODY_SEAM_CLOSURE'
    elif pair == set(document.joints['GLUE_MAIN'].region_roles):
        category = 'GLUE_LAYER'
    elif tuck and 'BACK' in pair:
        category = 'INSERT_BACK_CLEARANCE'
    elif tuck and 'FRONT' in pair:
        category = 'INSERT_FRONT_CLEARANCE'
    elif tuck and dust:
        category = 'INSERT_DUST_EDGE'
    elif tuck and pair & {'LEFT', 'RIGHT'}:
        category = 'INSERT_SIDE_CLEARANCE'
    elif dust and lid:
        category = 'LID_DUST_LAYER'
    elif dust and pair & {'FRONT', 'BACK'}:
        category = 'DUST_WALL_EDGE_CLEARANCE'
    elif lid and pair & {'LEFT', 'RIGHT', 'BACK'}:
        category = 'LID_WALL_EDGE_CLEARANCE'
    elif 'GLUE_FLAP' in pair and (dust or lid):
        category = 'GLUE_END_CLEARANCE'
    else:
        category = 'UNCLASSIFIED'
    label, candidate = CATEGORIES[category]
    return {'category': category, 'category_label': label, 'candidate_cause': candidate,
            'cause_confirmed': False, 'classification_basis': 'ROLE_AND_LOCAL_SCOPE'}


def _contains(vertices, point):
    signs = [((b[0]-a[0])*(point[1]-a[1])-(b[1]-a[1])*(point[0]-a[0]))/math.dist(a, b)
             for a, b in zip(vertices, vertices[1:]+vertices[:1]) if math.dist(a, b)]
    return all(value >= -TOLERANCE_MM for value in signs) or all(value <= TOLERANCE_MM for value in signs)


def evaluate(document, solids, collision_report):
    """Measure actual surfaces and finite footprints at this pose; no corrective translations."""
    policy = contract(document)
    results = []
    penetrations = {frozenset(item['regions']) for key in ('collisions', 'allowed_overlaps', 'crease_model_overlaps')
                    for item in collision_report[key]}
    for rule in policy['contacts']:
        result = dict(rule)
        pair = frozenset((rule['source'], rule['target']))
        result['has_volume_penetration'] = pair in penetrations
        if rule['kind'] == 'SURFACE_CONTACT':
            source, target = (solids[rule[key]] for key in ('source', 'target'))
            h = source['thickness_mm']
            vertices = [folding.point(source['matrix'], (*p, 0.)) for p in polygon(document, rule['source'])]
            target_polygon = polygon(document, rule['target'])
            normal = folding.direction(target['matrix'], (0., 0., 1.))
            origin = folding.point(target['matrix'], (*target_polygon[0], h))
            gaps = [sum((p[i]-origin[i])*normal[i] for i in range(3)) for p in vertices]
            source_normal = folding.direction(source['matrix'], (0., 0., -1.))
            opposed = sum(a*b for a, b in zip(source_normal, normal))
            covered = all(_contains(target_polygon, folding.inverse_point(target['matrix'], p)) for p in vertices)
            if rule['id'] == 'GLUE_MAIN':
                shift = document.parameters['X_END'].value
                patch = [(p[0]+shift, p[1]) for p in polygon(document, rule['source'])]
                covered = covered and all(_contains(patch, folding.inverse_point(target['matrix'], p))
                                          for p in vertices)
            result.update(min_signed_gap_mm=min(gaps), max_signed_gap_mm=max(gaps),
                          opposed_normal_dot=opposed, projected_inside_target=covered)
            gap_error = max(abs(gap-rule['nominal_gap_mm']) for gap in gaps)
            result['geometric_contact_passed'] = (covered and opposed <= -1.+TOLERANCE_MM and
                                                 gap_error <= TOLERANCE_MM and
                                                 not result['has_volume_penetration'])
        elif rule['kind'] == 'BODY_EDGE_CLOSURE':
            height, end = (document.parameters[key].value for key in ('INNER_HEIGHT', 'X_END'))
            a, b = solids['FRONT']['matrix'], solids['LEFT']['matrix']
            distances = [math.dist(folding.point(a, (0., y, 0.)), folding.point(b, (end, y, 0.)))
                         for y in (0., height)]
            result['max_reference_edge_distance_mm'] = max(distances)
            result['geometric_contact_passed'] = (max(distances) <= TOLERANCE_MM and
                                                 not result['has_volume_penetration'])
        else:
            result['geometric_contact_passed'] = not result['has_volume_penetration']
        result['manufacturing_validated'] = False
        results.append(result)
    spans = []
    for parameter, left, right in (('INNER_LENGTH', 'LEFT', 'RIGHT'), ('INNER_WIDTH', 'FRONT', 'BACK'),
                                   ('INNER_HEIGHT', 'LID_BOTTOM', 'LID_TOP')):
        a, b = solids[left], solids[right]
        h = a['thickness_mm']
        normal = folding.direction(a['matrix'], (0., 0., 1.))
        other = folding.direction(b['matrix'], (0., 0., 1.))
        opposed = sum(x*y for x, y in zip(normal, other))
        start = folding.point(a['matrix'], (*polygon(document, left)[0], h))
        end = folding.point(b['matrix'], (*polygon(document, right)[0], h))
        distance = sum((end[i]-start[i])*normal[i] for i in range(3))
        valid = opposed <= -1.+TOLERANCE_MM and distance > 0.
        nominal = document.parameters[parameter].value
        spans.append({'parameter': parameter, 'regions': [left, right], 'nominal_mm': nominal,
                      'opposed_parallel_planes': valid, 'inner_plane_span_mm': distance if valid else None,
                      'nominal_error_mm': distance-nominal if valid else None,
                      'scope': 'INNER_REFERENCE_PLANES_NOT_USABLE_CAPACITY'})
    return {'contract': policy, 'measurements': results, 'inner_plane_spans': spans,
            'geometric_contacts_passed': all(row['geometric_contact_passed'] for row in results),
            'manufacturing_validated': False, 'material_calibration': 'UNCALIBRATED'}
