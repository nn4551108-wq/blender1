# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Versioned material / crease configuration in the six existing persistent objects.

THICKNESS remains the sketch's single caliper source. Tool tracks, design creases and
kinematic axes are separate. Unmeasured values are None, never inferred supplier data.
"""

from copy import deepcopy
import hashlib
import json
import math
import re

from .document import Diagnostic

MATERIAL_SCHEMA = 'PACKAGING_MATERIAL_V1'
PROCESS_SCHEMA = 'PACKAGING_PROCESSES_V1'
ID = re.compile(r'^[A-Z][A-Z0-9_]*$')
STRUCTURES = {'UNSPECIFIED', 'PAPER', 'SOLID_PAPERBOARD', 'CORRUGATED', 'LAMINATE'}
TOOL_KINDS = {'UNSPECIFIED', 'STANDARD_CREASE', 'REVERSE_CREASE', 'HALF_CUT', 'V_GROOVE'}
AXIS_MODES = {'MID_CALIPER', 'COMPRESSED_MID', 'EXPLICIT'}
OPTIONAL_POSITIVE = ('tool_width_mm', 'channel_width_mm', 'channel_depth_mm', 'bend_zone_width_mm')


def _number(value, label, *, minimum=0., optional=False, positive=False):
    if value is None and optional:
        return
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or
            value < minimum or (positive and value == 0)):
        raise ValueError('MANUFACTURING_VALUE_INVALID: '+label)


def _text(value, label, *, required=False):
    if not isinstance(value, str) or len(value) > 512 or (required and not value.strip()):
        raise ValueError('MANUFACTURING_TEXT_INVALID: '+label)


def _record(value, schema):
    if not isinstance(value, dict) or value.get('schema') != schema:
        raise ValueError('MANUFACTURING_SCHEMA_INVALID: '+schema)
    if type(value.get('revision')) is not int or value['revision'] < 1:
        raise ValueError('MANUFACTURING_REVISION_INVALID')


def material_defaults():
    return {'schema': MATERIAL_SCHEMA, 'revision': 1, 'material_id': 'MATERIAL_DEFAULT',
            'name': '未指定材料', 'structure': 'UNSPECIFIED', 'surface_grade': '',
            'caliper_parameter': 'THICKNESS', 'compressed_caliper_mm': None, 'grammage_g_m2': None,
            'flute_code': '', 'flute_direction': None, 'measurement_ref': ''}


def process_defaults(profile_id='CREASE_DEFAULT'):
    return {'profile_id': profile_id, 'revision': 1, 'name': '未指定压痕工艺',
            'design_kind': 'SINGLE_CREASE', 'design_spacing_mm': None, 'tool_kind': 'UNSPECIFIED',
            'processing_pass_count': None, 'pass_spacing_mm': None, 'processing_side': 'OUTER',
            'tool_width_mm': None, 'channel_width_mm': None, 'channel_depth_mm': None,
            'bend_zone_width_mm': None, 'inside_loss_mm': None, 'outside_gain_mm': None,
            'axis_mode': 'MID_CALIPER', 'axis_offset_mm': None, 'measurement_ref': '', 'measured_context': None}


def process_catalog_defaults():
    return {'schema': PROCESS_SCHEMA, 'revision': 1, 'default_crease_profile': None,
            'crease_profiles': {}, 'nominal_contact_gap_mm': 0.}


def material(document):
    value = deepcopy(document.extensions.get('material_layers') or material_defaults())
    value['caliper_mm'] = document.parameters['THICKNESS'].value
    value['grain_direction'] = list(document.grain_direction)
    value['configured'] = document.extensions.get('material_layers') is not None
    return value


def context_fingerprint(document):
    value = material(document)
    raw = json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))
    return hashlib.sha256(raw.encode('utf-8')).hexdigest()


def evidence_fingerprint(document, value):
    """Evidence belongs to the material AND the actual tooling/axis settings, not a profile's label."""
    process = {key: value[key] for key in process_defaults()
               if key not in {'profile_id', 'revision', 'name', 'measurement_ref', 'measured_context'}}
    raw = json.dumps({'material': context_fingerprint(document), 'process': process},
                     sort_keys=True, allow_nan=False, separators=(',', ':'))
    return hashlib.sha256(raw.encode('utf-8')).hexdigest()


def profile(document, joint):
    spec = document.extensions.get('manufacturing_spec') or process_catalog_defaults()
    key = joint.metadata.get('crease_profile_id', spec['default_crease_profile'])
    value = deepcopy(spec['crease_profiles'][key] if key is not None else process_defaults())
    value['configured'] = key is not None
    value['joint_role'] = joint.role
    value['evidence_applicable'] = (bool(value['measurement_ref']) and
                                    value['measured_context'] == evidence_fingerprint(document, value))
    h = document.parameters['THICKNESS'].value
    mode = value['axis_mode']
    compressed = material(document)['compressed_caliper_mm']
    value['effective_axis_offset_mm'] = (h/2 if mode == 'MID_CALIPER' else
                                         compressed/2 if mode == 'COMPRESSED_MID' and compressed is not None else
                                         value['axis_offset_mm'] if mode == 'EXPLICIT' else None)
    value['geometry_supported'] = (value['design_kind'] == 'SINGLE_CREASE' and
                                    value['tool_kind'] in {'UNSPECIFIED', 'STANDARD_CREASE'} and
                                    value['effective_axis_offset_mm'] is not None)
    count, spacing = value['processing_pass_count'], value['pass_spacing_mm']
    value['track_offsets_mm'] = ([0.] if count == 1 else [-spacing/2, spacing/2] if count == 2 else None)
    return value


def profiles(document):
    return {joint.role: profile(document, joint) for joint in document.joints.values() if joint.kind == 'HINGE'}


def validate(document):
    card = document.extensions.get('material_layers')
    spec = document.extensions.get('manufacturing_spec')
    if card is None and spec is None:
        if any('crease_profile_id' in joint.metadata for joint in document.joints.values()):
            raise ValueError('CREASE_PROFILE_REFERENCE_INVALID')
        return
    if 'THICKNESS' not in document.parameters:
        raise ValueError('MANUFACTURING_CARTON_ONLY')
    h = document.parameters['THICKNESS'].value
    _number(h, 'THICKNESS', positive=True)
    if card is not None:
        _record(card, MATERIAL_SCHEMA)
        if set(card) != set(material_defaults()):
            raise ValueError('MATERIAL_FIELDS_INVALID')
        if not isinstance(card['material_id'], str) or not ID.fullmatch(card['material_id']):
            raise ValueError('MATERIAL_ID_INVALID')
        if (not isinstance(card['structure'], str) or card['structure'] not in STRUCTURES or
                card['caliper_parameter'] != 'THICKNESS'):
            raise ValueError('MATERIAL_STRUCTURE_OR_CALIPER_BINDING_INVALID')
        for key in ('name', 'surface_grade', 'flute_code', 'measurement_ref'):
            _text(card[key], key, required=key == 'name')
        for key in ('compressed_caliper_mm', 'grammage_g_m2'):
            _number(card[key], key, optional=True, positive=True)
        if card['compressed_caliper_mm'] is not None and card['compressed_caliper_mm'] > h+1e-7:
            raise ValueError('COMPRESSED_CALIPER_EXCEEDS_NOMINAL')
        direction = card['flute_direction']
        if direction is not None:
            if not isinstance(direction, (list, tuple)) or len(direction) != 2:
                raise ValueError('FLUTE_DIRECTION_INVALID')
            for x in direction:
                if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
                    raise ValueError('FLUTE_DIRECTION_INVALID')
            if math.hypot(*direction) < 1e-8:
                raise ValueError('FLUTE_DIRECTION_INVALID')
        if card['structure'] != 'CORRUGATED' and (card['flute_code'] or direction is not None):
            raise ValueError('FLUTE_REQUIRES_CORRUGATED_STRUCTURE')
    if spec is None:
        if any('crease_profile_id' in joint.metadata for joint in document.joints.values()):
            raise ValueError('CREASE_PROFILE_REFERENCE_INVALID')
        return
    _record(spec, PROCESS_SCHEMA)
    if set(spec) != set(process_catalog_defaults()) or not isinstance(spec['crease_profiles'], dict):
        raise ValueError('PROCESS_CATALOG_INVALID')
    _number(spec['nominal_contact_gap_mm'], 'nominal_contact_gap_mm')
    catalog = spec['crease_profiles']
    if len(catalog) > 64:
        raise ValueError('CREASE_PROFILE_BUDGET_EXCEEDED')
    default = spec['default_crease_profile']
    if default is not None and (not isinstance(default, str) or default not in catalog):
        raise ValueError('CREASE_DEFAULT_REFERENCE_INVALID')
    for key, value in catalog.items():
        if not isinstance(value, dict) or set(value) != set(process_defaults()):
            raise ValueError('CREASE_PROFILE_FIELDS_INVALID')
        if not isinstance(key, str) or not ID.fullmatch(key) or value['profile_id'] != key:
            raise ValueError('CREASE_PROFILE_ID_INVALID')
        if type(value['revision']) is not int or value['revision'] < 1:
            raise ValueError('CREASE_PROFILE_REVISION_INVALID')
        for field in ('name', 'measurement_ref'):
            _text(value[field], field, required=field == 'name')
        if (not isinstance(value['design_kind'], str) or
                value['design_kind'] not in {'SINGLE_CREASE', 'DOUBLE_CREASE'} or
                not isinstance(value['tool_kind'], str) or value['tool_kind'] not in TOOL_KINDS):
            raise ValueError('CREASE_PROCESS_KIND_INVALID')
        if (not isinstance(value['axis_mode'], str) or value['axis_mode'] not in AXIS_MODES or
                not isinstance(value['processing_side'], str) or value['processing_side'] not in {'OUTER', 'INNER'}):
            raise ValueError('CREASE_AXIS_OR_PROCESSING_SIDE_INVALID')
        count = value['processing_pass_count']
        if count is not None and (type(count) is not int or count not in (1, 2)):
            raise ValueError('CREASE_PASS_COUNT_INVALID')
        for field in (*OPTIONAL_POSITIVE, 'design_spacing_mm', 'pass_spacing_mm'):
            _number(value[field], field, optional=True, positive=True)
        for field in ('inside_loss_mm', 'outside_gain_mm', 'axis_offset_mm'):
            _number(value[field], field, optional=True)
        if (value['design_kind'] == 'DOUBLE_CREASE') != (value['design_spacing_mm'] is not None):
            raise ValueError('DOUBLE_DESIGN_REQUIRES_SPACING')
        if (count == 2) != (value['pass_spacing_mm'] is not None):
            raise ValueError('DOUBLE_PASS_REQUIRES_SPACING')
        if (value['axis_mode'] == 'EXPLICIT') != (value['axis_offset_mm'] is not None):
            raise ValueError('EXPLICIT_AXIS_REQUIRES_OFFSET')
        if value['axis_offset_mm'] is not None and value['axis_offset_mm'] > h+1e-7:
            raise ValueError('CREASE_AXIS_OUTSIDE_CURRENT_PAPER_LAYER')
        if value['axis_mode'] == 'COMPRESSED_MID' and material(document)['compressed_caliper_mm'] is None:
            raise ValueError('COMPRESSED_AXIS_REQUIRES_MEASURED_CALIPER')
        if (value['channel_width_mm'] is not None and value['tool_width_mm'] is not None and
                value['channel_width_mm'] <= value['tool_width_mm']):
            raise ValueError('CREASE_CHANNEL_MUST_EXCEED_TOOL_WIDTH')
        stamp = value['measured_context']
        valid_stamp = stamp is None or (isinstance(stamp, str) and re.fullmatch('[0-9a-f]{64}', stamp) is not None)
        if not valid_stamp or bool(stamp) != bool(value['measurement_ref']):
            raise ValueError('CREASE_MEASUREMENT_CONTEXT_INVALID')
    for joint in document.joints.values():
        key = joint.metadata.get('crease_profile_id')
        if key is not None and (not isinstance(key, str) or joint.kind != 'HINGE' or key not in catalog):
            raise ValueError('CREASE_PROFILE_REFERENCE_INVALID')


def with_material(document, changes):
    result = deepcopy(document)
    old = result.extensions.get('material_layers')
    value = deepcopy(old or material_defaults())
    if changes.keys()-value.keys() or {'schema', 'revision', 'caliper_parameter'} & changes.keys():
        raise ValueError('MATERIAL_EDIT_FIELDS_INVALID')
    value.update(deepcopy(changes))
    if old is not None and value != old:
        value['revision'] += 1
    result.extensions['material_layers'] = value
    validate(result)
    return result


def with_process(document, changes, target='ALL', *, nominal_contact_gap_mm=None):
    result = deepcopy(document)
    spec = deepcopy(result.extensions.get('manufacturing_spec') or process_catalog_defaults())
    if target != 'ALL' and (target not in result.joints or result.joints[target].kind != 'HINGE'):
        raise ValueError('CREASE_TARGET_INVALID')
    key = 'CREASE_DEFAULT' if target == 'ALL' else 'PROCESS_'+target
    old = spec['crease_profiles'].get(key)
    source = (profile(result, result.joints[target]) if target != 'ALL' else
              spec['crease_profiles'].get(spec['default_crease_profile'], process_defaults()))
    value = deepcopy(old or {k: source[k] for k in process_defaults()})
    if old is None:
        value['revision'] = 1
    if changes.keys()-value.keys() or {'profile_id', 'revision', 'measured_context'} & changes.keys():
        raise ValueError('CREASE_EDIT_FIELDS_INVALID')
    value.update(deepcopy(changes))
    value['profile_id'] = key
    if 'measurement_ref' in changes:
        value['measured_context'] = evidence_fingerprint(result, value) if value['measurement_ref'] else None
    if old is not None and value != old:
        value['revision'] += 1
    spec['crease_profiles'][key] = value
    if target == 'ALL':
        spec['default_crease_profile'] = key
        # Explicit overrides remain explicit; the default editor must not erase them.
    else:
        result.joints[target].metadata['crease_profile_id'] = key
    if nominal_contact_gap_mm is not None:
        spec['nominal_contact_gap_mm'] = nominal_contact_gap_mm
    if result.extensions.get('manufacturing_spec') is not None:
        spec['revision'] += 1
    result.extensions['manufacturing_spec'] = spec
    validate(result)
    return result


def inherit_process(document, target):
    if target not in document.joints or document.joints[target].kind != 'HINGE':
        raise ValueError('CREASE_TARGET_INVALID')
    result = deepcopy(document)
    old = result.joints[target].metadata.pop('crease_profile_id', None)
    spec = result.extensions.get('manufacturing_spec')
    if spec is not None and old is not None:
        # An abandoned per-hinge offset must not prevent a later material/caliper change.
        used = {joint.metadata.get('crease_profile_id') for joint in result.joints.values()}
        if old != spec['default_crease_profile'] and old not in used:
            spec['crease_profiles'].pop(old, None)
        spec['revision'] += 1
    validate(result)
    return result


def axis_offsets(document):
    validate(document)
    values = profiles(document)
    unsupported = [role for role, value in values.items() if not value['geometry_supported']]
    if unsupported:
        raise ValueError('CREASE_GEOMETRY_NOT_IMPLEMENTED: '+', '.join(unsupported))
    return {role: value['effective_axis_offset_mm'] for role, value in values.items()}


def diagnostics(document):
    if all(document.extensions.get(key) is None for key in ('material_layers', 'manufacturing_spec')):
        return []
    result = []
    if material(document)['structure'] == 'UNSPECIFIED':
        result.append(Diagnostic('MATERIAL_STRUCTURE_UNSPECIFIED', 'WARNING', '尚未指定材料结构',
                                 source='MANUFACTURING'))
    for role, value in profiles(document).items():
        if not value['geometry_supported']:
            result.append(Diagnostic('CREASE_GEOMETRY_NOT_IMPLEMENTED', 'WARNING',
                                     '此工艺可保存，尚无对应厚度几何；不能按单铰链冒充仿真', (role,),
                                     source='MANUFACTURING'))
        if value['measurement_ref'] and not value['evidence_applicable']:
            result.append(Diagnostic('CREASE_MEASUREMENT_STALE', 'WARNING',
                                     '材料、纸厚、方向或工艺已变；原测量记录不再适用', (role,), source='MANUFACTURING'))
    result.append(Diagnostic('MANUFACTURING_MODEL_UNCALIBRATED', 'WARNING',
                             '配置不是材料本构或压痕力学标定；内损外增尚未驱动刀模补偿', source='MANUFACTURING'))
    return result


def readiness(document, report, t):
    """Separate kinematic evidence from material mechanics; never use an allowlist as acceptance."""
    rows = profiles(document)
    spec = document.extensions.get('manufacturing_spec') or process_catalog_defaults()
    measured = all(row['evidence_applicable'] for row in rows.values())
    path = report.get('path', {})
    path_matches = False
    critical_matches = False
    if 'finite_crease' in report:
        from . import finite_crease
        path_matches = (path.get('source_fingerprint') == finite_crease.fingerprint(document) and
                        path.get('path_id') == finite_crease.PATH_VERSION and
                        path.get('model_version') == finite_crease.MODEL_VERSION and
                        path.get('sampling_complete', False))
        sweep = path.get('continuous', {})
        critical_matches = (path_matches and sweep.get('method') == finite_crease.SWEEP_VERSION and
                            sweep.get('source_fingerprint') == finite_crease.fingerprint(document) and
                            sweep.get('path_id') == finite_crease.PATH_VERSION and
                            sweep.get('model_version') == finite_crease.MODEL_VERSION and
                            sweep.get('critical_pairs_proven', False))
    checks = [
        ('MATERIAL_DEFINED', material(document)['configured'] and material(document)['structure'] != 'UNSPECIFIED'),
        ('CREASES_CONFIGURED', all(row['configured'] and row['tool_kind'] != 'UNSPECIFIED' for row in rows.values())),
        ('CREASE_GEOMETRY_SUPPORTED', all(row['geometry_supported'] for row in rows.values())),
        ('FINAL_POSE', abs(t-1.) < 1e-8),
        ('NO_PHYSICAL_PENETRATION', report['physical_penetration_pairs'] == 0),
        ('CONTACTS_SATISFIED', report['assembly']['geometric_contacts_passed']),
        ('NOMINAL_INNER_DIMENSIONS', all(row['opposed_parallel_planes'] and
                                         row.get('max_plane_span_residual_mm', abs(row['nominal_error_mm'] or 0)) <= 1e-4
                                         for row in report['assembly']['inner_plane_spans'])),
        ('FINITE_CREASE_MODEL', 'finite_crease' in report),
        ('LAYER_PLACEMENT_SOLVED', 'finite_crease' in report and report['assembly']['geometric_contacts_passed']),
        ('FOLD_PATH_CHECKED', path_matches and path.get('sampled_passed', False)),
    ]
    return {'scope': 'THICKNESS_ASSEMBLY_READINESS_V1', 'checks': [{'code': k, 'passed': bool(v)} for k, v in checks],
            'kinematic_assembly_ready': all(value for _key, value in checks), 'measured_records_applicable': measured,
            'final_geometric_assembly_ready': all(value for key, value in checks
                                                   if key not in {'FOLD_PATH_CHECKED', 'MATERIAL_DEFINED'}),
            'sampled_fold_path_ready': path_matches and path.get('sampled_passed', False),
            'critical_pairs_continuous_ready': critical_matches,
            'continuous_fold_path_ready': False,
            'constitutive_material_model': False, 'calibrated_physics_ready': False,
            'nominal_contact_gap_mm': spec['nominal_contact_gap_mm'],
            'not_yet_modeled': (['CONSTITUTIVE_MATERIAL', 'SPRINGBACK_FORCE_FRICTION', 'CONTINUOUS_COLLISION']
                                if 'finite_crease' in report else
                                ['CREASE_COMPRESSION_BENDING', 'LAYER_CONTACT_SOLVE', 'CONTINUOUS_COLLISION']),
            'manufacturing_validated': False}
