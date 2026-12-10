# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Adapter to stored sketches and the existing native constraint/expression solver."""

import array
from copy import deepcopy
import hashlib
import json
from uuid import uuid4

import bpy

from .document import Diagnostic, Document
from . import compensation, easy_open, structures, templates
from .validation import near, validate

DOCUMENT_KEY = 'packaging_document_v01'
OBJECT_ID_KEY = 'packaging_object_id'
OWNER_ROLE_KEY = 'packaging_owner_role'
SKETCH_ID_KEY = 'packaging_sketch_id'


def group(obj):
    system = obj.data.bl_system_properties_get()
    if system is None or 'sketch_solver' not in system:
        raise ValueError('REFERENCE_INVALID: object has no stored sketch')
    return system['sketch_solver']


def _array(target, key, values, code='i'):
    if key in target:
        del target[key]
    target[key] = array.array(code, values)


def _strings(values):
    result = []
    for value in values:
        raw = value.encode('ascii')
        if len(raw) > 63:
            raise ValueError('Expression or dimension name exceeds 63 bytes: ' + value)
        result.extend(raw + b'\0'*(64-len(raw)))
    return result


def _string_values(values):
    raw = list(values)
    return [bytes(raw[index:index+64]).split(b'\0', 1)[0].decode('ascii')
            for index in range(0, len(raw), 64)]


def _local_context(context, obj):
    return context.temp_override(object=obj, active_object=obj, selected_objects=[obj], selected_editable_objects=[obj])


def _definition(spec, document):
    """Seed plus construction vertices; constraints are assigned before the real solve."""
    points = list(spec['points'])
    from . import mounted, spout
    compact = easy_open.selected(document) is not None or document.template_id == structures.MAILER or mounted.selected(document) or spout.selected(document)
    lines = ['point 0 0 fixed']
    seed_format = 'point {:.3g} {:.3g}' if compact else 'point {:.9g} {:.9g}'
    lines.extend(seed_format.format(p[2], p[3]) for p in points)
    # Parameter carriers use X for both mm values and dimensionless coefficients.
    lines.extend('point {:.9g} 0 locky'.format(parameter.value) for parameter in document.parameters.values())
    lines.extend('line {:d} {:d}'.format(start+1, end+1) for _role, start, end in spec['lines'])
    vertex_format = 'vertex {:d}' if compact else 'vertex {:d} construct'
    lines.extend(vertex_format.format(index) for index in range(1+len(points)+len(document.parameters)))
    definition = '\n'.join(lines)
    if len(definition.encode('utf8')) >= 8192:
        raise ValueError('SKETCH_DEFINITION_BUDGET_EXCEEDED')
    return definition


def _constraints(target, spec, document):
    count = len(spec['lines'])
    # Compact initialization omits the long text flag; the same native construction bit
    # is assigned before solving. This changes seeds only, never solved coordinates.
    from . import mounted, spout
    if easy_open.selected(document) or document.template_id == structures.MAILER or mounted.selected(document) or spout.selected(document):
        flags = list(target['ent_flag'])
        flags[count:] = [flag | 1 for flag in flags[count:]]
        _array(target, 'ent_flag', flags)
    origin = count  # The first construction vertex is the fixed origin.
    rows = []
    for index, parameter in enumerate(document.parameters.values()):
        entity = count + 1 + len(spec['points']) + index
        rows.append((parameter.sketch_name, parameter.expression, entity, 256, parameter.value))
    for index, point in enumerate(spec['points']):
        entity = count + 1 + index
        rows.append(('vx{:03d}'.format(index), point[0], entity, 256, point[2]))
        rows.append(('vy{:03d}'.format(index), point[1], entity, 512, point[3]))
    target['constraints_num'] = len(rows)
    for key, values in (
        ('con_type', [0]*len(rows)), ('con_flag', [row[3] for row in rows]),
        ('con_a', [origin]*len(rows)), ('con_b', [row[2] for row in rows]),
        ('con_suba', [0]*len(rows)), ('con_subb', [0]*len(rows)), ('con_pad', [0]*len(rows)),
    ):
        _array(target, key, values)
    _array(target, 'con_value', [row[4] for row in rows], 'f')
    _array(target, 'con_names', _strings(row[0] for row in rows))
    _array(target, 'con_expr', _strings(row[1] for row in rows))


def _solve(context, obj):
    with _local_context(context, obj):
        result = bpy.ops.curve.sketch_solve()
    if result != {'FINISHED'}:
        raise ValueError('SKETCH_SOLVE_FAILED: ' + obj.name)
    if any(flag & 8 for flag in group(obj).get('con_flag', ())):
        raise ValueError('SKETCH_CONSTRAINT_CONFLICT: ' + obj.name)


def _read_parameters(target, document):
    names = _string_values(target['con_names'])
    values = dict(zip(names, target['con_value']))
    for parameter in document.parameters.values():
        parameter.value = float(values[parameter.sketch_name])


def _snapshot(obj):
    target = group(obj)
    required = ('ent_uid', 'ent_type', 'ent_p0', 'ent_p1', 'ent_flag')
    count = target['entities_num']
    if any(len(target.get(key, ())) != count for key in required):
        raise ValueError('Stored sketch has inconsistent entity arrays')
    coordinates = list(target['points_co'])
    uids = list(target['ent_uid'])
    if len(set(uids)) != len(uids):
        raise ValueError('Duplicate sketch entity UID')
    result = {}
    for index, uid in enumerate(uids):
        if target['ent_type'][index] != 1:
            continue
        a, b = target['ent_p0'][index], target['ent_p1'][index]
        if min(a, b) < 0 or max(a, b)*2+1 >= len(coordinates):
            raise ValueError('Stored sketch line has invalid point references')
        result[int(uid)] = (tuple(coordinates[2*a:2*a+2]), tuple(coordinates[2*b:2*b+2]),
                            int(target['ent_flag'][index]))
    return result


def _curve_digest(obj):
    records = []
    for spline in obj.data.splines:
        records.append((spline.type, spline.order_u, spline.use_cyclic_u,
                        [list(point.co) for point in spline.points],
                        [(list(point.co), list(point.handle_left), list(point.handle_right))
                         for point in spline.bezier_points]))
    return hashlib.sha256(json.dumps(records, allow_nan=False).encode('ascii')).hexdigest()


def _bind_sources(document, objects):
    document.sketch_bindings = {
        role: {'sketch_id': obj.data[SKETCH_ID_KEY], 'curve_digest': _curve_digest(obj)}
        for role, obj in objects.items()
    }


def attach(root, document):
    root[DOCUMENT_KEY] = document.dumps()


def load(root):
    if root is None or DOCUMENT_KEY not in root:
        raise ValueError('活动对象没有包装文档')
    return Document.loads(root[DOCUMENT_KEY])


def root_for(context):
    obj = context.active_object
    if obj is not None and DOCUMENT_KEY in obj:
        return obj
    if obj is not None and OBJECT_ID_KEY in obj:
        candidates = [item for item in context.scene.objects if DOCUMENT_KEY in item
                      and item.get(OBJECT_ID_KEY) == obj.get(OBJECT_ID_KEY)]
        if len(candidates) == 1:
            return candidates[0]
    return None


def owners(root, document=None):
    document = document or load(root)
    found = {}
    for obj in bpy.context.scene.objects:
        if obj.get(OBJECT_ID_KEY) == document.object_id and OWNER_ROLE_KEY in obj:
            role = obj[OWNER_ROLE_KEY]
            if role in found:
                raise ValueError('AMBIGUOUS_OWNER: ' + role)
            found[role] = obj
    return found


def _synchronize(document, bundle, objects):
    snapshots = {role: _snapshot(obj) for role, obj in objects.items()}
    for owner, spec in bundle['owners'].items():
        target = group(objects[owner])
        for index, (role, _start, _end) in enumerate(spec['lines']):
            uid = int(target['ent_uid'][index])
            boundary = document.boundaries[role]
            start, end, _flag = snapshots[owner][uid]
            boundary.start_mm, boundary.end_mm = start, end
            boundary.entity_uids = (uid,)
            boundary.sketch_id = objects[owner].data[SKETCH_ID_KEY]
    _synchronize_existing(document, objects)
    _bind_sources(document, objects)
    document.status = 'SOLVED_2D'
    document.diagnostics = validate(document)
    if any(issue.severity == 'ERROR' for issue in document.diagnostics):
        raise ValueError('; '.join(issue.code + ': ' + issue.message for issue in document.diagnostics
                                   if issue.severity == 'ERROR'))


def create(context, template_id, overrides=None, object_id=None, make_preview=True, *, compensation_profile=None,
           easy_open_profile=None):
    from . import preview
    with preview.suspended():
        root, document = _create(context, template_id, overrides, object_id, compensation_profile=compensation_profile,
                                 easy_open_profile=easy_open_profile)
        root[preview.ENABLED] = make_preview
        try:
            if make_preview:
                if structures.selected(document) or compensation.selected(document):
                    preview.register()
                    root.packaging_use_thickness = True
                shown = preview.ensure(root, document)
                if shown is not None:
                    shown.select_set(True)
        except Exception:
            for obj in list(context.scene.objects):
                if obj.get(OBJECT_ID_KEY) == document.object_id:
                    data = obj.data
                    bpy.data.objects.remove(obj, do_unlink=True)
                    if data and data.users == 0:
                        (bpy.data.curves if isinstance(data, bpy.types.Curve) else bpy.data.meshes).remove(data)
            raise
        return root, document


def _create(context, template_id, overrides=None, object_id=None, *, compensation_profile=None, easy_open_profile=None):
    if context.mode != 'OBJECT':
        raise ValueError('请先结束当前草图并切换到对象模式')
    bundle = templates.make(template_id, overrides, object_id, compensation_profile=compensation_profile,
                            easy_open_profile=easy_open_profile)
    document = bundle['document']
    if any(obj.get(OBJECT_ID_KEY) == document.object_id for obj in context.scene.objects):
        raise ValueError('Packaging object ID already exists in this scene')
    objects = {}
    try:
        for owner, spec in bundle['owners'].items():
            result = bpy.ops.curve.sketch_add(definition=_definition(spec, document), resolution=12,
                                             location=(0, 0, 0), rotation=(0, 0, 0))
            if result != {'FINISHED'}:
                raise ValueError('Could not create packaging sketch')
            obj = context.view_layer.objects.active
            objects[owner] = obj
            from . import connections, softbag, tube
            obj.name = (connections.LABELS[template_id] if template_id in connections.TEMPLATES else
                        tube.LABEL if template_id == tube.TEMPLATE else
                        softbag.LABELS[template_id] if template_id in softbag.TEMPLATES else
                        '套盒' if template_id == structures.SLEEVE else
                        '四角糊合托盘' if template_id == structures.TRAY else
                        '卷折侧壁邮寄盒' if template_id == structures.MAILER else
                        '反插口盒' if template_id == templates.REVERSE_CARTON else
                        '直插口盒' if template_id == templates.CARTON else '三边封') + '_' + owner
            obj[OBJECT_ID_KEY] = document.object_id
            obj[OWNER_ROLE_KEY] = owner
            obj.data[SKETCH_ID_KEY] = uuid4().hex
            # Sketch-space numbers remain mm, independent of the scene's unit scale.
            meters_per_unit = context.scene.unit_settings.scale_length
            obj.scale = (0.001/meters_per_unit,)*3
            obj.location = (spec['display_offset_mm'][0]*obj.scale.x, 0, 0)
            _constraints(group(obj), spec, document)
            _solve(context, obj)
        _read_parameters(group(next(iter(objects.values()))), document)
        _synchronize(document, bundle, objects)
        root = next(iter(objects.values()))
        attach(root, document)
        for obj in context.selected_objects:
            obj.select_set(False)
        for obj in objects.values():
            obj.select_set(True)
        context.view_layer.objects.active = root
        return root, document
    except Exception:
        for obj in objects.values():
            data = obj.data
            bpy.data.objects.remove(obj, do_unlink=True)
            if data.users == 0:
                bpy.data.curves.remove(data)
        raise


def validate_references(document, objects):
    issues = []
    snapshots = {}
    for owner, obj in objects.items():
        try:
            if obj.type != 'CURVE' or obj.data is None:
                raise ValueError('Packaging owner is not a sketch curve')
            if obj.data.users > 1:
                issues.append(Diagnostic('REFERENCE_SHARED_SKETCH', 'ERROR', '草图数据被多个对象共享，请先独立化几何数据',
                                         (owner,), source='REFERENCE'))
            snapshots[owner] = _snapshot(obj)
            binding = document.sketch_bindings.get(owner, {})
            if not binding or obj.data.get(SKETCH_ID_KEY) != binding.get('sketch_id'):
                issues.append(Diagnostic('REFERENCE_SKETCH_REPLACED', 'ERROR', '几何数据已替换，不能复用另一草图的 UID',
                                         (owner,), source='REFERENCE'))
            if _curve_digest(obj) != binding.get('curve_digest'):
                issues.append(Diagnostic('REFERENCE_DISPLAY_CHANGED', 'ERROR', '曲线已直接编辑、删除或拆分；需核对草图引用',
                                         (owner,), source='REFERENCE'))
            target = group(obj)
            names = _string_values(target.get('con_names', ()))
            expressions = _string_values(target.get('con_expr', ()))
            if len(names) != len(set(names)) or len(names) != target['constraints_num']:
                raise ValueError('Native sketch dimension names are inconsistent')
            indexes = {name: index for index, name in enumerate(names)}
            spec = templates.make(document.template_id, compensation_profile=compensation.selected(document),
                                  easy_open_profile=easy_open.selected(document))['owners'][owner]
            wanted = {parameter.sketch_name: parameter.expression for parameter in document.parameters.values()}
            for index, point in enumerate(spec['points']):
                wanted['vx{:03d}'.format(index)] = point[0]
                wanted['vy{:03d}'.format(index)] = point[1]
            if (set(indexes) != set(wanted) or len(expressions) != len(names) or
                    any(expressions[indexes[name]] != expression for name, expression in wanted.items())):
                issues.append(Diagnostic('SKETCH_EXPRESSION_DRIFT', 'ERROR', '草图表达式与冻结模板不一致',
                                         (owner,), source='REFERENCE'))
            for parameter in document.parameters.values():
                if parameter.sketch_name not in indexes:
                    continue
                if not near((target['con_value'][indexes[parameter.sketch_name]],), (parameter.value,)):
                    issues.append(Diagnostic('SKETCH_PARAMETER_DRIFT', 'ERROR', '草图尺寸与文档不一致：' + parameter.role,
                                             (owner, parameter.role), source='REFERENCE'))
        except (ValueError, KeyError, TypeError, IndexError) as error:
            issues.append(Diagnostic('REFERENCE_INVALID', 'ERROR', str(error), (owner,), source='REFERENCE'))
    for boundary in document.boundaries.values():
        snapshot = snapshots.get(boundary.owner_role)
        role = (boundary.role,)
        if snapshot is None or not boundary.entity_uids or any(uid not in snapshot for uid in boundary.entity_uids):
            issues.append(Diagnostic('REFERENCE_INVALID', 'ERROR', '草图实体已删除、拆分或引用失效', role,
                                     boundary.start_mm, 'REFERENCE'))
            continue
        # v0.1 rejects splits instead of guessing a remap, even if the old UID survives on one half.
        if len(boundary.entity_uids) != 1:
            issues.append(Diagnostic('REFERENCE_INVALID', 'ERROR', 'v0.1 不自动推断拆分曲线', role,
                                     boundary.start_mm, 'REFERENCE'))
            continue
        start, end, flag = snapshot[boundary.entity_uids[0]]
        if objects[boundary.owner_role].data.get(SKETCH_ID_KEY) != boundary.sketch_id:
            issues.append(Diagnostic('REFERENCE_SKETCH_REPLACED', 'ERROR', '边界来自另一份草图', role,
                                     start, 'REFERENCE'))
        unchanged = ((near(start, boundary.start_mm) and near(end, boundary.end_mm)) or
                     (near(end, boundary.start_mm) and near(start, boundary.end_mm)))
        if flag & (1 | 32768) or not unchanged:
            issues.append(Diagnostic('REFERENCE_GEOMETRY_CHANGED', 'ERROR', '实体 UID 仍在，但端点或几何角色已变更',
                                     role, start, 'REFERENCE'))
        elif any(uid not in boundary.entity_uids and ((near(start, a) and near(end, b)) or
                                                     (near(start, b) and near(end, a)))
                 for uid, (a, b, _flag) in snapshot.items()):
            issues.append(Diagnostic('REFERENCE_AMBIGUOUS', 'ERROR', '重合线段导致引用歧义', role,
                                     start, 'REFERENCE'))
    return issues


def check(root, persist=True):
    document = load(root)
    try:
        objects = owners(root, document)
        references = validate_references(document, objects)
    except ValueError as error:
        references = [Diagnostic('REFERENCE_INVALID', 'ERROR', str(error), source='REFERENCE')]
    from . import drawer
    document.diagnostics = validate(document) + references + drawer.validate_links(document)
    if persist:
        attach(root, document)
    return document


def recalculate(context, root, overrides=None, *, configuration=None):
    from . import preview
    with preview.suspended():
        result = _recalculate(context, root, overrides, configuration=configuration)
    preview.redraw()
    return result


def _recalculate(context, root, overrides=None, *, configuration=None):
    from . import folding, preview
    document = check(root, persist=False)
    from . import drawer
    if drawer.related(document):
        raise ValueError('DRAWER_PAIR_RECALCULATE_REQUIRED: edit the linked components together')
    if any(issue.severity == 'ERROR' for issue in document.diagnostics):
        raise ValueError('REFERENCE_INVALID: 先修复结构或草图引用；重算不会覆盖已修改的曲线')
    changes = dict(overrides or {})
    primary = {role: parameter.value for role, parameter in document.parameters.items() if not parameter.expression}
    if changes.keys() - primary.keys():
        raise ValueError('只能编辑命名驱动尺寸')
    primary.update(changes)
    bundle = templates.make(document.template_id, primary, document.object_id,
                            compensation_profile=compensation.selected(document),
                            easy_open_profile=easy_open.selected(document))
    candidate = folding.prepare(document) if root.get(preview.ENABLED, True) else deepcopy(document)
    original_json = root[DOCUMENT_KEY]
    for name, value in changes.items():
        candidate.parameters[name].value = float(value)
    for name, parameter in bundle['document'].parameters.items():
        if candidate.parameters[name].expression != parameter.expression:
            raise ValueError('模板派生表达式已变更；需要显式迁移版本')
    objects = owners(root, document)
    backups = {role: obj.data.copy() for role, obj in objects.items()}
    positions = {role: obj.location.copy() for role, obj in objects.items()}
    try:
        for obj in objects.values():
            target = group(obj)
            names = _string_values(target['con_names'])
            values = list(target['con_value'])
            expressions = _string_values(target['con_expr'])
            for parameter in candidate.parameters.values():
                index = names.index(parameter.sketch_name)
                values[index] = parameter.value
                expressions[index] = parameter.expression
            _array(target, 'con_value', values, 'f')
            _array(target, 'con_expr', _strings(expressions))
            _solve(context, obj)
        _read_parameters(group(next(iter(objects.values()))), candidate)
        _synchronize_existing(candidate, objects)
        compensation.synchronize(candidate)
        _bind_sources(candidate, objects)
        if configuration is not None:
            candidate = configuration(candidate)
        candidate.diagnostics = validate(candidate)
        if any(issue.severity == 'ERROR' for issue in candidate.diagnostics):
            raise ValueError('; '.join(issue.code for issue in candidate.diagnostics if issue.severity == 'ERROR'))
        attach(root, candidate)
        if root.get(preview.ENABLED, True):
            preview.configuration_changed(root, candidate)
    except Exception:
        root[DOCUMENT_KEY] = original_json
        for role, obj in objects.items():
            failed = obj.data
            obj.data = backups.pop(role)
            obj.location = positions[role]
            if failed.users == 0:
                bpy.data.curves.remove(failed)
        raise
    finally:
        for data in backups.values():
            if data.users == 0:
                bpy.data.curves.remove(data)
    return candidate


def configure_manufacturing(context, root, *, material_changes=None, thickness_mm=None,
                            process_changes=None, target='ALL', contact_gap_mm=None, inherit=False):
    from . import folding, manufacturing, preview
    document = check(root, persist=False)
    if document.template_id not in templates.CARTON_TEMPLATES:
        raise ValueError('MANUFACTURING_CARTON_ONLY')
    if any(issue.severity == 'ERROR' for issue in document.diagnostics):
        raise ValueError('REFERENCE_INVALID: 配置前必须修复草图引用')

    def edit(candidate):
        if material_changes is not None:
            candidate = manufacturing.with_material(candidate, material_changes)
        if process_changes is not None:
            candidate = manufacturing.with_process(candidate, process_changes, target,
                                                    nominal_contact_gap_mm=contact_gap_mm)
        if inherit:
            candidate = manufacturing.inherit_process(candidate, target)
        return candidate

    driving = {}
    if thickness_mm is not None and thickness_mm != document.parameters['THICKNESS'].value:
        driving['THICKNESS'] = thickness_mm
    if compensation.selected(document):
        if material_changes is not None and 'compressed_caliper_mm' in material_changes:
            driving['COMPRESSED_CALIPER'] = material_changes['compressed_caliper_mm']
        if process_changes is not None and target == 'ALL' and 'bend_zone_width_mm' in process_changes:
            driving['BEND_WIDTH'] = process_changes['bend_zone_width_mm']
    if driving:
        return recalculate(context, root, driving, configuration=edit)
    candidate = edit(folding.prepare(document) if root.get(preview.ENABLED, True) else document)
    candidate.diagnostics = validate(candidate)
    text = candidate.dumps()
    with preview.suspended():
        if root.get(preview.ENABLED, True):
            preview.configuration_changed(root, candidate)
        root[DOCUMENT_KEY] = text
    preview.redraw()
    return candidate


def _synchronize_existing(document, objects):
    from . import connections, softbag, tube
    for boundary in document.boundaries.values():
        start, end, _flag = _snapshot(objects[boundary.owner_role])[boundary.entity_uids[0]]
        boundary.start_mm, boundary.end_mm = start, end
    if connections.selected(document):
        connections.synchronize(document, objects)
    elif tube.selected(document):
        tube.synchronize(document, objects)
    elif softbag.selected(document):
        softbag.synchronize(document, objects)
    elif document.template_id == templates.POUCH:
        p = {name: parameter.value for name, parameter in document.parameters.items()}
        width, height, seal = (p[key] for key in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))
        for role, rect in (
            ('SEAL_LEFT', (0, 0, seal, height)), ('SEAL_RIGHT', (p['RIGHT_SEAL_START'], 0, width, height)),
            ('SEAL_BOTTOM', (0, 0, width, seal)),
        ):
            document.joints[role].areas_mm = (rect, rect)
        document.regions['BACK'].metadata['layout_offset_mm'] = [p['BACK_DISPLAY_OFFSET'], 0.0]
        objects['BACK'].location.x = p['BACK_DISPLAY_OFFSET']*objects['BACK'].scale.x
    document.status = 'SOLVED_2D'


def export(root, svg_path):
    from .svg import write
    document = check(root)
    if any(issue.severity == 'ERROR' for issue in document.diagnostics):
        raise ValueError('STRUCTURE_INVALID: 导出前必须修复结构和引用')
    write(document, svg_path)
    return document


def export_artwork(root, svg_path):
    from . import layout, preview
    document = preview.valid_document(root)
    layout.write(document, svg_path)
    return document
