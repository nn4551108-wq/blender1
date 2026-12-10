# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Disposable preview meshes and animatable display controls, outside the six-object JSON."""

from contextlib import contextmanager
import json
import math

import bpy
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, FloatProperty

from . import artwork, compensation, folding, layout, softbag, structures, templates, thickness, visualization

ENABLED = 'packaging_preview_enabled'
PREVIEW = 'packaging_derived_preview'
ERROR = 'packaging_preview_error'
_BUSY = 0
_REGISTERED = False
STATES = {}


@contextmanager
def suspended():
    global _BUSY
    _BUSY += 1
    try:
        yield
    finally:
        _BUSY -= 1


def status(root, message):
    if root.get(ERROR, '') != message:
        root[ERROR] = message


def find(root):
    from .blender import OBJECT_ID_KEY
    found = [obj for obj in bpy.context.scene.objects if obj.get(PREVIEW)
             and obj.get(OBJECT_ID_KEY) == root.get(OBJECT_ID_KEY)]
    if len(found) > 1:
        raise ValueError('PREVIEW_AMBIGUOUS: multiple derived previews')
    return found[0] if found else None


def valid_document(root):
    from . import blender as adapter
    document = adapter.check(root, persist=False)
    failures = [issue.code for issue in document.diagnostics if issue.severity == 'ERROR']
    if failures:
        raise ValueError('REFERENCE_INVALID: '+', '.join(sorted(set(failures))))
    return document


def _material(key):
    name = 'Packaging · '+key
    material = next((item for item in bpy.data.materials if item.get('packaging_palette') == key), None)
    if material is None:
        material = bpy.data.materials.new(name)
        material['packaging_palette'] = key
        color = visualization.COLORS[key][:3] + (1.,)
        material.diffuse_color = color
        material.use_nodes = True
        shader = material.node_tree.nodes.get('Principled BSDF')
        shader.inputs['Base Color'].default_value = color
        shader.inputs['Roughness'].default_value = .72
    return material


def _mesh(document, t, *, use_thickness=False):
    finite = structures.selected(document) or compensation.selected(document) is not None
    if use_thickness and thickness.backend() != 'CPP_CONVEX_V1':
        raise ValueError('PACKAGING_CPP_KERNEL_UNAVAILABLE: rebuild Blender with _bpy_packaging')
    if use_thickness and (folding._native is None or not hasattr(folding._native, 'fold_tree')):
        raise ValueError('PACKAGING_CPP_FOLD_KERNEL_UNAVAILABLE: restart the rebuilt Blender')
    evaluated = (structures.evaluate(document, t) if structures.selected(document) else
                 thickness.evaluate(document, t) if use_thickness or finite else folding.evaluate(document, t))
    flat = visualization.build(document)
    vertices, faces, uvs, roles, face_roles, surface_kinds = [], [], [], [], [], []
    if finite:
        roles = [region['role'] for region in flat['regions']]
        for key, solid in evaluated['solids'].items():
            role = solid.get('region_role') or document.joints[solid['joint_role']].region_roles[1]
            start = len(vertices)
            vertices.extend(solid['vertices'])
            shown_faces = solid['faces'] if use_thickness else solid['faces'][:1]
            faces.extend(tuple(start+i for i in face) for face in shown_faces)
            uvs.extend(solid['flat_mm'])
            face_roles.extend([roles.index(role)]*len(shown_faces))
            surface_kinds.extend(([0, 1]+[2]*(len(shown_faces)-2)) if use_thickness else [0])
    for region in (() if finite else flat['regions']):
        role, points = region['role'], region['points']
        # OUTER is -Z in the flat state. Canonical clockwise winding for every panel.
        area = sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(points, points[1:]+points[:1]))
        if area > 0:
            points = list(reversed(points))
        start = len(vertices)
        if use_thickness:
            solid = evaluated['solids'][role]
            vertices.extend(solid['vertices'])
            faces.extend(tuple(start+i for i in face) for face in solid['faces'])
            uvs.extend(solid['flat_mm'])
            face_roles.extend([len(roles)]*len(solid['faces']))
            surface_kinds.extend([0, 1]+[2]*(len(solid['faces'])-2))
        else:
            vertices.extend(folding.point(evaluated['transforms'][role], p) for p in points)
            faces.append(tuple(range(start, len(vertices))))
            uvs.extend(p[:2] for p in points)
            face_roles.append(len(roles))
            surface_kinds.append(0)
        roles.append(role)
    mesh_name = 'Packaging rigid caliper display' if use_thickness else 'Packaging zero-thickness display'
    mesh = bpy.data.meshes.new(mesh_name)
    try:
        mesh.from_pydata(vertices, [], faces)
        mesh.materials.append(_material('ROOT'))
        mesh.materials.append(_material('FOLD'))
        mesh.materials.append(_material('COLLISION'))
        layer = mesh.uv_layers.new(name='DIELINE_MM')
        for loop in mesh.loops:
            layer.data[loop.index].uv = uvs[loop.vertex_index]
        attribute = mesh.attributes.new('packaging_region_index', 'INT', 'FACE')
        surface = mesh.attributes.new('packaging_surface_kind', 'INT', 'FACE')
        collision_flag = mesh.attributes.new('packaging_collision', 'INT', 'FACE')
        flat_source = mesh.attributes.new('packaging_dieline_mm', 'FLOAT_VECTOR', 'POINT')
        # Adding custom-data layers can relocate earlier layer storage; reacquire handles first.
        attribute = mesh.attributes['packaging_region_index']
        surface = mesh.attributes['packaging_surface_kind']
        collision_flag = mesh.attributes['packaging_collision']
        for index, uv in enumerate(uvs):
            flat_source.data[index].vector = (*uv, 0.)
        collision = evaluated.get('collision', {})
        conflicts = {role for key in ('collisions', 'allowed_overlaps') for item in collision.get(key, [])
                     for role in item['regions']}
        if finite:
            conflicts = {evaluated['solids'][key].get('region_role') or
                         document.joints[evaluated['solids'][key]['joint_role']].region_roles[1]
                         for key in conflicts}
        for index, face in enumerate(mesh.polygons):
            role = roles[face_roles[index]]
            root_role = structures.root_role(document) if structures.selected(document) else 'FRONT'
            face.material_index = 2 if role in conflicts else int(role != root_role)
            attribute.data[index].value = face_roles[index]
            surface.data[index].value = surface_kinds[index]
            collision_flag.data[index].value = int(role in conflicts)
        mesh['packaging_region_roles'] = json.dumps(roles)
        mesh['uv_source_space'] = 'DIELINE_MM'
        mesh['uv_unit'] = 'mm'
        mesh['thickness_mm'] = evaluated.get('thickness_mm', 0.)
        mesh['reference_surface'] = 'OUTER_Z0_PAPER_TO_INNER'
        layout.add_uv(mesh, document)
        if finite:
            mesh['crease_model'] = 'CPP_FINITE_CREASE_V1'
            mesh['solid_count'] = len(evaluated['solids'])
            mesh['calibration'] = 'UNCALIBRATED'
        mesh.update()
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise
    return mesh, evaluated


def _pouch_mesh(document):
    from . import pouch
    state = pouch.geometry(document)
    report = pouch.report(document, state)
    mesh = bpy.data.meshes.new('三边封袋 · 封合外观（未校准）')
    try:
        mesh.from_pydata(state['vertices'], [], state['faces'])
        mesh.materials.append(_pouch_material(False))
        mesh.materials.append(_pouch_material(True))
        layer = mesh.uv_layers.new(name='DIELINE_MM')
        for loop in mesh.loops:
            layer.data[loop.index].uv = state['source_mm'][loop.vertex_index]
        for name in ('packaging_region_index', 'packaging_seal_mask', 'packaging_surface_kind', 'packaging_collision'):
            mesh.attributes.new(name, 'INT', 'FACE')
        if 'components' in state:
            mesh.attributes.new('packaging_closure_component', 'INT', 'FACE')
            for i, kind in enumerate(state['components']):
                mesh.attributes['packaging_closure_component'].data[i].value = kind
        source = mesh.attributes.new('packaging_dieline_mm', 'FLOAT_VECTOR', 'POINT')
        for i, xy in enumerate(state['source_mm']):
            source.data[i].vector = (*xy, 0.)
        for face, owner, mask in zip(mesh.polygons, state['owners'], state['seal_masks']):
            face.material_index = int(mask != 0)
            face.use_smooth = mask == 0
            mesh.attributes['packaging_region_index'].data[face.index].value = owner
            mesh.attributes['packaging_seal_mask'].data[face.index].value = mask
        # A weld branches into the two films. Never average their opposite outer normals.
        edge_owners = [set() for _ in mesh.edges]
        for face, owner, mask in zip(mesh.polygons, state['owners'], state['seal_masks']):
            for i in face.loop_indices:
                edge_owners[mesh.loops[i].edge_index].add((owner, bool(mask)))
        sharp = mesh.attributes.new('sharp_edge', 'BOOLEAN', 'EDGE')
        for i, owners in enumerate(edge_owners):
            sharp.data[i].value = len(owners) > 1
        owners = ['BACK' if value else 'FRONT' for value in state['owners']]
        page = layout.add_uv(mesh, document, owners)
        back = mesh.uv_layers.new(name='ARTWORK_BACK_UV')
        original = mesh.uv_layers['DIELINE_MM']
        for loop in mesh.loops:
            back.data[loop.index].uv = layout.uv(page, 'BACK', original.data[loop.index].uv)
        mesh.uv_layers.active = mesh.uv_layers['ARTWORK_UV']
        mesh.uv_layers['ARTWORK_UV'].active_render = True
        mesh['packaging_region_roles'] = json.dumps(['FRONT', 'BACK'])
        mesh['uv_source_space'] = 'DIELINE_MM'
        mesh['uv_unit'] = 'mm'
        mesh['appearance_preview'] = True
        mesh['material_calibration'] = 'UNCALIBRATED'
        mesh['packaging_pouch_report'] = json.dumps(report)
        mesh.update()
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise
    return mesh, {'closure': {}, 'pouch': report}


def _pouch_material(seal, multi=False):
    key = ('SOFTBAG_SEAL' if multi else 'POUCH_SEAL') if seal else 'POUCH_FILM'
    result = next((m for m in bpy.data.materials if m.get('packaging_palette') == key), None)
    if result is None:
        result = bpy.data.materials.new('包装 · '+('热封外观' if seal else '薄膜外观'))
        result['packaging_palette'] = key
        result['material_calibration'] = 'UNCALIBRATED_VISUAL_PRESET'
        result.diffuse_color = ((.83, .57, .19, 1.) if multi else (.63, .69, .72, 1.)) if seal else (.86, .88, .90, 1.)
        result.use_nodes = True
        shader = result.node_tree.nodes.get('Principled BSDF')
        shader.inputs['Base Color'].default_value = result.diffuse_color
        shader.inputs['Roughness'].default_value = .4 if seal else .27
    return result


def _softbag_mesh(document):
    from . import tube
    model = tube if tube.selected(document) else softbag
    state = model.geometry(document)
    report = model.report(document, state)
    owners = ['WEB'] if tube.selected(document) else softbag.owner_roles(document)
    label = tube.LABEL if tube.selected(document) else softbag.LABELS[document.template_id]
    mesh = bpy.data.meshes.new(label+' · 未校准外观')
    try:
        mesh.from_pydata(state['vertices'], [], state['faces'])
        mesh.materials.append(_pouch_material(False))
        mesh.materials.append(_pouch_material(True, multi=True))
        mesh.uv_layers.new(name='DIELINE_MM')
        for loop in mesh.loops:
            mesh.uv_layers['DIELINE_MM'].data[loop.index].uv = state['source_mm'][loop.vertex_index]
        for name in ('packaging_region_index', 'packaging_seal_mask', 'packaging_surface_kind', 'packaging_collision'):
            mesh.attributes.new(name, 'INT', 'FACE')
        source = mesh.attributes.new('packaging_dieline_mm', 'FLOAT_VECTOR', 'POINT')
        for i, xy in enumerate(state['source_mm']):
            source.data[i].vector = (*xy, 0.)
        for face, owner, mask in zip(mesh.polygons, state['owners'], state['seal_masks']):
            face.material_index = int(mask != 0)
            face.use_smooth = mask == 0
            mesh.attributes['packaging_region_index'].data[face.index].value = owner
            mesh.attributes['packaging_seal_mask'].data[face.index].value = mask
        if 'components' in state:
            component = mesh.attributes.new('packaging_closure_component', 'INT', 'FACE')
            for i, kind in enumerate(state['components']):
                component.data[i].value = kind
        page = layout.add_uv(mesh, document, [owners[i] for i in state['owners']])
        mesh.uv_layers.new(name='ARTWORK_BACK_UV')
        for face, owner, source_uv in zip(mesh.polygons, state['back_owners'], state['back_source_mm']):
            for index, xy in zip(face.loop_indices, source_uv):
                mesh.uv_layers['ARTWORK_BACK_UV'].data[index].uv = layout.uv(page, owners[owner], xy)
        mesh.uv_layers.active = mesh.uv_layers['ARTWORK_UV']
        mesh.uv_layers['ARTWORK_UV'].active_render = True
        mesh['packaging_region_roles'] = json.dumps(owners)
        mesh['uv_source_space'] = 'DIELINE_MM'
        mesh['uv_unit'] = 'mm'
        mesh['appearance_preview'] = True
        mesh['material_calibration'] = 'UNCALIBRATED'
        mesh['packaging_pouch_report'] = json.dumps(report)
        mesh.update()
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise
    return mesh, {'closure': {}, 'pouch': report}


def _connection_mesh(document):
    from . import connections
    state = connections.evaluate(document)
    mesh = bpy.data.meshes.new(connections.LABELS[document.template_id])
    vertices, faces, uvs, face_regions, surface_kinds, metal = [], [], [], [], [], []
    roles = list(document.regions)
    for solid in state['solids']:
        start = len(vertices)
        vertices.extend(solid['vertices'])
        uvs.extend(solid['flat_mm'])
        faces.extend(tuple(start+i for i in face) for face in solid['faces'])
        face_regions.extend([roles.index(solid['region_role'])]*len(solid['faces']))
        metal.extend([int(solid['component'] == 'FASTENER')]*len(solid['faces']))
        for i, face in enumerate(solid['faces']):
            if solid['component'] == 'FASTENER':
                surface_kinds.append(2)
            elif solid['component'] == 'T_TAB':
                p = document.parameters
                y = [solid['vertices'][j][1] for j in face]
                outside = (p['COUPON_HEIGHT'].value+p['THICKNESS'].value)/2
                inside = (p['COUPON_HEIGHT'].value-p['THICKNESS'].value)/2
                surface_kinds.append(0 if all(abs(v-outside) < 1e-6 for v in y) else
                                     1 if all(abs(v-inside) < 1e-6 for v in y) else 2)
            else:
                surface_kinds.append(i if i < 2 else 2)
    try:
        mesh.from_pydata(vertices, [], faces)
        mesh.materials.append(_material('ROOT'))
        mesh.materials.append(_material('FOLD'))
        mesh.materials.append(_material('COLLISION'))
        mesh.uv_layers.new(name='DIELINE_MM')
        for loop in mesh.loops:
            mesh.uv_layers['DIELINE_MM'].data[loop.index].uv = uvs[loop.vertex_index]
        for name in ('packaging_region_index', 'packaging_surface_kind', 'packaging_collision',
                     'packaging_closure_component'):
            mesh.attributes.new(name, 'INT', 'FACE')
        source = mesh.attributes.new('packaging_dieline_mm', 'FLOAT_VECTOR', 'POINT')
        for i, uv in enumerate(uvs):
            source.data[i].vector = (*uv, 0.)
        for i, face in enumerate(mesh.polygons):
            mesh.attributes['packaging_region_index'].data[i].value = face_regions[i]
            mesh.attributes['packaging_surface_kind'].data[i].value = surface_kinds[i]
            mesh.attributes['packaging_closure_component'].data[i].value = metal[i]
            face.material_index = int(face_regions[i] != 0)
        mesh['packaging_region_roles'] = json.dumps(roles)
        mesh['uv_source_space'] = 'DIELINE_MM'
        mesh['uv_unit'] = 'mm'
        mesh['calibration'] = 'UNCALIBRATED'
        mesh['packaging_connection_report'] = json.dumps(state['report'])
        layout.add_uv(mesh, document, [document.regions[roles[i]].owner_role for i in face_regions])
        mesh.update()
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise
    return mesh, {'closure': state['report'], 'collision': state['report']}


def refresh(root, document, t=None, *, use_thickness=None):
    """Build completely before swapping data. Failed builds preserve the last valid mesh."""
    from . import blender as adapter
    from . import connections, mounted, tube
    is_pouch = softbag.is_film(document)
    is_connection = connections.selected(document)
    if not is_pouch and not is_connection and document.template_id not in templates.CARTON_TEMPLATES and not structures.selected(document):
        raise ValueError('PREVIEW_TEMPLATE_UNSUPPORTED')
    t = float(root.packaging_fold_t if t is None else t)
    use_thickness = root.packaging_use_thickness if use_thickness is None else use_thickness
    previous = find(root)
    if is_pouch or is_connection:
        t, use_thickness = (1. if mounted.selected(document) else 0.), False
    mesh, evaluated = (_connection_mesh(document) if is_connection else
                       _softbag_mesh(document) if softbag.selected(document) or tube.selected(document) else
                       _pouch_mesh(document) if is_pouch else _mesh(document, t, use_thickness=use_thickness))
    created = None
    try:
        artwork.apply(root, document, mesh)
        if 'packaging_closure_component' in mesh.attributes:
            material_name = 'Packaging staple metal' if is_connection else 'Packaging tin tie'
            wire = bpy.data.materials.get(material_name)
            if wire is None:
                wire = bpy.data.materials.new(material_name)
                wire.diffuse_color = (.38, .42, .46, 1.)
                wire.use_nodes = True
                bsdf = wire.node_tree.nodes.get('Principled BSDF')
                bsdf.inputs['Base Color'].default_value = wire.diffuse_color
                bsdf.inputs['Metallic'].default_value = .8
                bsdf.inputs['Roughness'].default_value = .35
            mesh.materials.append(wire)
            plastic = bpy.data.materials.get('Packaging closure plastic')
            if plastic is None:
                plastic = bpy.data.materials.new('Packaging closure plastic')
                plastic.diffuse_color = (.18, .52, .62, 1.)
                plastic.use_nodes = True
                shader = plastic.node_tree.nodes.get('Principled BSDF')
                shader.inputs['Base Color'].default_value = plastic.diffuse_color
                shader.inputs['Roughness'].default_value = .35
            mesh.materials.append(plastic)
            for face, flag in zip(mesh.polygons, mesh.attributes['packaging_closure_component'].data):
                if flag.value:
                    face.material_index = len(mesh.materials)-(1 if flag.value == 2 else 2)
        if previous is None:
            name = connections.LABELS[document.template_id] if is_connection else tube.LABEL+' · 外观预览' if tube.selected(document) else (
                softbag.LABELS[document.template_id]+' · 外观预览' if softbag.selected(document) else (
                '三边封袋 · 封合外观预览' if is_pouch else '纸盒预览 · 刚片折起')
                )
            created = bpy.data.objects.new(name, mesh)
            root.users_collection[0].objects.link(created)
            created[PREVIEW] = True
            created[adapter.OBJECT_ID_KEY] = document.object_id
            created.parent = root
            created['reference_state'] = 'DIELINE_MM'
            created.show_wire = False
            previous = created
        old = previous.data
        previous.data = mesh
        minimum = min(min(b.start_mm[0], b.end_mm[0]) for b in document.boundaries.values())
        maximum = max(max(b.start_mm[0], b.end_mm[0]) for b in document.boundaries.values())
        if is_pouch:
            from . import blender as adapter
            owners = adapter.owners(root, document)
            offset = max(obj.location.x/root.scale.x+document.parameters['POUCH_WIDTH'].value
                         for obj in owners.values())+30.
        else:
            offset = maximum-minimum+30.
        previous.location = (offset, 0., 0.)
        previous['packaging_fold_t_displayed'] = t
        from . import mounted
        previous['packaging_preview_kind'] = ('MOUNTED_TRAY_ASSEMBLY' if mounted.selected(document) else
                                               'CONNECTION_COUPON' if is_connection else
                                               'SEALED_POUCH_APPEARANCE' if is_pouch else
                                               'FINITE_CREASE_FOLD' if structures.selected(document) or compensation.selected(document) else
                                               'RIGID_THICKNESS_FOLD' if use_thickness else 'ZERO_THICKNESS_FOLD')
        previous['packaging_closure_report'] = json.dumps(evaluated['closure'])
        previous['packaging_collision_report'] = json.dumps(evaluated.get('collision', {}))
        previous['appearance_preview'] = is_pouch
        if is_pouch:
            previous['packaging_pouch_report'] = json.dumps(evaluated['pouch'])
        if old != mesh and old.users == 0:
            bpy.data.meshes.remove(old)
    except Exception:
        if created is not None:
            bpy.data.objects.remove(created, do_unlink=True)
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        raise
    STATES[root.as_pointer()] = {'document': document.dumps(), 't': t, 'closure': evaluated['closure'], 'error': '',
                                 'thickness': use_thickness, 'collision': evaluated.get('collision', {}),
                                 'pouch': evaluated.get('pouch', {})}
    status(root, '')
    from . import drawer
    if drawer.related(document):
        drawer.position(document)
    return previous


def ensure(root, document=None):
    from . import blender as adapter
    if not _REGISTERED:
        register()
    with suspended():
        source = document or valid_document(root)
        prepared = folding.prepare(source)
        result = refresh(root, prepared)
        if source.dumps() != prepared.dumps():
            adapter.attach(root, prepared)
        root[ENABLED] = True
        return result


def configuration_changed(root, document):
    """Persist unsupported process plans honestly; never publish a fictitious single-axis replacement."""
    from . import manufacturing
    if compensation.selected(document):
        from . import finite_crease
        try:
            finite_crease.inputs(document)
        except ValueError as error:
            status(root, str(error))
            return False
    if root.packaging_use_thickness:
        missing = [role for role, row in manufacturing.profiles(document).items() if not row['geometry_supported']]
        if missing:
            status(root, 'CREASE_GEOMETRY_NOT_IMPLEMENTED: '+', '.join(missing))
            return False
    ensure(root, document)
    return True


def set_fold(root, value):
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            not math.isfinite(value) or not 0 <= value <= 1):
        raise ValueError('FOLD_T_RANGE')
    with suspended():
        document = valid_document(root)
        if document.template_id not in templates.CARTON_TEMPLATES and not structures.selected(document):
            raise ValueError('FOLD_TEMPLATE_UNSUPPORTED: 软包封合外观不使用纸盒折起量')
        previous = float(root.packaging_fold_t)
        root.packaging_fold_t = value
        try:
            # RNA stores a float32: evaluate that same value, or the next depsgraph update
            # needlessly replaces the mesh just before an unsupported configuration is saved.
            result = refresh(root, document, float(root.packaging_fold_t))
        except Exception:
            root.packaging_fold_t = previous
            raise
    redraw()
    return result


def set_thickness(root, enabled):
    if type(enabled) is not bool:
        raise ValueError('THICKNESS_MODE_INVALID')
    with suspended():
        document = valid_document(root)
        if document.template_id not in templates.CARTON_TEMPLATES and not structures.selected(document):
            raise ValueError('THICKNESS_TEMPLATE_UNSUPPORTED: 软包封合外观尚无膜厚实体')
        if not root.get(ENABLED, False):
            ensure(root)
            document = valid_document(root)
        result = refresh(root, document, use_thickness=enabled)
        root.packaging_use_thickness = enabled
    redraw()
    return result


def verify_fold_path(root):
    """Explicit audit, always checking live sketch references before consuming the document."""
    from . import finite_crease
    document = valid_document(root)
    if structures.selected(document):
        result = structures.verify_path(document)
        with suspended():
            refresh(root, document, use_thickness=True)
            root.packaging_use_thickness=True
        STATES[root.as_pointer()]['collision']['path'] = result
        return result
    if not compensation.selected(document):
        raise ValueError('FOLD_PATH_REQUIRES_FINITE_CREASE_DIELINE')
    with suspended():
        result = finite_crease.verify_path(document, continuous=True)
        refresh(root, document, use_thickness=True)
        root.packaging_use_thickness = True
    redraw()
    return result


def redraw():
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()


def _t_changed(root, _context):
    if _BUSY or not root.get(ENABLED, False):
        return
    from .blender import DOCUMENT_KEY
    if DOCUMENT_KEY not in root:
        return
    previous = STATES.get(root.as_pointer(), {}).get('t', 0.)
    try:
        set_fold(root, float(root.packaging_fold_t))
    except (ValueError, RuntimeError, KeyError) as error:
        with suspended():
            root.packaging_fold_t = previous
            status(root, str(error))
        redraw()


def _thickness_changed(root, _context):
    if _BUSY or not root.get(ENABLED, False):
        return
    previous = STATES.get(root.as_pointer(), {}).get('thickness', False)
    try:
        set_thickness(root, root.packaging_use_thickness)
    except (ValueError, RuntimeError, KeyError) as error:
        with suspended():
            root.packaging_use_thickness = previous
            status(root, str(error))
        redraw()


def _slide_changed(root, _context):
    if _BUSY or not root.get(ENABLED, False):
        return
    from . import drawer
    previous = float(root.get('packaging_last_slide_u', 0.))
    with suspended():
        try:
            doc = valid_document(root)
            if not drawer.related(doc):
                raise ValueError('DRAWER_LINK_REQUIRED')
            components = drawer.roots(doc)
            if root != components['SLEEVE'] or any(float(r.packaging_fold_t) != 1. for r in components.values()):
                raise ValueError('DRAWER_SLIDE_REQUIRES_BOTH_FOLDED')
            drawer.position(doc)
            root['packaging_last_slide_u'] = float(root.packaging_slide_u)
            status(root, '')
        except (ValueError, RuntimeError) as error:
            root.packaging_slide_u = previous
            status(root, str(error))
    redraw()


def _roots(scene):
    from .blender import DOCUMENT_KEY
    return [obj for obj in scene.objects if DOCUMENT_KEY in obj and obj.get(ENABLED, False)]


def _update(scene, force=False):
    if _BUSY:
        return
    from .blender import DOCUMENT_KEY
    with suspended():
        for root in _roots(scene):
            try:
                document = valid_document(root)
                state = STATES.get(root.as_pointer(), {})
                t = float(root.packaging_fold_t)
                thick = root.packaging_use_thickness
                if softbag.is_film(document):
                    t, thick = 0., False
                from . import connections, mounted
                if connections.selected(document):
                    t, thick = (1. if mounted.selected(document) else 0.), False
                if (force or state.get('document') != root[DOCUMENT_KEY] or state.get('t') != t or
                        state.get('thickness') != thick):
                    refresh(root, document, t)
                elif root.get(ERROR):
                    status(root, '')
                from . import drawer
                if drawer.related(document) and document.extensions[drawer.KEY]['role'] == 'SLEEVE':
                    slide = float(root.packaging_slide_u)
                    if force or state.get('slide') != slide:
                        drawer.position(document, slide)
                        STATES[root.as_pointer()]['slide'] = slide
            except (ValueError, RuntimeError, KeyError) as error:
                status(root, str(error))


@persistent
def frame_changed(scene, _depsgraph=None):
    _update(scene)


@persistent
def sources_changed(scene, _depsgraph=None):
    _update(scene)


@persistent
def loaded(_unused):
    STATES.clear()
    from .blender import DOCUMENT_KEY
    with suspended():
        for root in list(bpy.context.scene.objects):
            if DOCUMENT_KEY in root and root.get(ENABLED, True):
                try:
                    ensure(root)
                except (ValueError, RuntimeError, KeyError) as error:
                    status(root, str(error))


def register():
    global _REGISTERED
    if _REGISTERED:
        return
    if not hasattr(bpy.types.Object, 'packaging_fold_t'):
        bpy.types.Object.packaging_fold_t = FloatProperty(
            name='折起量 t', description='0 为展开参考态，1 为目标折角；可插入关键帧，纸厚模式另报干涉',
            min=0., max=1., default=0., options={'ANIMATABLE'}, update=_t_changed)
    if not hasattr(bpy.types.Object, 'packaging_use_thickness'):
        bpy.types.Object.packaging_use_thickness = BoolProperty(
            name='纸厚与碰撞', description='按刀模配置显示刚片和压痕实体；红色表示当前姿态穿透，未校准',
            default=False, options=set(), update=_thickness_changed)
    if not hasattr(bpy.types.Object, 'packaging_slide_u'):
        bpy.types.Object.packaging_slide_u = FloatProperty(
            name='抽拉量（独立于折起 t）', min=0., max=1., default=0.,
            options={'ANIMATABLE'}, update=_slide_changed)
    for collection, function in ((bpy.app.handlers.frame_change_post, frame_changed),
                                 (bpy.app.handlers.depsgraph_update_post, sources_changed),
                                 (bpy.app.handlers.load_post, loaded)):
        if function not in collection:
            collection.append(function)
    _REGISTERED = True
    from . import overlay
    overlay.register()


def unregister():
    global _REGISTERED
    from . import overlay
    overlay.unregister()
    for collection, function in ((bpy.app.handlers.frame_change_post, frame_changed),
                                 (bpy.app.handlers.depsgraph_update_post, sources_changed),
                                 (bpy.app.handlers.load_post, loaded)):
        if function in collection:
            collection.remove(function)
    if hasattr(bpy.types.Object, 'packaging_fold_t'):
        del bpy.types.Object.packaging_fold_t
    if hasattr(bpy.types.Object, 'packaging_use_thickness'):
        del bpy.types.Object.packaging_use_thickness
    if hasattr(bpy.types.Object, 'packaging_slide_u'):
        del bpy.types.Object.packaging_slide_u
    STATES.clear()
    _REGISTERED = False
