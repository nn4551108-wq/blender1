# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Owned snapshot/preview adapter shared by the development API and independent paper-model UI.

The source shown here is an owned copy. Its signature detects edits before any reuse of pieces.
Preview failure preserves both the last mesh and saved document. No packaging code is imported.
"""

import json
import math
from uuid import uuid4

import bpy
from bpy.app.handlers import persistent

from .document import Document, digest
from . import unfold, layout, texture

DOCUMENT_KEY = 'papermodel_document_json'
ID_KEY = 'papermodel_document_id'
SOURCE = 'papermodel_source_document'
PREVIEW = 'papermodel_preview_document'
BINDING = 'papermodel_source_binding'
ERROR = 'papermodel_error'
STATES = {}
BOUND = {}
_BUSY = False


def load(root):
    return Document.loads(root[DOCUMENT_KEY])


def find(root, key):
    matches = [o for o in bpy.context.scene.objects if o.get(key) == root.get(ID_KEY)]
    if len(matches) != 1:
        raise ValueError('PAPER_SOURCE_AMBIGUOUS' if key == SOURCE else 'PAPER_PREVIEW_MISSING_OR_AMBIGUOUS')
    return matches[0]


def _signature(source):
    return digest(dict(vertices=[list(v.co) for v in source.data.vertices],
                       faces=[list(f.vertices) for f in source.data.polygons],
                       edges=[list(e.vertices) for e in source.data.edges],
                       transform=[list(row) for row in source.matrix_local]))


def _status(root, message):
    if root.get(ERROR, '') != message:
        root[ERROR] = message


def _valid_source(root, document):
    source = find(root, SOURCE)
    binding = json.loads(root[BINDING])
    if source.type != 'MESH' or document.document_id != root[ID_KEY]:
        raise ValueError('PAPER_SOURCE_BINDING_INVALID')
    if source.mode != 'OBJECT' or source.modifiers or source.data.shape_keys:
        raise ValueError('PAPER_SOURCE_EVALUATION_CHANGED')
    pointer = (source.as_pointer(), source.data.as_pointer())
    bound = BOUND.get(root.as_pointer())
    if (source.get('papermodel_source_uid') != binding['object_uid'] or
            source.data.get('papermodel_source_uid') != binding['mesh_uid'] or
            sum(m.get('papermodel_source_uid') == binding['mesh_uid'] for m in bpy.data.meshes) != 1 or
            bound is not None and bound != pointer):
        raise ValueError('PAPER_SOURCE_REPLACED')
    if document.source_digest != binding['source_digest'] or _signature(source) != binding['signature']:
        raise ValueError('PAPER_SOURCE_CHANGED')
    BOUND[root.as_pointer()] = pointer
    return source


def capture_object(source, *, mm_per_unit, root_face=0):
    if (source.type != 'MESH' or source.modifiers or source.mode != 'OBJECT' or
            source.data.shape_keys or any(e.is_loose for e in source.data.edges)):
        raise ValueError('PAPER_CAPTURE_REQUIRES_OBJECT_MESH_WITHOUT_MODIFIERS')
    vertices = [list(source.matrix_world @ v.co) for v in source.data.vertices]
    document = Document.from_mesh(vertices, [list(f.vertices) for f in source.data.polygons],
                                  mm_per_unit=mm_per_unit, root_face=root_face)
    uv = source_uv(source, document)
    return texture.with_uv(document, uv) if uv is not None else document


def source_uv(source, document):
    layer = source.data.uv_layers.active
    if layer is None:
        return None
    return {f['id']: [list(layer.data[i].uv) for i in p.loop_indices]
            for f, p in zip(document.source['faces'], source.data.polygons)}


def _validate_uv(source, document):
    if document.texture is None or document.texture['image'] is None:
        return
    actual = source_uv(source, document)
    expected = document.texture['uv']
    if actual is None or set(actual) != set(expected) or any(
            len(actual[fid]) != len(rows) or any(
                not all(math.isfinite(x) for x in a) or math.dist(a, b) > 1e-7
                for a, b in zip(actual[fid], rows))
            for fid, rows in expected.items()):
        raise ValueError('PAPER_TEXTURE_SOURCE_UV_CHANGED')


def create_from_document(document, *, make_preview=True):
    document.check()
    if any(o.get(ID_KEY) == document.document_id for o in bpy.context.scene.objects):
        raise ValueError('PAPER_DOCUMENT_ID_ALREADY_IN_SCENE')
    register()
    root = bpy.data.objects.new('Paper model · source and pieces', None)
    root.empty_display_size = .002
    bpy.context.collection.objects.link(root)
    root[ID_KEY] = document.document_id
    root[DOCUMENT_KEY] = document.dumps()
    root['paper_model_preview'] = True
    root['packaging_manufacturing_document'] = False
    vertices = [row['co_mm'] for row in document.source['vertices']]
    indices = {row['id']: i for i, row in enumerate(document.source['vertices'])}
    faces = [[indices[v] for v in row['vertices']] for row in document.source['faces']]
    data = bpy.data.meshes.new('Paper source · immutable-ID snapshot')
    data.from_pydata(vertices, [], faces)
    if document.texture is not None:
        uv = data.uv_layers.new(name='Paper source UV')
        for polygon, face in zip(data.polygons, document.source['faces']):
            for i, p in zip(polygon.loop_indices, document.texture['uv'][face['id']]):
                uv.data[i].uv = p
    if max(math.dist(v.co, p) for v, p in zip(data.vertices, vertices)) > unfold.TOLERANCE_MM:
        bpy.data.meshes.remove(data)
        bpy.data.objects.remove(root, do_unlink=True)
        raise ValueError('PAPER_DISPLAY_PRECISION_EXCEEDED')
    source = bpy.data.objects.new('Paper source · edit invalidates pieces', data)
    bpy.context.collection.objects.link(source)
    source.parent = root
    source.scale = (.001,)*3
    source[SOURCE] = document.document_id
    source['papermodel_source_uid'] = uuid4().hex
    data['papermodel_source_uid'] = uuid4().hex
    bpy.context.view_layer.update()
    root[BINDING] = json.dumps(dict(object_uid=source['papermodel_source_uid'],
                                    mesh_uid=data['papermodel_source_uid'],
                                    source_digest=document.source_digest, signature=_signature(source)))
    BOUND[root.as_pointer()] = (source.as_pointer(), data.as_pointer())
    if make_preview:
        try:
            ensure(root)
        except Exception:
            STATES.pop(root.as_pointer(), None)
            BOUND.pop(root.as_pointer(), None)
            for obj in list(root.children):
                mesh = obj.data
                bpy.data.objects.remove(obj, do_unlink=True)
                if isinstance(mesh, bpy.types.Mesh) and mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            bpy.data.objects.remove(root, do_unlink=True)
            raise
    return root


def ensure(root, document=None):
    global _BUSY
    document = document or load(root)
    mesh = None
    try:
        _BUSY = True
        document.check()
        source = _valid_source(root, document)
        _validate_uv(source, document)
        result = layout.evaluate(document) if document.layout is not None else unfold.unfold(document)
        if document.texture is not None and document.texture['image'] is not None and result['layout_validated']:
            result['texture'] = texture.evaluate(document, result)
            result['texture_mapped'] = True
        vertices, faces, components = [], [], []
        source_indices = []
        patch_kinds = []
        face_ids = [f['id'] for f in document.source['faces']]
        if document.layout is not None:
            offsets = layout.page_offsets(result)
            anchors = list(document.layout['placements'])
            rows = [(row['polygon_mm'], anchors.index(row['anchor_face_id']), face_ids.index(row['face_id']),
                     int(row['kind'] == 'TAB'), offsets[row['page_id']]) for row in result['patches']]
        else:
            rows = [(row['flat_mm'], int(row['piece_id'][1:]), i, 0, 0)
                    for i, row in enumerate(result['faces'].values())]
        for points, component, source_index, kind, offset in rows:
            start = len(vertices)
            vertices.extend((xy[0]+offset, xy[1], 0.) for xy in points)
            faces.append(tuple(range(start, len(vertices))))
            components.append(component)
            source_indices.append(source_index)
            patch_kinds.append(kind)
        mesh = bpy.data.meshes.new('Paper pieces · R3-1 geometry only')
        mesh.from_pydata(vertices, [], faces)
        if max(math.dist(v.co, p) for v, p in zip(mesh.vertices, vertices)) > unfold.TOLERANCE_MM:
            raise ValueError('PAPER_DISPLAY_PRECISION_EXCEEDED')
        face_id = mesh.attributes.new('paper_source_face_index', 'INT', 'FACE')
        mesh.attributes.new('paper_piece_index', 'INT', 'FACE')
        mesh.attributes.new('paper_patch_kind', 'INT', 'FACE')
        face_id = mesh.attributes['paper_source_face_index']
        for i, component in enumerate(components):
            face_id.data[i].value = source_indices[i]
            mesh.attributes['paper_piece_index'].data[i].value = component
            mesh.attributes['paper_patch_kind'].data[i].value = patch_kinds[i]
        mesh['paper_source_face_ids'] = json.dumps(list(result['faces']))
        mesh['paper_input_key'] = result['input_key']
        mesh['paper_layout_validated'] = result['layout_validated']
        mesh['paper_geometry_only'] = document.layout is None
        mesh['paper_collision_certified'] = False
        mesh.update()
        matches = [o for o in bpy.context.scene.objects if o.get(PREVIEW) == root[ID_KEY]]
        if len(matches) > 1:
            raise ValueError('PAPER_PREVIEW_AMBIGUOUS')
        _BUSY = True
        if matches:
            shown = matches[0]
            old = shown.data
            shown.data = mesh
            if old.users == 0:
                bpy.data.meshes.remove(old)
        else:
            shown = bpy.data.objects.new('Paper pieces · not a dieline', mesh)
            bpy.context.collection.objects.link(shown)
            shown.parent = root
            shown.scale = (.001,)*3
            shown.location = (.035, 0, 0)
            shown[PREVIEW] = root[ID_KEY]
        root[DOCUMENT_KEY] = document.dumps()
        _status(root, '')
        STATES[root.as_pointer()] = result
        from . import display
        display.clear(root)
        return shown
    except Exception as error:
        if mesh is not None and mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        _status(root, str(error))
        from . import display
        display.hide(root, True)
        raise
    finally:
        _BUSY = False


def current_result(root):
    try:
        document = load(root)
        source = _valid_source(root, document)
        _validate_uv(source, document)
        if root.as_pointer() not in STATES:
            # Files persist inputs, not authoritative caches. Importing this development adapter
            # after load must work even when no load handler was installed in that process yet.
            ensure(root, document)
            if document.layout is not None:
                from . import display
                display.update(root, document, STATES[root.as_pointer()])
        result = STATES[root.as_pointer()]
        if document.layout is not None:
            layout.assert_current(document, result)
        else:
            unfold.assert_current(document, result)
        if result.get('texture_mapped'):
            result['texture']['asset_status'] = texture.assert_current(document, result['texture'])
            from . import texture_display
            texture_display.assert_images_current(root)
        return result
    except Exception as error:
        _status(root, str(error))
        from . import display
        display.hide(root, True)
        raise


@persistent
def _changed(_scene, _depsgraph):
    if _BUSY:
        return
    for root in bpy.context.scene.objects:
        if DOCUMENT_KEY in root:
            try:
                current_result(root)
            except (ValueError, KeyError, RuntimeError):
                from . import display
                display.hide(root, True)


@persistent
def _loaded(_unused):
    global _BUSY
    STATES.clear()
    BOUND.clear()
    # matrix_local is not evaluated yet when load_post first runs. Comparing that transient
    # matrix to the saved binding would invalidate a perfectly unchanged source snapshot.
    try:
        _BUSY = True
        bpy.context.view_layer.update()
    finally:
        _BUSY = False
    for root in bpy.context.scene.objects:
        if DOCUMENT_KEY in root:
            try:
                ensure(root)
                document = load(root)
                if document.layout is not None:
                    from . import display
                    display.update(root, document, current_result(root))
            except (ValueError, KeyError, RuntimeError):
                pass


def register():
    for collection, handler in ((bpy.app.handlers.depsgraph_update_post, _changed),
                                 (bpy.app.handlers.load_post, _loaded)):
        if handler not in collection:
            collection.append(handler)


def unregister():
    for collection, handler in ((bpy.app.handlers.depsgraph_update_post, _changed),
                                 (bpy.app.handlers.load_post, _loaded)):
        if handler in collection:
            collection.remove(handler)
    STATES.clear()
    BOUND.clear()
