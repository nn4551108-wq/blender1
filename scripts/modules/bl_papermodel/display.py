# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Derived paper-model annotations. Never stored in the source snapshot or page recipe."""

import math

import bpy
from mathutils import Vector

from . import layout
from .layout_inputs import topology

ANNOTATION = 'papermodel_annotation_document'
COLORS = ((.38, .68, .9, 1), (.38, .78, .57, 1), (.94, .63, .34, 1),
          (.73, .56, .87, 1), (.97, .84, .37, 1), (.45, .84, .85, 1))


def clear(root):
    for obj in list(bpy.context.scene.objects):
        if obj.get(ANNOTATION) == root['papermodel_document_id']:
            data = obj.data
            bpy.data.objects.remove(obj, do_unlink=True)
            if data is not None and data.users == 0:
                if isinstance(data, bpy.types.Mesh):
                    bpy.data.meshes.remove(data)
                else:
                    bpy.data.curves.remove(data)
    for mat in list(bpy.data.materials):
        if mat.users == 0 and 'paper_texture_sha256' in mat:
            bpy.data.materials.remove(mat)
    for image in list(bpy.data.images):
        if image.users == 0 and 'paper_texture_sha256' in image:
            bpy.data.images.remove(image)


def hide(root, value):
    for obj in bpy.context.scene.objects:
        if obj.get(ANNOTATION) == root['papermodel_document_id'] and obj.hide_viewport != value:
            obj.hide_viewport = value


def _material(document_id, role, color):
    name = 'Paper model '+document_id+' '+role
    mat = next((m for m in bpy.data.materials if m.get('paper_material_key') == name), None)
    if mat is None:
        mat = bpy.data.materials.new(name)
        mat['paper_material_key'] = name
        mat.diffuse_color = color
    if not mat.get('paper_annotation_nodes'):
        # Material preview must retain the same line/label palette as solid mode.
        mat.use_nodes = True
        mat.node_tree.nodes.clear()
        emission = mat.node_tree.nodes.new('ShaderNodeEmission')
        emission.inputs['Color'].default_value = mat.diffuse_color
        output = mat.node_tree.nodes.new('ShaderNodeOutputMaterial')
        mat.node_tree.links.new(emission.outputs[0], output.inputs['Surface'])
        mat['paper_annotation_nodes'] = True
    return mat


def _object(root, name, data):
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    obj.parent = root
    obj[ANNOTATION] = root['papermodel_document_id']
    obj.hide_select = True
    # Rebuilt annotations must follow the same local-view membership as their mesh.
    from . import blender as adapter
    mesh = adapter.find(root, adapter.SOURCE if name.startswith('Paper source') else adapter.PREVIEW)
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D' and area.spaces.active.local_view is not None:
                space = area.spaces.active
                obj.local_view_set(space, mesh.local_view_get(space))
    return obj


def _lines(root, name, segments, material, *, dashed=False):
    data = bpy.data.curves.new(name, 'CURVE')
    data.dimensions = '3D'
    data.bevel_depth = .00004
    data.bevel_resolution = 0
    data.materials.append(material)
    for a, b in segments:
        a, b = Vector(a), Vector(b)
        distance = (b-a).length
        if distance < 1e-10:
            continue
        step = max(.002, distance/2048)
        spans = [(0, distance)] if not dashed else [(x*step, min(x*step+step*.6, distance))
                                                   for x in range(math.ceil(distance/step))]
        for start, end in spans:
            spline = data.splines.new('POLY')
            spline.points.add(1)
            for point, co in zip(spline.points, (a+(b-a)*start/distance, a+(b-a)*end/distance)):
                point.co = (*co, 1)
    return _object(root, name, data)


def _label(root, name, position, text, material, size=.0014, normal=None):
    data = bpy.data.curves.new(name, 'FONT')
    data.body, data.size, data.align_x, data.align_y = text, size, 'CENTER', 'CENTER'
    data.materials.append(material)
    obj = _object(root, name, data)
    obj.location = position
    if normal is not None:
        obj.rotation_euler = normal.to_track_quat('Z', 'Y').to_euler()
        if normal.z > .99:
            obj.rotation_euler = (0, 0, 0)
    return obj


def update(root, document, result):
    from . import blender as adapter
    layout.assert_current(document, result)
    source, shown = adapter.find(root, adapter.SOURCE), adapter.find(root, adapter.PREVIEW)
    clear(root)
    bpy.context.view_layer.update()
    did = document.document_id
    palette = [_material(did, fid, COLORS[i % len(COLORS)]) for i, fid in enumerate(result['faces'])]
    tab_mat = _material(did, 'TAB', (.72, .82, .93, 1))
    error_mat = _material(did, 'ERROR', (.95, .25, .22, 1))
    source.data.materials.clear()
    shown.data.materials.clear()
    for mat in palette:
        source.data.materials.append(mat)
        shown.data.materials.append(mat)
    shown.data.materials.append(tab_mat)
    shown.data.materials.append(error_mat)
    invalid = {pid for d in result['diagnostics'] for pid in d['patch_ids']}
    for i, polygon in enumerate(source.data.polygons):
        polygon.material_index = i
    for polygon, patch in zip(shown.data.polygons, result['patches']):
        polygon.material_index = (len(palette)+1 if patch['id'] in invalid else
                                 len(palette) if patch['kind'] == 'TAB' else list(result['faces']).index(patch['face_id']))
    dark = _material(did, 'OUTLINE', (.025, .03, .035, 1))
    blue = _material(did, 'FOLD', (.02, .18, .85, 1))
    red = _material(did, 'SOURCE_CUT', (.8, .045, .035, 1))
    gray = _material(did, 'GUIDE', (.34, .37, .4, 1))
    ink = _material(did, 'PAIR_LABEL', (.015, .02, .025, 1))
    offsets = layout.page_offsets(result)

    def point(pid, p, z=.05):
        return (.035+(p[0]+offsets[pid])*.001, p[1]*.001, z*.001)

    for kind, material in (('OUTLINE', dark), ('FOLD', blue)):
        _lines(root, 'Paper '+kind, [(point(row['page_id'], row['a']), point(row['page_id'], row['b']))
                                    for row in result['segments'] if row['kind'] == kind], material, dashed=kind == 'FOLD')
    guides = []
    for page in result['pages']:
        w, h, m, pid = (page[k] for k in ('width_mm', 'height_mm', 'margin_mm', 'id'))
        corners = [(m, m), (w-m, m), (w-m, h-m), (m, h-m)]
        guides.extend((point(pid, a), point(pid, b)) for a, b in zip(corners, corners[1:]+corners[:1]))
        _label(root, 'Paper page '+pid, point(pid, (w/2, h-5)), pid+' / mm', ink, .0025)
    _lines(root, 'Paper page margins', guides, gray, dashed=True)
    uses, _groups = topology(document)
    vertices = {row['id']: Vector(row['co_mm']) for row in document.source['vertices']}
    source_lines = {'CUT': [], 'KEEP': []}
    for edge in document.source['edges']:
        points = [source.matrix_local @ vertices[v] for v in edge['vertices']]
        source_lines[document.seams[edge['id']]].append(points)
    _lines(root, 'Paper source CUT', source_lines['CUT'], red)
    _lines(root, 'Paper source KEEP', source_lines['KEEP'], blue, dashed=True)
    label_count = 0
    arrows = []
    for eid, rows in result['pairs'].items():
        for row in rows:
            if label_count >= 256:
                break
            a, b = row['a'], row['b']
            length = math.dist(a, b)
            nx, ny = -(b[1]-a[1])/length, (b[0]-a[0])/length
            center = ((a[0]+b[0])/2+nx*1.8, (a[1]+b[1])/2+ny*1.8)
            label = _label(root, 'Paper pair '+eid, point(row['page_id'], center, .1), eid, ink)
            label.rotation_euler.z = (math.atan2(b[1]-a[1], b[0]-a[0])+math.pi/2) % math.pi-math.pi/2
            ux, uy = (b[0]-a[0])/length, (b[1]-a[1])/length
            start = (a[0]+ux*length*.3+nx*.8, a[1]+uy*length*.3+ny*.8)
            end = (a[0]+ux*length*.7+nx*.8, a[1]+uy*length*.7+ny*.8)
            arrows.append((point(row['page_id'], start, .1), point(row['page_id'], end, .1)))
            for sign in (-1, 1):
                back = (end[0]-ux*.45+nx*.25*sign, end[1]-uy*.45+ny*.25*sign)
                arrows.append((point(row['page_id'], back, .1), point(row['page_id'], end, .1)))
            label_count += 1
    _lines(root, 'Paper pairing arrows', arrows, ink)
    for eid, rows in list(uses.items())[:256]:
        row = rows[0]
        fid = row['face_id']
        face_index = list(result['faces']).index(fid)
        normal = source.data.polygons[face_index].normal
        center = sum((vertices[v] for v in row['vertex_ids']), Vector())/2+normal*.06
        _label(root, 'Paper source '+eid, source.matrix_local @ center, eid, ink, .0007, normal)
    root['papermodel_viewport_labels_omitted'] = max(0, sum(len(r) for r in result['pairs'].values())-label_count)
    if result.get('texture_mapped'):
        from . import texture_display
        texture_display.update(root, document, result)
