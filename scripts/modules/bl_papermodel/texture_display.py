# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Disposable texture overlays. The source and paper geometry are never rewritten."""

import base64
import hashlib
from pathlib import Path
import tempfile

import bpy
from mathutils import Vector

from . import display, layout, texture


def _image(data):
    key = hashlib.sha256(data).hexdigest()
    image = next((im for im in bpy.data.images if im.get('paper_texture_sha256') == key and not im.is_dirty), None)
    if image is None:
        with tempfile.TemporaryDirectory(prefix='paper_texture_') as folder:
            filename = Path(folder)/'texture.png'
            filename.write_bytes(data)
            image = bpy.data.images.load(str(filename), check_existing=False)
            image.pack()
            image.filepath_raw = ''
        image.name = 'Paper texture '+key[:12]
        image['paper_texture_sha256'] = key
    return image


def _material(image):
    key = image['paper_texture_sha256']
    material = next((m for m in bpy.data.materials if m.get('paper_texture_sha256') == key and
                     any(n.type == 'TEX_IMAGE' and n.image == image for n in m.node_tree.nodes)), None)
    if material is None:
        material = bpy.data.materials.new('Paper print '+key[:12])
        material['paper_texture_sha256'] = key
        material.use_nodes = True
        material.node_tree.nodes.clear()
        nodes, links = material.node_tree.nodes, material.node_tree.links
        image_node = nodes.new('ShaderNodeTexImage')
        image_node.image, image_node.interpolation, image_node.extension = image, 'Closest', 'EXTEND'
        emission = nodes.new('ShaderNodeEmission')
        links.new(image_node.outputs['Color'], emission.inputs['Color'])
        transparent = nodes.new('ShaderNodeBsdfTransparent')
        mix = nodes.new('ShaderNodeMixShader')
        links.new(image_node.outputs['Alpha'], mix.inputs[0])
        links.new(transparent.outputs[0], mix.inputs[1])
        links.new(emission.outputs[0], mix.inputs[2])
        links.new(mix.outputs[0], nodes.new('ShaderNodeOutputMaterial').inputs['Surface'])
    return material


def _mesh(root, name, vertices, faces, uv, image):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    layer = mesh.uv_layers.new(name='Paper source correspondence')
    for polygon, ring in zip(mesh.polygons, uv):
        for i, p in zip(polygon.loop_indices, ring):
            layer.data[i].uv = p
    mesh.materials.append(_material(image))
    mesh['paper_texture_sha256'] = image['paper_texture_sha256']
    obj = display._object(root, name, mesh)
    obj['paper_texture_overlay'] = True
    obj['paper_texture_image_name'] = image.name
    obj['paper_texture_image_pointer'] = str(image.as_pointer())
    # Image datablock pointers are process-local. The overlay is rebuilt on file load.
    return obj


def update(root, document, result):
    from . import blender as adapter
    paper = result['texture']
    texture.assert_current(document, paper)
    source = adapter.find(root, adapter.SOURCE)
    image = _image(texture.image_bytes(document.texture['image']))
    vertices, faces, uvs = [], [], []
    for polygon, face in zip(source.data.polygons, document.source['faces']):
        ring = list(polygon.vertices)
        coords = [Vector(v) for v in (document.source['vertices'][i]['co_mm'] for i in ring)]
        uv = document.texture['uv'][face['id']]
        for i in range(1, len(ring)-1):
            start = len(vertices)
            vertices.extend(source.matrix_local @ (coords[j]+polygon.normal*.025) for j in (0, i, i+1))
            faces.append((start, start+1, start+2))
            uvs.append([uv[j] for j in (0, i, i+1)])
    _mesh(root, 'Paper source texture / corner fan', vertices, faces, uvs, image)
    offsets = layout.page_offsets(result)
    for fid, row in paper['faces'].items():
        image = _image(base64.b64decode(row['png_base64']))
        x0, y0, x1, y1 = row['bounds_mm']
        x0, x1 = x0+offsets[row['page_id']], x1+offsets[row['page_id']]
        vertices = [(.035+x*.001, y*.001, .000025) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
        _mesh(root, 'Paper texture '+fid, vertices, [(0, 1, 2, 3)], [[[0, 0], [1, 0], [1, 1], [0, 1]]], image)


def assert_images_current(root):
    for obj in bpy.context.scene.objects:
        if obj.get(display.ANNOTATION) != root['papermodel_document_id'] or not obj.get('paper_texture_overlay'):
            continue
        image = bpy.data.images.get(obj.get('paper_texture_image_name', ''))
        if (image is None or str(image.as_pointer()) != obj.get('paper_texture_image_pointer') or
                image.is_dirty or image.filepath_raw):
            raise ValueError('PAPER_TEXTURE_DISPLAY_IMAGE_CHANGED')
        nodes = [node for mat in obj.data.materials if mat is not None and mat.use_nodes
                 for node in mat.node_tree.nodes if node.type == 'TEX_IMAGE']
        if (len(nodes) != 1 or nodes[0].image != image or nodes[0].interpolation != 'Closest' or
                nodes[0].extension != 'EXTEND'):
            raise ValueError('PAPER_TEXTURE_DISPLAY_IMAGE_CHANGED')
