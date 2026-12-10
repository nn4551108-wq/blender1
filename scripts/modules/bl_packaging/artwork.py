# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Raster print mockup materials, stored on disposable Blender previews, outside document JSON.

SVG is an editable page template, not a shader image. Rasterize the whole page with its guides
hidden, then load that image using ARTWORK_UV. Source dieline UVs are never overwritten.
"""

import bpy

from . import layout, templates

IMAGE_KEY = 'packaging_artwork_image'
PAGE_KEY = 'packaging_artwork_signature'


def _texture(nodes, links, image, layer):
    uv = nodes.new('ShaderNodeUVMap')
    uv.uv_map = layer
    texture = nodes.new('ShaderNodeTexImage')
    texture.image = image
    texture.extension = 'EXTEND'
    links.new(uv.outputs['UV'], texture.inputs['Vector'])
    return texture


def material(image, *, film=False, weld=False):
    key = '{}:{}:{}'.format(image.name, film, weld)
    existing = next((m for m in bpy.data.materials if m.get('packaging_print_material') == key), None)
    if existing:
        return existing
    result = bpy.data.materials.new('包装印刷 · '+image.name+(' · 封带' if weld else ''))
    result['packaging_print_material'] = key
    result['material_calibration'] = 'UNCALIBRATED_VISUAL_PRESET'
    result.use_nodes = True
    nodes, links = result.node_tree.nodes, result.node_tree.links
    shader = nodes.get('Principled BSDF')
    shader.inputs['Roughness'].default_value = .38 if weld else .27 if film else .55
    shader.inputs['Metallic'].default_value = 0.
    front = _texture(nodes, links, image, 'ARTWORK_UV')
    color = front.outputs['Color']
    if film:
        geometry = nodes.new('ShaderNodeNewGeometry')
        mix = nodes.new('ShaderNodeMixRGB')
        links.new(geometry.outputs['Backfacing'], mix.inputs[0])
        links.new(front.outputs['Color'], mix.inputs[1])
        if weld:
            back = _texture(nodes, links, image, 'ARTWORK_BACK_UV')
            links.new(back.outputs['Color'], mix.inputs[2])
        else:
            mix.inputs[2].default_value = (.8, .82, .84, 1.)
        color = mix.outputs['Color']
    links.new(color, shader.inputs['Base Color'])
    return result


def apply(root, document, mesh):
    image = bpy.data.images.get(root.get(IMAGE_KEY, ''))
    if image is None:
        mesh['packaging_artwork_status'] = 'EMPTY'
        return
    if root.get(PAGE_KEY) != layout.signature(document):
        mesh['packaging_artwork_status'] = 'LAYOUT_CHANGED_RELOAD'
        return
    from . import softbag
    film = softbag.is_film(document)
    main = material(image, film=film)
    mesh.materials.append(main)
    main_index = len(mesh.materials)-1
    weld_index = main_index
    if film:
        mesh.materials.append(material(image, film=True, weld=True))
        weld_index = len(mesh.materials)-1
    surface = mesh.attributes['packaging_surface_kind']
    masks = mesh.attributes.get('packaging_seal_mask')
    collision = mesh.attributes['packaging_collision']
    components = mesh.attributes.get('packaging_closure_component')
    for face in mesh.polygons:
        if collision.data[face.index].value or components and components.data[face.index].value:
            continue
        if film or surface.data[face.index].value == 0:
            face.material_index = weld_index if masks and masks.data[face.index].value else main_index
    mesh['packaging_artwork_image'] = image.name
    mesh['packaging_artwork_status'] = 'READY'


def load(root, filepath):
    from . import preview
    document = preview.valid_document(root)
    path = bpy.path.abspath(filepath)
    if path.lower().endswith('.svg'):
        raise ValueError('请隐藏工艺辅助图层，将完整 SVG 页面转成 PNG / TIFF 后再载入')
    page = layout.describe(document)
    # Read the file again even if its path is already packed in this blend. Artists commonly
    # overwrite one PNG while editing; reusing a cached image would silently show the old print.
    image = bpy.data.images.load(path, check_existing=False)
    width, height = image.size
    expected = page['size_mm'][0]/page['size_mm'][1]
    if width <= 0 or height <= 0 or abs(width/height-expected) > max(2/height, expected*.001):
        if image.users == 0:
            bpy.data.images.remove(image)
        raise ValueError('ARTWORK_PAGE_ASPECT_MISMATCH: 使用完整页面，勿裁边或自动适配')
    old = {key: root.get(key) for key in (IMAGE_KEY, PAGE_KEY)}
    try:
        image.pack()
        root[IMAGE_KEY] = image.name
        root[PAGE_KEY] = layout.signature(document)
        preview.ensure(root, document)
    except Exception:
        for key, value in old.items():
            if value is None:
                root.pop(key, None)
            else:
                root[key] = value
        raise
    return image


def clear(root):
    from . import preview
    document = preview.valid_document(root)
    old = {key: root.get(key) for key in (IMAGE_KEY, PAGE_KEY)}
    try:
        for key in old:
            root.pop(key, None)
        preview.ensure(root, document)
    except Exception:
        for key, value in old.items():
            if value is not None:
                root[key] = value
        raise
