# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Derived print page transforms. Source UVs remain in each owner's dieline millimetres.

This is a single mockup artwork page, not production nesting or a calibrated print workflow.
OUTER is -Z for the carton and FRONT film, +Z for the paired BACK film. An outer-reading
page reflects local x on -Z surfaces, including its guides; the source sketch never mirrors.
"""

import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from . import softbag, svg, templates


def signature(document):
    """Detect an obsolete print page after a structural edit, excluding UIDs and diagnostics."""
    value = [describe(document),
             [(b.role, b.owner_role, b.start_mm, b.end_mm) for _, b in sorted(document.boundaries.items())],
             [(j.role, j.areas_mm) for _, j in sorted(document.joints.items()) if j.kind == 'HEAT_SEAL']]
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode('utf8')).hexdigest()


def describe(document, margin_mm=5.):
    if (isinstance(margin_mm, bool) or not isinstance(margin_mm, (int, float)) or
            not math.isfinite(margin_mm) or margin_mm < 0):
        raise ValueError('ARTWORK_MARGIN_INVALID')
    owners = {}
    for region in document.regions.values():
        owner = region.owner_role
        if owner in owners:
            continue
        points = [p for b in document.boundaries.values() if b.owner_role == owner
                  for p in (b.start_mm, b.end_mm)]
        if not points:
            raise ValueError('ARTWORK_OWNER_EMPTY')
        bounds = [min(p[0] for p in points), min(p[1] for p in points),
                  max(p[0] for p in points), max(p[1] for p in points)]
        negative_z = region.metadata.get('flat_outer_normal_z',
                                         -1 if document.template_id != templates.POUCH or owner == 'FRONT' else 1) < 0
        owners[owner] = {'bounds_mm': bounds, 'offset_mm': list(svg._offset(document, owner)),
                         'mirror_x': negative_z, 'flat_outer_normal_z': -1 if negative_z else 1,
                         'view_side': 'OUTER', 'source_space': 'DIELINE_MM'}
    x0 = min(row['bounds_mm'][0]+row['offset_mm'][0] for row in owners.values())-margin_mm
    y0 = min(row['bounds_mm'][1]+row['offset_mm'][1] for row in owners.values())-margin_mm
    x1 = max(row['bounds_mm'][2]+row['offset_mm'][0] for row in owners.values())+margin_mm
    y1 = max(row['bounds_mm'][3]+row['offset_mm'][1] for row in owners.values())+margin_mm
    return {'schema': 'PACKAGING_ARTWORK_PAGE_V1', 'unit': 'mm', 'source_space': 'DIELINE_MM',
            'uv_layer': 'ARTWORK_UV', 'bounds_mm': [x0, y0, x1, y1], 'size_mm': [x1-x0, y1-y0],
            'owners': owners, 'production_imposition': False, 'bleed_mm': None,
            'guides_are_print_artwork': False, 'calibrated_color': False}


def uv(page, owner, source):
    row = page['owners'][owner]
    x, y = source[:2]
    if row['mirror_x']:
        x = row['bounds_mm'][0]+row['bounds_mm'][2]-x
    dx, dy = row['offset_mm']
    x0, y0, _x1, _y1 = page['bounds_mm']
    w, h = page['size_mm']
    return (x+dx-x0)/w, (y+dy-y0)/h


def source(page, owner, value):
    """Inverse for registration checks and selecting a known point on the original film."""
    x0, y0, _x1, _y1 = page['bounds_mm']
    w, h = page['size_mm']
    row = page['owners'][owner]
    dx, dy = row['offset_mm']
    x, y = value[0]*w+x0-dx, value[1]*h+y0-dy
    if row['mirror_x']:
        x = row['bounds_mm'][0]+row['bounds_mm'][2]-x
    return x, y


def add_uv(mesh, document, face_owners=None):
    """Add an ordinary 0..1 texture page without changing DIELINE_MM or any source data."""
    page = describe(document)
    original = mesh.uv_layers['DIELINE_MM']
    target = mesh.uv_layers.get('ARTWORK_UV') or mesh.uv_layers.new(name='ARTWORK_UV')
    original = mesh.uv_layers['DIELINE_MM']
    for face in mesh.polygons:
        owner = face_owners[face.index] if face_owners is not None else 'DIELINE'
        for index in face.loop_indices:
            target.data[index].uv = uv(page, owner, original.data[index].uv)
    mesh.uv_layers.active = target
    target.active_render = True
    mesh['packaging_artwork_page'] = json.dumps(page, sort_keys=True)
    return page


def dumps(document):
    page = describe(document)
    root = ET.fromstring(svg.dumps(document))
    root.set('data-use', 'MOCKUP_ARTWORK_TEMPLATE')
    root.set('data-guides', 'HIDE_CUT_CREASE_SEAL_PERFORATION_TAPE_PULL_TAB_OPENING_NOMINAL_BEFORE_RASTER_EXPORT')
    ET.SubElement(root, ET.QName(svg.SVG, 'metadata'), {'id': 'ARTWORK_PAGE'}).text = json.dumps(page)
    for layer in root.findall('{'+svg.SVG+'}g'):
        layer.set('data-print', 'false')
        for item in layer:
            owner = item.get('data-owner')
            if layer.get('id') == 'SEAL':
                region = item.get('id')[len(item.get('data-joint'))+1:]
                owner = document.regions[region].owner_role
            row = page['owners'].get(owner)
            if row and row['mirror_x']:
                axis = row['bounds_mm'][0]+row['bounds_mm'][2]+2*row['offset_mm'][0]
                if item.tag == '{'+svg.SVG+'}line':
                    for attr in ('x1', 'x2'):
                        item.set(attr, svg._number(axis-float(item.get(attr))))
                elif item.tag == '{'+svg.SVG+'}rect':
                    item.set('x', svg._number(axis-float(item.get('x'))-float(item.get('width'))))
            item.set('data-view-side', 'OUTER')
    art = ET.SubElement(root, ET.QName(svg.SVG, 'g'), {
        'id': 'ARTWORK', ET.QName(svg.INKSCAPE, 'groupmode'): 'layer',
        ET.QName(svg.INKSCAPE, 'label'): 'ARTWORK · edit here; hide guides before PNG export',
    })
    for owner, row in page['owners'].items():
        x0, y0, x1, y1 = row['bounds_mm']
        dx, dy = row['offset_mm']
        group = ET.SubElement(art, ET.QName(svg.SVG, 'g'), {
            'id': 'ARTWORK_'+owner, 'data-owner': owner, 'data-view-side': 'OUTER',
            'data-mirror-source-x': str(row['mirror_x']).lower(),
            'transform': 'translate({},{})'.format(svg._number(x0+dx), svg._number(-y1-dy)),
            'data-size-mm': '{},{}'.format(svg._number(x1-x0), svg._number(y1-y0)),
        })
        ET.SubElement(group, ET.QName(svg.SVG, 'desc')).text = (
            'Place outer print here, x right / y down. No page crop or automatic fit. '
            'Source mirror is handled by ARTWORK_UV. All process and placement layers are non-print guides. '
            'TAPE_GUIDE marks INNER placement viewed through this OUTER artwork page; it is not outer tape.')
    if document.template_id == templates.POUCH:
        p = document.parameters
        w, h, s = (p[k].value for k in ('POUCH_WIDTH', 'POUCH_HEIGHT', 'SEAL_WIDTH'))
        guides = ET.SubElement(root, ET.QName(svg.SVG, 'g'), {
            'id': 'OPENING_NOMINAL', ET.QName(svg.INKSCAPE, 'groupmode'): 'layer',
            ET.QName(svg.INKSCAPE, 'label'): 'OPENING / NOMINAL · non-print guides',
            'transform': 'scale(1,-1)', 'data-print': 'false',
            'fill': 'none', 'stroke': '#71838a', 'stroke-width': '.2',
        })
        for owner, row in page['owners'].items():
            dx, dy = row['offset_mm']
            ET.SubElement(guides, ET.QName(svg.SVG, 'rect'), {
                'x': str(s+dx), 'y': str(s+dy), 'width': str(w-2*s), 'height': str(h-s),
                'stroke-dasharray': '2,1', 'data-owner': owner, 'data-kind': 'UNSEALED_NOMINAL_NOT_CAPACITY'})
            ET.SubElement(guides, ET.QName(svg.SVG, 'path'), {
                'd': 'M {} {} l 3 4 l 3 -4'.format(w/2-3+dx, h-2+dy),
                'data-owner': owner, 'data-kind': 'OPEN_TOP'})
    ET.indent(root)
    return '<?xml version="1.0" encoding="UTF-8"?>\n'+ET.tostring(root, encoding='unicode')+'\n'


def write(document, path):
    text = dumps(document)
    target = Path(path)
    temporary = target.with_name(target.name+'.tmp')
    temporary.write_text(text, encoding='utf8')
    temporary.replace(target)
