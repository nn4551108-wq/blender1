# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Actual-size planar delivery, retaining the original, upward-Y UV coordinates."""

from pathlib import Path
import xml.etree.ElementTree as ET

from . import easy_open
from .validation import validate

SVG = 'http://www.w3.org/2000/svg'
INKSCAPE = 'http://www.inkscape.org/namespaces/inkscape'
ET.register_namespace('', SVG)
ET.register_namespace('inkscape', INKSCAPE)


def _number(value):
    return format(0 if abs(value) < 1e-8 else value, '.9g')


def _offset(document, owner):
    for region in document.regions.values():
        if region.owner_role == owner:
            return region.metadata.get('layout_offset_mm', (0.0, 0.0))
    return 0.0, 0.0


def dumps(document, margin_mm=5.0):
    issues = validate(document)
    if document.status != 'SOLVED_2D' or any(issue.severity == 'ERROR' for issue in issues):
        raise ValueError('SVG requires a solved and valid 2D document')
    if not document.boundaries:
        raise ValueError('Cannot export an empty dieline')
    points = []
    for boundary in document.boundaries.values():
        dx, dy = _offset(document, boundary.owner_role)
        points.extend((point[0]+dx, point[1]+dy) for point in (boundary.start_mm, boundary.end_mm))
    from . import roll_top
    if roll_top.selected(document):
        for r in roll_top.guides(document).values():
            points.extend(((r[0], r[1]), (r[2], r[3])))
    x0, x1 = min(p[0] for p in points)-margin_mm, max(p[0] for p in points)+margin_mm
    y0, y1 = min(p[1] for p in points)-margin_mm, max(p[1] for p in points)+margin_mm
    root = ET.Element(ET.QName(SVG, 'svg'), {
        'version': '1.1', 'width': _number(x1-x0)+'mm', 'height': _number(y1-y0)+'mm',
        'viewBox': ' '.join(_number(v) for v in (x0, -y1, x1-x0, y1-y0)),
        'data-packaging-version': document.schema_version, 'data-unit': 'mm',
    })
    ET.SubElement(root, ET.QName(SVG, 'title')).text = document.template_id
    # The original endpoint coordinates and UV source are embedded independently of page layout.
    ET.SubElement(root, ET.QName(SVG, 'metadata'), {'id': 'PACKAGING_DOCUMENT'}).text = document.dumps()
    holes = easy_open.cut_roles(document) if easy_open.selected(document) else set()
    kinds = [('CUT', '#111111'), ('CREASE', '#206bc4')]
    if holes:
        kinds.append(('PERFORATION', '#111111'))
    for kind, color in kinds:
        layer = ET.SubElement(root, ET.QName(SVG, 'g'), {
            'id': kind, ET.QName(INKSCAPE, 'groupmode'): 'layer', ET.QName(INKSCAPE, 'label'): kind,
            'transform': 'scale(1,-1)', 'fill': 'none', 'stroke': color, 'stroke-width': '0.15',
        })
        if kind == 'CREASE':
            layer.set('stroke-dasharray', '2,1')
        for _, boundary in sorted(document.boundaries.items()):
            if document.regions.get(boundary.owner_role) and not document.regions[boundary.owner_role].metadata.get('printable', True):
                from . import spout
                if spout.selected(document):
                    continue  # Plastic reference outlines are not film knife lines.
            if ('PERFORATION' if boundary.role in holes else boundary.kind) != kind:
                continue
            dx, dy = _offset(document, boundary.owner_role)
            ET.SubElement(layer, ET.QName(SVG, 'line'), {
                'id': boundary.role, 'data-owner': boundary.owner_role, 'data-uv-space': 'DIELINE_MM',
                'x1': _number(boundary.start_mm[0]+dx), 'y1': _number(boundary.start_mm[1]+dy),
                'x2': _number(boundary.end_mm[0]+dx), 'y2': _number(boundary.end_mm[1]+dy),
                'data-uv-start-mm': ','.join(_number(v) for v in boundary.start_mm),
                'data-uv-end-mm': ','.join(_number(v) for v in boundary.end_mm),
            })
    if holes:
        guides = easy_open.guides(document)
        for name, key in (('TAPE_GUIDE', 'tape_rect_mm'), ('PULL_TAB_GUIDE', 'tab_rect_mm')):
            layer = ET.SubElement(root, ET.QName(SVG, 'g'), {
                'id': name, ET.QName(INKSCAPE, 'groupmode'): 'layer', ET.QName(INKSCAPE, 'label'): name,
                'transform': 'scale(1,-1)', 'fill': 'none', 'stroke': '#329452', 'stroke-width': '.15',
                'stroke-dasharray': '1,1', 'data-print': 'false', 'data-use': 'PLACEMENT_ONLY',
            })
            x0, y0, x1, y1 = guides[key]
            ET.SubElement(layer, ET.QName(SVG, 'rect'), {
                'id': name+'_LID_TOP', 'data-owner': 'DIELINE', 'data-region': 'LID_TOP',
                'data-material-side': 'INNER' if name == 'TAPE_GUIDE' else 'RETAINED_LID_MATERIAL',
                'data-uv-space': 'DIELINE_MM', 'x': _number(x0), 'y': _number(y0),
                'width': _number(x1-x0), 'height': _number(y1-y0),
            })
    seals = [joint for _, joint in sorted(document.joints.items()) if joint.kind == 'HEAT_SEAL']
    if seals:
        layer = ET.SubElement(root, ET.QName(SVG, 'g'), {
            'id': 'SEAL', ET.QName(INKSCAPE, 'groupmode'): 'layer', ET.QName(INKSCAPE, 'label'): 'SEAL',
            'transform': 'scale(1,-1)', 'fill': '#e3b341', 'fill-opacity': '0.25',
            'stroke': '#a66a00', 'stroke-width': '0.1',
        })
        for joint in seals:
            if joint.metadata.get('schema') == 'SPOUT_ANNULAR_INSTALL_V1':
                for region in joint.region_roles:
                    dx, dy = _offset(document, document.regions[region].owner_role)
                    loops = [joint.metadata['outer_loop_mm'], joint.metadata['inner_loop_mm']]
                    path = ' '.join('M '+' L '.join(_number(x+dx)+','+_number(y+dy) for x, y in loop)+' Z' for loop in loops)
                    ET.SubElement(layer, ET.QName(SVG, 'path'), {
                        'id': joint.role+'_'+region, 'data-joint': joint.role, 'data-owner': document.regions[region].owner_role,
                        'data-uv-space': 'DIELINE_MM', 'd': path, 'fill-rule': 'evenodd'})
                continue
            if joint.metadata.get('schema') == 'ARC_BAND_PAIR_V1':
                for index, (region, band) in enumerate(zip(joint.region_roles, joint.metadata['bands_mm'])):
                    dx, dy = _offset(document, document.regions[region].owner_role)
                    ET.SubElement(layer, ET.QName(SVG, 'polygon'), {
                        'id': joint.role+'_'+region, 'data-joint': joint.role, 'data-owner': document.regions[region].owner_role,
                        'data-uv-space': 'DIELINE_MM', 'data-seal-width-basis': 'REFERENCE_VERTICAL',
                        'points': ' '.join(_number(x+dx)+','+_number(y+dy) for x, y in band)})
                continue
            for index, (region_role, area) in enumerate(zip(joint.region_roles, joint.areas_mm)):
                dx, dy = _offset(document, document.regions[region_role].owner_role)
                ET.SubElement(layer, ET.QName(SVG, 'rect'), {
                    'id': joint.role+'_'+region_role+('_'+str(index) if len(set(joint.region_roles)) == 1 else ''),
                    'data-joint': joint.role,
                    'x': _number(area[0]+dx), 'y': _number(area[1]+dy),
                    'width': _number(area[2]-area[0]), 'height': _number(area[3]-area[1]),
                })
    if roll_top.selected(document):
        for name, r in roll_top.guides(document).items():
            layer = ET.SubElement(root, ET.QName(SVG, 'g'), {'id': name,
                ET.QName(INKSCAPE, 'groupmode'): 'layer', ET.QName(INKSCAPE, 'label'): name,
                'transform': 'scale(1,-1)', 'fill': 'none', 'stroke': '#228866',
                'stroke-width': '.15', 'stroke-dasharray': '2,1', 'data-print': 'false',
                'data-use': 'UNCALIBRATED_PLACEMENT', 'data-owner': 'FRONT', 'data-uv-space': 'DIELINE_MM'})
            ET.SubElement(layer, ET.QName(SVG, 'rect'), {'x': _number(r[0]), 'y': _number(r[1]),
                'width': _number(r[2]-r[0]), 'height': _number(r[3]-r[1])})
    from . import spout, zipper
    if spout.selected(document):
        layer = ET.SubElement(root, ET.QName(SVG, 'g'), {'id': 'PART_REFERENCE',
            ET.QName(INKSCAPE, 'groupmode'): 'layer', ET.QName(INKSCAPE, 'label'): 'PART_REFERENCE',
            'transform': 'scale(1,-1)', 'fill': 'none', 'stroke': '#228899',
            'stroke-width': '.15', 'data-print': 'false', 'data-use': 'PLASTIC_REFERENCE_ONLY'})
        dx, dy = _offset(document, 'SPOUT')
        for _, b in sorted(document.boundaries.items()):
            if b.owner_role != 'SPOUT':
                continue
            ET.SubElement(layer, ET.QName(SVG, 'line'), {
                'id': b.role, 'data-owner': 'SPOUT', 'data-uv-space': 'DIELINE_MM',
                'x1': _number(b.start_mm[0]+dx), 'y1': _number(b.start_mm[1]+dy),
                'x2': _number(b.end_mm[0]+dx), 'y2': _number(b.end_mm[1]+dy)})
    if zipper.selected(document):
        c = zipper.config(document)
        layer = ET.SubElement(root, ET.QName(SVG, 'g'), {'id': 'ZIPPER_PATH',
            ET.QName(INKSCAPE, 'groupmode'): 'layer', ET.QName(INKSCAPE, 'label'): 'ZIPPER_PATH',
            'transform': 'scale(1,-1)', 'fill': 'none', 'stroke': '#228899',
            'stroke-width': '.15', 'stroke-dasharray': '2,1', 'data-print': 'false'})
        for owner in zipper.OWNERS[2:]:
            dx, dy = _offset(document, owner)
            y = c['height']-c['margin']+dy
            ET.SubElement(layer, ET.QName(SVG, 'line'), {'data-owner': owner,
                'data-uv-space': 'DIELINE_MM', 'x1': _number(c['seal']+c['end']+dx),
                'x2': _number(c['width']-c['seal']-c['end']+dx), 'y1': _number(y), 'y2': _number(y)})
    ET.indent(root)
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def write(document, path):
    text = dumps(document)
    path = Path(path)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(text, encoding='utf-8')
    temporary.replace(path)
