# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Millimetre paper-model pages. These layers are deliberately not packaging toolpaths."""

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from . import layout, texture

NS = 'http://www.w3.org/2000/svg'
ET.register_namespace('', NS)


def _element(parent, tag, **attributes):
    return ET.SubElement(parent, '{%s}%s' % (NS, tag), {k.replace('_', '-'): str(v) for k, v in attributes.items()})


def render(document, result=None, texture_result=None):
    result = result or layout.evaluate(document)
    layout.assert_current(document, result, require_valid=True)
    textured = document.texture is not None and document.texture['image'] is not None
    if textured:
        texture_result = texture_result or result.get('texture') or texture.evaluate(document, result)
        texture.assert_current(document, texture_result)
    outputs = {}
    for page in result['pages']:
        w, h, margin, pid = (page[k] for k in ('width_mm', 'height_mm', 'margin_mm', 'id'))
        root = ET.Element('{%s}svg' % NS, dict(width=f'{w:g}mm', height=f'{h:g}mm', viewBox=f'0 0 {w:g} {h:g}'))
        meta = _element(root, 'metadata')
        meta.text = json.dumps(dict(kind='PAPER_MODEL_PAGE', page_id=pid, document_id=document.document_id,
                                    input_key=result['input_key'], source_digest=document.source_digest,
                                    unit='mm', layout_validated=True, manufacturing_validated=False,
                                    collision_certified=False, texture_mapped=textured, assembly_animation=False,
                                    texture_asset_sha256=texture_result['asset_sha256'] if textured else None,
                                    texture_backend=texture_result['backend'] if textured else None))
        defs = _element(root, 'defs')
        marker = _element(defs, 'marker', id='paper-arrow', viewBox='0 0 10 10', refX=9, refY=5,
                          markerWidth=4, markerHeight=4, orient='auto')
        _element(marker, 'path', d='M0 0 L10 5 L0 10 Z', fill='#555')
        guide = _element(root, 'g', id='PAPER_PAGE', fill='none', stroke='#bbb', stroke_width=.1)
        _element(guide, 'rect', x=margin, y=margin, width=w-2*margin, height=h-2*margin, stroke_dasharray='1 1')
        _element(root, 'text', x=margin, y=5, font_size=2.2, fill='#555').text = f'PAPER MODEL / {pid} / mm'
        if textured:
            ink = _element(root, 'g', id='PAPER_TEXTURE')
            for fid, row in texture_result['faces'].items():
                if row['page_id'] != pid:
                    continue
                x0, y0, x1, y1 = row['bounds_mm']
                _element(ink, 'image', x=f'{x0:.10g}', y=f'{h-y1:.10g}', width=f'{x1-x0:.10g}', height=f'{y1-y0:.10g}',
                         preserveAspectRatio='none', href='data:image/png;base64,'+row['png_base64'],
                         data_face_id=fid, data_asset_sha256=texture_result['asset_sha256'])
            blank = _element(root, 'g', id='PAPER_GLUE_BLANK', fill='white', stroke='none')
            for patch in result['patches']:
                if patch['page_id'] == pid and patch['kind'] == 'TAB':
                    _element(blank, 'polygon', points=' '.join(f'{x:.10g},{h-y:.10g}' for x, y in patch['polygon_mm']),
                             data_edge_id=patch['edge_id'])
        groups = {name: _element(root, 'g', id=name, fill='none', stroke=color, stroke_width=.15)
                  for name, color in (('PAPER_OUTLINE', '#222'), ('PAPER_FOLD', '#246cbb'), ('PAPER_PAIR', '#555'))}
        groups['PAPER_FOLD'].set('stroke-dasharray', '1.2 .8')
        for row in result['segments']:
            if row['page_id'] != pid:
                continue
            a, b = row['a'], row['b']
            _element(groups['PAPER_FOLD' if row['kind'] == 'FOLD' else 'PAPER_OUTLINE'], 'path',
                     d=f'M{a[0]:.10g} {h-a[1]:.10g} L{b[0]:.10g} {h-b[1]:.10g}',
                     data_edge_id=row['edge_id'], data_face_id=row['face_id'])
        for eid, rows in result['pairs'].items():
            for row in rows:
                if row['page_id'] != pid or not row['paired']:
                    continue
                a, b = row['a'], row['b']
                length = math.dist(a, b)
                nx, ny = -(b[1]-a[1])/length, (b[0]-a[0])/length
                x, y = (a[0]+b[0])/2+nx*1.8, (a[1]+b[1])/2+ny*1.8
                text = _element(groups['PAPER_PAIR'], 'text', x=f'{x:.10g}', y=f'{h-y:.10g}',
                                font_size=1.6, text_anchor='middle', stroke='none', fill='#444',
                                data_edge_id=eid, data_face_id=row['face_id'],
                                data_source_a=row['vertex_ids'][0], data_source_b=row['vertex_ids'][1])
                text.text = eid
                angle = -math.degrees(math.atan2(b[1]-a[1], b[0]-a[0]))
                angle = (angle+90) % 180-90
                text.set('transform', f'rotate({angle:.10g} {x:.10g} {h-y:.10g})')
                start, end = ([a[k]+(b[k]-a[k])*.3+[nx, ny][k]*.8 for k in range(2)],
                              [a[k]+(b[k]-a[k])*.7+[nx, ny][k]*.8 for k in range(2)])
                _element(groups['PAPER_PAIR'], 'path', d=f'M{start[0]:.10g} {h-start[1]:.10g} '
                         f'L{end[0]:.10g} {h-end[1]:.10g}', marker_end='url(#paper-arrow)', data_edge_id=eid,
                         data_source_a=row['vertex_ids'][0], data_source_b=row['vertex_ids'][1])
        outputs[pid] = ET.tostring(root, encoding='unicode', xml_declaration=True)+'\n'
    return outputs


def export(document, filename, result=None):
    pages = render(document, result)
    filename = Path(filename).with_suffix('.svg')
    targets = [(filename if len(pages) == 1 else filename.with_name(filename.stem+f'_page{i:03d}.svg'), text)
               for i, text in enumerate(pages.values(), 1)]
    filename.parent.mkdir(parents=True, exist_ok=True)
    for path, text in targets:
        path.write_text(text, encoding='utf8', newline='\n')
    return [str(path) for path, _text in targets]
