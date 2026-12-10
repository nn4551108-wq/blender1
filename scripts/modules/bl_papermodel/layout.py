# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""R3-2 input editing and stable-ID orchestration. C++ owns tab/overlap/clearance geometry."""

from copy import deepcopy
import math

from .document import LAYOUT_SCHEMA, SCHEMA
from .layout_inputs import topology
from . import unfold


def page_offsets(result):
    """Display pages side by side; these offsets are never written to the page recipe."""
    x, offsets = 0, {}
    for page in result['pages']:
        offsets[page['id']] = x
        x += page['width_mm']+20
    return offsets


def transform(point, placement, *, inverse=False):
    c, s = math.cos(placement['angle_radians']), math.sin(placement['angle_radians'])
    x, y = point
    dx, dy = placement['offset_mm']
    if inverse:
        x, y = x-dx, y-dy
        return (c*x+s*y, -s*x+c*y)
    return (c*x-s*y+dx, s*x+c*y+dy)


def _shapes(document, geometry):
    uses, groups = topology(document)
    owner = {fid: anchor for anchor, fids in groups.items() for fid in fids}
    patches, faces, segments, pairs = [], {}, [], {}
    positions = document.layout['placements']
    for fid, row in geometry['faces'].items():
        anchor = owner[fid]
        position = positions[anchor]
        polygon = [transform(p, position) for p in row['flat_mm']]
        faces[fid] = dict(row, anchor_face_id=anchor, page_id=position['page_id'], page_mm=polygon)
        patches.append(dict(id=fid, face_id=fid, kind='FACE', anchor_face_id=anchor,
                            page_id=position['page_id'], polygon_mm=polygon))
    for eid, rows in uses.items():
        tab = document.layout['tabs'].get(eid)
        for i, row in enumerate(rows):
            fid, k = row['face_id'], row['index']
            anchor, face = owner[fid], faces[fid]
            points = face['page_mm']
            a, b = points[k], points[(k+1) % len(points)]
            position = positions[anchor]
            state = document.seams[eid]
            is_tab = tab is not None and tab['owner_face_id'] == fid
            base = dict(edge_id=eid, face_id=fid, anchor_face_id=anchor,
                        page_id=position['page_id'], a=a, b=b)
            if state == 'CUT' or i == 0:
                segments.append(dict(base, kind='FOLD' if state == 'KEEP' or is_tab else 'OUTLINE'))
            if state == 'CUT':
                pairs.setdefault(eid, []).append(dict(base, vertex_ids=list(row['vertex_ids']),
                                                       paired=len(rows) == 2, has_tab=is_tab))
            if is_tab:
                ring = geometry['faces'][fid]['flat_mm']
                polygon = [transform(p, position) for p in
                           unfold._native.tab(ring[k], ring[(k+1) % len(ring)], tab['width_mm'])]
                patches.append(dict(id='TAB_'+eid, face_id=fid, edge_id=eid, kind='TAB',
                                    anchor_face_id=anchor, page_id=position['page_id'], polygon_mm=polygon))
                segments.extend(dict(base, kind='OUTLINE', a=p, b=q)
                                for p, q in zip(polygon, polygon[1:]))
    return faces, patches, segments, pairs


def evaluate(document):
    document.check()
    if document.layout is None:
        raise ValueError('PAPER_LAYOUT_NOT_INITIALIZED')
    geometry = unfold.unfold(document)
    faces, patches, segments, pairs = _shapes(document, geometry)
    anchors = list(document.layout['placements'])
    pages = document.layout['pages']
    page_ids = [page['id'] for page in pages]
    native = unfold._native.check_layout(
        [(anchors.index(p['anchor_face_id']), page_ids.index(p['page_id']), p['polygon_mm']) for p in patches],
        [(p['width_mm'], p['height_mm'], p['margin_mm']) for p in pages], document.layout['piece_gap_mm'])
    diagnostics = []
    for row in native:
        diagnostics.append(dict(code=row['code'], severity='ERROR',
                                patch_ids=[patches[i]['id'] for i in (row['first'], row['second']) if i >= 0],
                                page_id=patches[row['first']]['page_id'],
                                area_mm2=row['area_mm2'], distance_mm=row['distance_mm']))
    return dict(kind='PAPER_MODEL_PAGE_LAYOUT', backend='CPP_PAPER_MODEL_LAYOUT_V1',
                document_id=document.document_id, input_key=document.derivation_key(),
                geometry=geometry, faces=faces, patches=patches, segments=segments, pairs=pairs,
                pages=deepcopy(pages), diagnostics=diagnostics,
                geometry_passed=True, layout_validated=not diagnostics, overlap_checked=True,
                page_bounds_checked=True, piece_gap_checked=True,
                manufacturing_validated=False, collision_certified=False,
                texture_mapped=False, assembly_animation=False, unit='mm', tolerance_mm=unfold.TOLERANCE_MM)


def assert_current(document, result, *, require_valid=False):
    document.check()
    if (result.get('kind') != 'PAPER_MODEL_PAGE_LAYOUT' or
            result.get('input_key') != document.derivation_key() or
            result.get('document_id') != document.document_id):
        raise ValueError('PAPER_LAYOUT_RESULT_STALE')
    if require_valid and not result.get('layout_validated'):
        raise ValueError('PAPER_LAYOUT_INVALID')


def source_point(document, result, face_id, page_id, point_mm):
    assert_current(document, result)
    if face_id not in result['faces'] or result['faces'][face_id]['page_id'] != page_id:
        raise ValueError('PAPER_PAGE_FACE_REFERENCE')
    row = result['faces'][face_id]
    placement = document.layout['placements'][row['anchor_face_id']]
    if len(point_mm) != 2 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                               not math.isfinite(v) for v in point_mm):
        raise ValueError('PAPER_FLAT_POINT_INVALID')
    return unfold.source_point(document, result['geometry'], face_id, transform(point_mm, placement, inverse=True))


def attach(document, *, tab_width_mm=2):
    document.check()
    if document.layout is not None:
        return deepcopy(document)
    unfold.unfold(document)
    candidate = deepcopy(document)
    uses, groups = topology(candidate)
    candidate.schema = LAYOUT_SCHEMA
    candidate.layout = dict(pages=[dict(id='PAGE_001', width_mm=210, height_mm=297, margin_mm=10)],
                            piece_gap_mm=2,
                            placements={anchor: dict(page_id='PAGE_001', offset_mm=[0, 0], angle_radians=0)
                                        for anchor in groups},
                            tabs={eid: dict(owner_face_id=rows[0]['face_id'], width_mm=tab_width_mm)
                                  for eid, rows in uses.items() if candidate.seams[eid] == 'CUT' and len(rows) == 2})
    candidate.check()
    return pack(candidate)


def pack(document):
    """Deterministic shelf placement of full patch bounds; no optimal nesting claim."""
    candidate = deepcopy(document)
    geometry = unfold.unfold(candidate)
    _, patches, _, _ = _shapes(candidate, geometry)
    pages = candidate.layout['pages']
    gap = candidate.layout['piece_gap_mm']
    page_index, x, y, row_height = 0, pages[0]['margin_mm'], pages[0]['margin_mm'], 0
    for anchor, position in candidate.layout['placements'].items():
        own = [point for patch in patches if patch['anchor_face_id'] == anchor for point in patch['polygon_mm']]
        lo = [min(p[k] for p in own) for k in range(2)]
        hi = [max(p[k] for p in own) for k in range(2)]
        w, h = (hi[k]-lo[k] for k in range(2))
        while True:
            page = pages[page_index]
            margin = page['margin_mm']
            if x+w > page['width_mm']-margin+unfold.TOLERANCE_MM:
                x, y, row_height = margin, y+row_height+gap, 0
            if w <= page['width_mm']-2*margin and y+h <= page['height_mm']-margin+unfold.TOLERANCE_MM:
                break
            page_index += 1
            if page_index == len(pages):
                first = pages[0]
                if w > first['width_mm']-2*first['margin_mm'] or h > first['height_mm']-2*first['margin_mm']:
                    raise ValueError('PAPER_PIECE_DOES_NOT_FIT_PAGE')
                if len(pages) >= 64:
                    raise ValueError('PAPER_PAGE_BUDGET')
                used = {p['id'] for p in pages}
                i = 1
                while 'PAGE_%03d' % i in used:
                    i += 1
                pages.append(dict(first, id='PAGE_%03d' % i))
            x = y = pages[page_index]['margin_mm']
            row_height = 0
        position['offset_mm'] = [position['offset_mm'][0]+x-lo[0], position['offset_mm'][1]+y-lo[1]]
        position['page_id'] = page['id']
        x += w+gap
        row_height = max(row_height, h)
    candidate.check()
    return candidate


def place(document, anchor, *, page_id, offset_mm, angle_radians):
    candidate = deepcopy(document)
    if candidate.layout is None or anchor not in candidate.layout['placements']:
        raise ValueError('PAPER_PIECE_ID_UNKNOWN')
    candidate.layout['placements'][anchor] = dict(page_id=page_id, offset_mm=list(offset_mm),
                                                 angle_radians=angle_radians)
    candidate.check()
    return candidate


def set_tab(document, edge_id, owner_face_id, width_mm, *, enabled=True):
    candidate = deepcopy(document)
    if edge_id not in candidate.seams:
        raise ValueError('PAPER_TAB_EDGE_REFERENCE')
    if enabled:
        candidate.layout['tabs'][edge_id] = dict(owner_face_id=owner_face_id, width_mm=width_mm)
    else:
        candidate.layout['tabs'].pop(edge_id, None)
    candidate.check()
    return candidate


def set_seam(document, edge_id, state):
    """Join at the new anchor, or split without moving existing page faces. Pure, atomic candidate."""
    before = evaluate(document)
    if edge_id not in document.seams or state not in ('CUT', 'KEEP'):
        raise ValueError('PAPER_SEAM_REFERENCE')
    if document.seams[edge_id] == state:
        return deepcopy(document)
    candidate = deepcopy(document)
    saved, saved_texture, saved_schema = candidate.layout, candidate.texture, candidate.schema
    candidate.layout, candidate.texture, candidate.schema = None, None, SCHEMA
    candidate.seams[edge_id] = state
    geometry = unfold.unfold(candidate)
    uses, groups = topology(candidate)
    candidate.layout, candidate.texture, candidate.schema = saved, saved_texture, saved_schema
    positions = {}
    for anchor in groups:
        target = before['faces'][anchor]['page_mm']
        points = geometry['faces'][anchor]['flat_mm']
        angle = math.atan2(target[1][1]-target[0][1], target[1][0]-target[0][0])-math.atan2(
            points[1][1]-points[0][1], points[1][0]-points[0][0])
        rotated = transform(points[0], dict(angle_radians=angle, offset_mm=[0, 0]))
        positions[anchor] = dict(page_id=before['faces'][anchor]['page_id'], angle_radians=angle,
                                 offset_mm=[target[0][k]-rotated[k] for k in range(2)])
    saved['placements'] = positions
    if state == 'KEEP':
        saved['tabs'].pop(edge_id, None)
    elif len(uses[edge_id]) == 2:
        saved['tabs'][edge_id] = dict(owner_face_id=uses[edge_id][0]['face_id'], width_mm=2)
    candidate.check()
    return candidate
