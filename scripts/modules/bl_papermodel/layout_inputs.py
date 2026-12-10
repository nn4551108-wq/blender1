# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Storage-only page recipes. No native kernel, scene data or derived polygons persist here."""

from .document import IDENTIFIER, _number


def topology(document):
    edge_ids = {tuple(sorted(row['vertices'])): row['id'] for row in document.source['edges']}
    uses = {eid: [] for eid in document.seams}
    faces = [row['id'] for row in document.source['faces']]
    adjacency = {fid: [] for fid in faces}
    for row in document.source['faces']:
        ring = row['vertices']
        for i, (a, b) in enumerate(zip(ring, ring[1:]+ring[:1])):
            uses[edge_ids[tuple(sorted((a, b)))]].append(dict(face_id=row['id'], vertex_ids=[a, b], index=i))
    for eid, rows in uses.items():
        if document.seams[eid] == 'KEEP':
            if len(rows) != 2:
                raise ValueError('PAPER_KEEP_REQUIRES_TWO_FACES')
            a, b = (row['face_id'] for row in rows)
            adjacency[a].append(b)
            adjacency[b].append(a)
    groups, assigned = {}, set()
    order = [document.root_face_id]+[f for f in faces if f != document.root_face_id]
    for anchor in order:
        if anchor in assigned:
            continue
        pending, group = [anchor], set()
        while pending:
            fid = pending.pop()
            if fid not in group:
                group.add(fid)
                pending.extend(adjacency[fid])
        groups[anchor] = [f for f in faces if f in group]
        assigned.update(group)
    return uses, groups


def _fields(value, fields):
    if not isinstance(value, dict) or set(value) != set(fields):
        raise ValueError('PAPER_LAYOUT_FIELDS')


def check(document):
    recipe = document.layout
    _fields(recipe, ('pages', 'placements', 'tabs', 'piece_gap_mm'))
    if not 0 <= _number(recipe['piece_gap_mm']) <= 1000:
        raise ValueError('PAPER_PIECE_GAP_DOMAIN')
    pages = recipe['pages']
    if not isinstance(pages, list) or not 1 <= len(pages) <= 64:
        raise ValueError('PAPER_PAGE_BUDGET')
    page_ids = set()
    for page in pages:
        _fields(page, ('id', 'width_mm', 'height_mm', 'margin_mm'))
        pid = page['id']
        if not isinstance(pid, str) or not IDENTIFIER.fullmatch(pid) or pid in page_ids:
            raise ValueError('PAPER_PAGE_ID')
        w, h, margin = (_number(page[k]) for k in ('width_mm', 'height_mm', 'margin_mm'))
        if not (0 < w <= 100000 and 0 < h <= 100000 and 0 <= margin < min(w, h)/2):
            raise ValueError('PAPER_PAGE_DOMAIN')
        page_ids.add(pid)
    uses, groups = topology(document)
    if not isinstance(recipe['placements'], dict) or set(recipe['placements']) != set(groups):
        raise ValueError('PAPER_PIECE_PLACEMENT_IDS')
    for position in recipe['placements'].values():
        _fields(position, ('page_id', 'offset_mm', 'angle_radians'))
        if not isinstance(position['page_id'], str) or position['page_id'] not in page_ids:
            raise ValueError('PAPER_PIECE_PAGE_REFERENCE')
        xy = position['offset_mm']
        if not isinstance(xy, (list, tuple)) or len(xy) != 2 or any(abs(_number(v)) > 1e9 for v in xy):
            raise ValueError('PAPER_PIECE_POSITION')
        if abs(_number(position['angle_radians'])) > 1e6:
            raise ValueError('PAPER_PIECE_ANGLE')
    if not isinstance(recipe['tabs'], dict) or not set(recipe['tabs']) <= set(uses):
        raise ValueError('PAPER_TAB_EDGE_REFERENCE')
    for eid, tab in recipe['tabs'].items():
        _fields(tab, ('owner_face_id', 'width_mm'))
        if (document.seams[eid] != 'CUT' or len(uses[eid]) != 2 or not isinstance(tab['owner_face_id'], str) or
                tab['owner_face_id'] not in {u['face_id'] for u in uses[eid]}):
            raise ValueError('PAPER_TAB_OWNER_OR_SEAM')
        if not 0 < _number(tab['width_mm']) <= 10000:
            raise ValueError('PAPER_TAB_WIDTH')
