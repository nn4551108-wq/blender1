# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""R3-1 pure document-to-pieces bridge. C++ owns geometry; no Blender scene is modified."""

import math

try:
    import _bpy_papermodel as _native
except ImportError:
    _native = None

TOLERANCE_MM = .0001


class UnfoldError(ValueError):
    def __init__(self, code, report=None):
        super().__init__(code)
        self.report = report or dict(code=code, geometry_passed=False, isometric=False)


def _inputs(document):
    document.check()
    source = document.source
    vertex_ids = [r['id'] for r in source['vertices']]
    face_ids = [r['id'] for r in source['faces']]
    vi = {key: i for i, key in enumerate(vertex_ids)}
    kept = [tuple(vi[v] for v in e['vertices']) for e in source['edges'] if document.seams[e['id']] == 'KEEP']
    return ([r['co_mm'] for r in source['vertices']],
            [[vi[v] for v in r['vertices']] for r in source['faces']], kept,
            face_ids.index(document.root_face_id))


def evaluate(document):
    """Return diagnostics for a valid but incompatible kept cycle; never silently add a cut."""
    arguments = _inputs(document)
    if _native is None:
        raise UnfoldError('PAPER_CPP_KERNEL_UNAVAILABLE')
    vids = [r['id'] for r in document.source['vertices']]
    fids = [r['id'] for r in document.source['faces']]
    edge_ids = {tuple(sorted(e['vertices'])): e['id'] for e in document.source['edges']}

    def edge_id(indices):
        return edge_ids.get(tuple(sorted(vids[i] for i in indices))) if min(indices) >= 0 else None

    try:
        native = _native.unfold(*arguments, TOLERANCE_MM)
    except ValueError as error:
        report = dict(code=str(error), geometry_passed=False, isometric=False,
                      edge_id=edge_id(getattr(error, 'edge', (-1, -1))),
                      face_id=fids[error.face] if 0 <= getattr(error, 'face', -1) < len(fids) else None)
        raise UnfoldError(str(error), report) from error
    faces, pieces = {}, {}
    for fid, source, row in zip(fids, document.source['faces'], native['faces']):
        piece = 'P%06d' % row['component']
        pieces.setdefault(piece, []).append(fid)
        faces[fid] = dict(face_id=fid, source_vertex_ids=list(source['vertices']), piece_id=piece,
                          flat_mm=row['flat_mm'], source_to_flat=row['to_flat'], flat_to_source=row['to_source'],
                          parent_face_id=fids[row['parent']] if row['parent'] >= 0 else None,
                          parent_edge_id=edge_id(row['parent_edge']))
    diagnostics = [dict(code='PAPER_UNCUT_CYCLE_NOT_FLATTENABLE', severity='ERROR',
                        edge_id=edge_id(c['edge']), face_ids=[fids[i] for i in c['faces']],
                        residual_mm=c['residual_mm']) for c in native['closure_errors']]
    return dict(kind='PAPER_MODEL_UNFOLD_GEOMETRY', document_id=document.document_id,
                source_digest=document.source_digest, input_key=document.derivation_key(),
                backend='CPP_PAPER_MODEL_V1', unit='mm', faces=faces, pieces=pieces,
                geometry_passed=native['isometric'], isometric=native['isometric'],
                max_edge_error_mm=native['max_edge_error_mm'],
                max_closure_error_mm=native['max_closure_error_mm'],
                max_roundtrip_error_mm=native['max_roundtrip_error_mm'], tolerance_mm=TOLERANCE_MM,
                diagnostics=diagnostics, source_unchanged=True, layout_validated=False,
                overlap_checked=False, manufacturing_validated=False, collision_certified=False,
                texture_mapped=False, assembly_animation=False)


def unfold(document):
    result = evaluate(document)
    if not result['geometry_passed']:
        raise UnfoldError('PAPER_UNCUT_CYCLE_NOT_FLATTENABLE', result)
    return result


def assert_current(document, result):
    document.check()
    if (result.get('kind') != 'PAPER_MODEL_UNFOLD_GEOMETRY' or not result.get('geometry_passed') or
            result.get('input_key') != document.derivation_key() or
            result.get('document_id') != document.document_id):
        raise UnfoldError('PAPER_RESULT_STALE')


def source_point(document, result, face_id, point_mm):
    """Follow the saved face's native inverse rigid transform, never a live face-array index."""
    assert_current(document, result)
    if face_id not in result['faces']:
        raise UnfoldError('PAPER_FACE_ID_UNKNOWN')
    if (len(point_mm) != 2 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                                not math.isfinite(v) for v in point_mm)):
        raise UnfoldError('PAPER_FLAT_POINT_INVALID')
    face = result['faces'][face_id]
    ring = face['flat_mm']
    for a, b in zip(ring, (*ring[1:], ring[0])):
        side = (b[0]-a[0])*(point_mm[1]-a[1])-(b[1]-a[1])*(point_mm[0]-a[0])
        if side < -TOLERANCE_MM*math.dist(a, b):
            raise UnfoldError('PAPER_FLAT_POINT_OUTSIDE_FACE')
    m = face['flat_to_source']
    return tuple(m[i][0]*point_mm[0]+m[i][1]*point_mm[1]+m[i][3] for i in range(3))
