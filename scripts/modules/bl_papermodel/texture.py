# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Independent paper-model texture inputs and derived print coverage. Geometry lives in C++."""

import base64
from copy import deepcopy
import hashlib
import math
from pathlib import Path

from .document import TEXTURE_SCHEMA, _number
from . import layout, texture_png, unfold

POLICY = dict(uv_origin='BOTTOM_LEFT', sampling='NEAREST_CLAMP',
              triangulation='CORNER_FAN_V1', bleed_policy='CLAMP_FACE_EDGE')


class TextureError(ValueError):
    def __init__(self, code, diagnostics):
        self.report = dict(code=code, texture_mapped=False, diagnostics=diagnostics)
        ids = sorted({pid for row in diagnostics for pid in row['patch_ids']})
        super().__init__(code+' / '+' / '.join(ids[:8]))


def _fields(value, keys):
    if not isinstance(value, dict) or set(value) != set(keys):
        raise ValueError('PAPER_TEXTURE_FIELDS')


def image_bytes(image):
    _fields(image, ('name', 'sha256', 'png_base64', 'external_path'))
    if (not isinstance(image['name'], str) or not 0 < len(image['name']) <= 256 or
            not isinstance(image['external_path'], str) or len(image['external_path']) > 8192 or
            not isinstance(image['png_base64'], str) or len(image['png_base64']) > texture_png.MAX_BYTES*4//3+8):
        raise ValueError('PAPER_TEXTURE_IMAGE_FIELDS')
    try:
        data = base64.b64decode(image['png_base64'], validate=True)
    except (ValueError, TypeError) as error:
        raise ValueError('PAPER_TEXTURE_IMAGE_ENCODING') from error
    if hashlib.sha256(data).hexdigest() != image['sha256']:
        raise ValueError('PAPER_TEXTURE_IMAGE_DIGEST')
    texture_png.decode(data)
    return data


def check(document):
    recipe = document.texture
    _fields(recipe, (*POLICY, 'uv', 'image', 'bleed_mm', 'pixels_per_mm'))
    if any(recipe[key] != value for key, value in POLICY.items()):
        raise ValueError('PAPER_TEXTURE_POLICY')
    if not 0 <= _number(recipe['bleed_mm']) <= 5 or not 1 <= _number(recipe['pixels_per_mm']) <= 40:
        raise ValueError('PAPER_TEXTURE_BLEED_OR_RESOLUTION_DOMAIN')
    uv = recipe['uv']
    if not isinstance(uv, dict) or set(uv) != {f['id'] for f in document.source['faces']}:
        raise ValueError('PAPER_TEXTURE_MISSING_FACE_UV')
    for face in document.source['faces']:
        rows = uv[face['id']]
        if not isinstance(rows, list) or len(rows) != len(face['vertices']):
            raise ValueError('PAPER_TEXTURE_UV_COUNT')
        for p in rows:
            if not isinstance(p, (list, tuple)) or len(p) != 2 or any(not 0 <= _number(x) <= 1 for x in p):
                raise ValueError('PAPER_TEXTURE_UV_DOMAIN')
    if recipe['image'] is not None:
        image_bytes(recipe['image'])


def with_uv(document, uv):
    candidate = layout.attach(document)
    candidate.schema = TEXTURE_SCHEMA
    if candidate.texture is None:
        candidate.texture = dict(POLICY, uv=deepcopy(uv), image=None, bleed_mm=.25, pixels_per_mm=8)
    else:
        candidate.texture['uv'] = deepcopy(uv)
    candidate.check()
    return candidate


def load_image(document, filename, *, uv=None, bleed_mm=.25, pixels_per_mm=8):
    if uv is None and document.texture is None:
        raise ValueError('PAPER_TEXTURE_SOURCE_UV_MISSING')
    candidate = with_uv(document, uv) if uv is not None else deepcopy(document)
    filename = Path(filename).resolve()
    if filename.stat().st_size > texture_png.MAX_BYTES:
        raise ValueError('PAPER_TEXTURE_PNG_FORMAT_OR_BUDGET')
    data = filename.read_bytes()
    texture_png.decode(data)
    candidate.texture.update(image=dict(name=filename.name, sha256=hashlib.sha256(data).hexdigest(),
                                        png_base64=base64.b64encode(data).decode('ascii'), external_path=str(filename)),
                             bleed_mm=bleed_mm, pixels_per_mm=pixels_per_mm)
    candidate.check()
    return candidate


def clear(document):
    candidate = deepcopy(document)
    if candidate.texture is not None:
        candidate.texture['image'] = None
    return candidate


def assert_image_current(document):
    """Embedded PNG is portable; an existing external file must still match its content hash."""
    image = document.texture['image']
    data = image_bytes(image)
    filename = Path(image['external_path']) if image['external_path'] else None
    try:
        if filename is not None and filename.exists():
            if not filename.is_file():
                raise ValueError('PAPER_TEXTURE_IMAGE_SOURCE_UNREADABLE')
            if filename.stat().st_size > texture_png.MAX_BYTES or hashlib.sha256(filename.read_bytes()).hexdigest() != image['sha256']:
                raise ValueError('PAPER_TEXTURE_IMAGE_CONTENT_CHANGED')
            return data, 'EXTERNAL_VERIFIED'
    except OSError as error:
        raise ValueError('PAPER_TEXTURE_IMAGE_SOURCE_UNREADABLE') from error
    return data, 'EMBEDDED_COPY'


def evaluate(document, result=None):
    result = result or layout.evaluate(document)
    layout.assert_current(document, result, require_valid=True)
    if document.texture is None or document.texture['image'] is None:
        raise ValueError('PAPER_TEXTURE_NOT_LOADED')
    data, asset_status = assert_image_current(document)
    recipe = document.texture
    edge_ids = {tuple(sorted(e['vertices'])): e['id'] for e in document.source['edges']}
    face_patches = {p['face_id']: p for p in result['patches'] if p['kind'] == 'FACE'}
    faces, patches = {}, []
    for source in document.source['faces']:
        fid, ids = source['id'], source['vertices']
        row = result['faces'][fid]
        widths = []
        for a, b in zip(ids, ids[1:]+ids[:1]):
            eid = edge_ids[tuple(sorted((a, b)))]
            tab = document.layout['tabs'].get(eid)
            widths.append(recipe['bleed_mm'] if document.seams[eid] == 'CUT' and
                          (tab is None or tab['owner_face_id'] != fid) else 0)
        coverage = unfold._native.texture_coverage(row['page_mm'], widths)
        faces[fid] = dict(face_id=fid, page_id=row['page_id'], coverage_mm=coverage,
                          uv=deepcopy(recipe['uv'][fid]), page_mm=row['page_mm'], edge_widths_mm=widths)
        patches.append(dict(face_patches[fid], polygon_mm=coverage))
    patches.extend(p for p in result['patches'] if p['kind'] == 'TAB')
    page_ids = [p['id'] for p in result['pages']]
    anchors = list(document.layout['placements'])
    diagnostics = unfold._native.check_layout(
        [(anchors.index(p['anchor_face_id']), page_ids.index(p['page_id']), p['polygon_mm']) for p in patches],
        [(p['width_mm'], p['height_mm'], p['margin_mm']) for p in result['pages']], 0)
    if diagnostics:
        code = 'PAPER_TEXTURE_BLEED_OUTSIDE_PAGE' if any(d['code'] == 'PAPER_PAGE_OUTSIDE' for d in diagnostics) else 'PAPER_TEXTURE_BLEED_OVERLAP'
        raise TextureError(code, [dict(code=row['code'], page_id=patches[row['first']]['page_id'],
                                       patch_ids=[patches[i]['id'] for i in (row['first'], row['second']) if i >= 0],
                                       area_mm2=row['area_mm2']) for row in diagnostics])
    w, h, rgba = texture_png.decode(data)
    pixels = 0
    for row in faces.values():
        cover = row['coverage_mm']
        nx, ny = (math.ceil((max(p[k] for p in cover)-min(p[k] for p in cover))*recipe['pixels_per_mm']-1e-10)
                  for k in range(2))
        pixels += nx*ny
        if pixels > 16777216:
            raise ValueError('PAPER_TEXTURE_RASTER_BUDGET')
        raster = unfold._native.raster_texture(row['page_mm'], row['uv'], cover, rgba, w, h, recipe['pixels_per_mm'])
        row.update(width=raster['width'], height=raster['height'], bounds_mm=raster['bounds_mm'],
                   png_base64=base64.b64encode(texture_png.encode(raster['width'], raster['height'], raster['rgba'])).decode('ascii'))
    return dict(kind='PAPER_MODEL_TEXTURE', backend='CPP_PAPER_MODEL_TEXTURE_V1', input_key=document.derivation_key(),
                document_id=document.document_id, asset_sha256=recipe['image']['sha256'], asset_status=asset_status,
                faces=faces, texture_mapped=True, bleed_mm=recipe['bleed_mm'], pixels_per_mm=recipe['pixels_per_mm'],
                pixel_count=pixels, manufacturing_validated=False, collision_certified=False, assembly_animation=False)


def assert_current(document, result):
    document.check()
    if (result.get('kind') != 'PAPER_MODEL_TEXTURE' or not result.get('texture_mapped') or
            result.get('input_key') != document.derivation_key() or result.get('document_id') != document.document_id):
        raise ValueError('PAPER_TEXTURE_RESULT_STALE')
    return assert_image_current(document)[1]


def sample(document, result, face_id, page_id, point_mm, *, bleed=False):
    assert_current(document, result)
    if face_id not in result['faces'] or result['faces'][face_id]['page_id'] != page_id:
        raise ValueError('PAPER_TEXTURE_PAGE_FACE_REFERENCE')
    row = result['faces'][face_id]
    uv = unfold._native.texture_uv(row['page_mm'], row['uv'], point_mm, bleed)
    if bleed:
        # A caller cannot sample arbitrary page space by asking for edge clamping.
        unfold._native.texture_uv(row['coverage_mm'], [[0, 0]]*len(row['coverage_mm']), point_mm)
    w, h, rgba = texture_png.decode(image_bytes(document.texture['image']))
    x, y = min(w-1, math.floor(uv[0]*w)), h-1-min(h-1, math.floor(uv[1]*h))
    return dict(uv=uv, rgba=list(rgba[(y*w+x)*4:(y*w+x)*4+4]))
