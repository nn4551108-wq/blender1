# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""R3 input snapshot. IDs belong to the frozen copy, never to later viewport array indices.

Only inputs persist. Unfolded pieces are derived and carry a digest of source AND seam choices.
This module is usable in standalone Python and deliberately has no packaging dependency.
"""

from copy import deepcopy
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
from uuid import uuid4

SCHEMA = 'PAPER_MODEL_0.1'
LAYOUT_SCHEMA = 'PAPER_MODEL_0.2'
TEXTURE_SCHEMA = 'PAPER_MODEL_0.3'
IDENTIFIER = re.compile(r'^[A-Za-z0-9_\-]{1,80}$')
SOURCE_FIELDS = {'unit', 'orientation', 'vertices', 'faces', 'edges'}


def canonical(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode('utf8')).hexdigest()


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('PAPER_NUMBER_INVALID')
    return value


def _rows(rows, fields, budget):
    if not isinstance(rows, list) or not 0 < len(rows) <= budget:
        raise ValueError('PAPER_INPUT_BUDGET')
    result = {}
    for row in rows:
        if not isinstance(row, dict) or set(row) != fields:
            raise ValueError('PAPER_SOURCE_FIELDS')
        key = row['id']
        if not isinstance(key, str) or not IDENTIFIER.fullmatch(key) or key in result:
            raise ValueError('PAPER_ID_INVALID_OR_DUPLICATE')
        result[key] = row
    return result


def check_source(source):
    """Validate storage only. Manifoldness, planarity and unfoldability are kernel gates."""
    if not isinstance(source, dict) or set(source) != SOURCE_FIELDS:
        raise ValueError('PAPER_SOURCE_FIELDS')
    if source['unit'] != 'mm' or source['orientation'] != 'RIGHT_HANDED_CCW':
        raise ValueError('PAPER_SOURCE_UNIT_OR_ORIENTATION')
    vertices = _rows(source['vertices'], {'id', 'co_mm'}, 4096)
    faces = _rows(source['faces'], {'id', 'vertices'}, 4096)
    edges = _rows(source['edges'], {'id', 'vertices'}, 16384)
    for row in vertices.values():
        p = row['co_mm']
        if not isinstance(p, (list, tuple)) or len(p) != 3:
            raise ValueError('PAPER_POINT_INVALID')
        if any(abs(_number(x)) > 1e9 for x in p):
            raise ValueError('PAPER_COORDINATE_DOMAIN')
    expected_edges = set()
    corner_count = 0
    for row in faces.values():
        ring = row['vertices']
        if not isinstance(ring, list) or not 3 <= len(ring) <= 64:
            raise ValueError('PAPER_FACE_SIZE')
        if any(not isinstance(v, str) or v not in vertices for v in ring) or len(set(ring)) != len(ring):
            raise ValueError('PAPER_FACE_REFERENCE')
        corner_count += len(ring)
        expected_edges.update(tuple(sorted((a, b))) for a, b in zip(ring, ring[1:]+ring[:1]))
    if corner_count > 16384:
        raise ValueError('PAPER_CORNER_BUDGET')
    actual_edges = []
    for row in edges.values():
        pair = row['vertices']
        if (not isinstance(pair, list) or len(pair) != 2 or pair[0] == pair[1] or
                any(not isinstance(v, str) or v not in vertices for v in pair)):
            raise ValueError('PAPER_EDGE_REFERENCE')
        actual_edges.append(tuple(sorted(pair)))
    if len(set(actual_edges)) != len(actual_edges) or set(actual_edges) != expected_edges:
        raise ValueError('PAPER_EDGE_TABLE_MISMATCH')


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('PAPER_DUPLICATE_JSON_KEY')
        result[key] = value
    return result


@dataclass
class Document:
    document_id: str
    source: dict
    source_digest: str
    seams: dict
    root_face_id: str
    schema: str = SCHEMA
    kind: str = 'PAPER_MODEL'
    layout: dict | None = None
    texture: dict | None = None

    @classmethod
    def capture(cls, source, seams, root_face_id, document_id=None):
        source = deepcopy(source)
        value = cls(document_id or uuid4().hex, source, digest(source), deepcopy(seams), root_face_id)
        value.check()
        return value

    @classmethod
    def from_mesh(cls, vertices, faces, *, mm_per_unit, root_face=0):
        """Assign stable IDs ONCE at capture. There is no implicit unit inference or live reindexing."""
        if _number(mm_per_unit) <= 0:
            raise ValueError('PAPER_UNIT_SCALE_INVALID')
        if type(root_face) is not int or not 0 <= root_face < len(faces):
            raise ValueError('PAPER_ROOT_FACE')
        source = dict(unit='mm', orientation='RIGHT_HANDED_CCW',
                      vertices=[dict(id='V%06d' % i, co_mm=[float(_number(x))*mm_per_unit for x in p])
                                for i, p in enumerate(vertices)],
                      faces=[], edges=[])
        pairs = set()
        for i, face in enumerate(faces):
            if any(type(v) is not int or not 0 <= v < len(vertices) for v in face):
                raise ValueError('PAPER_FACE_REFERENCE')
            ids = ['V%06d' % v for v in face]
            source['faces'].append(dict(id='F%06d' % i, vertices=ids))
            pairs.update(tuple(sorted((a, b))) for a, b in zip(ids, ids[1:]+ids[:1]))
        source['edges'] = [dict(id='E%06d' % i, vertices=list(pair)) for i, pair in enumerate(sorted(pairs))]
        return cls.capture(source, {row['id']: 'CUT' for row in source['edges']}, 'F%06d' % root_face)

    def check(self):
        if self.schema not in (SCHEMA, LAYOUT_SCHEMA, TEXTURE_SCHEMA) or self.kind != 'PAPER_MODEL':
            raise ValueError('PAPER_DOCUMENT_KIND_OR_VERSION')
        if not isinstance(self.document_id, str) or not IDENTIFIER.fullmatch(self.document_id):
            raise ValueError('PAPER_DOCUMENT_ID')
        check_source(self.source)
        if self.source_digest != digest(self.source):
            raise ValueError('PAPER_SOURCE_DIGEST_MISMATCH')
        if (not isinstance(self.seams, dict) or set(self.seams) != {r['id'] for r in self.source['edges']} or
                any(value not in ('CUT', 'KEEP') for value in self.seams.values())):
            raise ValueError('PAPER_SEAM_TABLE_INCOMPLETE')
        if self.root_face_id not in {r['id'] for r in self.source['faces']}:
            raise ValueError('PAPER_ROOT_FACE')
        if self.schema in (LAYOUT_SCHEMA, TEXTURE_SCHEMA):
            from . import layout_inputs
            layout_inputs.check(self)
        elif self.layout is not None:
            raise ValueError('PAPER_LAYOUT_REQUIRES_VERSION_02')
        if self.schema == TEXTURE_SCHEMA:
            from . import texture
            texture.check(self)
        elif self.texture is not None:
            raise ValueError('PAPER_TEXTURE_REQUIRES_VERSION_03')

    def to_dict(self):
        self.check()
        value = dict(schema=self.schema, kind=self.kind, document_id=self.document_id,
                     source=self.source, source_digest=self.source_digest, seams=self.seams,
                     root_face_id=self.root_face_id)
        if self.schema in (LAYOUT_SCHEMA, TEXTURE_SCHEMA):
            value['layout'] = self.layout
        if self.schema == TEXTURE_SCHEMA:
            value['texture'] = self.texture
        return deepcopy(value)

    def dumps(self):
        return canonical(self.to_dict())+'\n'

    @classmethod
    def loads(cls, text):
        data = json.loads(text, object_pairs_hook=_unique_object,
                          parse_constant=lambda _value: (_ for _ in ()).throw(ValueError('PAPER_NONFINITE_JSON')))
        fields = {'schema', 'kind', 'document_id', 'source', 'source_digest', 'seams', 'root_face_id'}
        if isinstance(data, dict) and data.get('schema') in (LAYOUT_SCHEMA, TEXTURE_SCHEMA):
            fields.add('layout')
        if isinstance(data, dict) and data.get('schema') == TEXTURE_SCHEMA:
            fields.add('texture')
        if not isinstance(data, dict) or set(data) != fields:
            raise ValueError('PAPER_DOCUMENT_FIELDS')
        value = cls(**data)
        value.check()
        return value

    def save(self, filename):
        Path(filename).write_text(self.dumps(), encoding='utf8', newline='\n')

    @classmethod
    def open(cls, filename):
        return cls.loads(Path(filename).read_text('utf8'))

    def derivation_key(self):
        return digest(self.to_dict())
