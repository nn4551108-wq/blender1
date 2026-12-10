# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""The six persistent v0.1 objects. Expressions are data, never evaluated here."""

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import re


VERSION = "0.1"
ROLE = re.compile(r"^[A-Z][A-Z0-9_]*$")


@dataclass
class Parameter:
    role: str
    value: float
    expression: str = ""
    unit: str = "mm"

    @property
    def sketch_name(self):
        return self.role.lower()


@dataclass
class Region:
    role: str
    owner_role: str
    boundary_roles: tuple = ()
    front_side: str = "OUTER"
    back_side: str = "INNER"
    uv_source: dict = field(default_factory=dict)
    metadata: dict = field(default_factory=dict)


@dataclass
class Boundary:
    role: str
    kind: str
    owner_role: str
    start_mm: tuple = (0.0, 0.0)
    end_mm: tuple = (0.0, 0.0)
    entity_uids: tuple = ()
    region_roles: tuple = ()
    is_opening: bool = False
    sketch_id: str = ""


@dataclass
class Joint:
    role: str
    kind: str
    region_roles: tuple
    boundary_roles: tuple = ()
    surface_sides: tuple = ()
    areas_mm: tuple = ()
    metadata: dict = field(default_factory=dict)


@dataclass
class Diagnostic:
    code: str
    severity: str
    message: str
    roles: tuple = ()
    location_mm: tuple = ()
    source: str = "STRUCTURE"


@dataclass
class Document:
    object_id: str
    template_id: str
    schema_version: str = VERSION
    unit: str = "mm"
    dimension_basis: str = "CREASE_CENTERLINE"
    status: str = "DRAFT"
    grain_direction: tuple = (0.0, 1.0)
    parameters: dict = field(default_factory=dict)
    regions: dict = field(default_factory=dict)
    boundaries: dict = field(default_factory=dict)
    joints: dict = field(default_factory=dict)
    diagnostics: list = field(default_factory=list)
    sketch_bindings: dict = field(default_factory=dict)
    uv_source: dict = field(default_factory=lambda: {
        "space": "DIELINE_MM", "unit": "mm", "image": None,
        "origin_mm": [0.0, 0.0], "x_axis": [1.0, 0.0], "y_axis": [0.0, 1.0],
    })
    extensions: dict = field(default_factory=lambda: {
        "material_layers": None, "artwork": None, "manufacturing_spec": None,
    })

    def key(self, role):
        """Geometry UIDs and Blender names are deliberately not primary keys."""
        return self.object_id, role

    def check_schema(self):
        if self.schema_version != VERSION:
            raise ValueError("Unsupported packaging schema version: " + str(self.schema_version))
        if not isinstance(self.object_id, str) or not self.object_id.strip():
            raise ValueError("Document.object_id must be a non-empty string")
        if not isinstance(self.template_id, str) or not self.template_id:
            raise ValueError("Document.template_id is required")
        if self.unit != "mm":
            raise ValueError("v0.1 requires explicit mm units")
        if self.dimension_basis not in {'CREASE_CENTERLINE', 'OUTER_CUT'}:
            raise ValueError("Unknown dimension basis")
        if self.status not in {'DRAFT', 'SOLVED_2D'}:
            raise ValueError("Unknown document status")
        _point(self.grain_direction, "grain_direction")
        if math.hypot(*self.grain_direction) < 1e-8:
            raise ValueError("grain_direction cannot be zero")
        roles = set()
        for collection, cls in (
            (self.parameters, Parameter), (self.regions, Region),
            (self.boundaries, Boundary), (self.joints, Joint),
        ):
            for role, item in collection.items():
                if not isinstance(item, cls) or role != item.role or not ROLE.fullmatch(role):
                    raise ValueError("Invalid or inconsistent semantic role: " + str(role))
                if role in roles:
                    raise ValueError("Semantic role reused across object types: " + role)
                roles.add(role)
        for parameter in self.parameters.values():
            _number(parameter.value, parameter.role)
            if parameter.unit not in {'mm', 'factor'}:
                raise ValueError("Unsupported parameter unit: " + parameter.role)
            if not isinstance(parameter.expression, str) or len(parameter.expression.encode('ascii')) > 63:
                raise ValueError("Expression exceeds native sketch storage: " + parameter.role)
        for boundary in self.boundaries.values():
            if boundary.kind not in {'CUT', 'CREASE'}:
                raise ValueError("Unknown boundary kind: " + boundary.role)
            if not ROLE.fullmatch(boundary.owner_role):
                raise ValueError("Invalid sketch owner role")
            _point(boundary.start_mm, boundary.role)
            _point(boundary.end_mm, boundary.role)
            if any(type(uid) is not int or uid <= 0 for uid in boundary.entity_uids):
                raise ValueError("Sketch UIDs must be positive integers")
        for region in self.regions.values():
            if not ROLE.fullmatch(region.owner_role):
                raise ValueError("Invalid region owner role")
            if (region.front_side, region.back_side) != ('OUTER', 'INNER'):
                raise ValueError("v0.1 requires explicit OUTER / INNER membrane sides")
            references = tuple(region.boundary_roles) + tuple(
                role for loop in region.metadata.get('cutout_loops', ()) for role in loop)
            if any(role not in self.boundaries for role in references):
                raise ValueError("Region refers to a missing boundary: " + region.role)
        for joint in self.joints.values():
            if joint.kind not in {'HINGE', 'GLUE', 'HEAT_SEAL', 'ROLL_TOP', 'STAPLE', 'LOCK', 'ZIPPER'} or len(joint.region_roles) != 2:
                raise ValueError("Invalid joint: " + joint.role)
            if joint.kind in {'STAPLE', 'LOCK'}:
                from . import connections
                if not connections.selected(self):
                    raise ValueError('CONNECTION_JOINT_HOST_UNSUPPORTED')
            if joint.kind == 'ZIPPER':
                from . import zipper
                if not zipper.selected(self) or joint.role != 'ZIPPER_MAIN':
                    raise ValueError('ZIPPER_JOINT_HOST_UNSUPPORTED')
            if any(role not in self.regions for role in joint.region_roles):
                raise ValueError("Joint refers to a missing region: " + joint.role)
            if any(role not in self.boundaries for role in joint.boundary_roles):
                raise ValueError("Joint refers to a missing boundary: " + joint.role)
            for rect in joint.areas_mm:
                if len(rect) != 4:
                    raise ValueError("A seal area requires four local rectangle coordinates")
                for value in rect:
                    _number(value, joint.role)
        for diagnostic in self.diagnostics:
            if not isinstance(diagnostic, Diagnostic) or diagnostic.severity not in {'INFO', 'WARNING', 'ERROR'}:
                raise ValueError("Invalid Diagnostic")
        if self.uv_source.get("space") != 'DIELINE_MM' or self.uv_source.get("unit") != 'mm':
            raise ValueError("UV source must use the unchanged millimetre dieline coordinate system")
        if not isinstance(self.extensions, dict):
            raise ValueError('Document.extensions must be an object')
        from . import manufacturing
        manufacturing.validate(self)
        from . import roll_top
        roll_top.configuration(self)
        # Also reject NaN / infinity embedded in metadata or extension fields.
        json.dumps(asdict(self), allow_nan=False)
        return self

    def to_dict(self):
        self.check_schema()
        return asdict(self)

    def dumps(self):
        return json.dumps(self.to_dict(), ensure_ascii=False, allow_nan=False, indent=2, sort_keys=True)

    @classmethod
    def loads(cls, text):
        def unique_keys(pairs):
            result = {}
            for key, value in pairs:
                if key in result:
                    raise ValueError("Duplicate JSON key: " + key)
                result[key] = value
            return result

        data = json.loads(text, object_pairs_hook=unique_keys)
        if not isinstance(data, dict):
            raise ValueError("Packaging document must be a JSON object")
        collections = {}
        for name, kind in (
            ("parameters", Parameter), ("regions", Region),
            ("boundaries", Boundary), ("joints", Joint),
        ):
            items = data.pop(name, {})
            if not isinstance(items, dict):
                raise ValueError(name + " must be keyed by semantic role")
            collections[name] = {key: kind(**_tuples(value)) for key, value in items.items()}
        diagnostics = [Diagnostic(**_tuples(value)) for value in data.pop("diagnostics", [])]
        result = cls(**_tuples(data), **collections, diagnostics=diagnostics)
        return result.check_schema()

    def save(self, path):
        """Sidecar persistence is explicit; it makes no Blender undo guarantee."""
        path = Path(path)
        text = self.dumps()
        temporary = path.with_name(path.name + '.tmp')
        temporary.write_text(text + '\n', encoding='utf-8')
        temporary.replace(path)

    @classmethod
    def open(cls, path):
        return cls.loads(Path(path).read_text(encoding='utf-8'))


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(label + " must contain finite numbers")


def _point(value, label):
    if not isinstance(value, (tuple, list)) or len(value) != 2:
        raise ValueError(label + " requires two coordinates")
    for coordinate in value:
        _number(coordinate, label)


def _tuples(value):
    """Normalize only typed tuple fields; JSON metadata remains ordinary JSON."""
    if not isinstance(value, dict):
        raise ValueError("Expected an object")
    result = dict(value)
    for name in (
        "grain_direction", "boundary_roles", "entity_uids", "region_roles", "surface_sides",
        "start_mm", "end_mm", "roles", "location_mm",
    ):
        if name in result:
            result[name] = tuple(result[name])
    if "areas_mm" in result:
        result["areas_mm"] = tuple(tuple(rect) for rect in result["areas_mm"])
    return result
