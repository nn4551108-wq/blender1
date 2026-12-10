# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Millimetre print exchange and version-bound, evidence-based release gates.

No printer is contacted. Physical measurements and reviews are explicit user
attestations with hashed files, never fabricated by the geometry checks.
"""

import hashlib
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET
import zipfile

import bpy
import numpy as np
from bpy.props import FloatProperty, StringProperty
from bpy.types import Operator, Panel

from . import tpms_components as components, tpms_geometry as geometry
from . import tpms_manufacturing_inspect as inspection, tpms_manufacturing_mesh as controlled


VERSION = 1
NS = 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
GATE_LABELS = {'controlled_mesh': '受控网格', 'final_inspection': '最终复验', 'profile': '设备材料配置',
               'profile_validation': '配置实测验证', 'build_volume': '成形空间', 'feature_limits': '最小特征限制',
               'orientation': '摆放方向', 'supports': '支撑与拆除', 'postprocess': '后处理',
               'sampling_limits': '采样范围确认', 'export_roundtrip': '导出回读', 'slicing': '切片逐层检查', 'physical': '实物测量'}


def gate_label(state):
    return {'PASSED': '通过', 'NOT_RUN': '待检查', 'CANDIDATE_ONLY': '候选，未标定',
            'FAILED': '未通过', 'STALE': '已过期', 'SCREENED': '待验证指定孔道',
            'INCOMPLETE': '覆盖不完整', 'NOT_BOUND': '未绑定'}.get(state,
                '缺有效证据' if state.startswith('MISSING_') else state)


def digest(value):
    return hashlib.sha256(components.encode(value).encode('utf8')).hexdigest()


def profile_digest(value):
    # Paths can be relocated. Content hashes, reviewed limits and device/material
    # identities cannot change without renewing slice and physical attestations.
    def portable(row):
        if isinstance(row, dict):
            return {key: portable(child) for key, child in row.items() if key != 'path'}
        if isinstance(row, list):
            return [portable(child) for child in row]
        return row
    return digest(portable(value))


def file_hash(path):
    result = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            result.update(block)
    return result.hexdigest()


def attachment(value):
    """Resolve a supplied local file and require its recorded content hash."""
    if not isinstance(value, dict) or not value.get('path') or not value.get('sha256'):
        return False
    path = Path(bpy.path.abspath(value['path']))
    try:
        return path.is_file() and file_hash(path) == value['sha256']
    except OSError:
        return False


def profile(value):
    required = {'version', 'id', 'device', 'material', 'process', 'build_mm', 'min_wall_mm',
                'min_channel_mm', 'max_mesh_error_mm', 'validation'}
    if not isinstance(value, dict) or set(value) != required or type(value['version']) is not int or value['version'] != VERSION:
        raise ValueError('设备/材料配置字段或版本无效')
    for name in ('id', 'device', 'material', 'process'):
        if not isinstance(value[name], str) or not value[name].strip():
            raise ValueError('请填写设备/材料配置的 '+name)
    numbers = [value[key] for key in ('min_wall_mm', 'min_channel_mm', 'max_mesh_error_mm')]
    if not isinstance(value['build_mm'], list) or len(value['build_mm']) != 3:
        raise ValueError('成形空间需要三个毫米尺寸')
    numbers += value['build_mm']
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in numbers):
        raise ValueError('配置尺寸/最小特征/误差必须是有限正数')
    if not isinstance(value['validation'], dict):
        raise ValueError('配置认证需显式记录验证证据；候选配置可用空字典')
    return value


def template(context, obj):
    if inspection.status(context, obj) not in {'SCREENED', 'FAILED', 'INCOMPLETE'}:
        raise ValueError('请先复验当前最终网格')
    report = json.loads(obj['tpms_final_inspection'])
    blank_file = {'path': '', 'sha256': ''}

    def review():
        return {'verdict': 'PENDING', 'reviewer': '', 'notes': '', 'artifact': dict(blank_file)}

    value = {'version': VERSION, 'geometry_signature': report['source_signature'],
            'inspection_sha256': digest(report),
            'profile': {'version': VERSION, 'id': '', 'device': '', 'material': '', 'process': '',
                        'build_mm': [200, 200, 200], 'min_wall_mm': .8, 'min_channel_mm': 1,
                        'max_mesh_error_mm': .05, 'validation': review()},
            'reviews': {name: review() for name in ('orientation', 'supports', 'postprocess', 'sampling_limits')},
            'slicing': {**review(), 'slicer': '', 'slicer_version': '', 'export_sha256': '', 'profile_sha256': '',
                        'configuration': dict(blank_file),
                        'checks': dict.fromkeys(('thin_walls', 'open_channels', 'islands', 'layer_continuity'), False)},
            'physical': {**review(), 'device': '', 'material': '', 'device_serial': '', 'material_lot': '', 'part_id': '',
                         'wall_min_mm': None, 'channel_min_mm': None, 'uncertainty_mm': None, 'export_sha256': '',
                         'profile_sha256': '', 'slicing_artifact_sha256': ''},
            'scope': 'USER_REVIEWED_PART_AND_DECLARED_DEVICE_MATERIAL_ONLY'}
    saved = json.loads(obj.get('tpms_production_evidence', '{}'))
    if saved.get('geometry_signature') == report['source_signature'] and saved.get('inspection_sha256') == digest(report):
        value = saved
        fingerprint = profile_digest(value['profile'])
        if value['slicing'].get('verdict') != 'PASS':
            value['slicing']['profile_sha256'] = fingerprint
        if value['physical'].get('verdict') != 'PASS':
            value['physical']['profile_sha256'] = fingerprint
            value['physical']['device'] = value['profile']['device']
            value['physical']['material'] = value['profile']['material']
            value['physical']['slicing_artifact_sha256'] = value['slicing'].get('artifact', {}).get('sha256', '')
    return value


def import_evidence(context, obj, path):
    if Path(path).stat().st_size > 8*1024**2:
        raise ValueError('验收 JSON 超过 8 MiB')
    with open(path, encoding='utf-8-sig') as stream:
        value = json.load(stream)
    expected = {'version', 'geometry_signature', 'inspection_sha256', 'profile', 'reviews', 'slicing', 'physical', 'scope'}
    if not isinstance(value, dict) or set(value) != expected or type(value['version']) is not int or value['version'] != VERSION:
        raise ValueError('验收证据版本或字段无效')
    if inspection.status(context, obj) not in {'SCREENED', 'FAILED', 'INCOMPLETE'}:
        raise ValueError('最终检查已过期，请先复验')
    report = json.loads(obj['tpms_final_inspection'])
    if value['geometry_signature'] != report['source_signature'] or value['inspection_sha256'] != digest(report):
        raise ValueError('验收证据绑定的是其他几何/复验版本')
    profile(value['profile'])
    if (not isinstance(value['reviews'], dict) or
            set(value['reviews']) != {'orientation', 'supports', 'postprocess', 'sampling_limits'} or
            not all(isinstance(row, dict) for row in value['reviews'].values()) or
            not isinstance(value['slicing'], dict) or not isinstance(value['physical'], dict)):
        raise ValueError('验收评审结构无效')
    # File paths in a manifest are relative to that manifest, not Blender's cwd.
    def resolve(row):
        if isinstance(row, dict):
            if 'path' in row and row['path']:
                row['path'] = str((Path(path).resolve().parent/row['path']).resolve())
            for child in row.values():
                resolve(child)
        elif isinstance(row, list):
            for child in row:
                resolve(child)
    resolve(value)
    obj['tpms_production_evidence'] = components.encode(value)
    obj['tpms_production_status'] = 'CHECK_REQUIRED'
    return assess(context, obj)


def reviewed(row):
    return (isinstance(row, dict) and row.get('verdict') == 'PASS' and
            isinstance(row.get('reviewer'), str) and bool(row['reviewer'].strip()) and
            isinstance(row.get('notes'), str) and bool(row['notes'].strip()) and attachment(row.get('artifact')))


def binding(context, obj, depsgraph=None):
    return digest({'geometry': inspection.signature(context, obj, depsgraph=depsgraph),
                   'inspection': obj.get('tpms_final_inspection'),
                   'evidence': obj.get('tpms_production_evidence'), 'export': obj.get('tpms_print_export')})


def current(context, obj, depsgraph=None):
    try:
        return json.loads(obj['tpms_production_release'])['binding'] == binding(context, obj, depsgraph)
    except (ValueError, RuntimeError, KeyError, TypeError, ReferenceError):
        return False


def assess(context, obj):
    """Recheck geometry AND external files. A cached UI label is not a permit."""
    if obj is None or obj.type != 'MESH':
        raise ValueError('请选择最终制造网格')
    gates = dict.fromkeys(('controlled_mesh', 'final_inspection', 'profile', 'profile_validation',
                          'build_volume', 'feature_limits', 'orientation', 'supports', 'postprocess',
                          'sampling_limits', 'export_roundtrip', 'slicing', 'physical'), 'NOT_RUN')
    controlled_state = controlled.status(context, obj) if 'tpms_manufacturing_mesh' in obj else 'NOT_BOUND'
    gates['controlled_mesh'] = 'PASSED' if controlled_state == 'GEOMETRY_CURRENT' else controlled_state
    final = None
    if 'tpms_final_inspection' in obj:
        final = json.loads(obj['tpms_final_inspection'])
        state = inspection.status(context, obj)
        # Production with a pore requirement always needs explicit ports.
        gates['final_inspection'] = 'PASSED' if (state == 'SCREENED' and
            final['thickness']['state'] == 'PASSED' and final['channels']['route']['state'] == 'PASSED') else state
    evidence = json.loads(obj.get('tpms_production_evidence', '{}'))
    valid_binding = final is not None and evidence.get('geometry_signature') == final['source_signature'] and evidence.get('inspection_sha256') == digest(final)
    candidate = None
    if valid_binding:
        try:
            candidate = profile(evidence['profile'])
        except (ValueError, KeyError, TypeError):
            pass
    if candidate:
        gates['profile'] = 'PASSED'
        gates['profile_validation'] = 'PASSED' if reviewed(candidate['validation']) else 'CANDIDATE_ONLY'
        bounds = np.asarray(final['material_audit']['world_bounds_mm'])
        gates['build_volume'] = 'PASSED' if np.all(bounds[1]-bounds[0] <= candidate['build_mm']) else 'FAILED'
        precision = json.loads(obj['tpms_manufacturing_mesh'])['precision'] if 'tpms_manufacturing_mesh' in obj else {}
        gates['feature_limits'] = 'PASSED' if (final['settings']['min_wall_mm'] >= candidate['min_wall_mm'] and
            final['settings']['min_channel_mm'] >= candidate['min_channel_mm'] and
            max(precision.get('position_bound_mm', math.inf), final['thickness']['mesh_position_allowance_mm']) <= candidate['max_mesh_error_mm']) else 'FAILED'
        for name in ('orientation', 'supports', 'postprocess', 'sampling_limits'):
            gates[name] = 'PASSED' if reviewed(evidence['reviews'].get(name)) else 'MISSING_VALID_REVIEW'
    exported = json.loads(obj.get('tpms_print_export', '{}'))
    export_ok = (final is not None and exported.get('geometry_signature') == final['source_signature'] and
                 exported.get('inspection_sha256') == digest(final) and
                 exported.get('roundtrip', {}).get('state') == 'PASSED' and attachment(exported.get('artifact')) and
                 attachment(exported.get('manifest')))
    gates['export_roundtrip'] = 'PASSED' if export_ok else 'MISSING_CURRENT_EXPORT'
    if candidate and export_ok:
        sliced = evidence['slicing']
        checks = sliced.get('checks', {})
        gates['slicing'] = 'PASSED' if (reviewed(sliced) and sliced.get('slicer') and sliced.get('slicer_version') and
            sliced.get('profile_sha256') == profile_digest(candidate) and
            sliced.get('export_sha256') == exported['artifact']['sha256'] and attachment(sliced.get('configuration')) and
            all(checks.get(key) is True for key in ('thin_walls', 'open_channels', 'islands', 'layer_continuity'))) else 'MISSING_VALID_SLICE_REVIEW'
        physical = evidence['physical']
        values = [physical.get(k) for k in ('wall_min_mm', 'channel_min_mm', 'uncertainty_mm')]
        finite = all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in values)
        gates['physical'] = 'PASSED' if (reviewed(physical) and finite and all(physical.get(key)
            for key in ('device_serial', 'material_lot', 'part_id')) and
            physical.get('export_sha256') == exported['artifact']['sha256'] and
            physical.get('profile_sha256') == profile_digest(candidate) and
            physical.get('slicing_artifact_sha256') == sliced.get('artifact', {}).get('sha256') and
            physical.get('device') == candidate['device'] and physical.get('material') == candidate['material'] and
            values[0]-values[2] >= max(candidate['min_wall_mm'], final['settings']['min_wall_mm']) and
            values[1]-values[2] >= max(candidate['min_channel_mm'], final['settings']['min_channel_mm'])) else 'MISSING_VALID_PHYSICAL_MEASUREMENTS'
    ready = all(value == 'PASSED' for value in gates.values())
    record = {'version': VERSION, 'state': 'RELEASED' if ready else 'HOLD', 'production_ready': ready,
              'binding': binding(context, obj), 'gates': gates,
              'scope': 'USER_ATTESTED_PART_DEVICE_MATERIAL_AND_RECORDED_EVIDENCE',
              'global_geometry_certification': False, 'external_evidence_verified_unix': time.time(),
              'profile_id': candidate['id'] if candidate else None}
    obj['tpms_production_release'] = components.encode(record)
    obj['tpms_production_status'] = record['state']
    return record


def _write_model(path, points, triangles):
    if path.suffix.lower() == '.stl':
        with open(path, 'wb') as stream:
            stream.write(b'TPMS millimetres; review manifest before manufacture'.ljust(80, b' '))
            stream.write(struct.pack('<I', len(triangles)))
            for row in triangles:
                p = points[row]
                normal = np.cross(p[1]-p[0], p[2]-p[0])
                normal /= np.linalg.norm(normal)
                stream.write(struct.pack('<12fH', *normal, *p.ravel(), 0))
        return
    root = ET.Element('model', {'xmlns': NS, 'unit': 'millimeter', 'xml:lang': 'en-US'})
    ET.SubElement(root, 'metadata', {'name': 'Title'}).text = 'TPMS reviewed manufacturing mesh'
    resources = ET.SubElement(root, 'resources')
    obj = ET.SubElement(resources, 'object', {'id': '1', 'type': 'model'})
    mesh = ET.SubElement(obj, 'mesh')
    vertices = ET.SubElement(mesh, 'vertices')
    for point in points:
        ET.SubElement(vertices, 'vertex', dict(zip(('x', 'y', 'z'), (format(float(p), '.17g') for p in point))))
    faces = ET.SubElement(mesh, 'triangles')
    for row in triangles:
        ET.SubElement(faces, 'triangle', dict(zip(('v1', 'v2', 'v3'), map(str, row))))
    ET.SubElement(ET.SubElement(root, 'build'), 'item', {'objectid': '1'})
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('[Content_Types].xml', '<?xml version="1.0" encoding="UTF-8"?>'
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        archive.writestr('_rels/.rels', '<?xml version="1.0" encoding="UTF-8"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" '
            'Target="/3D/3dmodel.model"/></Relationships>')
        archive.writestr('3D/3dmodel.model', ET.tostring(root, encoding='utf-8', xml_declaration=True))


def _read_model(path):
    if path.suffix.lower() == '.stl':
        payload = path.read_bytes()
        if len(payload) < 84:
            raise ValueError('STL 头不完整')
        count = struct.unpack_from('<I', payload, 80)[0]
        if count > 4000000 or len(payload) != 84+50*count:
            raise ValueError('STL 三角数/文件长度无效')
        indices, points, triangles = {}, [], []
        for i in range(count):
            values = struct.unpack_from('<12fH', payload, 84+50*i)
            row = []
            for j in (3, 6, 9):
                # STL duplicates corners by design. Merge EXACT binary values,
                # never a distance threshold which could seal a real channel.
                key = tuple(values[j:j+3])
                if key not in indices:
                    indices[key] = len(points)
                    points.append(key)
                row.append(indices[key])
            triangles.append(row)
        return np.asarray(points), np.asarray(triangles, dtype=np.int32)
    with zipfile.ZipFile(path) as archive:
        info = archive.getinfo('3D/3dmodel.model')
        if info.file_size > 512*1024**2:
            raise ValueError('3MF 模型超出回读预算')
        root = ET.fromstring(archive.read(info))
    if root.get('unit') != 'millimeter':
        raise ValueError('3MF 回读单位不是毫米')
    objects = root.findall(f'{{{NS}}}resources/{{{NS}}}object')
    items = root.findall(f'{{{NS}}}build/{{{NS}}}item')
    if len(objects) != 1 or len(items) != 1 or items[0].get('objectid') != objects[0].get('id') or items[0].get('transform'):
        raise ValueError('回读不支持未知部件/变换')
    mesh = objects[0].find(f'{{{NS}}}mesh')
    points = [[float(v.get(k)) for k in ('x', 'y', 'z')] for v in mesh.find(f'{{{NS}}}vertices')]
    faces = [[int(v.get(k)) for k in ('v1', 'v2', 'v3')] for v in mesh.find(f'{{{NS}}}triangles')]
    return np.asarray(points), np.asarray(faces, dtype=np.int32)


def prepare_export(context, obj, path, tolerance_mm=.001):
    path = Path(bpy.path.abspath(path)).resolve()
    if path.suffix.lower() not in {'.stl', '.3mf'} or not path.parent.is_dir():
        raise ValueError('请选择存在目录中的 .3mf 或 .stl 文件')
    if type(tolerance_mm) not in (int, float) or not math.isfinite(tolerance_mm) or tolerance_mm <= 0:
        raise ValueError('导出回读容差必须为有限正毫米值')
    if inspection.status(context, obj) not in {'SCREENED', 'FAILED', 'INCOMPLETE'}:
        raise ValueError('导出前必须复验当前最终网格')
    if controlled.status(context, obj) != 'GEOMETRY_CURRENT':
        raise ValueError('导出需要当前受控制造网格；请从最终来源另建副本')
    final = json.loads(obj['tpms_final_inspection'])
    mesh, prepared = inspection.prepare(context, obj, final['settings'])
    prepared.update(kind='PRINT_EXPORT', export_path=str(path), export_tolerance_mm=tolerance_mm,
                    inspection_sha256=digest(final), prior_export=obj.get('tpms_print_export'),
                    inspection_record=final)
    return mesh, prepared


def compute_export(mesh, prepared, folder):
    """Only write worker staging files. Publication rechecks the live source."""
    points, triangles = geometry.mesh_arrays(mesh)
    matrix = np.asarray(prepared['matrix_world'])
    world = (points@matrix[:3, :3].T+matrix[:3, 3])*prepared['units']['mm_per_blender_unit']
    stored = world.astype(np.float32).astype(float)
    shift = float(np.linalg.norm(world-stored, axis=1).max())
    if shift > prepared['export_tolerance_mm']:
        raise ValueError('世界坐标 Float32 导出偏移超过回读容差；请调整放置或明确精度预算')
    path = Path(folder)/('part'+Path(prepared['export_path']).suffix.lower())
    _write_model(path, stored, triangles)
    read_points, read_faces = _read_model(path)
    if not np.isfinite(read_points).all() or len(read_faces) != len(triangles):
        raise ValueError('打印文件回读非有限或三角数改变')
    same = np.array_equal(stored[triangles], read_points[read_faces])
    if not same:
        raise ValueError('打印回读三角坐标/方向与导出不一致')
    back = bpy.data.meshes.new('.TPMS print roundtrip')
    try:
        back.from_pydata(read_points.tolist(), [], read_faces.tolist())
        back.update()
        settings = {**prepared, 'matrix_world': np.eye(4).tolist(),
                    'mesh_position_error_mm': prepared['mesh_position_error_mm']+shift,
                    'units': {**prepared['units'], 'mm_per_blender_unit': 1.0}}
        report = inspection.compute(back, settings)
        previous = prepared['inspection_record']
        before, after = previous['material_audit'], report['material_audit']
        relative_volume = abs(before['volume_mm3']-after['volume_mm3'])/before['volume_mm3']
        bound_change = float(np.max(np.abs(np.asarray(before['world_bounds_mm'])-after['world_bounds_mm'])))
        top = lambda row: sorted((c['euler'], c['genus'], c['signed_volume'] > 0) for c in row['diagnostics']['components'])
        if (top(before) != top(after) or bound_change > prepared['export_tolerance_mm'] or relative_volume > .001 or
                report['channels']['route']['state'] != previous['channels']['route']['state'] or
                report['channels']['trapped_void_components'] != previous['channels']['trapped_void_components'] or
                report['thickness']['state'] != previous['thickness']['state']):
            raise ValueError('回读尺寸、体积、拓扑或最终壁厚/孔道状态不一致')
        return {'version': VERSION, 'geometry_signature': prepared['source_signature'],
                'inspection_sha256': prepared['inspection_sha256'], 'production_ready': False,
                'artifact_filename': path.name, 'artifact_sha256': file_hash(path), 'unit': 'millimeter',
                'triangles': len(triangles), 'part_count': 1,
                'roundtrip': {'state': 'PASSED', 'exact_triangle_coordinates': same,
                    'position_storage_shift_mm': shift, 'bounds_change_mm': bound_change,
                    'relative_volume_change': relative_volume, 'volume_mm3': after['volume_mm3'],
                    'material_components': after['checks']['material_components'],
                    'cavity_shells': after['checks']['cavity_shells'], 'thickness': report['thickness'],
                    'channels': report['channels'], 'proximity_welding': False},
                'warning': 'GEOMETRY_REVIEW_EXPORT; production release requires separate evidence gates'}
    finally:
        bpy.data.meshes.remove(back)


def _atomic_files(pairs):
    """Stage in the destination directory; rollback previous files on error."""
    staged, backups, published = [], {}, []
    try:
        for destination, payload in pairs:
            fd, name = tempfile.mkstemp(prefix='.tpms-', dir=destination.parent)
            with os.fdopen(fd, 'wb') as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            staged.append((destination, Path(name)))
        for destination, temporary in staged:
            if destination.exists():
                backup = destination.with_name('.tpms-backup-'+str(uuid.uuid4()))
                os.replace(destination, backup)
                backups[destination] = backup
            os.replace(temporary, destination)
            published.append(destination)
    except Exception:
        for destination in published:
            destination.unlink(missing_ok=True)
        for destination, backup in backups.items():
            os.replace(backup, destination)
        raise
    finally:
        for _destination, temporary in staged:
            temporary.unlink(missing_ok=True)
    for backup in backups.values():
        backup.unlink(missing_ok=True)


def publish_export(context, prepared, folder, report):
    obj = inspection.target(context, prepared)
    if digest(json.loads(obj['tpms_final_inspection'])) != prepared['inspection_sha256'] or obj.get('tpms_print_export') != prepared['prior_export']:
        raise ValueError('复验/导出版本已变化，拒绝旧代次打印文件')
    staged = Path(folder)/report['artifact_filename']
    if staged.parent.resolve() != Path(folder).resolve() or file_hash(staged) != report['artifact_sha256']:
        raise ValueError('打印暂存文件身份不匹配')
    destination = Path(prepared['export_path'])
    manifest = destination.with_suffix(destination.suffix+'.inspection.json')
    record = {**report, 'artifact': {'path': str(destination), 'sha256': report['artifact_sha256']}}
    payload = (json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode('utf8')
    _atomic_files([(destination, staged.read_bytes()), (manifest, payload)])
    record['manifest'] = {'path': str(manifest), 'sha256': file_hash(manifest)}
    obj['tpms_print_export'] = components.encode(record)
    obj['tpms_production_status'] = 'CHECK_REQUIRED'
    return obj


def export(context, obj, path, tolerance_mm=.001):
    mesh, prepared = prepare_export(context, obj, path, tolerance_mm)
    try:
        with tempfile.TemporaryDirectory(prefix='tpms_export_') as folder:
            report = compute_export(mesh, prepared, folder)
            publish_export(context, prepared, folder, report)
        return report
    finally:
        bpy.data.meshes.remove(mesh)


class OBJECT_OT_tpms_print_export(Operator):
    bl_idname = 'object.tpms_print_export'
    bl_label = '导出打印文件并回读复验'

    filepath: StringProperty(name='3MF / STL 文件', subtype='FILE_PATH')
    tolerance_mm: FloatProperty(name='回读位置容差（mm）', default=.001, min=.000001, precision=6)

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.active_object is not None and context.active_object.type == 'MESH'

    def invoke(self, context, _event):
        self.filepath = bpy.path.abspath(self.filepath or '//tpms_part.3mf')
        return context.window_manager.invoke_props_dialog(self, width=540)

    def draw(self, _context):
        self.layout.prop(self, 'filepath')
        self.layout.prop(self, 'tolerance_mm')
        self.layout.label(text='世界毫米坐标；隔离回读壁厚/孔道；不会发送打印')

    def execute(self, context):
        try:
            if bpy.app.background:
                export(context, context.active_object, self.filepath, self.tolerance_mm)
            else:
                from . import tpms_manufacturing_jobs as jobs
                jobs.start_export(context, context.active_object, self.filepath, self.tolerance_mm)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_print_export_cancel(Operator):
    bl_idname = 'object.tpms_print_export_cancel'
    bl_label = '取消打印导出'

    def execute(self, context):
        from . import tpms_manufacturing_jobs as jobs
        obj = context.active_object
        if obj is not None:
            jobs.cancel('EXPORT:'+obj.get('tpms_final_inspection_id', ''))
        return {'FINISHED'}


class OBJECT_OT_tpms_production_manifest(Operator):
    bl_idname = 'object.tpms_production_manifest'
    bl_label = '导出生产验收填写模板'

    filepath: StringProperty(name='验收 JSON 文件', subtype='FILE_PATH')

    def invoke(self, context, _event):
        self.filepath = bpy.path.abspath(self.filepath or '//tpms_acceptance.json')
        return context.window_manager.invoke_props_dialog(self, width=540)

    def execute(self, context):
        try:
            value = template(context, context.active_object)
            exported = json.loads(context.active_object.get('tpms_print_export', '{}'))
            for name in ('slicing', 'physical'):
                if value[name].get('verdict') != 'PASS':
                    value[name]['export_sha256'] = exported.get('artifact', {}).get('sha256', '')
            payload = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode('utf8')
            _atomic_files([(Path(bpy.path.abspath(self.filepath)).resolve(), payload)])
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_production_import(Operator):
    bl_idname = 'object.tpms_production_import'
    bl_label = '载入设备材料与验收证据'

    filepath: StringProperty(name='验收 JSON 文件', subtype='FILE_PATH')

    def invoke(self, context, _event):
        self.filepath = bpy.path.abspath(self.filepath or '//tpms_acceptance.json')
        return context.window_manager.invoke_props_dialog(self, width=540)

    def execute(self, context):
        try:
            import_evidence(context, context.active_object, bpy.path.abspath(self.filepath))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class OBJECT_OT_tpms_production_check(Operator):
    bl_idname = 'object.tpms_production_check'
    bl_label = '重新核对全部生产验收门'

    def execute(self, context):
        try:
            record = assess(context, context.active_object)
            self.report({'INFO'}, record['state']+' · '+str(sum(v == 'PASSED' for v in record['gates'].values()))+'/'+str(len(record['gates'])))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, OSError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class VIEW3D_PT_tpms_production(Panel):
    bl_label = 'TPMS 制造 · 打印生产验收'
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Math'

    def draw(self, context):
        from . import tpms_manufacturing_jobs as jobs
        self.layout.operator_context = 'INVOKE_DEFAULT'
        for name in ('tpms_print_export', 'tpms_print_export_cancel', 'tpms_production_manifest',
                     'tpms_production_import', 'tpms_production_check'):
            self.layout.operator('object.'+name)
        for job in jobs.JOBS.values():
            if job['prepared'].get('kind') == 'PRINT_EXPORT':
                self.layout.label(text='回读导出中：'+job['prepared']['source_name'])
        obj = context.active_object
        if obj is None:
            return
        if 'tpms_production_release' in obj:
            try:
                record = json.loads(obj['tpms_production_release'])
                state = obj.get('tpms_production_status', 'CHECK_REQUIRED')
                self.layout.label(text='上次核验：'+{'HOLD': '暂缓放行', 'RELEASED': '限定范围已放行', 'CHECK_REQUIRED': '需重新核对'}.get(state, state))
                for name, state in record['gates'].items():
                    self.layout.label(text=GATE_LABELS.get(name, name)+'：'+gate_label(state),
                                      icon='CHECKMARK' if state == 'PASSED' else 'ERROR')
            except (ValueError, KeyError, TypeError):
                self.layout.label(text='验收记录无效', icon='ERROR')
        self.layout.label(text='设备候选配置需实测验证')
        self.layout.label(text='有限几何检查需结合实物检验')
        self.layout.label(text='放行前重新核对外部证据文件')


classes = (OBJECT_OT_tpms_print_export, OBJECT_OT_tpms_print_export_cancel, OBJECT_OT_tpms_production_manifest,
           OBJECT_OT_tpms_production_import, OBJECT_OT_tpms_production_check, VIEW3D_PT_tpms_production)
