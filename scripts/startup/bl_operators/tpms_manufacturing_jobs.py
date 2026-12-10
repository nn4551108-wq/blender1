# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Isolated physical-wall jobs; a stale generation never publishes a body."""

import json
import os
import shutil
import subprocess
import tempfile
import time

import bpy
from bpy.app.handlers import persistent

from . import tpms_jobs, tpms_manufacturing as manufacturing


JOBS = {}
FINISHED = {}
LAST_MESSAGE = ''


def _finish(key, state, error=''):
    global LAST_MESSAGE
    job = JOBS.pop(key)
    process = job['process']
    if process.poll() is None:
        process.kill()
    process.wait(timeout=10)
    job['log'].close()
    shutil.rmtree(job['folder'], ignore_errors=True)
    record = {name: value for name, value in job.items() if name not in ('process', 'log', 'folder')}
    record.update(state=state, error=error, seconds=time.monotonic()-job['started'])
    FINISHED[key] = record
    LAST_MESSAGE = state+(': '+error if error else '')
    return record


def cancel(key, state='CANCELLED', error=''):
    if key in JOBS:
        started = time.monotonic()
        record = _finish(key, state, error)
        record['cancel_latency_seconds'] = time.monotonic()-started
        return record


def cancel_all(*_args):
    for key in list(JOBS):
        cancel(key)


def start(context, obj, settings=None, output=None):
    prepared = manufacturing.prepare(context, obj, settings, output)
    key = prepared['output_id'] or 'CREATE:'+prepared['source_id']
    return _start(prepared, key)


def start_audit(context, obj, settings=None):
    from . import tpms_manufacturing_audit as audit
    mesh, prepared = audit.prepare(context, obj, settings)
    try:
        return _start(prepared, 'AUDIT:'+prepared['source_id'], mesh)
    finally:
        bpy.data.meshes.remove(mesh)


def start_mesh(context, obj, settings=None, output=None):
    from . import tpms_manufacturing_mesh as manufacturing_mesh
    mesh, prepared = manufacturing_mesh.prepare(context, obj, settings, output)
    try:
        return _start(prepared, prepared['output_id'] or 'MESH:'+prepared['source_id'], mesh)
    finally:
        if mesh is not None:
            bpy.data.meshes.remove(mesh)


def start_inspection(context, obj, settings=None):
    from . import tpms_manufacturing_inspect as inspection
    mesh, prepared = inspection.prepare(context, obj, settings)
    try:
        return _start(prepared, 'INSPECT:'+prepared['source_id'], mesh)
    finally:
        bpy.data.meshes.remove(mesh)


def start_export(context, obj, path, tolerance_mm=.001):
    from . import tpms_manufacturing_release as release
    mesh, prepared = release.prepare_export(context, obj, path, tolerance_mm)
    try:
        return _start(prepared, 'EXPORT:'+prepared['source_id'], mesh)
    finally:
        bpy.data.meshes.remove(mesh)


def _start(prepared, key, input_mesh=None):
    global LAST_MESSAGE
    cancel(key)
    folder = tempfile.mkdtemp(prefix='blender_tpms_manufacturing_')
    log = None
    process = None
    try:
        if input_mesh is not None:
            prepared = {**prepared, 'input_mesh_name': input_mesh.name}
            bpy.data.libraries.write(os.path.join(folder, 'source.blend'), {input_mesh})
        path = os.path.join(folder, 'job.json')
        with open(path, 'w', encoding='utf8') as stream:
            json.dump(prepared, stream, ensure_ascii=False, allow_nan=False)
        log = open(os.path.join(folder, 'worker.log'), 'w', encoding='utf8')
        process = subprocess.Popen([bpy.app.binary_path, '--background', '--factory-startup', '--threads', '4',
            '--python-exit-code', '1', '--python', os.path.join(os.path.dirname(__file__),
            'tpms_manufacturing_worker.py'), '--', path], stdout=log, stderr=subprocess.STDOUT,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        JOBS[key] = {'prepared': prepared, 'folder': folder, 'log': log, 'process': process,
                     'started': time.monotonic(), 'state': 'RUNNING', 'peak_memory_bytes': 0}
        FINISHED.pop(key, None)
        LAST_MESSAGE = 'RUNNING: '+prepared['source_name']
        if not bpy.app.background and not bpy.app.timers.is_registered(poll):
            bpy.app.timers.register(poll, first_interval=.1)
        return key
    except Exception:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait(timeout=10)
        if log:
            log.close()
        shutil.rmtree(folder, ignore_errors=True)
        raise


def poll():
    for key, job in list(JOBS.items()):
        mesh = None
        try:
            process = job['process']
            settings = job['prepared']['settings']
            job['peak_memory_bytes'] = max(job['peak_memory_bytes'], tpms_jobs.peak_memory_bytes(process))
            if (time.monotonic()-job['started'] > settings['seconds_budget']+20 or
                    job['peak_memory_bytes'] > settings['memory_budget_mb']*1024**2):
                cancel(key, 'BUDGET_EXCEEDED', '时间/内存预算耗尽，原中面和厚壁保留')
                continue
            if process.poll() is None:
                continue
            path = os.path.join(job['folder'], 'result.json')
            if not os.path.exists(path):
                raise ValueError('制造 worker 未完成，原结果保留')
            with open(path, encoding='utf8') as stream:
                result = json.load(stream)
            if process.returncode or result.get('error'):
                raise ValueError(result.get('error', '制造 worker 异常退出'))
            if job['prepared'].get('kind') == 'PRINT_EXPORT':
                from . import tpms_manufacturing_release as release
                try:
                    output = release.publish_export(bpy.context, job['prepared'], job['folder'], result['report'])
                except (ValueError, ReferenceError) as exc:
                    _finish(key, 'STALE', str(exc))
                    continue
                job['result_name'], job['report'] = output.name, result['report']
                _finish(key, 'COMPLETED')
                continue
            if job['prepared'].get('kind') in {'AUDIT', 'FINAL_INSPECTION'}:
                if job['prepared']['kind'] == 'AUDIT':
                    from . import tpms_manufacturing_audit as reporter
                    report_key = 'audit'
                else:
                    from . import tpms_manufacturing_inspect as reporter
                    report_key = 'inspection'
                try:
                    output = reporter.publish(bpy.context, job['prepared'], result[report_key])
                except (ValueError, ReferenceError) as exc:
                    _finish(key, 'STALE', str(exc))
                    continue
                job['result_name'] = output.name
                job['report'] = result[report_key]
                _finish(key, 'COMPLETED')
                if not bpy.app.background and bpy.ops.ed.undo_push.poll():
                    bpy.ops.ed.undo_push(message='TPMS '+report_key)
                continue
            is_mesh = job['prepared'].get('kind') == 'MESH_COPY'
            if is_mesh:
                from . import tpms_manufacturing_mesh
            publisher = tpms_manufacturing_mesh if is_mesh else manufacturing
            try:
                publisher.targets(bpy.context, job['prepared'])
            except (ValueError, ReferenceError) as exc:
                _finish(key, 'STALE', str(exc))
                continue
            with bpy.data.libraries.load(os.path.join(job['folder'], 'result.blend')) as (_, data):
                data.meshes = [result['mesh_name']]
            mesh = data.meshes[0]
            if mesh is None:
                raise ValueError('制造 worker 未提供网格')
            owned, mesh = mesh, None
            output = publisher.publish(bpy.context, job['prepared'], owned, result['report'])
            job['result_name'] = output.name
            job['report'] = result['report'] if is_mesh else result['report']['manufacturing']
            _finish(key, 'COMPLETED')
            if not bpy.app.background and bpy.ops.ed.undo_push.poll():
                bpy.ops.ed.undo_push(message='TPMS manufacturing mesh copy' if is_mesh else 'TPMS physical wall copy')
        except (ValueError, RuntimeError, OSError, KeyError, TypeError, ReferenceError) as exc:
            if key in JOBS:
                _finish(key, 'FAILED', str(exc))
        finally:
            if mesh is not None and mesh.users == 0:
                bpy.data.meshes.remove(mesh)
    return .1 if JOBS else None


@persistent
def _lifecycle(*_args):
    cancel_all()


def register():
    for handlers in (bpy.app.handlers.load_pre, bpy.app.handlers.undo_pre,
                     bpy.app.handlers.redo_pre, bpy.app.handlers.exit_pre):
        if _lifecycle not in handlers:
            handlers.append(_lifecycle)


def unregister():
    cancel_all()
    for handlers in (bpy.app.handlers.load_pre, bpy.app.handlers.undo_pre,
                     bpy.app.handlers.redo_pre, bpy.app.handlers.exit_pre):
        if _lifecycle in handlers:
            handlers.remove(_lifecycle)
    if bpy.app.timers.is_registered(poll):
        bpy.app.timers.unregister(poll)


classes = ()
