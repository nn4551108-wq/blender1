# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Isolated Route B jobs with cancellation and source/output generation guards."""

import hashlib
import json
import os
import shutil
import subprocess
import tempfile
import time
import uuid

import bpy
import numpy as np
from bpy.app.handlers import persistent
from bpy.types import Operator

from . import tpms, tpms_components as components, tpms_hosts as hosts, tpms_jobs
from . import tpms_reconstruct as reconstruct

JOBS = {}
FINISHED = {}


def curve_signature(obj):
    if obj is None:
        return None
    digest = hashlib.sha256()
    for spline in obj.data.splines:
        values = np.zeros(len(spline.points)*4, dtype=np.float32)
        spline.points.foreach_get('co', values)
        digest.update(values.tobytes())
        digest.update(str((spline.order_u, spline.order_v, spline.point_count_u, spline.point_count_v,
                           spline.use_endpoint_u, spline.use_endpoint_v)).encode())
    def scalar_record(item):
        values = []
        for prop in item.bl_rna.properties:
            if prop.type in {'BOOLEAN', 'INT', 'FLOAT', 'STRING', 'ENUM'}:
                value = getattr(item, prop.identifier)
                values.append((prop.identifier, tuple(value) if getattr(prop, 'is_array', False) else value))
        return values
    digest.update(str([(scalar_record(step), [scalar_record(i) for i in step.inputs])
                       for step in obj.data.hist_steps]).encode())
    digest.update(str([list(row) for row in obj.matrix_world]).encode())
    return digest.hexdigest()


def source_signature(context, source):
    mesh = reconstruct.snapshot(context, source)
    try:
        record = [components.mesh_signature(mesh), [list(row) for row in source.matrix_world],
                  tpms.read_definition(source) if tpms._is_component(source) else None]
        return hashlib.sha256(components.encode(record).encode()).hexdigest()
    finally:
        bpy.data.meshes.remove(mesh)


def tool_signature(context, output):
    if output is None:
        return None
    records = []
    for step in output.data.hist_steps:
        for item in step.inputs:
            obj = item.object
            if obj is None or obj == output:
                continue
            if obj.type in {'SURFACE', 'CURVE'}:
                records.append((obj.name_full, curve_signature(obj)))
                continue
            if obj.get('tpms_control_archive'):
                corners = obj.data.attributes.get('tpms_corner')
                records.append((obj.name_full, components.mesh_signature(obj.data),
                                [v.value for v in corners.data] if corners else None))
                continue
            mesh = hosts.evaluated_snapshot(context, obj, output.matrix_world.inverted())
            try:
                records.append((obj.name_full, components.mesh_signature(mesh)))
            finally:
                bpy.data.meshes.remove(mesh)
    return components.encode(records)


def _dispose(job):
    job['log'].close()
    shutil.rmtree(job['folder'], ignore_errors=True)


def cancel(key, state='CANCELLED'):
    job = JOBS.pop(key, None)
    if job is None:
        return
    started = time.monotonic()
    process = job['process']
    if process.poll() is None:
        process.kill()
    process.wait(timeout=10)
    _dispose(job)
    job['state'] = state
    job['cancel_latency_seconds'] = time.monotonic()-started
    FINISHED[key] = {k: v for k, v in job.items() if k not in {'process', 'log', 'source', 'output'}}
    source = bpy.data.objects.get(job['source_name'])
    if source and hosts.identity(source, create=False) == job['source_id']:
        source['tpms_reconstruction_job'] = state


def cancel_all(*_args):
    for key in list(JOBS):
        cancel(key)


def start(context, source, settings=None, output=None):
    settings = reconstruct.options(settings)
    source_id = hosts.identity(source)
    key = output.get('tpms_reconstruction_id') if output else source_id
    cancel(key)
    folder = tempfile.mkdtemp(prefix='blender_tpms_nurbs_')
    mesh = reconstruct.snapshot(context, source)
    log = None
    process = None
    try:
        signature = source_signature(context, source)
        output_signature = curve_signature(output)
        tools_signature = tool_signature(context, output)
        bpy.data.libraries.write(os.path.join(folder, 'source.blend'), {mesh, output} if output else {mesh})
        payload = {'mesh': mesh.name, 'settings': settings,
                   'source_name': source.name, 'source_matrix_world': [list(row) for row in source.matrix_world],
                   'output': output.name if output else None,
                   'definition': tpms.read_definition(source) if tpms._is_component(source) else None}
        path = os.path.join(folder, 'job.json')
        with open(path, 'w', encoding='utf8') as stream:
            json.dump(payload, stream, allow_nan=False)
        log = open(os.path.join(folder, 'worker.log'), 'w', encoding='utf8')
        process = subprocess.Popen([bpy.app.binary_path, '--background', '--factory-startup', '--threads', '4',
            '--python-exit-code', '1', '--python', os.path.join(os.path.dirname(__file__),
            'tpms_reconstruct_worker.py'), '--', path], stdout=log, stderr=subprocess.STDOUT,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        job = {'source': source, 'source_name': source.name, 'source_id': source_id, 'output': output,
               'signature': signature, 'output_signature': output_signature,
               'tool_signature': tools_signature,
               'folder': folder, 'log': log, 'process': process, 'started': time.monotonic(),
               'settings': settings, 'state': 'RUNNING', 'token': str(uuid.uuid4())}
        JOBS[key] = job
        FINISHED.pop(key, None)
        source['tpms_reconstruction_job'] = 'RUNNING '+key
        if not bpy.app.background and not bpy.app.timers.is_registered(poll):
            bpy.app.timers.register(poll, first_interval=.1)
        return key
    except Exception:
        if process and process.poll() is None:
            process.kill()
            process.wait(timeout=10)
        if log:
            log.close()
        shutil.rmtree(folder, ignore_errors=True)
        raise
    finally:
        bpy.data.meshes.remove(mesh)


def poll():
    for key, job in list(JOBS.items()):
        if job['process'].poll() is None:
            try:
                with open(os.path.join(job['folder'], 'progress.json'), encoding='utf8') as stream:
                    progress = json.load(stream)
                job['stage'] = progress['stage']
                source = bpy.data.objects.get(job['source_name'])
                if source and hosts.identity(source, create=False) == job['source_id']:
                    label = 'RUNNING '+job['stage']
                    if source.get('tpms_reconstruction_job') != label:
                        source['tpms_reconstruction_job'] = label
            except (OSError, ValueError, KeyError):
                pass
            peak = tpms_jobs.peak_memory_bytes(job['process'])
            job['peak_memory_bytes'] = max(peak, job.get('peak_memory_bytes', 0))
            if (time.monotonic()-job['started'] > job['settings']['seconds_budget']+20 or
                    peak > tpms_jobs.MAX_JOB_MEMORY_BYTES):
                cancel(key, 'BUDGET_EXCEEDED')
            continue
        try:
            with open(os.path.join(job['folder'], 'result.json'), encoding='utf8') as stream:
                report = json.load(stream)
            job['report'] = report
            if 'error' in report or job['process'].returncode:
                raise ValueError(report.get('error', 'Reconstruction worker failed'))
            source, output = job['source'], job['output']
            if (hosts.identity(source, create=False) != job['source_id'] or
                    source_signature(bpy.context, source) != job['signature'] or
                    curve_signature(output) != job['output_signature'] or
                    tool_signature(bpy.context, output) != job['tool_signature']):
                job.update(state='STALE', error='Source/output/tool changed; worker result discarded')
                continue
            publish_started = time.monotonic()
            made = reconstruct.publish(bpy.context, source,
                os.path.join(job['folder'], 'result.blend'), report, output)
            job.update(state='COMPLETED', result_name=made.name, report=report,
                       publish_seconds=time.monotonic()-publish_started)
            if not bpy.app.background and bpy.ops.ed.undo_push.poll():
                bpy.ops.ed.undo_push(message='TPMS NURBS reconstruction')
        except (ValueError, OSError, RuntimeError, KeyError, ReferenceError) as exc:
            job.update(state='FAILED', error=str(exc))
        finally:
            job['seconds'] = time.monotonic()-job['started']
            source = bpy.data.objects.get(job['source_name'])
            if source and hosts.identity(source, create=False) == job['source_id']:
                source['tpms_reconstruction_job'] = job['state']+': '+job.get('error', '')
                if job.get('report'):
                    source['tpms_reconstruction_last_report'] = components.encode(
                        {**job['report'], 'job_state': job['state']})
            _dispose(job)
            JOBS.pop(key, None)
            FINISHED[key] = {k: v for k, v in job.items() if k not in {'process', 'log', 'source', 'output'}}
    return .1 if JOBS else None


class OBJECT_OT_tpms_reconstruct_cancel(Operator):
    bl_idname = 'object.tpms_reconstruct_cancel'
    bl_label = '取消 NURBS 重建'

    def execute(self, context):
        obj = context.active_object
        source = reconstruct.source_for(obj) if obj and 'tpms_reconstruction' in obj else obj
        for key, job in list(JOBS.items()):
            if job['source'] == source:
                cancel(key)
        return {'FINISHED'}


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


classes = (OBJECT_OT_tpms_reconstruct_cancel,)
