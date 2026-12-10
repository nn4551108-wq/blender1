# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Cancelable native evaluations in isolated Blender processes; bpy stays on its main thread."""

import json
import os
import shutil
import subprocess
import tempfile
import time
import uuid

import bpy
from bpy.props import EnumProperty
from bpy.types import Operator

from . import math_visualization as mv
from . import tpms_components as components
from . import tpms_hosts as hosts

JOBS = {}
FINISHED = {}
MAX_JOB_SECONDS = 300.0
MAX_JOB_MEMORY_BYTES = 4*1024**3


def peak_memory_bytes(process=None):
    if os.name != 'nt':
        import resource
        return int(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)*1024
    import ctypes
    from ctypes import wintypes

    class Counters(ctypes.Structure):
        _fields_ = [('cb', wintypes.DWORD), ('PageFaultCount', wintypes.DWORD)] + [
            (name, ctypes.c_size_t) for name in ('PeakWorkingSetSize', 'WorkingSetSize',
            'QuotaPeakPagedPoolUsage', 'QuotaPagedPoolUsage', 'QuotaPeakNonPagedPoolUsage',
            'QuotaNonPagedPoolUsage', 'PagefileUsage', 'PeakPagefileUsage')]
    value = Counters()
    value.cb = ctypes.sizeof(value)
    ctypes.windll.kernel32.GetCurrentProcess.restype = wintypes.HANDLE
    ctypes.windll.psapi.GetProcessMemoryInfo.argtypes = [wintypes.HANDLE, ctypes.POINTER(Counters), wintypes.DWORD]
    ctypes.windll.psapi.GetProcessMemoryInfo.restype = wintypes.BOOL
    handle = wintypes.HANDLE(int(process._handle)) if process else ctypes.windll.kernel32.GetCurrentProcess()
    if ctypes.windll.psapi.GetProcessMemoryInfo(handle, ctypes.byref(value), value.cb):
        return int(value.PeakWorkingSetSize)
    return 0


def _dispose(job):
    stream = job.get('log_stream')
    if stream:
        stream.close()
        job['log_stream'] = None
    shutil.rmtree(job['folder'], ignore_errors=True)


def cancel_job(key):
    job = JOBS.pop(key, None)
    if job is None:
        return None
    start = time.perf_counter()
    process = job['process']
    if process.poll() is None:
        process.kill()
    process.wait(timeout=10)
    job.update(state='CANCELLED', cancel_latency_seconds=time.perf_counter()-start)
    _dispose(job)
    job.pop('process', None)
    job.pop('callback', None)
    FINISHED[key] = job
    obj = bpy.data.objects.get(key)
    if obj and obj.get('tpms_instance_id') == job['instance_id']:
        obj['tpms_job_status'] = 'CANCELLED: previous result retained'
    return job


def cancel_all():
    for key in list(JOBS):
        cancel_job(key)


def start_job(context, obj, definition, *, preview=False, automatic=False, callback=None):
    """Snapshot dependencies before spawning; an obsolete generation never commits."""
    from . import tpms
    definition = tpms.validate_definition(definition)
    if not tpms._is_component(obj) or not obj.is_editable:
        raise mv.MathPlotError('异步计算需要现有可编辑 TPMS 组件')
    if definition['definition_id'] != tpms.read_definition(obj)['definition_id']:
        raise mv.MathPlotError('异步计算不能替换定义身份')
    if components.mesh_signature(obj.data) != obj.get('tpms_result_signature'):
        raise mv.MathPlotError('生成器网格已手工修改，请先建立编辑副本')
    key = obj.name
    cancel_job(key)
    signature = components.source_signature(obj, definition, preview)
    if signature == obj.get('tpms_source_signature') and callback is None:
        FINISHED[key] = {'state': 'CACHED', 'signature': signature, 'seconds': 0.0,
                         'report': json.loads(obj['tpms_report']), 'instance_id': obj['tpms_instance_id']}
        obj['tpms_job_status'] = 'CACHED'
        return FINISHED[key]
    folder = tempfile.mkdtemp(prefix='blender_tpms_')
    host = None
    try:
        host, mapping = hosts.prepare_sources(context, obj, definition)
        if host is not None:
            host.name = '.TPMS worker host'
            bpy.data.libraries.write(os.path.join(folder, 'host.blend'), {host})
        payload = {'definition': definition, 'preview': preview, 'mapping': mapping,
                   'host': host.name if host else None}
        if host is not None:
            source = hosts.source_for(obj)
            payload['host_metadata'] = {'source_id': hosts.identity(source, create=False),
                'source_type': source.type, 'evaluated_vertices': len(host.vertices),
                'source_signature': hosts.signature(source), 'source_tessellation_error_certified': False}
        path = os.path.join(folder, 'job.json')
        with open(path, 'w', encoding='utf8') as stream:
            json.dump(payload, stream, allow_nan=False)
        log = open(os.path.join(folder, 'worker.log'), 'w', encoding='utf8')
        try:
            process = subprocess.Popen([bpy.app.binary_path, '--background', '--factory-startup',
                '--threads', '4', '--python-exit-code', '1', '--python',
                os.path.join(os.path.dirname(__file__), 'tpms_worker.py'), '--', path],
                stdout=log, stderr=subprocess.STDOUT,
                creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        except Exception:
            log.close()
            raise
        job = {'state': 'RUNNING', 'process': process, 'folder': folder, 'definition': definition,
               'preview': preview, 'signature': signature, 'instance_id': obj['tpms_instance_id'],
               'original_definition': tpms.read_definition(obj), 'original_revision': obj['tpms_revision'],
               'original_mesh': components.mesh_signature(obj.data), 'started': time.perf_counter(),
               'automatic': automatic, 'callback': callback, 'log_stream': log,
               'token': str(uuid.uuid4())}
        JOBS[key] = job
        FINISHED.pop(key, None)
        obj['tpms_job_status'] = 'RUNNING '+job['token']
        if not bpy.app.background and not bpy.app.timers.is_registered(poll_jobs):
            bpy.app.timers.register(poll_jobs, first_interval=.1)
        return job
    except Exception:
        shutil.rmtree(folder, ignore_errors=True)
        raise
    finally:
        if host is not None and host.users == 0:
            bpy.data.meshes.remove(host)


def poll_jobs():
    from . import tpms
    for key, job in list(JOBS.items()):
        process = job['process']
        if process.poll() is None:
            elapsed = time.perf_counter()-job['started']
            peak = peak_memory_bytes(process)
            job['observed_peak_memory_bytes'] = max(peak, job.get('observed_peak_memory_bytes', 0))
            if elapsed > MAX_JOB_SECONDS or peak > MAX_JOB_MEMORY_BYTES:
                cancelled = cancel_job(key)
                cancelled.update(state='BUDGET_EXCEEDED', error='计算时间或峰值内存预算耗尽，原结果保留')
                obj = bpy.data.objects.get(key)
                if obj:
                    obj['tpms_job_status'] = cancelled['error']
            continue
        mesh = None
        try:
            output = os.path.join(job['folder'], 'result.json')
            if not os.path.exists(output):
                with open(os.path.join(job['folder'], 'worker.log'), encoding='utf8', errors='replace') as stream:
                    tail = stream.read()[-1800:]
                raise mv.MathPlotError('TPMS worker 未完成：'+tail)
            with open(output, encoding='utf8') as stream:
                result = json.load(stream)
            if result.get('error') or process.returncode:
                raise mv.MathPlotError(result.get('error', 'TPMS worker 失败'))
            obj = bpy.data.objects.get(key)
            if not obj or obj.get('tpms_instance_id') != job['instance_id']:
                job['state'] = 'STALE'
                continue
            expected = components.source_signature(obj, job['definition'], job['preview'])
            if (expected != job['signature'] or tpms.read_definition(obj) != job['original_definition'] or
                    obj.get('tpms_revision') != job['original_revision'] or
                    components.mesh_signature(obj.data) != job['original_mesh']):
                job['state'] = 'STALE'
                continue
            with bpy.data.libraries.load(os.path.join(job['folder'], 'result.blend')) as (source, target):
                target.meshes = [result['mesh_name']]
            mesh = target.meshes[0]
            report = result['report']
            if job['callback'] is None:
                tpms.commit_result(bpy.context, job['definition'], mesh, report, obj)
                mesh = None
                if not bpy.app.background and bpy.ops.ed.undo_push.poll():
                    bpy.ops.ed.undo_push(message='TPMS evaluated result')
            else:
                # The callback takes ownership, including deletion on cancellation.
                job['callback'](obj, mesh, report, job)
                mesh = None
            job.update(state='COMPLETED', report=report)
        except (ValueError, RuntimeError, OSError, KeyError, TypeError, ReferenceError) as exc:
            job.update(state='FAILED', error=str(exc))
            obj = bpy.data.objects.get(key)
            if obj and obj.get('tpms_instance_id') == job['instance_id']:
                obj['tpms_error'] = components.encode({'message': str(exc), 'previous_geometry_retained': True})
        finally:
            if mesh is not None and mesh.users == 0:
                bpy.data.meshes.remove(mesh)
            job['seconds'] = time.perf_counter()-job['started']
            JOBS.pop(key, None)
            _dispose(job)
            job.pop('callback', None)
            job.pop('process', None)
            FINISHED[key] = job
            obj = bpy.data.objects.get(key)
            if obj and obj.get('tpms_instance_id') == job['instance_id']:
                obj['tpms_job_status'] = job['state']
    return .1 if JOBS else None


class OBJECT_OT_tpms_compute(Operator):
    bl_idname = 'object.tpms_compute'
    bl_label = '可取消 TPMS 计算'
    quality: EnumProperty(items=(('PREVIEW', '预览', ''), ('FINAL', '最终', ''),
                                 ('CANCEL', '取消计算', '')), default='FINAL')

    @classmethod
    def poll(cls, context):
        return context.mode == 'OBJECT' and context.active_object and 'tpms_definition' in context.active_object

    def execute(self, context):
        try:
            if self.quality == 'CANCEL':
                cancel_job(context.active_object.name)
            else:
                start_job(context, context.active_object, components.effective_definition(context.active_object),
                          preview=self.quality == 'PREVIEW')
            return {'FINISHED'}
        except (ValueError, RuntimeError, OSError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


classes = (OBJECT_OT_tpms_compute,)
