# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Private physical-wall worker, covering native evaluation and thickness checks."""

import json
import os
import sys
import traceback

import bpy
from bl_operators import tpms_jobs, tpms_manufacturing


def main():
    path = sys.argv[sys.argv.index('--')+1]
    folder = os.path.dirname(path)
    try:
        with open(path, encoding='utf8') as stream:
            prepared = json.load(stream)
        print('TPMS_MANUFACTURING_NATIVE_BEGIN', flush=True)
        if prepared.get('kind') in {'AUDIT', 'FINAL_INSPECTION'}:
            if prepared['kind'] == 'AUDIT':
                from bl_operators import tpms_manufacturing_audit as reporter
                report_key = 'audit'
            else:
                from bl_operators import tpms_manufacturing_inspect as reporter
                report_key = 'inspection'
            with bpy.data.libraries.load(os.path.join(folder, 'source.blend')) as (_, data):
                data.meshes = [prepared['input_mesh_name']]
            report = reporter.compute(data.meshes[0], prepared)
            result = {report_key: report}
        elif prepared.get('kind') == 'PRINT_EXPORT':
            from bl_operators import tpms_manufacturing_release as release
            with bpy.data.libraries.load(os.path.join(folder, 'source.blend')) as (_, data):
                data.meshes = [prepared['input_mesh_name']]
            report = release.compute_export(data.meshes[0], prepared, folder)
            result = {'report': report}
        elif prepared.get('kind') == 'MESH_COPY':
            from bl_operators import tpms_manufacturing_mesh
            input_mesh = None
            if prepared['source_type'] == 'MESH':
                with bpy.data.libraries.load(os.path.join(folder, 'source.blend')) as (_, data):
                    data.meshes = [prepared['input_mesh_name']]
                input_mesh = data.meshes[0]
            mesh, report = tpms_manufacturing_mesh.compute(prepared, input_mesh)
            bpy.data.libraries.write(os.path.join(folder, 'result.blend'), {mesh})
            result = {'mesh_name': mesh.name, 'report': report}
        else:
            mesh, report = tpms_manufacturing.compute(prepared)
            print('TPMS_MANUFACTURING_THICKNESS_VALIDATED', flush=True)
            bpy.data.libraries.write(os.path.join(folder, 'result.blend'), {mesh})
            result = {'mesh_name': mesh.name, 'report': report}
        peak = tpms_jobs.peak_memory_bytes()
        if peak > prepared['settings']['memory_budget_mb']*1024**2:
            raise ValueError('制造内存预算耗尽')
        (report if prepared.get('kind') in {'AUDIT', 'MESH_COPY', 'FINAL_INSPECTION', 'PRINT_EXPORT'} else report['manufacturing'])['worker_peak_memory_bytes'] = peak
    except Exception as exc:
        traceback.print_exc()
        result = {'error': str(exc)}
    with open(os.path.join(folder, 'result.json'), 'w', encoding='utf8') as stream:
        json.dump(result, stream, ensure_ascii=False, allow_nan=False)
    if 'error' in result:
        raise RuntimeError(result['error'])


if __name__ == '__main__':
    main()
