# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Private command-line worker. The parent kills this process to cancel native calls."""

import json
import os
import sys
import traceback

import bpy
import bl_operators


def main():
    path = sys.argv[sys.argv.index('--')+1]
    folder = os.path.dirname(path)
    operators = os.path.dirname(os.path.abspath(__file__))
    bl_operators.__path__.insert(0, operators)
    for name in ('tpms_geometry', 'tpms_hosts', 'tpms_components', 'tpms_jobs', 'tpms'):
        sys.modules.pop('bl_operators.'+name, None)
        if hasattr(bl_operators, name):
            delattr(bl_operators, name)
    from bl_operators import tpms, tpms_geometry as geo, tpms_jobs as jobs
    try:
        with open(path, encoding='utf8') as stream:
            payload = json.load(stream)
        definition = tpms.validate_definition(payload['definition'])
        host = None
        if payload['host']:
            with bpy.data.libraries.load(os.path.join(folder, 'host.blend')) as (_, target):
                target.meshes = [payload['host']]
            host = target.meshes[0]
        mesh, report = geo.build_mesh(definition, preview=payload['preview'], host_mesh=host,
                                      mapping=payload['mapping'])
        report['worker_peak_memory_bytes'] = jobs.peak_memory_bytes()
        if payload.get('host_metadata'):
            report['host'] = {**payload['host_metadata'], 'clip_error_estimate': report['sampling_position_error_estimate']}
        bpy.data.libraries.write(os.path.join(folder, 'result.blend'), {mesh})
        result = {'mesh_name': mesh.name, 'report': report}
    except Exception as exc:
        traceback.print_exc()
        result = {'error': str(exc)}
    with open(os.path.join(folder, 'result.json'), 'w', encoding='utf8') as stream:
        json.dump(result, stream, ensure_ascii=False, allow_nan=False)
    if 'error' in result:
        raise RuntimeError(result['error'])


if __name__ == '__main__':
    main()
