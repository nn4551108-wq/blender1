# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Build and validate the complete native body in an isolated cancellable process."""

import json
import os
import sys
import time
import traceback

import bpy
import bl_operators
from mathutils import Matrix


def main():
    path = sys.argv[sys.argv.index('--')+1]
    folder = os.path.dirname(path)
    bl_operators.__path__.insert(0, os.path.dirname(os.path.abspath(__file__)))
    for name in ('tpms_patchfit', 'tpms_reconstruct_seed', 'tpms_reconstruct', 'tpms_reconstruct_jobs'):
        sys.modules.pop('bl_operators.'+name, None)
        if hasattr(bl_operators, name):
            delattr(bl_operators, name)
    from bl_operators import tpms_reconstruct as reconstruct
    def progress(stage, **values):
        temporary = os.path.join(folder, 'progress.tmp')
        with open(temporary, 'w', encoding='utf8') as stream:
            json.dump({'stage': stage, **values}, stream)
        os.replace(temporary, os.path.join(folder, 'progress.json'))
    started = time.monotonic()
    try:
        with open(path, encoding='utf8') as stream:
            payload = json.load(stream)
        with bpy.data.libraries.load(os.path.join(folder, 'source.blend')) as (_, target):
            target.meshes = [payload['mesh']]
            target.objects = [payload['output']] if payload['output'] else []
        output = target.objects[0] if target.objects else None
        for obj in list(bpy.data.objects):
            if not obj.users_collection:
                bpy.context.scene.collection.objects.link(obj)
        source = bpy.data.objects.new(payload['source_name'], target.meshes[0])
        source.matrix_world = Matrix(payload['source_matrix_world'])
        bpy.context.scene.collection.objects.link(source)
        if payload['definition']:
            source['tpms_definition'] = json.dumps(payload['definition'])
        progress('AUDIT_AND_FIT')
        result = reconstruct.compute(bpy.context, source, payload['settings'])
        progress('NATIVE_BODY_AND_HISTORY', patches=len(result['nets']))
        native_started = time.monotonic()
        body = reconstruct.commit(bpy.context, source, result, output)
        report = json.loads(body['tpms_reconstruction'])
        report['native_seconds'] = time.monotonic()-native_started
        report['worker_seconds'] = time.monotonic()-started
        report['worker_output_name'] = body.name
        del body['tpms_reconstruction_source']
        body['tpms_reconstruction'] = json.dumps(report, ensure_ascii=False, allow_nan=False)
        progress('SAVE_NATIVE_BODY')
        bpy.data.libraries.write(os.path.join(folder, 'result.blend'), {body})
    except Exception as exc:
        traceback.print_exc()
        report = {'error': str(exc), 'details': getattr(exc, 'report', {})}
    with open(os.path.join(folder, 'result.json'), 'w', encoding='utf8') as stream:
        json.dump(report, stream, ensure_ascii=False, allow_nan=False)
    if 'error' in report:
        raise RuntimeError(report['error'])


if __name__ == '__main__':
    main()
