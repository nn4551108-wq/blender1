# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy
import numpy as np

obj = bpy.data.objects["test_object"]
reference = None

for _ in range(50):
    obj.update_tag()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    depsgraph.update()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    try:
        uv = np.empty(len(mesh.loops) * 2, dtype=np.float32)
        mesh.uv_layers[0].data.foreach_get("uv", uv)
        if reference is None:
            reference = uv
        elif not np.array_equal(uv, reference):
            raise AssertionError("Subdivision produced different UVs for unchanged geometry")
    finally:
        evaluated.to_mesh_clear()
