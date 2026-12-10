# SPDX-FileCopyrightText: 2009-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from __future__ import annotations

# support reloading sub-modules
if "bpy" in locals():
    from importlib import reload
    _modules_loaded[:] = [reload(val) for val in _modules_loaded]
    del reload

_modules = [
    "add_mesh_torus",
    "anim",
    "assets",
    "bone_selection_sets",
    "clip",
    "connect_to_output",
    "console",
    "constraint",
    "copy_global_transform",
    "differential_geometry",
    "file",
    "geometry_nodes",
    "grease_pencil",
    "image",
    "image_as_planes",
    "math_visualization",
    "math_visualization_dg",
    "math_visualization_symbolic",
    "mesh",
    "node",
    "object",
    "object_align",
    "object_quick_effects",
    "object_randomize_transform",
    "packaging",
    "papermodel",
    "presets",
    "render",
    "rigidbody",
    "screen_play_rendered_anim",
    "sequencer",
    "sheet_nodes",
    "sheet_workbench",
    "sheet_document",
    "spreadsheet",
    "tpms",
    "tpms_implicit",
    "tpms_implicit_design",
    "tpms_lattice_design",
    "tpms_material",
    "tpms_implicit_nodes",
    "tpms_components",
    "tpms_analysis",
    "tpms_jobs",
    "tpms_interaction",
    "tpms_patchfit",
    "tpms_reconstruct_seed",
    "tpms_reconstruct",
    "tpms_reconstruct_jobs",
    "tpms_manufacturing",
    "tpms_manufacturing_jobs",
    "userpref",
    "uvcalc_follow_active",
    "uvcalc_lightmap",
    "uvcalc_transform",
    "vertexpaint_dirt",
    "view3d",
    "world",
    "wm",
]

import bpy

if bpy.app.build_options.freestyle:
    _modules.append("freestyle")

__import__(name=__name__, fromlist=_modules)
_namespace = globals()
_modules_loaded = [_namespace[name] for name in _modules]
del _namespace


def register():
    from bpy.utils import register_class
    from . import (
        bone_selection_sets,
        copy_global_transform,
    )

    for mod in _modules_loaded:
        for cls in mod.classes:
            register_class(cls)

    bone_selection_sets.register()
    copy_global_transform.register()
    papermodel.register()
    tpms_components.register()
    tpms_implicit.register()
    tpms_implicit_nodes.register()
    tpms_reconstruct.register()
    tpms_reconstruct_jobs.register()
    tpms_manufacturing.register()
    tpms_manufacturing_jobs.register()


def unregister():
    from bpy.utils import unregister_class
    from . import (
        bone_selection_sets,
        copy_global_transform,
    )

    bone_selection_sets.unregister()
    copy_global_transform.unregister()
    papermodel.unregister()
    tpms_implicit.unregister()
    tpms_implicit_nodes.unregister()
    tpms_manufacturing_jobs.unregister()
    tpms_manufacturing.unregister()
    tpms_reconstruct_jobs.unregister()
    tpms_reconstruct.unregister()
    tpms_components.unregister()

    for mod in reversed(_modules_loaded):
        for cls in reversed(mod.classes):
            if getattr(bpy.types, cls.__name__, None) is not None:
                unregister_class(cls)
