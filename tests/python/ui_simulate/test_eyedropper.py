# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import modules.ui_test_utils as ui


def object_eyedropper_windows():
    import bpy
    import sys

    # Simulated events bypass native mouse capture. On macOS the receiving window
    # is the one under the pointer, even for an eyedropper started elsewhere.
    if sys.platform != "darwin":
        return

    e, t, viewport = ui.test_window()
    wm = bpy.context.window_manager
    camera = bpy.data.objects["Camera"]
    viewport.view_layer.objects.active = camera
    constraint = camera.constraints.new('COPY_LOCATION')
    bpy.ops.wm.window_new_main()
    yield
    properties = next(win for win in wm.windows if win != viewport)
    area = ui.get_window_area_by_type(properties, 'PROPERTIES')
    area.spaces.active.context = 'CONSTRAINT'
    yield
    yield
    region = next(r for r in area.regions if r.type == 'WINDOW')

    center = ui.get_area_center_from_spacetype(viewport, 'VIEW_3D')

    def start():
        with bpy.context.temp_override(window=properties, area=area, region=region):
            t.assertTrue(wm.try_activate_rna_button(region, constraint, "target", 'HIGHLIGHT'))
            t.assertEqual(bpy.ops.ui.eyedropper_id('INVOKE_DEFAULT'), {'RUNNING_MODAL'})
        yield
        yield e.cursor_position_set(*center, move=True)

    def check_finished():
        for win in wm.windows:
            t.assertNotIn('UI_OT_eyedropper_id', [op.bl_idname for op in win.modal_operators])

    for action in (e.leftmouse, e.esc, e.rightmouse):
        yield from start()
        yield action()
        t.assertEqual(constraint.target, bpy.data.objects["Cube"])
        check_finished()

    # Closing a participating window must clean up the remaining handler.
    yield from start()
    with bpy.context.temp_override(window=viewport):
        bpy.ops.wm.window_close()
    yield
    t.assertEqual(len(wm.windows), 1)
    check_finished()
