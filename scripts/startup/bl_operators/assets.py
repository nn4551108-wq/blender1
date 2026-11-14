# SPDX-FileCopyrightText: 2020-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
Asset Browser and Library operators.

This module contains operators for:
- Asset Browser (ASSET_OT_*): Tag management and asset file operations
- Outliner Libraries (OUTLINER_OT_*): Library blend file operations

Both ASSET_OT and OUTLINER_OT operators are kept together as they share
common functionality for opening blend files in new Blender instances.
"""

from __future__ import annotations

import bpy
from bpy.types import Operator
from bpy.props import StringProperty
from bpy.app.translations import (
    pgettext_data as data_,
    pgettext_rpt as rpt_,
)


from bpy_extras.asset_utils import (
    SpaceAssetInfo,
)


class BlendFileOpener:
    # """Contains methods top open a blend file from within Blender"""
    # bl_idname = "blend_file_opener"
    # bl_label = "Open Blend File"
    # bl_options = {'REGISTER'}

    _process = None  # Optional[subprocess.Popen]
    _timer = None

    def modal(self, context, event, fn_on_process_finished):
        """Monitor the subprocess until it completes."""
        if event.type != 'TIMER':
            return {'PASS_THROUGH'}

        if self._process is None:
            self.report({'ERROR'}, "Unable to find any running process")
            self.cancel(context)
            return {'CANCELLED'}

        returncode = self._process.poll()
        if returncode is None:
            # Process is still running.
            return {'RUNNING_MODAL'}

        if returncode:
            self.report({'WARNING'},
                        rpt_("Blender sub-process exited with error code {:d}").format(returncode))

        fn_on_process_finished(context)
        self.cancel(context)
        return {'FINISHED'}

    def cancel(self, context):
        """Clean up timer when operation is cancelled"""
        wm = context.window_manager
        if self._timer is not None:
            wm.event_timer_remove(self._timer)
            self._timer = None

    def open_in_new_blender(self, context, filepath):
        """Launch Blender for the given file and start monitoring until it quits"""
        import subprocess

        cli_args = [bpy.app.binary_path, str(filepath)]
        self._process = subprocess.Popen(cli_args)

        wm = context.window_manager
        self._timer = wm.event_timer_add(0.1, window=context.window)

    def _refresh_asset_browsers(self, context):
        """Refresh all open asset browser windows."""
        for window in context.window_manager.windows:
            for area in window.screen.areas:
                if area.type != 'FILE_BROWSER':
                    continue
                if area.spaces.active.browse_mode != 'ASSETS':
                    continue
                try:
                    with context.temp_override(window=window, area=area):
                        if bpy.ops.asset.library_refresh.poll():
                            bpy.ops.asset.library_refresh()
                except (TypeError, AttributeError):
                    if bpy.ops.asset.library_refresh.poll():
                        bpy.ops.asset.library_refresh()

    def _reload_linked_libraries(self, abs_filepath):
        """Reload all linked libraries that correspond to the given filepath."""
        import os

        directory, filename = os.path.split(abs_filepath)

        libs_to_reload = [
            lib for lib in bpy.data.libraries
            if bpy.path.abspath(lib.filepath) == abs_filepath
        ]
        for lib in libs_to_reload:
            if not lib.users_id:
                continue
            bpy.ops.wm.lib_reload(
                library=lib.name,
                filepath=abs_filepath,
                directory=directory,
                filename=filename,
            )


class AssetBrowserMetadataOperator:
    @classmethod
    def poll(cls, context):
        if not SpaceAssetInfo.is_asset_browser_poll(context) or not context.asset:
            return False

        if not context.asset.local_id:
            Operator.poll_message_set(
                "Asset metadata from external asset libraries cannot be "
                "edited, only assets stored in the current file can"
            )
            return False
        return True


class ASSET_OT_tag_add(AssetBrowserMetadataOperator, Operator):
    """Add a new keyword tag to the active asset"""

    bl_idname = "asset.tag_add"
    bl_label = "Add Asset Tag"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        active_asset = context.asset
        active_asset.metadata.tags.new(data_("Tag"))

        return {'FINISHED'}


class ASSET_OT_tag_remove(AssetBrowserMetadataOperator, Operator):
    """Remove an existing keyword tag from the active asset"""

    bl_idname = "asset.tag_remove"
    bl_label = "Remove Asset Tag"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        if not super().poll(context):
            return False

        active_asset = context.asset
        asset_metadata = active_asset.metadata
        return asset_metadata.active_tag in range(len(asset_metadata.tags))

    def execute(self, context):
        active_asset = context.asset
        asset_metadata = active_asset.metadata
        tag = asset_metadata.tags[asset_metadata.active_tag]

        asset_metadata.tags.remove(tag)
        asset_metadata.active_tag -= 1

        return {'FINISHED'}


class ASSET_OT_open_containing_blend_file(Operator):
    """Open the blend file that contains the active asset"""

    bl_idname = "asset.open_containing_blend_file"
    bl_label = "Open Blend File"
    bl_options = {'REGISTER'}

    blend_file_opener = BlendFileOpener()

    @classmethod
    def poll(cls, context):
        asset = getattr(context, "asset", None)

        if not asset:
            cls.poll_message_set("No asset selected")
            return False
        if asset.local_id:
            cls.poll_message_set("Selected asset is contained in the current file")
            return False
        if asset.is_online:
            cls.poll_message_set("Selected asset is stored online")
            return False
        # This could become a built-in query, for now this is good enough.
        if asset.full_library_path.endswith(".asset.blend"):
            cls.poll_message_set(
                "Selected asset is contained in a file managed by the asset system, manual edits should be avoided",
            )
            return False
        return True

    def execute(self, context):
        asset = context.asset

        if asset.local_id:
            self.report({'WARNING'}, "This asset is stored in the current blend file")
            return {'CANCELLED'}

        asset_lib_path = asset.full_library_path
        self._asset_lib_path = asset_lib_path  # Store for use in on_process_finished.
        self.blend_file_opener.open_in_new_blender(context, asset_lib_path)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        self.blend_file_opener.cancel(self, context)

    def modal(self, context, event):
        return self.blend_file_opener.modal(self, context, event, self.on_process_finished)

    def on_process_finished(self, context):
        """Reload linked library and refresh all asset browsers after opening the file"""
        asset_lib_path = self._get_asset_lib_path(context)
        if not asset_lib_path:
            # Fallback: just refresh asset library if we can't get the path.
            if bpy.ops.asset.library_refresh.poll():
                bpy.ops.asset.library_refresh()
            return

        abs_filepath = bpy.path.abspath(asset_lib_path)

        # Refresh all asset browsers, then reload linked libraries.
        self.blend_file_opener._refresh_asset_browsers(context)
        self.blend_file_opener._reload_linked_libraries(abs_filepath)

    def _get_asset_lib_path(self, context):
        """Get the asset library path from the asset being opened.

        This is needed to find the Library data-blocks that correspond to the
        opened file so we can reload them after editing.
        """
        # The asset library path was stored when execute() was called.
        if hasattr(self, '_asset_lib_path'):
            return self._asset_lib_path
        return None


class OUTLINER_OT_open_library_blend(Operator):
    """Open the blend file of the selected library in a new Blender instance"""

    bl_idname = "outliner.open_library_blend"
    bl_label = "Open Blend File"
    bl_options = {'REGISTER'}

    blend_file_opener = BlendFileOpener()

    filepath: StringProperty(
        name="Library Path",
        description="Path to the library blend file",
        subtype='FILE_PATH',
        options={'PATH_SUPPORTS_BLEND_RELATIVE'},
    )

    def execute(self, context):
        filepath = bpy.path.abspath(self.filepath)

        import os
        if not filepath:
            self.report({'ERROR'}, f"No library path available: {filepath}")
            return {'CANCELLED'}

        if not os.path.exists(filepath):
            self.report({'ERROR'}, f"Library file not found: {filepath}")
            return {'CANCELLED'}

        self.blend_file_opener.open_in_new_blender(context, filepath)
        wm = context.window_manager
        wm.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        self.blend_file_opener.cancel(context)
        return {'CANCELLED'}

    def modal(self, context, event):
        return self.blend_file_opener.modal(context, event, self.on_process_finished)

    def on_process_finished(self, context):
        """Reload linked library and refresh all open asset browsers after editing."""
        abs_filepath = bpy.path.abspath(self.filepath)

        self.blend_file_opener._refresh_asset_browsers(context)
        self.blend_file_opener._reload_linked_libraries(abs_filepath)


classes = (
    ASSET_OT_tag_add,
    ASSET_OT_tag_remove,
    ASSET_OT_open_containing_blend_file,
    OUTLINER_OT_open_library_blend,
)