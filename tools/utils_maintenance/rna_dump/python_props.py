# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# Register Python defined RNA with many property options, dumped at exit.
import bpy
from bpy.props import (
    BoolProperty, BoolVectorProperty, IntProperty, IntVectorProperty, FloatProperty,
    FloatVectorProperty, StringProperty, EnumProperty, PointerProperty, CollectionProperty,
)


def update_fn(self, context):
    pass


def get_int(self):
    return 1


def set_int(self, value):
    pass


def get_transform(self, value, is_set):
    return value


def set_transform(self, new_value, curr_value, is_set):
    return new_value


def enum_items(self, context):
    return [('A', "A", ""), ('B', "B", "")]


def search_fn(self, context, edit_text):
    return ["a", "b"]


def poll_fn(self, obj):
    return True


class TestItem(bpy.types.PropertyGroup):
    value: IntProperty()


class TestGroup(bpy.types.PropertyGroup):
    b: BoolProperty(name="B", description="Bool", default=True, options={'HIDDEN', 'SKIP_SAVE'})
    b_upd: BoolProperty(update=update_fn, override={'LIBRARY_OVERRIDABLE'}, translation_context="Ctx")
    bv: BoolVectorProperty(size=3, default=(True, False, True), subtype='XYZ')
    bv_layer: BoolVectorProperty(size=20, subtype='LAYER')
    i: IntProperty(min=-5, max=10, soft_min=0, soft_max=5, step=2, default=3, subtype='PIXEL')
    i_get: IntProperty(get=get_int, set=set_int)
    i_tr: IntProperty(get_transform=get_transform, set_transform=set_transform)
    iv: IntVectorProperty(size=4, default=(1, 2, 3, 4), min=0, max=100)
    im: IntVectorProperty(size=(2, 3))
    f: FloatProperty(min=-1.0, max=2.0, soft_min=0.0, soft_max=1.0, step=5, precision=4,
                     default=0.5, subtype='FACTOR', unit='LENGTH')
    f_upd: FloatProperty(update=update_fn, options={'ANIMATABLE', 'LIBRARY_EDITABLE'})
    fv: FloatVectorProperty(size=3, subtype='COLOR_GAMMA', min=0.0, max=1.0, default=(1, 0, 0))
    fm: FloatVectorProperty(size=(4, 4), subtype='MATRIX')
    s: StringProperty(default="abc", maxlen=32, subtype='FILE_PATH',
                      options={'PATH_SUPPORTS_BLEND_RELATIVE', 'OUTPUT_PATH'})
    s_search: StringProperty(search=search_fn, search_options={'SORT'})
    s_tedit: StringProperty(options={'TEXTEDIT_UPDATE'}, update=update_fn)
    e: EnumProperty(items=[('X', "X", "x", 'OBJECT_DATA', 1), ('Y', "Y", "y", 'MESH_DATA', 2)],
                    default='Y')
    e_flag: EnumProperty(items=[('X', "X", ""), ('Y', "Y", "")], options={'ENUM_FLAG'},
                         default={'X', 'Y'})
    e_dyn: EnumProperty(items=enum_items)
    p: PointerProperty(type=bpy.types.Object, poll=poll_fn, update=update_fn)
    p_group: PointerProperty(type=TestItem)
    c: CollectionProperty(type=TestItem, options={'HIDDEN'})


class TEST_OT_operator(bpy.types.Operator):
    """Test operator"""
    bl_idname = "test.operator"
    bl_label = "Test Operator"
    bl_options = {'REGISTER', 'UNDO'}
    bl_property = "e"

    i: IntProperty(name="Int", options={'SKIP_SAVE'})
    e: EnumProperty(items=enum_items)
    s: StringProperty(options={'HIDDEN'})

    def execute(self, context):
        return {'FINISHED'}


class TEST_OT_macro(bpy.types.Macro):
    bl_idname = "test.macro"
    bl_label = "Test Macro"


class TEST_GGT_group(bpy.types.GizmoGroup):
    bl_idname = "TEST_GGT_group"
    bl_label = "Test Gizmo Group"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'WINDOW'

    def setup(self, context):
        pass


class TestGizmo(bpy.types.Gizmo):
    bl_idname = "TEST_GT_gizmo"
    bl_target_properties = ({"id": "offset", "type": 'FLOAT', "array_length": 1},)

    f: FloatProperty()

    def draw(self, context):
        pass

    def draw_select(self, context, select_id):
        pass


classes = (TestItem, TestGroup, TEST_OT_operator, TEST_OT_macro, TEST_GGT_group, TestGizmo)
for cls in classes:
    bpy.utils.register_class(cls)
TEST_OT_macro.define("TEST_OT_operator")

bpy.types.Scene.test_group = PointerProperty(type=TestGroup)
bpy.types.Object.test_int = IntProperty(default=7)
bpy.types.Object.test_removed = FloatProperty()
del bpy.types.Object.test_removed

# Re-register to exercise freeing and redefining.
bpy.utils.unregister_class(TEST_OT_operator)
bpy.utils.register_class(TEST_OT_operator)
print("py_rna done")
