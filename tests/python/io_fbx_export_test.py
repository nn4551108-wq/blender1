# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import math
import numbers
import pathlib
import re
import sys
import tempfile
import unittest

import bpy
from mathutils import Matrix, Vector


TRIANGLE = ((0, 0, 0), (1, 0, 0), (0, 1, 0))
QUAD = ((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0))


def new_mesh(name, vertices, faces=(), edges=()):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, edges, faces)
    return mesh


def quad_mesh(name, triangles=False):
    return new_mesh(name, QUAD, [(0, 1, 2), (0, 2, 3)] if triangles else [(0, 1, 2, 3)])


def geometry_node_group(name, build, has_input=False):
    """Node group whose output geometry is the socket returned by ``build(nodes, links, input)``."""
    group = bpy.data.node_groups.new(name, 'GeometryNodeTree')
    if has_input:
        group.interface.new_socket(name="Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    group.interface.new_socket(name="Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    nodes = group.nodes
    geometry = nodes.new('NodeGroupInput').outputs['Geometry'] if has_input else None
    group.links.new(build(nodes, group.links, geometry), nodes.new('NodeGroupOutput').inputs['Geometry'])
    return group


def parent_to_bone(obj, rig, bone):
    obj.parent = rig
    obj.parent_type = 'BONE'
    obj.parent_bone = bone


def skin_to(obj, rig, weights, modifier_name="Armature"):
    """Add vertex groups from ``{group: {vertex: weight}}`` and an Armature modifier using ``rig``."""
    for group_name, group_weights in weights.items():
        group = obj.vertex_groups.new(name=group_name)
        for vertex, weight in group_weights.items():
            group.add([vertex], weight, 'REPLACE')
    obj.modifiers.new(name=modifier_name, type='ARMATURE').object = rig


def key_location_x(obj, keys):
    for frame, x in keys:
        obj.location.x = x
        obj.keyframe_insert(data_path='location', index=0, frame=frame)


def sample_frames(frames, sample):
    """Map each frame to the result of ``sample()`` with the scene set to that frame."""
    result = {}
    for frame in frames:
        bpy.context.scene.frame_set(frame)
        result[frame] = sample()
    return result


def world_positions(obj):
    bpy.context.view_layer.update()
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return [evaluated.matrix_world @ vertex.co for vertex in evaluated.data.vertices]


def vertex_weights(obj):
    return [{obj.vertex_groups[g.group].name: g.weight for g in v.groups} for v in obj.data.vertices]


def principled(material):
    return next(node for node in material.node_tree.nodes if node.type == 'BSDF_PRINCIPLED')


# ASCII FBX parsing.

def count_nodes(text, kind, subtype=None):
    """Number of top-level objects of a kind, e.g. ``Geometry``, optionally of a subtype."""
    pattern = rf'(?m)^\s*{kind}: \d+,'
    if subtype:
        pattern += rf'[^\n]*"{subtype}"'
    return len(re.findall(pattern, text))


def models(text):
    """Model names mapped to their types, e.g. ``Mesh`` or ``LimbNode``."""
    return dict(re.findall(r'Model: \d+, "Model::([^"]*)", "(\w*)"', text))


def geometry_vertex_counts(text):
    """(name, vertex count) of each mesh geometry."""
    return [(name, int(n) // 3) for name, n in
            re.findall(r'Geometry: \d+, "Geometry::([^"]*)", "Mesh" \{[^{}]*Vertices: \*(\d+)', text)]


def fbx_arrays(text, name, convert=int):
    """Values of all arrays with the given property name."""
    return [[convert(value) for value in data.split(',') if value.strip()]
            for data in re.findall(rf'(?<!\w){name}: \*\d+ \{{\s*a: ([^}}]*)', text)]


def fbx_array(text, name, convert=int):
    """Values of the first array with the given property name."""
    arrays = fbx_arrays(text, name, convert)
    if not arrays:
        raise AssertionError(f"No {name} array in the exported file")
    return arrays[0]


def key_counts(text):
    return sorted(int(n) for n in re.findall(r'KeyTime: \*(\d+)', text))


class FBXExportTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.tempdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tempdir.cleanup)
        self.filepath = pathlib.Path(self.tempdir.name) / "scene.fbx"

    def add_object(self, name, data=None, collection=None, parent=None,
                   location=None, rotation=None, scale=None):
        obj = bpy.data.objects.new(name, data)
        (collection or bpy.context.scene.collection).objects.link(obj)
        obj.parent = parent
        if location is not None:
            obj.location = location
        if rotation is not None:
            obj.rotation_euler = rotation
        if scale is not None:
            obj.scale = scale
        return obj

    def mesh_object(self, name, mesh=None, **kwargs):
        if mesh is None:
            mesh = new_mesh(name + "Mesh", TRIANGLE, [(0, 1, 2)])
        return self.add_object(name, mesh, **kwargs)

    def empty(self, name, **kwargs):
        return self.add_object(name, None, **kwargs)

    def armature_object(self, name, bones, **kwargs):
        """Armature with ``(name, parent, head, tail)`` bones, optionally followed by a dict of
        edit bone settings."""
        armature = bpy.data.armatures.new(name)
        rig = self.add_object(name, armature, **kwargs)
        bpy.context.view_layer.objects.active = rig
        bpy.ops.object.mode_set(mode='EDIT')
        edit_bones = {}
        for bone_name, parent, head, tail, *settings in bones:
            bone = armature.edit_bones.new(bone_name)
            bone.head, bone.tail = head, tail
            bone.parent = edit_bones.get(parent)
            for key, value in (settings[0] if settings else {}).items():
                setattr(bone, key, value)
            edit_bones[bone_name] = bone
        bpy.ops.object.mode_set(mode='OBJECT')
        return rig

    def collection_instancer(self, name, collection, **kwargs):
        obj = self.empty(name, **kwargs)
        obj.instance_type = 'COLLECTION'
        obj.instance_collection = collection
        return obj

    def material_object(self, name):
        obj = self.mesh_object(name)
        material = bpy.data.materials.new(name + 'Material')
        obj.data.materials.append(material)
        tree = material.node_tree
        tree.nodes.clear()
        shader = tree.nodes.new('ShaderNodeBsdfPrincipled')
        output = tree.nodes.new('ShaderNodeOutputMaterial')
        tree.links.new(shader.outputs['BSDF'], output.inputs['Surface'])
        return material, shader

    def texture_image(self, name):
        image = bpy.data.images.new(name, width=2, height=2, alpha=False)
        source = pathlib.Path(self.tempdir.name) / 'source'
        source.mkdir(exist_ok=True)
        image.filepath_raw = str(source / (name + '.png'))
        image.file_format = 'PNG'
        image.save()
        return image

    def image_texture(self, material, image, *sockets):
        """Image Texture node linked to the given inputs of the material's Principled BSDF."""
        tree = material.node_tree
        node = tree.nodes.new('ShaderNodeTexImage')
        node.image = image
        shader = principled(material)
        for socket in sockets:
            tree.links.new(node.outputs['Color'], shader.inputs[socket])
        return node

    def export(self, ascii=False, filepath=None, **kwargs):
        filepath = filepath or self.filepath
        kwargs.setdefault('add_leaf_bones', False)
        # Most tests check baked scene animation; Actions mode is tested explicitly.
        kwargs.setdefault('animation_mode', 'SCENE')
        # The importer turns other units into a scale on root objects, so most tests use meters to
        # compare local values directly; units are tested explicitly.
        kwargs.setdefault('convert_scene_units', 'METERS')
        # Most tests were written for (and check values in) Y-up files, the Python exporter's
        # default axes; the default axes are tested explicitly.
        kwargs.setdefault('forward_axis', 'NEGATIVE_Z')
        kwargs.setdefault('up_axis', 'Y')
        self.assertEqual(
            bpy.ops.wm.fbx_export(filepath=str(filepath), ascii_format=ascii, **kwargs),
            {'FINISHED'},
        )
        return filepath.read_text(encoding='utf-8') if ascii else None

    def import_exported(self, filepath=None, **kwargs):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        filepath = filepath or self.filepath
        self.assertEqual(bpy.ops.wm.fbx_import(filepath=str(filepath), **kwargs), {'FINISHED'})
        bpy.context.view_layer.update()

    def assert_close(self, actual, expected, places=4, msg=None):
        """Compare numbers, vectors, matrices or (nested) sequences of them."""
        if isinstance(expected, numbers.Real):
            self.assertAlmostEqual(actual, expected, places=places, msg=msg)
            return
        self.assertEqual(len(actual), len(expected), msg)
        for actual_item, expected_item in zip(actual, expected):
            self.assert_close(actual_item, expected_item, places, msg)

    def assert_bone_parent(self, obj, rig, bone):
        self.assertEqual(obj.parent, rig)
        self.assertEqual(obj.parent_type, 'BONE')
        self.assertEqual(obj.parent_bone, bone)

    def test_linked_geometry_and_hierarchy(self):
        parent = self.empty("Parent")
        first = self.mesh_object("First", parent=parent)
        self.mesh_object("Second", first.data, parent=parent, location=(3, 0, 0))
        text = self.export(ascii=True)
        self.assertEqual(count_nodes(text, 'Geometry'), 1)
        self.assertEqual(count_nodes(text, 'Model'), 3)
        self.import_exported()
        for name in ("First", "Second"):
            self.assertEqual(bpy.data.objects[name].parent.name, "Parent")

    def test_evaluated_transforms(self):
        parent = self.empty("Parent", location=(2, -1, 4), rotation=(0.2, 0.3, math.pi / 2), scale=(2, 2, 2))
        child = self.mesh_object("Child", parent=parent, location=(1, 2, 3), rotation=(0.3, -0.2, 0.7))
        child.delta_location = (0.5, -0.2, 0.7)
        child.constraints.new('COPY_LOCATION').target = self.empty("Target", location=(7, 8, 9))
        bpy.context.view_layer.update()
        # Include parent inverse as well as evaluated constraints and delta channels
        child.matrix_parent_inverse = parent.matrix_world.inverted()
        bpy.context.view_layer.update()
        expected = {obj.name: obj.matrix_world.copy() for obj in (parent, child)}
        self.export()
        self.import_exported()
        for name, matrix in expected.items():
            self.assert_close(bpy.data.objects[name].matrix_world, matrix)

    def test_baked_object_animation(self):
        scene = bpy.context.scene
        scene.frame_start = 3
        scene.frame_end = 7
        scene.render.fps = 48
        scene.render.fps_base = 1.25

        parent = self.empty("Parent")
        child = self.mesh_object("Child", parent=parent)
        target = self.empty("Target")
        child.constraints.new('COPY_LOCATION').target = target

        for frame, angle, x, scale in ((3, 170, 1, 1), (7, 250, 4, 2)):
            parent.rotation_euler.z = math.radians(angle)
            parent.scale = (scale, scale, scale)
            target.location.x = x
            parent.keyframe_insert("rotation_euler", frame=frame)
            parent.keyframe_insert("scale", frame=frame)
            target.keyframe_insert("location", frame=frame)

        expected = sample_frames(range(scene.frame_start, scene.frame_end + 1),
                                 lambda: (parent.matrix_world.copy(), child.matrix_world.copy()))

        scene.frame_set(5, subframe=0.25)
        static_matrices = (parent.matrix_world.copy(), child.matrix_world.copy())
        self.export()
        self.assertEqual(scene.frame_current, 5)
        self.assertAlmostEqual(scene.frame_subframe, 0.25)
        static_path = self.filepath.with_stem('static')
        self.export(filepath=static_path, export_animation=False)

        self.import_exported(anim_offset=0)
        scene = bpy.context.scene
        self.assertAlmostEqual(scene.render.fps / scene.render.fps_base, 38.4, places=4)
        parent = bpy.data.objects["Parent"]
        child = bpy.data.objects["Child"]
        self.assertEqual(child.parent, parent)
        self.assertEqual(len(bpy.data.actions), 1)
        for frame, (parent_matrix, child_matrix) in expected.items():
            scene.frame_set(frame)
            self.assert_close(parent.matrix_world, parent_matrix)
            self.assert_close(child.matrix_world, child_matrix)

        self.import_exported(filepath=static_path)
        self.assertEqual(len(bpy.data.actions), 0)
        for name, matrix in zip(("Parent", "Child"), static_matrices):
            self.assert_close(bpy.data.objects[name].matrix_world, matrix)

    def test_animation_time_mode(self):
        # Standard frame rates use their FBX time mode, others are written as custom.
        for fps, fps_base, time_mode in ((24, 1, 11), (25, 1, 10), (30, 1.001, 9), (60, 1, 3), (23, 1, 14)):
            with self.subTest(fps=fps, fps_base=fps_base):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                key_location_x(self.empty("Empty"), ((1, 0), (5, 1)))
                scene = bpy.context.scene
                scene.render.fps = fps
                scene.render.fps_base = fps_base
                text = self.export(ascii=True)
                self.assertRegex(text, rf'P: "TimeMode", "enum", "", "",{time_mode}\s')
                self.export()
                self.import_exported()
                scene = bpy.context.scene
                self.assertAlmostEqual(scene.render.fps / scene.render.fps_base, fps / fps_base, places=3)

    def test_baked_animation_subframe(self):
        obj = self.empty('Animated')
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 2
        key_location_x(obj, ((1.0, 0), (1.5, 4), (2.0, 0)))

        scene.frame_set(1, subframe=0.25)
        self.export(animation_frame_step=0.5)
        self.assertEqual(scene.frame_current, 1)
        self.assertAlmostEqual(scene.frame_subframe, 0.25)

        self.import_exported(anim_offset=0)
        obj = bpy.data.objects['Animated']
        scene = bpy.context.scene
        for frame, subframe, x in ((1, 0.0, 0), (1, 0.5, 4), (2, 0.0, 0)):
            with self.subTest(frame=frame, subframe=subframe):
                scene.frame_set(frame, subframe=subframe)
                self.assertAlmostEqual(obj.location.x, x)

    def test_baked_animation_fractional_step_keeps_last_frame(self):
        obj = self.empty('Animated')
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        key_location_x(obj, ((1, 0), (5, 8)))
        # 4 / 0.1 is slightly less than 40 in single precision, which used to drop the last sample.
        self.export(animation_frame_step=0.1)
        self.import_exported(anim_offset=0)
        bpy.context.scene.frame_set(5)
        self.assertAlmostEqual(bpy.data.objects['Animated'].location.x, 8, places=4)

    def test_baked_animation_take_range(self):
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 6
        key_location_x(self.empty('Animated'), ((1, 0), (5, 4), (6, 8)))
        self.export(animation_frame_step=2)
        self.import_exported(anim_offset=0)

        # The last sample is at frame 5, but the take still ends at frame 6.
        action = bpy.data.objects['Animated'].animation_data.action
        self.assert_close(action.curve_frame_range, (1, 5))
        self.assert_close(action.frame_range, (1, 6))

    def test_baked_action_takes(self):
        mesh = self.mesh_object('Mesh')
        mesh.shape_key_add(name='Basis')
        lift = mesh.shape_key_add(name='Lift')
        lift.data[1].co.z = 2
        keys = mesh.data.shape_keys
        camera = bpy.data.cameras.new('Camera')
        self.add_object('Camera', camera)
        scene = bpy.context.scene
        other = self.empty('Other')

        shot = bpy.data.actions.new('Shot')
        move = bpy.data.actions.new('Move')
        for datablock, action in ((mesh, shot), (keys, shot), (camera, shot), (other, move)):
            slot = action.slots.new(datablock.id_type, datablock.name)
            adt = datablock.animation_data_create()
            adt.action = action
            adt.action_slot = slot
        bindings = [(datablock, datablock.animation_data.action, datablock.animation_data.action_slot)
                    for datablock in (mesh, keys, camera, other)]

        for frame, x, weight, lens in ((10, 1, 0.25, 35), (12, 5, 0.75, 70)):
            mesh.location.x = x
            lift.value = weight
            camera.lens = lens
            mesh.keyframe_insert(data_path='location', index=0, frame=frame)
            lift.keyframe_insert(data_path='value', frame=frame)
            camera.keyframe_insert(data_path='lens', frame=frame)
        key_location_x(other, ((20, 3), (22, 7)))

        # The active Action should be baked without the NLA contribution.
        track = mesh.animation_data.nla_tracks.new()
        strip = track.strips.new('Move', 10, move)
        strip.action_slot = other.animation_data.action_slot
        mesh.animation_data.action_blend_type = 'ADD'
        scene.frame_set(10)
        self.assertAlmostEqual(mesh.location.x, 4)

        scene.frame_start, scene.frame_end = 1, 5
        scene.frame_set(2, subframe=0.25)
        self.export(animation_mode='ACTIONS')
        self.assertEqual(scene.frame_current, 2)
        self.assertAlmostEqual(scene.frame_subframe, 0.25)
        self.assertTrue(mesh.animation_data.use_nla)
        for datablock, action, slot in bindings:
            self.assertEqual(datablock.animation_data.action, action)
            self.assertEqual(datablock.animation_data.action_slot, slot)

        self.import_exported(anim_offset=0)
        self.assertEqual(set(bpy.data.actions.keys()), {'Shot', 'Move'})
        mesh = bpy.data.objects['Mesh']
        keys = mesh.data.shape_keys
        camera = bpy.data.objects['Camera'].data
        other = bpy.data.objects['Other']
        shot = bpy.data.actions['Shot']
        self.assertEqual(len(shot.slots), 3)
        for datablock in (keys, camera):
            self.assertEqual(datablock.animation_data.action, shot)
        move = bpy.data.actions['Move']
        self.assertEqual(other.animation_data.action, move)
        self.assertEqual(len(move.slots), 2)
        # Takes are sorted by name and the importer assigns the first take that animates an object.
        self.assertEqual(mesh.animation_data.action, move)
        mesh.animation_data.action = shot
        mesh.animation_data.action_slot = next(
            slot for slot in shot.slots if slot.target_id_type == 'OBJECT')
        for frame, x, weight, lens, other_x in ((0, 1, 0.25, 35, 3), (2, 5, 0.75, 70, 7)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(mesh.location.x, x)
                self.assertAlmostEqual(keys.key_blocks['Lift'].value, weight)
                self.assertAlmostEqual(camera.lens, lens)
                self.assertAlmostEqual(other.location.x, other_x)

    def test_baked_nla_action_takes(self):
        stashed = self.empty('Stashed')
        stripped = self.empty('Stripped')
        clip = bpy.data.actions.new('Clip')
        for obj, start, end in ((stashed, 2, 6), (stripped, 3, 9)):
            adt = obj.animation_data_create()
            slot = clip.slots.new(obj.id_type, obj.name)
            adt.action = clip
            adt.action_slot = slot
            key_location_x(obj, ((10, start), (12, end)))
            track = adt.nla_tracks.new()
            strip = track.strips.new('Clip', 30, clip)
            strip.action_slot = slot
            strip.scale = 2.0
            adt.action = None
            if obj == stashed:
                track.name = '[Action Stash]'
                track.mute = True
                track.lock = True
            else:
                # Reusing the same binding in another strip should not create another take.
                track.strips.new('Repeat', 50, clip).action_slot = slot

        key_location_x(stashed, ((1, 20),))
        active = stashed.animation_data.action
        active.name = 'Active'
        clip_users = clip.users

        self.export(animation_mode='ACTIONS')
        self.assertEqual(stashed.animation_data.action, active)
        self.assertIsNone(stripped.animation_data.action)
        self.assertTrue(stashed.animation_data.nla_tracks[0].mute)
        self.assertEqual(clip.users, clip_users)

        self.import_exported(anim_offset=0)
        self.assertEqual(set(bpy.data.actions.keys()), {'Active', 'Clip'})
        clip = bpy.data.actions['Clip']
        self.assertEqual(len(clip.slots), 2)
        stashed = bpy.data.objects['Stashed']
        stripped = bpy.data.objects['Stripped']
        self.assertEqual(stashed.animation_data.action, bpy.data.actions['Active'])
        self.assertEqual(stripped.animation_data.action, clip)
        stashed.animation_data.action = clip
        stashed.animation_data.action_slot = clip.slots['OBStashed']
        for frame, stashed_x, stripped_x in ((0, 2, 3), (2, 6, 9)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(stashed.location.x, stashed_x)
                self.assertAlmostEqual(stripped.location.x, stripped_x)

    def test_action_takes_include_unassigned_actions(self):
        rig = self.armature_object('Rig', [('Root', None, (0, 0, 0), (0, 0, 1)),
                                           ('Head', 'Root', (0, 0, 1), (0, 0, 2))])
        mover = self.empty('Mover')
        self.empty('Static')

        def clip(obj, name, keys, bone=None):
            """Key location X into a new Action that is only kept by a fake user."""
            adt = obj.animation_data_create()
            previous = adt.action
            adt.action = None
            target = obj.pose.bones[bone] if bone else obj
            for frame, x in keys:
                target.location.x = x
                target.keyframe_insert(data_path='location', index=0, frame=frame)
            action = adt.action
            action.name = name
            action.use_fake_user = True
            adt.action = previous
            target.location.x = 0
            return action

        rig.animation_data_create().action = clip(rig, 'Active', ((1, 0), (5, 1)), bone='Root')
        rig.animation_data.action_slot = rig.animation_data.action.slots[0]
        rig.animation_data.action.use_fake_user = False
        key_location_x(mover, ((1, 0), (3, 2)))
        mover.animation_data.action.name = 'MoverAction'
        clip(rig, 'Wag', ((1, 0), (9, 2)), bone='Head')
        # Also fits the rig, but its slot is only picked for the object it was keyed on. 'Static' has
        # no animation data and is never bound.
        clip(mover, 'Slide', ((1, 0), (4, 3)))
        # Animates a bone that does not exist on any exported armature.
        missing = clip(rig, 'Missing', ((1, 0), (2, 1)), bone='Head')
        missing.layers[0].strips[0].channelbags[0].fcurves[0].data_path = 'pose.bones["Tail"].location'

        # Actions mode is the default, so use the operator without the test helper defaults.
        self.assertEqual(bpy.ops.wm.fbx_export(filepath=str(self.filepath), ascii_format=True,
                                               add_leaf_bones=False), {'FINISHED'})
        text = self.filepath.read_text(encoding='utf-8')
        self.assertEqual(rig.animation_data.action.name, 'Active')
        stacks = re.findall(r'AnimationStack: \d+, "AnimStack::([^"]*)"', text)
        self.assertEqual(stacks, ['Active', 'MoverAction', 'Slide', 'Wag'])

        self.import_exported(anim_offset=0)
        actions = bpy.data.actions
        self.assertEqual(set(actions.keys()), {'Active', 'MoverAction', 'Slide', 'Wag'})
        self.assertEqual({slot.identifier for slot in actions['Slide'].slots}, {'OBMover'})
        self.assertEqual({slot.identifier for slot in actions['Wag'].slots}, {'OBRig'})
        wag_fcurves = actions['Wag'].layers[0].strips[0].channelbags[0].fcurves
        wag_paths = {fcurve.data_path for fcurve in wag_fcurves}
        self.assertIn('pose.bones["Head"].location', wag_paths)

    def test_action_takes_partial_nla_strips(self):
        def strips(obj, ranges):
            """One NLA track per ``(name, action start, action end)`` strip of the object's Action."""
            action = obj.animation_data.action
            for name, start, end in ranges:
                strip = obj.animation_data.nla_tracks.new().strips.new(name, int(start), action)
                strip.action_frame_start, strip.action_frame_end = start, end

        # One Action cut into clips by strips: a take per clip, and no take for the whole Action,
        # even though it is also assigned directly.
        bird = self.empty('Bird')
        key_location_x(bird, ((0, 0), (2, 1), (38, 5), (40, 6)))
        bird.animation_data.action.name = 'Perch'
        strips(bird, (('FlightIdle', 0, 2), ('FlightTransition', 2, 38), ('perchIdle', 38, 40)))
        # A strip named like another take gets a suffix.
        walker = self.empty('Walker')
        key_location_x(walker, ((1, 0), (10, 3)))
        walker.animation_data.action.name = 'Walk'
        strips(walker, (('Dance', 1, 5),))
        # Strips using the whole Action do not add takes.
        dancer = self.empty('Dancer')
        key_location_x(dancer, ((1, 0), (4, 1)))
        dancer.animation_data.action.name = 'Dance'
        strips(dancer, (('DanceStrip', 1, 4),))
        dancer.animation_data.action = None

        text = self.export(ascii=True, animation_mode='ACTIONS')
        stacks = re.findall(r'AnimationStack: \d+, "AnimStack::([^"]*)"', text)
        self.assertEqual(stacks, ['Dance', 'Dance.001', 'FlightIdle', 'FlightTransition', 'perchIdle'])

        self.import_exported(anim_offset=0)
        actions = bpy.data.actions
        for name, (start, end) in {'FlightIdle': (0, 1), 'FlightTransition': (1, 5),
                                   'perchIdle': (5, 6), 'Dance.001': (0, None)}.items():
            with self.subTest(take=name):
                fcurves = actions[name].layers[0].strips[0].channelbags[0].fcurves
                fcurve = fcurves.find('location', index=0)
                first, last = fcurve.range()
                self.assertAlmostEqual(fcurve.evaluate(first), start, places=4)
                if end is not None:
                    self.assertAlmostEqual(fcurve.evaluate(last), end, places=4)
        self.assertAlmostEqual(actions['Dance.001'].frame_range[1] - actions['Dance.001'].frame_range[0], 4)
        self.assertAlmostEqual(actions['FlightTransition'].frame_range[1] -
                               actions['FlightTransition'].frame_range[0], 36)

    def test_action_takes_unassigned_actions_use_assignable_slot(self):
        def clip(name, slot_name, keys):
            """Action keying location X in a slot named ``slot_name``, kept only by a fake user."""
            action = bpy.data.actions.new(name)
            slot = action.slots.new(id_type='OBJECT', name=slot_name)
            strip = action.layers.new("Layer").strips.new(type='KEYFRAME')
            fcurve = strip.channelbags.new(slot).fcurves.new('location', index=0)
            for frame, x in keys:
                fcurve.keyframe_points.insert(frame, x)
            action.use_fake_user = True
            return action

        # Clips converted from legacy Actions share the "Legacy Slot" identifier with the Action
        # assigned to the rig, so they are picked through the rig's last used slot identifier.
        rig = self.empty('Rig')
        current = clip('Current', 'Legacy Slot', ((1, 0), (5, 1)))
        current.use_fake_user = False
        rig.animation_data_create().action = current
        rig.animation_data.action_slot = current.slots[0]
        self.assertEqual(rig.animation_data.last_slot_identifier, 'OBLegacy Slot')
        clip('Run', 'Legacy Slot', ((1, 0), (9, 2)))
        # A slot named after an object is picked for that object.
        clip('Spin', 'Prop', ((1, 0), (3, 1)))
        # Animation data without any assignment so far: transform-only clips fit it, but none of
        # their slots would be picked for it.
        prop = self.empty('Prop')
        prop.animation_data_create()
        lone = self.empty('Lone')
        lone.animation_data_create()
        clip('Elsewhere', 'Other', ((1, 0), (2, 1)))

        self.assertEqual(bpy.ops.wm.fbx_export(filepath=str(self.filepath), ascii_format=True,
                                               add_leaf_bones=False), {'FINISHED'})
        text = self.filepath.read_text(encoding='utf-8')
        stacks = re.findall(r'AnimationStack: \d+, "AnimStack::([^"]*)"', text)
        self.assertEqual(stacks, ['Current', 'Run', 'Spin'])

        self.import_exported(anim_offset=0)
        actions = bpy.data.actions
        self.assertEqual({slot.identifier for slot in actions['Run'].slots}, {'OBRig'})
        self.assertEqual({slot.identifier for slot in actions['Spin'].slots}, {'OBProp'})

    def test_action_takes_include_driven_shape_keys(self):
        # A shape key driven by a bone (e.g. a corrective shape) is animated by the armature's
        # Action, even though the shape keys have no Action of their own.
        rig = self.armature_object('Rig', [('Jaw', None, (0, 0, 0), (0, 0, 1))])
        face = self.mesh_object('Face', parent=rig)
        face.shape_key_add(name='Basis')
        face.shape_key_add(name='Open').data[1].co.z = 1
        fcurve = face.data.shape_keys.key_blocks['Open'].driver_add('value')
        driver = fcurve.driver
        driver.type = 'AVERAGE'
        variable = driver.variables.new()
        variable.type = 'TRANSFORMS'
        target = variable.targets[0]
        target.id = rig
        target.bone_target = 'Jaw'
        target.transform_type = 'LOC_X'
        target.transform_space = 'LOCAL_SPACE'
        jaw = rig.pose.bones['Jaw']
        for frame, x in ((1, 0.0), (5, 1.0)):
            jaw.location.x = x
            jaw.keyframe_insert(data_path='location', index=0, frame=frame)
        rig.animation_data.action.name = 'Talk'

        text = self.export(ascii=True, animation_mode='ACTIONS')
        self.assertIn('"AnimCurveNode::DeformPercent"', text)

        self.import_exported(anim_offset=0)
        keys = bpy.data.objects['Face'].data.shape_keys
        self.assertEqual(keys.animation_data.action.name, 'Talk')
        for frame, weight in ((0, 0.0), (2, 0.5), (4, 1.0)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(keys.key_blocks['Open'].value, weight, places=4)

    def test_action_takes_single_frame_and_zero_shapes(self):
        obj = self.mesh_object('Face')
        obj.shape_key_add(name='Basis')
        smile = obj.shape_key_add(name='Smile')
        smile.data[1].co.z = 1
        idle = obj.shape_key_add(name='Idle')
        idle.data[2].co.z = 1
        idle.value = 0.0
        # A pose: an Action with keys on a single frame.
        smile.value = 0.5
        smile.keyframe_insert(data_path='value', frame=3)
        obj.data.shape_keys.animation_data.action.name = 'Pose'

        text = self.export(ascii=True, animation_mode='ACTIONS')
        ticks_per_frame = 46186158000 // 24
        self.assertIn(f'"LocalStop", "KTime", "Time", "",{ticks_per_frame}', text)
        # Shapes that stay at zero (like their static weight) are not keyed in the take.
        self.assertIn(';AnimCurveNode::DeformPercent, SubDeformer::Smile', text)
        self.assertNotIn(';AnimCurveNode::DeformPercent, SubDeformer::Idle', text)
        self.assertNotIn('"AnimCurveNode::Idle"', text)
        # Smile on the shape channel and on the mesh property, each a two frame pose.
        self.assertEqual(key_counts(text), [2, 2])

    def test_action_takes_include_driven_bones_and_cameras(self):
        # A bone and a camera lens driven by a property that only the Control's Action animates.
        control = self.empty('Control')
        control['wag'] = 0.0
        rig = self.armature_object('Rig', [('Root', None, (0, 0, 0), (0, 0, 1)),
                                           ('Tail', 'Root', (0, 0, 1), (0, 0, 2))])
        camera = bpy.data.cameras.new('Lens')
        self.add_object('Cam', camera)

        def drive(datablock, path, index, offset, factor):
            fcurve = datablock.driver_add(path, index) if index >= 0 else datablock.driver_add(path)
            fcurve.driver.type = 'AVERAGE'
            variable = fcurve.driver.variables.new()
            variable.targets[0].id = control
            variable.targets[0].data_path = '["wag"]'
            fcurve.modifiers.new('GENERATOR').coefficients = (offset, factor)

        rig.pose.bones['Tail'].rotation_mode = 'XYZ'
        drive(rig.pose.bones['Tail'], 'rotation_euler', 2, 0.0, 1.0)
        drive(camera, 'lens', -1, 20.0, 30.0)
        for frame, wag in ((1, 0.0), (3, 1.0)):
            control['wag'] = wag
            control.keyframe_insert(data_path='["wag"]', frame=frame)
        control.animation_data.action.name = 'Wag'
        bpy.context.scene.frame_set(1)

        text = self.export(ascii=True, animation_mode='ACTIONS')
        self.assertEqual(re.findall(r'AnimationStack: \d+, "AnimStack::([^"]*)"', text), ['Wag'])
        self.assertIn(';AnimCurveNode::R, Model::Tail', text)
        self.assertIn(';AnimCurveNode::FocalLength, NodeAttribute::Lens', text)

        self.import_exported(anim_offset=0)
        lens = bpy.data.objects['Cam'].data
        tail = bpy.data.objects['Rig'].pose.bones['Tail']
        rest = tail.bone.matrix_local
        for frame, focal, angle in ((0, 20.0, 0.0), (2, 50.0, 1.0)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(lens.lens, focal, places=3)
                rotation = rest.to_3x3().inverted() @ tail.matrix.to_3x3()
                self.assertAlmostEqual(rotation.to_quaternion().angle, angle, places=3)

    def test_action_takes_keep_action_time(self):
        obj = self.empty('Animated')
        key_location_x(obj, ((10, 1), (12, 5)))
        obj.animation_data.action.name = 'Clip'
        self.export(animation_mode='ACTIONS', animation_slide_to_zero=False)
        self.import_exported(anim_offset=0)
        obj = bpy.data.objects['Animated']
        self.assertEqual(obj.animation_data.action.name, 'Clip')
        for frame, x in ((10, 1), (12, 5)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(obj.location.x, x)

    def test_action_takes_isolate_other_actions(self):
        lead = self.empty('Lead')
        follow = self.empty('Follow')
        follow.constraints.new('COPY_LOCATION').target = lead
        for frame, x, angle in ((1, 0, 0), (2, 3, 45), (3, 6, 90)):
            lead.location.x = x
            lead.keyframe_insert(data_path='location', index=0, frame=frame)
            follow.rotation_euler.z = math.radians(angle)
            follow.keyframe_insert(data_path='rotation_euler', index=2, frame=frame)
        lead.animation_data.action.name = 'LeadAction'
        follow.animation_data.action.name = 'FollowAction'
        bpy.context.scene.frame_set(3)

        text = self.export(ascii=True, animation_mode='ACTIONS')
        self.assertEqual(lead.animation_data.action.name, 'LeadAction')
        self.assertEqual(follow.animation_data.action.name, 'FollowAction')
        # Constant channels are kept, but only keyed at the take start and end. The changing
        # properties (Lead translation, Follow rotation) are linear, so they need no middle key.
        # The Lead take also moves Follow through its constraint, so it has its translation.
        self.assertEqual(key_counts(text), [2] * 21)

        self.import_exported(anim_offset=0)
        follow = bpy.data.objects['Follow']
        action = follow.animation_data.action
        self.assertEqual(action.name, 'FollowAction')
        # The take of Follow sees Lead frozen at its static pose, like importers show it.
        for frame, angle in ((0, 0), (1, 45), (2, 90)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(follow.matrix_world.translation.x, 6, places=4)
                self.assertAlmostEqual(follow.rotation_euler.z, math.radians(angle), places=4)
        lead_action = bpy.data.actions['LeadAction']
        self.assertEqual({slot.identifier for slot in lead_action.slots}, {'OBLead', 'OBFollow'})
        follow.animation_data.action = lead_action
        follow.animation_data.action_slot = lead_action.slots['OBFollow']
        for frame, x in ((0, 0), (1, 3), (2, 6)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(follow.matrix_world.translation.x, x, places=4)

    def test_action_takes_start_from_static_pose(self):
        obj = self.empty('Blink')
        key_location_x(obj, ((1, 0), (3, 6)))
        first = obj.animation_data.action
        first.name = 'First'
        # A hidden object is not sampled, so it should keep the static pose in that take.
        second = bpy.data.actions.new('Second')
        obj.animation_data.action = second
        obj.hide_viewport = True
        obj.keyframe_insert(data_path='hide_viewport', frame=1)
        obj.keyframe_insert(data_path='hide_viewport', frame=3)
        track = obj.animation_data.nla_tracks.new()
        track.strips.new('Second', 1, second).action_slot = obj.animation_data.action_slot
        track.mute = True
        obj.animation_data.action = first
        obj.hide_viewport = False
        bpy.context.scene.frame_set(2)
        self.assertAlmostEqual(obj.location.x, 3)

        text = self.export(ascii=True, animation_mode='ACTIONS', visible_objects_only=True)
        self.assertEqual(count_nodes(text, 'AnimationStack'), 2)
        self.import_exported(anim_offset=0)
        obj = bpy.data.objects['Blink']
        second = bpy.data.actions['Second']
        obj.animation_data.action = second
        obj.animation_data.action_slot = second.slots[0]
        for frame in (0, 2):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(obj.location.x, 3)

    def test_action_mode_driver_without_actions(self):
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 3, 5
        obj = self.empty('Driven')
        obj.driver_add('location', 0).driver.expression = 'frame * 2'
        scene.frame_set(4)
        self.export(animation_mode='ACTIONS')
        self.assertEqual(scene.frame_current, 4)
        self.import_exported(anim_offset=0)
        for frame in (3, 4, 5):
            bpy.context.scene.frame_set(frame)
            self.assertAlmostEqual(bpy.data.objects['Driven'].location.x, frame * 2)

    def test_animation_far_from_origin(self):
        bpy.context.scene.frame_end = 3
        obj = self.empty('Distant')
        key_location_x(obj, ((1, 10000), (2, 10000.0625), (3, 10000)))
        self.export()
        self.import_exported(anim_offset=0)
        bpy.context.scene.frame_set(2)
        self.assertAlmostEqual(bpy.data.objects['Distant'].location.x, 10000.0625)

    def test_animation_linear_key_reduction(self):
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 13
        obj = self.empty('Animated')
        # Location: hold, linear ramp, hold. Only the segment ends need keys.
        key_location_x(obj, ((1, 0), (5, 0), (9, 4), (13, 4)))
        anim = obj.animation_data
        channelbag = anim.action.layers[0].strips[0].channelbag(anim.action_slot)
        for key in channelbag.fcurves.find('location', index=0).keyframe_points:
            key.interpolation = 'LINEAR'
        # Rotation: a Bezier ease. Only its middle sample is linearly redundant, since the ease is
        # symmetric around it.
        for frame, angle in ((1, 0), (13, 90)):
            obj.rotation_euler.z = math.radians(angle)
            obj.keyframe_insert(data_path='rotation_euler', index=2, frame=frame)

        expected = sample_frames(range(scene.frame_start, scene.frame_end + 1),
                                 lambda: obj.matrix_world.copy())
        text = self.export(ascii=True)
        self.assertEqual(key_counts(text), [4] * 3 + [12] * 3)

        self.import_exported(anim_offset=0)
        obj = bpy.data.objects['Animated']
        for frame, matrix in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(obj.matrix_world, matrix)

    def test_disabled_animation_writes_no_takes(self):
        obj = self.empty('Animated')
        obj.keyframe_insert(data_path='location', frame=1)
        for mode in ('SCENE', 'ACTIONS'):
            with self.subTest(mode=mode):
                text = self.export(ascii=True, export_animation=False, animation_mode=mode)
                self.assertNotIn('AnimationStack:', text)
                self.assertNotIn('Take:', text)

    def test_selected_child_keeps_transform_only_parent(self):
        parent = self.mesh_object("Parent")
        child = self.mesh_object("Child", parent=parent)
        self.mesh_object("Unselected")
        child.select_set(True)
        text = self.export(ascii=True, selected_objects_only=True)
        self.assertEqual(count_nodes(text, 'Geometry'), 1)
        self.import_exported()
        self.assertEqual(set(bpy.data.objects.keys()), {"Parent", "Child"})
        self.assertEqual(bpy.data.objects["Parent"].type, 'EMPTY')
        self.assertEqual(bpy.data.objects["Child"].parent.name, "Parent")

    def test_static_armature_with_bone_parent(self):
        rig = self.armature_object("Rig", (("Root", None, (0, 0, 1), (0, 2, 1), {'roll': 0.2}),
                                           ("Tip", "Root", (0, 2, 1), (1, 3, 2), {'roll': -0.4})),
                                   location=(2, -1, 4), rotation=(0.2, 0.3, -0.4), scale=(1.5, 1.5, 1.5))
        child = self.empty("Attachment", location=(1, -0.5, 0.25), rotation=(0.1, -0.2, 0.3))
        parent_to_bone(child, rig, "Tip")
        bpy.context.view_layer.update()
        expected_rig = rig.matrix_world.copy()
        expected_child = child.matrix_world.copy()
        expected_bones = {bone.name: bone.matrix_local.copy() for bone in rig.data.bones}

        self.export()
        self.import_exported()

        rig = bpy.data.objects["Rig"]
        child = bpy.data.objects["Attachment"]
        self.assertEqual(rig.type, 'ARMATURE')
        self.assert_close(rig.matrix_world, expected_rig)
        self.assertEqual(set(rig.data.bones.keys()), expected_bones.keys())
        self.assertIsNone(rig.data.bones["Root"].parent)
        self.assertEqual(rig.data.bones["Tip"].parent.name, "Root")
        for name, matrix in expected_bones.items():
            self.assert_close(rig.data.bones[name].matrix_local, matrix)
        self.assert_bone_parent(child, rig, "Tip")
        self.assert_close(child.matrix_world, expected_child)

    def test_bone_parent_head_tail_factor(self):
        # Children can be placed between the head and the tail of their parent bone.
        rig = self.armature_object("Rig", (("Bone", None, (0, 0, 0), (0, 0, 1)),))
        for factor in (0.0, 0.5):
            child = self.empty("Child%g" % factor)
            parent_to_bone(child, rig, "Bone")
            child.matrix_parent_inverse.identity()
            child.parent_bone_head_tail_factor = factor
        bpy.context.view_layer.update()
        expected = {obj.name: obj.matrix_world.translation.copy()
                    for obj in bpy.data.objects if obj.parent}
        self.assert_close(expected["Child0"], (0, 0, 0))
        self.assert_close(expected["Child0.5"], (0, 0, 0.5))
        text = self.export(ascii=True)
        # At the head, the local transform relative to the bone node is identity.
        self.assertNotRegex(text, r'"Model::Child0", "Null" \{[^}]*Lcl Translation')
        self.assertRegex(text, r'"Model::Child0.5", "Null" \{[^}]*Lcl Translation')
        self.import_exported()
        for name, location in expected.items():
            self.assert_close(bpy.data.objects[name].matrix_world.translation, location, msg=name)

    def test_static_mesh_skinning(self):
        rig = self.armature_object("Rig", (("Root", None, (0, 0, 0), (0, 1, 0)),
                                           ("Tip", "Root", (0, 1, 0), (0, 2, 0))),
                                   location=(2, -1, 4), rotation=(0, 0, 0.3))
        obj = self.mesh_object("Skin", parent=rig, location=(0.2, 0.5, 0), rotation=(0, 0, -0.4))
        obj.modifiers.new(name="Array", type='ARRAY').count = 2
        skin_to(obj, rig, {"Root": {0: 1.0, 2: 0.25}, "Tip": {1: 1.0, 2: 0.75}})
        attachment = self.empty("Attachment", location=(0.3, 0.2, 0.1))
        parent_to_bone(attachment, rig, "Tip")

        rest_positions = world_positions(obj)
        rest_attachment = attachment.matrix_world.copy()
        rest_bones = {bone.name: bone.matrix_local.copy() for bone in rig.data.bones}
        rig.pose.bones["Root"].location.x = 0.5
        rig.pose.bones["Tip"].rotation_mode = 'XYZ'
        rig.pose.bones["Tip"].rotation_euler.z = math.pi / 3
        posed_positions = world_positions(obj)
        posed_attachment = attachment.matrix_world.copy()
        posed_bones = {bone.name: bone.matrix.copy() for bone in rig.pose.bones}
        self.assertGreater((posed_positions[2] - rest_positions[2]).length, 0.1)
        self.export()
        self.assertEqual(rig.data.pose_position, 'POSE')
        self.import_exported()

        rig = bpy.data.objects["Rig"]
        obj = bpy.data.objects["Skin"]
        attachment = bpy.data.objects["Attachment"]
        self.assertEqual(len(obj.modifiers), 1)
        self.assertEqual(obj.modifiers[0].type, 'ARMATURE')
        self.assertEqual(obj.modifiers[0].object, rig)
        self.assertEqual(vertex_weights(obj), [{"Root": 1.0}, {"Tip": 1.0}, {"Root": 0.25, "Tip": 0.75}] * 2)
        self.assert_bone_parent(attachment, rig, "Tip")
        self.assert_close(world_positions(obj), posed_positions)
        self.assert_close(attachment.matrix_world, posed_attachment)
        for bone in rig.pose.bones:
            self.assert_close(bone.bone.matrix_local, rest_bones[bone.name])
            self.assert_close(bone.matrix, posed_bones[bone.name])
            bone.matrix_basis = Matrix.Identity(4)
        self.assert_close(world_positions(obj), rest_positions)
        self.assert_close(attachment.matrix_world, rest_attachment)

    def test_disabled_armature_modifier(self):
        rig = self.armature_object('Rig', [('Bone', None, (0, 0, 0), (0, 1, 0))])
        rig.pose.bones['Bone'].location.x = 2
        for mode in ('VIEWPORT', 'RENDER'):
            obj = self.mesh_object(mode)
            skin_to(obj, rig, {'Bone': {0: 1.0}})
            obj.modifiers[0].show_viewport = mode == 'VIEWPORT'
            obj.modifiers[0].show_render = mode == 'RENDER'
        for mode in ('VIEWPORT', 'RENDER'):
            self.export(filepath=self.filepath.with_stem(mode), evaluation_mode=mode)
        for mode in ('VIEWPORT', 'RENDER'):
            self.import_exported(filepath=self.filepath.with_stem(mode))
            for name in ('VIEWPORT', 'RENDER'):
                obj = bpy.data.objects[name]
                self.assertEqual(len(obj.modifiers), int(name == mode))
                self.assertAlmostEqual(world_positions(obj)[0].x, 2 if name == mode else 0)

    def test_armature_modifier_mask(self):
        rig = self.armature_object('Rig', [('Bone', None, (0, 0, 0), (0, 1, 0))])
        rig.pose.bones['Bone'].location.x = 2
        for name, invert in (('Masked', False), ('Inverted', True)):
            obj = self.mesh_object(name)
            skin_to(obj, rig, {'Bone': {0: 1.0, 1: 0.5, 2: 1.0}, 'Mask': {1: 0.25, 2: 1.0}})
            obj.modifiers[0].vertex_group = 'Mask'
            obj.modifiers[0].invert_vertex_group = invert
        self.export()
        self.import_exported()

        self.assertEqual(list(bpy.data.objects['Rig'].data.bones.keys()), ['Bone'])
        # Fractional masks keep the original bone weights in either direction.
        masked = bpy.data.objects['Masked']
        inverted = bpy.data.objects['Inverted']
        self.assertEqual(vertex_weights(masked), [{}, {'Bone': 0.5}, {'Bone': 1.0}])
        self.assertEqual(vertex_weights(inverted), [{'Bone': 1.0}, {'Bone': 0.5}, {}])
        self.assert_close([v.x for v in world_positions(masked)], [0, 3, 2])
        self.assert_close([v.x for v in world_positions(inverted)], [2, 3, 0])

    def skeleton_with_pose(self):
        """Armature with a bent rest pose, an animated bone, and a posed bone without animation."""
        rig = self.armature_object('Rig', [('Root', None, (0, 0, 0), (0, 0, 1)),
                                           ('Spine', 'Root', (0, 0, 1), (0, 0, 2)),
                                           ('Arm', 'Spine', (0, 0, 2), (1, 0, 2)),
                                           ('Hand', 'Arm', (1, 0, 2), (2, 0, 2))])
        spine = rig.pose.bones['Spine']
        spine.rotation_mode = 'XYZ'
        for frame, angle in ((1, 0), (9, 40)):
            spine.rotation_euler.x = math.radians(angle)
            spine.keyframe_insert(data_path='rotation_euler', index=0, frame=frame)
        hand = rig.pose.bones['Hand']
        hand.rotation_mode = 'XYZ'
        hand.rotation_euler.z = math.radians(30)
        bpy.context.scene.frame_start, bpy.context.scene.frame_end = 1, 9
        bpy.context.scene.frame_set(5)
        return rig

    def assert_rig_rest_pose(self):
        """The imported rig's rest pose matches the one built by ``skeleton_with_pose``."""
        rig = bpy.data.objects['Rig']
        for name, head, tail in (('Spine', (0, 0, 1), (0, 0, 2)), ('Arm', (0, 0, 2), (1, 0, 2)),
                                 ('Hand', (1, 0, 2), (2, 0, 2))):
            with self.subTest(bone=name):
                bone = rig.data.bones[name]
                self.assert_close(rig.matrix_world @ bone.head_local, head)
                self.assert_close(rig.matrix_world @ bone.tail_local, tail)

    def test_skeleton_only_rest_pose(self):
        self.skeleton_with_pose()
        posed_tails = sample_frames((1, 5, 9), lambda: {
            name: tuple(bpy.data.objects['Rig'].matrix_world @ bpy.data.objects['Rig'].pose.bones[name].tail)
            for name in ('Spine', 'Hand')})
        text = self.export(ascii=True)
        # Without skin clusters, the rest pose is written as a bind pose, and as the static bone
        # transforms that other importers (e.g. Godot) use as rest.
        self.assertEqual(len(re.findall(r'Pose: \d+, "Pose::Rig", "BindPose"', text)), 1)
        self.assertIn('NbPoseNodes: 5', text)

        self.import_exported(use_anim=False)
        self.assert_rig_rest_pose()
        rig = bpy.data.objects['Rig']
        for bone in rig.pose.bones:
            with self.subTest(static=bone.name):
                self.assert_close(bone.matrix_basis, Matrix.Identity(4))

        # The pose, including the posed bone without animation, is carried by the take.
        self.import_exported(anim_offset=0)
        self.assert_rig_rest_pose()
        rig = bpy.data.objects['Rig']
        for frame, tails in posed_tails.items():
            bpy.context.scene.frame_set(frame)
            for name, tail in tails.items():
                with self.subTest(frame=frame, bone=name):
                    self.assert_close(rig.matrix_world @ rig.pose.bones[name].tail, tail)

    def test_skeleton_only_pose_without_animation(self):
        self.skeleton_with_pose()
        hand_tail = tuple(bpy.data.objects['Rig'].pose.bones['Hand'].tail)
        # Static transforms keep the pose when there is no take; the bind pose has the rest pose.
        for kwargs in ({'export_animation': False}, {'export_animation': True, 'animation_mode': 'ACTIONS'}):
            if kwargs['export_animation']:
                bpy.data.objects['Rig'].animation_data_clear()
                bpy.context.view_layer.update()
                hand_tail = tuple(bpy.data.objects['Rig'].pose.bones['Hand'].tail)
            with self.subTest(**kwargs):
                text = self.export(ascii=True, **kwargs)
                self.assertNotIn('AnimationStack:', text)
                self.assertEqual(len(re.findall(r'"Pose::Rig", "BindPose"', text)), 1)
                self.import_exported()
                self.assert_rig_rest_pose()
                rig = bpy.data.objects['Rig']
                self.assert_close(rig.matrix_world @ rig.pose.bones['Hand'].tail, hand_tail)
                bpy.ops.wm.read_factory_settings(use_empty=True)
                self.skeleton_with_pose()

    def test_rest_position_armature_animation(self):
        # Rest Position is a display setting: takes still contain the animation.
        for mode in ('SCENE', 'ACTIONS'):
            with self.subTest(mode=mode):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                rig = self.skeleton_with_pose()
                spine_tails = sample_frames((1, 9), lambda: tuple(
                    rig.matrix_world @ rig.pose.bones['Spine'].tail))
                rig.data.pose_position = 'REST'
                self.export(animation_mode=mode)
                self.assertEqual(rig.data.pose_position, 'REST')
                bpy.context.view_layer.update()
                self.assert_close(rig.pose.bones['Spine'].tail, (0, 0, 2))

                self.import_exported(anim_offset=0 if mode == 'SCENE' else 1)
                self.assert_rig_rest_pose()
                rig = bpy.data.objects['Rig']
                for frame, tail in spine_tails.items():
                    bpy.context.scene.frame_set(frame)
                    self.assert_close(rig.matrix_world @ rig.pose.bones['Spine'].tail, tail)

    def test_bone_rest_matrices_are_orthonormal(self):
        import numpy as np
        # Blender computes a slightly skewed rest matrix for this bone direction and roll.
        rig = self.armature_object('Rig', [('Bone', None, (0, 0, 0), (0.006065, -0.286362, 0.056788),
                                            {'roll': -2.994932})])
        rest = np.array(rig.data.bones['Bone'].matrix_local.to_3x3())
        self.assertGreater(np.max(np.abs(np.linalg.svd(rest, compute_uv=False) - 1)), 1e-6)
        body = self.mesh_object('Body', quad_mesh('BodyMesh'), parent=rig)
        skin_to(body, rig, {'Bone': {0: 1.0, 1: 1.0, 2: 1.0, 3: 1.0}})
        text = self.export(ascii=True)
        # Some importers reject skewed bind poses (#163711).
        matrices = re.findall(r'(?:TransformLink|Matrix): \*16 \{\s*a: ([^}]*)\}', text)
        self.assertGreaterEqual(len(matrices), 3)
        for values in matrices:
            matrix = np.array([float(x) for x in values.split(',')]).reshape(4, 4)[:3, :3]
            singular = np.linalg.svd(matrix, compute_uv=False)
            self.assertLess(np.max(np.abs(singular / singular.mean() - 1)), 1e-6)

    def test_skinned_armature_has_single_bind_pose(self):
        rig = self.skeleton_with_pose()
        body = self.mesh_object('Body', quad_mesh('BodyMesh'), parent=rig)
        skin_to(body, rig, {'Spine': {0: 1.0, 1: 1.0, 2: 1.0, 3: 1.0}})
        text = self.export(ascii=True)
        # The skin's bind pose carries the rest pose; the bones keep their current pose as static
        # transforms.
        self.assertEqual(len(re.findall(r'"BindPose" \{', text)), 1)
        self.assertNotIn('"Pose::Rig", "BindPose"', text)

    def test_baked_bone_animation(self):
        scene = bpy.context.scene
        scene.frame_end = 4
        rig = self.armature_object("Rig", (("Root", None, (0, 0, 0), (0, 1, 0)),
                                           ("Tip", "Root", (0, 1, 0), (0, 2, 0))),
                                   location=(2, -1, 4), rotation=(0, 0, 0.3))
        mesh = self.mesh_object("Skin", parent=rig)
        skin_to(mesh, rig, {"Root": {0: 1}, "Tip": {1: 1, 2: 1}})
        attachment = self.mesh_object("Attachment", location=(0.25, -0.5, 0.1))
        parent_to_bone(attachment, rig, "Tip")

        root = rig.pose.bones["Root"]
        tip = rig.pose.bones["Tip"]
        tip.rotation_mode = 'XYZ'
        for frame, offset, angle in ((1, 0.0, 0.0), (4, 0.75, math.pi / 3)):
            root.location.x = offset
            tip.rotation_euler.z = angle
            attachment.location.y = -0.5 + offset
            attachment.rotation_euler.x = angle * 0.5
            root.keyframe_insert("location", frame=frame)
            tip.keyframe_insert("rotation_euler", frame=frame)
            attachment.keyframe_insert("location", frame=frame)
            attachment.keyframe_insert("rotation_euler", frame=frame)

        expected = sample_frames(range(1, 5), lambda: (world_positions(mesh), attachment.matrix_world.copy()))
        scene.frame_set(2)
        self.export()
        self.import_exported(anim_offset=0)

        rig = bpy.data.objects["Rig"]
        mesh = bpy.data.objects["Skin"]
        attachment = bpy.data.objects["Attachment"]
        self.assertEqual(mesh.modifiers[0].object, rig)
        self.assert_bone_parent(attachment, rig, "Tip")
        for frame, (positions, matrix) in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(attachment.matrix_world, matrix)
                self.assert_close(world_positions(mesh), positions)

    def test_bone_inherit_scale_none(self):
        bpy.context.scene.frame_end = 3
        rig = self.armature_object('Rig', [('Parent', None, (0, 0, 0), (0, 1, 0)),
                                           ('Child', 'Parent', (0, 1, 0), (1, 2, 0))])
        rig.data.bones['Child'].inherit_scale = 'NONE'
        mesh = self.mesh_object('Skin', parent=rig)
        skin_to(mesh, rig, {'Parent': {0: 1}, 'Child': {1: 1, 2: 1}})
        parent = rig.pose.bones['Parent']
        for frame, scale in ((1, (1, 1, 1)), (3, (0.5, 2, 1.5))):
            parent.scale = scale
            parent.keyframe_insert('scale', frame=frame)

        expected = sample_frames(range(1, 4), lambda: world_positions(mesh))
        self.export()
        self.import_exported(anim_offset=0)
        child = bpy.data.objects['Rig'].data.bones['Child']
        self.assertEqual(child.parent.name, 'Parent')
        self.assertEqual(child.inherit_scale, 'NONE')
        for frame, positions in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(world_positions(bpy.data.objects['Skin']), positions)

    def build_transform_scene(self):
        bpy.context.scene.frame_end = 3
        parent = self.empty("Parent", rotation=(0.3, 0.2, 0.1))
        child = self.mesh_object("Child", parent=parent, location=(0, 1, 0), rotation=(0.5, 0, 0.2))
        child.shape_key_add(name="Basis")
        child.shape_key_add(name="Up").data[1].co.z += 1
        child.data.shape_keys.key_blocks["Up"].value = 0.5

        rig = self.armature_object("Rig", (("Root", None, (0, 0, 0), (0, 1, 0)),
                                           ("Tip", "Root", (0, 1, 0), (0.5, 2, 0))),
                                   location=(-2, 0, 1), rotation=(0, 0, 0.4))
        skin_to(self.mesh_object("Skin", parent=rig), rig, {"Root": {0: 1}, "Tip": {1: 1, 2: 1}})
        parent_to_bone(self.mesh_object("Attachment", location=(0.25, -0.5, 0.1)), rig, "Tip")

        self.add_object("Camera", bpy.data.cameras.new("Camera"), location=(3, -4, 2), rotation=(1.1, 0.1, 0.6))
        self.add_object("Light", bpy.data.lights.new("Light", 'SPOT'), parent=parent,
                        location=(1, 0, 2), rotation=(0.4, 0.3, 0))

        tip_pose = rig.pose.bones["Tip"]
        tip_pose.rotation_mode = 'XYZ'
        for frame, x, angle in ((1, 1, 0.0), (3, 4, 0.8)):
            parent.location.x = x
            tip_pose.rotation_euler.x = angle
            parent.keyframe_insert("location", frame=frame)
            tip_pose.keyframe_insert("rotation_euler", frame=frame)

    def transform_scene_state(self):
        def world_axes(name):
            matrix = bpy.data.objects[name].matrix_world
            return (matrix.translation.copy(),
                    (matrix.to_3x3() @ Vector((0, 0, -1))).normalized(),
                    (matrix.to_3x3() @ Vector((0, 1, 0))).normalized())

        return sample_frames((1, 2, 3), lambda: {
            "positions": {name: world_positions(bpy.data.objects[name]) for name in ("Child", "Skin", "Attachment")},
            "axes": {name: world_axes(name) for name in ("Camera", "Light")},
        })

    def test_axis_conversion_and_scale(self):
        for bake, scale, forward, up in ((True, 2.0, 'NEGATIVE_Z', 'Y'),
                                         (False, 2.0, 'X', 'NEGATIVE_Y'),
                                         (True, 0.5, 'X', 'Z'),
                                         (True, 1.0, 'Y', 'Z')):
            with self.subTest(bake_axis_conversion=bake, scale=scale, forward=forward, up=up):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                self.build_transform_scene()
                expected = self.transform_scene_state()
                clip_end = bpy.data.cameras["Camera"].clip_end
                bpy.context.scene.frame_set(2)
                self.export(bake_axis_conversion=bake, global_scale=scale,
                            forward_axis=forward, up_axis=up)
                self.import_exported(anim_offset=0)
                self.assertAlmostEqual(bpy.data.cameras["Camera"].clip_end, clip_end * scale, places=3)
                actual = self.transform_scene_state()
                for frame, state in expected.items():
                    for name, positions in state["positions"].items():
                        self.assert_close(actual[frame]["positions"][name], [p * scale for p in positions],
                                          msg=f"{name} at frame {frame}")
                    for name, (location, direction, up_dir) in state["axes"].items():
                        msg = f"{name} at frame {frame}"
                        actual_location, actual_direction, actual_up = actual[frame]["axes"][name]
                        self.assert_close(actual_location, location * scale, msg=msg)
                        self.assert_close(actual_direction, direction, msg=msg)
                        if name == "Camera":
                            self.assert_close(actual_up, up_dir, msg=msg)

    def test_scene_units(self):
        def model_vector(text, name, prop):
            block = re.search(r'Model: \d+, "Model::' + name + r'".*?\n\t}', text, re.S).group(0)
            match = re.search(r'"' + prop + r'", "' + prop + r'", "", "A\+?",([^\n]+)', block)
            return Vector([float(v) for v in match.group(1).split(',')]) if match else None

        for units, meters_per_unit, bake, scale_length in (('CENTIMETERS', 0.01, False, 1.0),
                                                           ('CENTIMETERS', 0.01, True, 1.0),
                                                           ('INCHES', 0.0254, False, 1.0),
                                                           ('METERS', 1.0, False, 0.25)):
            with self.subTest(units=units, bake_axis_conversion=bake, scale_length=scale_length):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                bpy.context.scene.unit_settings.scale_length = scale_length
                self.build_transform_scene()
                expected = self.transform_scene_state()
                clip_end = bpy.data.cameras["Camera"].clip_end
                bpy.context.scene.frame_set(2)
                text = self.export(ascii=True, convert_scene_units=units, bake_axis_conversion=bake)

                # Lengths are converted into the file unit, and the conversion is baked into the
                # data: root nodes do not get a scale for it.
                factor = scale_length / meters_per_unit
                unit_scale = float(re.search(r'"UnitScaleFactor", "double", "Number", "",([^\n]+)', text).group(1))
                self.assertAlmostEqual(unit_scale, 100 * meters_per_unit, places=6)
                for name in ("Parent", "Rig", "Camera"):
                    scaling = model_vector(text, name, "Lcl Scaling")
                    if scaling is not None:
                        self.assert_close(scaling, (1, 1, 1), msg=name)
                self.assertAlmostEqual(model_vector(text, "Rig", "Lcl Translation").length,
                                       Vector((-2, 0, 1)).length * factor, places=3)
                self.assertAlmostEqual(model_vector(text, "Tip", "Lcl Translation").length, factor, places=3)
                far_plane = float(re.search(r'"FarPlane", "double", "Number", "",([^\n]+)', text).group(1))
                self.assertAlmostEqual(far_plane / (clip_end * factor), 1.0, places=5)

                self.import_exported(anim_offset=0)
                self.assertAlmostEqual(bpy.data.cameras["Camera"].clip_end, clip_end * scale_length, places=3)
                actual = self.transform_scene_state()
                for frame, state in expected.items():
                    for name, positions in state["positions"].items():
                        self.assert_close(actual[frame]["positions"][name],
                                          [p * scale_length for p in positions], msg=f"{name} at frame {frame}")
                    for name, (location, direction, _up) in state["axes"].items():
                        actual_location, actual_direction, _actual_up = actual[frame]["axes"][name]
                        self.assert_close(actual_location, location * scale_length, msg=f"{name} at frame {frame}")
                        self.assert_close(actual_direction, direction, msg=f"{name} at frame {frame}")

    def test_axis_conversion_header_and_roots(self):
        def model_rotation(text, name):
            block = re.search(r'Model: \d+, "Model::' + name + r'".*?\n\t}', text, re.S).group(0)
            match = re.search(r'"Lcl Rotation", "Lcl Rotation", "", "A\+?",([^\n]+)', block)
            return [float(v) for v in match.group(1).split(',')] if match else [0, 0, 0]

        def header_axes(text):
            return {name: int(re.search(r'"' + name + r'", "int", "Integer", "",(-?\d+)', text).group(1))
                    for name in ("UpAxis", "UpAxisSign", "FrontAxis", "FrontAxisSign",
                                 "CoordAxis", "CoordAxisSign")}

        self.empty("Root", rotation=(0, 0, math.radians(30)))
        # Same values as the Python exporter's RIGHT_HAND_AXES table.
        text = self.export(ascii=True)
        self.assertEqual(header_axes(text), {"UpAxis": 1, "UpAxisSign": 1, "FrontAxis": 2,
                                             "FrontAxisSign": 1, "CoordAxis": 0, "CoordAxisSign": 1})
        self.assert_close(model_rotation(text, "Root"), (-90, 30, 0))
        # Blender's axes are the default: no conversion, so roots keep their own rotation.
        props = bpy.ops.wm.fbx_export.get_rna_type().properties
        self.assertEqual((props['forward_axis'].default, props['up_axis'].default), ('Y', 'Z'))
        text = self.export(ascii=True, forward_axis='Y', up_axis='Z')
        self.assertEqual(header_axes(text), {"UpAxis": 2, "UpAxisSign": 1, "FrontAxis": 1,
                                             "FrontAxisSign": -1, "CoordAxis": 0, "CoordAxisSign": 1})
        self.assert_close(model_rotation(text, "Root"), (0, 0, 30))
        # Baked: rotation around Blender's up axis becomes rotation around the FBX up axis.
        text = self.export(ascii=True, bake_axis_conversion=True)
        self.assert_close(model_rotation(text, "Root"), (0, 30, 0))

    def test_attributeless_nodes_are_null_models(self):
        # Python's FBX importer only uses "Null" or "Root" models as armature objects.
        self.armature_object("Rig", (("Bone", None, (0, 0, 0), (0, 1, 0)),))
        self.empty("Empty")
        text = self.export(ascii=True)
        self.assertEqual(models(text), {"Rig": "Null", "Empty": "Null", "Bone": "LimbNode"})

    def test_leaf_bones_deform_only_and_bone_properties(self):
        # Root (no deform) -> Arm (deform) -> Hand (deform), Root -> Control (no deform).
        rig = self.armature_object("Rig", (
            ("Root", None, (0, 0, 0), (0, 1, 0), {'use_deform': False}),
            ("Arm", "Root", (0, 1, 0), (0, 3, 0), {'use_deform': True}),
            ("Hand", "Arm", (0, 3, 0), (0, 3.5, 0), {'use_deform': True}),
            ("Control", "Root", (1, 0, 0), (1, 0, 2), {'use_deform': False})))
        rig.pose.bones["Arm"]["weight"] = 2.5
        rig.pose.bones["Arm"]["tag"] = "left"

        for deform_only, leaves, expected in (
                (False, False, {"Root", "Arm", "Hand", "Control"}),
                (False, True, {"Root", "Arm", "Hand", "Control", "Hand_end", "Control_end"}),
                (True, False, {"Root", "Arm", "Hand"}),
                (True, True, {"Root", "Arm", "Hand", "Hand_end"})):
            with self.subTest(only_deform_bones=deform_only, add_leaf_bones=leaves):
                text = self.export(ascii=True, only_deform_bones=deform_only, add_leaf_bones=leaves)
                self.assertEqual({name for name, kind in models(text).items() if kind == 'LimbNode'}, expected)

        self.export(add_leaf_bones=True)
        self.import_exported()
        bones = bpy.data.objects["Rig"].data.bones
        # Leaf bones are placed at the bone tails, so the last bones keep their length.
        self.assert_close(bones["Hand_end"].head_local, (0, 3.5, 0))
        self.assert_close(bones["Control_end"].head_local, (1, 0, 2))
        pose_bone = bpy.data.objects["Rig"].pose.bones["Arm"]
        self.assertAlmostEqual(pose_bone["weight"], 2.5)
        self.assertEqual(pose_bone["tag"], "left")
        self.import_exported(ignore_leaf_bones=True)
        self.assertEqual({bone.name for bone in bpy.data.objects["Rig"].data.bones},
                         {"Root", "Arm", "Hand", "Control"})

    def test_mesh_skinned_to_two_armatures(self):
        obj = self.mesh_object("Skin", parent=self.empty("Parent", location=(3, -2, 1)))
        bindings = (("RigA", "BoneA", 0, 0.25), ("RigB", "BoneB", 1, 0.75))
        for rig_name, bone_name, vertex, blend_weight in bindings:
            rig = self.armature_object(rig_name, ((bone_name, None, (0, 0, 0), (0, 1, 0)),))
            skin_to(obj, rig, {bone_name: {vertex: 1.0, 2: blend_weight}}, modifier_name=rig_name)

        bpy.context.view_layer.update()
        expected_matrix = obj.matrix_world.copy()
        text = self.export(ascii=True)
        # Blender's importer reparents skinned meshes to a rig, so check the FBX connection.
        model_ids = {name: model_id for model_id, name in re.findall(r'(?m)^\s*Model: (\d+), "Model::([^"]+)"', text)}
        self.assertRegex(text, rf'(?m)^\s*C: "OO",\s*{model_ids["Skin"]},\s*{model_ids["Parent"]}\s*$')
        self.import_exported()

        obj = bpy.data.objects["Skin"]
        self.assert_close(obj.matrix_world, expected_matrix)
        self.assertCountEqual(
            [(modifier.type, modifier.object) for modifier in obj.modifiers],
            [('ARMATURE', bpy.data.objects[rig_name]) for rig_name, _, _, _ in bindings],
        )
        self.assertEqual(vertex_weights(obj), [{"BoneA": 1.0}, {"BoneB": 1.0}, {"BoneA": 0.25, "BoneB": 0.75}])

    def test_collection_instances_share_geometry(self):
        collection = bpy.data.collections.new("Prototype")
        self.mesh_object("Source", collection=collection)
        for i in range(2):
            self.collection_instancer("Instance" + str(i), collection, location=(i * 4 + 1, 2, 3))
        text = self.export(ascii=True)
        self.assertEqual(count_nodes(text, 'Geometry'), 1)
        self.import_exported()
        meshes = [obj for obj in bpy.data.objects if obj.type == 'MESH']
        self.assertEqual(len(meshes), 2)
        # Instances follow the instancer visibility, not the one of the unlinked prototype.
        self.assertFalse(any(obj.hide_viewport for obj in meshes))
        positions = sorted(tuple(round(v, 4) for v in obj.matrix_world.translation) for obj in meshes)
        self.assertEqual(positions, [(1, 2, 3), (5, 2, 3)])

    def test_baked_collection_instance_animation(self):
        # Scenes with instances sample their transforms through the hierarchy iterator.
        collection = bpy.data.collections.new("Prototype")
        self.mesh_object("Source", collection=collection)
        instancer = self.collection_instancer("Instancer", collection)
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 3
        key_location_x(instancer, ((1, 0), (3, 4)))
        scene.frame_set(1)
        self.export()
        self.import_exported(anim_offset=0)
        instance = next(obj for obj in bpy.data.objects if obj.type == 'MESH')
        for frame, x in ((1, 0), (2, 2), (3, 4)):
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(instance.matrix_world.translation.x, x, places=4)

    def test_collection_instance_visibility(self):
        collection = bpy.data.collections.new('Prototype')
        self.mesh_object('Source', collection=collection)
        instancer = self.collection_instancer('Instancer', collection)
        scene = bpy.context.scene
        scene.frame_end = 3
        for frame, hidden in ((1, False), (2, True), (3, False)):
            instancer.hide_viewport = hidden
            instancer.keyframe_insert('hide_viewport', frame=frame)
        for start in (1, 2):
            scene.frame_set(start)
            self.export(filepath=self.filepath.with_stem(str(start)))
            self.assertEqual(instancer.hide_viewport, start == 2)
        for start in (1, 2):
            self.import_exported(filepath=self.filepath.with_stem(str(start)), anim_offset=0)
            instance = next(obj for obj in bpy.data.objects if obj.type == 'MESH')
            for frame in (1, 2, 3):
                bpy.context.scene.frame_set(frame)
                self.assertEqual(instance.visible_get(), frame != 2)

    def test_geometry_nodes_instances(self):
        cone_material = bpy.data.materials.new("ConeMaterial")

        def scatter(nodes, links, _geometry):
            join = nodes.new('GeometryNodeJoinGeometry')
            cone = nodes.new('GeometryNodeSetMaterial')
            cone.inputs['Material'].default_value = cone_material
            links.new(nodes.new('GeometryNodeMeshCone').outputs['Mesh'], cone.inputs['Geometry'])
            for count, y, instance in ((3, 0, nodes.new('GeometryNodeMeshCube').outputs['Mesh']),
                                       (2, 5, cone.outputs['Geometry'])):
                points = nodes.new('GeometryNodeMeshLine')
                points.inputs['Count'].default_value = count
                points.inputs['Start Location'].default_value = (0, y, 0)
                instance_on_points = nodes.new('GeometryNodeInstanceOnPoints')
                links.new(points.outputs['Mesh'], instance_on_points.inputs['Points'])
                links.new(instance, instance_on_points.inputs['Instance'])
                links.new(instance_on_points.outputs['Instances'], join.inputs['Geometry'])
            return join.outputs['Geometry']

        obj = self.mesh_object("Scatter", mesh=bpy.data.meshes.new("ScatterMesh"))
        obj.modifiers.new("Scatter", 'NODES').node_group = geometry_node_group("Scatter", scatter)

        text = self.export(ascii=True)
        # One geometry per instanced mesh, none for the instancer which has only instances.
        self.assertEqual(sorted(count for _, count in geometry_vertex_counts(text)), [8, 33])
        self.import_exported()
        self.assertEqual(bpy.data.objects["Scatter"].type, 'EMPTY')
        instances = sorted(
            (tuple(round(v, 4) for v in obj.matrix_world.translation), len(obj.data.vertices),
             obj.data.name, 'ConeMaterial' in obj.data.materials)
            for obj in bpy.data.objects if obj.type == 'MESH')
        cube, cone = instances[0][2], instances[3][2]
        self.assertNotEqual(cube, cone)
        self.assertEqual(instances, [
            ((0, 0, 0), 8, cube, False), ((0, 0, 1), 8, cube, False), ((0, 0, 2), 8, cube, False),
            ((0, 5, 0), 33, cone, True), ((0, 5, 1), 33, cone, True),
        ])

    def build_other_object_types(self):
        bevel = bpy.data.curves.new("BevelCurve", 'CURVE')
        bevel.bevel_depth = 0.1
        bevel.materials.append(bpy.data.materials.new("CurveMaterial"))
        for name, curve in (("BevelCurve", bevel), ("WireCurve", bpy.data.curves.new("WireCurve", 'CURVE'))):
            spline = curve.splines.new('POLY')
            spline.points.add(1)
            spline.points[1].co = (1, 0, 0, 1)
            self.add_object(name, curve)
        self.add_object("Text", bpy.data.curves.new("Text", 'FONT'))
        bpy.ops.surface.primitive_nurbs_surface_sphere_add(location=(5, 0, 0))
        bpy.context.object.name = "Surface"
        # One meta-ball family, only the basis object "Ball" has a mesh.
        for i, name in enumerate(("Ball", "Ball.001")):
            bpy.ops.object.metaball_add(location=(0, 5, i))
            bpy.context.object.name = name
            bpy.context.object.data.name = name
        self.add_object("PointCloud", bpy.data.pointclouds.new("PointCloud"))

        def curve_to_mesh(nodes, links, geometry):
            node = nodes.new('GeometryNodeCurveToMesh')
            links.new(geometry, node.inputs['Curve'])
            links.new(nodes.new('GeometryNodeCurvePrimitiveCircle').outputs['Curve'], node.inputs['Profile Curve'])
            return node.outputs['Mesh']

        def instance_cubes(nodes, links, _geometry):
            node = nodes.new('GeometryNodeInstanceOnPoints')
            links.new(nodes.new('GeometryNodePoints').outputs['Points'], node.inputs['Points'])
            links.new(nodes.new('GeometryNodeMeshCube').outputs['Mesh'], node.inputs['Instance'])
            return node.outputs['Instances']

        hair = self.add_object("Hair", bpy.data.hair_curves.new("Hair"))
        hair.data.add_curves([2])
        hair.data.position_data.foreach_set("vector", [0, 0, 0, 0, 0, 1])
        hair.modifiers.new("CurveToMesh", 'NODES').node_group = geometry_node_group(
            "CurveToMesh", curve_to_mesh, has_input=True)
        scatter = self.add_object("Scatter", bpy.data.pointclouds.new("Scatter"))
        scatter.modifiers.new("Cubes", 'NODES').node_group = geometry_node_group(
            "Cubes", instance_cubes, has_input=True)

        # Evaluated mesh vertex counts. Non-mesh objects expose their mesh as an instance of themselves.
        depsgraph = bpy.context.evaluated_depsgraph_get()
        return {instance.object.name: len(instance.object.data.vertices)
                for instance in depsgraph.object_instances
                if instance.object.name in {"BevelCurve", "Text", "Surface", "Ball", "Hair"} and
                isinstance(instance.object.data, bpy.types.Mesh)}

    def test_other_object_types(self):
        vertex_counts = self.build_other_object_types()
        for apply, loose_edges in ((True, False), (True, True), (False, False)):
            with self.subTest(apply_modifiers=apply, export_loose_edges=loose_edges):
                text = self.export(ascii=True, apply_modifiers=apply, export_loose_edges=loose_edges)
                expected = {"BevelCurve": "Mesh", "Text": "Mesh", "Surface": "Mesh", "Ball": "Mesh"}
                if apply:
                    expected.update({"Hair": "Mesh", "Scatter": "Null", "Scatter-0-0": "Mesh"})
                if loose_edges:
                    expected["WireCurve"] = "Mesh"
                self.assertEqual(models(text), expected)
                geometries = dict(geometry_vertex_counts(text))
                self.assertEqual({name: geometries[name] for name in ("BevelCurve", "Text", "SurfSphere")},
                                 {name: vertex_counts[obj] for name, obj in
                                  (("BevelCurve", "BevelCurve"), ("Text", "Text"), ("SurfSphere", "Surface"))})
                self.assertEqual(geometries["Ball"], vertex_counts["Ball"])
                self.assertIn('"Material::CurveMaterial"', text)
                if apply:
                    self.assertEqual(geometries["Hair"], vertex_counts["Hair"])
                    self.assertEqual(geometries["Mesh"], 8)
                if loose_edges:
                    self.assertEqual(geometries["WireCurve"], 2)
                    self.assertRegex(text, r'Edges: \*1 \{\s*a: 0\s*\}')

        self.export()
        self.import_exported()
        self.assertEqual({obj.name: len(obj.data.vertices) for obj in bpy.data.objects if obj.name in vertex_counts},
                         vertex_counts)
        self.assertEqual(bpy.data.objects["BevelCurve"].data.materials[0].name, "CurveMaterial")
        self.assertEqual(bpy.data.objects["Scatter"].type, 'EMPTY')
        self.assertEqual(len(bpy.data.objects["Scatter-0-0"].data.vertices), 8)

    def test_object_types_filter(self):
        def build():
            rig = self.armature_object("Rig", (("Bone", None, (0, 0, 0), (0, 1, 0)),))
            rig.pose.bones["Bone"].location = (0, 0, 1)
            skin_to(self.mesh_object("Skin", parent=rig), rig, {"Bone": {0: 1.0, 1: 1.0, 2: 1.0}})
            self.add_object("Light", bpy.data.lights.new("Light", 'POINT'))
            self.add_object("Camera", bpy.data.cameras.new("Camera"))
            self.empty("Empty")
            curve = bpy.data.curves.new("Curve", 'CURVE')
            curve.extrude = 0.5
            curve.splines.new('POLY').points.add(1)
            self.add_object("Curve", curve)
            collection = bpy.data.collections.new("Prototype")
            self.mesh_object("Proto", collection=collection)
            self.collection_instancer("Instancer", collection)

        build()
        everything = {"Rig": "Null", "Bone": "LimbNode", "Skin": "Mesh", "Light": "Light", "Camera": "Camera",
                      "Empty": "Null", "Curve": "Mesh", "Instancer": "Null", "Proto-0": "Mesh"}
        cases = (
            ({'MESH', 'ARMATURE', 'LIGHT', 'CAMERA', 'EMPTY', 'OTHER'}, everything),
            # Excluded parents and instancers of exported objects are kept as transforms.
            ({'MESH'}, {"Rig": "Null", "Skin": "Mesh", "Instancer": "Null", "Proto-0": "Mesh"}),
            ({'EMPTY'}, {"Empty": "Null", "Instancer": "Null"}),
            ({'LIGHT', 'CAMERA', 'OTHER'}, {"Light": "Light", "Camera": "Camera", "Curve": "Mesh"}),
            ({'ARMATURE'}, {"Rig": "Null", "Bone": "LimbNode"}),
        )
        for object_types, expected in cases:
            with self.subTest(object_types=object_types):
                text = self.export(ascii=True, object_types=object_types)
                self.assertEqual(models(text), expected)
                self.assertEqual('Deformer: ' in text, 'ARMATURE' in object_types and 'MESH' in object_types)

        # Without the armature, its deformation is applied to the mesh.
        for object_types, z in (({'MESH', 'ARMATURE'}, 0.0), ({'MESH'}, 1.0)):
            with self.subTest(object_types=object_types):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                build()
                self.export(object_types=object_types)
                self.import_exported()
                obj = bpy.data.objects["Skin"]
                self.assertEqual([round((obj.matrix_world @ v.co).z, 4) for v in obj.data.vertices], [z] * 3)

    def test_apply_modifiers_and_linked_meshes(self):
        mesh = quad_mesh("Mesh")
        mesh.uv_layers.new().data.foreach_set('uv', [0, 0, 1, 0, 1, 1, 0, 1])
        first = self.mesh_object("First", mesh)
        second = self.mesh_object("Second", mesh, location=(3, 2, 1), rotation=(0.2, 0.3, 0.4))
        second.modifiers.new("Array", 'ARRAY').count = 2
        second.constraints.new('COPY_LOCATION').target = first
        mesh.materials.append(bpy.data.materials.new("FirstMaterial"))
        second.material_slots[0].link = 'OBJECT'
        second.material_slots[0].material = bpy.data.materials.new("SecondMaterial")
        bpy.context.view_layer.update()
        expected_matrix = second.matrix_world.copy()
        # Applying modifiers remains the default, and prevents geometry sharing here.
        text = self.export(ascii=True)
        self.assertEqual(count_nodes(text, 'Geometry'), 2)
        self.assertRegex(text, r'PolygonVertexIndex: \*8 \{')
        text = self.export(ascii=True, apply_modifiers=False, triangulate_meshes=True)
        self.assertEqual(count_nodes(text, 'Geometry'), 1)
        self.assertRegex(text, r'PolygonVertexIndex: \*6 \{')
        self.assertEqual(len(mesh.polygons), 1)
        self.assertEqual(len(second.modifiers), 1)
        self.export(apply_modifiers=False, triangulate_meshes=True)
        self.import_exported()
        self.assert_close(bpy.data.objects['Second'].matrix_world, expected_matrix)
        for name in ('First', 'Second'):
            result = bpy.data.objects[name].data
            self.assertEqual(len(result.polygons), 2)
            self.assertEqual(len(result.vertices), 4)
            self.assertEqual(len(result.uv_layers), 1)
            self.assertEqual(bpy.data.objects[name].material_slots[0].material.name, name + 'Material')

    def test_apply_modifiers_materials(self):
        obj = self.mesh_object("Mesh")
        obj.data.materials.append(bpy.data.materials.new("OriginalMaterial"))
        generated_material = bpy.data.materials.new("GeneratedMaterial")

        def replacement_mesh(nodes, links, _geometry):
            material = nodes.new('GeometryNodeSetMaterial')
            material.inputs['Material'].default_value = generated_material
            links.new(nodes.new('GeometryNodeMeshCube').outputs['Mesh'], material.inputs['Geometry'])
            return material.outputs['Geometry']

        obj.modifiers.new("ReplacementMesh", 'NODES').node_group = geometry_node_group(
            "ReplacementMesh", replacement_mesh)
        for apply, expected, unexpected, corners in ((True, 'GeneratedMaterial', 'OriginalMaterial', 24),
                                                     (False, 'OriginalMaterial', 'GeneratedMaterial', 3)):
            with self.subTest(apply_modifiers=apply):
                text = self.export(ascii=True, apply_modifiers=apply)
                self.assertIn('"Material::' + expected + '"', text)
                self.assertNotIn('"Material::' + unexpected + '"', text)
                self.assertEqual(len(fbx_array(text, 'PolygonVertexIndex')), corners)

    def test_mesh_visibility(self):
        def build():
            self.mesh_object('ViewportHidden').hide_viewport = True
            self.mesh_object('RenderHidden').hide_render = True
            self.mesh_object('EyeHidden').hide_set(True)
            collection = bpy.data.collections.new('HiddenCollection')
            bpy.context.scene.collection.children.link(collection)
            collection.hide_render = True
            self.mesh_object('InHiddenCollection', collection=collection)

        # Hidden objects are exported by default, with visibility of the evaluation mode.
        for mode, hidden in (('VIEWPORT', {'ViewportHidden', 'EyeHidden'}),
                             ('RENDER', {'RenderHidden', 'InHiddenCollection'})):
            with self.subTest(evaluation_mode=mode):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                build()
                self.export(evaluation_mode=mode)
                self.import_exported()
                names = {'ViewportHidden', 'RenderHidden', 'EyeHidden', 'InHiddenCollection'}
                self.assertEqual({name for name in names if bpy.data.objects[name].hide_viewport},
                                 hidden)
                self.assertEqual(len(bpy.data.objects['ViewportHidden'].data.polygons), 1)

    def test_visible_child_keeps_hidden_parent(self):
        parent = self.mesh_object("Parent")
        parent.hide_render = True
        self.mesh_object("Child", parent=parent)
        self.export(ascii=True, visible_objects_only=True, evaluation_mode='RENDER')
        self.import_exported()
        self.assertEqual(bpy.data.objects["Parent"].type, 'EMPTY')
        self.assertEqual(bpy.data.objects["Child"].parent.name, "Parent")

    def test_mesh_edges_and_smoothing(self):
        mesh = quad_mesh("Mesh", triangles=True)
        self.mesh_object("Mesh", mesh)
        for face in mesh.polygons:
            face.use_smooth = True
        mesh.edges[next(edge.index for edge in mesh.edges if set(edge.vertices) == {0, 2})].use_edge_sharp = True
        loop_vertices = [loop.vertex_index for loop in mesh.loops]
        for mode, mapping in [('NORMALS', None), ('FACE', 'ByPolygon'),
                              ('EDGE', 'ByEdge'), ('SMOOTH_GROUP', 'ByPolygon')]:
            with self.subTest(smoothing=mode):
                text = self.export(ascii=True, smoothing=mode)
                corners = fbx_array(text, 'Edges')
                self.assertEqual(len(corners), 5)
                edge_vertices = [tuple(sorted((loop_vertices[corner],
                                              loop_vertices[(corner // 3) * 3 + (corner + 1) % 3])))
                                 for corner in corners]
                self.assertEqual(len(set(edge_vertices)), 5)
                if mode == 'NORMALS':
                    self.assertNotIn('LayerElementSmoothing:', text)
                    continue
                self.assertIn('MappingInformationType: "' + mapping + '"', text)
                values = fbx_array(text, 'Smoothing')
                if mode == 'FACE':
                    self.assertEqual(values, [1, 1])
                elif mode == 'EDGE':
                    self.assertEqual(values, [0 if edge == (0, 2) else 1 for edge in edge_vertices])
                else:
                    self.assertEqual(values[0] & values[1], 0)
                    self.assertTrue(all(value > 0 for value in values))

    def test_indexed_normals(self):
        mesh = quad_mesh("Mesh", triangles=True)
        self.mesh_object("Mesh", mesh)
        text = self.export(ascii=True)
        self.assertIn('MappingInformationType: "ByPolygonVertex"', text)
        self.assertEqual(len(fbx_array(text, 'Normals', float)), 3)
        self.assertEqual(fbx_array(text, 'NormalsIndex'), [0] * 6)
        self.assertNotIn('MappingInformationType: "ByPolygon"', text)
        for face in mesh.polygons:
            face.use_smooth = True
        text = self.export(ascii=True)
        self.assertIn('MappingInformationType: "ByVertice"', text)
        self.assertEqual(len(fbx_array(text, 'Normals', float)), 12)
        self.assertEqual(fbx_array(text, 'NormalsIndex'), [0, 1, 2, 3])

    def test_uv_names_and_indices(self):
        mesh = new_mesh("Mesh", TRIANGLE + ((2, 0, 0), (3, 0, 0), (2, 1, 0)), [(0, 1, 2), (3, 4, 5)])
        self.mesh_object("Mesh", mesh)
        for name in ('UVMap', 'Detail UV'):
            mesh.uv_layers.new(name=name).data.foreach_set('uv', [0, 0, 1, 0, 0, 1] * 2)
        text = self.export(ascii=True)
        for name in ('UVMap', 'Detail UV'):
            self.assertIn('Name: "' + name + '"', text)
        # Overlapping islands on distinct vertices must keep separate indices (#57308).
        indices = fbx_arrays(text, 'UVIndex')
        self.assertEqual(len(indices), 2)
        for values in indices:
            self.assertEqual(len(values), 6)
            self.assertEqual(len(set(values)), 6)
        self.import_exported()
        self.assertEqual(list(bpy.data.objects['Mesh'].data.uv_layers.keys()), ['UVMap', 'Detail UV'])

    def test_material_indices(self):
        mesh = quad_mesh("Mesh", triangles=True)
        self.mesh_object("Mesh", mesh)
        for name in ('First', 'Second'):
            mesh.materials.append(bpy.data.materials.new(name))
        material = mesh.attributes.new('material_index', 'INT', 'FACE')
        for indices, expected in [([1, 1], [1]), ([0, 1], [0, 1]), ([-1, 5], [0])]:
            with self.subTest(indices=indices):
                material.data.foreach_set('value', indices)
                text = self.export(ascii=True)
                self.assertEqual(fbx_array(text, 'Materials'), expected)
                self.assertIn('MappingInformationType: "' +
                              ('AllSame' if len(expected) == 1 else 'ByPolygon') + '"', text)
        mesh.materials.pop(index=1)
        self.assertEqual(fbx_array(self.export(ascii=True), 'Materials'), [0])

    def test_tangent_space(self):
        obj = self.mesh_object("Mesh")
        for name, coordinates in [('UVMap', [0, 0, 1, 0, 0, 1]),
                                  ('Mirrored', [0, 0, -1, 0, 0, 1])]:
            obj.data.uv_layers.new(name=name).data.foreach_set('uv', coordinates)
        self.assertNotIn('LayerElementTangent:', self.export(ascii=True))
        text = self.export(ascii=True, export_tangents=True, triangulate_meshes=True)
        self.assertEqual(fbx_arrays(text, 'Tangents', float), [[1, 0, 0] * 3, [-1, 0, 0] * 3])
        self.assertEqual(fbx_arrays(text, 'Binormals', float), [[0, 1, 0] * 3] * 2)
        # Requesting tangent space on a mesh without UVs must still export the mesh.
        for uv in list(obj.data.uv_layers):
            obj.data.uv_layers.remove(uv)
        self.assertNotIn('LayerElementTangent:', self.export(ascii=True, export_tangents=True))

    def test_loose_edges_with_faces(self):
        mesh = new_mesh("Mesh", TRIANGLE + ((2, 1, 0), (3, 1, 0)), [(0, 1, 2)], [(2, 3), (3, 4)])
        self.mesh_object("Mesh", mesh)
        mesh.uv_layers.new().data.foreach_set('uv', [0, 0, 1, 0, 0, 1])
        mesh.color_attributes.new(name="Color", type='FLOAT_COLOR', domain='CORNER')
        for name in ('First', 'Second'):
            mesh.materials.append(bpy.data.materials.new(name))
        mesh.polygons[0].material_index = 1
        self.assertEqual(len(fbx_array(self.export(ascii=True), 'PolygonVertexIndex')), 3)
        for mode in ('NORMALS', 'FACE', 'EDGE', 'SMOOTH_GROUP'):
            with self.subTest(smoothing=mode):
                text = self.export(ascii=True, export_loose_edges=True,
                                   export_tangents=True, export_colors='LINEAR', smoothing=mode)
                self.assertEqual(fbx_array(text, 'PolygonVertexIndex'), [0, 1, -3, 2, -4, 3, -5])
                self.assertEqual(fbx_array(text, 'Edges'), [0, 1, 2, 3, 5])
                self.assertEqual(len(fbx_array(text, 'NormalsIndex')), 7)
                self.assertEqual(len(fbx_array(text, 'UVIndex')), 7)
                self.assertEqual(fbx_array(text, 'ColorIndex'), [0, 0, 0, 1, 1, 1, 1])
                self.assertEqual(fbx_array(text, 'Colors', float), [1, 1, 1, 1, 0, 0, 0, 0])
                for attribute in ('Tangents', 'Binormals'):
                    values = fbx_array(text, attribute, float)
                    self.assertEqual(len(values), 21)
                    self.assertEqual(values[-12:], [0] * 12)
                self.assertEqual(fbx_array(text, 'Materials'), [1, 0, 0])
                if mode != 'NORMALS':
                    self.assertEqual(fbx_array(text, 'Smoothing')[-2:], [0, 0])
        self.assertEqual(len(mesh.loops), 3)
        self.assertEqual(len(mesh.polygons), 1)
        # The binary writer and importer must also preserve loose edges.
        self.export(export_loose_edges=True)
        self.import_exported()
        result = bpy.data.objects['Mesh'].data
        self.assertEqual(len(result.polygons), 1)
        self.assertEqual({tuple(sorted(edge.vertices)) for edge in result.edges},
                         {(0, 1), (1, 2), (0, 2), (2, 3), (3, 4)})

    def test_wire_mesh(self):
        mesh = new_mesh("Wire", ((0, 0, 0), (1, 0, 0), (2, 0, 0)), edges=[(0, 1), (1, 2)])
        self.mesh_object("Wire", mesh)
        mesh.uv_layers.new()
        colors = mesh.color_attributes.new(name="Color", type='FLOAT_COLOR', domain='POINT')
        colors.data.foreach_set('color', [1, 0, 0, 1, 0, 1, 0, 1, 0, 0, 1, 1])
        for mode in ('NORMALS', 'FACE', 'EDGE', 'SMOOTH_GROUP'):
            with self.subTest(smoothing=mode):
                text = self.export(ascii=True, export_loose_edges=True, export_tangents=True,
                                   export_colors='LINEAR', smoothing=mode, triangulate_meshes=True)
                self.assertEqual(fbx_array(text, 'PolygonVertexIndex'), [0, -2, 1, -3])
                self.assertEqual(fbx_array(text, 'Edges'), [0, 2])
                self.assertEqual(len(fbx_array(text, 'UVIndex')), 4)
                self.assertEqual(fbx_array(text, 'Colors', float), [1, 0, 0, 1, 0, 1, 0, 1, 0, 0, 1, 1])
                self.assertEqual(fbx_array(text, 'ColorIndex'), [0, 1, 1, 2])
                self.assertNotIn('LayerElementTangent:', text)
        self.export(export_loose_edges=True)
        self.import_exported()
        result = bpy.data.objects['Wire'].data
        self.assertEqual(len(result.polygons), 0)
        self.assertEqual({tuple(sorted(edge.vertices)) for edge in result.edges}, {(0, 1), (1, 2)})

    def test_static_shape_keys(self):
        mesh = quad_mesh('Mesh')
        obj = self.mesh_object('Mesh', mesh)
        self.mesh_object('Linked', mesh, location=(2, 0, 0))
        obj.shape_key_add(name='Basis')
        lift = obj.shape_key_add(name='Lift')
        lift.data[1].co.z = 1
        lift.value = 0.5
        masked = obj.shape_key_add(name='Masked', from_mix=False)
        masked.relative_key = lift
        masked.data[1].co.z = 3
        masked.value = 0.25
        group = obj.vertex_groups.new(name='Mask')
        group.add([1], 0.4, 'REPLACE')
        masked.vertex_group = group.name
        obj.shape_key_add(name='Empty', from_mix=False)
        muted = obj.shape_key_add(name='Muted', from_mix=False)
        muted.data[1].co.z = 4
        muted.value = 0.8
        muted.mute = True
        modifier = obj.modifiers.new('Array', 'ARRAY')
        modifier.count = 2
        modifier.show_render = False

        text = self.export(ascii=True)
        self.assertRegex(text, r'Vertices: \*24 \{')
        # Only the linked object keeps its channels when the Array modifier runs.
        self.assertEqual(count_nodes(text, 'Deformer', 'BlendShapeChannel'), 4)
        text = self.export(ascii=True, triangulate_meshes=True, evaluation_mode='RENDER')
        self.assertEqual(count_nodes(text, 'Pose', 'BindPose'), 2)
        self.export(triangulate_meshes=True, evaluation_mode='RENDER')
        self.import_exported()

        obj = bpy.data.objects['Mesh']
        mesh = obj.data
        self.assertEqual(mesh, bpy.data.objects['Linked'].data)
        self.assertEqual(len(mesh.polygons), 2)
        self.assertEqual(mesh.vertices[1].co.z, 0)
        keys = mesh.shape_keys.key_blocks
        self.assertEqual(list(keys.keys()), ['Basis', 'Lift', 'Masked', 'Empty', 'Muted'])
        self.assertEqual(keys['Lift'].data[1].co.z, 1)
        self.assertEqual(keys['Lift'].value, 0.5)
        self.assertEqual(keys['Masked'].data[1].co.z, 2)
        self.assertEqual(keys['Masked'].value, 0.25)
        self.assertAlmostEqual(obj.vertex_groups[keys['Masked'].vertex_group].weight(1), 0.4)
        self.assertEqual(keys['Empty'].data[1].co.z, 0)
        self.assertEqual(keys['Muted'].value, 0)
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        self.assertAlmostEqual(evaluated.data.vertices[1].co.z, 0.7)

    def test_baked_shape_key_animation(self):
        relative = self.mesh_object('Relative')
        relative.shape_key_add(name='Basis')
        lift = relative.shape_key_add(name='Lift', from_mix=False)
        lift.data[1].co.z = 2
        lift.slider_min = -1
        lift.value = -0.25
        lift.keyframe_insert(data_path='value', frame=1)
        lift.value = 0.75
        lift.keyframe_insert(data_path='value', frame=5)
        self.mesh_object('Linked', relative.data)

        absolute = self.mesh_object('Absolute')
        absolute.shape_key_add(name='Basis')
        keys = absolute.data.shape_keys
        keys.use_relative = False
        first = absolute.shape_key_add(name='First', from_mix=False)
        first.data[1].co.z = 2
        second = absolute.shape_key_add(name='Second', from_mix=False)
        second.data[1].co.y = 2
        for block in keys.key_blocks:
            block.interpolation = 'KEY_LINEAR'
        keys.eval_time = 0
        keys.keyframe_insert(data_path='eval_time', frame=1)
        keys.eval_time = second.frame
        keys.keyframe_insert(data_path='eval_time', frame=5)

        def evaluated_co(obj):
            return tuple(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.vertices[1].co)

        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        expected = sample_frames(range(1, 6), lambda: (lift.value, evaluated_co(relative), evaluated_co(absolute)))
        self.assertAlmostEqual(expected[1][0], -0.25)
        self.assertAlmostEqual(expected[1][1][2], -0.5)

        scene.frame_set(3)
        self.export()
        self.assertEqual(scene.frame_current, 3)
        self.import_exported(anim_offset=0)
        relative = bpy.data.objects['Relative']
        absolute = bpy.data.objects['Absolute']
        self.assertEqual(relative.data, bpy.data.objects['Linked'].data)
        for frame, (lift_weight, relative_co, absolute_co) in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(relative.data.shape_keys.key_blocks['Lift'].value, lift_weight)
                blocks = absolute.data.shape_keys.key_blocks
                self.assertAlmostEqual(blocks['First'].value, absolute_co[2] / 2)
                self.assertAlmostEqual(blocks['Second'].value, absolute_co[1] / 2)
                self.assert_close(evaluated_co(relative), relative_co, places=6)
                self.assert_close(evaluated_co(absolute), absolute_co, places=6)

    def cube_mesh(self, name):
        mesh = bpy.data.meshes.new(name)
        verts = [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
        faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        mesh.from_pydata(verts, [], faces)
        return mesh

    def test_subdivision_and_creases(self):
        mesh = self.cube_mesh('CageMesh')
        edge_creases = mesh.attributes.new('crease_edge', 'FLOAT', 'EDGE')
        for edge in mesh.edges:
            # Edges of the top face.
            if all(mesh.vertices[v].co.z > 0 for v in edge.vertices):
                edge_creases.data[edge.index].value = 0.5
        vert_creases = mesh.attributes.new('crease_vert', 'FLOAT', 'POINT')
        vert_creases.data[7].value = 0.75
        cage = self.mesh_object('Cage', mesh)
        modifier = cage.modifiers.new('Subdivision', 'SUBSURF')
        modifier.levels = 2
        modifier.render_levels = 3
        modifier.boundary_smooth = 'PRESERVE_CORNERS'
        # A Catmull-Clark modifier that is not last is applied as usual.
        applied = self.mesh_object('Applied', self.cube_mesh('AppliedMesh'))
        applied.modifiers.new('Subdivision', 'SUBSURF').levels = 1
        applied.modifiers.new('Weld', 'WELD')

        text = self.export(ascii=True, export_subdivision=True)
        self.assertEqual(len(re.findall(r'PreviewDivisionLevels: 2', text)), 1)
        self.assertEqual(len(re.findall(r'RenderDivisionLevels: 3', text)), 1)
        self.assertEqual(len(re.findall(r'BoundaryRule: 1', text)), 1)
        # The viewport still shows the subdivided mesh.
        depsgraph = bpy.context.evaluated_depsgraph_get()
        self.assertEqual(len(cage.evaluated_get(depsgraph).data.vertices), 98)

        self.import_exported(import_subdivision=True)
        cage = bpy.data.objects['Cage']
        self.assertEqual(len(cage.data.vertices), 8)
        self.assertEqual(len(cage.modifiers), 1)
        modifier = cage.modifiers[0]
        self.assertEqual(modifier.type, 'SUBSURF')
        self.assertEqual((modifier.levels, modifier.render_levels), (2, 3))
        self.assertEqual(modifier.boundary_smooth, 'PRESERVE_CORNERS')
        mesh = cage.data
        edge_creases = mesh.attributes['crease_edge'].data
        for edge in mesh.edges:
            top = all(mesh.vertices[v].co.z > 0 for v in edge.vertices)
            with self.subTest(edge=edge.index):
                self.assertAlmostEqual(edge_creases[edge.index].value, 0.5 if top else 0.0, places=6)
        vert_creases = mesh.attributes['crease_vert'].data
        for vert in mesh.vertices:
            corner = tuple(vert.co) == (1, 1, 1)
            with self.subTest(vertex=vert.index):
                self.assertAlmostEqual(vert_creases[vert.index].value, 0.75 if corner else 0.0, places=6)
        applied = bpy.data.objects['Applied']
        self.assertEqual(len(applied.modifiers), 0)
        self.assertEqual(len(applied.data.vertices), 26)

    def test_subdivision_linked_meshes(self):
        mesh = self.cube_mesh('Shared')
        self.mesh_object('Plain', mesh)
        cage = self.mesh_object('Cage', mesh)
        cage.modifiers.new('Array', 'ARRAY').count = 2
        cage.modifiers.new('Subdivision', 'SUBSURF').levels = 2

        # Only the cage has subdivision settings, even when both objects use the original mesh.
        for apply, vertices in ((True, 16), (False, 8)):
            with self.subTest(apply_modifiers=apply):
                text = self.export(ascii=True, export_subdivision=True, apply_modifiers=apply)
                self.assertEqual(text.count('PreviewDivisionLevels: 2'), 1)
                self.assertEqual(sorted(count for _, count in geometry_vertex_counts(text)), [8, vertices])

    def test_subdivision_simple_modifier_is_applied(self):
        # FBX has no Simple subdivision scheme, so the modifier is applied, without subdivision info.
        simple = self.mesh_object('Simple', self.cube_mesh('SimpleMesh'))
        modifier = simple.modifiers.new('Subdivision', 'SUBSURF')
        modifier.subdivision_type = 'SIMPLE'
        modifier.levels = 1
        text = self.export(ascii=True, export_subdivision=True)
        self.assertNotIn('DivisionLevels', text)
        self.import_exported(import_subdivision=True)
        simple = bpy.data.objects['Simple']
        self.assertEqual(len(simple.modifiers), 0)
        self.assertEqual(len(simple.data.vertices), 26)

    def test_subdivision_collection_instance(self):
        # The instanced collection is not in the view layer, only the instancer is.
        cage = self.mesh_object('Cage', self.cube_mesh('CageMesh'))
        cage.modifiers.new('Subdivision', 'SUBSURF').levels = 2
        collection = bpy.data.collections.new('Hidden')
        collection.objects.link(cage)
        for user in list(cage.users_collection):
            if user != collection:
                user.objects.unlink(cage)
        self.collection_instancer('Instancer', collection)
        text = self.export(ascii=True, export_subdivision=True)
        self.assertIn('PreviewDivisionLevels: 2', text)
        self.assertEqual(re.findall(r'Vertices: \*(\d+)', text), ['24'])

    def test_subdivision_disabled_applies_modifier(self):
        cage = self.mesh_object('Cage', self.cube_mesh('CageMesh'))
        cage.modifiers.new('Subdivision', 'SUBSURF').levels = 2
        text = self.export(ascii=True)
        self.assertNotIn('DivisionLevels', text)
        self.assertNotIn('LayerElementEdgeCrease', text)
        self.import_exported(import_subdivision=True)
        cage = bpy.data.objects['Cage']
        self.assertEqual(len(cage.modifiers), 0)
        self.assertEqual(len(cage.data.vertices), 98)

    def test_subdivision_without_applying_modifiers(self):
        cage = self.mesh_object('Cage', self.cube_mesh('CageMesh'))
        modifier = cage.modifiers.new('Subdivision', 'SUBSURF')
        modifier.levels = 1
        modifier.use_creases = False
        cage.data.attributes.new('crease_edge', 'FLOAT', 'EDGE').data[0].value = 1.0
        text = self.export(ascii=True, export_subdivision=True, apply_modifiers=False)
        self.assertIn('PreviewDivisionLevels: 1', text)
        self.assertIn('BoundaryRule: 2', text)
        # Creases are not used by the modifier, so they are not exported.
        self.assertNotIn('LayerElementEdgeCrease', text)
        self.import_exported(import_subdivision=True)
        cage = bpy.data.objects['Cage']
        self.assertEqual(len(cage.data.vertices), 8)
        self.assertEqual(cage.modifiers[0].levels, 1)
        self.assertEqual(cage.modifiers[0].boundary_smooth, 'ALL')

    def test_static_absolute_shape_keys(self):
        obj = self.mesh_object('Mesh')
        obj.shape_key_add(name='Basis')
        obj.data.shape_keys.use_relative = False
        first = obj.shape_key_add(name='First', from_mix=False)
        first.data[1].co.z = 2
        second = obj.shape_key_add(name='Second', from_mix=False)
        second.data[1].co.y = 2
        obj.data.shape_keys.eval_time = (first.frame + second.frame) / 2
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        expected = tuple(evaluated.data.vertices[1].co)
        self.assertGreater(expected[1], 0)
        self.assertGreater(expected[2], 0)

        self.export(apply_modifiers=False)
        self.import_exported()
        obj = bpy.data.objects['Mesh']
        self.assertEqual(list(obj.data.shape_keys.key_blocks.keys()), ['Basis', 'First', 'Second'])
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        self.assert_close(evaluated.data.vertices[1].co, expected, places=7)

    def test_render_hidden_meshes(self):
        hidden = bpy.data.collections.new('Hidden')
        bpy.context.scene.collection.children.link(hidden)
        hidden.hide_render = True
        self.mesh_object('Widget', collection=hidden)
        self.mesh_object('Modified', collection=hidden).modifiers.new('Array', 'ARRAY').count = 2
        self.mesh_object('Visible')

        self.export(evaluation_mode='RENDER')
        self.import_exported()
        for name, vertices in (('Widget', 3), ('Modified', 6), ('Visible', 3)):
            with self.subTest(name=name):
                self.assertEqual(len(bpy.data.objects[name].data.vertices), vertices)

    def test_triangulation(self):
        mesh = new_mesh("Mesh", QUAD + ((3, 0, 0), (3, 2, 0), (2, 1, 0), (4, 2, 0)),
                        [(0, 1, 2, 3), (1, 4, 5, 6, 2)], [(5, 7)])
        self.mesh_object("Mesh", mesh)
        self.mesh_object("Linked", mesh, location=(5, 0, 0))
        for name in ('First', 'Second'):
            mesh.materials.append(bpy.data.materials.new(name))
        mesh.polygons[1].material_index = 1
        uv = mesh.uv_layers.new(name="UVMap")
        color = mesh.color_attributes.new(name="Color", type='FLOAT_COLOR', domain='CORNER')
        normals = []
        expected = {}
        for face in mesh.polygons:
            face.use_smooth = True
            normal = (0, 0.6, 0.8) if face.index == 0 else (0.6, 0, 0.8)
            for corner in face.loop_indices:
                uv.data[corner].uv = (corner / 10, 0.25)
                color.data[corner].color = (corner / 10, 0.25, 0.5, 1)
                normals.append(normal)
                expected[(face.material_index, mesh.loops[corner].vertex_index)] = (
                    tuple(uv.data[corner].uv), tuple(color.data[corner].color), normal)
        mesh.normals_split_custom_set(normals)
        self.assertEqual(len(fbx_array(self.export(ascii=True), 'PolygonVertexIndex')), 9)
        text = self.export(ascii=True, triangulate_meshes=True, export_loose_edges=True,
                           export_tangents=True)
        self.assertEqual(count_nodes(text, 'Geometry'), 1)
        for name, count in (('PolygonVertexIndex', 17), ('UVIndex', 17), ('NormalsIndex', 17),
                            ('Tangents', 51), ('Materials', 6)):
            self.assertEqual(len(fbx_array(text, name, float)), count, name)
        # Preparing export geometry must not modify the shared source mesh.
        self.assertEqual([len(face.vertices) for face in mesh.polygons], [4, 5])
        self.assertEqual(len(mesh.loops), 9)
        self.export(triangulate_meshes=True, export_loose_edges=True, export_colors='LINEAR')
        self.import_exported(import_colors='LINEAR')
        result = bpy.data.objects['Mesh'].data
        self.assertEqual(len(result.polygons), 5)
        self.assertEqual(sorted(face.material_index for face in result.polygons), [0, 0, 1, 1, 1])
        self.assertIn((5, 7), {tuple(sorted(edge.vertices)) for edge in result.edges})
        for face in result.polygons:
            self.assertEqual(len(face.vertices), 3)
            for corner in face.loop_indices:
                uv, color, normal = expected[(face.material_index, result.loops[corner].vertex_index)]
                self.assert_close(result.uv_layers['UVMap'].data[corner].uv, uv, places=5)
                self.assert_close(result.color_attributes['Color'].data[corner].color, color, places=5)
                # Custom normals use a quantized representation in Blender meshes.
                self.assert_close(result.corner_normals[corner].vector, normal, places=3)

    def test_cameras(self):
        projections = {'Perspective': 'PERSP', 'Orthographic': 'ORTHO'}
        values = {'lens': 73, 'sensor_width': 32, 'sensor_height': 18, 'shift_x': 0.125,
                  'shift_y': -0.25, 'clip_start': 0.25, 'clip_end': 750, 'ortho_scale': 8}
        for name, projection in projections.items():
            camera = bpy.data.cameras.new(name + 'Data')
            self.add_object(name, camera)
            camera.type = projection
            for prop, value in values.items():
                setattr(camera, prop, value)
            camera.dof.use_dof = True
            camera.dof.focus_distance = 12
        render = bpy.context.scene.render
        render.resolution_x, render.resolution_y = 2048, 858
        render.pixel_aspect_x, render.pixel_aspect_y = 1.5, 1
        text = self.export(ascii=True)
        self.assertRegex(text, r'P: "AspectWidth",[^\n]*,2048\s')
        self.assertRegex(text, r'P: "PixelAspectRatio",[^\n]*,1.5\s')
        self.export()
        self.import_exported()
        for name, projection in projections.items():
            camera = bpy.data.objects[name].data
            self.assertEqual(camera.type, projection)
            for prop, expected in values.items():
                self.assertAlmostEqual(getattr(camera, prop), expected, places=4)
            self.assertTrue(camera.dof.use_dof)
            self.assertAlmostEqual(camera.dof.focus_distance, 12, places=4)

    def test_baked_camera_animation(self):
        camera = bpy.data.cameras.new('Camera')
        self.add_object('Camera', camera)
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        scene.unit_settings.scale_length = 0.25
        camera.dof.use_dof = True
        for frame, lens, focus_distance in ((1, 35, 8), (5, 70, 20)):
            camera.lens = lens
            camera.dof.focus_distance = focus_distance
            camera.keyframe_insert(data_path='lens', frame=frame)
            camera.keyframe_insert(data_path='dof.focus_distance', frame=frame)

        expected = sample_frames(range(1, 6), lambda: (
            camera.lens, camera.dof.focus_distance * scene.unit_settings.scale_length))
        scene.frame_set(3)
        self.export()
        self.import_exported(anim_offset=0)
        camera = bpy.data.objects['Camera'].data
        for frame, (lens, focus_distance) in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertAlmostEqual(camera.lens, lens, places=4)
                self.assertAlmostEqual(camera.dof.focus_distance, focus_distance, places=4)

    def test_animated_camera_properties(self):
        camera = bpy.data.cameras.new('Camera')
        camera.type = 'ORTHO'
        self.add_object('Camera', camera)
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        keys = ((1, 0.5, 50, -0.2, 0.1, 4), (5, 2, 200, 0.3, -0.4, 9))
        for frame, clip_start, clip_end, shift_x, shift_y, ortho_scale in keys:
            camera.clip_start, camera.clip_end = clip_start, clip_end
            camera.shift_x, camera.shift_y = shift_x, shift_y
            camera.ortho_scale = ortho_scale
            for path in ('clip_start', 'clip_end', 'shift_x', 'shift_y', 'ortho_scale'):
                camera.keyframe_insert(data_path=path, frame=frame)

        def sample():
            return (camera.clip_start, camera.clip_end, camera.shift_x, camera.shift_y,
                    camera.ortho_scale)
        expected = sample_frames(range(1, 6), sample)
        scene.frame_set(3)
        self.export()
        self.import_exported(anim_offset=0)
        camera = bpy.data.objects['Camera'].data
        for frame, values in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(sample(), values)

    def test_animated_light_properties(self):
        light = bpy.data.lights.new('Spot', 'SPOT')
        self.add_object('Spot', light)
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        light.exposure = 1
        keys = ((1, (1, 0.5, 0.2), 100, 0.6, 0.1), (5, (0.2, 0.4, 1), 300, 1.2, 0.5))
        for frame, color, energy, spot_size, spot_blend in keys:
            light.color, light.energy = color, energy
            light.spot_size, light.spot_blend = spot_size, spot_blend
            for path in ('color', 'energy', 'spot_size', 'spot_blend'):
                light.keyframe_insert(data_path=path, frame=frame)

        def sample():
            return (*light.color, light.energy * 2 ** light.exposure, light.spot_size,
                    light.spot_blend)
        expected = sample_frames(range(1, 6), sample)
        scene.frame_set(3)
        self.export()
        self.import_exported(anim_offset=0)
        light = bpy.data.objects['Spot'].data
        for frame, values in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(sample(), values, places=3)

    def test_animated_visibility(self):
        obj = self.mesh_object('Blinking')
        self.mesh_object('Static')
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        for frame, hidden in ((1, False), (3, True), (4, False)):
            obj.hide_viewport = hidden
            obj.hide_render = hidden
            obj.keyframe_insert(data_path='hide_viewport', frame=frame)
            obj.keyframe_insert(data_path='hide_render', frame=frame)
        expected = sample_frames(range(1, 6), lambda: obj.hide_viewport)
        self.assertEqual(list(expected.values()), [False, False, True, False, False])
        scene.frame_set(1)

        text = self.export(ascii=True)
        # Only the animated object gets a curve. Key the ends and the changes at frames 3 and 4.
        self.assertEqual(key_counts(text), [4])
        self.assertEqual(len(re.findall(r'AnimationCurveNode: \d+, "AnimCurveNode::Visibility"',
                                        text)), 1)
        self.export()
        self.import_exported(anim_offset=0)
        obj = bpy.data.objects['Blinking']
        for frame, hidden in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assertEqual(obj.hide_viewport, hidden)
                self.assertEqual(obj.hide_render, hidden)
        self.assertIsNone(bpy.data.objects['Static'].animation_data)

    def test_animated_custom_properties(self):
        obj = self.empty('Props')
        rig = self.armature_object('Rig', [('Bone', None, (0, 0, 0), (0, 0, 1))])
        pose_bone = rig.pose.bones['Bone']
        obj['number'] = 0.0
        obj['count'] = 0
        obj['vector'] = [0.0, 0.0, 0.0]
        obj['constant'] = 5.0
        obj['text'] = 'hello'
        pose_bone['weight'] = 0.0
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        for frame, number, count, vector, weight in (
                (1, 0.5, 1, (1, 2, 3), 0.0), (5, 2.5, 4, (-1, 0, 5), 1.0)):
            obj['number'], obj['count'], obj['vector'] = number, count, vector
            pose_bone['weight'] = weight
            for path in ('["number"]', '["count"]', '["vector"]'):
                obj.keyframe_insert(data_path=path, frame=frame)
            pose_bone.keyframe_insert(data_path='["weight"]', frame=frame)

        def sample():
            return (obj['number'], obj['count'], *obj['vector'], rig.pose.bones['Bone']['weight'])
        expected = sample_frames(range(1, 6), sample)
        scene.frame_set(3)
        text = self.export(ascii=True)
        curve_nodes = re.findall(r'AnimationCurveNode: \d+, "AnimCurveNode::(\w+)"', text)
        self.assertNotIn('constant', curve_nodes)
        self.export()
        self.import_exported(anim_offset=0)
        obj = bpy.data.objects['Props']
        rig = bpy.data.objects['Rig']
        for frame, values in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(sample(), values)
        self.assertAlmostEqual(obj['constant'], 5.0)

    def test_animated_material_color(self):
        material, shader = self.material_object('Colored')
        scene = bpy.context.scene
        scene.frame_start, scene.frame_end = 1, 5
        base_color = shader.inputs['Base Color']
        for frame, color in ((1, (1, 0, 0, 1)), (5, (0, 0.5, 1, 1))):
            base_color.default_value = color
            base_color.keyframe_insert(data_path='default_value', frame=frame)
        expected = sample_frames(range(1, 6), lambda: tuple(base_color.default_value[:3]))
        scene.frame_set(3)
        self.export()
        self.import_exported(anim_offset=0)
        base_color = principled(bpy.data.materials['ColoredMaterial']).inputs['Base Color']
        for frame, color in expected.items():
            with self.subTest(frame=frame):
                bpy.context.scene.frame_set(frame)
                self.assert_close(tuple(base_color.default_value[:3]), color)

    def test_action_takes_animated_properties(self):
        obj = self.empty('Props')
        obj['other'] = 2.0
        light = bpy.data.lights.new('Light', 'POINT')
        self.add_object('Light', light)
        # Object data Actions get their own takes. Only properties that change are written.
        for frame, value in ((1, 1.0), (3, 4.0)):
            obj['animated'] = value
            light.energy = value * 100
            obj.keyframe_insert(data_path='["animated"]', frame=frame)
            light.keyframe_insert(data_path='energy', frame=frame)
        obj.animation_data.action.name = 'PropsAction'
        light.animation_data.action.name = 'LightAction'
        text = self.export(ascii=True, animation_mode='ACTIONS')
        self.assertEqual(len(re.findall(r'AnimationStack: \d+, "AnimStack::(\w+)"', text)), 2)
        curve_nodes = re.findall(r'AnimationCurveNode: \d+, "AnimCurveNode::(\w+)"', text)
        self.assertEqual(curve_nodes.count('animated'), 1)
        self.assertEqual(curve_nodes.count('Intensity'), 1)
        self.assertNotIn('other', curve_nodes)
        self.assertNotIn('Visibility', curve_nodes)
        self.assertNotIn('Color', curve_nodes)

    def test_static_ortho_scale(self):
        camera = bpy.data.cameras.new('Camera')
        camera.type = 'ORTHO'
        camera.ortho_scale = 7.5
        self.add_object('Camera', camera)
        self.export()
        self.import_exported()
        self.assertAlmostEqual(bpy.data.objects['Camera'].data.ortho_scale, 7.5, places=4)

    def test_camera_light_hierarchy_and_instances(self):
        parent = self.empty('Parent', location=(1, 2, 3), rotation=(0.2, 0.3, 0.4), scale=(2, 2, 2))
        camera = bpy.data.cameras.new('SharedCamera')
        light = bpy.data.lights.new('SharedLight', 'SPOT')
        objects = [parent]
        for name, data in [('Camera', camera), ('CameraCopy', camera),
                           ('Light', light), ('LightCopy', light)]:
            objects.append(self.add_object(name, data, parent=parent, location=(len(objects), -2, 1),
                                           rotation=(0.3, -0.4, 0.5), scale=(1, 2, 3)))
        # Children must not inherit the FBX camera/light axis correction.
        objects.append(self.mesh_object('CameraChild', parent=objects[1], location=(1, 2, 3)))
        objects.append(self.empty('LightChild', parent=objects[3], location=(-1, 2, 3)))
        bpy.context.view_layer.update()
        expected = {obj.name: (obj.type, obj.parent.name if obj.parent else None,
                               obj.matrix_world.copy()) for obj in objects}
        self.export()
        self.import_exported()
        self.assertEqual(set(bpy.data.objects.keys()), set(expected))
        for name, (kind, parent_name, matrix) in expected.items():
            obj = bpy.data.objects[name]
            self.assertEqual(obj.type, kind)
            self.assertEqual(obj.parent.name if obj.parent else None, parent_name)
            with self.subTest(object=name):
                self.assert_close(obj.matrix_world, matrix)

    def test_camera_focus_target_and_units(self):
        bpy.context.scene.unit_settings.scale_length = 0.01
        camera = bpy.data.cameras.new('Camera')
        self.add_object('Camera', camera)
        camera.dof.use_dof = True
        camera.dof.focus_object = self.empty('Focus', location=(0, 0, -500))
        camera.clip_start = 1
        camera.clip_end = 10000
        self.export()
        self.import_exported()
        camera = bpy.data.objects['Camera'].data
        self.assertAlmostEqual(camera.dof.focus_distance, 5, places=4)
        self.assertAlmostEqual(camera.clip_start, 0.01, places=4)
        self.assertAlmostEqual(camera.clip_end, 100, places=4)

    def test_non_ascii_names_and_paths(self):
        names = ("片仮名", "Accentué", "Würfel")
        for name in names:
            obj = self.mesh_object(name)
            obj.data.materials.append(bpy.data.materials.new(name + "Mat"))
            obj.shape_key_add(name="Basis")
            obj.shape_key_add(name=name + " Key").data[0].co.x += 1
        directory = pathlib.Path(self.tempdir.name) / f"{names[0]} {names[1]}"
        directory.mkdir()
        filepath = directory / f"{names[2]}.fbx"

        text = self.export(ascii=True, filepath=filepath)
        for name in names:
            self.assertIn(f'"Model::{name}"', text)
            self.assertIn(f'"Material::{name}Mat"', text)
            self.assertIn(f'"SubDeformer::{name} Key"', text)
        # Only the file name is stored, not the absolute path of the export.
        self.assertIn(filepath.name, text)
        self.assertNotIn(str(directory), text)

        self.export(filepath=filepath)
        self.import_exported(filepath=filepath)
        for name in names:
            obj = bpy.data.objects[name]
            self.assertEqual(obj.material_slots[0].material.name, name + "Mat")
            self.assertEqual(obj.data.shape_keys.key_blocks[1].name, name + " Key")

    def test_lights(self):
        expected_colors = {}
        for index, kind in enumerate(('POINT', 'SUN', 'SPOT', 'AREA')):
            light = bpy.data.lights.new(kind, kind)
            self.add_object(kind, light)
            light.color = (0.2, 0.4, 0.8)
            light.energy = 123
            light.exposure = 2
            light.use_shadow = False
            light.use_temperature = index % 2 == 0
            light.temperature = 3200
            expected_colors[kind] = tuple(a * b for a, b in zip(light.color, light.temperature_color))
            if kind == 'SPOT':
                light.spot_size = 1.1
                light.spot_blend = 0.35
        text = self.export(ascii=True)
        self.assertRegex(text, r'P: "LightType",[^\n]*,3\s')
        self.export()
        self.import_exported()
        for kind, expected_color in expected_colors.items():
            light = bpy.data.objects[kind].data
            # Area type is exported, but the current importer falls back to a point light.
            self.assertEqual(light.type, kind if kind != 'AREA' else 'POINT')
            # Exposure is baked into the intensity.
            self.assertAlmostEqual(light.energy, 123 * 4, places=3)
            self.assertAlmostEqual(light.exposure, 0, places=4)
            self.assertFalse(light.use_shadow)
            self.assert_close(light.color, expected_color)
            if kind == 'SPOT':
                self.assertAlmostEqual(light.spot_size, 1.1, places=4)
                self.assertAlmostEqual(light.spot_blend, 0.35, places=4)

    def test_custom_properties(self):
        material, _ = self.material_object('Mesh')
        mesh_obj = bpy.data.objects['Mesh']
        mesh_obj.modifiers.new('Array', 'ARRAY').count = 2
        empty = self.empty('Empty')
        camera = bpy.data.cameras.new('CameraData')
        light = bpy.data.lights.new('LightData', 'POINT')
        for name, data in [('Camera', camera), ('Light', light)]:
            self.add_object(name, data)
        for owner in (mesh_obj, mesh_obj.data, empty, material, camera, light):
            owner['label'] = owner.name
        mesh_obj.location.x = 3
        mesh_obj['Lcl Translation'] = 'collision'
        mesh_obj['integer'] = -42
        mesh_obj['boolean'] = True
        mesh_obj['number'] = 1.25
        mesh_obj['vector'] = [1.25, 2.5, 3.75]
        mesh_obj['list'] = [1, 2]
        mesh_obj['group'] = {'enabled': [True, False]}
        mesh_obj['bytes'] = b'\x00\xff'

        no_properties_path = self.filepath.with_stem('no_custom_properties')
        self.export()
        self.export(filepath=no_properties_path, export_custom_properties=False)

        for enabled, filepath in [(True, self.filepath), (False, no_properties_path)]:
            with self.subTest(export_custom_properties=enabled):
                self.import_exported(filepath=filepath)
                mesh_obj = bpy.data.objects['Mesh']
                owners = (mesh_obj, mesh_obj.data, bpy.data.objects['Empty'],
                          mesh_obj.data.materials[0], bpy.data.objects['Camera'].data,
                          bpy.data.objects['Light'].data)
                for owner, label in zip(owners, ('Mesh', 'MeshMesh', 'Empty', 'MeshMaterial',
                                                 'CameraData', 'LightData')):
                    self.assertEqual(owner.get('label'), label if enabled else None)
                self.assertEqual(mesh_obj.location.x, 3)
                self.assertNotIn('Lcl Translation', mesh_obj.keys())
                if enabled:
                    self.assertEqual(mesh_obj['integer'], -42)
                    self.assertIs(type(mesh_obj['boolean']), int)
                    self.assertEqual(mesh_obj['boolean'], 1)
                    self.assertEqual(mesh_obj['number'], 1.25)
                    self.assertEqual(mesh_obj['vector'].to_list(), [1.25, 2.5, 3.75])
                    self.assertEqual(mesh_obj['list'], '[1, 2]')
                    self.assertEqual(mesh_obj['group'], '{"enabled": [True, False]}')
                    self.assertEqual(mesh_obj['bytes'], r"b'\x00\xff'")

    def test_material_values(self):
        _, shader = self.material_object('Mesh')
        values = {'Base Color': (0.2, 0.4, 0.6, 1), 'Roughness': 0.3, 'Metallic': 0.75,
                  'Specular IOR Level': 0.7, 'Alpha': 0.4,
                  'Emission Color': (0.6, 0.3, 0.1, 1), 'Emission Strength': 2.5}
        for name, value in values.items():
            shader.inputs[name].default_value = value
        text = self.export(ascii=True)
        specular = re.search(r'P: "SpecularFactor",[^\n]*,([0-9.eE+-]+)\s', text.split('Objects:', 1)[1])
        self.assertIsNotNone(specular)
        self.assertAlmostEqual(float(specular[1]), 0.35, places=4)
        self.export()
        self.import_exported()
        shader = principled(bpy.data.objects['Mesh'].data.materials[0])
        for name, expected in values.items():
            self.assert_close(shader.inputs[name].default_value, expected, msg=name)

    def test_material_fallback(self):
        material, shader = self.material_object('Mesh')
        material.diffuse_color = (0.15, 0.3, 0.45, 1)
        material.roughness = 0.6
        material.metallic = 0.2
        material.specular_intensity = 0.4
        # An unconnected Principled node must not replace the unsupported output shader.
        shader.inputs['Base Color'].default_value = (1, 0, 0, 1)
        tree = material.node_tree
        output = next(node for node in tree.nodes if node.type == 'OUTPUT_MATERIAL')
        diffuse = tree.nodes.new('ShaderNodeBsdfDiffuse')
        tree.links.new(diffuse.outputs[0], output.inputs['Surface'])
        self.export()
        self.import_exported()
        shader = principled(bpy.data.objects['Mesh'].data.materials[0])
        self.assert_close(shader.inputs['Base Color'].default_value[:3], (0.15, 0.3, 0.45))
        for name, expected in (('Roughness', 0.6), ('Metallic', 0.2), ('Specular IOR Level', 0.4)):
            self.assert_close(shader.inputs[name].default_value, expected, msg=name)

    def test_material_textures(self):
        material, shader = self.material_object('Mesh')
        tree = material.node_tree
        image = self.texture_image('SharedImage')
        image['image_label'] = 'Shared texture'
        sockets = ('Base Color', 'Roughness', 'Metallic', 'Specular IOR Level', 'Alpha',
                   'Emission Color', 'Emission Strength')
        texture = self.image_texture(material, image, *sockets)
        texture.extension = 'EXTEND'
        uv = tree.nodes.new('ShaderNodeUVMap')
        uv.uv_map = 'Detail UV'
        mapping = tree.nodes.new('ShaderNodeMapping')
        mapping.vector_type = 'TEXTURE'
        transform = {'Location': (0.2, 0.3, 0), 'Rotation': (0, 0, 0.4), 'Scale': (2, 3, 1)}
        for name, value in transform.items():
            mapping.inputs[name].default_value = value
        tree.links.new(uv.outputs['UV'], mapping.inputs['Vector'])
        tree.links.new(mapping.outputs['Vector'], texture.inputs['Vector'])
        normal = tree.nodes.new('ShaderNodeNormalMap')
        normal.inputs['Strength'].default_value = 2
        tree.links.new(texture.outputs['Color'], normal.inputs['Color'])
        tree.links.new(normal.outputs['Normal'], shader.inputs['Normal'])
        text = self.export(ascii=True, texture_mode='RELATIVE')
        self.assertEqual(count_nodes(text, 'Video'), 1)
        self.assertIn('P: "image_label", "KString", "", "A+U", "Shared texture"', text)
        self.assertEqual(count_nodes(text, 'Texture'), 8)
        self.assertIn('"Detail UV"', text)
        self.assertIn('RelativeFilename: "source/SharedImage.png"', text)
        self.assertRegex(text, r'C: "OP",\s*\d+,\s*\d+,\s*"SpecularFactor"')
        self.export(texture_mode='RELATIVE')
        self.import_exported()
        material = bpy.data.objects['Mesh'].data.materials[0]
        shader = principled(material)
        for name in sockets:
            self.assertTrue(shader.inputs[name].is_linked, name)
            self.assertEqual(shader.inputs[name].links[0].from_node.type, 'TEX_IMAGE')
        normal = shader.inputs['Normal'].links[0].from_node
        self.assertEqual(normal.type, 'NORMAL_MAP')
        self.assertAlmostEqual(normal.inputs['Strength'].default_value, 2, places=4)
        images = [node for node in material.node_tree.nodes if node.type == 'TEX_IMAGE']
        self.assertEqual(len(images), 8)
        for node in images:
            self.assertEqual(pathlib.Path(bpy.path.abspath(node.image.filepath)).resolve(),
                             (pathlib.Path(self.tempdir.name) / 'source/SharedImage.png').resolve())
            self.assertEqual(node.extension, 'EXTEND')
            mapping = node.inputs['Vector'].links[0].from_node
            self.assertEqual(mapping.vector_type, 'TEXTURE')
            for name, expected in transform.items():
                self.assert_close(mapping.inputs[name].default_value, expected, msg=name)

    def test_texture_paths_and_copy(self):
        self.filepath = pathlib.Path(self.tempdir.name) / 'export' / 'scene.fbx'
        self.filepath.parent.mkdir()
        material, _ = self.material_object('Mesh')
        image = self.texture_image('Image')
        self.image_texture(material, image, 'Base Color')
        text = self.export(ascii=True)
        self.assertIn('RelativeFilename: "../source/Image.png"', text)
        for mode, expected in [('RELATIVE', '../source/Image.png'), ('ABSOLUTE', image.filepath),
                               ('COPY', 'Image.png')]:
            with self.subTest(texture_mode=mode):
                text = self.export(ascii=True, texture_mode=mode)
                self.assertIn('RelativeFilename: "' + expected.replace('\\', '/') + '"', text)
        copy = self.filepath.parent / 'Image.png'
        original = pathlib.Path(image.filepath).read_bytes()
        self.assertEqual(copy.read_bytes(), original)
        same_size_different_bytes = original[:-1] + bytes([original[-1] ^ 1])
        copy.write_bytes(same_size_different_bytes)
        text = self.export(ascii=True, texture_mode='COPY')
        self.assertIn('RelativeFilename: "Image_1.png"', text)
        self.assertEqual(copy.read_bytes(), same_size_different_bytes)
        self.assertEqual((self.filepath.parent / 'Image_1.png').read_bytes(), original)

    def test_copy_texture_filename_collisions(self):
        material, _ = self.material_object('Mesh')
        first = self.texture_image('Image')
        second = self.texture_image('Other')
        second.pixels[0] = 1.0
        second.save()
        source = pathlib.Path(second.filepath)
        nested = source.parent / 'nested'
        nested.mkdir()
        second.filepath = str(source.rename(nested / 'Image.png'))

        third = self.texture_image('Conflicting')
        third.filepath = str(pathlib.Path(third.filepath).rename(source.parent / self.filepath.name))
        for name, image in [('Base Color', first), ('Emission Color', second), ('Roughness', third)]:
            self.image_texture(material, image, name)

        text = self.export(ascii=True, texture_mode='COPY')
        self.assertIn('FBXHeaderExtension:', text)
        source_images = [pathlib.Path(image.filepath).read_bytes() for image in (first, second)]
        self.assertNotEqual(*source_images)
        self.assertCountEqual([path.read_bytes() for path in self.filepath.parent.glob('Image*.png')],
                              source_images)
        self.assertEqual((self.filepath.parent / 'scene_1.fbx').read_bytes(),
                         pathlib.Path(third.filepath).read_bytes())
        for name in ('Image.png', 'Image_1.png', 'scene_1.fbx'):
            self.assertIn(f'RelativeFilename: "{name}"', text)

        texture_names = {path.name for path in self.filepath.parent.iterdir()}
        text = self.export(ascii=True, texture_mode='COPY')
        for name in ('Image.png', 'Image_1.png', 'scene_1.fbx'):
            self.assertIn(f'RelativeFilename: "{name}"', text)
        self.assertEqual({path.name for path in self.filepath.parent.iterdir()}, texture_names)

    def test_embedded_textures(self):
        for packed in (False, True):
            with self.subTest(packed=packed):
                bpy.ops.wm.read_factory_settings(use_empty=True)
                material, _ = self.material_object('Mesh')
                image = self.texture_image('Image')
                source = pathlib.Path(image.filepath)
                expected = source.read_bytes()
                if packed:
                    image.pack()
                    source.unlink()
                self.image_texture(material, image, 'Base Color')
                self.export(texture_mode='EMBED')
                self.assertFalse((self.filepath.parent / source.name).exists())
                if source.exists():
                    source.unlink()
                self.import_exported()
                tree = bpy.data.objects['Mesh'].data.materials[0].node_tree
                image = next(node.image for node in tree.nodes if node.type == 'TEX_IMAGE')
                self.assertIsNotNone(image.packed_file)
                self.assertEqual(image.packed_file.data, expected)

    def test_packed_textures_without_file(self):
        def packed_images():
            """Packed images without a file on disk (e.g. from a glTF import), two of them with
            names that give the same file name."""
            material, _ = self.material_object('Mesh')
            images = {}
            for index, (name, socket) in enumerate((('Tex', 'Base Color'), ('Tex.png', 'Roughness'),
                                                    ('Missing', 'Emission Color'))):
                image = self.texture_image('Source%d' % index)
                image.pixels[0] = index / 4
                image.save()
                image.pack()
                pathlib.Path(image.filepath).unlink()
                image.name = name
                # Like glTF imports; changing the path through filepath would repack the image.
                image.filepath_raw = '' if name != 'Missing' else str(
                    pathlib.Path(self.tempdir.name) / 'gone' / 'Missing.png')
                images[name] = image.packed_file.data
                self.image_texture(material, image, socket)
            return images

        def relative_names(text):
            return sorted(set(re.findall(r'RelativeFilename: "([^"]*)"', text)))

        # Copy writes the packed data next to the FBX, reusing files with the same contents.
        images = packed_images()
        text = self.export(ascii=True, texture_mode='COPY')
        self.assertEqual(relative_names(text), ['Missing.png', 'Tex.png', 'Tex_1.png'])
        written = sorted(path.read_bytes() for path in self.filepath.parent.glob('*.png'))
        self.assertEqual(written, sorted(images.values()))
        self.export(ascii=True, texture_mode='COPY')
        self.assertEqual(len(list(self.filepath.parent.glob('*.png'))), 3)

        # Embedded images get unique generated names (with extensions), relative to the FBX file.
        text = self.export(ascii=True, texture_mode='EMBED')
        self.assertEqual(relative_names(text), ['gone/Missing.png', 'textures/packed/Tex.png',
                                                'textures/packed/Tex_1.png'])
        for path in self.filepath.parent.glob('*.png'):
            path.unlink()
        self.import_exported()
        self.assertEqual(sorted(image.packed_file.data for image in bpy.data.images if image.packed_file),
                         sorted(images.values()))

        # Other modes reference the generated names; there is nothing to load from them.
        bpy.ops.wm.read_factory_settings(use_empty=True)
        packed_images()
        text = self.export(ascii=True, texture_mode='RELATIVE')
        self.assertEqual(relative_names(text), ['gone/Missing.png', 'textures/packed/Tex.png',
                                                'textures/packed/Tex_1.png'])

    def test_write_failure_is_reported(self):
        self.mesh_object("Mesh")
        with self.assertRaises(RuntimeError):
            bpy.ops.wm.fbx_export(filepath=str(self.filepath / "missing" / "scene.fbx"))


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]] + (sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []))
