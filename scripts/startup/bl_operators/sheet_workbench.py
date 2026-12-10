# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Transactional viewport commands for Sheet node documents."""

import json
import math

import bpy
from bpy.props import IntProperty, StringProperty
from bpy.types import Operator, Panel

from . import sheet_nodes as U


COMMANDS = {
    'SURFACE_OT_sheet_edge_fillet': 'Fillet',
    'SURFACE_OT_sheet_offset_face': 'Offset',
    'SURFACE_OT_sheet_pull_face': 'Pull',
    'SURFACE_OT_sheet_move_face': 'Pull',
    'SURFACE_OT_sheet_draft_face': 'Draft',
    'SURFACE_OT_sheet_shell': 'Shell',
    'SURFACE_OT_sheet_thicken': 'Shell',
    'SURFACE_OT_sheet_hollow': 'Shell',
    'SURFACE_OT_sheet_delete_face': 'DeleteFace',
    'SURFACE_OT_sheet_extend': 'Extend',
    'SURFACE_OT_sheet_mirror': 'Mirror',
    'SURFACE_OT_sheet_boolean': 'Boolean',
}


def output_target(tree, name=''):
    name = name or tree.get('sheet_document_output', '')
    output = next((n for n in tree.nodes if n.type == 'GROUP_OUTPUT' and n.is_active_output), None)
    sockets = [s for s in output.inputs if s.type == 'GEOMETRY' and s.is_linked and
               (not name or s.name == name or s.identifier == name)] if output else []
    if len(sockets) != 1:
        raise ValueError('Choose one connected named geometry output for the Sheet command')
    sink = sockets[0]
    source = sink.links[0].from_socket
    if source.node.bl_idname == 'GeometryNodeSheetToMesh':
        sink = source.node.inputs['Sheet']
        if not sink.is_linked:
            raise ValueError('The display mesh has no connected exact Sheet input')
        source = sink.links[0].from_socket
    return source, sink, sockets[0]


def definition_target(root):
    groups = [n for n in root.nodes if n.type == 'GROUP' and n.get('sheet_document_root')
              and n.node_tree]
    if len(groups) == 1:
        return groups[0].node_tree, [groups[0].name]
    return root, []


def private_definition(root):
    staged = root.copy()
    tree, path = definition_target(staged)
    if path:
        tree = tree.copy()
        tree.use_fake_user = False
        staged.nodes[path[0]].node_tree = tree
    return staged, tree


def discard_definition(root, tree):
    if root and root.users == 0:
        bpy.data.node_groups.remove(root)
    if tree != root and tree and tree.users == 0:
        bpy.data.node_groups.remove(tree)


def temporary_owner(context, owner, modifier, tree):
    probe = owner.copy()
    probe.name = '.Sheet Command Validation'
    context.collection.objects.link(probe)
    found = False
    for mod in probe.modifiers:
        if mod.name == modifier:
            mod.node_group = tree
            found = True
        elif found:
            mod.show_viewport = False
    probe.hide_render = True
    return probe


def evaluated(context, owner):
    context.view_layer.update()
    return bpy.types.GeometrySet.from_evaluated_object(
        owner.evaluated_get(context.evaluated_depsgraph_get()))


def command_settings(node, kind, settings, owner):
    def set_value(name, value):
        numbers = value if isinstance(value, (list, tuple)) else (value,)
        if any(isinstance(v, (float, int)) and not math.isfinite(v) for v in numbers):
            raise ValueError('Sheet command values must be finite')
        node.inputs[name].default_value = value
    if kind == 'Fillet':
        set_value('Radius', settings.get('radius', .1))
        chamfer = settings.get('profile', 0) == 1
        set_value('Chamfer', chamfer)
        distance = settings.get('distance_b', 0)
        if chamfer and distance <= 0 and settings.get('angle', 0) > 1e-4:
            distance = settings.get('radius', .1) * math.tan(settings['angle'])
        set_value('Second Distance', distance)
        set_value('Tangent Chain', settings.get('tangent_chain', True))
        set_value('Setback', settings.get('setback', 0))
        set_value('Numeric', settings.get('solver', 0) == 1)
    elif kind in {'Offset', 'Pull', 'Extend'}:
        set_value('Distance', settings.get('distance', .1))
        if kind == 'Offset':
            set_value('Tangent', settings.get('tangent', True))
        if kind == 'Pull' and settings.get('move'):
            direction = settings.get('direction')
            if not direction or sum(v * v for v in direction) < 1e-20:
                raise ValueError('A node-driven face move needs an explicit direction')
            set_value('Move Direction', direction)
    elif kind == 'Draft':
        set_value('Angle', settings.get('angle', 0))
    elif kind == 'Shell':
        set_value('Mode', settings['shell_mode'])
        set_value('Thickness', settings.get('thickness', .1))
    elif kind == 'Mirror':
        set_value('Origin', settings.get('origin', (0, 0, 0)))
        set_value('Normal', settings.get('normal', (1, 0, 0)))
        set_value('Join', settings.get('union', False))
        set_value('Coordinate Space', 'World')
    elif kind == 'Boolean':
        set_value('Operation', ('Union', 'Difference', 'Intersect', 'Split')[settings.get('operation', 1)])
        set_value('Tolerance', settings.get('tolerance', 0))


def append_command(context, command, settings, output=''):
    kind = COMMANDS.get(command)
    if kind is None:
        raise ValueError('This viewport operation has no Sheet node mapping; output an editable object first')
    owner = context.object
    mod = U.sheet_modifier(owner)
    if mod is None:
        raise ValueError('Select an object with an enabled Sheet node modifier')
    if owner.library or owner.override_library or mod.node_group.library:
        raise ValueError('Make the Sheet document local before appending a command')
    if any(m.show_viewport for m in list(owner.modifiers)[list(owner.modifiers).index(mod) + 1:]):
        raise ValueError('Append at the final enabled modifier, or output an editable starting object')
    definition, path = definition_target(mod.node_group)
    source, _, _ = output_target(definition, output)
    snapshot, snapshots = U.input_snapshot(context, owner, mod.name, json.dumps(path), source.node.name,
                                          input=False, output=source.name)
    staged = working = probe = None
    committed = False
    try:
        original = evaluated(context, snapshot)
        if not original.sheets:
            raise ValueError('The chosen output has no exact Sheet bodies')
        body = settings.get('body_index', -1)
        if body < 0:
            if len(original.sheets) != 1 and kind not in {'Boolean', 'Mirror'}:
                raise ValueError('Several bodies are present; specify Body Index for the command')
            body = 0
        if body >= len(original.sheets):
            raise ValueError('The requested input body no longer exists')
        if kind in {'Mirror', 'Boolean'} and settings.get('body_index', -1) >= 0 and len(original.sheets) > 1:
            raise ValueError('Separate the chosen body before Mirror or Boolean; these commands act on all input bodies')
        curve = original.sheets[body][0]
        if kind == 'DeleteFace' and not settings.get('geometric', False):
            raise ValueError('Node graphs use geometric Delete Face; history replay deletion requires an editable output')
        settings = dict(settings)
        if command.endswith('_move_face'):
            settings['move'] = True
        if kind == 'Shell':
            settings['shell_mode'] = ('Thicken' if command.endswith('_thicken') else
                                      'Hollow' if command.endswith('_hollow') else
                                      'Shell' if settings.get('opening_id', 0) else 'Shell Closed')
        ids = []
        if kind in {'Fillet', 'Extend'}:
            ids = [settings['edge_id']] if settings.get('edge_id') else [e.edge_id for e in curve.sheet_edges if e.select]
        elif kind in {'Offset', 'Pull', 'Draft', 'DeleteFace'}:
            ids = [settings['face_id']] if settings.get('face_id') else [f.face_id for f in curve.sheet_faces if f.select]
            if kind == 'Draft':
                neutral = settings.get('neutral_id', 0)
                if not neutral:
                    raise ValueError('Specify a neutral face for Draft')
                ids = [neutral] + [face for face in ids if face != neutral]
        elif kind == 'Shell' and settings.get('opening_id'):
            ids = [settings['opening_id']]
        if kind in {'Fillet', 'Extend', 'Offset', 'Pull', 'Draft', 'DeleteFace'} and not ids:
            raise ValueError('Name or select an element on the evaluated input before appending this command')
        staged, working = private_definition(mod.node_group)
        staged.name = mod.node_group.name + ' / ' + kind
        source, sink, root_output = output_target(working, output)
        old_root_source = root_output.links[0].from_socket
        node = working.nodes.new('GeometryNodeSheet' + kind)
        node.location = (source.node.location.x + 260, source.node.location.y)
        node.label = 'Viewport: ' + kind
        node['sheet_viewport_command'] = command
        if kind == 'Shell':
            node.sheet_selection_body = body + 1
        working.links.new(source, node.inputs['Sheet'])
        command_settings(node, kind, settings, owner)
        if kind == 'Boolean':
            tools = [ob for ob in context.selected_objects if ob != owner and
                     (ob.type == 'SURFACE' or U.sheet_modifier(ob))]
            if not tools:
                raise ValueError('Select at least one tool body in addition to the node-driven object')
            for tool in tools:
                body_node = working.nodes.new('GeometryNodeSheetBody')
                body_node.inputs['Object'].default_value = tool
                working.links.new(body_node.outputs['Sheet'], node.inputs['Tools'])
            if settings.get('operation', 1) == 3:
                split_output = working.interface.new_socket('Split Inside', in_out='OUTPUT',
                                                          socket_type='NodeSocketGeometry')
                working.links.new(node.outputs['Inside'], root_output.node.inputs[split_output.identifier])
        working.links.new(node.outputs['Sheet'], sink)
        # Evaluate the exact operation output even when the original branch displays a mesh.
        working.links.new(node.outputs['Sheet'], root_output)
        probe = temporary_owner(context, owner, mod.name, staged)
        if ids:
            domain = 'EDGE' if kind in {'Fillet', 'Extend'} else 'FACE'
            with context.temp_override(object=probe, active_object=probe):
                for i, element in enumerate(ids):
                    result = bpy.ops.surface.sheet_node_pick(node=node.name, node_tree=working.name,
                        source_object=snapshot.name, body_index=body, element=domain,
                        element_id=element, mode='SET' if i == 0 else 'ADD')
                    if result != {'FINISHED'}:
                        raise ValueError('Could not capture the selected input reference')
        result = evaluated(context, probe)
        failed = [s['error'] for s in result.sheet_status if not s['success']]
        errors = [w.message for w in probe.modifiers[mod.name].node_warnings if w.type == 'ERROR']
        if failed or errors:
            raise ValueError('; '.join(dict.fromkeys(failed + errors)))
        if sink != root_output:
            working.links.new(old_root_source, root_output)
        working.nodes.active = node
        for other in working.nodes:
            other.select = other == node
        mod.node_group = staged
        if working != staged:
            working.use_fake_user = True
        committed = True
        if kind == 'Boolean' and not settings.get('keep_tools', False):
            for tool in tools:
                tool.hide_set(True)
                tool.hide_render = True
        context.view_layer.update()
        return node
    finally:
        U.cleanup_snapshot(probe, [])
        U.cleanup_snapshot(snapshot, snapshots)
        if staged is not None and not committed:
            discard_definition(staged, working)


def cage_mesh(context, snapshot, body_index):
    """Capture the exact branch on a private snapshot, including its version attributes."""
    tree = U.sheet_modifier(snapshot).node_group
    source, sink, _ = output_target(tree)
    query = tree.nodes.new('GeometryNodeSheetControlCage')
    query.inputs['Body Index'].default_value = body_index
    tree.links.new(source, query.inputs['Sheet'])
    tree.links.new(query.outputs['Cage'], sink)
    result = evaluated(context, snapshot)
    if result.mesh is None or not result.mesh.vertices:
        errors = [w.message for w in snapshot.modifiers[0].node_warnings]
        raise ValueError('; '.join(errors) or 'This result has no editable open surface cage')
    return result.mesh.copy()


def append_control_cage(context, output='', body_index=0):
    owner = context.object
    mod = U.sheet_modifier(owner)
    if mod is None or owner.library or owner.override_library or mod.node_group.library:
        raise ValueError('Select a local Sheet node document before editing its control cage')
    if owner.mode != 'OBJECT':
        raise ValueError('Start a surface control cage in Object Mode')
    definition, path = definition_target(mod.node_group)
    source, _, _ = output_target(definition, output)
    snapshot, copies = U.input_snapshot(context, owner, mod.name, json.dumps(path), source.node.name,
                                        input=False, output=source.name)
    staged = working = cage = mesh = probe = None
    committed = False
    try:
        mesh = cage_mesh(context, snapshot, body_index)
        cage = bpy.data.objects.new(owner.name + ' / Surface Controls', mesh)
        context.collection.objects.link(cage)
        cage.matrix_world = owner.matrix_world
        cage.display_type = 'WIRE'
        cage.show_in_front = True
        cage.hide_render = True
        staged, working = private_definition(mod.node_group)
        staged.name = mod.node_group.name + ' / Control Cage'
        source, sink, _ = output_target(working, output)
        control = working.nodes.new('GeometryNodeSheetSetControlCage')
        control.location = (source.node.location.x + 260, source.node.location.y)
        control.inputs['Body Index'].default_value = body_index
        info = working.nodes.new('GeometryNodeObjectInfo')
        info.inputs['Object'].default_value = cage
        info.transform_space = 'RELATIVE'
        info.location = (control.location.x - 220, control.location.y - 240)
        working.links.new(source, control.inputs['Sheet'])
        working.links.new(info.outputs['Geometry'], control.inputs['Cage'])
        working.links.new(control.outputs['Sheet'], sink)
        probe = temporary_owner(context, owner, mod.name, staged)
        result = evaluated(context, probe)
        failures = [s['error'] for s in result.sheet_status if not s['success']]
        failures += [w.message for w in probe.modifiers[mod.name].node_warnings if w.type == 'ERROR']
        if failures:
            raise ValueError('; '.join(dict.fromkeys(failures)))
        control['sheet_control_cage'] = cage
        cage['sheet_control_owner'] = owner
        cage['sheet_control_node'] = control.identifier
        cage['sheet_control_modifier'] = mod.name
        working.nodes.active = control
        mod.node_group = staged
        if working != staged:
            working.use_fake_user = True
        committed = True
        for ob in context.selected_objects:
            ob.select_set(False)
        cage.select_set(True)
        context.view_layer.objects.active = cage
        context.view_layer.update()
        return cage
    finally:
        U.cleanup_snapshot(probe, [])
        U.cleanup_snapshot(snapshot, copies)
        if not committed:
            if cage is not None:
                bpy.data.objects.remove(cage, do_unlink=True)
            if mesh is not None and mesh.users == 0:
                bpy.data.meshes.remove(mesh)
            if staged is not None:
                discard_definition(staged, working)


class NODE_OT_sheet_control_cage_edit(Operator):
    bl_idname = 'node.sheet_control_cage_edit'
    bl_label = 'Edit Surface Control Cage'
    bl_description = 'Append a live control cage for one open NURBS surface; Tab edits its points'
    bl_options = {'REGISTER', 'UNDO'}
    output: StringProperty(name='Node Output')
    body_index: IntProperty(name='Body Index', min=0)

    def execute(self, context):
        try:
            cage = append_control_cage(context, self.output, self.body_index)
            self.report({'INFO'}, cage.name + ': Tab edits points; weights use sheet_control_weight')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class NODE_OT_sheet_control_cage_refresh(Operator):
    bl_idname = 'node.sheet_control_cage_refresh'
    bl_label = 'Refresh Surface Control Cage'
    bl_description = 'Reset the cage from the current upstream surface, discarding its point edits'
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        cage = context.object
        snapshot = None
        copies = []
        try:
            if cage is None or cage.mode != 'OBJECT':
                raise ValueError('Select the surface control cage in Object Mode')
            owner = cage.get('sheet_control_owner')
            # Read cages saved by the initial development version.
            if isinstance(owner, str):
                owner = bpy.data.objects.get(owner)
            matches = [(m, path, n) for m in owner.modifiers if m.type == 'NODES' and m.node_group
                       for path, _, n in U.walk_nodes(m.node_group)
                       if n.identifier == cage.get('sheet_control_node')
                       and n.get('sheet_control_cage') == cage] if owner else []
            if len(matches) != 1:
                raise ValueError('The control cage no longer belongs to this graph')
            mod, path, node = matches[0]
            snapshot, copies = U.input_snapshot(context, owner, mod.name, json.dumps(path), node.name)
            mesh = cage_mesh(context, snapshot, node.inputs['Body Index'].default_value)
            old = cage.data
            cage.data = mesh
            cage.matrix_world = owner.matrix_world
            if old.users == 0:
                bpy.data.meshes.remove(old)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            U.cleanup_snapshot(snapshot, copies)


class NODE_OT_sheet_command_append(Operator):
    # Native command callers own undo. Direct Python callers should use append_command inside
    # an undoable operator, or create their own explicit undo step.
    bl_idname = 'node.sheet_command_append'
    bl_label = 'Append Sheet Command'
    command: StringProperty()
    settings: StringProperty(default='{}')
    output: StringProperty()

    def execute(self, context):
        try:
            node = append_command(context, self.command, json.loads(self.settings), self.output)
            self.report({'INFO'}, 'Appended ' + node.label)
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError, IndexError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class VIEW3D_PT_sheet_workbench(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Sheet'
    bl_label = 'Node Workbench'

    @classmethod
    def poll(cls, context):
        return U.sheet_modifier(context.object) is not None or bool(
            context.object and context.object.get('sheet_control_owner'))

    def draw(self, context):
        if context.object.get('sheet_control_owner'):
            self.layout.label(text='Tab: edit control points')
            self.layout.operator('node.sheet_control_cage_refresh')
        else:
            self.layout.operator('node.sheet_control_cage_edit')


classes = (NODE_OT_sheet_command_append, NODE_OT_sheet_control_cage_edit,
           NODE_OT_sheet_control_cage_refresh, VIEW3D_PT_sheet_workbench)
