# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Sheet node controls. Inspection evaluates private copies of the exact group path."""

import json
import math

import bpy
from bpy.types import Operator, Panel
from bpy.props import BoolProperty, EnumProperty, IntProperty, StringProperty
from mathutils import Vector


# Domain, geometry input. Flow selects on its target, rather than its pattern.
PICK_INPUTS = {
    'GeometryNodeSheetFillet': ('EDGE', 'Sheet'),
    'GeometryNodeSheetExtend': ('EDGE', 'Sheet'),
    'GeometryNodeSheetPatch': ('EDGE', 'Sheet'),
    **{name: ('FACE', 'Sheet') for name in (
        'GeometryNodeSheetPull', 'GeometryNodeSheetOffset', 'GeometryNodeSheetDraft',
        'GeometryNodeSheetShell', 'GeometryNodeSheetDeleteFace', 'GeometryNodeSheetImprint',
        'GeometryNodeSheetPillow', 'GeometryNodeSheetFade')},
    'GeometryNodeSheetFlow': ('FACE', 'Target'),
}

# Keep the existing integer sockets and driver paths. These controls give their values names.
OPTIONS = {
    'Continuity': ('Position (G0)', 'Tangent (G1)', 'Curvature (G2)', 'Curvature Rate (G3)'),
    'Target Continuity': ('Position (G0)', 'Tangent (G1)', 'Curvature (G2)', 'Curvature Rate (G3)'),
    'Smoothness': ('Position (G0)', 'Tangent (G1)', 'Curvature (G2)'),
    'Start Clamp': ('Free', 'Tangent', 'Curvature'),
    'End Clamp': ('Free', 'Tangent', 'Curvature'),
    'Profile': ('Round', 'Chamfer', 'Fade'),
    'Source': ('Outline', 'Image'),
    'Center': ('Bounds', 'Origin'),
    'Direction Mode': ('Normal Side', 'Reverse Side', 'Vector'),
    'Edge': ('U Start', 'U End', 'V Start', 'V End', 'Automatic'),
    'Target Edge': ('U Start', 'U End', 'V Start', 'V End', 'Automatic'),
    'Edge A': ('U Start', 'U End', 'V Start', 'V End', 'Automatic'),
    'Edge B': ('U Start', 'U End', 'V Start', 'V End', 'Automatic'),
    'Edge C': ('U Start', 'U End', 'V Start', 'V End', 'Automatic'),
    'Preference': ('Smooth', 'Non-smooth', 'Plane Only', 'Prefer Plane'),
    'Topology': ('Single', 'Minimal', 'Multiple'),
    'G1 Mode': ('Fail', 'Allow'),
    'G2 Mode': ('Fail', 'Allow'),
    'Section': ('Prism', 'Dome', 'Ramp', 'Raised Cap'),
    'Cap Profile': ('Round', 'Chamfer', 'Fade'),
    'Cap Source': ('Outline', 'Image'),
}


def sheet_modifier(ob):
    if ob:
        return next((m for m in ob.modifiers if m.type == 'NODES' and m.node_group and
                     m.show_viewport and any(n.bl_idname.startswith('GeometryNodeSheet')
                                            for _, _, n in walk_nodes(m.node_group))), None)


def geometry_modifier(ob):
    if ob:
        return next((m for m in ob.modifiers if m.type == 'NODES' and m.node_group and
                     m.show_viewport), None)


def walk_nodes(tree, path=(), ancestors=frozenset()):
    if tree.as_pointer() in ancestors:
        return
    ancestors = ancestors | {tree.as_pointer()}
    for node in tree.nodes:
        yield path, tree, node
        if node.type == 'GROUP' and node.node_tree:
            yield from walk_nodes(node.node_tree, (*path, node.name), ancestors)


def find_node(ob, path_json, name, modifier=''):
    mod = ob.modifiers.get(modifier) if modifier else sheet_modifier(ob)
    if not mod or not mod.node_group:
        raise ValueError('No enabled Sheet geometry nodes modifier')
    tree = mod.node_group
    path = json.loads(path_json or '[]')
    for part in path:
        group = tree.nodes.get(part)
        if group is None or group.type != 'GROUP' or group.node_tree is None:
            raise ValueError('The node group path has changed; select the node again')
        tree = group.node_tree
    node = tree.nodes.get(name)
    if node is None:
        raise ValueError('The Sheet node no longer exists')
    return mod, tree, node, path


def active_target(context):
    space = context.space_data
    if space and space.type == 'NODE_EDITOR' and space.edit_tree:
        node = space.edit_tree.nodes.active
        if node and (node.bl_idname.startswith('GeometryNodeSheet') or
                     any(s.type == 'GEOMETRY' for s in node.outputs)):
            mod = sheet_modifier(context.object) or geometry_modifier(context.object)
            if mod:
                # node_tree identifiers in the path distinguish repeated instances of a group.
                path = []
                parent = mod.node_group
                for item in list(space.path)[1:]:
                    # NodeTreePath exposes node_tree, but not the entering group node name.
                    group = parent.nodes.active
                    if not group or group.type != 'GROUP' or group.node_tree != item.node_tree:
                        matches = [n for n in parent.nodes if n.type == 'GROUP' and
                                   n.node_tree == item.node_tree]
                        if len(matches) != 1:
                            return None
                        group = matches[0]
                    path.append(group.name)
                    parent = item.node_tree
                return mod, space.edit_tree, node, path
    mod = sheet_modifier(context.object) or geometry_modifier(context.object)
    if mod:
        node = mod.node_group.nodes.active
        if node and (node.bl_idname.startswith('GeometryNodeSheet') or
                     any(s.type == 'GEOMETRY' for s in node.outputs)):
            return mod, mod.node_group, node, []
    return None


def _geometry_output(tree):
    out = next((n for n in tree.nodes if n.type == 'GROUP_OUTPUT' and n.is_active_output), None)
    if out is None:
        out = tree.nodes.new('NodeGroupOutput')
    socket = next((s for s in out.inputs if s.type == 'GEOMETRY'), None)
    if socket is None:
        interface = tree.interface.new_socket('Sheet Preview', in_out='OUTPUT',
                                              socket_type='NodeSocketGeometry')
        socket = out.inputs[interface.identifier]
    return out, socket


def cleanup_snapshot(ob, trees):
    if ob and ob.name in bpy.data.objects:
        bpy.data.objects.remove(ob, do_unlink=True)
    for tree in reversed(trees):
        if tree.name in bpy.data.node_groups:
            bpy.data.node_groups.remove(tree)


def selection_inspector(tree, node, source, body_index, domain, selection_name='Selection'):
    inspect = tree.nodes.new('GeometryNodeSheetInspect')
    inspect.inputs['Domain'].default_value = domain.title()
    inspect.inputs['Body Index'].default_value = body_index
    inspect.sheet_references_copy(source=node)
    inspect.sheet_elements_set(ids=list(node.sheet_element_ids))
    inspect.sheet_selection_body = node.sheet_selection_body
    if node.bl_idname == 'GeometryNodeSheetDraft':
        inspect.inputs['Stored Selection'].default_value = (
            'Draft Neutral' if selection_name == 'Neutral Selection' else 'Draft Faces')
    selection = node.inputs.get(selection_name)
    if selection and selection.is_linked:
        tree.links.new(selection.links[0].from_socket, inspect.inputs['Selection'])
    tree.links.new(source, inspect.inputs['Sheet'])
    return inspect


def input_snapshot(context, owner, modifier, path, name, *, input=True, selected=False,
                   body_index=0, output='', selection_name='Selection'):
    """A private evaluation, with the owner's modifier inputs, upstream nodes and group path."""
    mod, _, _, parts = find_node(owner, path, name, modifier)
    trees = []
    holder = None
    try:
        root = mod.node_group.copy()
        trees.append(root)
        tree = root
        parents = []
        for part in parts:
            group = tree.nodes[part]
            child = group.node_tree.copy()
            trees.append(child)
            group.node_tree = child
            parents.append((tree, group))
            tree = child
        node = tree.nodes[name]
        domain, input_name = PICK_INPUTS.get(node.bl_idname, ('EDGE', next(
            (s.name for s in node.inputs if s.type == 'GEOMETRY'), 'Sheet')))
        if input:
            source = node.inputs.get(input_name)
            if source is None or not source.is_linked:
                target = node.inputs.get(input_name + ' Object')
                if target and (target.is_linked or target.default_value):
                    body = tree.nodes.new('GeometryNodeSheetBody')
                    if target.is_linked:
                        tree.links.new(target.links[0].from_socket, body.inputs['Object'])
                    else:
                        body.inputs['Object'].default_value = target.default_value
                    source = body.outputs['Sheet']
                else:
                    raise ValueError('Connect the node geometry input before inspecting it')
            else:
                source = source.links[0].from_socket
        else:
            source = (node.outputs.get(output) if output else
                      next((s for s in node.outputs if s.type == 'GEOMETRY'), None))
            if source is None:
                raise ValueError('This node has no geometry output')
        if selected:
            kind = 'EdgesToCurves' if domain == 'EDGE' else 'FacesToSheet'
            indices = [body_index]
            if body_index < 0:
                probe, copies = input_snapshot(context, owner, modifier, path, name)
                try:
                    evaluated = probe.evaluated_get(context.evaluated_depsgraph_get())
                    result = bpy.types.GeometrySet.from_evaluated_object(evaluated)
                    indices = range(len(result.sheet_status))
                finally:
                    cleanup_snapshot(probe, copies)
            join = tree.nodes.new('GeometryNodeJoinGeometry')
            for index in reversed(indices):
                extract = tree.nodes.new('GeometryNodeSheet' + kind)
                tree.links.new(source, extract.inputs['Sheet'])
                extract.inputs['Body Index'].default_value = index
                inspect = selection_inspector(tree, node, source, index, domain, selection_name)
                tree.links.new(inspect.outputs['Selection'], extract.inputs['Selection'])
                tree.links.new(extract.outputs[0], join.inputs['Geometry'])
            source = join.outputs[0]
        _, output = _geometry_output(tree)
        tree.links.new(source, output)
        for parent, group in reversed(parents):
            _, output = _geometry_output(parent)
            geometry = next(s for s in group.outputs if s.type == 'GEOMETRY')
            parent.links.new(geometry, output)
        holder = owner.copy()
        holder.name = '.Sheet Inspection'
        context.collection.objects.link(holder)
        holder.hide_render = True
        holder.hide_set(True)
        holder.hide_set(False)
        holder.display_type = 'WIRE'
        found = False
        for m in holder.modifiers:
            if m.name == mod.name:
                m.node_group = root
                found = True
            elif found:
                m.show_viewport = False
        context.view_layer.update()
        return holder, trees
    except Exception:
        cleanup_snapshot(holder, trees)
        raise


def clear_previews(owner):
    for ob in list(bpy.data.objects):
        if ob.get('sheet_preview_owner') == owner.name:
            data = ob.data
            bpy.data.objects.remove(ob, do_unlink=True)
            if data and data.users == 0:
                bpy.data.batch_remove(ids=(data,))


def parameter_source(mod, tree, path, socket):
    """Resolve a parameter through reroutes and the exact chain of group instances."""
    parents = []
    parent = mod.node_group
    for name in path:
        group = parent.nodes[name]
        parents.append((parent, group))
        parent = group.node_tree
    visited = set()
    while socket.is_linked:
        source = socket.links[0].from_socket
        key = (tree.as_pointer(), source.as_pointer(), len(parents))
        if key in visited:
            return None
        visited.add(key)
        if source.node.type == 'REROUTE':
            socket = source.node.inputs[0]
        elif source.node.bl_idname == 'ShaderNodeValue':
            return source, 'default_value'
        elif source.node.type == 'GROUP_INPUT':
            if not parents:
                value = getattr(mod.properties.inputs, source.identifier, None)
                return (value, 'value') if value is not None and hasattr(value, 'value') else None
            tree, group = parents.pop()
            socket = next((s for s in group.inputs if s.identifier == source.identifier), None)
            if socket is None:
                return None
        else:
            return None
    return (socket, 'default_value') if hasattr(socket, 'default_value') else None


def selection_scope(node):
    selection = node.inputs.get('Selection')
    neutral = node.inputs.get('Neutral Selection')
    if (selection and selection.is_linked) or (neutral and neutral.is_linked):
        return -1
    return node.sheet_selection_body - 1


def selection_diagnostics(context, owner, modifier, path, name):
    holder, trees = None, []
    try:
        holder, trees = input_snapshot(context, owner, modifier, path, name)
        geometry = bpy.types.GeometrySet.from_evaluated_object(
            holder.evaluated_get(context.evaluated_depsgraph_get()))
        count = len(geometry.sheet_status)
        del geometry
        tree = trees[-1]
        node = tree.nodes[name]
        domain, _ = PICK_INPUTS[node.bl_idname]
        source = _geometry_output(tree)[1].links[0].from_socket
        points = tree.nodes.new('GeometryNodePoints')
        points.inputs['Count'].default_value = 1
        output = points.outputs['Points']
        attributes = []
        for index in range(count):
            for selection in ('Selection', 'Neutral Selection'):
                if selection not in node.inputs:
                    continue
                inspect = selection_inspector(tree, node, source, index, domain, selection)
                prefix = 'Body %d %s' % (index, selection)
                for socket_name in ('Selected Count', 'Lost Count'):
                    key = prefix + ' ' + socket_name
                    store = tree.nodes.new('GeometryNodeStoreNamedAttribute')
                    store.data_type, store.domain = 'INT', 'POINT'
                    store.inputs['Name'].default_value = key
                    tree.links.new(output, store.inputs['Geometry'])
                    tree.links.new(inspect.outputs[socket_name], store.inputs['Value'])
                    output = store.outputs['Geometry']
                    attributes.append(key)
        _, socket = _geometry_output(tree)
        tree.links.new(output, socket)
        context.view_layer.update()
        geometry = bpy.types.GeometrySet.from_evaluated_object(
            holder.evaluated_get(context.evaluated_depsgraph_get()))
        cloud = geometry.pointcloud
        return ['%s: %d' % (key, cloud.attributes[key].data[0].value) for key in attributes] if cloud else []
    finally:
        cleanup_snapshot(holder, trees)


def draw_controls(layout, context, ob, mod, tree, node, path):
    path_json = json.dumps(path)
    if hasattr(node, 'sheet_step'):
        op = layout.operator('node.sheet_rollback', text='Roll Back After Node', icon='LOOP_BACK')
        op.node, op.path, op.modifier = node.name, path_json, mod.name
    domain, _ = PICK_INPUTS.get(node.bl_idname, (None, None))
    if domain:
        selection = node.inputs.get('Selection')
        neutral = node.inputs.get('Neutral Selection')
        linked = bool((selection and selection.is_linked) or (neutral and neutral.is_linked))
        layout.label(text='Selection: Field connection' if linked else 'Selection: Stored tags / IDs',
                     icon='LINKED' if linked else 'RESTRICT_SELECT_OFF')
        layout.label(text='Stored references: %d; IDs: %d' %
                     (node.sheet_references_num, len(node.sheet_element_ids)))
        layout.prop(node, 'sheet_selection_body', text='Stored Body (0: all, 1: first)')
        if node.bl_idname == 'GeometryNodeSheetDraft' and not linked:
            layout.label(text='Pick the neutral face first, then add drafted faces', icon='INFO')
        if neutral:
            layout.label(text='Neutral Selection: ' + ('Field connection' if neutral.is_linked else
                                                       'First stored face'))
            if linked and not (selection.is_linked and neutral.is_linked):
                layout.label(text='Connect both selections; neutral needs exactly one face', icon='ERROR')
        row = layout.row(align=True)
        row.enabled = not linked
        for mode, label in (('SET', 'Pick ' + domain.title()), ('ADD', 'Add')):
            op = row.operator('surface.sheet_node_pick_input', text=label,
                              icon='EDGESEL' if domain == 'EDGE' else 'FACESEL')
            op.node, op.path, op.modifier, op.mode = node.name, path_json, mod.name, mode
            op.body_index = max(0, node.sheet_selection_body - 1)
        if linked:
            layout.label(text='Disconnect Selection to use manual picks', icon='INFO')
    for socket in node.inputs:
        if socket.hide or socket.type == 'GEOMETRY' or not hasattr(socket, 'default_value'):
            continue
        if socket.name in ('Selection', 'Neutral Selection'):
            continue
        if socket.is_linked:
            source = socket.links[0].from_socket
            resolved = parameter_source(mod, tree, path, socket)
            if resolved:
                layout.prop(*resolved, text=socket.name)
            else:
                layout.label(text='%s: %s' % (socket.name, source.node.label or source.node.name), icon='LINKED')
            continue
        options = OPTIONS.get(socket.name) if socket.type == 'INT' else None
        if options:
            index = socket.default_value
            label = options[index] if 0 <= index < len(options) else str(index)
            row = layout.row(align=True)
            row.label(text=socket.name)
            op = row.operator('node.sheet_option', text=label, icon='DOWNARROW_HLT')
            op.node, op.path, op.modifier, op.socket = node.name, path_json, mod.name, socket.identifier
        else:
            layout.prop(socket, 'default_value', text=socket.name)
    row = layout.row(align=True)
    op = row.operator('node.sheet_preview', text='Preview Input', icon='HIDE_OFF')
    op.node, op.path, op.modifier = node.name, path_json, mod.name
    for socket in node.outputs:
        if socket.type == 'GEOMETRY':
            op = layout.operator('node.sheet_preview', text='Preview ' + socket.name, icon='HIDE_OFF')
            op.node, op.path, op.modifier = node.name, path_json, mod.name
            op.input, op.output = False, socket.identifier
            op = layout.operator('node.sheet_output_objects', text='Create Objects: ' + socket.name,
                                 icon='OUTLINER_OB_SURFACE')
            op.node, op.path, op.modifier = node.name, path_json, mod.name
            op.output = socket.identifier
    if sum(s.type == 'GEOMETRY' and not s.is_unavailable for s in node.outputs) > 1:
        op = layout.operator('node.sheet_output_objects', text='Create All Geometry Results',
                             icon='OUTLINER_COLLECTION')
        op.node, op.path, op.modifier = node.name, path_json, mod.name
        op.all_outputs = True
    if domain:
        op = layout.operator('node.sheet_preview', text='Highlight Selection', icon='RESTRICT_SELECT_OFF')
        op.node, op.path, op.modifier = node.name, path_json, mod.name
        op.input, op.selected = True, True
        op.body_index = selection_scope(node)
        if neutral:
            op = layout.operator('node.sheet_preview', text='Highlight Neutral Face', icon='FACESEL')
            op.node, op.path, op.modifier = node.name, path_json, mod.name
            op.input, op.selected = True, True
            op.body_index, op.selection_name = selection_scope(node), 'Neutral Selection'
    op = layout.operator('node.sheet_diagnostics', text='Refresh Diagnostics', icon='INFO')
    op.node, op.path, op.modifier = node.name, path_json, mod.name
    diagnostic = ob.get('sheet_node_diagnostic_' + '/'.join((*path, node.name)))
    if diagnostic:
        for line in diagnostic.split('\n'):
            layout.label(text=line)


class SheetTarget:
    node: StringProperty(name='Node')
    path: StringProperty(name='Group Path', default='[]')
    modifier: StringProperty(name='Modifier')


class NODE_OT_sheet_rollback(SheetTarget, Operator):
    bl_idname = 'node.sheet_rollback'
    bl_label = 'Roll Back Sheet Node Path'
    bl_description = 'Roll back this group instance and downstream parent nodes; isolate shared groups'
    bl_options = {'REGISTER', 'UNDO'}
    clear: BoolProperty(name='Clear Rollback')

    def execute(self, context):
        if self.clear:
            return bpy.ops.surface.sheet_node_rollback(clear=True)
        mod, _, _, parts = find_node(context.object, self.path, self.node, self.modifier)
        if mod.node_group.users > 1:
            mod.node_group = mod.node_group.copy()
        tree = mod.node_group
        for part in parts:
            group = tree.nodes[part]
            if group.node_tree.users > 1:
                group.node_tree = group.node_tree.copy()
            tree = group.node_tree
        return bpy.ops.surface.sheet_node_rollback(node=self.node, node_tree=tree.name)


def option_items(self, context):
    _, _, node, _ = find_node(context.object, self.path, self.node, self.modifier)
    socket = node.inputs[self.socket]
    return _OPTION_ITEMS[socket.name]


_OPTION_ITEMS = {name: [(str(i), text, text) for i, text in enumerate(items)]
                 for name, items in OPTIONS.items()}


class NODE_OT_sheet_option(SheetTarget, Operator):
    bl_idname = 'node.sheet_option'
    bl_label = 'Sheet Parameter'
    bl_options = {'REGISTER', 'UNDO'}
    socket: StringProperty()
    value: EnumProperty(name='Option', items=option_items)

    def invoke(self, context, event):
        _, _, node, _ = find_node(context.object, self.path, self.node, self.modifier)
        self.value = str(node.inputs[self.socket].default_value)
        return context.window_manager.invoke_props_dialog(self, width=300)

    def execute(self, context):
        _, _, node, _ = find_node(context.object, self.path, self.node, self.modifier)
        socket = node.inputs[self.socket]
        if socket.is_linked:
            self.report({'ERROR'}, 'The parameter is connected; edit its source')
            return {'CANCELLED'}
        socket.default_value = int(self.value)
        return {'FINISHED'}


class NODE_OT_sheet_preview(SheetTarget, Operator):
    bl_idname = 'node.sheet_preview'
    bl_label = 'Inspect Sheet Node'
    bl_description = 'Evaluate a private copy of this group path; leave the model and graph unchanged'
    bl_options = {'REGISTER', 'UNDO'}
    input: BoolProperty(name='Input', default=True)
    selected: BoolProperty(name='Selection Only')
    body_index: IntProperty(name='Body Index', default=-1, min=-1)
    output: StringProperty(name='Output')
    selection_name: StringProperty(name='Selection Socket', default='Selection')

    def execute(self, context):
        owner = context.object
        modifier = self.modifier or sheet_modifier(owner).name
        holder, trees = None, []
        try:
            holder, trees = input_snapshot(context, owner, self.modifier, self.path, self.node,
                                           input=self.input, selected=self.selected,
                                           body_index=self.body_index, output=self.output,
                                           selection_name=self.selection_name)
            depsgraph = context.evaluated_depsgraph_get()
            evaluated = holder.evaluated_get(depsgraph)
            geometry = bpy.types.GeometrySet.from_evaluated_object(evaluated)
            warnings = [w.message for w in holder.modifiers[modifier].node_warnings]
            body_count = len(geometry.sheets)
            logical_count = sum(len(cu.sheet_faces) for cu, _ in geometry.sheets)
            if body_count:
                # A Mesh object carrying an exact Sheet component has no ordinary Mesh
                # component. Tessellate only the private graph used for display.
                root = trees[0]
                _, socket = _geometry_output(root)
                source = socket.links[0].from_socket
                mesh = root.nodes.new('GeometryNodeSheetToMesh')
                root.links.new(source, mesh.inputs['Sheet'])
                root.links.new(mesh.outputs['Mesh'], socket)
                context.view_layer.update()
                evaluated = holder.evaluated_get(context.evaluated_depsgraph_get())
                geometry = bpy.types.GeometrySet.from_evaluated_object(evaluated)
            clear_previews(owner)
            if geometry.curves is not None:
                data = geometry.curves.copy()
                count = len(data.curves)
            elif geometry.pointcloud is not None:
                data = geometry.pointcloud.copy()
                count = len(data.points)
            else:
                data = (geometry.mesh.copy() if geometry.mesh is not None else
                        bpy.data.meshes.new('Empty Sheet Preview'))
                count = len(data.polygons)
            ob = bpy.data.objects.new('Sheet Preview: ' + self.node, data)
            context.collection.objects.link(ob)
            ob.matrix_world = owner.matrix_world
            ob['sheet_preview_owner'] = owner.name
            ob['sheet_preview_count'] = count
            logical_count = logical_count if body_count else count
            ob['sheet_preview_selected_count'] = logical_count if self.selected else 0
            ob['sheet_preview_warnings'] = '\n'.join(warnings)
            ob.hide_render = True
            ob.show_in_front = True
            ob.display_type = 'WIRE' if self.selected else 'SOLID'
            ob.color = (1.0, 0.35, 0.04, 1.0) if self.selected else (0.2, 0.65, 1.0, 1.0)
            self.report({'WARNING'} if warnings else {'INFO'},
                        '%d bodies, %d preview elements%s' %
                        (body_count, logical_count, ': ' + '; '.join(warnings) if warnings else ''))
            return {'FINISHED'}
        except (ValueError, RuntimeError, StopIteration) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            cleanup_snapshot(holder, trees)


class NODE_OT_sheet_output_objects(SheetTarget, Operator):
    bl_idname = 'node.sheet_output_objects'
    bl_label = 'Create Sheet Result Objects'
    bl_description = 'Create independent editable objects from a named geometry output, including exact Sheet data'
    bl_options = {'REGISTER', 'UNDO'}
    output: StringProperty(name='Output')
    all_outputs: BoolProperty(name='All Geometry Outputs', default=False)

    def execute(self, context):
        owner = context.object
        holder, trees, created, copied_data = None, [], [], []
        try:
            _, _, node, _ = find_node(owner, self.path, self.node, self.modifier)
            outputs = [s.identifier for s in node.outputs if s.type == 'GEOMETRY' and not s.is_unavailable]
            if not self.all_outputs:
                outputs = [self.output or next(iter(outputs), '')]
            if not outputs or not outputs[0]:
                raise ValueError('The node has no geometry output')

            def add(data, matrix, name, metadata=None):
                copied_data.append(data)
                if metadata is not None:
                    if not metadata:
                        raise ValueError('This output contains unsupported attribute data')
                    data['sheet_gn_data'] = metadata
                ob = bpy.data.objects.new(name, data)
                created.append(ob)
                context.collection.objects.link(ob)
                ob.matrix_world = matrix
                ob['sheet_result_source'] = owner.name
                ob['sheet_result_node_path'] = '/'.join((*json.loads(self.path), self.node))
                return ob

            for output in outputs:
                holder, trees = input_snapshot(context, owner, self.modifier, self.path, self.node,
                                               input=False, output=output)
                root = trees[0]
                _, socket = _geometry_output(root)
                realize = root.nodes.new('GeometryNodeRealizeInstances')
                root.links.new(socket.links[0].from_socket, realize.inputs['Geometry'])
                # Protect the graph result from the Surface host's final display tessellation.
                # A private geometry reference also retains genuine mixed Mesh outputs.
                wrap = root.nodes.new('GeometryNodeGeometryToInstance')
                root.links.new(realize.outputs['Geometry'], wrap.inputs['Geometry'])
                root.links.new(wrap.outputs['Instances'], socket)
                context.view_layer.update()
                evaluated = holder.evaluated_get(context.evaluated_depsgraph_get())
                container = bpy.types.GeometrySet.from_evaluated_object(evaluated)
                references = container.instance_references()
                if len(references) != 1 or not isinstance(references[0], bpy.types.GeometrySet):
                    raise ValueError('The private result reference could not be evaluated')
                geometry = references[0]
                label = '%s / %s' % (node.label or node.name, output)
                metadata = geometry.sheet_metadata
                for index, (curve, transform) in enumerate(geometry.sheets):
                    add(curve.copy(), owner.matrix_world @ transform, '%s %d' % (label, index + 1), metadata[index])
                if geometry.sketch:
                    curve, transform, _ = geometry.sketch
                    add(curve.copy(), owner.matrix_world @ transform, label + ' Sketch')
                for name in ('mesh', 'curves', 'pointcloud'):
                    data = getattr(geometry, name)
                    if data is not None:
                        add(data.copy(), owner.matrix_world, label + ' ' + name.title())
                cleanup_snapshot(holder, trees)
                holder, trees = None, []
            if not created:
                raise ValueError('The selected output is empty')
            for ob in context.selected_objects:
                ob.select_set(False)
            for ob in created:
                ob.select_set(True)
            context.view_layer.objects.active = created[0]
            self.report({'INFO'}, '%d editable result objects created' % len(created))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            for ob in created:
                bpy.data.objects.remove(ob, do_unlink=True)
            for data in copied_data:
                if data.users == 0:
                    bpy.data.batch_remove(ids=(data,))
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            cleanup_snapshot(holder, trees)


class NODE_OT_sheet_preview_clear(Operator):
    bl_idname = 'node.sheet_preview_clear'
    bl_label = 'Clear Sheet Preview'
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        clear_previews(context.object)
        return {'FINISHED'}


class NODE_OT_sheet_conversion_report(Operator):
    bl_idname = 'node.sheet_conversion_report'
    bl_label = 'Open Sheet Conversion Report'

    def execute(self, context):
        name = context.object.get('sheet_conversion_report', '')
        report = bpy.data.texts.get(name)
        if report is None or context.area is None:
            return {'CANCELLED'}
        context.area.type = 'TEXT_EDITOR'
        context.area.spaces.active.text = report
        return {'FINISHED'}


class NODE_OT_sheet_diagnostics(SheetTarget, Operator):
    bl_idname = 'node.sheet_diagnostics'
    bl_label = 'Refresh Sheet Diagnostics'
    bl_description = 'Evaluate scalar diagnostics and node warnings on a private copy of this group path'

    def execute(self, context):
        holder, trees = None, []
        modifier = self.modifier or sheet_modifier(context.object).name
        try:
            _, _, original, _ = find_node(context.object, self.path, self.node, modifier)
            holder, trees = input_snapshot(context, context.object, self.modifier,
                                           self.path, self.node,
                                           input=not any(s.type == 'GEOMETRY' for s in original.outputs))
            evaluated = holder.evaluated_get(context.evaluated_depsgraph_get())
            inspected = bpy.types.GeometrySet.from_evaluated_object(evaluated)
            lines = ['Last inspection (refresh after changes):']
            for index, status in enumerate(inspected.sheet_status):
                state = 'Skipped' if status['skipped'] else ('Success' if status['success'] else 'Failed')
                lines.append('Body %d: %s; input %d, tool %d%s' %
                             (index, state, status['input_index'], status['tool_index'],
                              '; ' + status['error'] if status['error'] else ''))
            tree = trees[-1]
            node = tree.nodes[self.node]
            points = tree.nodes.new('GeometryNodePoints')
            points.inputs['Count'].default_value = 1
            geometry = points.outputs['Points']
            names = []
            for socket in node.outputs:
                if socket.type not in {'INT', 'VALUE', 'BOOLEAN', 'VECTOR'} or socket.is_unavailable:
                    continue
                # Only scalar diagnostics: generic Sheet fields need Sheet Inspect's context.
                if socket.name not in {'Count', 'Selected Count', 'Lost Count', 'Ambiguous Count',
                                       'Compatible', 'Body Count', 'Success', 'Skipped',
                                       'Input Index', 'Tool Index', 'New Edge Count', 'Seat Count',
                                       'Seated Count', 'Failed Count', 'Volume', 'Area',
                                       'Volume Valid', 'Area Valid', 'Edge Count', 'Face Count',
                                       'Vertex Count', 'Is Closed', 'Sum', 'Mean', 'Min', 'Max',
                                       'Centroid', 'Centroid Valid', 'Area Centroid',
                                       'Area Centroid Valid', 'Valid', 'Carrier Valid',
                                       'Inside Trim', 'Curvature Valid', 'Directions Valid',
                                       'Approximate', 'Inside', 'On Boundary', 'Face ID',
                                       'Body Index', 'Distance', 'Domain Min', 'Domain Max',
                                       'Position', 'Normal', 'UV', 'Minimum Curvature',
                                       'Maximum Curvature', 'Gaussian', 'Group Count',
                                       'Failed Groups', 'Pair Count', 'Branch Count',
                                       'Maximum Residual', 'Status', 'Rail Count',
                                       'Position Deviation', 'Normal Angle', 'Curvature Deviation',
                                       'Curvature Rate Deviation', 'Level', 'Passed',
                                       'Quantization Floor', 'Sample Count'}:
                    continue
                store = tree.nodes.new('GeometryNodeStoreNamedAttribute')
                store.data_type = {'INT': 'INT', 'VALUE': 'FLOAT', 'BOOLEAN': 'BOOLEAN',
                                   'VECTOR': 'FLOAT_VECTOR'}[socket.type]
                store.domain = 'POINT'
                store.inputs['Name'].default_value = socket.name
                tree.links.new(geometry, store.inputs['Geometry'])
                tree.links.new(socket, store.inputs['Value'])
                geometry = store.outputs['Geometry']
                names.append(socket.name)
            _, out = _geometry_output(tree)
            tree.links.new(geometry, out)
            context.view_layer.update()
            evaluated = holder.evaluated_get(context.evaluated_depsgraph_get())
            result = bpy.types.GeometrySet.from_evaluated_object(evaluated)
            if result.pointcloud:
                for name in names:
                    attribute = result.pointcloud.attributes.get(name)
                    if attribute and len(attribute.data):
                        item = attribute.data[0]
                        value = tuple(item.vector) if hasattr(item, 'vector') else item.value
                        lines.append('%s: %s' % (name, value))
            for warning in holder.modifiers[modifier].node_warnings:
                lines.append(warning.message)
            if original.bl_idname in PICK_INPUTS:
                lines.extend(selection_diagnostics(context, context.object, modifier, self.path, self.node))
            if len(lines) == 1:
                lines.append('Use Sheet Inspect for logical-domain selection and value fields')
            context.object['sheet_node_diagnostic_' + '/'.join((*json.loads(self.path), self.node))] = '\n'.join(lines)
            self.report({'INFO'}, '; '.join(lines[1:]))
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        finally:
            cleanup_snapshot(holder, trees)


class SURFACE_OT_sheet_node_pick_input(SheetTarget, Operator):
    bl_idname = 'surface.sheet_node_pick_input'
    bl_label = 'Pick on Sheet Node Input'
    bl_description = 'Click an element on this node input; Escape cancels without changing selection'
    bl_options = {'REGISTER', 'UNDO'}
    mode: EnumProperty(items=(('SET', 'Set', ''), ('ADD', 'Add', '')))
    body_index: IntProperty(name='Body Index', min=0)

    def invoke(self, context, event):
        self._holder, self._trees = None, []
        self._owner = context.object
        try:
            _, tree, node, _ = find_node(self._owner, self.path, self.node, self.modifier)
            self._domain = PICK_INPUTS[node.bl_idname][0]
            if node.inputs.get('Selection') and node.inputs['Selection'].is_linked:
                raise ValueError('Selection is connected; disconnect it to use manual picks')
            self._tree_name = tree.name
            self._holder, self._trees = input_snapshot(
                context, self._owner, self.modifier, self.path, self.node)
            bpy.ops.node.sheet_preview(node=self.node, path=self.path, modifier=self.modifier,
                                       input=True)
            context.window_manager.modal_handler_add(self)
            context.workspace.status_text_set('Click an input %s; Escape cancels' % self._domain.lower())
            return {'RUNNING_MODAL'}
        except (ValueError, RuntimeError, KeyError) as exc:
            cleanup_snapshot(self._holder, self._trees)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}

    def modal(self, context, event):
        if event.type in {'ESC', 'RIGHTMOUSE'}:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type == 'LEFTMOUSE' and event.value == 'PRESS':
            area = next((a for a in context.screen.areas if a.type == 'VIEW_3D' and
                         a.x <= event.mouse_x < a.x + a.width and
                         a.y <= event.mouse_y < a.y + a.height), None)
            if area is None:
                return {'RUNNING_MODAL'}
            region = next(r for r in area.regions if r.type == 'WINDOW')
            with context.temp_override(area=area, region=region):
                result = bpy.ops.surface.sheet_node_pick(
                    'INVOKE_DEFAULT', node=self.node, node_tree=self._tree_name,
                    source_object=self._holder.name, element=self._domain,
                    body_index=self.body_index, mode=self.mode)
            self.cancel(context)
            return result
        return {'PASS_THROUGH'}

    def cancel(self, context):
        cleanup_snapshot(self._holder, self._trees)
        self._holder, self._trees = None, []
        clear_previews(self._owner)
        context.workspace.status_text_set(None)


def gizmo_frame(tree, node):
    """Use the consumer input and live selection, independently for each group instance."""
    frame = next((n for n in tree.nodes if n.bl_idname == 'GeometryNodeSheetGizmoFrame' and
                  n.get('sheet_frame_source') == node.identifier), None)
    if frame is None:
        frame = tree.nodes.new('GeometryNodeSheetGizmoFrame')
        frame['sheet_frame_source'] = node.identifier
        frame.location = (node.location.x - 240, node.location.y - 400)
    frame.label = 'Current selection: ' + (node.label or node.name)
    for socket in frame.inputs:
        for link in list(socket.links):
            tree.links.remove(link)
    frame.inputs['Source Node'].default_value = node.identifier
    frame.inputs['Geometry Socket'].default_value = ''
    frame.inputs['Use Selection'].default_value = node.bl_idname in PICK_INPUTS
    if node.bl_idname in PICK_INPUTS:
        domain, input_name = PICK_INPUTS[node.bl_idname]
        frame.inputs['Source Node'].default_value = node.identifier
        frame.inputs['Domain'].default_value = domain.title()
        selection_name = 'Neutral Selection' if node.bl_idname == 'GeometryNodeSheetDraft' else 'Selection'
        frame.inputs['Selection Socket'].default_value = selection_name
        selected = node.inputs.get(selection_name)
        if selected and selected.is_linked:
            tree.links.new(selected.links[0].from_socket, frame.inputs['Selection'])
        geometry = node.inputs.get(input_name)
        source = geometry.links[0].from_socket if geometry and geometry.is_linked else None
        if source:
            frame.inputs['Geometry Socket'].default_value = input_name
        else:
            target = node.inputs.get(input_name + ' Object')
            body = next((n for n in tree.nodes if n.get('sheet_frame_object') == node.identifier), None)
            if target and (target.is_linked or target.default_value):
                if body is None:
                    body = tree.nodes.new('GeometryNodeSheetBody')
                    body['sheet_frame_object'] = node.identifier
                for link in list(body.inputs['Object'].links):
                    tree.links.remove(link)
                if target.is_linked:
                    tree.links.new(target.links[0].from_socket, body.inputs['Object'])
                else:
                    body.inputs['Object'].default_value = target.default_value
                source = body.outputs['Sheet']
    else:
        frame.inputs['Domain'].default_value = 'Face'
        source = next((s for s in node.outputs if s.type == 'GEOMETRY'), None)
    if source is not None:
        tree.links.new(source, frame.inputs['Sheet'])
    consumer = next((s for s in node.outputs if s.type == 'GEOMETRY'), None)
    if consumer is not None:
        tree.links.new(consumer, frame.inputs['Consumer Result'])
    direction = next((node.inputs.get(name) for name in ('Move Direction', 'Direction', 'Drill Direction')
                      if node.inputs.get(name) is not None), None)
    frame.inputs['World Direction'].default_value = (0, 0, 0)
    frame.inputs['Direction Socket'].default_value = direction.identifier if direction is not None else ''
    if direction is not None:
        if direction.is_linked:
            tree.links.new(direction.links[0].from_socket, frame.inputs['World Direction'])
        else:
            frame.inputs['World Direction'].default_value = direction.default_value
    return frame


def add_gizmos(tree, node, path_label=''):
    """Native gizmos with automatic placement; re-running refreshes mirrored input wiring."""
    created = []
    frame = None
    output = next((s for s in node.outputs if s.type == 'GEOMETRY'), None)
    if output is None:
        return created
    for name in ('Radius', 'Depth', 'Distance', 'Thickness', 'Angle', 'Height'):
        socket = node.inputs.get(name)
        if socket is None or socket.type != 'VALUE':
            continue
        label = 'Sheet Gizmo: %s / %s' % (node.name, name)
        existing = next((n for n in tree.nodes if n.get('sheet_gizmo_socket') == socket.identifier and
                         (n.get('sheet_gizmo_source') == node.identifier or
                          ('sheet_gizmo_source' not in n and n.get('sheet_gizmo_node') == node.name))), None)
        # Keep driven sockets intact; a driver cannot be controlled by a value gizmo.
        driver_path = socket.path_from_id('default_value')
        if tree.animation_data and any(d.data_path == driver_path for d in tree.animation_data.drivers):
            continue
        if frame is None:
            frame = gizmo_frame(tree, node)
        if socket.is_linked:
            source = socket.links[0].from_socket
        else:
            value = tree.nodes.new('ShaderNodeValue')
            value.label = '%s: %s' % (node.label or node.name, name)
            value.outputs[0].default_value = socket.default_value
            value.location = (node.location.x - 200, node.location.y - 180 - len(created) * 100)
            tree.links.new(value.outputs[0], socket)
            source = value.outputs[0]
        gizmo = existing or tree.nodes.new('GeometryNodeGizmoDial' if name == 'Angle' else 'GeometryNodeGizmoLinear')
        gizmo.name = label
        gizmo['sheet_gizmo_node'] = node.name
        gizmo['sheet_gizmo_source'] = node.identifier
        gizmo['sheet_gizmo_socket'] = socket.identifier
        gizmo.label = '%s %s' % (node.label or node.name, name)
        gizmo.location = (node.location.x, node.location.y - 320 - len(created) * 150)
        # Native linear gizmos edit local lengths. Sheet parameters use world lengths.
        # Inverse evaluation of Multiply maps the drag back through the host scale.
        if name != 'Angle':
            scale = next((n for n in tree.nodes if n.get('sheet_gizmo_scale') == gizmo.identifier), None)
            if scale is None:
                scale = tree.nodes.new('ShaderNodeMath')
                scale.operation = 'MULTIPLY'
                scale['sheet_gizmo_scale'] = gizmo.identifier
            tree.links.new(source, scale.inputs[0])
            tree.links.new(frame.outputs['Value Scale'], scale.inputs[1])
            source = scale.outputs[0]
        for link in list(gizmo.inputs['Value'].links):
            tree.links.remove(link)
        tree.links.new(source, gizmo.inputs['Value'])
        tree.links.new(frame.outputs['Position'], gizmo.inputs['Position'])
        tree.links.new(frame.outputs['Direction'], gizmo.inputs['Up' if name == 'Angle' else 'Direction'])
        if name == 'Angle':
            gizmo.inputs['Screen Space'].default_value = False
        gate = next((n for n in tree.nodes if n.get('sheet_gizmo_gate') == gizmo.identifier), None)
        if gate is None:
            gate = tree.nodes.new('GeometryNodeSwitch')
            gate.input_type = 'GEOMETRY'
            gate['sheet_gizmo_gate'] = gizmo.identifier
            for link in list(gizmo.outputs['Transform'].links):
                destination = link.to_socket
                tree.links.remove(link)
                tree.links.new(gate.outputs[0], destination)
        tree.links.new(frame.outputs['Valid'], gate.inputs['Switch'])
        tree.links.new(gizmo.outputs['Transform'], gate.inputs['True'])
        if existing:
            continue
        # Branch before replacing links. The join keeps the native gizmo component alive.
        links = [link for link in output.links if link.to_node != frame]
        join = tree.nodes.new('GeometryNodeJoinGeometry')
        join.label = 'Sheet + Parameter Gizmo'
        join.location = (node.location.x + 200, node.location.y)
        tree.links.new(output, join.inputs['Geometry'])
        tree.links.new(gate.outputs[0], join.inputs['Geometry'])
        for link in links:
            destination = link.to_socket
            tree.links.remove(link)
            tree.links.new(join.outputs[0], destination)
        output = join.outputs[0]
        created.append(gizmo)
    return created


class NODE_OT_sheet_gizmos_add(SheetTarget, Operator):
    bl_idname = 'node.sheet_gizmos_add'
    bl_label = 'Add / Refresh Sheet Parameter Gizmos'
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        mod = sheet_modifier(context.object)
        if not mod:
            return {'CANCELLED'}
        count = 0
        if self.node:
            _, tree, node, path = find_node(context.object, self.path, self.node, self.modifier)
            targets = [(path, tree, node)]
        else:
            targets = [(p, t, n) for p, t, n in walk_nodes(mod.node_group)
                       if n.bl_idname.startswith('GeometryNodeSheet')]
        seen = set()
        for path, tree, node in targets:
            key = (tree.as_pointer(), node.as_pointer())
            if key not in seen:
                count += len(add_gizmos(tree, node))
                seen.add(key)
        self.report({'INFO'}, '%d parameter gizmos added; driven sockets kept' % count)
        return {'FINISHED'}


def warning_payload(source):
    return json.dumps(dict(path=json.loads(source.group_path), node=source.node_id,
                           tree=source.tree_session_uid, root=source.root_tree_session_uid,
                           exact=source.is_exact, type=source.type, message=source.message),
                      sort_keys=True)


def warning_target(mod, payload):
    """Validate a source against the current log and resolve stable IDs, never names."""
    if not any(warning_payload(source) == payload for source in mod.node_warning_sources):
        raise ValueError('The message is out of date; evaluate the graph again')
    source = json.loads(payload)
    tree = mod.node_group
    if not source['exact'] or tree is None or tree.session_uid != source['root']:
        raise ValueError('This message has no current exact group instance path')
    parents = []
    for identifier in source['path']:
        group = next((n for n in tree.nodes if n.identifier == identifier), None)
        if group is None or group.type != 'GROUP' or group.node_tree is None:
            raise ValueError('The source group instance no longer exists')
        parents.append((tree, group))
        tree = group.node_tree
    node = next((n for n in tree.nodes if n.identifier == source['node']), None)
    if tree.session_uid != source['tree'] or node is None:
        raise ValueError('The source tree or node has changed; evaluate the graph again')
    return parents, tree, node


class NODE_OT_sheet_warning_focus(Operator):
    bl_idname = 'node.sheet_warning_focus'
    bl_label = 'Show Message Source'
    bl_description = 'Open the exact group instance and select the node that reported this message'
    modifier: StringProperty()
    source: StringProperty()

    def execute(self, context):
        try:
            mod = context.object.modifiers.get(self.modifier)
            if mod is None or mod.type != 'NODES':
                raise ValueError('The geometry nodes modifier no longer exists')
            context.view_layer.update()
            parents, tree, node = warning_target(mod, self.source)
            area = context.area if context.area and context.area.type == 'NODE_EDITOR' else next(
                (a for a in context.screen.areas if a.type == 'NODE_EDITOR'), None)
            if area is None:
                area = next((a for a in context.screen.areas if a.type == 'PROPERTIES'), None)
                if area is None:
                    raise ValueError('Open a node editor to navigate to the message source')
                area.type = 'NODE_EDITOR'
            space = area.spaces.active
            space.tree_type = 'GeometryNodeTree'
            space.node_tree_sub_type = 'MODIFIER'
            space.pin = False
            region = next(r for r in area.regions if r.type == 'WINDOW')
            with context.temp_override(area=area, region=region):
                space.path.start(mod.node_group)
                for parent, group in parents:
                    parent.nodes.active = group
                    space.path.append(group.node_tree, node=group)
                for other in tree.nodes:
                    other.select = other == node
                tree.nodes.active = node
                bpy.ops.node.view_selected()
            area.tag_redraw()
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


def draw_warning_sources(layout, mod):
    sources = mod.node_warning_sources
    for source in sources:
        row = layout.row(align=True)
        row.label(text=source.message, icon='ERROR' if source.type == 'ERROR' else 'INFO')
        button = row.row(align=True)
        button.enabled = source.is_exact
        op = button.operator('node.sheet_warning_focus', text='', icon='NODE')
        op.modifier, op.source = mod.name, warning_payload(source)
    if not sources:
        for warning in mod.node_warnings:
            layout.label(text=warning.message, icon='ERROR')


class VIEW3D_PT_sheet_node_messages(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Sheet'
    bl_label = 'Node Messages'

    @classmethod
    def poll(cls, context):
        return sheet_modifier(context.object) is not None

    def draw(self, context):
        mod = sheet_modifier(context.object)
        draw_warning_sources(self.layout, mod)
        if not mod.node_warnings:
            self.layout.label(text='No evaluation messages', icon='CHECKMARK')


class NODE_OT_sheet_analysis_add(SheetTarget, Operator):
    bl_idname = 'node.sheet_analysis_add'
    bl_label = 'Analyze Sheet in Viewer'
    bl_description = 'Add a sampled curvature or zebra display branch to the current Sheet result'
    bl_options = {'REGISTER', 'UNDO'}
    mode: EnumProperty(items=(('Mean Curvature', 'Curvature', ''), ('Zebra', 'Zebra', ''),
                              ('Combs', 'Surface Combs', ''), ('Curve Combs', 'Curve Combs', '')))
    output: StringProperty(name='Geometry Output')

    def execute(self, context):
        created = []
        tree = None
        try:
            modifier = self.modifier
            if not modifier:
                candidate = sheet_modifier(context.object) or geometry_modifier(context.object)
                modifier = candidate.name if candidate else ''
            mod, tree, node, path = find_node(context.object, self.path, self.node, modifier)
            source = next((s for s in node.outputs if s.type == 'GEOMETRY' and
                           (not self.output or s.name == self.output)), None)
            if node.bl_idname == 'GeometryNodeSheetToMesh':
                source = node.inputs['Sheet'].links[0].from_socket if node.inputs['Sheet'].is_linked else None
            if source is None:
                raise ValueError('Select a connected Sheet geometry result to analyze')
            curve_mode = self.mode == 'Curve Combs'
            comb_mode = curve_mode or self.mode == 'Combs'
            analysis = tree.nodes.new('GeometryNodeSheetCurveAnalysis' if curve_mode else 'GeometryNodeSheetAnalysis')
            created.append(analysis)
            if not curve_mode:
                analysis.inputs['Mode'].default_value = 'Zebra' if self.mode == 'Zebra' else 'Mean Curvature'
            analysis.location = (node.location.x + 220, node.location.y - 360)
            tree.links.new(source, analysis.inputs['Curves' if curve_mode else 'Sheet'])
            viewer = tree.nodes.new('GeometryNodeViewer')
            created.append(viewer)
            for item in list(viewer.viewer_items):
                viewer.viewer_items.remove(item)
            viewer.viewer_items.new('GEOMETRY', 'Geometry')
            viewer.location = (analysis.location.x + 240, analysis.location.y)
            tree.links.new(analysis.outputs['Combs' if comb_mode else 'Display Mesh'],
                           viewer.inputs['Geometry'])
            if not comb_mode:
                viewer.domain = 'CORNER'
                viewer.viewer_items.new('RGBA', 'Analysis Color')
                tree.links.new(analysis.outputs['Color'], viewer.inputs['Analysis Color'])
            for other in tree.nodes:
                other.select = other == viewer
            tree.nodes.active = viewer
            area = context.area if context.area and context.area.type == 'NODE_EDITOR' else next(
                (a for a in context.screen.areas if a.type == 'NODE_EDITOR'), None)
            if area is not None:
                region = next(r for r in area.regions if r.type == 'WINDOW')
                with context.temp_override(area=area, region=region):
                    space = area.spaces.active
                    space.tree_type = 'GeometryNodeTree'
                    space.node_tree_sub_type = 'MODIFIER'
                    space.pin = False
                    space.path.start(mod.node_group)
                    parent = mod.node_group
                    for name in path:
                        group = parent.nodes[name]
                        parent.nodes.active = group
                        space.path.append(group.node_tree, node=group)
                        parent = group.node_tree
                    bpy.ops.node.activate_viewer()
            self.report({'INFO'}, 'Sampled analysis added; adjust Resolution and Range on Sheet Analysis')
            return {'FINISHED'}
        except (ValueError, RuntimeError, KeyError, TypeError) as exc:
            if tree:
                for item in reversed(created):
                    tree.nodes.remove(item)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class NODE_OT_sheet_cache_clear(Operator):
    bl_idname = 'node.sheet_cache_clear'
    bl_label = 'Clear Sheet Cache'
    modifier: StringProperty(name='Modifier')

    def execute(self, context):
        modifier = (context.object.modifiers.get(self.modifier) if self.modifier else
                    sheet_modifier(context.object))
        if modifier is None:
            return {'CANCELLED'}
        modifier.sheet_cache_clear()
        return {'FINISHED'}


class NODE_PT_sheet_controls(Panel):
    bl_space_type = 'NODE_EDITOR'
    bl_region_type = 'UI'
    bl_category = 'Node'
    bl_label = 'Sheet Controls'

    @classmethod
    def poll(cls, context):
        return context.space_data.tree_type == 'GeometryNodeTree' and active_target(context) is not None

    def draw(self, context):
        mod, tree, node, path = active_target(context)
        draw_controls(self.layout, context, context.object, mod, tree, node, path)
        op = self.layout.operator('node.sheet_gizmos_add', icon='GIZMO')
        op.node, op.path, op.modifier = node.name, json.dumps(path), mod.name
        row = self.layout.row(align=True)
        for mode, label in (('Mean Curvature', 'Curvature'), ('Zebra', 'Zebra'), ('Combs', 'Combs')):
            op = row.operator('node.sheet_analysis_add', text=label)
            op.node, op.path, op.modifier, op.mode = node.name, json.dumps(path), mod.name, mode
        op = self.layout.operator('node.sheet_analysis_add', text='Curve Curvature Combs')
        op.node, op.path, op.modifier, op.mode = node.name, json.dumps(path), mod.name, 'Curve Combs'
        self.layout.operator('node.sheet_preview_clear', icon='X')
        cache = self.layout.box()
        cache.prop(mod, 'sheet_cache_limit_mb')
        cache.label(text='%.2f MiB; %d results; %d hits / %d misses' %
                    (mod.sheet_cache_memory_mb, mod.sheet_cache_entries,
                     mod.sheet_cache_hits, mod.sheet_cache_misses))
        cache.label(text='Body evaluations: %.3f s total; %.3f s maximum' %
                    (mod.sheet_evaluation_seconds, mod.sheet_maximum_seconds))
        cache.label(text='Estimated payload peak: %.2f MiB' % mod.sheet_peak_memory_mb)
        cache.operator('node.sheet_cache_clear', icon='TRASH').modifier = mod.name
        draw_warning_sources(self.layout, mod)


classes = (
    NODE_OT_sheet_rollback,
    NODE_OT_sheet_option,
    NODE_OT_sheet_preview,
    NODE_OT_sheet_output_objects,
    NODE_OT_sheet_preview_clear,
    NODE_OT_sheet_conversion_report,
    NODE_OT_sheet_diagnostics,
    SURFACE_OT_sheet_node_pick_input,
    NODE_OT_sheet_gizmos_add,
    NODE_OT_sheet_warning_focus,
    NODE_OT_sheet_analysis_add,
    NODE_OT_sheet_cache_clear,
    VIEW3D_PT_sheet_node_messages,
    NODE_PT_sheet_controls,
)
