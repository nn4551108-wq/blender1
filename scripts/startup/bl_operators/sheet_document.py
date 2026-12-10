# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Sheet definitions stored independently of their managed modifier preview objects."""

from pathlib import Path

import bpy
from mathutils import Matrix
from bpy.props import StringProperty
from bpy.types import Operator, Panel
from bpy_extras.io_utils import ExportHelper, ImportHelper

from . import sheet_nodes as U


def document(context):
    mod = U.sheet_modifier(context.object)
    if mod:
        if mod.node_group.get('sheet_document_schema') == 1:
            return mod.node_group
        root = next((n.node_tree for n in mod.node_group.nodes if n.type == 'GROUP' and
                     n.get('sheet_document_root') and n.node_tree), None)
        if root and root.get('sheet_document_schema') == 1:
            return root
    return None


def geometry_output(tree, choice=''):
    sockets = [s for s in tree.interface.items_tree if s.item_type == 'SOCKET' and
               s.in_out == 'OUTPUT' and s.socket_type == 'NodeSocketGeometry' and
               (not choice or choice in {s.identifier, s.name})]
    if len(sockets) != 1:
        raise ValueError('Choose one named geometry output for the document preview')
    return sockets[0].identifier


def clone_definition(tree, created, copies=None, active=None):
    copies = {} if copies is None else copies
    active = set() if active is None else active
    if tree in active:
        raise ValueError('A recursive group cannot become a Sheet document')
    if tree in copies:
        return copies[tree]
    copy = tree.copy()
    created.append(copy)
    copy.use_fake_user = False
    copies[tree] = copy
    active.add(tree)
    for node in copy.nodes:
        if node.type == 'GROUP' and node.node_tree:
            node.node_tree = clone_definition(node.node_tree, created, copies, active)
    active.remove(tree)
    return copy


def mark_document(tree, context, owner=None, output='', modifier=None):
    tree['sheet_document_output'] = geometry_output(tree, output)
    tree['sheet_document_schema'] = 1
    tree['sheet_document_unit_scale'] = context.scene.unit_settings.scale_length
    tree['sheet_document_unit_system'] = context.scene.unit_settings.system
    tree['sheet_document_preview_matrix'] = [v for row in
                                             (owner.matrix_world if owner else Matrix.Identity(4)) for v in row]
    defaults = {}
    if modifier:
        for socket in tree.interface.items_tree:
            if socket.item_type != 'SOCKET' or socket.in_out != 'INPUT':
                continue
            if not hasattr(socket, 'default_value'):
                continue
            key = socket.identifier
            prop = getattr(modifier.properties.inputs, key, None)
            if prop is None:
                continue
            if hasattr(prop, 'type') and prop.type != 'VALUE':
                raise ValueError('Bind modifier attribute inputs explicitly before making a document')
            stored = getattr(prop, 'value', None)
            if stored is not None:
                if not isinstance(stored, (bool, int, float, str, bpy.types.ID)):
                    stored = list(stored)
                defaults[key] = stored
    tree['sheet_document_inputs'] = defaults
    tree.use_fake_user = True
    return tree


def check_document_inputs(tree):
    for _, _, node in U.walk_nodes(tree):
        if node.bl_idname == 'GeometryNodeSheetBody':
            socket = node.inputs['Object']
            if not socket.is_linked and socket.default_value is None:
                raise ValueError('Bind each Sheet Body to an explicit source object before saving a document')
    if any(n.type == 'GROUP_INPUT' and any(s.type == 'GEOMETRY' and s.is_linked for s in n.outputs)
           for n in tree.nodes):
        raise ValueError('Bind the root geometry inputs to explicit sources before saving a document')


def select_document(groups, definition=''):
    """Prefer a scene's actual preview definition over unused earlier versions."""
    documents = [tree for tree in groups if tree and tree.get('sheet_document_schema') == 1]
    if definition:
        matches = [tree for tree in documents if tree.name == definition]
    else:
        referenced = {node.node_tree for tree in groups if tree for node in tree.nodes
                      if node.type == 'GROUP' and node.get('sheet_document_root') and
                      node.node_tree in documents}
        matches = list(referenced) if referenced else documents
    if len(matches) == 1:
        return matches[0]
    if not documents:
        raise ValueError('No Sheet document definition in this file; use File > Open for an ordinary scene')
    available = ', '.join(sorted(tree.name for tree in matches or documents))
    if definition and not matches:
        raise ValueError('Sheet document definition not found: ' + definition + '. Available: ' + available)
    raise ValueError('Several Sheet document definitions: ' + available +
                     '. Set Definition in the file browser to choose one')


def preview(context, tree):
    """The definition is the document; this disposable object supplies Blender's GN evaluator."""
    mesh = bpy.data.meshes.new(tree.name + ' / Preview')
    owner = bpy.data.objects.new(tree.name + ' / Preview', mesh)
    wrapper = bpy.data.node_groups.new(tree.name + ' / Preview Host', 'GeometryNodeTree')
    try:
        context.collection.objects.link(owner)
        values = tree.get('sheet_document_preview_matrix', [])
        if len(values) == 16:
            owner.matrix_world = Matrix([values[i:i + 4] for i in range(0, 16, 4)])
        wrapper.interface.new_socket('Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
        out = wrapper.nodes.new('NodeGroupOutput')
        group = wrapper.nodes.new('GeometryNodeGroup')
        group.node_tree = tree
        group['sheet_document_root'] = True
        group.location = (-500, 0)
        choice = geometry_output(tree, tree.get('sheet_document_output', ''))
        source = next((s for s in group.outputs if s.identifier == choice), None)
        if source is None:
            raise ValueError('A Sheet document needs a geometry output')
        for key, value in tree.get('sheet_document_inputs', {}).items():
            socket = next((s for s in group.inputs if s.identifier == key), None)
            if socket is not None and hasattr(socket, 'default_value'):
                socket.default_value = value
        # Keep exact geometry and add display faces for Mesh preview hosts.
        conversion = wrapper.nodes.new('GeometryNodeSheetToMesh')
        conversion.location = (-250, -160)
        join = wrapper.nodes.new('GeometryNodeJoinGeometry')
        join.location = (0, 0)
        wrapper.links.new(source, conversion.inputs['Sheet'])
        wrapper.links.new(source, join.inputs['Geometry'])
        wrapper.links.new(conversion.outputs['Mesh'], join.inputs['Geometry'])
        wrapper.links.new(join.outputs[0], out.inputs[0])
        mod = owner.modifiers.new('Sheet Document Preview', 'NODES')
        mod.node_group = wrapper
        owner['sheet_document_preview'] = True
        for ob in context.selected_objects:
            ob.select_set(False)
        owner.select_set(True)
        context.view_layer.objects.active = owner
        wrapper.nodes.active = group
        return owner
    except Exception:
        bpy.data.objects.remove(owner, do_unlink=True)
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
        if wrapper.users == 0:
            bpy.data.node_groups.remove(wrapper)
        raise


class NODE_OT_sheet_document_new(Operator):
    bl_idname = 'node.sheet_document_new'
    bl_label = 'New Sheet Document'
    bl_options = {'REGISTER', 'UNDO'}
    name: StringProperty(name='Name', default='Sheet Document')

    def execute(self, context):
        tree = bpy.data.node_groups.new(self.name, 'GeometryNodeTree')
        try:
            tree.interface.new_socket('Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
            tree.nodes.new('NodeGroupOutput')
            mark_document(tree, context)
            preview(context, tree)
            return {'FINISHED'}
        except (ValueError, RuntimeError, TypeError) as exc:
            bpy.data.node_groups.remove(tree)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class NODE_OT_sheet_document_adopt(Operator):
    bl_idname = 'node.sheet_document_adopt'
    bl_label = 'Make Sheet Document'
    bl_description = 'Copy the current graph as an independent definition and create its preview host'
    bl_options = {'REGISTER', 'UNDO'}
    output: StringProperty(name='Preview Output', description='Required for several geometry outputs')

    def execute(self, context):
        mod = U.sheet_modifier(context.object)
        if mod is None:
            self.report({'ERROR'}, 'Select a Sheet graph to make into a document')
            return {'CANCELLED'}
        created = []
        try:
            check_document_inputs(mod.node_group)
            tree = clone_definition(mod.node_group, created)
            tree = mark_document(tree, context, context.object, self.output, mod)
            tree.name = mod.node_group.name + ' / Document'
            preview(context, tree)
            return {'FINISHED'}
        except (ValueError, RuntimeError, TypeError) as exc:
            bpy.data.batch_remove(created)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class NODE_OT_sheet_document_save(Operator, ExportHelper):
    bl_idname = 'node.sheet_document_save'
    bl_label = 'Save Sheet Document'
    bl_description = 'Save the definition and referenced data in a standalone Blender library'
    filename_ext = '.blend'
    filter_glob: StringProperty(default='*.blend', options={'HIDDEN'})

    def execute(self, context):
        tree = document(context)
        if tree is None:
            self.report({'ERROR'}, 'Select a Sheet document preview')
            return {'CANCELLED'}
        try:
            check_document_inputs(tree)
            target = Path(self.filepath).resolve()
            if not self.filepath or (bpy.data.filepath and target == Path(bpy.data.filepath).resolve()):
                raise ValueError('Choose a separate file for the Sheet definition')
            bpy.data.libraries.write(str(target), {tree}, path_remap='RELATIVE_ALL', fake_user=True, compress=True)
            self.report({'INFO'}, 'Saved Sheet definition and its dependencies')
            return {'FINISHED'}
        except (ValueError, RuntimeError, OSError, TypeError) as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class NODE_OT_sheet_document_open(Operator, ImportHelper):
    bl_idname = 'node.sheet_document_open'
    bl_label = 'Open Sheet Document'
    bl_options = {'REGISTER', 'UNDO'}
    filename_ext = '.blend'
    filter_glob: StringProperty(default='*.blend', options={'HIDDEN'})
    definition: StringProperty(name='Definition', description='Required when the library contains several documents')

    def execute(self, context):
        before = set(bpy.data.user_map())
        try:
            path = Path(self.filepath).resolve()
            if bpy.data.filepath and path == Path(bpy.data.filepath).resolve():
                # Opening a definition library with File > Open already loaded its IDs. Blender
                # cannot append the current file to itself; create its managed preview directly.
                tree = select_document(list(bpy.data.node_groups), self.definition)
            else:
                # Names can change when appended alongside existing data. Select an explicit
                # library name before loading, then select by graph role when no name was given.
                with bpy.data.libraries.load(str(path), link=False) as (source, target):
                    if self.definition and self.definition not in source.node_groups:
                        raise ValueError('Sheet document definition not found: ' + self.definition)
                    names = [n for n in source.node_groups if not self.definition or n == self.definition]
                    target.node_groups = names
                loaded = [t for t in target.node_groups if t]
                tree = select_document(loaded)
            check_document_inputs(tree)
            scale = tree.get('sheet_document_unit_scale', 1.0)
            if abs(scale - context.scene.unit_settings.scale_length) > 1e-12:
                raise ValueError('Document unit scale differs from this scene; match scene units before opening')
            preview(context, tree)
            self.report({'INFO'}, 'Loaded Sheet definition and created its preview')
            return {'FINISHED'}
        except (ValueError, RuntimeError, OSError, TypeError) as exc:
            added = set(bpy.data.user_map()) - before
            if added:
                bpy.data.batch_remove(added)
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}


class VIEW3D_PT_sheet_documents(Panel):
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Sheet'
    bl_label = 'Documents'

    def draw(self, context):
        self.layout.operator('node.sheet_document_new')
        self.layout.operator('node.sheet_document_open')
        if U.sheet_modifier(context.object):
            self.layout.operator('node.sheet_document_adopt')
        if document(context):
            self.layout.operator('node.sheet_document_save')


classes = (NODE_OT_sheet_document_new, NODE_OT_sheet_document_adopt, NODE_OT_sheet_document_save,
           NODE_OT_sheet_document_open, VIEW3D_PT_sheet_documents)
