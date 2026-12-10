# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Native field graph's small visual editor; apply validates the complete graph in C++."""

import copy
import json
import uuid

import bpy
from bpy.props import EnumProperty, FloatProperty, StringProperty
from bpy.types import Menu, Node, NodeSocket, NodeTree, Operator, Panel

from . import tpms_implicit as core

TREE = 'TPMSImplicitNodeTree'
NODE = 'TPMSImplicitFieldNode'
OUTPUT = 'TPMSImplicitOutputNode'


class TPMSImplicitNodeTree(NodeTree):
    bl_idname = TREE
    bl_label = 'TPMS 隐式场图'
    bl_icon = 'NODETREE'

    owner_id: StringProperty()
    graph_json: StringProperty()
    source_graph: StringProperty()
    minimum_feature_mm: FloatProperty(name='最小目标特征 mm', default=0.1, min=0.000001)


class TPMSImplicitFieldSocket(NodeSocket):
    bl_idname = 'TPMSImplicitFieldSocket'
    bl_label = 'Typed Field'

    field_type: StringProperty(default='SCALAR')

    def draw(self, context, layout, node, text):
        layout.label(text=text + ' · ' + self.field_type)

    def draw_color(self, context, node):
        return {'SCALAR': (0.65, 0.65, 0.65, 1), 'LENGTH': (0.15, 0.65, 0.85, 1),
                'DISTANCE': (0.15, 0.65, 0.85, 1), 'REGION': (0.25, 0.8, 0.35, 1),
                'VECTOR': (0.5, 0.3, 0.8, 1)}.get(self.field_type, (0.9, 0.5, 0.2, 1))


class TPMSImplicitFieldNode(Node):
    bl_idname = NODE
    bl_label = '隐式场运算'

    specification: StringProperty()
    parameters: StringProperty(name='参数 JSON', default='[]')

    @classmethod
    def poll(cls, tree):
        return tree.bl_idname == TREE

    def draw_buttons(self, context, layout):
        if self.specification:
            spec = json.loads(self.specification)
            layout.label(text=spec['op'] + ' · ' + spec['type'])
            if spec['op'] not in {'GRID', 'MESH_DISTANCE', 'SKIN_MASK', 'LOOKUP'}:
                layout.prop(self, 'parameters', text='')
            else:
                layout.label(text='采样资源随设计快照保存')

    def copy(self, source):
        if self.specification:
            spec = json.loads(self.specification)
            spec['id'] = 'node_' + uuid.uuid4().hex[:12]
            self.specification = core.encode(spec)
            self.label = spec['id']


class TPMSImplicitOutputNode(Node):
    bl_idname = OUTPUT
    bl_label = '设计输出'

    @classmethod
    def poll(cls, tree):
        return tree.bl_idname == TREE

    def init(self, context):
        self.inputs.new('TPMSImplicitFieldSocket', 'Material / Field')


def owner(tree):
    return next((obj for obj in bpy.context.scene.objects if core.is_design(obj)
                 and core.runtime_key(obj) == tree.owner_id), None)


def add_node(tree, specification):
    n = tree.nodes.new(NODE)
    n.name = specification['id']
    n.label = specification['id']
    n.specification = core.encode(specification)
    n.parameters = core.encode(specification.get('parameters', []))
    n.width = 230
    for i, source in enumerate(specification['inputs']):
        n.inputs.new('TPMSImplicitFieldSocket', 'ABC'[i])
    n.outputs.new('TPMSImplicitFieldSocket', 'Field').field_type = specification['type']
    return n


def open_graph(obj):
    graph = core.read_graph(obj)
    tree = bpy.data.node_groups.new(obj.name + ' · Implicit Graph', TREE)
    tree.use_fake_user = True
    tree.owner_id = core.runtime_key(obj)
    tree.graph_json = obj[core.GRAPH_KEY]
    tree.source_graph = obj[core.GRAPH_KEY]
    tree.minimum_feature_mm = graph.get('minimum_feature', 0.1) * graph['millimeters_per_unit']
    nodes, levels = {}, {}
    specifications = {s['id']: s for s in graph['nodes']}

    def level(identifier):
        if identifier not in levels:
            levels[identifier] = 1 + max((level(x) for x in specifications[identifier]['inputs']), default=-1)
        return levels[identifier]

    counts = {}
    for specification in graph['nodes']:
        n = add_node(tree, specification)
        column = level(specification['id'])
        row = counts.get(column, 0)
        counts[column] = row + 1
        n.location = (column * 310, -row * 190)
        nodes[specification['id']] = n
    for specification in graph['nodes']:
        for index, source in enumerate(specification['inputs']):
            socket = nodes[specification['id']].inputs[index]
            socket.field_type = specifications[source]['type']
            tree.links.new(nodes[source].outputs[0], socket)
    output = tree.nodes.new(OUTPUT)
    output.location = ((level(graph['root']) + 1) * 310, 0)
    tree.links.new(nodes[graph['root']].outputs[0], output.inputs[0])
    return tree


def graph_from_tree(tree):
    obj = owner(tree)
    if obj is None:
        raise ValueError('图所属设计已删除')
    if obj[core.GRAPH_KEY] != tree.source_graph:
        raise ValueError('设计已通过其他入口改变；请重新打开图，避免覆盖新参数')
    graph = json.loads(tree.graph_json)
    outputs = [n for n in tree.nodes if n.bl_idname == OUTPUT]
    if len(outputs) != 1 or len(outputs[0].inputs[0].links) != 1:
        raise ValueError('图需要一个已连接的设计输出')
    graph['root'] = json.loads(outputs[0].inputs[0].links[0].from_node.specification)['id']
    graph['nodes'] = []
    for n in tree.nodes:
        if n.bl_idname == OUTPUT:
            continue
        if n.bl_idname != NODE:
            raise ValueError('此编辑器仅接受有类型的隐式场节点')
        spec = json.loads(n.specification)
        spec['parameters'] = json.loads(n.parameters)
        spec['inputs'] = []
        for socket in n.inputs:
            if len(socket.links) != 1:
                raise ValueError(spec['id'] + ' 存在未连接输入')
            source = socket.links[0].from_node
            if source.bl_idname != NODE:
                raise ValueError('字段输入必须来自隐式场节点')
            spec['inputs'].append(json.loads(source.specification)['id'])
        graph['nodes'].append(spec)
    # Arbitrary wiring invalidates the regenerable material parameter contract.
    # Preserve it as ancestry; reporting it as the current settings would make
    # a later material edit silently undo the user's node changes.
    if 'material_contract' in graph:
        graph['material_ancestry'] = graph.pop('material_contract')
        graph['material_ancestry']['state'] = 'CUSTOM_GRAPH_EDIT_REQUIRES_INDEPENDENT_INSPECTION'
    graph.pop('nt2_settings', None)
    graph.pop('lattice_settings', None)
    graph.pop('network_contract', None)
    graph.pop('mapping_contract', None)
    graph.pop('template_binding', None)
    graph.pop('source_definition', None)
    from . import tpms_implicit_design
    tpms_implicit_design.validate_density_source(graph)
    graph['minimum_feature'] = tree.minimum_feature_mm / graph['millimeters_per_unit']
    graph['feature_basis'] = 'USER_DECLARED_AFTER_GRAPH_EDIT; independent material audit required'
    return obj, graph


def apply_graph(tree):
    obj, graph = graph_from_tree(tree)
    previous = core.RUNTIMES.get(core.runtime_key(obj), {}).get('graph')
    # Compile only after resolving sources; a failed edit leaves the saved graph untouched.
    core.native.compile(core.payload(obj, graph), previous)
    core.set_graph(obj, graph)
    tree.graph_json = obj[core.GRAPH_KEY]
    tree.source_graph = obj[core.GRAPH_KEY]
    return obj


class OBJECT_OT_tpms_open_graph(Operator):
    bl_idname = 'object.tpms_open_graph'
    bl_label = '打开隐式场节点图'
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return core.is_design(context.active_object)

    def execute(self, context):
        try:
            tree = open_graph(context.active_object)
            area = context.area
            area.type = 'NODE_EDITOR'
            space = area.spaces.active
            space.tree_type = TREE
            space.pin = True
            space.node_tree = tree
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class NODE_OT_tpms_apply_graph(Operator):
    bl_idname = 'node.tpms_apply_graph'
    bl_label = '应用隐式图（校核类型与环路）'
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.space_data.type == 'NODE_EDITOR' and context.space_data.tree_type == TREE

    def execute(self, context):
        try:
            apply_graph(context.space_data.edit_tree)
        except Exception as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class NODE_OT_tpms_add_field(Operator):
    bl_idname = 'node.tpms_add_field'
    bl_label = '添加隐式场节点'
    bl_options = {'REGISTER', 'UNDO'}

    operation: EnumProperty(items=[(x, x, '') for x in (
        'CONSTANT', 'POSITION', 'COMPONENT', 'ADD', 'SUBTRACT', 'MULTIPLY', 'RATIO',
        'MIN', 'MAX', 'NEGATE', 'ABS', 'MIX', 'PARAMETER_MAP', 'SHEET', 'SPHERE', 'PLANE')])
    value_type: EnumProperty(name='输出类型', items=[(x, x, '') for x in ('SCALAR', 'LENGTH', 'REGION', 'VECTOR', 'DISTANCE')])

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        tree = context.space_data.edit_tree
        count = 0 if self.operation in {'CONSTANT', 'POSITION', 'SPHERE', 'PLANE'} else (
            3 if self.operation in {'SHEET', 'MIX'} else 1 if self.operation in {
                'NEGATE', 'ABS', 'COMPONENT', 'PARAMETER_MAP'} else 2)
        parameters = {'SPHERE': [0, 0, 0, 1], 'PLANE': [1, 0, 0, 0],
                      'PARAMETER_MAP': [-1, 1, 0, 1, 1]}.get(self.operation, [0])
        n = add_node(tree, core.node('node_' + uuid.uuid4().hex[:12], self.operation,
                                    self.value_type, [''] * count, parameters))
        for other in tree.nodes:
            other.select = other == n
        tree.nodes.active = n
        return {'FINISHED'}


class NODE_MT_tpms_fields(Menu):
    bl_label = '隐式场运算'
    bl_idname = 'NODE_MT_tpms_fields'

    def draw(self, context):
        self.layout.operator('node.tpms_add_field')


class NODE_PT_tpms_graph(Panel):
    bl_label = 'TPMS 图校核'
    bl_space_type = 'NODE_EDITOR'
    bl_region_type = 'UI'
    bl_category = 'TPMS'

    @classmethod
    def poll(cls, context):
        return context.space_data.tree_type == TREE

    def draw(self, context):
        self.layout.operator('node.tpms_apply_graph')
        self.layout.operator('node.tpms_add_field')
        if context.space_data.edit_tree:
            self.layout.prop(context.space_data.edit_tree, 'minimum_feature_mm')
        self.layout.label(text='连接后应用；失败保留上一版设计')
        self.layout.label(text='蓝色为长度，绿色为区域，灰色为标量')


def add_menu(self, context):
    if context.space_data.type == 'NODE_EDITOR' and context.space_data.tree_type == TREE:
        self.layout.menu('NODE_MT_tpms_fields')


def register_menu():
    if hasattr(bpy.types, 'NODE_MT_add'):
        bpy.types.NODE_MT_add.append(add_menu)
        return None
    return 0.1


def register():
    # bl_operators registers before bl_ui; install the menu after UI registration.
    if hasattr(bpy.types, 'NODE_MT_add'):
        register_menu()
    elif not bpy.app.background:
        bpy.app.timers.register(register_menu, first_interval=0.1)


def unregister():
    if bpy.app.timers.is_registered(register_menu):
        bpy.app.timers.unregister(register_menu)
    if hasattr(bpy.types, 'NODE_MT_add'):
        bpy.types.NODE_MT_add.remove(add_menu)


classes = (TPMSImplicitNodeTree, TPMSImplicitFieldSocket, TPMSImplicitFieldNode,
           TPMSImplicitOutputNode, OBJECT_OT_tpms_open_graph, NODE_OT_tpms_apply_graph,
           NODE_OT_tpms_add_field, NODE_MT_tpms_fields, NODE_PT_tpms_graph)
