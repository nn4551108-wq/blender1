# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# Create node groups with all interface socket types, so generated RNA is dumped.
import bpy

SOCKET_TYPES = [
    "NodeSocketFloat", "NodeSocketInt", "NodeSocketBool", "NodeSocketVector",
    "NodeSocketColor", "NodeSocketString", "NodeSocketRotation", "NodeSocketMatrix",
    "NodeSocketMenu", "NodeSocketObject", "NodeSocketCollection", "NodeSocketImage",
    "NodeSocketMaterial", "NodeSocketTexture", "NodeSocketGeometry", "NodeSocketBundle",
    "NodeSocketClosure", "NodeSocketFont", "NodeSocketScene", "NodeSocketMask",
    "NodeSocketSound",
]


def add_sockets(tree, in_out, with_variants):
    created = []
    for socket_type in SOCKET_TYPES:
        try:
            item = tree.interface.new_socket(socket_type, in_out=in_out, socket_type=socket_type)
        except Exception as ex:
            print("skip", tree.bl_idname, socket_type, ex)
            continue
        created.append(socket_type)
        if not with_variants or in_out != 'INPUT':
            continue
        # Variants with subtypes, attribute defaults and layer selection.
        for prop in item.bl_rna.properties:
            if prop.identifier == "subtype":
                for subtype in [i.identifier for i in prop.enum_items][1:]:
                    sub = tree.interface.new_socket(
                        socket_type + subtype, in_out=in_out, socket_type=socket_type)
                    try:
                        sub.subtype = subtype
                    except Exception:
                        pass
                    created.append(socket_type + subtype)
        if hasattr(item, "default_attribute_name"):
            item.default_attribute_name = "attr"
        if hasattr(item, "dimensions"):
            for dim in (2, 4):
                sub = tree.interface.new_socket(
                    socket_type + str(dim), in_out=in_out, socket_type=socket_type)
                sub.dimensions = dim
                created.append(socket_type + str(dim))
        if hasattr(item, "default_input") and socket_type in {"NodeSocketBool", "NodeSocketInt"}:
            sub = tree.interface.new_socket(socket_type + "Field", in_out=in_out,
                                            socket_type=socket_type)
            try:
                sub.default_input = 'INDEX'
            except Exception:
                pass
            try:
                sub.is_layer_selection = True
            except Exception:
                pass
    panel = tree.interface.new_panel("Panel")
    tree.interface.new_socket("InPanel", in_out=in_out, socket_type="NodeSocketFloat",
                              parent=panel)
    closed = tree.interface.new_panel("Closed", default_closed=True)
    tree.interface.new_socket("InClosed", in_out=in_out, socket_type="NodeSocketInt",
                              parent=closed)
    print(tree.bl_idname, in_out, created)


geo = bpy.data.node_groups.new("Geo", "GeometryNodeTree")
add_sockets(geo, 'INPUT', True)
add_sockets(geo, 'OUTPUT', False)
geo.is_modifier = True

ob = bpy.data.objects["Cube"]
mod = ob.modifiers.new("GN", 'NODES')
mod.node_group = geo

comp = bpy.data.node_groups.new("Comp", "CompositorNodeTree")
add_sockets(comp, 'INPUT', True)
add_sockets(comp, 'OUTPUT', False)

bpy.context.view_layer.update()
print("properties", len(mod.properties.bl_rna.properties) if hasattr(mod, "properties") else -1)
