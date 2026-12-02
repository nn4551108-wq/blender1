/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "usd_writer_material_cycles.hh"
#include "usd_cycles_nodes.hh"
#include "usd_exporter_context.hh"
#include "usd_utils.hh"
#include "usd_writer_material.hh"

#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_runtime.hh"

#include "BLI_listbase_iterator.hh"
#include "BLI_map.hh"
#include "BLI_string_ref.hh"

#include "DNA_image_types.h"
#include "DNA_material_types.h"
#include "DNA_node_types.h"

#include "IMB_colormanagement.hh"

#include "NOD_shader.h"
#include "NOD_shader_cycles.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "WM_types.hh"

#include <pxr/base/gf/vec2f.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/usd/sdf/schema.h>
#include <pxr/usd/usd/references.h>
#include <pxr/usd/usdGeom/scope.h>
#include <pxr/usd/usdShade/nodeGraph.h>
#include <pxr/usd/usdShade/shader.h>
#include <pxr/usd/usdUI/nodeGraphNodeAPI.h>

#include "CLG_log.h"

#include <optional>

namespace blender::io::usd {

static CLG_LogRef LOG = {"io.usd"};

namespace usdtokens {
static const pxr::TfToken cycles("cycles", pxr::TfToken::Immortal);
static const pxr::TfToken filename("filename", pxr::TfToken::Immortal);
static const pxr::TfToken colorspace("colorspace", pxr::TfToken::Immortal);
static const pxr::TfToken alpha_type("alpha_type", pxr::TfToken::Immortal);
}  // namespace usdtokens

/* -------------------------------------------------------------------- */
/** \name Values
 * \{ */

struct UsdValue {
  pxr::SdfValueTypeName type;
  pxr::VtValue value;
};

/**
 * The USD value of an RNA property, none for the types that a Cycles node does not have.
 * \param mapping: the names of the enum items of the node, where they differ.
 */
static std::optional<UsdValue> get_property(PointerRNA &ptr,
                                            PropertyRNA *prop,
                                            const CyclesNodeMapping *mapping)
{
  switch (RNA_property_type(prop)) {
    case PROP_BOOLEAN:
      if (RNA_property_array_check(prop)) {
        return std::nullopt;
      }
      return UsdValue{pxr::SdfValueTypeNames->Bool,
                      pxr::VtValue(RNA_property_boolean_get(&ptr, prop))};
    case PROP_INT:
      if (RNA_property_array_check(prop)) {
        return std::nullopt;
      }
      return UsdValue{pxr::SdfValueTypeNames->Int, pxr::VtValue(RNA_property_int_get(&ptr, prop))};
    case PROP_FLOAT: {
      if (!RNA_property_array_check(prop)) {
        return UsdValue{pxr::SdfValueTypeNames->Float,
                        pxr::VtValue(RNA_property_float_get(&ptr, prop))};
      }
      const int length = RNA_property_array_length(&ptr, prop);
      if (!ELEM(length, 2, 3, 4)) {
        return std::nullopt;
      }
      float values[4];
      RNA_property_float_get_array(&ptr, prop, values);
      if (length == 2) {
        return UsdValue{pxr::SdfValueTypeNames->Float2, pxr::VtValue(pxr::GfVec2f(values))};
      }
      /* A color has an alpha channel that Cycles does not have. */
      const bool is_color = ELEM(RNA_property_subtype(prop), PROP_COLOR, PROP_COLOR_GAMMA);
      return UsdValue{is_color ? pxr::SdfValueTypeNames->Color3f : pxr::SdfValueTypeNames->Float3,
                      pxr::VtValue(pxr::GfVec3f(values))};
    }
    case PROP_STRING:
      return UsdValue{pxr::SdfValueTypeNames->String,
                      pxr::VtValue(RNA_property_string_get(&ptr, prop))};
    case PROP_ENUM: {
      const char *identifier;
      if (!RNA_property_enum_identifier(
              nullptr, &ptr, prop, RNA_property_enum_get(&ptr, prop), &identifier))
      {
        return std::nullopt;
      }
      return UsdValue{pxr::SdfValueTypeNames->Token,
                      pxr::VtValue(pxr::TfToken(blender_to_cycles_enum(mapping, identifier)))};
    }
    default:
      return std::nullopt;
  }
}

/** The USD type of what flows through a socket. */
static pxr::SdfValueTypeName get_socket_type(const bNodeSocket &socket)
{
  switch (socket.type) {
    case SOCK_FLOAT:
      return pxr::SdfValueTypeNames->Float;
    case SOCK_INT:
      return pxr::SdfValueTypeNames->Int;
    case SOCK_BOOLEAN:
      return pxr::SdfValueTypeNames->Bool;
    case SOCK_VECTOR:
      return pxr::SdfValueTypeNames->Float3;
    case SOCK_RGBA:
      return pxr::SdfValueTypeNames->Color3f;
    default:
      return pxr::SdfValueTypeNames->Token;
  }
}

/** Writes on its shader what a node gives for its Cycles node. */
class ShaderCyclesNodeWriter : public nodes::CyclesNodeWriter {
 private:
  pxr::UsdShadeShader shader_;
  PointerRNA &node_ptr_;

 public:
  ShaderCyclesNodeWriter(const pxr::UsdShadeShader &shader, PointerRNA &node_ptr)
      : shader_(shader), node_ptr_(node_ptr)
  {
  }

  void set_input(const StringRef name, const GPointer value) override
  {
    this->create_input(name, cycles_value_to_usd(GSpan(*value.type(), value.get(), 1), false));
  }

  void set_input_array(const StringRef name, const GSpan values) override
  {
    this->create_input(name, cycles_value_to_usd(values, true));
  }

  void set_blender_array(const StringRef name, const GSpan values) override
  {
    this->create_attribute(std::string(cycles_blender_namespace) + std::string(name),
                           cycles_value_to_usd(values, true));
  }

  void set_blender_properties(const StringRef node_property) override
  {
    const std::string property = node_property;
    PointerRNA ptr = RNA_pointer_get(&node_ptr_, property.c_str());
    RNA_STRUCT_BEGIN (&ptr, prop) {
      if (const std::optional<UsdValue> value = get_property(ptr, prop, nullptr)) {
        this->create_attribute(std::string(cycles_blender_namespace) + property + ":" +
                                   RNA_property_identifier(prop),
                               value->value);
      }
    }
    RNA_STRUCT_END;
  }

 private:
  void create_input(const StringRef name, const pxr::VtValue &value)
  {
    shader_.CreateInput(pxr::TfToken(name), pxr::SdfSchema::GetInstance().FindType(value))
        .Set(value);
  }

  void create_attribute(const std::string &name, const pxr::VtValue &value)
  {
    shader_.GetPrim()
        .CreateAttribute(pxr::TfToken(name), pxr::SdfSchema::GetInstance().FindType(value))
        .Set(value);
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Node Tree
 * \{ */

class CyclesNodeExporter {
 private:
  /** Passed by value: a shader is a handle on a prim. */
  struct ExportedNode {
    pxr::UsdShadeShader shader;
    const CyclesNodeMapping *mapping;
  };

  const USDExporterContext &usd_export_context_;
  /** What holds the shaders: the material, or the node graph of a node group. */
  pxr::UsdShadeNodeGraph container_;
  bNodeTree &ntree_;
  /** Where the node graph of each node group is written, for all the materials. */
  const pxr::SdfPath groups_path_;

  Map<const bNode *, ExportedNode> nodes_;
  Map<const bNode *, pxr::UsdShadeNodeGraph> groups_;
  Map<const bNodeSocket *, const bNodeLink *> links_;

 public:
  CyclesNodeExporter(const USDExporterContext &usd_export_context,
                     const pxr::UsdShadeNodeGraph &container,
                     bNodeTree &ntree,
                     const pxr::SdfPath &groups_path)
      : usd_export_context_(usd_export_context),
        container_(container),
        ntree_(ntree),
        groups_path_(groups_path)
  {
    for (const bNodeLink &link : ntree_.links) {
      if (!link.is_muted()) {
        links_.add(link.tosock, &link);
      }
    }
  }

  void add_nodes()
  {
    /* All shaders are created before any connection, to not depend on the order of the nodes. */
    for (const bNode &node : ntree_.nodes) {
      this->add_node(node);
    }
    for (const bNode &node : ntree_.nodes) {
      if (const ExportedNode *item = nodes_.lookup_ptr(&node)) {
        this->set_inputs(node, *item);
      }
      else if (const pxr::UsdShadeNodeGraph *group = groups_.lookup_ptr(&node)) {
        this->add_group(node, *group);
      }
    }
  }

  /** Connect the Cycles outputs of the material to the sources of the output node. */
  void add_outputs(const bNode &output)
  {
    pxr::UsdShadeMaterial material(container_.GetPrim());
    for (const bNodeSocket &socket : output.inputs) {
      const StringRef name = socket.identifier;
      if (const std::optional<pxr::SdfPath> source = this->find_source(socket)) {
        pxr::UsdShadeOutput terminal = (name == "Surface") ?
                                           material.CreateSurfaceOutput(usdtokens::cycles) :
                                       (name == "Volume") ?
                                           material.CreateVolumeOutput(usdtokens::cycles) :
                                           material.CreateDisplacementOutput(usdtokens::cycles);
        terminal.ConnectToSource(*source);
      }
    }
  }

 private:
  void add_node(const bNode &node)
  {
    /* Links go through reroute and muted nodes, see #find_source. */
    if (node.is_frame() || node.is_reroute() || node.is_muted() || node.is_group_input() ||
        node.is_group_output() || node.type_legacy == SH_NODE_OUTPUT_MATERIAL)
    {
      return;
    }
    const bool is_group = node.is_group() && node.id;
    if (!is_group && !StringRef(node.idname).startswith("ShaderNode")) {
      CLOG_WARN(&LOG,
                "Node '%s' of %s is not written to the Cycles node network",
                node.name,
                container_.GetPath().GetAsString().c_str());
      return;
    }

    const pxr::SdfPath path = this->unique_path(container_.GetPath(), node.name);
    const pxr::GfVec2f position(node.location[0] / cycles_node_size[0],
                                node.location[1] / cycles_node_size[1]);
    if (is_group) {
      /* A group node is a node graph that references the node graph of its node group. */
      pxr::UsdShadeNodeGraph group = pxr::UsdShadeNodeGraph::Define(usd_export_context_.stage,
                                                                    path);
      group.GetPrim().GetReferences().AddInternalReference(this->ensure_group(node));
      pxr::UsdUINodeGraphNodeAPI::Apply(group.GetPrim()).CreatePosAttr(pxr::VtValue(position));
      groups_.add_new(&node, group);
      return;
    }
    const CyclesNodeMapping *mapping = cycles_node_mapping_find(ntree_, node);
    pxr::UsdShadeShader shader = pxr::UsdShadeShader::Define(usd_export_context_.stage, path);
    shader.CreateIdAttr(pxr::VtValue(pxr::TfToken("cycles_" + cycles_node_name(node, mapping))));
    pxr::UsdUINodeGraphNodeAPI::Apply(shader.GetPrim()).CreatePosAttr(pxr::VtValue(position));
    nodes_.add_new(&node, {shader, mapping});
  }

  /** A path for a new prim: its siblings can have the name already. */
  pxr::SdfPath unique_path(const pxr::SdfPath &parent, const StringRef name) const
  {
    const std::string safe_name = make_safe_name(name,
                                                 usd_export_context_.export_params.allow_unicode);
    pxr::SdfPath path = parent.AppendChild(pxr::TfToken(safe_name));
    for (int i = 1; usd_export_context_.stage->GetPrimAtPath(path); i++) {
      path = parent.AppendChild(pxr::TfToken(safe_name + "_" + std::to_string(i)));
    }
    return path;
  }

  /**
   * A node group is a node graph in USD: its inputs, the nodes it holds and its outputs. It is
   * written once next to the materials, as a class that the group nodes reference, so that a
   * group used several times, in one material or more, stays one group. Like a material, it is
   * found by its name. Cycles has no groups, Hydra gives it the nodes with the node graphs
   * resolved.
   */
  pxr::SdfPath ensure_group(const bNode &group_node)
  {
    bNodeTree &group_tree = *reinterpret_cast<bNodeTree *>(group_node.id);
    const pxr::SdfPath path = groups_path_.AppendChild(pxr::TfToken(
        make_safe_name(group_tree.id.name + 2, usd_export_context_.export_params.allow_unicode)));
    if (usd_export_context_.stage->GetPrimAtPath(path)) {
      return path;
    }
    pxr::UsdGeomScope::Define(usd_export_context_.stage, groups_path_);
    pxr::UsdShadeNodeGraph group = pxr::UsdShadeNodeGraph::Define(usd_export_context_.stage, path);
    group.GetPrim().SetSpecifier(pxr::SdfSpecifierClass);

    /* An attribute is named by the identifier of the socket, this is the name it shows. */
    for (const bNodeSocket &socket : group_node.inputs) {
      if (!(socket.flag & SOCK_UNAVAIL)) {
        const std::optional<UsdValue> value = this->get_socket_value(socket);
        group
            .CreateInput(pxr::TfToken(socket.identifier),
                         value ? value->type : get_socket_type(socket))
            .GetAttr()
            .SetDisplayName(socket.name);
      }
    }
    CyclesNodeExporter exporter(usd_export_context_, group, group_tree, groups_path_);
    exporter.add_nodes();
    for (const bNode &node : group_tree.nodes) {
      if (!(node.is_group_output() && (node.flag & NODE_DO_OUTPUT))) {
        continue;
      }
      for (const bNodeSocket &socket : node.inputs) {
        if (const std::optional<pxr::SdfPath> source = exporter.find_source(socket)) {
          pxr::UsdShadeOutput output = group.CreateOutput(pxr::TfToken(socket.identifier),
                                                          get_socket_type(socket));
          output.GetAttr().SetDisplayName(socket.name);
          output.ConnectToSource(*source);
        }
      }
    }
    return path;
  }

  /** Link or set the inputs of a group node, on the node graph that stands for it. */
  void add_group(const bNode &node, pxr::UsdShadeNodeGraph group)
  {
    for (const bNodeSocket &socket : node.inputs) {
      if (socket.flag & SOCK_UNAVAIL) {
        continue;
      }
      const std::optional<UsdValue> value = this->get_socket_value(socket);
      pxr::UsdShadeInput input = group.CreateInput(pxr::TfToken(socket.identifier),
                                                   value ? value->type : get_socket_type(socket));
      if (const std::optional<pxr::SdfPath> source = this->find_source(socket)) {
        input.ConnectToSource(*source);
      }
      else if (value) {
        input.Set(value->value);
      }
    }
  }

  void set_inputs(const bNode &node, ExportedNode item)
  {
    PointerRNA node_ptr = RNA_pointer_create_discrete(
        &ntree_.id, RNA_Node, const_cast<bNode *>(&node));

    /* The properties of the node, except those that every node has, like its name. */
    RNA_STRUCT_BEGIN (&node_ptr, prop) {
      const char *identifier = RNA_property_identifier(prop);
      if (RNA_struct_type_find_property(RNA_ShaderNode, identifier) ||
          this->is_skipped_property(item, identifier))
      {
        continue;
      }
      if (const std::optional<UsdValue> value = get_property(node_ptr, prop, item.mapping)) {
        this->set_input(item, identifier, *value);
      }
    }
    RNA_STRUCT_END;

    for (const bNodeSocket &socket : node.inputs) {
      if (socket.flag & SOCK_UNAVAIL) {
        continue;
      }
      if (const std::optional<pxr::SdfPath> source = this->find_source(socket)) {
        this->create_input(item, socket.identifier, get_socket_type(socket))
            .ConnectToSource(*source);
      }
      else if (!(socket.flag & SOCK_HIDE_VALUE)) {
        this->set_socket_value(item, socket, socket.identifier);
      }
    }

    /* For the nodes that only hold a value, it is the value of their output socket. */
    if (item.mapping && item.mapping->output_value) {
      this->set_socket_value(item, *node.outputs.first(), item.mapping->output_value);
    }

    if (node.id && GS(node.id->name) == ID_IM) {
      this->set_image(node, item);
    }
    if (node.typeinfo->cycles_export_fn) {
      ShaderCyclesNodeWriter writer(item.shader, node_ptr);
      node.typeinfo->cycles_export_fn(node, writer);
    }
  }

  /** Properties that select the Cycles node, or that it does not have. */
  bool is_skipped_property(ExportedNode item, const StringRef identifier) const
  {
    if (item.mapping) {
      for (const CyclesPropertyValue &variant : item.mapping->variant) {
        if (identifier == variant.property) {
          return true;
        }
      }
      for (const char *property : item.mapping->blender_only) {
        if (identifier == property) {
          return true;
        }
      }
    }
    return false;
  }

  /** Create the input of a shader for a Blender socket identifier or node property. */
  pxr::UsdShadeInput create_input(ExportedNode item,
                                  const StringRef blender_name,
                                  const pxr::SdfValueTypeName &type)
  {
    const std::string name = blender_to_cycles_name(item.mapping, blender_name, false);
    return item.shader.CreateInput(pxr::TfToken(name), type);
  }

  void set_input(ExportedNode item, const StringRef blender_name, const UsdValue &value)
  {
    this->create_input(item, blender_name, value.type).Set(value.value);
  }

  /** The value of a socket, none for the sockets without a value, like shaders. */
  std::optional<UsdValue> get_socket_value(const bNodeSocket &socket)
  {
    PointerRNA socket_ptr = RNA_pointer_create_discrete(
        &ntree_.id, RNA_NodeSocket, const_cast<bNodeSocket *>(&socket));
    PropertyRNA *prop = RNA_struct_find_property(&socket_ptr, "default_value");
    return prop ? get_property(socket_ptr, prop, nullptr) : std::nullopt;
  }

  void set_socket_value(ExportedNode item, const bNodeSocket &socket, const StringRef blender_name)
  {
    if (const std::optional<UsdValue> value = this->get_socket_value(socket)) {
      this->set_input(item, blender_name, *value);
    }
  }

  /**
   * The attribute connected to an input socket: the output of a shader or of a node group, or
   * an input of the node group that holds this tree. Reroute and muted nodes are looked through.
   */
  std::optional<pxr::SdfPath> find_source(const bNodeSocket &socket)
  {
    const bNodeLink *link = links_.lookup_default(&socket, nullptr);
    while (link && (link->fromnode->is_reroute() || link->fromnode->is_muted())) {
      const bNodeSocket *passed_through = nullptr;
      for (const bNodeInternalLink &internal_link : link->fromnode->internal_links()) {
        if (internal_link.out == link->fromsock) {
          passed_through = internal_link.in;
        }
      }
      link = links_.lookup_default(passed_through, nullptr);
    }
    if (!link) {
      return std::nullopt;
    }

    const bNode &from_node = *link->fromnode;
    const pxr::TfToken identifier(link->fromsock->identifier);
    const pxr::SdfValueTypeName type = get_socket_type(*link->fromsock);
    if (from_node.is_group_input()) {
      return container_.CreateInput(identifier, type).GetAttr().GetPath();
    }
    if (const pxr::UsdShadeNodeGraph *group = groups_.lookup_ptr(&from_node)) {
      return group->CreateOutput(identifier, type).GetAttr().GetPath();
    }
    if (!nodes_.contains(&from_node)) {
      return std::nullopt;
    }
    ExportedNode from = nodes_.lookup(&from_node);
    const std::string name = blender_to_cycles_name(
        from.mapping, link->fromsock->identifier, true);
    return from.shader.CreateOutput(pxr::TfToken(name), type).GetAttr().GetPath();
  }

  void set_image(const bNode &node, ExportedNode item)
  {
    const std::string path = get_tex_image_asset_filepath(
        &node, usd_export_context_.stage, usd_export_context_.export_params);
    if (path.empty()) {
      return;
    }
    item.shader.CreateInput(usdtokens::filename, pxr::SdfValueTypeNames->Asset)
        .Set(pxr::SdfAssetPath(path));
    if (usd_export_context_.export_params.export_textures) {
      export_texture(const_cast<bNode *>(&node),
                     usd_export_context_.stage,
                     usd_export_context_.export_params.overwrite_textures,
                     usd_export_context_.export_params.worker_status->reports);
    }

    /* Color spaces that Cycles defines itself, others are written by name. */
    Image *image = reinterpret_cast<Image *>(node.id);
    const char *colorspace = image->colorspace_settings.name;
    item.shader.CreateInput(usdtokens::colorspace, pxr::SdfValueTypeNames->Token)
        .Set(pxr::TfToken(IMB_colormanagement_space_name_is_data(colorspace) ? "data" :
                          IMB_colormanagement_space_name_is_srgb(colorspace) ? "__builtin_srgb" :
                          IMB_colormanagement_space_name_is_scene_linear(colorspace) ?
                                                                               "scene_linear" :
                                                                               colorspace));

    PointerRNA image_ptr = RNA_id_pointer_create(&image->id);
    PropertyRNA *alpha_prop = RNA_struct_find_property(&image_ptr, "alpha_mode");
    const char *alpha_mode;
    if (RNA_property_enum_identifier(nullptr,
                                     &image_ptr,
                                     alpha_prop,
                                     RNA_property_enum_get(&image_ptr, alpha_prop),
                                     &alpha_mode))
    {
      for (const CyclesNamePair &alpha_type : cycles_alpha_types()) {
        if (StringRef(alpha_mode) == alpha_type.blender) {
          item.shader.CreateInput(usdtokens::alpha_type, pxr::SdfValueTypeNames->Token)
              .Set(pxr::TfToken(alpha_type.cycles));
        }
      }
    }
  }
};

void create_usd_cycles_material(const USDExporterContext &usd_export_context,
                                const Material *material,
                                pxr::UsdShadeMaterial &usd_material)
{
  bNodeTree *ntree = material->nodetree;
  const bNode *output = ntree ? ntreeShaderOutputNode(ntree, SHD_OUTPUT_CYCLES) : nullptr;
  if (!output) {
    return;
  }

  const pxr::SdfPath groups_path = usd_material.GetPath().GetParentPath().AppendChild(
      pxr::TfToken("_node_groups"));
  CyclesNodeExporter exporter(usd_export_context, usd_material, *ntree, groups_path);
  exporter.add_nodes();
  exporter.add_outputs(*output);
}

/** \} */

}  // namespace blender::io::usd
