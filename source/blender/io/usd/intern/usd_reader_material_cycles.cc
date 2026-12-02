/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "usd_reader_material_cycles.hh"
#include "usd_cycles_nodes.hh"
#include "usd_reader_material.hh"
#include "usd_reader_prim.hh"

#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_tree_update.hh"

#include "BLI_listbase_iterator.hh"
#include "BLI_map.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_multi_value_map.hh"
#include "BLI_set.hh"
#include "BLI_string_ref.hh"
#include "BLI_string_utf8.hh"
#include "BLI_vector.hh"

#include "DNA_image_types.h"
#include "DNA_material_types.h"
#include "DNA_node_types.h"

#include "IMB_colormanagement.hh"

#include "MEM_guardedalloc.h"

#include "NOD_shader_cycles.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include <pxr/base/gf/vec2f.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/gf/vec4f.h>
#include <pxr/usd/usd/primCompositionQuery.h>
#include <pxr/usd/usdShade/nodeGraph.h>
#include <pxr/usd/usdShade/shader.h>
#include <pxr/usd/usdShade/utils.h>
#include <pxr/usd/usdUI/nodeGraphNodeAPI.h>

#include "CLG_log.h"

#include <algorithm>
#include <cctype>
#include <memory>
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
/** \name Nodes
 * \{ */

/** The Blender node type for a Cycles node, null if there is none. */
static const bke::bNodeType *find_node_type(const StringRef cycles_name,
                                            const CyclesNodeMapping *mapping)
{
  if (mapping && mapping->idname) {
    return bke::node_type_find(UString(mapping->idname));
  }
  static const Map<std::string, const bke::bNodeType *> types_by_name = []() {
    Map<std::string, const bke::bNodeType *> types;
    for (const bke::bNodeType *type : bke::node_types_get()) {
      if (type->idname.ref().startswith("ShaderNode")) {
        types.add(cycles_normalized_name(type->ui_name), type);
      }
    }
    return types;
  }();
  return types_by_name.lookup_default(cycles_normalized_name(cycles_name), nullptr);
}

static bNodeSocket *find_socket(bNode &node,
                                const eNodeSocketInOut in_out,
                                const CyclesNodeMapping *mapping,
                                const StringRef cycles_name)
{
  const std::string name = cycles_normalized_name(
      cycles_to_blender_name(mapping, cycles_name, in_out == SOCK_OUT));
  for (bNodeSocket &socket : (in_out == SOCK_IN) ? node.inputs : node.outputs) {
    if (name == cycles_normalized_name(socket.identifier) ||
        name == cycles_normalized_name(socket.name))
    {
      return &socket;
    }
  }
  return nullptr;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Values
 * \{ */

template<typename T> static std::optional<T> get_as(const pxr::VtValue &value)
{
  const pxr::VtValue cast = pxr::VtValue::Cast<T>(value);
  if (cast.IsEmpty()) {
    return std::nullopt;
  }
  return cast.UncheckedGet<T>();
}

static std::optional<std::string> get_string(const pxr::VtValue &value)
{
  if (value.IsHolding<std::string>()) {
    return value.UncheckedGet<std::string>();
  }
  if (value.IsHolding<pxr::TfToken>()) {
    return value.UncheckedGet<pxr::TfToken>().GetString();
  }
  if (value.IsHolding<pxr::SdfAssetPath>()) {
    return value.UncheckedGet<pxr::SdfAssetPath>().GetAssetPath();
  }
  return std::nullopt;
}

static Vector<float> get_floats(const pxr::VtValue &value)
{
  if (const std::optional<pxr::GfVec3f> vec = get_as<pxr::GfVec3f>(value)) {
    return {(*vec)[0], (*vec)[1], (*vec)[2]};
  }
  if (const std::optional<pxr::GfVec4f> vec = get_as<pxr::GfVec4f>(value)) {
    return {(*vec)[0], (*vec)[1], (*vec)[2], (*vec)[3]};
  }
  if (const std::optional<pxr::GfVec2f> vec = get_as<pxr::GfVec2f>(value)) {
    return {(*vec)[0], (*vec)[1]};
  }
  return {};
}

static std::optional<int> get_enum_value(PointerRNA &ptr,
                                         PropertyRNA *prop,
                                         const pxr::VtValue &value,
                                         const CyclesNodeMapping *mapping)
{
  /* Some applications write the number of the item instead of its name. Blender uses the same
   * numbers as Cycles for most enums. Where it does not, they do not overlap and the value is
   * reported as unknown. */
  const std::optional<int> number = value.IsHolding<int>() ? get_as<int>(value) : std::nullopt;
  const std::string name = cycles_normalized_name(
      cycles_to_blender_enum(mapping, get_string(value).value_or("")));

  const EnumPropertyItem *items;
  int items_num;
  bool free_items;
  RNA_property_enum_items(nullptr, &ptr, prop, &items, &items_num, &free_items);
  std::optional<int> result;
  for (const EnumPropertyItem &item : Span(items, items_num)) {
    if (!item.identifier || item.identifier[0] == '\0') {
      continue;
    }
    if (number ?
            (*number == item.value) :
            ELEM(name, cycles_normalized_name(item.identifier), cycles_normalized_name(item.name)))
    {
      result = item.value;
      break;
    }
  }
  if (free_items) {
    MEM_delete(items);
  }
  return result;
}

/**
 * Set an RNA property from a USD value. Return false if the value does not fit.
 * \param mapping: the names of the enum items of the node, where they differ.
 */
static bool set_property(PointerRNA &ptr,
                         PropertyRNA *prop,
                         const pxr::VtValue &value,
                         const CyclesNodeMapping *mapping = nullptr)
{
  switch (RNA_property_type(prop)) {
    case PROP_BOOLEAN:
      if (const std::optional<bool> v = get_as<bool>(value)) {
        RNA_property_boolean_set(&ptr, prop, *v);
        return true;
      }
      return false;
    case PROP_INT:
      if (const std::optional<int> v = get_as<int>(value)) {
        RNA_property_int_set(&ptr, prop, *v);
        return true;
      }
      return false;
    case PROP_FLOAT:
      if (RNA_property_array_check(prop)) {
        const Vector<float> floats = get_floats(value);
        if (floats.is_empty()) {
          return false;
        }
        /* A color has an alpha channel that Cycles does not have. */
        Vector<float> values(RNA_property_array_length(&ptr, prop), 1.0f);
        values.as_mutable_span()
            .take_front(floats.size())
            .copy_from(floats.as_span().take_front(values.size()));
        RNA_property_float_set_array(&ptr, prop, values.data());
        return true;
      }
      if (const std::optional<float> v = get_as<float>(value)) {
        RNA_property_float_set(&ptr, prop, *v);
        return true;
      }
      return false;
    case PROP_STRING:
      if (const std::optional<std::string> v = get_string(value)) {
        RNA_property_string_set(&ptr, prop, v->c_str());
        return true;
      }
      return false;
    case PROP_ENUM:
      if (const std::optional<int> v = get_enum_value(ptr, prop, value, mapping)) {
        RNA_property_enum_set(&ptr, prop, *v);
        return true;
      }
      return false;
    default:
      return false;
  }
}

/** The value of an input, following connections to the inputs of the material. */
static pxr::VtValue get_input_value(const pxr::UsdShadeShader &shader, const pxr::TfToken &name)
{
  pxr::VtValue value;
  if (const pxr::UsdShadeInput input = shader.GetInput(name)) {
    const pxr::UsdShadeAttributeVector sources = input.GetValueProducingAttributes();
    if (!sources.empty()) {
      sources.front().Get(&value);
    }
  }
  return value;
}

/** Reads from its shader what a node takes from its Cycles node. */
class ShaderCyclesNodeReader : public nodes::CyclesNodeReader {
 private:
  pxr::UsdShadeShader shader_;
  PointerRNA &node_ptr_;

 public:
  /** The inputs that the node read, that are not read again as sockets or properties. */
  Set<std::string> read_inputs;

  ShaderCyclesNodeReader(const pxr::UsdShadeShader &shader, PointerRNA &node_ptr)
      : shader_(shader), node_ptr_(node_ptr)
  {
  }

  bool get_input(const StringRef name, GMutablePointer r_value) override
  {
    const GArray<> values = this->get_input_array(name, *r_value.type());
    if (values.size() != 1) {
      return false;
    }
    r_value.type()->copy_assign(values.data(), r_value.get());
    return true;
  }

  GArray<> get_input_array(const StringRef name, const CPPType &type) override
  {
    read_inputs.add(name);
    return cycles_value_from_usd(get_input_value(shader_, pxr::TfToken(name)), type);
  }

  GArray<> get_blender_array(const StringRef name, const CPPType &type) override
  {
    const std::string attribute_name = std::string(cycles_blender_namespace) + std::string(name);
    pxr::VtValue value;
    shader_.GetPrim().GetAttribute(pxr::TfToken(attribute_name)).Get(&value);
    return cycles_value_from_usd(value, type);
  }

  void get_blender_properties(const StringRef node_property) override
  {
    const std::string property = node_property;
    PointerRNA ptr = RNA_pointer_get(&node_ptr_, property.c_str());
    for (const pxr::UsdProperty &usd_property : shader_.GetPrim().GetAuthoredPropertiesInNamespace(
             std::string(cycles_blender_namespace) + property))
    {
      PropertyRNA *prop = RNA_struct_find_property(&ptr, usd_property.GetBaseName().GetText());
      pxr::VtValue value;
      if (prop && usd_property.As<pxr::UsdAttribute>().Get(&value)) {
        set_property(ptr, prop, value);
      }
    }
  }

  void warn(const StringRef message) override
  {
    CLOG_WARN(&LOG,
              "%s, shader %s",
              std::string(message).c_str(),
              shader_.GetPath().GetAsString().c_str());
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Node Tree
 * \{ */

class CyclesNodeImporter {
 private:
  struct ImportedNode {
    pxr::UsdShadeShader shader;
    bNode *node;
    const CyclesNodeMapping *mapping;
  };

  /** A node graph of USD, imported as a group node that uses a node group. */
  struct ImportedGroup {
    bNode *node;
    pxr::UsdShadeNodeGraph graph;
    const ImportedNodeGroup *node_group;
  };

  const USDMaterialReader &reader_;
  Main &bmain_;
  bNodeTree &ntree_;
  /** What holds the shaders: the material, or the node graph of a node group. */
  pxr::UsdShadeNodeGraph container_;

  Vector<ImportedNode> nodes_;
  Map<pxr::SdfPath, int> node_index_by_path_;
  Map<pxr::SdfPath, ImportedGroup> groups_;
  /** The node groups of node graphs that are not shared, see #find_shared_group. */
  Vector<std::unique_ptr<ImportedNodeGroup>> unshared_groups_;
  /**
   * In the tree of a node group: its input and output nodes, and the identifier of the socket
   * made for each input and output of the node graph.
   */
  bNode *group_input_ = nullptr;
  bNode *group_output_ = nullptr;
  ImportedNodeGroup *node_group_;

  /** For the layout: the nodes with their prim, and the nodes connected to the inputs of a node.
   */
  Vector<std::pair<pxr::UsdPrim, bNode *>> placed_nodes_;
  MultiValueMap<const bNode *, bNode *> sources_;

 public:
  CyclesNodeImporter(const USDMaterialReader &reader,
                     Main &bmain,
                     bNodeTree &ntree,
                     const pxr::UsdShadeNodeGraph &container,
                     ImportedNodeGroup *node_group)
      : reader_(reader),
        bmain_(bmain),
        ntree_(ntree),
        container_(container),
        node_group_(node_group)
  {
  }

  void add_nodes()
  {
    /* All nodes are created before any link, to not depend on the order of the prims. */
    this->add_children(container_.GetPrim());
    if (!groups_.is_empty()) {
      /* The sockets of the group nodes are made from their node groups. */
      BKE_ntree_update_after_single_tree_change(bmain_, ntree_);
    }
    for (const ImportedNode &item : nodes_) {
      this->set_inputs(item);
    }
    for (const ImportedGroup &group : groups_.values()) {
      this->set_group_inputs(group);
    }
  }

  /** Create the output node and connect it to the sources of the material outputs. */
  bNode *add_output(const Span<std::pair<const char *, pxr::UsdShadeOutput>> terminals)
  {
    bNode *output = bke::node_add_static_node(nullptr, ntree_, SH_NODE_OUTPUT_MATERIAL);
    for (const auto &[socket_name, terminal] : terminals) {
      if (bNodeSocket *socket = bke::node_find_socket(*output, SOCK_IN, UString(socket_name))) {
        this->add_link(terminal.GetAttr(), *output, *socket);
      }
    }
    return output;
  }

  /**
   * Use the positions stored in the file when every node has one. Otherwise put the nodes in
   * columns, by their distance to the output node.
   */
  void set_node_locations(bNode *output)
  {
    if (placed_nodes_.is_empty()) {
      return;
    }
    Vector<float2> positions;
    for (const auto &[prim, node] : placed_nodes_) {
      pxr::GfVec2f pos;
      if (!pxr::UsdUINodeGraphNodeAPI(prim).GetPosAttr().Get(&pos)) {
        break;
      }
      positions.append(float2(pos[0], pos[1]) * float2(cycles_node_size));
    }
    if (positions.size() != placed_nodes_.size()) {
      positions = this->column_positions(output);
    }

    float min_x = positions.first().x;
    float max_x = positions.first().x;
    for (const int i : placed_nodes_.index_range()) {
      placed_nodes_[i].second->location[0] = positions[i].x;
      placed_nodes_[i].second->location[1] = positions[i].y;
      min_x = std::min(min_x, positions[i].x);
      max_x = std::max(max_x, positions[i].x);
    }
    output->location[0] = max_x + 300.0f;
    output->location[1] = positions.first().y;
    if (group_input_) {
      group_input_->location[0] = min_x - 300.0f;
      group_input_->location[1] = positions.first().y;
    }
  }

  bool is_empty() const
  {
    return placed_nodes_.is_empty();
  }

 private:
  /** A position for each node, in columns by their distance to the output node. */
  Vector<float2> column_positions(const bNode *output) const
  {
    Map<const bNode *, int> columns;
    Vector<const bNode *> nodes_to_visit = {output};
    columns.add(output, 0);
    for (int i = 0; i < nodes_to_visit.size(); i++) {
      const bNode *node = nodes_to_visit[i];
      for (const bNode *source : sources_.lookup(node)) {
        if (columns.add(source, columns.lookup(node) + 1)) {
          nodes_to_visit.append(source);
        }
      }
    }
    /* Nodes that are not connected to the output go in a column of their own. */
    const int unused_column = nodes_to_visit.size() + 1;
    Map<int, int> rows;
    Vector<float2> positions;
    for (const auto &[prim, node] : placed_nodes_) {
      const int column = columns.lookup_default(node, unused_column);
      positions.append({-300.0f * column, -300.0f * rows.lookup_or_add(column, 0)++});
    }
    return positions;
  }

  void add_children(const pxr::UsdPrim &prim)
  {
    for (const pxr::UsdPrim &child : prim.GetChildren()) {
      if (pxr::UsdShadeNodeGraph graph{child}) {
        this->add_group(graph);
      }
      else if (pxr::UsdShadeShader shader{child}) {
        this->add_node(shader);
      }
      else {
        /* Some applications sort the shaders of a material in scopes. */
        this->add_children(child);
      }
    }
  }

  static const char *socket_idname(const pxr::SdfValueTypeName &type)
  {
    const pxr::SdfValueTypeName scalar_type = type.GetScalarType();
    if (scalar_type == pxr::SdfValueTypeNames->Float) {
      return "NodeSocketFloat";
    }
    if (scalar_type == pxr::SdfValueTypeNames->Int) {
      return "NodeSocketInt";
    }
    if (scalar_type == pxr::SdfValueTypeNames->Bool) {
      return "NodeSocketBool";
    }
    if (ELEM(scalar_type, pxr::SdfValueTypeNames->Color3f, pxr::SdfValueTypeNames->Color4f)) {
      return "NodeSocketColor";
    }
    if (type.GetCPPTypeName() == pxr::SdfValueTypeNames->Float3.GetCPPTypeName()) {
      return "NodeSocketVector";
    }
    return "NodeSocketShader";
  }

  /**
   * The node graph that a node graph references, when it is used as it is: this is how a node
   * group used several times is written. An empty path otherwise.
   */
  static pxr::SdfPath find_shared_group(const pxr::UsdPrim &prim)
  {
    const std::vector<pxr::UsdPrimCompositionQueryArc> arcs =
        pxr::UsdPrimCompositionQuery::GetDirectReferences(prim).GetCompositionArcs();
    if (arcs.size() != 1) {
      return pxr::SdfPath();
    }
    /* A node that is changed for this node graph only has an opinion at its own path. */
    for (const pxr::UsdPrim &descendant : prim.GetDescendants()) {
      for (const pxr::SdfPrimSpecHandle &spec : descendant.GetPrimStack()) {
        if (spec->GetPath() == descendant.GetPath()) {
          return pxr::SdfPath();
        }
      }
    }
    return arcs.front().GetTargetPrimPath();
  }

  /**
   * A node graph is a node group: make its tree, then a group node that uses it. The tree of a
   * shared node graph is made once for all the materials.
   */
  void add_group(const pxr::UsdShadeNodeGraph &graph)
  {
    const pxr::UsdPrim prim = graph.GetPrim();
    const pxr::SdfPath shared_group = find_shared_group(prim);
    auto &shared_groups = reader_.settings().usd_path_to_node_group;
    const ImportedNodeGroup *node_group = nullptr;
    if (const std::unique_ptr<ImportedNodeGroup> *shared = shared_groups.lookup_ptr(shared_group))
    {
      node_group = shared->get();
      id_us_plus(&node_group->tree->id);
    }
    else {
      std::unique_ptr<ImportedNodeGroup> new_group = std::make_unique<ImportedNodeGroup>();
      new_group->tree = bke::node_tree_add_tree(
          &bmain_,
          (shared_group.IsEmpty() ? prim.GetPath() : shared_group).GetName(),
          ntree_.idname);
      CyclesNodeImporter(reader_, bmain_, *new_group->tree, graph, new_group.get())
          .add_group_nodes();
      node_group = new_group.get();
      if (shared_group.IsEmpty()) {
        unshared_groups_.append(std::move(new_group));
      }
      else {
        shared_groups.add_new(shared_group, std::move(new_group));
      }
    }

    bNode *node = bke::node_add_node(nullptr, ntree_, "ShaderNodeGroup"_ustr);
    node->id = &node_group->tree->id;
    STRNCPY_UTF8(node->name, prim.GetName().GetText());
    bke::node_unique_name(ntree_, *node);
    BKE_ntree_update_tag_node_property(&ntree_, node);

    placed_nodes_.append({prim, node});
    groups_.add_new(graph.GetPath(), {node, graph, node_group});
  }

  /** Fill the tree of a node group: its sockets, its nodes and the links to its outputs. */
  void add_group_nodes()
  {
    const auto add_socket = [&](const pxr::UsdAttribute &attr,
                                const pxr::TfToken &name,
                                const NodeTreeInterfaceSocketFlag flag,
                                Map<std::string, std::string> &r_identifiers) {
      const std::string display_name = attr.GetDisplayName();
      const bNodeTreeInterfaceSocket *socket = ntree_.tree_interface.add_socket(
          display_name.empty() ? name.GetString() : display_name,
          "",
          socket_idname(attr.GetTypeName()),
          flag,
          nullptr);
      r_identifiers.add(name.GetString(), socket->identifier);
    };
    for (const pxr::UsdShadeInput &input : container_.GetInputs()) {
      add_socket(
          input.GetAttr(), input.GetBaseName(), NODE_INTERFACE_SOCKET_INPUT, node_group_->inputs);
    }
    for (const pxr::UsdShadeOutput &output : container_.GetOutputs()) {
      add_socket(output.GetAttr(),
                 output.GetBaseName(),
                 NODE_INTERFACE_SOCKET_OUTPUT,
                 node_group_->outputs);
    }
    group_input_ = bke::node_add_static_node(nullptr, ntree_, NODE_GROUP_INPUT);
    group_output_ = bke::node_add_static_node(nullptr, ntree_, NODE_GROUP_OUTPUT);
    /* The sockets of these two nodes are made from the sockets of the group. */
    BKE_ntree_update_after_single_tree_change(bmain_, ntree_);

    this->add_nodes();
    for (const pxr::UsdShadeOutput &output : container_.GetOutputs()) {
      const std::string identifier = node_group_->outputs.lookup(output.GetBaseName().GetString());
      if (bNodeSocket *socket = bke::node_find_socket(
              *group_output_, SOCK_IN, UString(identifier)))
      {
        this->add_link(output.GetAttr(), *group_output_, *socket);
      }
    }
    this->set_node_locations(group_output_);
    BKE_ntree_update_after_single_tree_change(bmain_, ntree_);
  }

  /** Link or set the inputs of a group node, from the inputs of its node graph. */
  void set_group_inputs(const ImportedGroup &group)
  {
    for (const pxr::UsdShadeInput &input : group.graph.GetInputs()) {
      const std::string identifier = group.node_group->inputs.lookup(
          input.GetBaseName().GetString());
      bNodeSocket *socket = bke::node_find_socket(*group.node, SOCK_IN, UString(identifier));
      if (!socket || this->add_link(input.GetAttr(), *group.node, *socket)) {
        continue;
      }
      pxr::VtValue value;
      PointerRNA socket_ptr = RNA_pointer_create_discrete(&ntree_.id, RNA_NodeSocket, socket);
      PropertyRNA *prop = RNA_struct_find_property(&socket_ptr, "default_value");
      if (prop && input.GetAttr().Get(&value)) {
        set_property(socket_ptr, prop, value);
      }
    }
  }

  void add_node(const pxr::UsdShadeShader &shader)
  {
    pxr::TfToken shader_id;
    shader.GetShaderId(&shader_id);
    /* The Hydra render delegate of Cycles accepts both prefixes. */
    const StringRef id = shader_id.GetString();
    if (!(id.startswith("cycles_") || id.startswith("cycles:"))) {
      return;
    }
    const StringRef cycles_name = id.drop_prefix(strlen("cycles_"));

    const CyclesNodeMapping *mapping = cycles_node_mapping_find(cycles_name);
    const bke::bNodeType *type = find_node_type(cycles_name, mapping);
    if (!type) {
      CLOG_WARN(&LOG,
                "No node for Cycles node '%s' of shader %s",
                shader_id.GetText(),
                shader.GetPath().GetAsString().c_str());
      return;
    }

    bNode *node = bke::node_add_node(nullptr, ntree_, type->idname);
    STRNCPY_UTF8(node->name, shader.GetPrim().GetName().GetText());
    bke::node_unique_name(ntree_, *node);

    if (mapping) {
      PointerRNA node_ptr = RNA_pointer_create_discrete(&ntree_.id, RNA_Node, node);
      for (const CyclesPropertyValue &variant : mapping->variant) {
        PropertyRNA *prop = RNA_struct_find_property(&node_ptr, variant.property);
        set_property(node_ptr, prop, pxr::VtValue(std::string(variant.value)));
      }
    }

    placed_nodes_.append({shader.GetPrim(), node});
    node_index_by_path_.add(shader.GetPath(),
                            nodes_.append_and_get_index({shader, node, mapping}));
  }

  void set_inputs(const ImportedNode &item)
  {
    PointerRNA node_ptr = RNA_pointer_create_discrete(&ntree_.id, RNA_Node, item.node);
    const bool is_image = RNA_struct_find_property(&node_ptr, "image") != nullptr;
    if (is_image) {
      this->set_image(item);
    }
    ShaderCyclesNodeReader reader(item.shader, node_ptr);
    if (item.node->typeinfo->cycles_import_fn) {
      item.node->typeinfo->cycles_import_fn(*item.node, reader);
    }

    for (const pxr::UsdShadeInput &input : item.shader.GetInputs()) {
      const pxr::TfToken name = input.GetBaseName();
      if (is_image &&
          ELEM(name, usdtokens::filename, usdtokens::colorspace, usdtokens::alpha_type))
      {
        continue;
      }
      if (reader.read_inputs.contains(name.GetString())) {
        continue;
      }
      bNodeSocket *socket = find_socket(*item.node, SOCK_IN, item.mapping, name.GetString());
      if (socket && this->add_link(input.GetAttr(), *item.node, *socket)) {
        continue;
      }

      /* A value, possibly set on an input of the material or of a node graph. */
      const pxr::UsdShadeAttributeVector sources = input.GetValueProducingAttributes();
      if (sources.empty()) {
        continue;
      }
      const pxr::UsdAttribute &source = sources.front();
      if (pxr::UsdShadeUtils::GetType(source.GetName()) == pxr::UsdShadeAttributeType::Input) {
        pxr::VtValue value;
        if (!source.Get(&value) || this->set_value(item, socket, name.GetString(), value)) {
          continue;
        }
      }
      CLOG_WARN(&LOG,
                "Could not set input '%s' of shader %s",
                name.GetText(),
                item.shader.GetPath().GetAsString().c_str());
    }
  }

  /**
   * An input of a Cycles node is either an input socket or a property of the Blender node.
   * For the nodes that only hold a value, it is the value of their output socket.
   */
  bool set_value(const ImportedNode &item,
                 bNodeSocket *socket,
                 const StringRef cycles_name,
                 const pxr::VtValue &value)
  {
    const StringRef name = cycles_to_blender_name(item.mapping, cycles_name, false);
    PointerRNA node_ptr = RNA_pointer_create_discrete(&ntree_.id, RNA_Node, item.node);
    PropertyRNA *node_prop = RNA_struct_find_property(&node_ptr, std::string(name).c_str());
    /* Skip the properties that every node has, like its name. */
    if (!socket && node_prop &&
        !RNA_struct_type_find_property(RNA_ShaderNode, std::string(name).c_str()))
    {
      return set_property(node_ptr, node_prop, value, item.mapping);
    }

    if (item.mapping && item.mapping->output_value && cycles_name == item.mapping->output_value) {
      socket = item.node->outputs.first();
    }
    if (!socket) {
      return false;
    }
    PointerRNA socket_ptr = RNA_pointer_create_discrete(&ntree_.id, RNA_NodeSocket, socket);
    PropertyRNA *socket_prop = RNA_struct_find_property(&socket_ptr, "default_value");
    /* Sockets without a value, like shaders, have nothing to set. */
    return !socket_prop || set_property(socket_ptr, socket_prop, value);
  }

  /**
   * Link a socket to what an attribute is connected to: the output of a shader or of a node
   * graph, or an input of the node graph that holds this tree.
   * \return false if it is not connected to a node of this tree.
   */
  bool add_link(const pxr::UsdAttribute &attr, bNode &to_node, bNodeSocket &to_socket)
  {
    const pxr::UsdShadeSourceInfoVector sources = pxr::UsdShadeConnectableAPI::GetConnectedSources(
        attr);
    if (sources.empty()) {
      return false;
    }
    const pxr::SdfPath path = sources.front().source.GetPath();
    const std::string name = sources.front().sourceName.GetString();

    bNode *from_node = nullptr;
    bNodeSocket *from_socket = nullptr;
    if (sources.front().sourceType == pxr::UsdShadeAttributeType::Input) {
      if (group_input_ && path == container_.GetPath()) {
        from_node = group_input_;
        from_socket = bke::node_find_socket(
            *from_node, SOCK_OUT, UString(node_group_->inputs.lookup_default(name, "")));
      }
    }
    else if (const ImportedGroup *group = groups_.lookup_ptr(path)) {
      from_node = group->node;
      from_socket = bke::node_find_socket(
          *from_node, SOCK_OUT, UString(group->node_group->outputs.lookup_default(name, "")));
    }
    else if (const int *index = node_index_by_path_.lookup_ptr(path)) {
      const ImportedNode &from = nodes_[*index];
      from_node = from.node;
      from_socket = find_socket(*from_node, SOCK_OUT, from.mapping, name);
      if (!from_socket) {
        CLOG_WARN(&LOG,
                  "No output '%s' on the node of shader %s",
                  name.c_str(),
                  path.GetAsString().c_str());
      }
    }
    if (!from_socket) {
      return false;
    }
    bke::node_add_link(ntree_, *from_node, *from_socket, to_node, to_socket);
    sources_.add(&to_node, from_node);
    return true;
  }

  void set_image(const ImportedNode &item)
  {
    const auto get_value = [&](const pxr::TfToken &name) {
      return get_input_value(item.shader, name);
    };

    const pxr::UsdShadeInput file_input = item.shader.GetInput(usdtokens::filename);
    if (!file_input) {
      return;
    }
    const pxr::UsdShadeAttributeVector sources = file_input.GetValueProducingAttributes();
    Image *image = sources.empty() ? nullptr :
                                     reader_.load_image(pxr::UsdShadeInput(sources.front()));
    if (!image) {
      return;
    }
    item.node->id = &image->id;

    /* Color spaces that Cycles defines itself, others are looked up by name. */
    const std::string colorspace = get_string(get_value(usdtokens::colorspace)).value_or("");
    const char *colorspace_name =
        (colorspace == "__builtin_srgb") ?
            IMB_colormanagement_role_colorspace_name_get(COLOR_ROLE_DEFAULT_BYTE) :
        (colorspace == "data") ?
            IMB_colormanagement_role_colorspace_name_get(COLOR_ROLE_DATA) :
        (colorspace == "scene_linear") ?
            IMB_colormanagement_role_colorspace_name_get(COLOR_ROLE_SCENE_LINEAR) :
            colorspace.c_str();
    if (IMB_colormanagement_space_get_named(colorspace_name)) {
      IMB_colormanagement_colorspace_settings_set(&image->colorspace_settings, colorspace_name);
    }

    PointerRNA image_ptr = RNA_id_pointer_create(&image->id);
    const std::string alpha_type = get_string(get_value(usdtokens::alpha_type)).value_or("");
    for (const CyclesNamePair &alpha_mode : cycles_alpha_types()) {
      if (alpha_type == alpha_mode.cycles) {
        set_property(image_ptr,
                     RNA_struct_find_property(&image_ptr, "alpha_mode"),
                     pxr::VtValue(std::string(alpha_mode.blender)));
      }
    }
  }
};

bool import_cycles_nodes(const USDMaterialReader &reader,
                         Main &bmain,
                         Material *mtl,
                         const pxr::UsdShadeMaterial &usd_material)
{
  /* The Cycles outputs of the material that are connected. */
  Vector<std::pair<const char *, pxr::UsdShadeOutput>> terminals;
  const std::pair<const char *, pxr::UsdShadeOutput> outputs[] = {
      {"Surface", usd_material.GetSurfaceOutput(usdtokens::cycles)},
      {"Volume", usd_material.GetVolumeOutput(usdtokens::cycles)},
      {"Displacement", usd_material.GetDisplacementOutput(usdtokens::cycles)},
  };
  for (const auto &[socket_name, output] : outputs) {
    if (output && output.HasConnectedSource()) {
      terminals.append({socket_name, output});
      if (StringRef(socket_name) == "Displacement") {
        mtl->displacement_method = MA_DISPLACEMENT_BOTH;
      }
    }
  }
  if (terminals.is_empty()) {
    return false;
  }

  bNodeTree &ntree = *mtl->nodetree;
  CyclesNodeImporter importer(reader, bmain, ntree, usd_material, nullptr);
  importer.add_nodes();
  if (importer.is_empty()) {
    return false;
  }
  bNode *output = importer.add_output(terminals);
  importer.set_node_locations(output);

  bke::node_set_active(ntree, *output);
  BKE_ntree_update_after_single_tree_change(bmain, ntree);
  return true;
}

/** \} */

}  // namespace blender::io::usd
