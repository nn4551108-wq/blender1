/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_util.hh"
#include "shader/node_shader_util.hh"

#include "BKE_node_tree_reference_lifetimes.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"
#include "NOD_socket_search_link.hh"

#include "RNA_enum_types.hh"

#include "COM_node_operation.hh"
#include "COM_utilities.hh"

#include "FN_multi_function_builder.hh"

namespace blender {

namespace nodes::node_geo_switch_cc {

NODE_STORAGE_FUNCS(NodeSwitch)

static void node_declare(NodeDeclarationBuilder &b)
{
  auto &switch_decl = b.add_input<decl::Bool>("Switch"_ustr);
  const bNodeTree *node_tree = b.tree_or_null();
  const bNode *node = b.node_or_null();
  if (!node_tree || !node) {
    return;
  }

  if (node_tree->type == NTREE_GEOMETRY) {
    b.add_input<decl::Dynamic>("False"_ustr)
        .store_inferred_type()
        .structure_type(StructureType::Dynamic);
    b.add_input<decl::Dynamic>("True"_ustr)
        .store_inferred_type()
        .structure_type(StructureType::Dynamic);
    b.add_output<decl::Dynamic>("Output"_ustr)
        .store_inferred_type()
        .propagate_all()
        .inferred_structure_type();
    switch_decl.structure_type(StructureType::Dynamic);
    return;
  }

  const NodeSwitch &storage = node_storage(*node);
  const eNodeSocketDatatype socket_type = storage.input_type;

  auto &false_decl = b.add_input(socket_type, "False"_ustr);
  auto &true_decl = b.add_input(socket_type, "True"_ustr);
  auto &output_decl = b.add_output(socket_type, "Output"_ustr).propagate_all();

  StructureType value_structure_type = StructureType::Dynamic;
  StructureType condition_structure_type = StructureType::Dynamic;

  if (node_tree->type == NTREE_COMPOSIT) {
    const bool is_single_compositor_type = compositor::Result::is_single_value_only_type(
        compositor::socket_data_type_to_result_type(socket_type));
    if (is_single_compositor_type) {
      value_structure_type = StructureType::Single;
    }
    condition_structure_type = StructureType::Single;

    false_decl.compositor_realization_mode(CompositorInputRealizationMode::None);
    true_decl.compositor_realization_mode(CompositorInputRealizationMode::None);
  }

  switch_decl.structure_type(condition_structure_type);
  false_decl.structure_type(value_structure_type);
  true_decl.structure_type(value_structure_type);
  output_decl.structure_type(value_structure_type);
}

static void node_layout_ex(ui::Layout &layout, bContext * /*C*/, PointerRNA *ptr)
{
  layout.prop(ptr, "input_type", UI_ITEM_NONE, "", ICON_NONE);
}

static void node_init(bNodeTree *tree, bNode *node)
{
  NodeSwitch *data = MEM_new<NodeSwitch>(__func__);
  data->input_type = tree->type == NTREE_GEOMETRY ? SOCK_DYNAMIC : SOCK_RGBA;
  node->storage = data;
}

static void node_gather_link_searches(GatherLinkSearchOpParams &params)
{
  if (params.in_out() == SOCK_OUT) {
    params.add_item(IFACE_("Output"), [](LinkSearchOpParams &params) {
      bNode &node = params.add_node("GeometryNodeSwitch"_ustr);
      node_storage(node).input_type = bke::node_socket_display_type(params.socket);
      params.update_and_connect_available_socket(node, "Output"_ustr);
    });
  }
  else {
    /* Make sure the switch input comes first in the search for boolean sockets. */
    int true_false_weights = 0;
    if (params.other_socket().type == SOCK_BOOLEAN) {
      params.add_item(IFACE_("Switch"), [](LinkSearchOpParams &params) {
        bNode &node = params.add_node("GeometryNodeSwitch"_ustr);
        params.update_and_connect_available_socket(node, "Switch"_ustr);
      });
      true_false_weights--;
    }

    params.add_item(
        IFACE_("False"),
        [](LinkSearchOpParams &params) {
          bNode &node = params.add_node("GeometryNodeSwitch"_ustr);
          node_storage(node).input_type = bke::node_socket_display_type(params.socket);
          params.update_and_connect_available_socket(node, "False"_ustr);
        },
        true_false_weights);
    params.add_item(
        IFACE_("True"),
        [](LinkSearchOpParams &params) {
          bNode &node = params.add_node("GeometryNodeSwitch"_ustr);
          node_storage(node).input_type = bke::node_socket_display_type(params.socket);
          params.update_and_connect_available_socket(node, "True"_ustr);
        },
        true_false_weights);
  }
}

static const MultiFunction *get_switch_multi_function(const CPPType &base_type)
{
  const MultiFunction *switch_multi_function = nullptr;
  base_type.to_static_type_try<float,
                               int,
                               bool,
                               float2,
                               float3,
                               float4,
                               ColorGeometry4f,
                               std::string,
                               math::Quaternion,
                               float4x4,
                               MenuValue>([&]<typename T>() {
    static auto switch_fn = mf::build::SI3_SO<bool, T, T, T>(
        "Switch", [](const bool condition, const T &false_value, const T &true_value) {
          return condition ? true_value : false_value;
        });
    switch_multi_function = &switch_fn;
  });
  return switch_multi_function;
}

/**
 * The type of the switched values is only determined from the input values at run-time, so the
 * same implementation works for static socket types and the dynamic socket type.
 */
class LazyFunctionForSwitchNode : public LazyFunction {
 private:
  int32_t node_id_;

  static constexpr int false_input_index = 1;
  static constexpr int true_input_index = 2;

 public:
  LazyFunctionForSwitchNode(const bNode &node) : node_id_(node.identifier)
  {
    const CPPType &cpp_type = CPPType::get<SocketValueVariant>();
    debug_name_ = node.name;
    inputs_.append_as("Condition", cpp_type);
    inputs_.append_as("False", cpp_type, lf::ValueUsage::Maybe);
    inputs_.append_as("True", cpp_type, lf::ValueUsage::Maybe);
    outputs_.append_as("Value", cpp_type);
  }

  void execute_impl(lf::Params &params, const lf::Context &context) const override
  {
    SocketValueVariant condition_variant = params.get_input<SocketValueVariant>(0);
    if (!condition_variant.is_context_dependent_field()) {
      this->execute_single(condition_variant.ensure_type<bool>(), params);
      return;
    }

    /* Whether the values can be switched by a field depends on their types, which are only known
     * at run-time, so both inputs are needed. */
    auto *false_value = params.try_get_input_data_ptr_or_request<SocketValueVariant>(
        false_input_index);
    auto *true_value = params.try_get_input_data_ptr_or_request<SocketValueVariant>(
        true_input_index);
    if (ELEM(nullptr, false_value, true_value)) {
      /* Try again when inputs are available. */
      return;
    }
    if (!false_value->base_type() && !true_value->base_type()) {
      /* Both inputs are empty, which is possible with the dynamic socket type. */
      params.set_output(0, SocketValueVariant());
      return;
    }
    if (const CPPType *base_type = get_field_switch_base_type({false_value, true_value})) {
      this->execute_field(
          condition_variant.extract<Field<bool>>(), *false_value, *true_value, *base_type, params);
      return;
    }
    /* Fall back to the value that is chosen by a single condition. */
    this->add_field_type_error(context);
    const bool single_condition = condition_variant.copy_as<bool>();
    params.set_output(0, std::move(single_condition ? *true_value : *false_value));
  }

  void add_field_type_error(const lf::Context &context) const
  {
    auto &user_data = *static_cast<GeoNodesUserData *>(context.user_data);
    auto &local_user_data = *static_cast<GeoNodesLocalUserData *>(context.local_user_data);
    if (eval_log::NodeTreeLogger *tree_logger = local_user_data.try_get_tree_logger(user_data)) {
      tree_logger->node_warnings.append(
          *tree_logger->allocator,
          {node_id_, {NodeWarningType::Error, N_("Type cannot be switched by a field")}});
    }
  }

  void execute_single(const bool condition, lf::Params &params) const
  {
    const int input_to_forward = condition ? true_input_index : false_input_index;
    const int input_to_ignore = condition ? false_input_index : true_input_index;

    params.set_input_unused(input_to_ignore);
    void *value_to_forward = params.try_get_input_data_ptr_or_request(input_to_forward);
    if (value_to_forward == nullptr) {
      /* Try again when the value is available. */
      return;
    }

    const CPPType &type = *outputs_[0].type;
    void *output_ptr = params.get_output_data_ptr(0);
    type.move_construct(value_to_forward, output_ptr);
    params.output_set(0);
  }

  void execute_field(Field<bool> condition,
                     SocketValueVariant &false_value,
                     SocketValueVariant &true_value,
                     const CPPType &base_type,
                     lf::Params &params) const
  {
    const MultiFunction &switch_multi_function = *get_switch_multi_function(base_type);

    GField false_field = extract_field_switch_value(false_value, base_type);
    GField true_field = extract_field_switch_value(true_value, base_type);

    GField output_field{FieldOperation::from(
        switch_multi_function,
        {std::move(condition), std::move(false_field), std::move(true_field)})};

    params.set_output(0, SocketValueVariant::from(std::move(output_field)));
  }
};

using namespace blender::compositor;

class SwitchOperation : public NodeOperation {
 public:
  using NodeOperation::NodeOperation;

  void execute() override
  {
    const Result &input = this->get_input(this->get_condition() ? "True" : "False");
    Result &output = this->get_result("Output");
    output.share_data(input);
  }

  bool get_condition()
  {
    return this->get_input("Switch").get_single_value_default<bool>();
  }

  bool uses_asynchronous_execution() const override
  {
    return false;
  }
};

static NodeOperation *get_compositor_operation(Context &context, const bNode &node)
{
  return new SwitchOperation(context, node);
}

static const bNodeSocket *node_internally_linked_input(const bNodeTree & /*tree*/,
                                                       const bNode &node,
                                                       const bNodeSocket & /*output_socket*/)
{
  /* Default to the False input. */
  return &node.input_socket(1);
}

static void node_rna(StructRNA *srna)
{
  RNA_def_node_enum(srna,
                    "input_type",
                    "Input Type",
                    "",
                    rna_enum_node_socket_data_type_items,
                    NOD_stored_dynamic_type_enum_accessors(input_type),
                    SOCK_GEOMETRY,
                    [](bContext * /*C*/, PointerRNA *ptr, PropertyRNA * /*prop*/, bool *r_free) {
                      *r_free = true;
                      const bNodeTree &ntree = *id_cast<const bNodeTree *>(ptr->owner_id);
                      return enum_items_filter(
                          rna_enum_node_socket_data_type_items,
                          [&](const EnumPropertyItem &item) -> bool {
                            if (item.value == SOCK_DYNAMIC) {
                              return ntree.type == NTREE_GEOMETRY;
                            }
                            return bke::node_tree_type_supports_socket_type_static(
                                ntree.type, eNodeSocketDatatype(item.value));
                          });
                    });
}

static void register_node()
{
  static bke::bNodeType ntype;

  common_node_type_base(&ntype, "GeometryNodeSwitch"_ustr, GEO_NODE_SWITCH);
  ntype.ui_name = "Switch";
  ntype.ui_description = "Switch between two inputs";
  ntype.enum_name_legacy = "SWITCH";
  ntype.nclass = NODE_CLASS_CONVERTER;
  ntype.declare = node_declare;
  ntype.initfunc = node_init;
  bke::node_type_storage(ntype,
                         "NodeSwitch",
                         node_free_standard_storage<NodeSwitch>,
                         node_copy_standard_storage<NodeSwitch>);
  ntype.gather_link_search_ops = node_gather_link_searches;
  ntype.draw_buttons_ex = node_layout_ex;
  ntype.ignore_inferred_input_socket_visibility = true;
  ntype.internally_linked_input = node_internally_linked_input;
  ntype.get_compositor_operation = get_compositor_operation;

  bke::node_register_type(ntype);

  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(register_node)

}  // namespace nodes::node_geo_switch_cc

namespace nodes {

std::unique_ptr<LazyFunction> get_switch_node_lazy_function(const bNode &node)
{
  using namespace node_geo_switch_cc;
  BLI_assert(node.type_legacy == GEO_NODE_SWITCH);
  return std::make_unique<LazyFunctionForSwitchNode>(node);
}

}  // namespace nodes
}  // namespace blender
