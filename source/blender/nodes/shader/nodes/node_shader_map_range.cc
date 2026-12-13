/* SPDX-FileCopyrightText: 2005 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shdnodes
 */

#include <algorithm>

#include "node_shader_util.hh"
#include "node_util.hh"

#include "BLI_math_base_safe.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"

#include "FN_multi_function_builder.hh"

#include "NOD_multi_function.hh"
#include "NOD_multi_function_gpu.hh"
#include "NOD_socket_search_link.hh"

#include "RNA_access.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

namespace nodes::node_shader_map_range_cc {

NODE_STORAGE_FUNCS(NodeMapRange)

static void sh_node_map_range_declare(NodeDeclarationBuilder &b)
{
  b.is_function_node();
  b.add_input<decl::Float>("Value"_ustr).min(-10000.0f).max(10000.0f).default_value(1.0f);
  b.add_input<decl::Float>("From Min"_ustr).min(-10000.0f).max(10000.0f);
  b.add_input<decl::Float>("From Max"_ustr).min(-10000.0f).max(10000.0f).default_value(1.0f);
  b.add_input<decl::Float>("To Min"_ustr).min(-10000.0f).max(10000.0f);
  b.add_input<decl::Float>("To Max"_ustr).min(-10000.0f).max(10000.0f).default_value(1.0f);
  b.add_input<decl::Float>("Steps"_ustr).min(-10000.0f).max(10000.0f).default_value(4.0f);
  b.add_input<decl::Vector>("Vector"_ustr).min(0.0f).max(1.0f).hide_value();
  b.add_input<decl::Vector>("From Min"_ustr, "From_Min_FLOAT3"_ustr);
  b.add_input<decl::Vector>("From Max"_ustr, "From_Max_FLOAT3"_ustr).default_value(float3(1.0f));
  b.add_input<decl::Vector>("To Min"_ustr, "To_Min_FLOAT3"_ustr);
  b.add_input<decl::Vector>("To Max"_ustr, "To_Max_FLOAT3"_ustr).default_value(float3(1.0f));
  b.add_input<decl::Vector>("Steps"_ustr, "Steps_FLOAT3"_ustr).default_value(float3(4.0f));
  b.add_output<decl::Float>("Result"_ustr);
  b.add_output<decl::Vector>("Vector"_ustr);
}

static void node_shader_buts_map_range(ui::Layout &layout, bContext * /*C*/, PointerRNA *ptr)
{
  layout.prop(ptr, "data_type", ui::ITEM_R_SPLIT_EMPTY_NAME, "", ICON_NONE);
  layout.prop(ptr, "interpolation_type", ui::ITEM_R_SPLIT_EMPTY_NAME, "", ICON_NONE);
  if (!ELEM(RNA_enum_get(ptr, "interpolation_type"),
            NODE_MAP_RANGE_SMOOTHSTEP,
            NODE_MAP_RANGE_SMOOTHERSTEP))
  {
    layout.prop(ptr, "clamp", ui::ITEM_R_SPLIT_EMPTY_NAME, std::nullopt, ICON_NONE);
  }
}

static int node_shader_map_range_ui_class(const bNode *node)
{
  const NodeMapRange &storage = node_storage(*node);
  const eCustomDataType data_type = eCustomDataType(storage.data_type);
  if (data_type == CD_PROP_FLOAT3) {
    return NODE_CLASS_OP_VECTOR;
  }
  return NODE_CLASS_CONVERTER;
}

static void node_shader_update_map_range(bNodeTree *ntree, bNode *node)
{
  const NodeMapRange &storage = node_storage(*node);
  const eCustomDataType data_type = eCustomDataType(storage.data_type);
  const int type = (data_type == CD_PROP_FLOAT) ? SOCK_FLOAT : SOCK_VECTOR;

  Array<bool> new_input_availability(node->inputs.count());
  Array<bool> new_output_availability(node->outputs.count());

  for (const auto [index, socket] : node->inputs.enumerate()) {
    new_input_availability[index] = socket.type == type;
  }
  for (const auto [index, socket] : node->outputs.enumerate()) {
    new_output_availability[index] = socket.type == type;
  }

  if (storage.interpolation_type != NODE_MAP_RANGE_STEPPED) {
    if (type == SOCK_FLOAT) {
      new_input_availability[5] = false;
    }
    else {
      new_input_availability[11] = false;
    }
  }

  for (const auto [index, socket] : node->inputs.enumerate()) {
    bke::node_set_socket_availability(*ntree, socket, new_input_availability[index]);
  }
  for (const auto [index, socket] : node->outputs.enumerate()) {
    bke::node_set_socket_availability(*ntree, socket, new_output_availability[index]);
  }
}

static void node_shader_init_map_range(bNodeTree * /*ntree*/, bNode *node)
{
  NodeMapRange *data = MEM_new<NodeMapRange>(__func__);
  data->clamp = 1;
  data->data_type = CD_PROP_FLOAT;
  data->interpolation_type = NODE_MAP_RANGE_LINEAR;
  node->custom1 = true;                  /* use_clamp */
  node->custom2 = NODE_MAP_RANGE_LINEAR; /* interpolation */
  node->storage = data;
}

class SocketSearchOp {
 public:
  UString socket_name;
  eCustomDataType data_type;
  int interpolation_type = NODE_MAP_RANGE_LINEAR;

  void operator()(LinkSearchOpParams &params)
  {
    bNode &node = params.add_node("ShaderNodeMapRange"_ustr);
    node_storage(node).data_type = data_type;
    node_storage(node).interpolation_type = interpolation_type;
    params.update_and_connect_available_socket(node, socket_name);
  }
};

static std::optional<eCustomDataType> node_type_from_other_socket(const bNodeSocket &socket)
{
  switch (socket.type) {
    case SOCK_FLOAT:
    case SOCK_BOOLEAN:
    case SOCK_INT:
      return CD_PROP_FLOAT;
    case SOCK_VECTOR:
    case SOCK_RGBA:
      return CD_PROP_FLOAT3;
    default:
      return {};
  }
}

static void node_map_range_gather_link_searches(GatherLinkSearchOpParams &params)
{
  const std::optional<eCustomDataType> type = node_type_from_other_socket(params.other_socket());
  if (!type) {
    return;
  }

  if (params.in_out() == SOCK_IN) {
    if (*type == CD_PROP_FLOAT3) {
      params.add_item(IFACE_("Vector"), SocketSearchOp{"Vector"_ustr, *type}, 0);
    }
    else {
      params.add_item(IFACE_("Value"), SocketSearchOp{"Value"_ustr, *type}, 0);
    }
    params.add_item(IFACE_("From Min"), SocketSearchOp{"From Min"_ustr, *type}, -1);
    params.add_item(IFACE_("From Max"), SocketSearchOp{"From Max"_ustr, *type}, -1);
    params.add_item(IFACE_("To Min"), SocketSearchOp{"To Min"_ustr, *type}, -2);
    params.add_item(IFACE_("To Max"), SocketSearchOp{"To Max"_ustr, *type}, -2);
    params.add_item(
        IFACE_("Steps"), SocketSearchOp{"Steps"_ustr, *type, NODE_MAP_RANGE_STEPPED}, -3);
  }
  else {
    if (*type == CD_PROP_FLOAT3) {
      params.add_item(IFACE_("Vector"), SocketSearchOp{"Vector"_ustr, *type});
    }
    else {
      params.add_item(IFACE_("Result"), SocketSearchOp{"Result"_ustr, *type});
    }
  }
}

static const char *gpu_shader_get_name(int mode, bool use_vector)
{
  if (use_vector) {
    switch (mode) {
      case NODE_MAP_RANGE_LINEAR:
        return "vector_map_range_linear";
      case NODE_MAP_RANGE_STEPPED:
        return "vector_map_range_stepped";
      case NODE_MAP_RANGE_SMOOTHSTEP:
        return "vector_map_range_smoothstep";
      case NODE_MAP_RANGE_SMOOTHERSTEP:
        return "vector_map_range_smootherstep";
    }
  }
  else {
    switch (mode) {
      case NODE_MAP_RANGE_LINEAR:
        return "map_range_linear";
      case NODE_MAP_RANGE_STEPPED:
        return "map_range_stepped";
      case NODE_MAP_RANGE_SMOOTHSTEP:
        return "map_range_smoothstep";
      case NODE_MAP_RANGE_SMOOTHERSTEP:
        return "map_range_smootherstep";
    }
  }

  return nullptr;
}

static int gpu_shader_map_range(GPUMaterial *mat,
                                bNode *node,
                                bNodeExecData * /*execdata*/,
                                GPUNodeStack *in,
                                GPUNodeStack *out)
{
  const NodeMapRange &storage = node_storage(*node);
  bool use_vector = (storage.data_type == CD_PROP_FLOAT3);
  const char *name = gpu_shader_get_name(storage.interpolation_type, use_vector);
  float clamp = storage.clamp ? 1.0f : 0.0f;
  int ret = 0;
  if (name != nullptr) {
    ret = GPU_stack_link(mat, node, name, in, out, GPU_constant(&clamp));
  }
  else {
    ret = GPU_stack_link(mat, node, "map_range_linear", in, out, GPU_constant(&clamp));
  }
  if (ret && storage.clamp && !use_vector &&
      !ELEM(storage.interpolation_type, NODE_MAP_RANGE_SMOOTHSTEP, NODE_MAP_RANGE_SMOOTHERSTEP))
  {
    GPU_link(mat, "clamp_range", out[0].link, in[3].link, in[4].link, &out[0].link);
  }
  return ret;
}

static inline float clamp_range(const float value, const float min, const float max)
{
  return (min > max) ? std::clamp(value, max, min) : std::clamp(value, min, max);
}

static float3 clamp_range(const float3 value, const float3 min, const float3 max)
{
  return float3(clamp_range(value.x, min.x, max.x),
                clamp_range(value.y, min.y, max.y),
                clamp_range(value.z, min.z, max.z));
}

template<bool Clamp> static auto build_float_linear()
{
  return mf::build::SI5_SO<float, float, float, float, float, float>(
      Clamp ? "Map Range (clamped)" : "Map Range (unclamped)",
      [](float value, float from_min, float from_max, float to_min, float to_max) -> float {
        const float factor = safe_divide(value - from_min, from_max - from_min);
        float result = to_min + factor * (to_max - to_min);
        if constexpr (Clamp) {
          result = clamp_range(result, to_min, to_max);
        }
        return result;
      },
      mf::build::exec_presets::SomeSpanOrSingle<0>());
}

template<bool Clamp> static auto build_float_stepped()
{
  return mf::build::SI6_SO<float, float, float, float, float, float, float>(
      Clamp ? "Map Range Stepped (clamped)" : "Map Range Stepped (unclamped)",
      [](float value, float from_min, float from_max, float to_min, float to_max, float steps)
          -> float {
        float factor = safe_divide(value - from_min, from_max - from_min);
        factor = safe_divide(floorf(factor * (steps + 1.0f)), steps);
        float result = to_min + factor * (to_max - to_min);
        if constexpr (Clamp) {
          result = clamp_range(result, to_min, to_max);
        }
        return result;
      },
      mf::build::exec_presets::SomeSpanOrSingle<0>());
}

template<bool Clamp> static auto build_vector_linear()
{
  return mf::build::SI5_SO<float3, float3, float3, float3, float3, float3>(
      Clamp ? "Vector Map Range (clamped)" : "Vector Map Range (unclamped)",
      [](const float3 &value,
         const float3 &from_min,
         const float3 &from_max,
         const float3 &to_min,
         const float3 &to_max) -> float3 {
        float3 factor = math::safe_divide(value - from_min, from_max - from_min);
        float3 result = factor * (to_max - to_min) + to_min;
        if constexpr (Clamp) {
          result = clamp_range(result, to_min, to_max);
        }
        return result;
      },
      mf::build::exec_presets::SomeSpanOrSingle<0>());
}

template<bool Clamp> static auto build_vector_stepped()
{
  return mf::build::SI6_SO<float3, float3, float3, float3, float3, float3, float3>(
      Clamp ? "Vector Map Range Stepped (clamped)" : "Vector Map Range Stepped (unclamped)",
      [](const float3 &value,
         const float3 &from_min,
         const float3 &from_max,
         const float3 &to_min,
         const float3 &to_max,
         const float3 &steps) -> float3 {
        float3 factor = math::safe_divide(value - from_min, from_max - from_min);
        factor = math::safe_divide(math::floor(factor * (steps + 1.0f)), steps);
        float3 result = factor * (to_max - to_min) + to_min;
        if constexpr (Clamp) {
          result = clamp_range(result, to_min, to_max);
        }
        return result;
      },
      mf::build::exec_presets::SomeSpanOrSingle<0>());
}

/** The functions of the vector data type, which have a GPU implementation. */
static const mf::MultiFunction *get_vector_fn(const int interpolation_type, const bool clamp)
{
  switch (interpolation_type) {
    case NODE_MAP_RANGE_LINEAR: {
      if (clamp) {
        static auto fn = build_vector_linear<true>();
        return &fn;
      }
      static auto fn = build_vector_linear<false>();
      return &fn;
    }
    case NODE_MAP_RANGE_STEPPED: {
      if (clamp) {
        static auto fn = build_vector_stepped<true>();
        return &fn;
      }
      static auto fn = build_vector_stepped<false>();
      return &fn;
    }
    case NODE_MAP_RANGE_SMOOTHSTEP: {
      static auto fn = mf::build::SI5_SO<float3, float3, float3, float3, float3, float3>(
          "Vector Map Range Smoothstep",
          [](const float3 &value,
             const float3 &from_min,
             const float3 &from_max,
             const float3 &to_min,
             const float3 &to_max) -> float3 {
            float3 factor = math::safe_divide(value - from_min, from_max - from_min);
            clamp_v3(factor, 0.0f, 1.0f);
            factor = (float3(3.0f) - 2.0f * factor) * (factor * factor);
            return factor * (to_max - to_min) + to_min;
          },
          mf::build::exec_presets::SomeSpanOrSingle<0>());
      return &fn;
    }
    case NODE_MAP_RANGE_SMOOTHERSTEP: {
      static auto fn = mf::build::SI5_SO<float3, float3, float3, float3, float3, float3>(
          "Vector Map Range Smootherstep",
          [](const float3 &value,
             const float3 &from_min,
             const float3 &from_max,
             const float3 &to_min,
             const float3 &to_max) -> float3 {
            float3 factor = math::safe_divide(value - from_min, from_max - from_min);
            clamp_v3(factor, 0.0f, 1.0f);
            factor = factor * factor * factor * (factor * (factor * 6.0f - 15.0f) + 10.0f);
            return factor * (to_max - to_min) + to_min;
          },
          mf::build::exec_presets::SomeSpanOrSingle<0>());
      return &fn;
    }
  }
  return nullptr;
}

/** The functions of the float data type, which have a GPU implementation. */
static const mf::MultiFunction *get_float_fn(const int interpolation_type, const bool clamp)
{
  switch (interpolation_type) {
    case NODE_MAP_RANGE_LINEAR: {
      if (clamp) {
        static auto fn = build_float_linear<true>();
        return &fn;
      }
      static auto fn = build_float_linear<false>();
      return &fn;
    }
    case NODE_MAP_RANGE_STEPPED: {
      if (clamp) {
        static auto fn = build_float_stepped<true>();
        return &fn;
      }
      static auto fn = build_float_stepped<false>();
      return &fn;
    }
    case NODE_MAP_RANGE_SMOOTHSTEP: {
      static auto fn = mf::build::SI5_SO<float, float, float, float, float, float>(
          "Map Range Smoothstep",
          [](float value, float from_min, float from_max, float to_min, float to_max) -> float {
            float factor = safe_divide(value - from_min, from_max - from_min);
            factor = std::clamp(factor, 0.0f, 1.0f);
            factor = (3.0f - 2.0f * factor) * (factor * factor);
            return to_min + factor * (to_max - to_min);
          },
          mf::build::exec_presets::SomeSpanOrSingle<0>());
      return &fn;
    }
    case NODE_MAP_RANGE_SMOOTHERSTEP: {
      static auto fn = mf::build::SI5_SO<float, float, float, float, float, float>(
          "Map Range Smoothstep",
          [](float value, float from_min, float from_max, float to_min, float to_max) -> float {
            float factor = safe_divide(value - from_min, from_max - from_min);
            factor = std::clamp(factor, 0.0f, 1.0f);
            factor = factor * factor * factor * (factor * (factor * 6.0f - 15.0f) + 10.0f);
            return to_min + factor * (to_max - to_min);
          },
          mf::build::exec_presets::SomeSpanOrSingle<0>());
      return &fn;
    }
  }
  return nullptr;
}

static void sh_node_map_range_build_multi_function(NodeMultiFunctionBuilder &builder)
{
  const NodeMapRange &storage = node_storage(builder.node());
  bool clamp = storage.clamp != 0;
  int interpolation_type = storage.interpolation_type;

  switch (storage.data_type) {
    case CD_PROP_FLOAT3:
      builder.set_matching_fn(get_vector_fn(interpolation_type, clamp));
      break;
    case CD_PROP_FLOAT:
      builder.set_matching_fn(get_float_fn(interpolation_type, clamp));
      break;
  }
}

NODE_SHADER_MATERIALX_BEGIN
#ifdef WITH_MATERIALX
{
  const NodeMapRange *map_range = static_cast<NodeMapRange *>(node_->storage);
  NodeItem::Type type;
  NodeItem value = empty();
  NodeItem from_min = empty();
  NodeItem from_max = empty();
  NodeItem to_min = empty();
  NodeItem to_max = empty();
  NodeItem steps = empty();
  switch (map_range->data_type) {
    case CD_PROP_FLOAT:
      type = NodeItem::Type::Float;
      value = get_input_value("Value", type);
      from_min = get_input_value(1, type);
      from_max = get_input_value(2, type);
      to_min = get_input_value(3, type);
      to_max = get_input_value(4, type);
      if (map_range->interpolation_type == NODE_MAP_RANGE_STEPPED) {
        steps = get_input_value(5, type);
      }
      break;
    case CD_PROP_FLOAT3:
      type = NodeItem::Type::Vector3;
      value = get_input_value("Vector", type);
      from_min = get_input_value(7, type);
      from_max = get_input_value(8, type);
      to_min = get_input_value(9, type);
      to_max = get_input_value(10, type);
      if (map_range->interpolation_type == NODE_MAP_RANGE_STEPPED) {
        steps = get_input_value(11, type);
      }
      break;
    default:
      BLI_assert_unreachable();
  }

  NodeItem res = empty();
  switch (map_range->interpolation_type) {
    case NODE_MAP_RANGE_LINEAR:
      res = create_node("remap",
                        type,
                        {{"in", value},
                         {"inlow", from_min},
                         {"inhigh", from_max},
                         {"outlow", to_min},
                         {"outhigh", to_max}});
      break;
    case NODE_MAP_RANGE_STEPPED: {
      NodeItem factor = create_node(
          "remap", type, {{"in", value}, {"inlow", from_min}, {"inhigh", from_max}});
      value = (factor * (steps + val(1.0f))).floor() / steps;
      res = create_node("remap", type, {{"in", value}, {"outlow", to_min}, {"outhigh", to_max}});
      break;
    }
    case NODE_MAP_RANGE_SMOOTHSTEP:
    case NODE_MAP_RANGE_SMOOTHERSTEP:
      value = create_node(
          "smoothstep", type, {{"in", value}, {"low", from_min}, {"high", from_max}});
      res = create_node("remap", type, {{"in", value}, {"outlow", to_min}, {"outhigh", to_max}});
      break;
    default:
      BLI_assert_unreachable();
  }

  if (map_range->clamp != 0) {
    res = res.clamp(to_min, to_max);
  }
  return res;
}
#endif
NODE_SHADER_MATERIALX_END

}  // namespace nodes::node_shader_map_range_cc

void nodes::gpu_field::add_map_range_gpu_functions(StaticFunctionsGPUBuilder &builder)
{
  using Call = ShaderFunctionCall;
  /* The shader functions take the float and vector inputs of the node, of which only the vector
   * ones are available, and the clamp option: `vector_map_range_linear(value, from_min, from_max,
   * to_min, to_max, steps, v_value, v_from_min, v_from_max, v_to_min, v_to_max, v_steps,
   * use_clamp, result, v_result)`. */
  const auto add_vector = [&](const int interpolation_type, const bool clamp, const char *name) {
    const bool stepped = interpolation_type == NODE_MAP_RANGE_STEPPED;
    Vector<Call::Input> inputs(6, Call::unused(GPU_FLOAT));
    for (const int i : IndexRange(5)) {
      inputs.append(Call::parameter(i, GPU_VEC3));
    }
    inputs.append(stepped ? Call::parameter(5, GPU_VEC3) : Call::unused(GPU_VEC3));
    inputs.append(Call::constant(clamp ? 1.0f : 0.0f));
    builder.add(*node_shader_map_range_cc::get_vector_fn(interpolation_type, clamp),
                Call{name, inputs, {{GPU_FLOAT, -1}, {GPU_VEC3, 0}}});
  };
  add_vector(NODE_MAP_RANGE_LINEAR, false, "vector_map_range_linear");
  add_vector(NODE_MAP_RANGE_LINEAR, true, "vector_map_range_linear");
  add_vector(NODE_MAP_RANGE_STEPPED, false, "vector_map_range_stepped");
  add_vector(NODE_MAP_RANGE_STEPPED, true, "vector_map_range_stepped");
  /* The same function is used with and without the clamp option, which doesn't change the result.
   * Pass the default of the option. */
  add_vector(NODE_MAP_RANGE_SMOOTHSTEP, true, "vector_map_range_smoothstep");
  add_vector(NODE_MAP_RANGE_SMOOTHERSTEP, true, "vector_map_range_smootherstep");

  /* The float shader functions (`map_range_*`) handle equal bounds (`from_min == from_max`) and
   * negative step counts differently from the CPU multi-functions (and are shared with EEVEE
   * shader nodes). Compose the exact CPU formulas from the scalar math and clamp material library
   * functions instead. */
  const auto link_float_factor = [](GPUNodeGraph &graph,
                                    GPUNodeLink *value,
                                    GPUNodeLink *from_min,
                                    GPUNodeLink *from_max,
                                    GPUNodeLink **r_factor) {
    GPUNodeLink *numerator = nullptr;
    GPUNodeLink *denominator = nullptr;
    return GPU_node_graph_link(
               graph, "math_subtract", {value, from_min, GPU_constant(0.0f)}, {&numerator}) &&
           GPU_node_graph_link(
               graph, "math_subtract", {from_max, from_min, GPU_constant(0.0f)}, {&denominator}) &&
           GPU_node_graph_link(
               graph, "math_divide", {numerator, denominator, GPU_constant(0.0f)}, {r_factor});
  };

  const auto link_float_lerp = [](GPUNodeGraph &graph,
                                  GPUNodeLink *factor,
                                  GPUNodeLink *to_min,
                                  GPUNodeLink *to_max,
                                  const bool clamp,
                                  GPUNodeLink **r_result) {
    GPUNodeLink *range = nullptr;
    GPUNodeLink *scaled = nullptr;
    GPUNodeLink *result = nullptr;
    if (!GPU_node_graph_link(
            graph, "math_subtract", {to_max, to_min, GPU_constant(0.0f)}, {&range}) ||
        !GPU_node_graph_link(
            graph, "math_multiply", {factor, range, GPU_constant(0.0f)}, {&scaled}) ||
        !GPU_node_graph_link(graph, "math_add", {to_min, scaled, GPU_constant(0.0f)}, {&result}))
    {
      return false;
    }
    if (clamp && !GPU_node_graph_link(graph, "clamp_range", {result, to_min, to_max}, {&result})) {
      return false;
    }
    *r_result = result;
    return true;
  };

  const auto add_float_linear = [&](const bool clamp) {
    builder.add(*node_shader_map_range_cc::get_float_fn(NODE_MAP_RANGE_LINEAR, clamp),
                [link_float_factor, link_float_lerp, clamp](MultiFunctionGPULinkParams &params) {
                  GPUNodeLink *factor = nullptr;
                  return link_float_factor(params.graph,
                                           params.inputs[0],
                                           params.inputs[1],
                                           params.inputs[2],
                                           &factor) &&
                         link_float_lerp(params.graph,
                                         factor,
                                         params.inputs[3],
                                         params.inputs[4],
                                         clamp,
                                         &params.outputs[0]);
                });
  };
  add_float_linear(false);
  add_float_linear(true);

  const auto add_float_stepped = [&](const bool clamp) {
    builder.add(*node_shader_map_range_cc::get_float_fn(NODE_MAP_RANGE_STEPPED, clamp),
                [link_float_factor, link_float_lerp, clamp](MultiFunctionGPULinkParams &params) {
                  GPUNodeLink *factor = nullptr;
                  GPUNodeLink *steps_plus_one = nullptr;
                  GPUNodeLink *scaled = nullptr;
                  GPUNodeLink *floored = nullptr;
                  if (!link_float_factor(params.graph,
                                         params.inputs[0],
                                         params.inputs[1],
                                         params.inputs[2],
                                         &factor) ||
                      !GPU_node_graph_link(params.graph,
                                           "math_add",
                                           {params.inputs[5], GPU_constant(1.0f), GPU_constant(0.0f)},
                                           {&steps_plus_one}) ||
                      !GPU_node_graph_link(params.graph,
                                           "math_multiply",
                                           {factor, steps_plus_one, GPU_constant(0.0f)},
                                           {&scaled}) ||
                      !GPU_node_graph_link(params.graph,
                                           "math_floor",
                                           {scaled, GPU_constant(0.0f), GPU_constant(0.0f)},
                                           {&floored}) ||
                      !GPU_node_graph_link(params.graph,
                                           "math_divide",
                                           {floored, params.inputs[5], GPU_constant(0.0f)},
                                           {&factor}))
                  {
                    return false;
                  }
                  return link_float_lerp(params.graph,
                                         factor,
                                         params.inputs[3],
                                         params.inputs[4],
                                         clamp,
                                         &params.outputs[0]);
                });
  };
  add_float_stepped(false);
  add_float_stepped(true);

  builder.add(
      *node_shader_map_range_cc::get_float_fn(NODE_MAP_RANGE_SMOOTHSTEP, true),
      [link_float_factor, link_float_lerp](MultiFunctionGPULinkParams &params) {
        GPUNodeLink *factor = nullptr;
        GPUNodeLink *two_f = nullptr;
        GPUNodeLink *three_minus_two_f = nullptr;
        GPUNodeLink *f2 = nullptr;
        if (!link_float_factor(
                params.graph, params.inputs[0], params.inputs[1], params.inputs[2], &factor) ||
            !GPU_node_graph_link(params.graph,
                                 "clamp_value",
                                 {factor, GPU_constant(0.0f), GPU_constant(1.0f)},
                                 {&factor}) ||
            !GPU_node_graph_link(params.graph,
                                 "math_multiply",
                                 {GPU_constant(2.0f), factor, GPU_constant(0.0f)},
                                 {&two_f}) ||
            !GPU_node_graph_link(params.graph,
                                 "math_subtract",
                                 {GPU_constant(3.0f), two_f, GPU_constant(0.0f)},
                                 {&three_minus_two_f}) ||
            !GPU_node_graph_link(
                params.graph, "math_multiply", {factor, factor, GPU_constant(0.0f)}, {&f2}) ||
            !GPU_node_graph_link(params.graph,
                                 "math_multiply",
                                 {three_minus_two_f, f2, GPU_constant(0.0f)},
                                 {&factor}))
        {
          return false;
        }
        return link_float_lerp(params.graph,
                               factor,
                               params.inputs[3],
                               params.inputs[4],
                               false,
                               &params.outputs[0]);
      });

  builder.add(
      *node_shader_map_range_cc::get_float_fn(NODE_MAP_RANGE_SMOOTHERSTEP, true),
      [link_float_factor, link_float_lerp](MultiFunctionGPULinkParams &params) {
        GPUNodeLink *factor = nullptr;
        GPUNodeLink *f2 = nullptr;
        GPUNodeLink *f3 = nullptr;
        GPUNodeLink *t1 = nullptr;
        GPUNodeLink *t2 = nullptr;
        GPUNodeLink *t3 = nullptr;
        GPUNodeLink *t4 = nullptr;
        if (!link_float_factor(
                params.graph, params.inputs[0], params.inputs[1], params.inputs[2], &factor) ||
            !GPU_node_graph_link(params.graph,
                                 "clamp_value",
                                 {factor, GPU_constant(0.0f), GPU_constant(1.0f)},
                                 {&factor}) ||
            !GPU_node_graph_link(
                params.graph, "math_multiply", {factor, factor, GPU_constant(0.0f)}, {&f2}) ||
            !GPU_node_graph_link(
                params.graph, "math_multiply", {f2, factor, GPU_constant(0.0f)}, {&f3}) ||
            !GPU_node_graph_link(params.graph,
                                 "math_multiply",
                                 {factor, GPU_constant(6.0f), GPU_constant(0.0f)},
                                 {&t1}) ||
            !GPU_node_graph_link(params.graph,
                                 "math_subtract",
                                 {t1, GPU_constant(15.0f), GPU_constant(0.0f)},
                                 {&t2}) ||
            !GPU_node_graph_link(
                params.graph, "math_multiply", {factor, t2, GPU_constant(0.0f)}, {&t3}) ||
            !GPU_node_graph_link(
                params.graph, "math_add", {t3, GPU_constant(10.0f), GPU_constant(0.0f)}, {&t4}) ||
            !GPU_node_graph_link(
                params.graph, "math_multiply", {f3, t4, GPU_constant(0.0f)}, {&factor}))
        {
          return false;
        }
        return link_float_lerp(params.graph,
                               factor,
                               params.inputs[3],
                               params.inputs[4],
                               false,
                               &params.outputs[0]);
      });
}

void register_node_type_sh_map_range()
{
  namespace file_ns = nodes::node_shader_map_range_cc;

  static bke::bNodeType ntype;

  common_node_type_base(&ntype, "ShaderNodeMapRange"_ustr, SH_NODE_MAP_RANGE);
  ntype.ui_name = "Map Range";
  ntype.ui_description = "Remap a value from a range to a target range";
  ntype.enum_name_legacy = "MAP_RANGE";
  ntype.nclass = NODE_CLASS_CONVERTER;
  ntype.declare = file_ns::sh_node_map_range_declare;
  ntype.draw_buttons = file_ns::node_shader_buts_map_range;
  ntype.ui_class = file_ns::node_shader_map_range_ui_class;
  ntype.initfunc = file_ns::node_shader_init_map_range;
  bke::node_type_storage(ntype,
                         "NodeMapRange",
                         node_free_standard_storage<NodeMapRange>,
                         node_copy_standard_storage<NodeMapRange>);
  ntype.updatefunc = file_ns::node_shader_update_map_range;
  ntype.gpu_fn = file_ns::gpu_shader_map_range;
  ntype.build_multi_function = file_ns::sh_node_map_range_build_multi_function;
  ntype.gather_link_search_ops = file_ns::node_map_range_gather_link_searches;
  ntype.materialx_fn = file_ns::node_shader_materialx;
  bke::node_register_type(ntype);
}

}  // namespace blender
