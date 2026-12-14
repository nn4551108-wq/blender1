/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 */

#include "BLI_array.hh"
#include "BLI_color_types.hh"
#include "BLI_map.hh"
#include "BLI_math_vector_types.hh"

#include "BKE_type_conversions.hh"

#include "IMB_colormanagement.hh"

#include "CLG_log.h"

#include "NOD_multi_function_gpu.hh"

namespace blender::nodes::gpu_field {

static CLG_LogRef LOG = {"nodes.gpu_field"};

static GPUType gpu_type_from_data_type(const mf::DataType data_type)
{
  if (!data_type.is_single()) {
    return GPU_NONE;
  }
  const CPPType &type = data_type.single_type();
  if (type.is<float>()) {
    return GPU_FLOAT;
  }
  if (type.is<float3>()) {
    return GPU_VEC3;
  }
  if (type.is<ColorGeometry4f>()) {
    return GPU_VEC4;
  }
  if (type.is<int>()) {
    return GPU_INT;
  }
  if (type.is<bool>()) {
    return GPU_BOOL;
  }
  return GPU_NONE;
}

/** Value-owned zero constant for unused shader function parameters. */
static GPUNodeLink *zero_constant_for_gpu_type(const GPUType type)
{
  switch (type) {
    case GPU_FLOAT:
      return GPU_constant(0.0f);
    case GPU_VEC3:
      return GPU_constant(float3(0.0f));
    case GPU_VEC4:
      return GPU_constant(float4(0.0f));
    case GPU_INT:
      return GPU_constant(0);
    case GPU_BOOL:
      return GPU_constant(false);
    default:
      return nullptr;
  }
}

static bool gpu_type_supports_zero_constant(const GPUType type)
{
  return ELEM(type, GPU_FLOAT, GPU_VEC3, GPU_VEC4, GPU_INT, GPU_BOOL);
}

/**
 * Check that the arguments of the call match the signature: every input and output parameter is
 * passed exactly once, with the same type.
 */
static bool call_matches_signature(const mf::MultiFunction &fn, const ShaderFunctionCall &call)
{
  Vector<int> input_params;
  Vector<int> output_params;
  for (const int param : fn.param_indices()) {
    switch (fn.param_type(param).interface_type()) {
      case mf::ParamType::Input:
        input_params.append(param);
        break;
      case mf::ParamType::Output:
        output_params.append(param);
        break;
      case mf::ParamType::Mutable:
        return false;
    }
  }
  Array<int> input_uses(input_params.size(), 0);
  for (const ShaderFunctionCall::Input &input : call.inputs) {
    if (input.kind == ShaderFunctionCall::Input::Kind::Unused &&
        !gpu_type_supports_zero_constant(input.type))
    {
      return false;
    }
    if (input.kind != ShaderFunctionCall::Input::Kind::Parameter) {
      continue;
    }
    if (!input_params.index_range().contains(input.index) ||
        gpu_type_from_data_type(fn.param_type(input_params[input.index]).data_type()) !=
            input.type)
    {
      return false;
    }
    input_uses[input.index]++;
  }
  Array<int> output_uses(output_params.size(), 0);
  for (const ShaderFunctionCall::Output &output : call.outputs) {
    if (output.index == -1) {
      continue;
    }
    if (!output_params.index_range().contains(output.index) ||
        gpu_type_from_data_type(fn.param_type(output_params[output.index]).data_type()) !=
            output.type)
    {
      return false;
    }
    output_uses[output.index]++;
  }
  const auto used_once = [](const Span<int> uses) {
    return std::all_of(uses.begin(), uses.end(), [](const int n) { return n == 1; });
  };
  return used_once(input_uses) && used_once(output_uses);
}

bool link_shader_function(const ShaderFunctionCall &call, MultiFunctionGPULinkParams &params)
{
  /* Validate all parameter links before allocating temporary constant links to avoid leaking
   * earlier temporaries on early return. */
  for (const ShaderFunctionCall::Input &input : call.inputs) {
    if (input.kind == ShaderFunctionCall::Input::Kind::Parameter &&
        params.inputs[input.index] == nullptr)
    {
      return false;
    }
  }

  Vector<GPUNodeLink *, 12> inputs;
  inputs.reserve(call.inputs.size());
  for (const ShaderFunctionCall::Input &input : call.inputs) {
    GPUNodeLink *link = nullptr;
    switch (input.kind) {
      case ShaderFunctionCall::Input::Kind::Parameter:
        link = params.inputs[input.index];
        break;
      case ShaderFunctionCall::Input::Kind::Unused:
        link = zero_constant_for_gpu_type(input.type);
        break;
      case ShaderFunctionCall::Input::Kind::Constant:
        link = GPU_constant(input.value);
        break;
    }
    BLI_assert(link != nullptr);
    inputs.append(link);
  }

  Array<GPUNodeLink *> out_links(call.outputs.size(), nullptr);
  Vector<GPUNodeLink **, 8> outputs;
  outputs.reserve(call.outputs.size());
  for (const int i : call.outputs.index_range()) {
    outputs.append(&out_links[i]);
  }

  const bool same_inputs = call.same_inputs_name && inputs.size() >= 2 && inputs[0] == inputs[1];
  if (!GPU_node_graph_link(
          params.graph, same_inputs ? call.same_inputs_name : call.name, inputs, outputs))
  {
    return false;
  }

  for (const int i : call.outputs.index_range()) {
    if (call.outputs[i].index != -1) {
      params.outputs[call.outputs[i].index] = out_links[i];
    }
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Implicit Conversions
 * \{ */

/**
 * Implicit conversions with GPU functions of the compositor library that match the CPU conversion.
 */
static void add_conversion_gpu_functions(StaticFunctionsGPUBuilder &builder)
{
  const bke::DataTypeConversions &conversions = bke::get_implicit_type_conversions();
  const auto add = [&](const CPPType &from, const CPPType &to, const char *name) {
    const mf::DataType from_type = mf::DataType::ForSingle(from);
    const mf::DataType to_type = mf::DataType::ForSingle(to);
    const mf::MultiFunction &fn = *conversions.get_conversion_multi_function(from_type, to_type);
    builder.add(
        fn,
        ShaderFunctionCall{name,
                           {ShaderFunctionCall::parameter(0, gpu_type_from_data_type(from_type))},
                           {{gpu_type_from_data_type(to_type), 0}}});
  };
  add(CPPType::get<float>(), CPPType::get<float3>(), "float_to_float3");
  add(CPPType::get<float>(), CPPType::get<ColorGeometry4f>(), "float_to_color");
  add(CPPType::get<float>(), CPPType::get<bool>(), "float_to_bool");
  add(CPPType::get<int>(), CPPType::get<float>(), "int_to_float");
  add(CPPType::get<int>(), CPPType::get<float3>(), "int_to_float3");
  add(CPPType::get<int>(), CPPType::get<ColorGeometry4f>(), "int_to_color");
  add(CPPType::get<int>(), CPPType::get<bool>(), "int_to_bool");
  add(CPPType::get<float3>(), CPPType::get<float>(), "float3_to_float");
  add(CPPType::get<float3>(), CPPType::get<ColorGeometry4f>(), "float3_to_color");
  add(CPPType::get<float3>(), CPPType::get<bool>(), "node_geometry_field_float3_to_bool");
  add(CPPType::get<ColorGeometry4f>(), CPPType::get<float3>(), "color_to_float3");
  add(CPPType::get<bool>(), CPPType::get<float>(), "bool_to_float");
  add(CPPType::get<bool>(), CPPType::get<int>(), "bool_to_int");
  add(CPPType::get<bool>(), CPPType::get<float3>(), "bool_to_float3");
  add(CPPType::get<bool>(), CPPType::get<ColorGeometry4f>(), "bool_to_color");

  /* The luminance coefficients of the CPU conversions depend on the working color space, so they
   * are only known when linking. */
  builder.add(
      *conversions.get_conversion_multi_function(mf::DataType::ForSingle<ColorGeometry4f>(),
                                                 mf::DataType::ForSingle<float>()),
      [](MultiFunctionGPULinkParams &params) {
        float3 luminance_coefficients;
        IMB_colormanagement_get_luminance_coefficients(luminance_coefficients);
        return GPU_node_graph_link(params.graph,
                                   "color_to_float",
                                   {params.inputs[0], GPU_constant(luminance_coefficients)},
                                   {&params.outputs[0]});
      });
  builder.add(
      *conversions.get_conversion_multi_function(mf::DataType::ForSingle<ColorGeometry4f>(),
                                                 mf::DataType::ForSingle<bool>()),
      [](MultiFunctionGPULinkParams &params) {
        float3 luminance_coefficients;
        IMB_colormanagement_get_luminance_coefficients(luminance_coefficients);
        return GPU_node_graph_link(params.graph,
                                   "color_to_bool",
                                   {params.inputs[0], GPU_constant(luminance_coefficients)},
                                   {&params.outputs[0]});
      });
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Dispatch
 * \{ */

class StaticFunctionsGPUMapBuilder : public StaticFunctionsGPUBuilder {
 public:
  Map<const mf::MultiFunction *, LinkGPUFn> map;

  void add(const mf::MultiFunction &fn, ShaderFunctionCall call) override
  {
    if (!call_matches_signature(fn, call)) {
      CLOG_ERROR(&LOG, "Arguments of %s don't match %s", call.name, fn.debug_name().c_str());
      BLI_assert_unreachable();
      return;
    }
    this->add(fn, [call = std::move(call)](MultiFunctionGPULinkParams &params) {
      return link_shader_function(call, params);
    });
  }

  void add(const mf::MultiFunction &fn, LinkGPUFn link) override
  {
    BLI_assert(!dynamic_cast<const MultiFunctionWithGPU *>(&fn));
    if (!map.add(&fn, std::move(link))) {
      /* A function can only have one GPU implementation. */
      CLOG_ERROR(&LOG, "GPU implementation already added: %s", fn.debug_name().c_str());
      BLI_assert_unreachable();
    }
  }
};

/**
 * The GPU implementations of multi-functions with static storage duration. The keys can't be the
 * address of a different function, because they are never freed. The map is created once, when it
 * is used for the first time, and never changed afterwards.
 */
static const Map<const mf::MultiFunction *, LinkGPUFn> &static_functions_gpu()
{
  static const Map<const mf::MultiFunction *, LinkGPUFn> map = []() {
    StaticFunctionsGPUMapBuilder builder;
    add_conversion_gpu_functions(builder);
    add_combine_xyz_gpu_functions(builder);
    add_math_gpu_functions(builder);
    add_vector_math_gpu_functions(builder);
    add_clamp_gpu_functions(builder);
    add_map_range_gpu_functions(builder);
    add_mix_gpu_functions(builder);
    add_compare_gpu_functions(builder);
    add_boolean_math_gpu_functions(builder);
    add_integer_math_gpu_functions(builder);
    add_random_value_gpu_functions(builder);
    add_separate_color_gpu_functions(builder);
    add_combine_color_gpu_functions(builder);
    add_switch_gpu_functions(builder);
    return std::move(builder.map);
  }();
  return map;
}

bool has_gpu_implementation(const mf::MultiFunction &fn)
{
  if (const auto *gpu_fn = dynamic_cast<const MultiFunctionWithGPU *>(&fn)) {
    return gpu_fn->has_gpu_implementation();
  }
  return static_functions_gpu().contains(&fn);
}

bool link_gpu(const mf::MultiFunction &fn, MultiFunctionGPULinkParams &params)
{
  if (const auto *gpu_fn = dynamic_cast<const MultiFunctionWithGPU *>(&fn)) {
    CLOG_DEBUG(&LOG, "Linking GPU implementation of function: %s", fn.debug_name().c_str());
    return gpu_fn->has_gpu_implementation() && gpu_fn->link_gpu(params);
  }
  if (const LinkGPUFn *link = static_functions_gpu().lookup_ptr(&fn)) {
    CLOG_DEBUG(&LOG, "Linking GPU implementation of static function: %s", fn.name().c_str());
    return (*link)(params);
  }
  return false;
}

/** \} */

}  // namespace blender::nodes::gpu_field
