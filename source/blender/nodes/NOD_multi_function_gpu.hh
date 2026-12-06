/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * GPU implementations of multi-functions, used to evaluate fields with GPU compute shaders (see
 * #NOD_geometry_nodes_gpu_field.hh). A GPU implementation adds nodes to the graph of a GPU
 * material that compute the same outputs as the multi-function, usually by calling a function of
 * the GPU material library that is also used by the shader nodes.
 *
 * There are two kinds of GPU implementations:
 * - Multi-functions that are classes with a configuration derive from #MultiFunctionWithGPU.
 * - Multi-functions with static storage duration, like the ones of the multi-function registry,
 *   are associated with a GPU implementation by the files that define or use them, see
 *   #StaticFunctionsGPUBuilder.
 *
 * The GPU implementation only builds the graph. It doesn't need a GPU context and must not
 * create or own GPU resources. It may only depend on the multi-function itself, so that fields
 * that are equal for the CPU evaluation (see #mf::MultiFunction::hash_unique) also have the same
 * GPU code.
 */

#pragma once

#include <functional>

#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "FN_multi_function.hh"

#include "GPU_material.hh"

namespace blender::nodes::gpu_field {

/** The links of one call of a multi-function in a #GPUNodeGraph. */
struct MultiFunctionGPULinkParams {
  GPUNodeGraph &graph;
  /** The link of every input parameter, in the order of the signature. */
  Span<GPUNodeLink *> inputs;
  /** The link of every output parameter, in the order of the signature, to be set. */
  MutableSpan<GPUNodeLink *> outputs;
};

/**
 * A multi-function that can add GPU material nodes that compute the same outputs as #call. All
 * configuration that changes the GPU code has to be included in #hash_unique.
 */
class MultiFunctionWithGPU : public mf::MultiFunction {
 public:
  /** Whether #link_gpu supports the configuration of this function. */
  virtual bool has_gpu_implementation() const
  {
    return true;
  }

  /** Add the nodes to the graph and set all output links. */
  virtual bool link_gpu(MultiFunctionGPULinkParams &params) const = 0;
};

/**
 * A call of a function of the GPU material library. The functions of shader nodes usually take an
 * argument for every socket of the node, also for sockets that are unavailable and don't
 * correspond to a parameter of the multi-function. So the argument of every parameter is given
 * explicitly, the order of the arguments can be different from the signature.
 */
struct ShaderFunctionCall {
  struct Input {
    enum class Kind : int8_t {
      /** Pass the multi-function input #index. */
      Parameter,
      /** Not used by the function. Like for unavailable sockets of nodes, zero is passed. */
      Unused,
      /** Pass #value as a constant, like the settings of nodes. */
      Constant,
    };
    Kind kind;
    GPUType type;
    int index = -1;
    float value = 0.0f;
  };

  struct Output {
    GPUType type;
    /** The multi-function output that is set to the argument, or -1 when it isn't used. */
    int index = -1;
  };

  const char *name;
  Vector<Input> inputs;
  Vector<Output> outputs;
  /**
   * Function that is called instead when the first two inputs are the same link, because shader
   * compilers may simplify the expression, see #162948.
   */
  const char *same_inputs_name = nullptr;

  static Input parameter(const int index, const GPUType type)
  {
    return {Input::Kind::Parameter, type, index};
  }
  static Input unused(const GPUType type)
  {
    return {Input::Kind::Unused, type};
  }
  static Input constant(const float value)
  {
    return {Input::Kind::Constant, GPU_FLOAT, -1, value};
  }
};

/** Add a call of the shader function to the graph, see #MultiFunctionWithGPU::link_gpu. */
bool link_shader_function(const ShaderFunctionCall &call, MultiFunctionGPULinkParams &params);

/** Custom GPU implementation of a static multi-function. */
using LinkGPUFn = std::function<bool(MultiFunctionGPULinkParams &params)>;

/**
 * Associates multi-functions with static storage duration with their GPU implementations. The
 * functions are identified by their address, so they must never be freed.
 */
class StaticFunctionsGPUBuilder {
 public:
  virtual ~StaticFunctionsGPUBuilder() = default;

  /**
   * Evaluate the function with the shader function. The arguments are checked against the
   * signature, the function is not added when they don't match.
   */
  virtual void add(const mf::MultiFunction &fn, ShaderFunctionCall call) = 0;
  /** Evaluate the function with custom code. */
  virtual void add(const mf::MultiFunction &fn, LinkGPUFn link) = 0;
};

/**
 * Add the GPU implementations of static multi-functions of nodes. They are called once, when the
 * GPU implementations are used for the first time.
 */
void add_combine_xyz_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_math_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_vector_math_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_clamp_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_map_range_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_mix_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_compare_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_boolean_math_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_integer_math_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_random_value_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_separate_color_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_combine_color_gpu_functions(StaticFunctionsGPUBuilder &builder);
void add_switch_gpu_functions(StaticFunctionsGPUBuilder &builder);

/** Return the static Switch multi-function for a GPU-supported type, or null if unsupported. */
const mf::MultiFunction *get_switch_gpu_multi_function(const CPPType &type);

/** Whether the function has a GPU implementation. This doesn't need a GPU context. */
bool has_gpu_implementation(const mf::MultiFunction &fn);

/** Add the GPU material nodes of the function, see #MultiFunctionWithGPU::link_gpu. */
bool link_gpu(const mf::MultiFunction &fn, MultiFunctionGPULinkParams &params);

}  // namespace blender::nodes::gpu_field
