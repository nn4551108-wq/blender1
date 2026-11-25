/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shdnodes
 */

#include "node_shader_util.hh"

#include "BLI_math_base_c.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

namespace nodes::node_shader_curvature_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Float>("Curvature"_ustr)
      .description(
          "Average curvature of the sampled surface. "
          "Monochrome value range with 0.5 representing flat surfaces, "
          "concavity increasing towards 0.0, and convexity increasing towards 1.0");
  b.add_output<decl::Float>("Convexity"_ustr)
      .description(
          "Average convexity of the sampled surface, "
          "with 0.0 representing flat surfaces, and convexity increasing towards 1.0");
  b.add_output<decl::Float>("Concavity"_ustr)
      .description(
          "Average concavity of the sampled surface, "
          "with 0.0 representing flat surfaces, and concavity increasing towards 1.0");
  b.add_output<decl::Color>("Both"_ustr)
      .description(
          "Curvature values composited together with "
          "convex values in the red channel, "
          "and concave values in the green channel");

  b.add_input<decl::Float>("Distance"_ustr)
      .default_value(0.01f)
      .min(0.0f)
      .max(1000.0f)
      .subtype(PROP_DISTANCE)
      .step(0.0001f)
      .precision(4)
      .description("Distance rays will travel to sample nearby surfaces");
  b.add_input<decl::Float>("Bias"_ustr)
      .default_value(0.5f)
      .min(0.0f)
      .max(1.0f)
      .subtype(PROP_FACTOR)
      .description(
          "Adjust sample weight falloff by distance from the shading point. "
          "Approaching 0.0 means samples near the shading point are weighted more heavily. "
          "0.5 means sample weight falls off linearly with distance. "
          "1.0 means samples from all distances are weighted equally");
  b.add_input<decl::Float>("Spread"_ustr)
      .default_value(0.25f)
      .min(0.0f)
      .max(1.0f)
      .subtype(PROP_FACTOR)
      .description(
          "Spread the sampling direction across the hemisphere. "
          "Approaching 0.0 means samples will be pushed away from the normal toward the equator. "
          "1.0 means the full hemisphere will be sampled from the equator to the normal");
  b.add_input<decl::Float>("Multiply"_ustr).default_value(1.0f).min(0.0f).max(1000.0f);
}

static void node_shader_buts_curvature(ui::Layout &layout, bContext * /*C*/, PointerRNA *ptr)
{
  layout.prop(ptr, "only_local", ui::ITEM_R_SPLIT_EMPTY_NAME, std::nullopt, ICON_NONE);
  layout.prop(ptr, "independent", ui::ITEM_R_SPLIT_EMPTY_NAME, std::nullopt, ICON_NONE);
  layout.prop(ptr, "use_clamp", ui::ITEM_R_SPLIT_EMPTY_NAME, std::nullopt, ICON_NONE);
  layout.prop(ptr, "num_samples", ui::ITEM_R_SPLIT_EMPTY_NAME, std::nullopt, ICON_NONE);
}

static int node_shader_gpu_curvature(GPUMaterial *mat,
                                     bNode *node,
                                     bNodeExecData * /*execdata*/,
                                     GPUNodeStack *in,
                                     GPUNodeStack *out)
{

  GPU_material_flag_set(mat, GPU_MATFLAG_CURVATURE);

  /* 4 is a rough mapping between a stochastic method and the horizon based method (need around 4x
   * less samples). 2 is because EEVEE does 2 horizon scan which multiplies the amount of samples
   * by 2. */
  float f_samples = divide_ceil_u(node->custom2, 4 * 2);

  return GPU_stack_link(mat,
                        node,
                        "node_curvature",
                        in,
                        out,
                        GPU_constant(&f_samples),
                        GPU_kernel_globals(),
                        GPU_shading_data());
}

static void node_shader_init_curvature(bNodeTree * /*ntree*/, bNode *node)
{
  node->custom1 = SHD_CURVATURE_CLAMP | SHD_CURVATURE_INDEPENDENT;
  node->custom2 = 8; /* samples */
}

NODE_SHADER_MATERIALX_BEGIN
#ifdef WITH_MATERIALX
{
  /* NOTE: This node isn't supported by MaterialX. */
  return get_output_default(socket_out_->identifier, NodeItem::Type::Any);
}
#endif
NODE_SHADER_MATERIALX_END

}  // namespace nodes::node_shader_curvature_cc

/* node type definition */
void register_node_type_sh_curvature()
{
  namespace file_ns = nodes::node_shader_curvature_cc;

  static bke::bNodeType ntype;

  sh_node_type_base(&ntype, "ShaderNodeCurvature"_ustr, SH_NODE_CURVATURE);
  ntype.ui_name = "Curvature";
  ntype.ui_description =
      "Compute angular rate of change between the shading point normal and normals of nearby "
      "geometry to produce convexity and concavity values.\nNote: only supported in "
      "Cycles, and may slow down renders";
  ntype.enum_name_legacy = "CURVATURE";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.declare = file_ns::node_declare;
  ntype.draw_buttons = file_ns::node_shader_buts_curvature;
  ntype.default_width = bke::NodeWidth::_160;
  ntype.initfunc = file_ns::node_shader_init_curvature;
  ntype.gpu_fn = file_ns::node_shader_gpu_curvature;
  ntype.materialx_fn = file_ns::node_shader_materialx;
  ntype.deduplicate_equal = bke::node_equal_common;
  ntype.deduplicate_hash = bke::node_hash_common;

  bke::node_register_type(ntype);
}

}  // namespace blender
