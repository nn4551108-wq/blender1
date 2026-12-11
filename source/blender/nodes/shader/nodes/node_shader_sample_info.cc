/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shdnodes
 */

#include "node_shader_util.hh"

namespace blender {

namespace nodes::node_shader_sample_info_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Int>("Sample"_ustr);
  b.add_output<decl::Int>("Max Samples"_ustr);
  b.add_output<decl::Vector>("Pixel"_ustr).dimensions(2);
  b.add_output<decl::Vector>("Resolution"_ustr).dimensions(2);
}

static int node_shader_gpu_sample_info(GPUMaterial *mat,
                                       bNode *node,
                                       bNodeExecData * /*execdata*/,
                                       GPUNodeStack *in,
                                       GPUNodeStack *out)
{
  return GPU_stack_link(mat, node, "node_sample_info", in, out);
}

}  // namespace nodes::node_shader_sample_info_cc

void register_node_type_sh_sample_info()
{
  namespace file_ns = nodes::node_shader_sample_info_cc;

  static bke::bNodeType ntype;

  sh_node_type_base(&ntype, "ShaderNodeSampleInfo"_ustr);
  ntype.ui_name = "Sample Info";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.declare = file_ns::node_declare;
  ntype.gpu_fn = file_ns::node_shader_gpu_sample_info;

  bke::node_register_type(ntype);
}

}  // namespace blender
