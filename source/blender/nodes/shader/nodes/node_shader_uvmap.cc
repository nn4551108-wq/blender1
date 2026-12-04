/* SPDX-FileCopyrightText: 2005 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shdnodes
 */

#include "node_shader_util.hh"
#include "node_util.hh"

#include "BKE_context.hh"

#include "DNA_customdata_types.h"

#include "DEG_depsgraph_query.hh"

#include "ED_node.hh"

#include "RNA_access.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

namespace nodes::node_shader_uvmap_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  auto &uv_map = b.add_input<decl::String>("UV Map"_ustr)
                     .description("UV coordinates to be used for mapping")
                     .is_uv_map_name()
                     .optional_label()
                     .make_available([](bNode &node) { node.custom1 = false; });
  b.add_output<decl::Vector>("UV"_ustr);

  const bNode *node = b.node_or_null();
  if (node != nullptr) {
    uv_map.available(node->custom1 == false);
  }
}

static void node_shader_buts_uvmap(ui::Layout &layout, bContext *C, PointerRNA *ptr)
{
  layout.prop(ptr, "from_instancer", ui::ITEM_R_SPLIT_EMPTY_NAME, std::nullopt, ICON_NONE);
}

static void node_shader_init_uvmap(bNodeTree * /*ntree*/, bNode *node)
{
  NodeShaderUVMap *attr = MEM_new<NodeShaderUVMap>("NodeShaderUVMap");
  node->storage = attr;
}

static int node_shader_gpu_uvmap(GPUMaterial *mat,
                                 bNode *node,
                                 bNodeExecData * /*execdata*/,
                                 GPUNodeStack *in,
                                 GPUNodeStack *out)
{
  NodeShaderUVMap *attr = static_cast<NodeShaderUVMap *>(node->storage);

  for (bNodeSocket &sock : node->inputs) {
    if (sock.typeinfo->type != SOCK_STRING) {
      continue;
    }

    bNodeSocketValueString *value = (bNodeSocketValueString *)sock.default_value;
    const char *uv_map = value->value;

    /* NOTE: using CD_AUTO_FROM_NAME instead of CD_MTFACE as geometry nodes may overwrite data
     * which will also change the eCustomDataType. This will also make EEVEE and Cycles consistent.
     * See #93179. */
    GPUNodeLink *mtface = GPU_attribute(mat, CD_AUTO_FROM_NAME, uv_map);
    GPU_stack_link(mat, node, "node_uvmap", in, out, mtface);
    node_shader_gpu_bump_tex_coord(mat, node, &out[0].link);
  }

  return 1;
}

NODE_SHADER_MATERIALX_BEGIN
#ifdef WITH_MATERIALX
{
  /* NODE: "From Instances" not implemented */
  NodeShaderUVMap *attr = static_cast<NodeShaderUVMap *>(node_->storage);
  NodeItem res = texcoord_node(NodeItem::Type::Vector2, attr->uv_map);
  return res;
}
#endif
NODE_SHADER_MATERIALX_END

}  // namespace nodes::node_shader_uvmap_cc

/* node type definition */
void register_node_type_sh_uvmap()
{
  namespace file_ns = nodes::node_shader_uvmap_cc;

  static bke::bNodeType ntype;

  sh_node_type_base(&ntype, "ShaderNodeUVMap"_ustr, SH_NODE_UVMAP);
  ntype.ui_name = "UV Map";
  ntype.ui_description =
      "Retrieve a UV map from the geometry, or the default fallback if none is specified";
  ntype.enum_name_legacy = "UVMAP";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.declare = file_ns::node_declare;
  ntype.draw_buttons = file_ns::node_shader_buts_uvmap;
  ntype.default_width = bke::NodeWidth::_160;
  ntype.initfunc = file_ns::node_shader_init_uvmap;
  bke::node_type_storage(ntype,
                         "NodeShaderUVMap",
                         node_free_standard_storage<NodeShaderUVMap>,
                         node_copy_standard_storage<NodeShaderUVMap>);
  ntype.gpu_fn = file_ns::node_shader_gpu_uvmap;
  ntype.materialx_fn = file_ns::node_shader_materialx;

  bke::node_register_type(ntype);
}

}  // namespace blender
