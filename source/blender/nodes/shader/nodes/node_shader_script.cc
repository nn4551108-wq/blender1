/* SPDX-FileCopyrightText: 2005 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shdnodes
 */

#include <map>
#include <string>
#include <vector>

#include "DNA_node_types.h"
#include "RNA_types.hh"
#include "node_shader_util.hh"

#include "RNA_access.hh"

#include "MEM_guardedalloc.h"

#include "NOD_script_node.hh"

#include "BKE_main_invariants.hh"
#include "BKE_node.hh"
#include "BKE_node_tree_update.hh"

#include "BKE_main.hh"
#include "BLI_fileops.hh"
#include "BLI_string.hh"

#include "CLG_log.h"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#ifdef WITH_OSL
#  include <OSL/oslquery.h>
#endif

namespace blender {
namespace nodes::node_shader_script_cc {

static CLG_LogRef LOG = {"node.shader.script"};

namespace {

struct OSLParamMeta {
  std::string identifier;
  std::string label;
  std::string doc_string;
  std::string page;
  bool is_output = false;
  bool hide_value = false;
  bool is_slider = false;
  bool is_filename = false;
  int socket_type = SOCK_CUSTOM;

  bool has_default = false;
  float default_float4[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  int default_int = 0;
  bool default_bool = false;
  std::string default_string;

  bool has_min = false;
  float ui_min_float = 0.0f;
  int ui_min_int = 0;
  bool has_max = false;
  float ui_max_float = 0.0f;
  int ui_max_int = 0;

  /* options of a `popup` widget */
  std::vector<std::string> enum_options;
};

}  // namespace

#ifdef WITH_OSL

namespace {

int socket_type_from_osl(const OSL::TypeDesc &type, bool is_bool_widget)
{
  if (type.vecsemantics == OSL::TypeDesc::COLOR) {
    return SOCK_RGBA;
  }
  if (type.vecsemantics == OSL::TypeDesc::POINT || type.vecsemantics == OSL::TypeDesc::VECTOR ||
      type.vecsemantics == OSL::TypeDesc::NORMAL)
  {
    return SOCK_VECTOR;
  }
  if (type.aggregate == OSL::TypeDesc::SCALAR) {
    if (type.basetype == OSL::TypeDesc::INT) {
      return is_bool_widget ? SOCK_BOOLEAN : SOCK_INT;
    }
    if (type.basetype == OSL::TypeDesc::FLOAT) {
      return SOCK_FLOAT;
    }
    if (type.basetype == OSL::TypeDesc::STRING) {
      return SOCK_STRING;
    }
  }
  /*
  FIXME: Cycles doesn't support matrix types yet
  if (type.aggregate == OSL::TypeDesc::MATRIX44) {
    return SOCK_MATRIX;
  }
  */
  return SOCK_CUSTOM;
}

template<typename T>
bool get_osl_metadata(const OSL::OSLQuery::Parameter &param, const char *name, T &r_value);

bool get_osl_metadata(const OSL::OSLQuery::Parameter &param, const char *name, int &r_value)
{
  for (const OSL::OSLQuery::Parameter &meta : param.metadata) {
    if (meta.name == name && !meta.idefault.empty()) {
      r_value = meta.idefault[0];
      return true;
    }
  }
  return false;
}

bool get_osl_metadata(const OSL::OSLQuery::Parameter &param, const char *name, float &r_value)
{
  for (const OSL::OSLQuery::Parameter &meta : param.metadata) {
    if (meta.name == name && !meta.fdefault.empty()) {
      r_value = meta.fdefault[0];
      return true;
    }
  }
  return false;
}

bool get_osl_metadata(const OSL::OSLQuery::Parameter &param,
                      const char *name,
                      std::string &r_value)
{
  for (const OSL::OSLQuery::Parameter &meta : param.metadata) {
    if (meta.name == name && !meta.sdefault.empty()) {
      r_value = meta.sdefault[0].string();
      return true;
    }
  }
  return false;
}

/* Trim spaces and tabs from both ends. */
std::string trim_spaces(const std::string &value)
{
  const size_t first = value.find_first_not_of(" \t");
  if (first == std::string::npos) {
    return "";
  }
  return value.substr(first, value.find_last_not_of(" \t") - first + 1);
}

/* Split an OSL popup options string by `|` and trim whitespace around each option.
 * e.g. "optionA|optionB|optionC" -> {"optionA", "optionB", "optionC"} */
std::vector<std::string> split_options(const std::string &value)
{
  std::vector<std::string> result;
  if (value.empty()) {
    return result;
  }
  size_t start = 0;
  while (start <= value.size()) {
    const size_t bar = value.find('|', start);
    const size_t end = (bar == std::string::npos) ? value.size() : bar;

    std::string option = trim_spaces(value.substr(start, end - start));
    if (!option.empty()) {
      result.push_back(std::move(option));
    }
    if (bar == std::string::npos) {
      break;
    }
    start = bar + 1;
  }
  return result;
}

OSLParamMeta osl_param_meta_from_param(const OSL::OSLQuery::Parameter &param)
{
  OSLParamMeta pm;
  pm.identifier = param.name.string();
  pm.is_output = param.isoutput;

  std::string widget;
  get_osl_metadata(param, "widget", widget);
  const bool is_bool = (widget == "boolean" || widget == "checkBox");

  std::string label;
  get_osl_metadata(param, "label", label);
  pm.label = label.empty() ? pm.identifier : label;

  get_osl_metadata(param, "help", pm.doc_string);
  get_osl_metadata(param, "page", pm.page);

  int slider = 0;
  pm.is_slider = get_osl_metadata(param, "slider", slider) && slider != 0;
  pm.is_filename = (widget == "filename");

  if (widget == "popup" && param.type == OSL::TypeString) {
    std::string options;
    get_osl_metadata(param, "options", options);
    pm.enum_options = split_options(options);
  }

  pm.hide_value = (widget == "null") || !param.validdefault;

  if (param.isclosure) {
    pm.socket_type = SOCK_SHADER;
  }
  else {
    pm.socket_type = socket_type_from_osl(param.type, is_bool);
  }

  switch (pm.socket_type) {
    case SOCK_FLOAT:
      if (!param.fdefault.empty()) {
        pm.has_default = true;
        pm.default_float4[0] = param.fdefault[0];
      }
      pm.has_min = get_osl_metadata(param, "min", pm.ui_min_float);
      pm.has_max = get_osl_metadata(param, "max", pm.ui_max_float);
      break;
    case SOCK_BOOLEAN:
      if (!param.idefault.empty()) {
        pm.has_default = true;
        pm.default_bool = param.idefault[0] != 0;
      }
      break;
    case SOCK_INT:
      if (!param.idefault.empty()) {
        pm.has_default = true;
        pm.default_int = param.idefault[0];
      }
      pm.has_min = get_osl_metadata(param, "min", pm.ui_min_int);
      pm.has_max = get_osl_metadata(param, "max", pm.ui_max_int);
      break;
    case SOCK_VECTOR:
      if (param.fdefault.size() >= 3) {
        pm.has_default = true;
        pm.default_float4[0] = param.fdefault[0];
        pm.default_float4[1] = param.fdefault[1];
        pm.default_float4[2] = param.fdefault[2];
      }
      pm.has_min = get_osl_metadata(param, "min", pm.ui_min_float);
      pm.has_max = get_osl_metadata(param, "max", pm.ui_max_float);
      break;
    case SOCK_RGBA:
      if (param.fdefault.size() >= 3) {
        pm.has_default = true;
        pm.default_float4[0] = param.fdefault[0];
        pm.default_float4[1] = param.fdefault[1];
        pm.default_float4[2] = param.fdefault[2];
        pm.default_float4[3] = 1.0f;
      }
      break;
    case SOCK_STRING:
      if (!param.sdefault.empty()) {
        pm.has_default = true;
        pm.default_string = param.sdefault[0].string();
      }
      break;
    default:
      break;
  }

  return pm;
}

/* Shared by all query entry points below: pull params out of an
 * already-opened OSLQuery. */
void extract_params_from_query(OSL::OSLQuery &query, std::vector<OSLParamMeta> &r_params)
{
  r_params.clear();
  r_params.reserve(query.nparams());
  for (size_t i = 0; i < query.nparams(); i++) {
    const OSL::OSLQuery::Parameter *param = query.getparam(i);
    /* For now, skip params we can't represent as a single typed socket. */
    if (!param || param->varlenarray || param->type.arraylen > 1 || param->isstruct) {
      continue;
    }
    OSLParamMeta pm = osl_param_meta_from_param(*param);
    /* Skip types without a matching socket type. */
    if (pm.socket_type == SOCK_CUSTOM) {
      continue;
    }
    r_params.push_back(std::move(pm));
  }
}

bool read_text_file(const std::string &path, std::string &r_content)
{
  blender::fstream file(path, std::ios::in | std::ios::binary);
  if (!file.is_open()) {
    return false;
  }
  std::ostringstream buffer_stream;
  buffer_stream << file.rdbuf();
  r_content = buffer_stream.str();
  return !r_content.empty();
}

bool query_osl_params_from_bytecode(const std::string &bytecode,
                                    std::vector<OSLParamMeta> &r_params)
{
  OSL::OSLQuery query;
  if (!query.open_bytecode(bytecode)) {
    return false;
  }
  extract_params_from_query(query, r_params);
  return true;
}

}  // namespace

#endif /* WITH_OSL */

static void node_shader_script_declare(NodeDeclarationBuilder &b)
{
  const bNode *node = b.node_or_null();

  if (!node) {
    b.add_default_layout();
    return;
  }

  /* Declare the sockets from the node's oso bytecode. If there is no bytecode
   * yet, it fails to parse, or the application was built without OSL, the
   * existing sockets are kept as they are so links don't get broken. */
  std::vector<OSLParamMeta> params;
#ifdef WITH_OSL
  const NodeShaderScript *nss = static_cast<const NodeShaderScript *>(node->storage);
  if (!nss || !nss->bytecode || nss->bytecode[0] == '\0' ||
      !query_osl_params_from_bytecode(nss->bytecode, params))
  {
    b.add_default_layout();
    b.declaration().skip_updating_sockets = true;
    return;
  }
#else
  b.add_default_layout();
  b.declaration().skip_updating_sockets = true;
  return;
#endif

  b.use_custom_socket_order();

  /* Build the dropdown items of a popup widget. Each option is both
   * the value written to the socket and its display name. */
  auto make_enum_items = [&](const OSLParamMeta &p) -> Vector<SocketEnumItem, 0> {
    Vector<SocketEnumItem, 0> items;
    for (const std::string &option : p.enum_options) {
      items.append({option, option});
    }
    return items;
  };

  auto add_input_for_param = [&](auto &owner, const OSLParamMeta &p) {
    switch (p.socket_type) {
      case SOCK_FLOAT: {
        auto &builder = owner.template add_input<decl::Float>(UString(p.label),
                                                              UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        if (p.has_default) {
          builder.default_value(p.default_float4[0]);
        }
        if (p.has_min) {
          builder.min(p.ui_min_float);
        }
        if (p.has_max) {
          builder.max(p.ui_max_float);
        }
        if (p.is_slider) {
          builder.subtype(PROP_FACTOR);
        }
        if (p.hide_value) {
          builder.hide_value();
        }
        break;
      }
      case SOCK_INT: {
        auto &builder = owner.template add_input<decl::Int>(UString(p.label),
                                                            UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        if (p.has_default) {
          builder.default_value(p.default_int);
        }
        if (p.has_min) {
          builder.min(p.ui_min_int);
        }
        if (p.has_max) {
          builder.max(p.ui_max_int);
        }
        if (p.hide_value) {
          builder.hide_value();
        }
        break;
      }
      case SOCK_BOOLEAN: {
        auto &builder = owner.template add_input<decl::Bool>(UString(p.label),
                                                             UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        if (p.has_default) {
          builder.default_value(p.default_bool);
        }
        if (p.hide_value) {
          builder.hide_value();
        }
        break;
      }
      case SOCK_VECTOR: {
        auto &builder = owner.template add_input<decl::Vector>(UString(p.label),
                                                               UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        if (p.has_default) {
          builder.default_value({p.default_float4[0], p.default_float4[1], p.default_float4[2]});
        }
        if (p.has_min) {
          builder.min(p.ui_min_float);
        }
        if (p.has_max) {
          builder.max(p.ui_max_float);
        }
        if (p.hide_value) {
          builder.hide_value();
        }
        break;
      }
      case SOCK_RGBA: {
        auto &builder = owner.template add_input<decl::Color>(UString(p.label),
                                                              UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        if (p.has_default) {
          builder.default_value({p.default_float4[0],
                                 p.default_float4[1],
                                 p.default_float4[2],
                                 p.default_float4[3]});
        }
        if (p.hide_value) {
          builder.hide_value();
        }
        break;
      }
      case SOCK_STRING: {
        auto &builder = owner.template add_input<decl::String>(UString(p.label),
                                                               UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        if (p.has_default) {
          builder.default_value(p.default_string);
        }
        if (!p.enum_options.empty()) {
          builder.enum_items(make_enum_items(p));
        }
        if (p.is_filename) {
          builder.subtype(PROP_FILEPATH);
        }
        if (p.hide_value) {
          builder.hide_value();
        }
        break;
      }
      case SOCK_MATRIX: {
        auto &builder = owner.template add_input<decl::Matrix>(UString(p.label),
                                                               UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        break;
      }
      case SOCK_SHADER: {
        auto &builder = owner.template add_input<decl::Shader>(UString(p.label),
                                                               UString(p.identifier));
        if (!p.doc_string.empty()) {
          builder.description(p.doc_string);
        }
        break;
      }
      default:
        break;
    }
  };

  /* Outputs */
  for (const OSLParamMeta &p : params) {
    if (p.is_output) {
      auto &builder = b.add_output(
          eNodeSocketDatatype(p.socket_type), UString(p.label), UString(p.identifier));
      if (!p.doc_string.empty()) {
        builder.description(p.doc_string);
      }
    }
  }

  b.add_default_layout();

  /* Inputs. Parameters without a page go straight on the node, the rest are
   * grouped into one collapsed panel per page, in order of first appearance. */
  std::vector<const OSLParamMeta *> flat_inputs;
  std::vector<std::string> page_order;
  std::map<std::string, std::vector<const OSLParamMeta *>> paged_inputs;

  for (const OSLParamMeta &p : params) {
    if (p.is_output) {
      continue;
    }
    if (p.page.empty()) {
      flat_inputs.push_back(&p);
      continue;
    }
    if (!paged_inputs.contains(p.page)) {
      page_order.push_back(p.page);
    }
    paged_inputs[p.page].push_back(&p);
  }

  for (const OSLParamMeta *p : flat_inputs) {
    add_input_for_param(b, *p);
  }
  for (const std::string &page : page_order) {
    auto &panel = b.add_panel(UString(page)).default_closed(true);
    for (const OSLParamMeta *p : paged_inputs[page]) {
      add_input_for_param(panel, *p);
    }
  }
}

static void node_shader_buts_script(ui::Layout &layout, bContext * /*C*/, PointerRNA *ptr)
{
  {
    ui::Layout &row = layout.row(false);
    row.prop(
        ptr, "mode", ui::ITEM_R_SPLIT_EMPTY_NAME | ui::ITEM_R_EXPAND, std::nullopt, ICON_NONE);
  }

  {
    ui::Layout &row = layout.row(true);
    if (RNA_enum_get(ptr, "mode") == NODE_SCRIPT_INTERNAL) {
      row.prop(ptr, "script", ui::ITEM_R_SPLIT_EMPTY_NAME, "", ICON_NONE);
    }
    else {
      row.prop(ptr, "filepath", ui::ITEM_R_SPLIT_EMPTY_NAME, "", ICON_NONE);
    }
    row.op("node.shader_script_update", "", ICON_FILE_REFRESH);
  }
}

static void node_shader_buts_script_ex(ui::Layout &layout, bContext *C, PointerRNA *ptr)
{
  layout.separator();

  node_shader_buts_script(layout, C, ptr);
}

static void init(bNodeTree * /*ntree*/, bNode *node)
{
  NodeShaderScript *nss = MEM_new<NodeShaderScript>("shader script node");
  node->storage = nss;
}

static void node_free_script(bNode *node)
{
  NodeShaderScript *nss = static_cast<NodeShaderScript *>(node->storage);

  if (nss) {
    if (nss->bytecode) {
      MEM_delete(nss->bytecode);
    }

    MEM_delete(nss);
  }
}

static void node_copy_script(bNodeTree * /*dst_ntree*/, bNode *dest_node, const bNode *src_node)
{
  NodeShaderScript *src_nss = static_cast<NodeShaderScript *>(src_node->storage);
  NodeShaderScript *dest_nss = MEM_dupalloc(src_nss);

  if (src_nss->bytecode) {
    dest_nss->bytecode = MEM_dupalloc(src_nss->bytecode);
  }

  dest_node->storage = dest_nss;
}

}  // namespace nodes::node_shader_script_cc

namespace nodes {

bool node_shader_script_rebuild_sockets(Main &bmain,
                                        bNodeTree &ntree,
                                        bNode &node,
                                        const char *external_oso_path,
                                        std::string &r_error)
{
#ifndef WITH_OSL
  UNUSED_VARS(bmain, ntree, node, external_oso_path);
  r_error = "Blender was compiled without OSL support";
  return false;
#else
  NodeShaderScript *nss = static_cast<NodeShaderScript *>(node.storage);

  if (!nss) {
    r_error = "Node has no script data";
    return false;
  }

  if (nss->mode == NODE_SCRIPT_EXTERNAL) {
    if (!external_oso_path || external_oso_path[0] == '\0') {
      r_error = "No OSL shader file available";
      return false;
    }
    /* Allow the oso extension to be omitted. */
    std::string oso_path(external_oso_path);
    if (!oso_path.ends_with(".oso")) {
      oso_path += ".oso";
    }
    std::string bytecode;
    if (!node_shader_script_cc::read_text_file(oso_path, bytecode)) {
      r_error = "Could not read OSL shader file " + oso_path;
      return false;
    }
    OSL::OSLQuery query;
    if (!query.open_bytecode(bytecode)) {
      r_error = "OSL query failed to open " + oso_path;
      return false;
    }
    /* Only replace the stored bytecode once the new file is known to be good. */
    MEM_delete(nss->bytecode);
    nss->bytecode = BLI_strdupn(bytecode.c_str(), bytecode.size());
    nss->bytecode_hash[0] = '\0';
  }
  else {
    if (!nss->bytecode || nss->bytecode[0] == '\0') {
      r_error = "No OSL bytecode available";
      return false;
    }
    OSL::OSLQuery query;
    if (!query.open_bytecode(nss->bytecode)) {
      r_error = "OSL query failed to open the script bytecode";
      return false;
    }
  }

  /* The declaration re-queries the bytecode, which rebuilds the sockets. */
  BKE_ntree_update_tag_node_property(&ntree, &node);
  BKE_main_ensure_invariants(bmain, ntree.id);
  return true;
#endif
}

}  // namespace nodes

void register_node_type_sh_script()
{
  namespace file_ns = nodes::node_shader_script_cc;

  static bke::bNodeType ntype;

  sh_node_type_base(&ntype, "ShaderNodeScript"_ustr, SH_NODE_SCRIPT);
  ntype.ui_name = "Script";
  ntype.ui_description =
      "Generate an OSL shader from a file or text data-block.\nNote: OSL shaders are not "
      "supported on all GPU backends";
  ntype.enum_name_legacy = "SCRIPT";
  ntype.nclass = NODE_CLASS_SCRIPT;
  ntype.draw_buttons = file_ns::node_shader_buts_script;
  ntype.draw_buttons_ex = file_ns::node_shader_buts_script_ex;
  ntype.initfunc = file_ns::init;
  ntype.declare = file_ns::node_shader_script_declare;
  bke::node_type_storage(
      ntype, "NodeShaderScript", file_ns::node_free_script, file_ns::node_copy_script);

  bke::node_register_type(ntype);
}

}  // namespace blender
