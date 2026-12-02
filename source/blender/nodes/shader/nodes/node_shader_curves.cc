/* SPDX-FileCopyrightText: 2005 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup shdnodes
 */

#include "node_shader_util.hh"

#include "BKE_colortools.hh"

#include "BLI_math_vector_c.hh"

#include "NOD_multi_function.hh"
#include "NOD_shader_cycles.hh"

#include "node_util.hh"

namespace blender {

namespace nodes::node_shader_curves_cc {

/* -------------------------------------------------------------------- */
/** \name Cycles Node
 *
 * Cycles renders a table of values, over the range of all the curves. The curve points are kept
 * next to it.
 * \{ */

/** The Float Curve has one curve, the Vector Curves three, and the RGB Curves one more. */
static int curves_num(const bNode &node)
{
  return node.type_legacy == SH_NODE_CURVE_FLOAT ? 1 :
         node.type_legacy == SH_NODE_CURVE_RGB   ? 4 :
                                                   3;
}

static std::string points_name(const int curve)
{
  return "mapping:points_" + std::to_string(curve);
}

static std::string handle_types_name(const int curve)
{
  return "mapping:handle_types_" + std::to_string(curve);
}

/** The identifier of #CurveMapPoint.handle_type in RNA. */
static std::string handle_type_get(const CurveMapPoint &point)
{
  return (point.flag & CUMA_HANDLE_VECTOR)    ? "VECTOR" :
         (point.flag & CUMA_HANDLE_AUTO_ANIM) ? "AUTO_CLAMPED" :
                                                "AUTO";
}

static void handle_type_set(CurveMapPoint &point, const StringRef handle_type)
{
  point.flag &= ~(CUMA_HANDLE_VECTOR | CUMA_HANDLE_AUTO_ANIM);
  if (handle_type == "VECTOR") {
    point.flag |= CUMA_HANDLE_VECTOR;
  }
  else if (handle_type == "AUTO_CLAMPED") {
    point.flag |= CUMA_HANDLE_AUTO_ANIM;
  }
}

static void node_cycles_export(const bNode &node, CyclesNodeWriter &writer)
{
  CurveMapping &mapping = *static_cast<CurveMapping *>(node.storage);
  const Span<CurveMap> curves(mapping.cm, curves_num(node));

  float min_x = FLT_MAX;
  float max_x = -FLT_MAX;
  for (const CurveMap &curve : curves) {
    for (const CurveMapPoint &point : Span(curve.curve, curve.totpoint)) {
      min_x = std::min(min_x, point.x);
      max_x = std::max(max_x, point.x);
    }
  }
  BKE_curvemapping_changed_all(&mapping);
  BKE_curvemapping_init(&mapping);
  const auto evaluate = [&](const int curve, const float x) {
    return BKE_curvemap_evaluateF(&mapping, &mapping.cm[curve], x);
  };

  Array<float> values(CYCLES_TABLE_SIZE + 1);
  Array<float3> vectors(CYCLES_TABLE_SIZE + 1);
  for (const int i : values.index_range()) {
    const float x = min_x + float(i) / CYCLES_TABLE_SIZE * (max_x - min_x);
    /* The last curve of the RGB Curves applies to all the channels first. */
    const float x_rgb = curves.size() == 4 ? evaluate(3, x) : x;
    values[i] = evaluate(0, x);
    if (curves.size() > 1) {
      vectors[i] = float3(evaluate(0, x_rgb), evaluate(1, x_rgb), evaluate(2, x_rgb));
    }
  }
  if (curves.size() == 1) {
    writer.set_input_array("curve", values.as_span());
  }
  else {
    writer.set_input_array("curves", vectors.as_span());
  }
  const bool extrapolate = mapping.flag & CUMA_EXTEND_EXTRAPOLATE;
  writer.set_input("min_x", &min_x);
  writer.set_input("max_x", &max_x);
  writer.set_input("extrapolate", &extrapolate);

  for (const int curve : curves.index_range()) {
    const Span<CurveMapPoint> points(curves[curve].curve, curves[curve].totpoint);
    Array<float2> locations(points.size());
    Array<std::string> handle_types(points.size());
    for (const int i : points.index_range()) {
      locations[i] = float2(points[i].x, points[i].y);
      handle_types[i] = handle_type_get(points[i]);
    }
    writer.set_blender_array(points_name(curve), locations.as_span());
    writer.set_blender_array(handle_types_name(curve), handle_types.as_span());
  }
  writer.set_blender_properties("mapping");
}

static void curve_points_set(CurveMap &curve,
                             const Span<float2> locations,
                             const Span<std::string> handle_types)
{
  MEM_delete(curve.curve);
  curve.curve = MEM_new_array<CurveMapPoint>(locations.size(), __func__);
  curve.totpoint = locations.size();
  for (const int i : locations.index_range()) {
    curve.curve[i].x = locations[i].x;
    curve.curve[i].y = locations[i].y;
    handle_type_set(curve.curve[i],
                    handle_types.index_range().contains(i) ? handle_types[i] : "VECTOR");
  }
}

/**
 * Use the curve points when there are some. Otherwise make one point per sample of the table of
 * values, which is all that Cycles has.
 */
static void node_cycles_import(bNode &node, CyclesNodeReader &reader)
{
  CurveMapping &mapping = *static_cast<CurveMapping *>(node.storage);
  const int num = curves_num(node);
  const GArray<> table = (num == 1) ? reader.get_input_array("curve", CPPType::get<float>()) :
                                      reader.get_input_array("curves", CPPType::get<float3>());
  float min_x = 0.0f;
  float max_x = 1.0f;
  bool extrapolate = false;
  reader.get_input("min_x", &min_x);
  reader.get_input("max_x", &max_x);
  reader.get_input("extrapolate", &extrapolate);

  bool has_points = false;
  for (const int curve : IndexRange(num)) {
    const GArray<> locations = reader.get_blender_array(points_name(curve),
                                                        CPPType::get<float2>());
    const GArray<> handle_types = reader.get_blender_array(handle_types_name(curve),
                                                           CPPType::get<std::string>());
    if (!locations.is_empty()) {
      curve_points_set(mapping.cm[curve],
                       locations.as_span().typed<float2>(),
                       handle_types.as_span().typed<std::string>());
      has_points = true;
    }
  }
  if (has_points) {
    reader.get_blender_properties("mapping");
    BKE_curvemapping_changed_all(&mapping);
    return;
  }
  if (table.size() < 2) {
    return;
  }

  for (const int curve : IndexRange(std::min(num, 3))) {
    Array<float2> locations(table.size());
    for (const int i : locations.index_range()) {
      const float x = min_x + float(i) / float(table.size() - 1) * (max_x - min_x);
      const float y = (num == 1) ? table.as_span().typed<float>()[i] :
                                   table.as_span().typed<float3>()[i][curve];
      locations[i] = float2(x, y);
    }
    curve_points_set(mapping.cm[curve], locations, {});
  }
  SET_FLAG_FROM_TEST(mapping.flag, extrapolate, CUMA_EXTEND_EXTRAPOLATE);
  /* The points are where the table puts them, clipping would move them. */
  mapping.flag &= ~CUMA_DO_CLIP;
  BKE_curvemapping_changed_all(&mapping);
  reader.warn("The curves are rebuilt from a table of values, they may differ");
}

/** \} */

}  // namespace nodes::node_shader_curves_cc

namespace nodes::node_shader_curves_cc::vec {

static void sh_node_curve_vec_declare(NodeDeclarationBuilder &b)
{
  b.is_function_node();
  b.add_input<decl::Float>("Factor"_ustr, "Fac"_ustr)
      .min(0.0f)
      .max(1.0f)
      .default_value(1.0f)
      .subtype(PROP_FACTOR)
      .no_muted_links()
      .description("Amount of influence the node exerts on the output vector")
      .compositor_domain_priority(1);
  b.add_input<decl::Vector>("Vector"_ustr)
      .min(-1.0f)
      .max(1.0f)
      .description("Vector which would be mapped to the curve")
      .compositor_domain_priority(0);
  b.add_output<decl::Vector>("Vector"_ustr);
}

static void node_shader_init_curve_vec(bNodeTree * /*ntree*/, bNode *node)
{
  node->storage = BKE_curvemapping_add(3, -1.0f, -1.0f, 1.0f, 1.0f);
}

static int gpu_shader_curve_vec(GPUMaterial *mat,
                                bNode *node,
                                bNodeExecData * /*execdata*/,
                                GPUNodeStack *in,
                                GPUNodeStack *out)
{
  CurveMapping *curve_mapping = static_cast<CurveMapping *>(node->storage);

  BKE_curvemapping_init(curve_mapping);
  float *band_values;
  int band_size;
  BKE_curvemapping_table_RGBA(curve_mapping, &band_values, &band_size);
  float band_layer;
  GPUNodeLink *band_texture = GPU_color_band(mat, band_size, band_values, &band_layer);

  float start_slopes[CM_TOT];
  float end_slopes[CM_TOT];
  BKE_curvemapping_compute_slopes(curve_mapping, start_slopes, end_slopes);
  float range_minimums[CM_TOT];
  BKE_curvemapping_get_range_minimums(curve_mapping, range_minimums);
  float range_dividers[CM_TOT];
  BKE_curvemapping_compute_range_dividers(curve_mapping, range_dividers);

  return GPU_stack_link(mat,
                        node,
                        "curves_vector_mixed",
                        in,
                        out,
                        band_texture,
                        GPU_constant(&band_layer),
                        GPU_uniform(range_minimums),
                        GPU_uniform(range_dividers),
                        GPU_uniform(start_slopes),
                        GPU_uniform(end_slopes));
}

class CurveVecFunction : public mf::MultiFunction {
 private:
  /** Take ownership of the tree because it contains the curve mapping. */
  std::shared_ptr<const bNodeTree> tree_;
  const CurveMapping &cumap_;

 public:
  CurveVecFunction(const CurveMapping &cumap, std::shared_ptr<const bNodeTree> tree)
      : tree_(std::move(tree)), cumap_(cumap)
  {
    static const mf::Signature signature = []() {
      mf::Signature signature;
      mf::SignatureBuilder builder{"Curve Vec", signature};
      builder.single_input<float>("Fac");
      builder.single_input<float3>("Vector");
      builder.single_output<float3>("Vector");
      return signature;
    }();
    this->set_signature(&signature);
  }

  void call(const IndexMask &mask, mf::Params params, mf::Context /*context*/) const override
  {
    const VArray<float> &fac = params.readonly_single_input<float>(0, "Fac");
    const VArray<float3> &vec_in = params.readonly_single_input<float3>(1, "Vector");
    MutableSpan<float3> vec_out = params.uninitialized_single_output<float3>(2, "Vector");

    mask.foreach_index([&](const int64_t i) {
      BKE_curvemapping_evaluate3F(&cumap_, vec_out[i], vec_in[i]);
      if (fac[i] != 1.0f) {
        interp_v3_v3v3(vec_out[i], vec_in[i], vec_out[i], fac[i]);
      }
    });
  }

  void hash_unique(UniqueHashBytes &hash) const override
  {
    static constexpr int8_t id = 0;
    hash.add(&id);
    hash.add(&cumap_);
  }
};

static void sh_node_curve_vec_build_multi_function(NodeMultiFunctionBuilder &builder)
{
  const bNode &bnode = builder.node();
  CurveMapping *cumap = static_cast<CurveMapping *>(bnode.storage);
  BKE_curvemapping_init(cumap);
  builder.construct_and_set_matching_fn<CurveVecFunction>(*cumap, builder.shared_tree());
}

NODE_SHADER_MATERIALX_BEGIN
#ifdef WITH_MATERIALX
{
  /* TODO: implement */
  return get_input_value("Vector", NodeItem::Type::Vector3);
}
#endif
NODE_SHADER_MATERIALX_END

}  // namespace nodes::node_shader_curves_cc::vec

void register_node_type_sh_curve_vec()
{
  namespace file_ns = nodes::node_shader_curves_cc::vec;

  static bke::bNodeType ntype;

  common_node_type_base(&ntype, "ShaderNodeVectorCurve"_ustr, SH_NODE_CURVE_VEC);
  ntype.ui_name = "Vector Curves";
  ntype.ui_description = "Map input vector components with curves";
  ntype.enum_name_legacy = "CURVE_VEC";
  ntype.nclass = NODE_CLASS_OP_VECTOR;
  ntype.declare = file_ns::sh_node_curve_vec_declare;
  ntype.initfunc = file_ns::node_shader_init_curve_vec;
  ntype.default_width = bke::NodeWidth::_240;
  bke::node_type_storage(ntype, "CurveMapping", node_free_curves, node_copy_curves);
  ntype.gpu_fn = file_ns::gpu_shader_curve_vec;
  ntype.build_multi_function = file_ns::sh_node_curve_vec_build_multi_function;
  ntype.materialx_fn = file_ns::node_shader_materialx;
  ntype.cycles_export_fn = nodes::node_shader_curves_cc::node_cycles_export;
  ntype.cycles_import_fn = nodes::node_shader_curves_cc::node_cycles_import;

  bke::node_register_type(ntype);
}

/* **************** CURVE RGB  ******************** */

namespace nodes::node_shader_curves_cc::rgb {

static void sh_node_curve_rgb_declare(NodeDeclarationBuilder &b)
{
  b.is_function_node();
  b.add_input<decl::Float>("Factor"_ustr, "Fac"_ustr)
      .min(0.0f)
      .max(1.0f)
      .default_value(1.0f)
      .subtype(PROP_FACTOR)
      .no_muted_links()
      .description("Amount of influence the node exerts on the output color")
      .compositor_domain_priority(1);
  b.add_input<decl::Color>("Color"_ustr)
      .default_value({1.0f, 1.0f, 1.0f, 1.0f})
      .description("Color input on which correction will be applied")
      .compositor_domain_priority(0);
  b.add_output<decl::Color>("Color"_ustr);
}

static void node_shader_init_curve_rgb(bNodeTree * /*ntree*/, bNode *node)
{
  node->storage = BKE_curvemapping_add(4, 0.0f, 0.0f, 1.0f, 1.0f);
}

static int gpu_shader_curve_rgb(GPUMaterial *mat,
                                bNode *node,
                                bNodeExecData * /*execdata*/,
                                GPUNodeStack *in,
                                GPUNodeStack *out)
{
  CurveMapping *curve_mapping = static_cast<CurveMapping *>(node->storage);

  BKE_curvemapping_init(curve_mapping);
  float *band_values;
  int band_size;
  BKE_curvemapping_table_RGBA(curve_mapping, &band_values, &band_size);
  float band_layer;
  GPUNodeLink *band_texture = GPU_color_band(mat, band_size, band_values, &band_layer);

  float start_slopes[CM_TOT];
  float end_slopes[CM_TOT];
  BKE_curvemapping_compute_slopes(curve_mapping, start_slopes, end_slopes);
  float range_minimums[CM_TOT];
  BKE_curvemapping_get_range_minimums(curve_mapping, range_minimums);
  float range_dividers[CM_TOT];
  BKE_curvemapping_compute_range_dividers(curve_mapping, range_dividers);

  /* Shader nodes don't do white balancing. */
  float black_level[4] = {0.0f, 0.0f, 0.0f, 1.0f};
  float white_level[4] = {1.0f, 1.0f, 1.0f, 1.0f};

  /* If the RGB curves do nothing, use a function that skips RGB computations. */
  if (BKE_curvemapping_is_map_identity(curve_mapping, 0) &&
      BKE_curvemapping_is_map_identity(curve_mapping, 1) &&
      BKE_curvemapping_is_map_identity(curve_mapping, 2))
  {
    return GPU_stack_link(mat,
                          node,
                          "curves_combined_only",
                          in,
                          out,
                          GPU_constant(black_level),
                          GPU_constant(white_level),
                          band_texture,
                          GPU_constant(&band_layer),
                          GPU_uniform(&range_minimums[3]),
                          GPU_uniform(&range_dividers[3]),
                          GPU_uniform(&start_slopes[3]),
                          GPU_uniform(&end_slopes[3]));
  }

  return GPU_stack_link(mat,
                        node,
                        "curves_combined_rgb",
                        in,
                        out,
                        GPU_constant(black_level),
                        GPU_constant(white_level),
                        band_texture,
                        GPU_constant(&band_layer),
                        GPU_uniform(range_minimums),
                        GPU_uniform(range_dividers),
                        GPU_uniform(start_slopes),
                        GPU_uniform(end_slopes));
}

class CurveRGBFunction : public mf::MultiFunction {
 private:
  /** Take ownership of the tree because it contains the curve mapping. */
  std::shared_ptr<const bNodeTree> tree_;
  const CurveMapping &cumap_;

 public:
  CurveRGBFunction(const CurveMapping &cumap, std::shared_ptr<const bNodeTree> tree)
      : tree_(std::move(tree)), cumap_(cumap)
  {
    static const mf::Signature signature = []() {
      mf::Signature signature;
      mf::SignatureBuilder builder{"Curve RGB", signature};
      builder.single_input<float>("Fac");
      builder.single_input<ColorGeometry4f>("Color");
      builder.single_output<ColorGeometry4f>("Color");
      return signature;
    }();
    this->set_signature(&signature);
  }

  void call(const IndexMask &mask, mf::Params params, mf::Context /*context*/) const override
  {
    const VArray<float> &fac = params.readonly_single_input<float>(0, "Fac");
    const VArray<ColorGeometry4f> &col_in = params.readonly_single_input<ColorGeometry4f>(1,
                                                                                          "Color");
    MutableSpan<ColorGeometry4f> col_out = params.uninitialized_single_output<ColorGeometry4f>(
        2, "Color");

    mask.foreach_index([&](const int64_t i) {
      BKE_curvemapping_evaluateRGBF(&cumap_, col_out[i], col_in[i]);
      if (fac[i] != 1.0f) {
        interp_v3_v3v3(col_out[i], col_in[i], col_out[i], fac[i]);
      }
      col_out[i].a = 1.0f;
    });
  }

  void hash_unique(UniqueHashBytes &hash) const override
  {
    static constexpr int8_t id = 0;
    hash.add(&id);
    hash.add(&cumap_);
  }
};

static void sh_node_curve_rgb_build_multi_function(NodeMultiFunctionBuilder &builder)
{
  const bNode &bnode = builder.node();
  CurveMapping *cumap = static_cast<CurveMapping *>(bnode.storage);
  BKE_curvemapping_init(cumap);
  builder.construct_and_set_matching_fn<CurveRGBFunction>(*cumap, builder.shared_tree());
}

NODE_SHADER_MATERIALX_BEGIN
#ifdef WITH_MATERIALX
{
  /* TODO: implement */
  return get_input_value("Color", NodeItem::Type::Color3);
}
#endif
NODE_SHADER_MATERIALX_END

}  // namespace nodes::node_shader_curves_cc::rgb

void register_node_type_sh_curve_rgb()
{
  namespace file_ns = nodes::node_shader_curves_cc::rgb;

  static bke::bNodeType ntype;

  common_node_type_base(&ntype, "ShaderNodeRGBCurve"_ustr, SH_NODE_CURVE_RGB);
  ntype.ui_name = "RGB Curves";
  ntype.ui_description = "Apply color corrections for each color channel";
  ntype.enum_name_legacy = "CURVE_RGB";
  ntype.nclass = NODE_CLASS_OP_COLOR;
  ntype.declare = file_ns::sh_node_curve_rgb_declare;
  ntype.initfunc = file_ns::node_shader_init_curve_rgb;
  ntype.default_width = bke::NodeWidth::_240;
  bke::node_type_storage(ntype, "CurveMapping", node_free_curves, node_copy_curves);
  ntype.gpu_fn = file_ns::gpu_shader_curve_rgb;
  ntype.build_multi_function = file_ns::sh_node_curve_rgb_build_multi_function;
  ntype.materialx_fn = file_ns::node_shader_materialx;
  ntype.cycles_export_fn = nodes::node_shader_curves_cc::node_cycles_export;
  ntype.cycles_import_fn = nodes::node_shader_curves_cc::node_cycles_import;

  bke::node_register_type(ntype);
}

/* **************** CURVE FLOAT  ******************** */

namespace nodes::node_shader_curves_cc::flt {

static void sh_node_curve_float_declare(NodeDeclarationBuilder &b)
{
  b.is_function_node();
  b.add_input<decl::Float>("Factor"_ustr)
      .min(0.0f)
      .max(1.0f)
      .default_value(1.0f)
      .subtype(PROP_FACTOR)
      .no_muted_links()
      .compositor_domain_priority(1);
  b.add_input<decl::Float>("Value"_ustr)
      .default_value(1.0f)
      .is_default_link_socket()
      .compositor_domain_priority(0);
  b.add_output<decl::Float>("Value"_ustr);
}

static void node_shader_init_curve_float(bNodeTree * /*ntree*/, bNode *node)
{
  node->storage = BKE_curvemapping_add(1, 0.0f, 0.0f, 1.0f, 1.0f);
}

static int gpu_shader_curve_float(GPUMaterial *mat,
                                  bNode *node,
                                  bNodeExecData * /*execdata*/,
                                  GPUNodeStack *in,
                                  GPUNodeStack *out)
{
  CurveMapping *curve_mapping = static_cast<CurveMapping *>(node->storage);

  BKE_curvemapping_init(curve_mapping);
  float *band_values;
  int band_size;
  BKE_curvemapping_table_RGBA(curve_mapping, &band_values, &band_size);
  float band_layer;
  GPUNodeLink *band_texture = GPU_color_band(mat, band_size, band_values, &band_layer);

  float start_slopes[CM_TOT];
  float end_slopes[CM_TOT];
  BKE_curvemapping_compute_slopes(curve_mapping, start_slopes, end_slopes);
  float range_minimums[CM_TOT];
  BKE_curvemapping_get_range_minimums(curve_mapping, range_minimums);
  float range_dividers[CM_TOT];
  BKE_curvemapping_compute_range_dividers(curve_mapping, range_dividers);

  return GPU_stack_link(mat,
                        node,
                        "curves_float_mixed",
                        in,
                        out,
                        band_texture,
                        GPU_constant(&band_layer),
                        GPU_uniform(range_minimums),
                        GPU_uniform(range_dividers),
                        GPU_uniform(start_slopes),
                        GPU_uniform(end_slopes));
}

class CurveFloatFunction : public mf::MultiFunction {
 private:
  /** Take ownership of the tree because it contains the curve mapping. */
  std::shared_ptr<const bNodeTree> tree_;
  const CurveMapping &cumap_;

 public:
  CurveFloatFunction(const CurveMapping &cumap, std::shared_ptr<const bNodeTree> tree)
      : tree_(std::move(tree)), cumap_(cumap)
  {
    static const mf::Signature signature = []() {
      mf::Signature signature;
      mf::SignatureBuilder builder{"Curve Float", signature};
      builder.single_input<float>("Factor");
      builder.single_input<float>("Value");
      builder.single_output<float>("Value");
      return signature;
    }();
    this->set_signature(&signature);
  }

  void call(const IndexMask &mask, mf::Params params, mf::Context /*context*/) const override
  {
    const VArray<float> &fac = params.readonly_single_input<float>(0, "Factor");
    const VArray<float> &val_in = params.readonly_single_input<float>(1, "Value");
    MutableSpan<float> val_out = params.uninitialized_single_output<float>(2, "Value");

    mask.foreach_index([&](const int64_t i) {
      val_out[i] = BKE_curvemapping_evaluateF(&cumap_, 0, val_in[i]);
      if (fac[i] != 1.0f) {
        val_out[i] = (1.0f - fac[i]) * val_in[i] + fac[i] * val_out[i];
      }
    });
  }

  void hash_unique(UniqueHashBytes &hash) const override
  {
    static constexpr int8_t id = 0;
    hash.add(&id);
    hash.add(&cumap_);
  }
};

static void sh_node_curve_float_build_multi_function(NodeMultiFunctionBuilder &builder)
{
  const bNode &bnode = builder.node();
  CurveMapping *cumap = static_cast<CurveMapping *>(bnode.storage);
  BKE_curvemapping_init(cumap);
  builder.construct_and_set_matching_fn<CurveFloatFunction>(*cumap, builder.shared_tree());
}

NODE_SHADER_MATERIALX_BEGIN
#ifdef WITH_MATERIALX
{
  /* TODO: implement */
  return get_input_value("Value", NodeItem::Type::Float);
}
#endif
NODE_SHADER_MATERIALX_END

}  // namespace nodes::node_shader_curves_cc::flt

void register_node_type_sh_curve_float()
{
  namespace file_ns = nodes::node_shader_curves_cc::flt;

  static bke::bNodeType ntype;

  common_node_type_base(&ntype, "ShaderNodeFloatCurve"_ustr, SH_NODE_CURVE_FLOAT);
  ntype.ui_name = "Float Curve";
  ntype.ui_description = "Map an input float to a curve and outputs a float value";
  ntype.enum_name_legacy = "CURVE_FLOAT";
  ntype.nclass = NODE_CLASS_CONVERTER;
  ntype.declare = file_ns::sh_node_curve_float_declare;
  ntype.initfunc = file_ns::node_shader_init_curve_float;
  ntype.default_width = bke::NodeWidth::_240;
  bke::node_type_storage(ntype, "CurveMapping", node_free_curves, node_copy_curves);
  ntype.gpu_fn = file_ns::gpu_shader_curve_float;
  ntype.build_multi_function = file_ns::sh_node_curve_float_build_multi_function;
  ntype.materialx_fn = file_ns::node_shader_materialx;
  ntype.cycles_export_fn = nodes::node_shader_curves_cc::node_cycles_export;
  ntype.cycles_import_fn = nodes::node_shader_curves_cc::node_cycles_import;

  bke::node_register_type(ntype);
}

}  // namespace blender
