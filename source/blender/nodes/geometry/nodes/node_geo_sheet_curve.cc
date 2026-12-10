/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "BKE_curve.hh"
#include "BKE_curve_legacy_convert.hh"
#include "BKE_curves.hh"
#include "BLI_listbase.hh"
#include "GEO_join_geometries.hh"
#include "GEO_reorder.hh"
#include "GEO_sheet_surface.hh"
#include "node_geometry_sheet.hh"
#include <cmath>
#include <limits>

namespace blender::nodes::node_geo_sheet_curve_cc {

static const UString vectors[] = {
    "Position"_ustr, "Tangent"_ustr, "Derivative"_ustr, "Second Derivative"_ustr};
static const UString numbers[] = {"Parameter"_ustr, "Curvature"_ustr, "Angle"_ustr};
static const UString flags[] = {
    "Valid"_ustr, "Tangent Valid"_ustr, "Sampled"_ustr, "Angle Valid"_ustr};

template<bool edge> static void query_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>(edge ? "Sheet"_ustr : "Curves"_ustr)
      .supported_type(edge ? GeometryComponent::Type::Sheet : GeometryComponent::Type::Curve);
  const int t = b.add_input<decl::Float>("Parameter"_ustr)
                    .default_value(.5f)
                    .structure_type(StructureType::Dynamic)
                    .index();
  const int body = b.add_input<decl::Int>(edge ? "Body Index"_ustr : "Curve Index"_ustr)
                       .structure_type(StructureType::Dynamic)
                       .index();
  int id = body;
  if constexpr (edge) {
    id = b.add_input<decl::Int>("Edge ID"_ustr)
             .default_value(1)
             .structure_type(StructureType::Dynamic)
             .index();
  }
  b.add_input<decl::Bool>("Normalized"_ustr).default_value(true);
  std::array<int, 3> inputs = {t, body, id};
  for (auto name : vectors) {
    b.add_output<decl::Vector>(name).inferred_structure_type(inputs);
  }
  for (auto name : numbers) {
    b.add_output<decl::Float>(name).inferred_structure_type(inputs);
  }
  for (auto name : flags) {
    b.add_output<decl::Bool>(name).inferred_structure_type(inputs);
  }
}

class CurveQuery : public mf::MultiFunction {
  GeometrySet geometry_;
  float4x4 world_;
  bool edge_, normalized_;
  std::shared_ptr<Curve> legacy_;

 public:
  CurveQuery(GeometrySet geometry, float4x4 world, bool edge, bool normalized)
      : geometry_(std::move(geometry)), world_(world), edge_(edge), normalized_(normalized)
  {
    geometry_.ensure_owns_direct_data();
    if (!edge_) {
      if (const Curves *curves = geometry_.get_curves()) {
        legacy_ = std::shared_ptr<Curve>(sheet_curves_to_legacy(curves->geometry.wrap()),
                                         [](Curve *cu) { BKE_id_free(nullptr, cu); });
      }
    }
    static const mf::Signature signature = [] {
      mf::Signature r;
      mf::SignatureBuilder b{"Exact Curve Query", r};
      b.single_input<float>("Parameter");
      b.single_input<int>("Index");
      b.single_input<int>("ID");
      for (auto name : vectors) {
        b.single_output<float3>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : numbers) {
        b.single_output<float>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : flags) {
        b.single_output<bool>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      return r;
    }();
    set_signature(&signature);
  }
  void call(const IndexMask &mask, mf::Params p, mf::Context /*context*/) const override
  {
    const auto &t = p.readonly_single_input<float>(0, "Parameter");
    const auto &indices = p.readonly_single_input<int>(1, "Index");
    const auto &ids = p.readonly_single_input<int>(2, "ID");
    Vector<MutableSpan<float3>> v;
    Vector<MutableSpan<float>> f;
    Vector<MutableSpan<bool>> b;
    int socket = 3;
    for (auto name : vectors) {
      v.append(p.uninitialized_single_output_if_required<float3>(socket++, name.c_str()));
    }
    for (auto name : numbers) {
      f.append(p.uninitialized_single_output_if_required<float>(socket++, name.c_str()));
    }
    for (auto name : flags) {
      b.append(p.uninitialized_single_output_if_required<bool>(socket++, name.c_str()));
    }
    const auto *sheet = geometry_.get_component<bke::SheetComponent>();
    mask.foreach_index([&](int i) {
      sheet_query::CurveSample sample;
      if (edge_ && sheet && indices[i] >= 0 && indices[i] < sheet->bodies_num()) {
        sample = sheet_query::evaluate_edge(*sheet->get(indices[i]),
                                            ids[i],
                                            world_ * sheet->transform(indices[i]),
                                            t[i],
                                            normalized_);
      }
      else if (!edge_ && legacy_) {
        const Nurb *nu = static_cast<const Nurb *>(BLI_findlink(&legacy_->nurb, indices[i]));
        if (nu) {
          Nurb *working = sheet_surface_working_curve({legacy_.get(), nu, nullptr, world_});
          if (working) {
            sample = sheet_query::evaluate_curve(
                *working, float4x4::identity(), t[i], normalized_);
            BKE_nurb_free(working);
          }
        }
      }
      if (!v[0].is_empty()) {
        v[0][i] = float3(sample.position);
      }
      if (!v[1].is_empty()) {
        v[1][i] = float3(sample.tangent);
      }
      if (!v[2].is_empty()) {
        v[2][i] = float3(sample.derivative);
      }
      if (!v[3].is_empty()) {
        v[3][i] = float3(sample.second_derivative);
      }
      if (!f[0].is_empty()) {
        f[0][i] = float(sample.parameter);
      }
      if (!f[1].is_empty()) {
        f[1][i] = float(sample.curvature);
      }
      if (!f[2].is_empty()) {
        f[2][i] = float(sample.angle);
      }
      if (!b[0].is_empty()) {
        b[0][i] = sample.valid;
      }
      if (!b[1].is_empty()) {
        b[1][i] = sample.tangent_valid;
      }
      if (!b[2].is_empty()) {
        b[2][i] = sample.sampled;
      }
      if (!b[3].is_empty()) {
        b[3][i] = sample.angle_valid;
      }
    });
  }
  void hash_unique(UniqueHashBytes &hash) const override
  {
    hash.add(geometry_.get_component<bke::CurveComponent>());
    hash.add(geometry_.get_component<bke::SheetComponent>());
    hash.add(&world_);
    hash.add(&edge_);
    hash.add(&normalized_);
  }
};

template<bool edge> static void query_exec(GeoNodeExecParams params)
{
  auto geometry = params.extract_input<GeometrySet>(edge ? "Sheet"_ustr : "Curves"_ustr);
  auto t = params.extract_input<bke::SocketValueVariant>("Parameter"_ustr);
  auto index = params.extract_input<bke::SocketValueVariant>(edge ? "Body Index"_ustr :
                                                                    "Curve Index"_ustr);
  bke::SocketValueVariant id(0);
  if constexpr (edge) {
    id = params.extract_input<bke::SocketValueVariant>("Edge ID"_ustr);
  }
  const bool normalized = params.extract_input<bool>("Normalized"_ustr);
  Array<bke::SocketValueVariant> values(11);
  Vector<bke::SocketValueVariant *> pointers;
  for (auto &value : values) {
    pointers.append(&value);
  }
  std::string error;
  if (!execute_multi_function_on_value_variant(
          std::make_shared<CurveQuery>(
              std::move(geometry), sheet_node::tree_to_world(params), edge, normalized),
          {&t, &index, &id},
          pointers,
          params.user_data(),
          error))
  {
    params.error_message_add(NodeWarningType::Error, error);
    params.set_default_remaining_outputs();
    return;
  }
  int socket = 0;
  for (auto name : vectors) {
    params.set_output(name, std::move(values[socket++]));
  }
  for (auto name : numbers) {
    params.set_output(name, std::move(values[socket++]));
  }
  for (auto name : flags) {
    params.set_output(name, std::move(values[socket++]));
  }
}

static const UString closest_numbers[] = {"Parameter"_ustr,
                                          "Factor"_ustr,
                                          "Distance"_ustr,
                                          "Lower Bound"_ustr,
                                          "Upper Bound"_ustr,
                                          "Error Bound"_ustr,
                                          "Parameter Error Bound"_ustr};
static const UString length_numbers[] = {"Parameter"_ustr,
                                         "Factor"_ustr,
                                         "Length"_ustr,
                                         "Lower Bound"_ustr,
                                         "Upper Bound"_ustr,
                                         "Error Bound"_ustr,
                                         "Total Length"_ustr,
                                         "Total Lower Bound"_ustr,
                                         "Total Upper Bound"_ustr,
                                         "Parameter Error Bound"_ustr};
static const UString metric_flags[] = {
    "Valid"_ustr, "Converged"_ustr, "Sampled"_ustr, "Parameter Converged"_ustr};
static const UString metric_ints[] = {"Curve Index"_ustr, "Status"_ustr};

template<bool arc> static Span<UString> metric_numbers()
{
  if constexpr (arc) {
    return {length_numbers, ARRAY_SIZE(length_numbers)};
  }
  return {closest_numbers, ARRAY_SIZE(closest_numbers)};
}

template<bool arc> static void metric_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Curves"_ustr).supported_type(GeometryComponent::Type::Curve);
  int query;
  if constexpr (arc) {
    query = b.add_input<decl::Float>("Length"_ustr)
                .default_value(.5f)
                .structure_type(StructureType::Dynamic)
                .index();
    b.add_input<decl::Bool>("Fraction"_ustr)
        .default_value(true)
        .description("Interpret Length as a fraction in [0, 1], otherwise as world-space length");
  }
  else {
    query = b.add_input<decl::Vector>("Position"_ustr)
                .structure_type(StructureType::Dynamic)
                .description("Query point in world space")
                .index();
  }
  const int index = b.add_input<decl::Int>("Curve Index"_ustr)
                        .structure_type(StructureType::Dynamic)
                        .description("Zero-based spline index; Closest accepts -1 for all splines")
                        .index();
  b.add_input<decl::Float>("Tolerance"_ustr)
      .default_value(1e-5f)
      .min(1e-12f)
      .description("World-space distance or arc-length residual; never silently relaxed");
  b.add_input<decl::Int>("Max Splits"_ustr).default_value(65536).min(0).max(1048576);
  const std::array<int, 2> inputs = {query, index};
  b.add_output<decl::Vector>("Position"_ustr).inferred_structure_type(inputs);
  for (auto name : metric_numbers<arc>()) {
    auto &output = b.add_output<decl::Float>(name).inferred_structure_type(inputs);
    if (name == "Parameter Error Bound"_ustr) {
      output.description(
          "World-space residual bound including native Parameter rounding; "
          "Position and the primary bounds correspond to Factor");
    }
  }
  for (auto name : metric_flags) {
    b.add_output<decl::Bool>(name).inferred_structure_type(inputs);
  }
  b.add_output<decl::Int>("Curve Index"_ustr).inferred_structure_type(inputs);
  b.add_output<decl::Int>("Status"_ustr)
      .inferred_structure_type(inputs)
      .description(
          "0 converged, 1 budget, 2 invalid source, 3 invalid query, 4 cancelled, 5 numeric "
          "resolution");
}

template<bool arc> class MetricQuery : public mf::MultiFunction {
  GeometrySet geometry_;
  float4x4 world_;
  float tolerance_;
  int budget_;
  bool fraction_;
  sheet_node::CacheKey key_;
  Vector<sheet_query::RationalCurve> curves_;
  Vector<bool> sampled_;

 public:
  MetricQuery(GeometrySet geometry,
              float4x4 world,
              float tolerance,
              int budget,
              bool fraction,
              sheet_node::CacheKey key)
      : geometry_(std::move(geometry)),
        world_(world),
        tolerance_(tolerance),
        budget_(budget),
        fraction_(fraction),
        key_(std::move(key))
  {
    geometry_.ensure_owns_direct_data();
    if (const Curves *source = geometry_.get_curves()) {
      const auto &geometry = source->geometry.wrap();
      const auto sampled = geometry.attributes().lookup_or_default<bool>(
          "sheet_sampled", bke::AttrDomain::Curve, false);
      const auto fitted = geometry.attributes().lookup_or_default<bool>(
          "sheet_curve_approximate", bke::AttrDomain::Curve, false);
      Curve *legacy = sheet_curves_to_legacy(geometry);
      int index = 0;
      for (const Nurb &nu : legacy->nurb) {
        Nurb *working = sheet_surface_working_curve({legacy, &nu});
        curves_.append(working ? sheet_query::prepare_curve(*working, world_) :
                                 sheet_query::RationalCurve{});
        sampled_.append(sampled.varray[index] || fitted.varray[index]);
        if (working) {
          BKE_nurb_free(working);
        }
        index++;
      }
      BKE_id_free(nullptr, legacy);
      if (curves_.size() != geometry.curves_num()) {
        /* Conversion can refuse a malformed spline. Never shift subsequent indices
         * or silently omit it from an all-spline global query. */
        curves_ = Vector<sheet_query::RationalCurve>(geometry.curves_num());
        sampled_ = Vector<bool>(geometry.curves_num(), false);
      }
    }
    static const mf::Signature signature = [] {
      mf::Signature r;
      mf::SignatureBuilder b{"Bounded Curve Metric", r};
      if constexpr (arc) {
        b.single_input<float>("Query");
      }
      else {
        b.single_input<float3>("Query");
      }
      b.single_input<int>("Index");
      b.single_output<float3>("Position", mf::ParamFlag::SupportsUnusedOutput);
      for (auto name : metric_numbers<arc>()) {
        b.single_output<float>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : metric_flags) {
        b.single_output<bool>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : metric_ints) {
        b.single_output<int>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      return r;
    }();
    set_signature(&signature);
  }

  void call(const IndexMask &mask, mf::Params p, mf::Context /*context*/) const override
  {
    sheet_node::EvaluationScope evaluation(key_);
    using Query = std::conditional_t<arc, float, float3>;
    const auto &query = p.readonly_single_input<Query>(0, "Query");
    const auto &indices = p.readonly_single_input<int>(1, "Index");
    auto positions = p.uninitialized_single_output_if_required<float3>(2, "Position");
    Vector<MutableSpan<float>> numbers;
    Vector<MutableSpan<bool>> flags;
    Vector<MutableSpan<int>> integers;
    int socket = 3;
    for (auto name : metric_numbers<arc>()) {
      numbers.append(p.uninitialized_single_output_if_required<float>(socket++, name.c_str()));
    }
    for (auto name : metric_flags) {
      flags.append(p.uninitialized_single_output_if_required<bool>(socket++, name.c_str()));
    }
    for (auto name : metric_ints) {
      integers.append(p.uninitialized_single_output_if_required<int>(socket++, name.c_str()));
    }
    mask.foreach_index([&](int i) {
      sheet_query::CurveMetric result;
      int chosen = -1;
      bool sampled = false;
      auto run = [&](const int index) {
        if constexpr (arc) {
          return sheet_query::curve_length_parameter(
              curves_[index], query[i], fraction_, tolerance_, budget_);
        }
        else {
          return sheet_query::curve_closest_point(
              curves_[index], double3(query[i]), tolerance_, budget_);
        }
      };
      if (sheet_solve_cancelled()) {
        result.status = 4;
      }
      else if (indices[i] >= 0 && indices[i] < curves_.size()) {
        chosen = indices[i];
        result = run(chosen);
        sampled = sampled_[chosen];
      }
      else if (!arc && indices[i] == -1 && !curves_.is_empty()) {
        double lower = std::numeric_limits<double>::infinity();
        bool complete = true, budget_used = false;
        for (const int index : curves_.index_range()) {
          const auto candidate = run(index);
          sampled |= sampled_[index];
          if (!candidate.valid) {
            result = candidate;
            chosen = -1;
            complete = false;
            break;
          }
          lower = std::min(lower, candidate.lower);
          budget_used |= candidate.status == 1;
          if (chosen == -1 || candidate.upper < result.upper) {
            result = candidate;
            chosen = index;
          }
        }
        if (complete) {
          result.lower = lower;
          result.error_bound = result.upper - result.lower;
          result.converged = result.error_bound <= tolerance_;
          result.status = result.converged ? 0 : (budget_used ? 1 : 5);
        }
      }
      else {
        result.status = 3;
      }
      const double native = chosen >= 0 ? curves_[chosen].domain_min +
                                              result.factor * (curves_[chosen].domain_max -
                                                               curves_[chosen].domain_min) :
                                          0;
      const auto down = [](double v) {
        const float f = float(v);
        return double(f) > v ? std::nextafter(f, -std::numeric_limits<float>::infinity()) : f;
      };
      const auto up = [](double v) {
        const float f = float(v);
        return double(f) < v ? std::nextafter(f, std::numeric_limits<float>::infinity()) : f;
      };
      const float lo = down(result.lower), hi = up(result.upper);
      const float error = up(arc ? result.error_bound : double(hi) - lo);
      Vector<float> values = {
          float(native), float(result.factor), float(result.value), lo, hi, error};
      if constexpr (arc) {
        values.extend(
            {float(result.total_length), down(result.total_lower), up(result.total_upper)});
      }
      double native_error = error;
      if (result.valid && chosen >= 0) {
        const auto &curve = curves_[chosen];
        const double native_factor = std::clamp((double(float(native)) - curve.domain_min) /
                                                    (curve.domain_max - curve.domain_min),
                                                0.0,
                                                1.0);
        native_error += sheet_query::curve_subarc_length_upper(
            curve, result.factor, native_factor);
        const double3 position = sheet_query::evaluate_curve(curve, native_factor);
        native_error += math::distance(position, double3(float3(position)));
      }
      const float parameter_error = up(native_error);
      values.append(parameter_error);
      const bool valid = result.valid && std::isfinite(hi) && std::isfinite(error);
      const bool converged = valid && result.converged && error <= tolerance_;
      const bool bools[] = {valid,
                            converged,
                            sampled,
                            converged && std::isfinite(parameter_error) &&
                                parameter_error <= tolerance_};
      const int ints[] = {chosen, result.converged && !converged ? 5 : result.status};
      if (!positions.is_empty()) {
        positions[i] = float3(result.position);
      }
      for (const int j : numbers.index_range()) {
        if (!numbers[j].is_empty()) {
          numbers[j][i] = values[j];
        }
      }
      for (const int j : flags.index_range()) {
        if (!flags[j].is_empty()) {
          flags[j][i] = bools[j];
        }
      }
      for (const int j : integers.index_range()) {
        if (!integers[j].is_empty()) {
          integers[j][i] = ints[j];
        }
      }
    });
  }

  void hash_unique(UniqueHashBytes &hash) const override
  {
    hash.add(geometry_.get_component<bke::CurveComponent>());
    hash.add(&world_);
    hash.add(&tolerance_);
    hash.add(&budget_);
    hash.add(&fraction_);
  }
};

template<bool arc> static void metric_exec(GeoNodeExecParams params)
{
  auto geometry = params.extract_input<GeometrySet>("Curves"_ustr);
  auto query = params.extract_input<bke::SocketValueVariant>(arc ? "Length"_ustr :
                                                                   "Position"_ustr);
  auto index = params.extract_input<bke::SocketValueVariant>("Curve Index"_ustr);
  const bool fraction = arc ? params.extract_input<bool>("Fraction"_ustr) : false;
  const float tolerance = params.extract_input<float>("Tolerance"_ustr);
  const int budget = std::clamp(params.extract_input<int>("Max Splits"_ustr), 0, 1048576);
  Array<bke::SocketValueVariant> values(1 + metric_numbers<arc>().size() +
                                        ARRAY_SIZE(metric_flags) + ARRAY_SIZE(metric_ints));
  Vector<bke::SocketValueVariant *> pointers;
  for (auto &value : values) {
    pointers.append(&value);
  }
  std::string error;
  if (!execute_multi_function_on_value_variant(
          std::make_shared<MetricQuery<arc>>(std::move(geometry),
                                             sheet_node::tree_to_world(params),
                                             tolerance,
                                             budget,
                                             fraction,
                                             sheet_node::node_key(params)),
          {&query, &index},
          pointers,
          params.user_data(),
          error))
  {
    params.error_message_add(NodeWarningType::Error, error);
    params.set_default_remaining_outputs();
    return;
  }
  int socket = 0;
  params.set_output("Position"_ustr, std::move(values[socket++]));
  for (auto name : metric_numbers<arc>()) {
    params.set_output(name, std::move(values[socket++]));
  }
  for (auto name : metric_flags) {
    params.set_output(name, std::move(values[socket++]));
  }
  for (auto name : metric_ints) {
    params.set_output(name, std::move(values[socket++]));
  }
}

template<bool arc> static void register_metric(UString id, const char *name)
{
  static bke::bNodeType type;
  geo_node_type_base(&type, id);
  type.ui_name = name;
  type.ui_description =
      arc ? "Invert rational curve arc length with visible length brackets and convergence" :
            "Search every rational curve span with a global distance bracket";
  type.nclass = NODE_CLASS_GEOMETRY;
  type.declare = metric_declare<arc>;
  type.geometry_node_execute = metric_exec<arc>;
  bke::node_register_type(type);
}

static const EnumPropertyItem operations[] = {
    {0, "TRIM", 0, N_("Trim"), N_("Keep an exact interval by rational knot insertion")},
    {1, "SPLIT", 0, N_("Split"), N_("Split at Start, returning both exact intervals")},
    {2,
     "REPARAMETERIZE",
     0,
     N_("Reparameterize"),
     N_("Map the knot domain to Start and End without changing geometry")},
    {0, nullptr, 0, nullptr, nullptr}};

static void edit_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Curves"_ustr).supported_type(GeometryComponent::Type::Curve);
  b.add_input<decl::Menu>("Operation"_ustr).static_items(operations).default_value(MenuValue(0));
  b.add_input<decl::Bool>("Selection"_ustr).default_value(true).evaluated_geometry_field();
  b.add_input<decl::Float>("Start"_ustr).evaluated_geometry_field();
  b.add_input<decl::Float>("End"_ustr).default_value(1).evaluated_geometry_field();
  b.add_input<decl::Bool>("Normalized"_ustr).default_value(true);
  b.add_output<decl::Geometry>("Curves"_ustr).propagate_all();
  b.add_output<decl::Geometry>("Remainder"_ustr).propagate_all();
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static void copy_curve_attributes(const Curves &source, Curves &target)
{
  auto attributes = source.geometry.wrap().attributes();
  auto destination = target.geometry.wrap().attributes_for_write();
  attributes.foreach_attribute([&](const bke::AttributeIter &attr) {
    if (attr.domain != bke::AttrDomain::Curve || attr.is_builtin) {
      return;
    }
    auto writer = destination.lookup_or_add_for_write_only_span(
        attr.name, attr.domain, attr.data_type);
    if (writer) {
      attributes.lookup(attr.name).varray.materialize(writer.span.data());
      writer.finish();
    }
  });
}

static void edit_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Curves"_ustr);
  const auto selection = params.extract_input<Field<bool>>("Selection"_ustr);
  const auto start = params.extract_input<Field<float>>("Start"_ustr);
  const auto end = params.extract_input<Field<float>>("End"_ustr);
  const auto mode = params.extract_input<MenuValue>("Operation"_ustr).value;
  const bool normalized = params.extract_input<bool>("Normalized"_ustr);
  const Curves *source = geometry.get_curves();
  std::string error;
  Curve first{}, second{};
  if (!source) {
    error = "Exact Curve Edit requires curve geometry";
  }
  else {
    const auto attributes = source->geometry.wrap().attributes();
    attributes.foreach_attribute([&](const bke::AttributeIter &attr) {
      if (attr.domain == bke::AttrDomain::Point && !attr.is_builtin) {
        error =
            "Point-domain user attributes require an explicit transfer before exact knot "
            "insertion";
      }
    });
    const bke::CurvesFieldContext context(*source, bke::AttrDomain::Curve);
    fn::FieldEvaluator evaluator(context, source->geometry.wrap().curves_num());
    evaluator.add(selection);
    evaluator.add(start);
    evaluator.add(end);
    evaluator.evaluate();
    Curve *legacy = sheet_curves_to_legacy(source->geometry.wrap());
    int index = 0;
    for (const Nurb &nu : legacy->nurb) {
      if (!error.empty()) {
        break;
      }
      Nurb *a = nullptr, *b = nullptr;
      const double from = evaluator.get_evaluated<float>(1)[index];
      const double to = evaluator.get_evaluated<float>(2)[index];
      if (!evaluator.get_evaluated<bool>(0)[index]) {
        a = BKE_nurb_duplicate(&nu);
        if (mode == 1) {
          b = BKE_nurb_duplicate(&nu);
        }
      }
      else {
        Nurb *working = sheet_surface_working_curve({legacy, &nu});
        if (!working) {
          error = "An input spline could not be converted losslessly";
          break;
        }
        if (mode == 2) {
          if (!std::isfinite(from) || !std::isfinite(to) || !(to > from)) {
            error = "New knot domain must have increasing finite endpoints";
          }
          else {
            const double lo = working->knotsu[working->orderu - 1];
            const double hi = working->knotsu[KNOTSU(working) - working->orderu];
            if (!(hi > lo)) {
              error = "Invalid input knot domain";
            }
            else {
              for (int k = 0; k < KNOTSU(working); k++) {
                working->knotsu[k] = float(from +
                                           (working->knotsu[k] - lo) / (hi - lo) * (to - from));
              }
              working->flagu |= CU_NURB_CUSTOM;
              a = working;
              working = nullptr;
            }
          }
        }
        else if (mode == 1) {
          const double lo = normalized ? 0 : working->knotsu[working->orderu - 1];
          const double hi = normalized ? 1 : working->knotsu[KNOTSU(working) - working->orderu];
          a = sheet_query::curve_interval(*working, lo, from, normalized, error);
          b = sheet_query::curve_interval(*working, from, hi, normalized, error);
        }
        else {
          a = sheet_query::curve_interval(*working, from, to, normalized, error);
        }
        if (working) {
          BKE_nurb_free(working);
        }
      }
      if (a) {
        BLI_addtail(&first.nurb, a);
      }
      if (b) {
        BLI_addtail(&second.nurb, b);
      }
      if (!a || (mode == 1 && !b)) {
        if (error.empty()) {
          error = "The exact operation failed";
        }
      }
      index++;
    }
    BKE_id_free(nullptr, legacy);
  }
  GeometrySet remainder;
  if (error.empty()) {
    Curves *edited = bke::curve_legacy_to_curves(first, first.nurb);
    if (edited) {
      bke::curves_copy_parameters(*source, *edited);
      copy_curve_attributes(*source, *edited);
      if (mode == 1) {
        Curves *other = bke::curve_legacy_to_curves(second, second.nurb);
        if (other) {
          bke::curves_copy_parameters(*source, *other);
          copy_curve_attributes(*source, *other);
          remainder = GeometrySet::from_curves(other);
        }
        else {
          error = "The split remainder could not be built";
        }
      }
      if (error.empty()) {
        geometry.replace_curves(edited);
      }
      else {
        BKE_id_free(nullptr, edited);
      }
    }
    else {
      error = "No curve interval was produced";
    }
  }
  BKE_nurbList_free(&first.nurb);
  BKE_nurbList_free(&second.nurb);
  if (!error.empty()) {
    remainder.clear();
    params.error_message_add(NodeWarningType::Error, error);
  }
  params.set_output("Curves"_ustr, std::move(geometry));
  params.set_output("Remainder"_ustr, std::move(remainder));
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Error"_ustr, std::move(error));
}

template<sheet_query::CurveApproximationMode mode>
static void approximate_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Curves"_ustr).supported_type(GeometryComponent::Type::Curve);
  b.add_input<decl::Bool>("Selection"_ustr).default_value(true).evaluated_geometry_field();
  b.add_input<decl::Int>("Degree"_ustr).default_value(3).min(1).max(9).evaluated_geometry_field();
  b.add_input<decl::Int>(mode == sheet_query::CurveApproximationMode::Rebuild ?
                             "Point Count"_ustr :
                             "Max Points"_ustr)
      .default_value(mode == sheet_query::CurveApproximationMode::Rebuild ? 8 : 128)
      .min(2)
      .max(128)
      .evaluated_geometry_field();
  b.add_input<decl::Float>("Tolerance"_ustr)
      .default_value(1e-4f)
      .min(1e-12f)
      .description(
          "Full-domain world-space pointwise deviation envelope against the immediate input");
  b.add_input<decl::Int>("Max Splits"_ustr).default_value(65536).min(0).max(1048576);
  if constexpr (mode == sheet_query::CurveApproximationMode::Offset) {
    b.add_input<decl::Float>("Distance"_ustr).default_value(.1f).evaluated_geometry_field();
    b.add_input<decl::Vector>("Normal"_ustr)
        .default_value({0, 0, 1})
        .description("World-space plane normal; positive offset follows Normal cross Tangent");
  }
  b.add_output<decl::Geometry>("Curves"_ustr).propagate_all();
  b.add_output<decl::Float>("Error Bound"_ustr)
      .description("Maximum accepted edit deviation bound in world units; zero on failure");
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

template<sheet_query::CurveApproximationMode mode>
static void approximate_exec(GeoNodeExecParams params)
{
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  using Mode = sheet_query::CurveApproximationMode;
  GeometrySet geometry = params.extract_input<GeometrySet>("Curves"_ustr);
  const GeometrySet original = geometry;
  auto selection = params.extract_input<Field<bool>>("Selection"_ustr);
  auto degree = params.extract_input<Field<int>>("Degree"_ustr);
  auto count = params.extract_input<Field<int>>(mode == Mode::Rebuild ? "Point Count"_ustr :
                                                                        "Max Points"_ustr);
  sheet_query::CurveApproximationOptions options;
  options.mode = mode;
  options.tolerance = params.extract_input<float>("Tolerance"_ustr);
  options.max_splits = params.extract_input<int>("Max Splits"_ustr);
  Field<float> distance(0.0f);
  if constexpr (mode == Mode::Offset) {
    distance = params.extract_input<Field<float>>("Distance"_ustr);
    options.normal = double3(params.extract_input<float3>("Normal"_ustr));
  }
  const Curves *source = geometry.get_curves();
  const float4x4 world = sheet_node::tree_to_world(params);
  std::string error;
  double max_bound = 0;
  Curve output{};
  Vector<bool> edited;
  Vector<float> bounds, radii, tilts;
  if (!source) {
    error = "Curve approximation requires curve geometry";
  }
  else {
    const auto &curves = source->geometry.wrap();
    const bke::CurvesFieldContext context(*source, bke::AttrDomain::Curve);
    fn::FieldEvaluator evaluator(context, curves.curves_num());
    evaluator.add(selection);
    evaluator.add(degree);
    evaluator.add(count);
    evaluator.add(distance);
    evaluator.evaluate();
    bool any_selected = false;
    for (const int i : curves.curves_range()) {
      const bool selected = evaluator.get_evaluated<bool>(0)[i];
      edited.append(selected);
      any_selected |= selected;
    }
    if (!any_selected) {
      params.set_output("Curves"_ustr, std::move(geometry));
      params.set_output("Error Bound"_ustr, 0.0f);
      params.set_output("Success"_ustr, true);
      params.set_output("Error"_ustr, std::string());
      return;
    }
    const auto attributes = curves.attributes();
    attributes.foreach_attribute([&](const bke::AttributeIter &attr) {
      if (attr.domain == bke::AttrDomain::Point &&
          (!attr.is_builtin || attr.name == "id" || attr.name == "velocity"))
      {
        error =
            "Point-domain user attributes need an explicit transfer before changing curve "
            "representation";
      }
    });
    const auto radius = curves.radius();
    const auto tilt = curves.tilt();
    const auto points = curves.points_by_curve();
    for (const int i : curves.curves_range()) {
      const IndexRange range = points[i];
      const float r = range.is_empty() ? 0 : radius[range.first()];
      const float t = range.is_empty() ? 0 : tilt[range.first()];
      radii.append(r);
      tilts.append(t);
      if (evaluator.get_evaluated<bool>(0)[i]) {
        for (const int j : range) {
          if (radius[j] != r || tilt[j] != t) {
            error =
                "Nonconstant radius or tilt needs an explicit transfer before rebuilding a curve";
          }
        }
      }
    }
    IndexMaskMemory memory;
    const IndexMask selected = IndexMask::from_bools(edited, memory);
    const bke::CurvesGeometry selected_curves = bke::curves_copy_curve_selection(
        curves, selected, {});
    Curve *legacy = sheet_curves_to_legacy(selected_curves);
    if (BLI_listbase_count(&legacy->nurb) != selected.size()) {
      error = "A source spline could not be converted without losing its index";
    }
    bounds.resize(curves.curves_num(), 0.0f);
    int index = 0;
    for (const Nurb &nu : legacy->nurb) {
      if (!error.empty()) {
        break;
      }
      const int source_index = selected[index];
      double bound = 0;
      options.degree = evaluator.get_evaluated<int>(1)[source_index];
      options.points = evaluator.get_evaluated<int>(2)[source_index];
      options.distance = evaluator.get_evaluated<float>(3)[source_index];
      Nurb *result = sheet_query::approximate_curve(nu, world, options, bound, error);
      if (!result) {
        if (error.empty()) {
          error = "Curve approximation failed; original curves retained";
        }
        break;
      }
      BLI_addtail(&output.nurb, result);
      max_bound = std::max(max_bound, bound);
      const float f = float(bound);
      bounds[source_index] = double(f) < bound ?
                                 std::nextafter(f, std::numeric_limits<float>::infinity()) :
                                 f;
      index++;
    }
    BKE_id_free(nullptr, legacy);
    if (error.empty()) {
      Curves *result = bke::curve_legacy_to_curves(output, output.nurb);
      if (!result) {
        error = "No approximated curves were produced";
      }
      else {
        if (selected.size() != curves.curves_num()) {
          /* Keep unselected curves in their native representation, including Bezier handles,
           * Catmull-Rom points and even splines the legacy converter cannot represent. */
          const IndexMask unselected = selected.complement(curves.curves_range(), memory);
          Curves *rest = bke::curves_new_nomain(
              bke::curves_copy_curve_selection(curves, unselected, {}));
          std::array<GeometrySet, 2> parts = {GeometrySet::from_curves(result),
                                              GeometrySet::from_curves(rest)};
          const GeometrySet joined = geometry::join_geometries(parts, {});
          Array<int> old_by_new(curves.curves_num());
          int chosen = 0, untouched = selected.size();
          for (const int i : curves.curves_range()) {
            old_by_new[i] = edited[i] ? chosen++ : untouched++;
          }
          result = geometry::reorder_curves(*joined.get_curves(), old_by_new, {});
        }
        auto &dst = result->geometry.wrap();
        auto target = dst.attributes_for_write();
        bke::curves_copy_parameters(*source, *result);
        /* Keep source paths, owners, materials and all other curve-domain metadata;
         * only the three representation attributes belong to the new spline. */
        attributes.foreach_attribute([&](const bke::AttributeIter &attr) {
          if (attr.domain != bke::AttrDomain::Curve || attr.name == "curve_type" ||
              attr.name == "nurbs_order" || attr.name == "knots_mode")
          {
            return;
          }
          auto writer = target.lookup_or_add_for_write_only_span(
              attr.name, attr.domain, attr.data_type);
          if (writer) {
            attributes.lookup(attr.name).varray.materialize(writer.span.data());
            writer.finish();
          }
        });
        auto approximate = target.lookup_or_add_for_write_span<bool>("sheet_curve_approximate",
                                                                     bke::AttrDomain::Curve);
        auto envelope = target.lookup_or_add_for_write_span<float>("sheet_curve_edit_error_bound",
                                                                   bke::AttrDomain::Curve);
        const auto dst_points = dst.points_by_curve();
        auto dst_radius = dst.radius_for_write();
        auto dst_tilt = dst.tilt_for_write();
        const auto source_radius = curves.radius();
        const auto source_tilt = curves.tilt();
        for (const int i : dst.curves_range()) {
          if (edited[i]) {
            approximate.span[i] = true;
            envelope.span[i] = bounds[i];
            dst_radius.slice(dst_points[i]).fill(radii[i]);
            dst_tilt.slice(dst_points[i]).fill(tilts[i]);
          }
          else {
            for (const int j : dst_points[i].index_range()) {
              dst_radius[dst_points[i][j]] = source_radius[points[i][j]];
              dst_tilt[dst_points[i][j]] = source_tilt[points[i][j]];
            }
          }
        }
        approximate.finish();
        envelope.finish();
        geometry.replace_curves(result);
      }
    }
  }
  BKE_nurbList_free(&output.nurb);
  if (sheet_solve_cancelled(true)) {
    geometry = original;
    error = "Curve solve cancelled; original input retained";
  }
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Error, error);
  }
  const float bound = float(max_bound);
  params.set_output("Curves"_ustr, std::move(geometry));
  params.set_output("Error Bound"_ustr,
                    error.empty() ?
                        (double(bound) < max_bound ?
                             std::nextafter(bound, std::numeric_limits<float>::infinity()) :
                             bound) :
                        0.0f);
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Error"_ustr, std::move(error));
}

template<sheet_query::CurveApproximationMode mode>
static void register_approximate(UString id, const char *name)
{
  static bke::bNodeType type;
  geo_node_type_base(&type, id);
  type.ui_name = name;
  type.ui_description = mode == sheet_query::CurveApproximationMode::Offset ?
                            "Fit raw planar normal offsets with a full-domain deviation envelope; "
                            "no corner joins or self-intersection trimming" :
                            "Approximate curves only when a full-domain world-space deviation "
                            "envelope meets tolerance";
  type.nclass = NODE_CLASS_GEOMETRY;
  type.declare = approximate_declare<mode>;
  type.geometry_node_execute = approximate_exec<mode>;
  bke::node_register_type(type);
}

template<bool edge> static void register_query(UString id, const char *name)
{
  static bke::bNodeType type;
  geo_node_type_base(&type, id);
  type.ui_name = name;
  type.ui_description =
      "Evaluate rational curves with explicit knot parameter, derivatives and validity";
  type.nclass = NODE_CLASS_GEOMETRY;
  type.declare = query_declare<edge>;
  type.geometry_node_execute = query_exec<edge>;
  bke::node_register_type(type);
}
static void node_register()
{
  register_approximate<sheet_query::CurveApproximationMode::Rebuild>(
      "GeometryNodeSheetRebuildCurve"_ustr, "Sheet Rebuild Curve");
  register_approximate<sheet_query::CurveApproximationMode::Fit>("GeometryNodeSheetFitCurve"_ustr,
                                                                 "Sheet Fit Curve");
  register_approximate<sheet_query::CurveApproximationMode::Offset>(
      "GeometryNodeSheetOffsetCurve"_ustr, "Sheet Offset Curve");
  register_query<true>("GeometryNodeSheetEvaluateEdge"_ustr, "Sheet Evaluate Edge");
  register_query<false>("GeometryNodeSheetEvaluateCurve"_ustr, "Sheet Evaluate Curve");
  register_metric<false>("GeometryNodeSheetClosestCurve"_ustr, "Sheet Closest Curve");
  register_metric<true>("GeometryNodeSheetCurveLengthParameter"_ustr,
                        "Sheet Curve Length Parameter");
  static bke::bNodeType edit;
  geo_node_type_base(&edit, "GeometryNodeSheetExactCurveEdit"_ustr);
  edit.ui_name = "Sheet Exact Curve Edit";
  edit.ui_description =
      "Trim, split or reparameterize rational NURBS without resampling; native Reverse Curve can "
      "be used separately";
  edit.nclass = NODE_CLASS_GEOMETRY;
  edit.declare = edit_declare;
  edit.geometry_node_execute = edit_exec;
  bke::node_register_type(edit);
}
NOD_REGISTER_NODE(node_register)
}  // namespace blender::nodes::node_geo_sheet_curve_cc
