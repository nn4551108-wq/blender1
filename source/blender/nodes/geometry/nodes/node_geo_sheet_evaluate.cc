/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BLI_listbase.hh"
#include "DNA_curve_types.h"
#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_evaluate_cc {

enum class Mode { Evaluate, Closest, Contains };
static const UString vectors[] = {"Position"_ustr,
                                  "Normal"_ustr,
                                  "UV"_ustr,
                                  "Domain Min"_ustr,
                                  "Domain Max"_ustr,
                                  "Derivative U"_ustr,
                                  "Derivative V"_ustr,
                                  "Derivative UU"_ustr,
                                  "Derivative UV"_ustr,
                                  "Derivative VV"_ustr,
                                  "Minimum Direction"_ustr,
                                  "Maximum Direction"_ustr};
static const UString floats[] = {"Minimum Curvature"_ustr,
                                 "Maximum Curvature"_ustr,
                                 "Gaussian"_ustr,
                                 "Mean"_ustr,
                                 "Distance"_ustr};
static const UString bools[] = {"Valid"_ustr,
                                "Carrier Valid"_ustr,
                                "Inside Trim"_ustr,
                                "Curvature Valid"_ustr,
                                "Directions Valid"_ustr,
                                "Approximate"_ustr,
                                "Inside"_ustr,
                                "On Boundary"_ustr};
static const UString ints[] = {"Face ID"_ustr, "Body Index"_ustr};

template<Mode mode> static void declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  const int position = b.add_input<decl::Vector>(mode == Mode::Evaluate ? "UV"_ustr :
                                                                          "Position"_ustr)
                           .structure_type(StructureType::Dynamic)
                           .index();
  const int body = b.add_input<decl::Int>("Body Index"_ustr)
                       .default_value(mode == Mode::Closest ? -1 : 0)
                       .structure_type(StructureType::Dynamic)
                       .description(
                           "Zero-based body index; Closest accepts -1 to search all bodies")
                       .index();
  const int face = b.add_input<decl::Int>("Face ID"_ustr)
                       .default_value(mode == Mode::Evaluate ? 1 : 0)
                       .structure_type(StructureType::Dynamic)
                       .description("Logical face ID; zero searches every face in Closest")
                       .index();
  if constexpr (mode == Mode::Evaluate) {
    b.add_input<decl::Bool>("Normalized"_ustr).default_value(true);
  }
  b.add_input<decl::Float>("Tolerance"_ustr)
      .default_value(1e-5f)
      .min(1e-9f)
      .subtype(PROP_DISTANCE);
  const std::array<int, 3> inputs = {position, body, face};
  for (auto name : vectors) {
    b.add_output<decl::Vector>(name).inferred_structure_type(inputs);
  }
  for (auto name : floats) {
    b.add_output<decl::Float>(name).inferred_structure_type(inputs);
  }
  for (auto name : bools) {
    b.add_output<decl::Bool>(name).inferred_structure_type(inputs);
  }
  for (auto name : ints) {
    b.add_output<decl::Int>(name).inferred_structure_type(inputs);
  }
}

class QueryFunction : public mf::MultiFunction {
  GeometrySet geometry_;
  float4x4 world_;
  Mode mode_;
  bool normalized_;
  float tolerance_;
  sheet_node::CacheKey key_;

 public:
  QueryFunction(GeometrySet geometry,
                float4x4 world,
                Mode mode,
                bool normalized,
                float tolerance,
                sheet_node::CacheKey key)
      : geometry_(std::move(geometry)),
        world_(world),
        mode_(mode),
        normalized_(normalized),
        tolerance_(tolerance),
        key_(std::move(key))
  {
    geometry_.ensure_owns_direct_data();
    static const mf::Signature signature = [] {
      mf::Signature result;
      mf::SignatureBuilder b{"Sheet Surface Query", result};
      b.single_input<float3>("Position");
      b.single_input<int>("Body");
      b.single_input<int>("Face");
      for (auto name : vectors) {
        b.single_output<float3>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : floats) {
        b.single_output<float>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : bools) {
        b.single_output<bool>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      for (auto name : ints) {
        b.single_output<int>(name.c_str(), mf::ParamFlag::SupportsUnusedOutput);
      }
      return result;
    }();
    set_signature(&signature);
  }
  void call(const IndexMask &mask, mf::Params params, mf::Context /*context*/) const override
  {
    sheet_node::EvaluationScope evaluation(key_);
    const auto &positions = params.readonly_single_input<float3>(0, "Position");
    const auto &bodies = params.readonly_single_input<int>(1, "Body");
    const auto &faces = params.readonly_single_input<int>(2, "Face");
    int socket = 3;
    Vector<MutableSpan<float3>> v;
    Vector<MutableSpan<float>> f;
    Vector<MutableSpan<bool>> b;
    Vector<MutableSpan<int>> n;
    for (auto name : vectors) {
      v.append(params.uninitialized_single_output_if_required<float3>(socket++, name.c_str()));
    }
    for (auto name : floats) {
      f.append(params.uninitialized_single_output_if_required<float>(socket++, name.c_str()));
    }
    for (auto name : bools) {
      b.append(params.uninitialized_single_output_if_required<bool>(socket++, name.c_str()));
    }
    for (auto name : ints) {
      n.append(params.uninitialized_single_output_if_required<int>(socket++, name.c_str()));
    }
    const auto *sheet = geometry_.get_component<bke::SheetComponent>();
    mask.foreach_index([&](int i) {
      sheet_query::SurfaceSample s;
      sheet_query::Containment inside;
      sheet_query::ClosestPoint nearest;
      int body_index = bodies[i], face_id = faces[i];
      if (sheet && !sheet_solve_cancelled()) {
        if (mode_ == Mode::Closest) {
          for (const int body : IndexRange(sheet->bodies_num())) {
            if (sheet_solve_cancelled()) {
              break;
            }
            if (body_index >= 0 && body != body_index) {
              continue;
            }
            const auto candidate = sheet_query::closest_point(*sheet->get(body),
                                                              world_ * sheet->transform(body),
                                                              double3(positions[i]),
                                                              tolerance_,
                                                              face_id);
            if (candidate.valid && (!nearest.valid || candidate.distance < nearest.distance)) {
              nearest = candidate;
              s = candidate.surface;
              if (!n[1].is_empty()) {
                n[1][i] = body;
              }
            }
          }
          face_id = nearest.face_id;
        }
        else if (body_index >= 0 && body_index < sheet->bodies_num()) {
          const auto matrix = world_ * sheet->transform(body_index);
          if (mode_ == Mode::Evaluate) {
            s = sheet_query::evaluate_face(*sheet->get(body_index),
                                           face_id,
                                           matrix,
                                           double2(positions[i].x, positions[i].y),
                                           normalized_);
          }
          else {
            inside = sheet_query::contains_point(
                *sheet->get(body_index), matrix, double3(positions[i]), tolerance_);
          }
        }
      }
      if (sheet_solve_cancelled(true)) {
        s = {};
        inside = {};
        nearest = {};
      }
      if (!v[0].is_empty()) {
        v[0][i] = float3(s.position);
      }
      if (!v[1].is_empty()) {
        v[1][i] = float3(s.normal);
      }
      if (!v[2].is_empty()) {
        v[2][i] = float3(double3(s.uv.x, s.uv.y, 0));
      }
      if (!v[3].is_empty()) {
        v[3][i] = float3(double3(s.domain_min.x, s.domain_min.y, 0));
      }
      if (!v[4].is_empty()) {
        v[4][i] = float3(double3(s.domain_max.x, s.domain_max.y, 0));
      }
      if (!v[5].is_empty()) {
        v[5][i] = float3(s.du);
      }
      if (!v[6].is_empty()) {
        v[6][i] = float3(s.dv);
      }
      if (!v[7].is_empty()) {
        v[7][i] = float3(s.duu);
      }
      if (!v[8].is_empty()) {
        v[8][i] = float3(s.duv);
      }
      if (!v[9].is_empty()) {
        v[9][i] = float3(s.dvv);
      }
      if (!v[10].is_empty()) {
        v[10][i] = float3(s.minimum_direction);
      }
      if (!v[11].is_empty()) {
        v[11][i] = float3(s.maximum_direction);
      }
      if (!f[0].is_empty()) {
        f[0][i] = float(s.minimum_curvature);
      }
      if (!f[1].is_empty()) {
        f[1][i] = float(s.maximum_curvature);
      }
      if (!f[2].is_empty()) {
        f[2][i] = float(s.gaussian);
      }
      if (!f[3].is_empty()) {
        f[3][i] = float(s.mean);
      }
      if (!f[4].is_empty()) {
        f[4][i] = float(nearest.distance);
      }
      if (!b[0].is_empty()) {
        b[0][i] = mode_ == Mode::Contains ? inside.valid : s.valid;
      }
      if (!b[1].is_empty()) {
        b[1][i] = s.carrier_valid;
      }
      if (!b[2].is_empty()) {
        b[2][i] = s.inside_trim;
      }
      if (!b[3].is_empty()) {
        b[3][i] = s.curvature_valid;
      }
      if (!b[4].is_empty()) {
        b[4][i] = s.directions_valid;
      }
      if (!b[5].is_empty()) {
        b[5][i] = mode_ != Mode::Evaluate;
      }
      if (!b[6].is_empty()) {
        b[6][i] = inside.inside;
      }
      if (!b[7].is_empty()) {
        b[7][i] = inside.on_boundary;
      }
      if (!n[0].is_empty()) {
        n[0][i] = face_id;
      }
      if (!n[1].is_empty() && (mode_ != Mode::Closest || !nearest.valid)) {
        n[1][i] = mode_ == Mode::Closest ? -1 : body_index;
      }
    });
  }
  void hash_unique(UniqueHashBytes &hash) const override
  {
    hash.add(geometry_.get_component<bke::SheetComponent>());
    hash.add(&world_);
    hash.add(&mode_);
    hash.add(&normalized_);
    hash.add(&tolerance_);
  }
};

template<Mode mode> static void execute(GeoNodeExecParams params)
{
  auto geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  auto p = params.extract_input<bke::SocketValueVariant>(mode == Mode::Evaluate ? "UV"_ustr :
                                                                                  "Position"_ustr);
  auto body = params.extract_input<bke::SocketValueVariant>("Body Index"_ustr);
  auto face = params.extract_input<bke::SocketValueVariant>("Face ID"_ustr);
  bool normalized = true;
  if constexpr (mode == Mode::Evaluate) {
    normalized = params.extract_input<bool>("Normalized"_ustr);
  }
  float tolerance = params.extract_input<float>("Tolerance"_ustr);
  Array<bke::SocketValueVariant> values(ARRAY_SIZE(vectors) + ARRAY_SIZE(floats) +
                                        ARRAY_SIZE(bools) + ARRAY_SIZE(ints));
  Vector<bke::SocketValueVariant *> pointers;
  for (auto &value : values) {
    pointers.append(&value);
  }
  std::string error;
  if (!execute_multi_function_on_value_variant(
          std::make_shared<QueryFunction>(std::move(geometry),
                                          sheet_node::tree_to_world(params),
                                          mode,
                                          normalized,
                                          tolerance,
                                          sheet_node::node_key(params)),
          {&p, &body, &face},
          pointers,
          params.user_data(),
          error))
  {
    params.error_message_add(NodeWarningType::Error, error);
    params.set_default_remaining_outputs();
    return;
  }
  int index = 0;
  for (auto name : vectors) {
    params.set_output(name, std::move(values[index++]));
  }
  for (auto name : floats) {
    params.set_output(name, std::move(values[index++]));
  }
  for (auto name : bools) {
    params.set_output(name, std::move(values[index++]));
  }
  for (auto name : ints) {
    params.set_output(name, std::move(values[index++]));
  }
}

template<Mode mode> static void register_type(UString id, const char *name)
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, id);
  ntype.ui_name = name;
  ntype.ui_description =
      "Read-only trimmed NURBS query in world Blender units with explicit validity";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = declare<mode>;
  ntype.geometry_node_execute = execute<mode>;
  bke::node_register_type(ntype);
}
static void node_register()
{
  register_type<Mode::Evaluate>("GeometryNodeSheetEvaluateFace"_ustr, "Sheet Evaluate Face");
  register_type<Mode::Closest>("GeometryNodeSheetClosestPoint"_ustr, "Sheet Closest Point");
  register_type<Mode::Contains>("GeometryNodeSheetContainsPoint"_ustr, "Sheet Contains Point");
}
NOD_REGISTER_NODE(node_register)
}  // namespace blender::nodes::node_geo_sheet_evaluate_cc
