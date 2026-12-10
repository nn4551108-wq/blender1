/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <cmath>

#include "BKE_curve.hh"
#include "BKE_mesh.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_surface.hh"
#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_control_cage_cc {

static const char *key_names[] = {
    "sheet_cage_key_a", "sheet_cage_key_b", "sheet_cage_key_c", "sheet_cage_key_d"};

static bool finite(const float3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

static const Nurb *editable_surface(const Curve &curve, std::string &error)
{
  if (BLI_listbase_count(&curve.sheet_faces) != 1 || BLI_listbase_count(&curve.nurb) != 1) {
    error =
        "Control cage editing requires one open surface; extract a face as a new starting point";
    return nullptr;
  }
  const Nurb *nu = curve.nurb.first();
  if (!nu || !nu->bp || nu->type != CU_NURBS || nu->pntsu < 2 || nu->pntsv < 2 ||
      !BLI_listbase_is_empty(&nu->trims) || (nu->flagu & CU_NURB_CYCLIC) ||
      (nu->flagv & CU_NURB_CYCLIC))
  {
    error =
        "Use an untrimmed nonperiodic NURBS surface cage; output an editable object for other "
        "inputs";
    return nullptr;
  }
  for (const CurveSheetEdge &edge : curve.sheet_edges) {
    if (edge.partner_edge_id || edge.side < 0) {
      error = "A sewn or trimmed boundary cannot be edited with this surface cage";
      return nullptr;
    }
  }
  if (int64_t(nu->pntsu) * nu->pntsv > 100000) {
    error = "The surface control cage exceeds the 100000 point budget";
    return nullptr;
  }
  return nu;
}

static std::array<int, 4> source_key(const Curve &curve, const float4x4 &transform)
{
  sheet_node::CacheKey key;
  key.add_string(bke::curve_io::serialize(curve));
  key.add_matrix(transform);
  return {int(uint32_t(key.a)),
          int(uint32_t(key.a >> 32)),
          int(uint32_t(key.b)),
          int(uint32_t(key.b >> 32))};
}

template<bool edit> static void declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  if constexpr (edit) {
    b.add_input<decl::Geometry>("Cage"_ustr).supported_type(GeometryComponent::Type::Mesh);
    b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
    b.add_output<decl::Bool>("Validation Sampled"_ustr)
        .description(
            "Derivative checks use a finite grid, not a global self-intersection certificate");
  }
  else {
    b.add_output<decl::Geometry>("Cage"_ustr)
        .description("Editable mesh control net with weights, point IDs and an input fingerprint");
    b.add_output<decl::Int>("U Count"_ustr);
    b.add_output<decl::Int>("V Count"_ustr);
  }
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static Mesh *make_cage(const Curve &curve, const Nurb &nu, const float4x4 &transform)
{
  const int u = nu.pntsu, v = nu.pntsv;
  Mesh *mesh = BKE_mesh_new_nomain(u * v, (u - 1) * v + (v - 1) * u, 0, 0);
  auto positions = mesh->vert_positions_for_write();
  auto edges = mesh->edges_for_write();
  auto attributes = mesh->attributes_for_write();
  auto ids = attributes.lookup_or_add_for_write_only_span<int>("sheet_control_index",
                                                               bke::AttrDomain::Point);
  auto weights = attributes.lookup_or_add_for_write_only_span<float>("sheet_control_weight",
                                                                     bke::AttrDomain::Point);
  for (const int i : positions.index_range()) {
    positions[i] = math::transform_point(transform, float3(nu.bp[i].vec));
    ids.span[i] = i;
    weights.span[i] = nu.bp[i].vec[3];
  }
  ids.finish();
  weights.finish();
  int edge = 0;
  for (const int y : IndexRange(v)) {
    for (const int x : IndexRange(u)) {
      const int i = y * u + x;
      if (x + 1 < u)
        edges[edge++] = {i, i + 1};
      if (y + 1 < v)
        edges[edge++] = {i, i + u};
    }
  }
  const auto key = source_key(curve, transform);
  for (const int i : IndexRange(4)) {
    auto data = attributes.lookup_or_add_for_write_only_span<int>(key_names[i],
                                                                  bke::AttrDomain::Point);
    data.span.fill(key[i]);
    data.finish();
  }
  return mesh;
}

template<bool edit> static void execute(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int body = params.extract_input<int>("Body Index"_ustr);
  GeometrySet cage;
  if constexpr (edit)
    cage = params.extract_input<GeometrySet>("Cage"_ustr);
  const auto evaluation_key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(evaluation_key);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  std::string error;
  const Nurb *nu = nullptr;
  if (!sheet || body < 0 || body >= sheet->bodies_num()) {
    error = "No surface at the requested control cage body index";
  }
  else {
    nu = editable_surface(*sheet->get(body), error);
  }
  int u = nu ? nu->pntsu : 0, v = nu ? nu->pntsv : 0;
  if (nu) {
    const Curve &source = *sheet->get(body);
    const float4x4 transform = sheet->transform(body);
    bool invertible;
    const auto inverse = math::invert(transform, invertible);
    if (!invertible)
      error = "A singular transform cannot define a surface control cage";
    if constexpr (!edit) {
      if (error.empty())
        cage = GeometrySet::from_mesh(make_cage(source, *nu, transform));
    }
    else {
      const Mesh *mesh = cage.get_mesh();
      if (!mesh || mesh->verts_num != u * v || mesh->faces_num != 0) {
        error =
            "Keep every control point and its IDs; topology changes require a new starting "
            "surface";
      }
      Vector<int> point_by_id(u * v, -1);
      if (error.empty()) {
        auto attributes = mesh->attributes();
        const auto ids = attributes.lookup<int>("sheet_control_index", bke::AttrDomain::Point);
        const auto weights = attributes.lookup<float>("sheet_control_weight",
                                                      bke::AttrDomain::Point);
        const auto key = source_key(source, transform);
        if (!ids || !weights)
          error = "The cage is missing its point IDs or rational weights";
        for (const int k : IndexRange(4)) {
          const auto data = attributes.lookup<int>(key_names[k], bke::AttrDomain::Point);
          if (!data) {
            error = "The cage has no input fingerprint; refresh it from the current surface";
            break;
          }
          for (const int i : IndexRange(mesh->verts_num)) {
            if (data.varray[i] != key[k]) {
              error = "The control cage is out of date; refresh it from the current input";
              break;
            }
          }
        }
        if (error.empty()) {
          for (const int i : IndexRange(mesh->verts_num)) {
            const int id = ids.varray[i];
            const float weight = weights.varray[i];
            if (id < 0 || id >= u * v || point_by_id[id] >= 0 || !std::isfinite(weight) ||
                weight <= 1e-8f || !finite(mesh->vert_positions()[i]))
            {
              error =
                  "The cage needs unique complete point IDs, finite positions and positive "
                  "weights";
              break;
            }
            point_by_id[id] = i;
          }
        }
        if (error.empty()) {
          Curve *working = id_cast<Curve *>(BKE_id_copy_ex(
              nullptr, &source.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
          Nurb *target = working->nurb.first();
          for (const int id : point_by_id.index_range()) {
            const int i = point_by_id[id];
            const float3 position = math::transform_point(inverse, mesh->vert_positions()[i]);
            copy_v3_v3(target->bp[id].vec, position);
            target->bp[id].vec[3] = weights.varray[i];
          }
          /* Keep the logical parameter sides and their IDs, refresh their positions, and discard
           * cached analytic classifications/edge curves that described the former control net. */
          BLI_freelistN(&working->sheet_carriers);
          for (CurveSheetFace &face : working->sheet_faces)
            face.carrier_id = 0;
          for (CurveSheetCurve &curve : working->sheet_curves) {
            BKE_nurbList_free(&curve.geometry);
            MEM_SAFE_FREE(curve.co);
            MEM_SAFE_FREE(curve.uv_a);
            MEM_SAFE_FREE(curve.uv_b);
          }
          BLI_freelistN(&working->sheet_curves);
          for (CurveSheetEdge &edge : working->sheet_edges)
            edge.curve_id = 0;
          Curve *rebuilt = sheet_surface_body_copy(*working,
                                                   sheet_node::tree_to_world(params) * transform);
          BKE_id_free(nullptr, working);
          const int face = rebuilt->sheet_faces.first()->face_id;
          for (const int y : IndexRange(9)) {
            for (const int x : IndexRange(9)) {
              const auto sample = sheet_query::evaluate_face(
                  *rebuilt, face, transform, double2(x / 8.0, y / 8.0));
              if (!sample.valid || !sample.curvature_valid)
                error = "The edited surface has an invalid sampled derivative";
            }
          }
          if (sheet_solve_cancelled(true))
            error = "Control cage editing cancelled; input retained";
          if (error.empty()) {
            GeometrySet result = geometry;
            result.remove<bke::SheetComponent>();
            auto &output = result.get_component_for_write<bke::SheetComponent>();
            for (const int i : IndexRange(sheet->bodies_num())) {
              if (i == body)
                output.add(rebuilt,
                           transform,
                           bke::GeometryOwnershipType::Owned,
                           sheet_node::derived_version(source, *rebuilt, sheet->version(i)));
              else
                output.add_copy(*sheet->get(i), sheet->transform(i), sheet->version(i));
              output.set_identity(i, sheet->identity(i));
              output.set_path(i, sheet->path(i));
              output.set_status(i, {true, i != body, i, -1, ""});
            }
            output.empty_paths = sheet->empty_paths;
            Array<int> indices(sheet->bodies_num());
            for (const int i : indices.index_range())
              indices[i] = i;
            output.transfer_attributes(*sheet, indices);
            geometry = std::move(result);
          }
          else
            BKE_id_free(nullptr, rebuilt);
        }
      }
    }
  }
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Error, error);
    if constexpr (edit)
      sheet_node::set_body_failure(geometry, error);
    else
      cage.clear();
  }
  if constexpr (edit) {
    params.set_output("Sheet"_ustr, std::move(geometry));
    params.set_output("Validation Sampled"_ustr, true);
  }
  else {
    params.set_output("Cage"_ustr, std::move(cage));
    params.set_output("U Count"_ustr, u);
    params.set_output("V Count"_ustr, v);
  }
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Error"_ustr, std::move(error));
}

template<bool edit> static void register_type(const UString name, const char *label)
{
  static bke::bNodeType type;
  geo_node_type_base(&type, name);
  type.ui_name = label;
  type.ui_description = "Edit an open surface's exact rational control net with a versioned cage";
  type.nclass = NODE_CLASS_GEOMETRY;
  type.declare = declare<edit>;
  type.geometry_node_execute = execute<edit>;
  bke::node_register_type(type);
}

static void register_nodes()
{
  register_type<false>("GeometryNodeSheetControlCage"_ustr, "Sheet Control Cage");
  register_type<true>("GeometryNodeSheetSetControlCage"_ustr, "Set Sheet Control Cage");
}
NOD_REGISTER_NODE(register_nodes)

}  // namespace blender::nodes::node_geo_sheet_control_cage_cc
