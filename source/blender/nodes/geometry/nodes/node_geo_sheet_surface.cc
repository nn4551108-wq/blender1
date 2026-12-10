/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 * Surface construction from curve geometry and read-only object inputs (GN10).
 */

#include <array>
#include <cmath>

#include "BKE_curves.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_mesh.hh"
#include "GEO_sheet_surface.hh"
#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_paths.hh"
#include "node_geometry_sheet_transition.hh"

namespace blender::nodes::node_geo_sheet_surface_cc {

template<int Type> static Vector<UString> role_names()
{
  if constexpr (Type == CU_HIST_LOFT) {
    return {"Profiles"_ustr, "Guides Geometry"_ustr};
  }
  if constexpr (ELEM(Type, CU_HIST_SWEEP, CU_HIST_BIRAIL, CU_HIST_TRIRAIL)) {
    return {"Profiles"_ustr, "Rails"_ustr, "Guides Geometry"_ustr};
  }
  if constexpr (Type == CU_HIST_PIPE) {
    return {"Rails"_ustr};
  }
  if constexpr (ELEM(Type, CU_HIST_EXTRUDE, CU_HIST_REVOLVE)) {
    return {"Profiles"_ustr};
  }
  if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND)) {
    return {"Source Boundary"_ustr, "Target Boundary"_ustr, "Guides Geometry"_ustr};
  }
  if constexpr (ELEM(Type, CU_HIST_FLANGE, CU_HIST_HEM)) {
    return {"Source Boundary"_ustr};
  }
  if constexpr (Type == CU_HIST_CORNER_PATCH) {
    return {"Boundary A"_ustr, "Boundary B"_ustr, "Boundary C"_ustr};
  }
  return {};
}

template<int Type> static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Object>("Object"_ustr).description("First construction input");
  b.add_input<decl::Object>("Objects"_ustr)
      .multi_input()
      .hide_value()
      .description("Ordered construction inputs; a converted history keeps each spline selector");
  b.add_input<decl::Geometry>("Geometry"_ustr)
      .multi_input()
      .description("Curves, solved sketches or sheets to construct the surface from");
  b.add_output<decl::Geometry>("Sheet"_ustr);
  if constexpr (Type == CU_HIST_FILLET) {
    b.add_input<decl::Float>("Radius"_ustr).default_value(0.1f).subtype(PROP_DISTANCE);
    b.add_input<decl::Bool>("Chamfer"_ustr);
    b.add_input<decl::Bool>("Reverse"_ustr);
  }
  if constexpr (Type == CU_HIST_PIPE) {
    b.add_output<decl::Int>("Rail Count"_ustr);
    b.add_output<decl::Int>("Failed Count"_ustr);
    b.add_output<decl::Bool>("Success"_ustr);
  }
  if constexpr (Type == CU_HIST_BOOLEAN) {
    b.add_input<decl::Bool>("Difference"_ustr);
  }
  if constexpr (Type == CU_HIST_SHEET_GEM) {
    b.add_input<decl::Float>("Diameter"_ustr).default_value(1.0f).min(0.0001f);
  }
  if constexpr (Type == CU_HIST_TPMS_RECONSTRUCT) {
    b.add_input<decl::Float>("Tolerance"_ustr).default_value(1e-5f).min(1e-7f);
    b.add_input<decl::Bool>("Require Solid"_ustr);
  }
  if constexpr (Type == CU_HIST_EXTRUDE) {
    b.add_input<decl::Float>("Depth"_ustr).default_value(1.0f).subtype(PROP_DISTANCE);
    b.add_input<decl::Vector>("Direction"_ustr).default_value(float3(0, 0, 1));
  }
  if constexpr (Type == CU_HIST_REVOLVE) {
    b.add_input<decl::Float>("Angle"_ustr).default_value(2.0f * M_PI).subtype(PROP_ANGLE);
    b.add_input<decl::Vector>("Axis"_ustr).default_value(float3(0, 0, 1));
    b.add_input<decl::Vector>("Center"_ustr);
  }
  if constexpr (ELEM(Type, CU_HIST_LOFT, CU_HIST_SWEEP)) {
    if constexpr (Type == CU_HIST_LOFT) {
      b.add_input<decl::Float>("Count"_ustr).default_value(16.0f).min(2.0f);
      b.add_input<decl::Int>("Guides"_ustr).min(0);
    }
    else {
      b.add_input<decl::Bool>("Use Guides"_ustr);
    }
    b.add_input<decl::Int>("Start Clamp"_ustr).min(0).max(2);
    b.add_input<decl::Int>("End Clamp"_ustr).min(0).max(2);
    b.add_input<decl::Float>("Tangent Scale"_ustr).default_value(1.0f);
  }
  if constexpr (ELEM(Type, CU_HIST_PATCH, CU_HIST_XNURBS, CU_HIST_FIT_MESH)) {
    b.add_input<decl::Int>("Degree"_ustr).default_value(3).min(2).max(8);
    b.add_input<decl::Int>("Points U"_ustr).default_value(7).min(4).max(24);
    b.add_input<decl::Int>("Points V"_ustr).default_value(7).min(4).max(24);
    b.add_input<decl::Int>("Continuity"_ustr).default_value(1).min(0).max(2);
    b.add_input<decl::Float>("Tension"_ustr);
    b.add_input<decl::Int>("UV Flow"_ustr).min(0).max(3);
    b.add_input<decl::Int>("Energy"_ustr).min(0).max(1);
    b.add_input<decl::Bool>("Quad Corners"_ustr);
    b.add_input<decl::Bool>("Planar"_ustr);
    b.add_input<decl::Float>("G0 Tolerance"_ustr).default_value(0.01f).min(0.0f);
    b.add_input<decl::Float>("G1 Tolerance"_ustr).default_value(0.1f).min(0.0f);
    b.add_input<decl::Float>("Tangent Scale"_ustr).default_value(1.0f);
  }
  if constexpr (Type == CU_HIST_PIPE) {
    b.add_input<decl::Float>("Radius"_ustr).default_value(0.1f).min(0.0f).subtype(PROP_DISTANCE);
  }
  if constexpr (ELEM(Type, CU_HIST_SQUARE, CU_HIST_CONSTRAINED)) {
    b.add_input<decl::Int>("Points"_ustr).default_value(7).min(4).max(24);
  }
  if constexpr (ELEM(Type, CU_HIST_CORNER_PATCH, CU_HIST_CENTER_FILL)) {
    b.add_input<decl::Int>("Continuity"_ustr).default_value(1).min(0).max(2);
    b.add_input<decl::Float>("Tangent Scale"_ustr).default_value(1.0f);
    if constexpr (Type == CU_HIST_CORNER_PATCH) {
      b.add_input<decl::Int>("Edge A"_ustr).default_value(4).min(0).max(5);
      b.add_input<decl::Int>("Edge B"_ustr).default_value(4).min(0).max(5);
      b.add_input<decl::Int>("Edge C"_ustr).default_value(4).min(0).max(5);
    }
  }
  if constexpr (Type == CU_HIST_OFFSET_SURFACE) {
    b.add_input<decl::Float>("Distance"_ustr).default_value(0.1f).subtype(PROP_DISTANCE);
  }
  if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND)) {
    b.add_input<decl::Int>("Edge"_ustr).default_value(4).min(0).max(5);
    b.add_input<decl::Int>("Target Edge"_ustr).default_value(4).min(0).max(5);
    b.add_input<decl::Int>("Continuity"_ustr).default_value(1).min(0).max(3);
    b.add_input<decl::Float>("Tangent Scale"_ustr).default_value(1.0f);
    b.add_input<decl::Bool>("Flip"_ustr);
    if constexpr (Type == CU_HIST_MATCH) {
      b.add_input<decl::Float>("Range Start"_ustr);
      b.add_input<decl::Float>("Range End"_ustr).default_value(1.0f);
      b.add_input<decl::Bool>("Preserve Opposite"_ustr).default_value(true);
      b.add_input<decl::Bool>("Geometric"_ustr).default_value(true);
    }
    else {
      b.add_input<decl::Int>("Target Continuity"_ustr).default_value(1).min(0).max(3);
      b.add_input<decl::Float>("Count"_ustr).default_value(16).min(2);
      b.add_input<decl::Int>("Spans"_ustr).default_value(1).min(1);
      b.add_input<decl::Float>("Bulge"_ustr);
      b.add_input<decl::Float>("Bias"_ustr);
      b.add_input<decl::Bool>("Use Guides"_ustr);
    }
  }
  if constexpr (ELEM(Type, CU_HIST_FLANGE, CU_HIST_HEM)) {
    b.add_input<decl::Int>("Edge"_ustr).default_value(2).min(0).max(3);
    b.add_input<decl::Float>("Length"_ustr).default_value(1.0f).subtype(PROP_DISTANCE);
    b.add_input<decl::Float>("Angle"_ustr).subtype(PROP_ANGLE);
    b.add_input<decl::Int>("Direction Mode"_ustr).min(0).max(2);
    b.add_input<decl::Vector>("Direction"_ustr).default_value(float3(0, 0, 1));
    if constexpr (Type == CU_HIST_HEM) {
      b.add_input<decl::Float>("Thickness"_ustr).default_value(0.1f).subtype(PROP_DISTANCE);
      b.add_input<decl::Float>("Return Length"_ustr);
      b.add_input<decl::Float>("Count"_ustr).default_value(3).min(2).max(3);
      b.add_input<decl::Bool>("Flip"_ustr);
    }
  }
  /* Append new inputs: saved drivers can address the existing sockets by index. */
  b.add_input<decl::Int>("Body Index"_ustr)
      .default_value(-1)
      .min(-1)
      .description(
          "Body of each evaluated sheet object. Minus one takes all bodies; a stored spline "
          "selector on a multi-body object needs an explicit index");
  for (const auto role : role_names<Type>()) {
    b.add_input<decl::Geometry>(role).multi_input().description(
        "Explicit construction role; items with equal integer paths form one independent "
        "construction");
  }
  if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND, CU_HIST_FLANGE, CU_HIST_HEM)) {
    b.add_input<decl::Int>("Source Edge ID"_ustr)
        .min(0)
        .description(
            "Logical edge on the connected Source Boundary Sheet; zero uses the legacy parameter "
            "side");
    if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND)) {
      b.add_input<decl::Int>("Target Edge ID"_ustr)
          .min(0)
          .description(
              "Logical edge on the connected Target Boundary Sheet; zero uses the legacy "
              "parameter side");
    }
  }
  if constexpr (Type == CU_HIST_OFFSET_SURFACE) {
    static const EnumPropertyItem spaces[] = {
        {0,
         "LEGACY",
         0,
         N_("Legacy Source Local"),
         N_("Distance uses the original surface's local units")},
        {1, "WORLD", 0, N_("World"), N_("Offset the transformed surface in world length units")},
        {0, nullptr, 0, nullptr, nullptr}};
    b.add_input<decl::Menu>("Distance Space"_ustr).static_items(spaces);
  }
  if constexpr (Type == CU_HIST_CORNER_PATCH) {
    for (const auto name :
         {"Boundary A Edge ID"_ustr, "Boundary B Edge ID"_ustr, "Boundary C Edge ID"_ustr})
    {
      b.add_input<decl::Int>(name).min(0).description(
          "Logical edge owned by the corresponding Boundary Sheet; zero uses the legacy side");
    }
  }
  if (Type != CU_HIST_PIPE && !role_names<Type>().is_empty()) {
    b.add_output<decl::Int>("Group Count"_ustr);
    b.add_output<decl::Int>("Failed Groups"_ustr);
    b.add_output<decl::Bool>("Success"_ustr);
  }
  if constexpr (Type == CU_HIST_BLEND) {
    b.add_input<decl::Bool>("Trim Walls"_ustr)
        .description(
            "Return both legacy trimmed wall surfaces as explicit outputs without editing inputs");
  }
  if constexpr (ELEM(Type, CU_HIST_FILLET, CU_HIST_BLEND)) {
    b.add_output<decl::Geometry>("Wall A"_ustr);
    b.add_output<decl::Geometry>("Wall B"_ustr);
  }
  if constexpr (Type == CU_HIST_FILLET) {
    b.add_output<decl::Bool>("Success"_ustr);
  }
}

struct RoleSource {
  SurfaceSource source;
  UString role;
  Vector<int> path;
  int boundary_side = -1;
};

template<int Type>
static bool execute_roles(GeoNodeExecParams &params, CurveHistStep p, const int continuity)
{
  const auto names = role_names<Type>();
  bool enabled = false;
  for (const auto name : names) {
    enabled |= sheet_node::selection_is_linked(params.node(), name);
  }
  if (!enabled) {
    return false;
  }
  const float4x4 world = sheet_node::tree_to_world(params);
  Vector<GeometrySet> retained;
  Vector<Curve *> owned;
  Vector<RoleSource> items;
  Vector<Vector<int>> branches;
  Vector<std::pair<Vector<int>, std::string>> branch_errors;
  std::string input_error;
  int source_edge = 0, target_edge = 0;
  std::array<int, 3> corner_edges{};
  if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND, CU_HIST_FLANGE, CU_HIST_HEM)) {
    source_edge = params.extract_input<int>("Source Edge ID"_ustr);
    if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND)) {
      target_edge = params.extract_input<int>("Target Edge ID"_ustr);
    }
  }
  if constexpr (Type == CU_HIST_CORNER_PATCH) {
    corner_edges = {params.extract_input<int>("Boundary A Edge ID"_ustr),
                    params.extract_input<int>("Boundary B Edge ID"_ustr),
                    params.extract_input<int>("Boundary C Edge ID"_ustr)};
  }
  if (sheet_node::selection_is_linked(params.node(), "Geometry"_ustr) ||
      sheet_node::selection_is_linked(params.node(), "Objects"_ustr) ||
      sheet_node::selection_is_linked(params.node(), "Object"_ustr) ||
      params.get_input<Object *>("Object"_ustr) != nullptr)
  {
    input_error = "Use explicit roles or legacy Object/Geometry inputs, not both";
  }
  for (const auto name : names) {
    const int selected_edge = name == "Source Boundary"_ustr ? source_edge :
                              name == "Target Boundary"_ustr ? target_edge :
                              name == "Boundary A"_ustr      ? corner_edges[0] :
                              name == "Boundary B"_ustr      ? corner_edges[1] :
                              name == "Boundary C"_ustr      ? corner_edges[2] :
                                                               0;
    auto geometries = params.extract_input<bke::List<GeometrySet>>(name);
    for (const auto &geometry : geometries.ensure_array_storage()) {
      retained.append(geometry);
      if (selected_edge > 0 && !geometry.has<bke::SheetComponent>()) {
        input_error =
            "A logical construction edge needs its owning Sheet on the same Boundary input";
        continue;
      }
      if (const Curves *curves = selected_edge == 0 ? geometry.get_curves() : nullptr) {
        Curve *legacy = sheet_curves_to_legacy(curves->geometry.wrap());
        owned.append(legacy);
        int index = 0;
        for (const Nurb &spline : legacy->nurb) {
          auto path = sheet_node::read_path(
              curves->geometry.wrap().attributes(), bke::AttrDomain::Curve, index++);
          branches.append_non_duplicates(path);
          items.append({{legacy, &spline, nullptr, world, continuity}, name, std::move(path)});
        }
      }
      if (const auto *sheet = geometry.get_component<bke::SheetComponent>()) {
        for (const auto &path : sheet->empty_paths) {
          branches.append_non_duplicates(path);
        }
        for (const int body : IndexRange(sheet->bodies_num())) {
          branches.append_non_duplicates(sheet->path(body));
          int selected_nurb = -1, side = -1;
          if (selected_edge > 0) {
            const CurveSheetEdge *edge = nullptr;
            for (const CurveSheetEdge &candidate : sheet->get(body)->sheet_edges) {
              if (candidate.edge_id == selected_edge) {
                edge = &candidate;
                break;
              }
            }
            if (!edge) {
              branch_errors.append(
                  {sheet->path(body),
                   "Logical boundary edge does not belong to the connected Sheet body"});
              continue;
            }
            side = sheet_surface_boundary_side(*sheet->get(body), *edge);
            if (side < 0) {
              side = 5;
            }
            for (const CurveSheetFace &face : sheet->get(body)->sheet_faces) {
              if (face.face_id == edge->face_id) {
                selected_nurb = face.nu_index;
                break;
              }
            }
            if (selected_nurb < 0) {
              branch_errors.append(
                  {sheet->path(body), "The logical boundary's owning face is gone"});
              continue;
            }
          }
          int index = 0;
          for (const Nurb &spline : sheet->get(body)->nurb) {
            if (selected_edge > 0 && index++ != selected_nurb) {
              continue;
            }
            items.append(
                {{sheet->get(body), &spline, nullptr, world * sheet->transform(body), continuity},
                 name,
                 sheet->path(body),
                 side});
            /* Keep the exact parameter-row path for complete sides. Trimmed/split sides must
             * carry the explicit owner and coedge all the way into the shared solver. */
            if (side == 5) {
              items.last().source.boundary_edge_id = selected_edge;
            }
          }
        }
      }
      if (const auto *sketch = geometry.get_component<bke::SketchComponent>()) {
        if (sketch->get()) {
          branches.append_non_duplicates({});
          for (const Nurb &spline : sketch->get()->nurb) {
            items.append(
                {{sketch->get(), &spline, nullptr, world * sketch->transform(), continuity},
                 name,
                 {}});
          }
        }
      }
      if (geometry.has_instances()) {
        input_error = "Realize construction role instances before grouping";
      }
    }
  }
  GeometrySet geometry, wall_a, wall_b;
  auto &output = geometry.get_component_for_write<bke::SheetComponent>();
  auto empty_walls = [&](const Span<int> path) {
    if constexpr (Type == CU_HIST_BLEND) {
      if (p.patch_energy != 0) {
        for (GeometrySet *wall : {&wall_a, &wall_b}) {
          wall->get_component_for_write<bke::SheetComponent>().empty_paths.append_non_duplicates(
              Vector<int>(path));
        }
      }
    }
  };
  int failed = 0, rails_total = 0;
  for (const auto &path : branches) {
    if (sheet_solve_cancelled(true)) {
      failed++;
      params.error_message_add(NodeWarningType::Error,
                               TIP_("Construction cancelled between branches"));
      break;
    }
    Vector<SurfaceSource> profiles, rails, guides, source_boundary, target_boundary;
    std::array<Vector<SurfaceSource>, 3> corner_boundaries;
    for (const auto &item : items) {
      if (item.path != path) {
        continue;
      }
      auto &target = item.role == "Profiles"_ustr        ? profiles :
                     item.role == "Rails"_ustr           ? rails :
                     item.role == "Source Boundary"_ustr ? source_boundary :
                     item.role == "Target Boundary"_ustr ? target_boundary :
                     item.role == "Boundary A"_ustr      ? corner_boundaries[0] :
                     item.role == "Boundary B"_ustr      ? corner_boundaries[1] :
                     item.role == "Boundary C"_ustr      ? corner_boundaries[2] :
                                                           guides;
      target.append(item.source);
    }
    CurveHistStep local = p;
    for (const auto &item : items) {
      if (item.path != path || item.boundary_side < 0) {
        continue;
      }
      if (item.role == "Source Boundary"_ustr) {
        local.param_operation = item.boundary_side;
      }
      if (item.role == "Boundary A"_ustr) {
        local.param_operation = item.boundary_side;
      }
      if (item.role == "Boundary B"_ustr) {
        local.param_reverse = item.boundary_side;
      }
      if (item.role == "Boundary C"_ustr) {
        local.edge_id = item.boundary_side;
      }
      if (item.role == "Target Boundary"_ustr) {
        if constexpr (Type == CU_HIST_MATCH) {
          local.param_reverse = item.boundary_side;
        }
        else {
          local.edge_id = item.boundary_side;
        }
      }
    }
    Vector<SurfaceSource> sources;
    std::string error = input_error;
    for (const auto &[error_path, message] : branch_errors) {
      if (error_path == path && error.empty()) {
        error = message;
      }
    }
    if constexpr (Type == CU_HIST_LOFT) {
      if (error.empty() && profiles.size() < 2) {
        error = "Loft needs at least two Profiles per branch";
      }
      sources.extend(profiles);
      sources.extend(guides);
      local.param_count = sources.size();
      local.param_operation = guides.size();
    }
    else if constexpr (Type == CU_HIST_SWEEP) {
      if (error.empty() && (profiles.size() != 1 || rails.size() != 1)) {
        error = "Sweep needs exactly one Profile and one Rail per branch";
      }
      sources.extend(profiles);
      sources.extend(rails);
      sources.extend(guides);
      local.param_operation = !guides.is_empty();
    }
    else if constexpr (Type == CU_HIST_BIRAIL) {
      if (error.empty() && (rails.size() != 2 || profiles.is_empty() || !guides.is_empty())) {
        error = "Birail needs two Rails and one or more Profiles; Guides are unsupported";
      }
      sources.extend(rails);
      sources.extend(profiles);
    }
    else if constexpr (Type == CU_HIST_TRIRAIL) {
      if (error.empty() && (rails.size() != 3 || !profiles.is_empty() || !guides.is_empty())) {
        error = "Trirail needs exactly three Rails and no Profiles or Guides";
      }
      sources.extend(rails);
    }
    else if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND)) {
      if (error.empty() && (source_boundary.size() != 1 || target_boundary.size() != 1 ||
                            (Type == CU_HIST_MATCH && !guides.is_empty())))
      {
        error = "Match or Blend needs one Source Boundary and one Target Boundary per branch";
      }
      sources.extend(source_boundary);
      sources.extend(target_boundary);
      sources.extend(guides);
      if constexpr (Type == CU_HIST_BLEND) {
        local.patch_quad_corners = !guides.is_empty();
      }
    }
    else if constexpr (Type == CU_HIST_PIPE) {
      sources.extend(rails);
      rails_total += rails.size();
    }
    else if constexpr (ELEM(Type, CU_HIST_FLANGE, CU_HIST_HEM)) {
      if (error.empty() && source_boundary.size() != 1) {
        error = "Flange or Hem needs exactly one Source Boundary per branch";
      }
      sources.extend(source_boundary);
    }
    else if constexpr (Type == CU_HIST_CORNER_PATCH) {
      for (const auto &boundary : corner_boundaries) {
        if (error.empty() && boundary.size() != 1) {
          error = "Corner Patch needs exactly one Boundary A, B and C per branch";
        }
        sources.extend(boundary);
      }
    }
    else {
      if (error.empty() && profiles.size() != 1) {
        error = "Extrude or Revolve needs exactly one Profile per branch";
      }
      sources.extend(profiles);
    }
    if (sources.is_empty()) {
      output.empty_paths.append_non_duplicates(path);
      empty_walls(path);
      if (!error.empty() || !profiles.is_empty() || !rails.is_empty() || !guides.is_empty() ||
          !source_boundary.is_empty() || !target_boundary.is_empty())
      {
        failed++;
        params.error_message_add(NodeWarningType::Error, error);
      }
      continue;
    }
    if constexpr (Type == CU_HIST_PIPE) {
      for (const int rail : sources.index_range()) {
        Curve *made = nullptr;
        std::string why = error;
        if (why.empty()) {
          sheet_node_surface(world, sources.as_span().slice(rail, 1), local, &made, why);
        }
        if (!made) {
          failed++;
          params.error_message_add(NodeWarningType::Error, why);
          continue;
        }
        output.add(made, float4x4::identity());
        output.set_path(output.bodies_num() - 1, path);
      }
    }
    else {
      Curve *made = nullptr;
      if (error.empty()) {
        sheet_node::construct_surface_outputs(
            world, sources, local, made, wall_a, wall_b, error, path);
      }
      if (!made) {
        failed++;
        output.empty_paths.append_non_duplicates(path);
        empty_walls(path);
        params.error_message_add(NodeWarningType::Error, "Construction branch failed: " + error);
      }
      else {
        if (!error.empty()) {
          params.error_message_add(NodeWarningType::Warning, error);
        }
        output.add(made, float4x4::identity());
        output.set_path(output.bodies_num() - 1, path);
      }
    }
  }
  for (Curve *curve : owned) {
    BKE_id_free(nullptr, curve);
  }
  if (sheet_solve_cancelled(true)) {
    params.error_message_add(NodeWarningType::Error,
                             "Surface construction cancelled; no partial batch returned");
    params.set_default_remaining_outputs();
    return true;
  }
  if constexpr (Type == CU_HIST_PIPE) {
    params.set_output("Rail Count"_ustr, rails_total);
    params.set_output("Failed Count"_ustr, failed);
  }
  else if (!names.is_empty()) {
    params.set_output("Group Count"_ustr, int(branches.size()));
    params.set_output("Failed Groups"_ustr, failed);
  }
  params.set_output("Success"_ustr, failed == 0 && !output.is_empty());
  params.set_output("Sheet"_ustr, std::move(geometry));
  if constexpr (Type == CU_HIST_BLEND) {
    params.set_output("Wall A"_ustr, std::move(wall_a));
    params.set_output("Wall B"_ustr, std::move(wall_b));
  }
  return true;
}

/** Object inputs have the same dependency relations as Object Info. Spline selectors are data. */
static bool gather_object(GeoNodeExecParams &params,
                          Object *object,
                          const CurveHistInput *selector,
                          const int body_index,
                          Vector<SurfaceSource> &sources)
{
  if (object == nullptr || (object->data == nullptr && object->type != OB_EMPTY)) {
    return false;
  }
  if (!DEG_object_geometry_is_evaluated(*object) || !DEG_object_transform_is_evaluated(*object)) {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("A construction input is not evaluated: check for a cycle"));
    return false;
  }
  if (ELEM(object->type, OB_EMPTY, OB_MESH)) {
    SurfaceSource source;
    source.to_world = object->object_to_world();
    source.point = object->type == OB_EMPTY;
    source.mesh = object->type == OB_MESH ? id_cast<const Mesh *>(object->data) : nullptr;
    sources.append(source);
    return true;
  }
  if (!ELEM(object->type, OB_SURF, OB_CURVES_LEGACY)) {
    params.error_message_add(NodeWarningType::Error, TIP_("Expected a curve or surface object"));
    return false;
  }
  const Curve *curve = id_cast<const Curve *>(object->data);
  float4x4 to_world = object->object_to_world();
  const bke::GeometrySet geometry = bke::object_get_evaluated_geometry_set(*object);
  if (const bke::SheetComponent *sheets = geometry.get_component<bke::SheetComponent>()) {
    if ((selector && body_index < 0 && sheets->bodies_num() > 1) ||
        body_index >= sheets->bodies_num())
    {
      params.error_message_add(NodeWarningType::Error,
                               TIP_("Select an evaluated body for the construction spline"));
      return false;
    }
    for (const int i : IndexRange(sheets->bodies_num())) {
      if (body_index >= 0 && i != body_index) {
        continue;
      }
      curve = sheets->get(i);
      const float4x4 body_to_world = to_world * sheets->transform(i);
      if (selector) {
        const Nurb *spline = sheet_surface_input_spline(*curve, *selector);
        if (!spline) {
          params.error_message_add(NodeWarningType::Error, TIP_("A construction spline is gone"));
          return false;
        }
        sources.append({curve, spline, nullptr, body_to_world, selector->continuity});
      }
      else {
        for (const Nurb &spline : curve->nurb) {
          sources.append({curve, &spline, nullptr, body_to_world, 1});
        }
      }
    }
    /* An empty evaluated component is authoritative too: never read the object's old data. */
    return !sheets->is_empty();
  }
  if (selector) {
    const Nurb *spline = sheet_surface_input_spline(*curve, *selector);
    if (!spline) {
      params.error_message_add(NodeWarningType::Error, TIP_("A construction spline is gone"));
      return false;
    }
    sources.append({curve, spline, nullptr, to_world, selector->continuity});
  }
  else {
    for (const Nurb &spline : curve->nurb) {
      sources.append({curve, &spline, nullptr, to_world, 1});
    }
  }
  return true;
}

template<int Type> static void node_geo_exec(GeoNodeExecParams params)
{
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  const NodeGeometrySheet *storage = sheet_node::node_storage(params.node());
  const int body_index = params.extract_input<int>("Body Index"_ustr);
  CurveHistStep p = storage && storage->construction ? *storage->construction :
                                                       sheet_surface_defaults(Type);
  p.type = Type;
  p.step_id = sheet_node::node_step(params.node());
  int continuity = 1;
  if constexpr (Type == CU_HIST_FILLET) {
    p.param_radius = params.extract_input<float>("Radius"_ustr);
    p.param_profile = params.extract_input<bool>("Chamfer"_ustr);
    p.param_reverse = params.extract_input<bool>("Reverse"_ustr);
  }
  if constexpr (Type == CU_HIST_BLEND) {
    p.patch_energy = params.extract_input<bool>("Trim Walls"_ustr);
  }
  if constexpr (Type == CU_HIST_BOOLEAN) {
    p.param_operation = params.extract_input<bool>("Difference"_ustr) ? CU_TRIM_INTERIOR :
                                                                        CU_TRIM_EXTERIOR;
  }
  if constexpr (Type == CU_HIST_SHEET_GEM) {
    p.param_radius = params.extract_input<float>("Diameter"_ustr);
  }
  if constexpr (Type == CU_HIST_TPMS_RECONSTRUCT) {
    p.param_radius = params.extract_input<float>("Tolerance"_ustr);
    p.param_depth = params.extract_input<bool>("Require Solid"_ustr);
  }
  if constexpr (Type == CU_HIST_EXTRUDE) {
    p.param_depth = params.extract_input<float>("Depth"_ustr);
    copy_v3_v3(p.extrude_dir, params.extract_input<float3>("Direction"_ustr));
  }
  if constexpr (Type == CU_HIST_REVOLVE) {
    p.param_angle = params.extract_input<float>("Angle"_ustr);
    copy_v3_v3(p.revolve_axis, params.extract_input<float3>("Axis"_ustr));
    copy_v3_v3(p.revolve_center, params.extract_input<float3>("Center"_ustr));
  }
  if constexpr (ELEM(Type, CU_HIST_LOFT, CU_HIST_SWEEP)) {
    if constexpr (Type == CU_HIST_LOFT) {
      p.param_count = std::lround(params.extract_input<float>("Count"_ustr));
      p.param_operation = params.extract_input<int>("Guides"_ustr);
    }
    else {
      p.param_operation = params.extract_input<bool>("Use Guides"_ustr);
    }
    p.param_profile = params.extract_input<int>("Start Clamp"_ustr);
    p.param_clamp_end = params.extract_input<int>("End Clamp"_ustr) + 1;
    p.param_angle = params.extract_input<float>("Tangent Scale"_ustr);
  }
  if constexpr (ELEM(Type, CU_HIST_PATCH, CU_HIST_XNURBS, CU_HIST_FIT_MESH)) {
    p.patch_degree = params.extract_input<int>("Degree"_ustr);
    p.patch_points_u = params.extract_input<int>("Points U"_ustr);
    p.patch_points_v = params.extract_input<int>("Points V"_ustr);
    continuity = params.extract_input<int>("Continuity"_ustr);
    p.patch_tension = params.extract_input<float>("Tension"_ustr);
    p.patch_uv_flow = params.extract_input<int>("UV Flow"_ustr);
    p.patch_energy = params.extract_input<int>("Energy"_ustr);
    p.patch_quad_corners = params.extract_input<bool>("Quad Corners"_ustr);
    p.patch_planar = params.extract_input<bool>("Planar"_ustr);
    p.patch_tol_g0 = params.extract_input<float>("G0 Tolerance"_ustr);
    p.patch_tol_g1 = params.extract_input<float>("G1 Tolerance"_ustr);
    p.param_radius = params.extract_input<float>("Tangent Scale"_ustr);
  }
  if constexpr (Type == CU_HIST_PIPE) {
    p.param_radius = params.extract_input<float>("Radius"_ustr);
  }
  if constexpr (ELEM(Type, CU_HIST_SQUARE, CU_HIST_CONSTRAINED)) {
    p.patch_points_u = params.extract_input<int>("Points"_ustr);
  }
  if constexpr (ELEM(Type, CU_HIST_CORNER_PATCH, CU_HIST_CENTER_FILL)) {
    p.param_profile = params.extract_input<int>("Continuity"_ustr);
    p.param_radius = params.extract_input<float>("Tangent Scale"_ustr);
    if constexpr (Type == CU_HIST_CORNER_PATCH) {
      p.param_operation = params.extract_input<int>("Edge A"_ustr);
      p.param_reverse = params.extract_input<int>("Edge B"_ustr);
      p.edge_id = params.extract_input<int>("Edge C"_ustr);
    }
  }
  if constexpr (Type == CU_HIST_OFFSET_SURFACE) {
    p.param_radius = params.extract_input<float>("Distance"_ustr);
    p.patch_energy = params.extract_input<MenuValue>("Distance Space"_ustr).value;
  }
  if constexpr (ELEM(Type, CU_HIST_MATCH, CU_HIST_BLEND)) {
    p.param_operation = params.extract_input<int>("Edge"_ustr);
    const int target = params.extract_input<int>("Target Edge"_ustr);
    p.param_profile = params.extract_input<int>("Continuity"_ustr);
    p.param_radius = params.extract_input<float>("Tangent Scale"_ustr);
    p.patch_uv_flow = params.extract_input<bool>("Flip"_ustr);
    if constexpr (Type == CU_HIST_MATCH) {
      p.param_reverse = target;
      p.param_angle = params.extract_input<float>("Range Start"_ustr);
      p.param_depth = params.extract_input<float>("Range End"_ustr);
      p.patch_quad_corners = params.extract_input<bool>("Preserve Opposite"_ustr);
      p.patch_energy = params.extract_input<bool>("Geometric"_ustr);
    }
    else {
      p.edge_id = target;
      p.param_reverse = params.extract_input<int>("Target Continuity"_ustr);
      p.param_count = std::lround(params.extract_input<float>("Count"_ustr));
      p.patch_points_u = params.extract_input<int>("Spans"_ustr);
      p.param_angle = params.extract_input<float>("Bulge"_ustr);
      p.param_depth = params.extract_input<float>("Bias"_ustr);
      p.patch_quad_corners = params.extract_input<bool>("Use Guides"_ustr);
    }
  }
  if constexpr (ELEM(Type, CU_HIST_FLANGE, CU_HIST_HEM)) {
    p.param_operation = params.extract_input<int>("Edge"_ustr);
    p.param_radius = params.extract_input<float>("Length"_ustr);
    p.param_angle = params.extract_input<float>("Angle"_ustr);
    p.param_profile = params.extract_input<int>("Direction Mode"_ustr);
    copy_v3_v3(p.extrude_dir, params.extract_input<float3>("Direction"_ustr));
    if constexpr (Type == CU_HIST_HEM) {
      p.param_depth = params.extract_input<float>("Thickness"_ustr);
      p.patch_tension = params.extract_input<float>("Return Length"_ustr);
      p.param_count = std::lround(params.extract_input<float>("Count"_ustr));
      p.param_reverse = params.extract_input<bool>("Flip"_ustr);
    }
  }
  if (execute_roles<Type>(params, p, continuity)) {
    return;
  }
  Vector<Object *> objects;
  if (Object *object = params.extract_input<Object *>("Object"_ustr)) {
    objects.append(object);
  }
  auto more_objects = params.extract_input<bke::List<Object *>>("Objects"_ustr);
  objects.extend(more_objects.ensure_array_storage());
  Vector<SurfaceSource> sources;
  const CurveHistInput *selector = p.inputs.first();
  bool ok = true;
  for (Object *object : objects) {
    ok = gather_object(params, object, selector, body_index, sources) && ok;
    if (selector) {
      selector = selector->next;
    }
  }
  auto geometries = params.extract_input<bke::List<GeometrySet>>("Geometry"_ustr);
  Vector<Curve *> owned;
  const float4x4 world = sheet_node::tree_to_world(params);
  for (const GeometrySet &geometry : geometries.ensure_array_storage()) {
    if constexpr (ELEM(Type, CU_HIST_FIT_MESH, CU_HIST_TPMS_RECONSTRUCT)) {
      if (const Mesh *mesh = geometry.get_mesh()) {
        SurfaceSource source;
        source.mesh = mesh;
        source.to_world = world;
        sources.append(source);
      }
    }
    if (const Curves *curves = geometry.get_curves()) {
      Curve *legacy = sheet_curves_to_legacy(curves->geometry.wrap());
      owned.append(legacy);
      for (const Nurb &spline : legacy->nurb) {
        sources.append({legacy, &spline, nullptr, world, continuity});
      }
    }
    if (const bke::SketchComponent *sketch = geometry.get_component<bke::SketchComponent>()) {
      if (const Curve *curve = sketch->get()) {
        for (const Nurb &spline : curve->nurb) {
          sources.append({curve, &spline, nullptr, world * sketch->transform(), continuity});
        }
      }
    }
    if (const bke::SheetComponent *sheets = geometry.get_component<bke::SheetComponent>()) {
      for (const int i : IndexRange(sheets->bodies_num())) {
        const Curve *curve = sheets->get(i);
        for (const Nurb &spline : curve->nurb) {
          sources.append({curve, &spline, nullptr, world * sheets->transform(i), continuity});
        }
      }
    }
  }
  Curve *made = nullptr;
  std::string error;
  GeometrySet geometry, wall_a, wall_b;
  if constexpr (Type == CU_HIST_PIPE) {
    auto &bodies = geometry.get_component_for_write<bke::SheetComponent>();
    int failed = 0;
    for (const int i : sources.index_range()) {
      if (sheet_solve_cancelled(true)) {
        break;
      }
      Curve *pipe = nullptr;
      std::string why;
      if (ok) {
        sheet_node_surface(world, sources.as_span().slice(i, 1), p, &pipe, why);
      }
      if (pipe) {
        bodies.add(pipe, float4x4::identity());
        bodies.set_status(bodies.bodies_num() - 1, {true, false, i, -1, ""});
      }
      else {
        failed++;
        params.error_message_add(NodeWarningType::Error, "Rail " + std::to_string(i) + ": " + why);
      }
    }
    for (Curve *curve : owned) {
      BKE_id_free(nullptr, curve);
    }
    if (sheet_solve_cancelled(true)) {
      params.error_message_add(NodeWarningType::Error,
                               "Pipe construction cancelled; no partial batch returned");
      params.set_default_remaining_outputs();
      return;
    }
    params.set_output("Rail Count"_ustr, int(sources.size()));
    params.set_output("Failed Count"_ustr, failed);
    params.set_output("Success"_ustr, !sources.is_empty() && failed == 0);
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  if (ok && (!sources.is_empty() || Type == CU_HIST_SHEET_GEM)) {
    lazy_threading::send_hint();
    sheet_node::construct_surface_outputs(world, sources, p, made, wall_a, wall_b, error);
  }
  for (Curve *curve : owned) {
    BKE_id_free(nullptr, curve);
  }
  if (sheet_solve_cancelled(true)) {
    if (made) {
      BKE_id_free(nullptr, made);
    }
    params.error_message_add(NodeWarningType::Error, "Surface construction cancelled");
    params.set_default_remaining_outputs();
    return;
  }
  if (!made) {
    params.error_message_add(NodeWarningType::Error,
                             error.empty() ? TIP_("The construction has no valid inputs") : error);
    params.set_default_remaining_outputs();
    return;
  }
  geometry.get_component_for_write<bke::SheetComponent>().replace(made, float4x4::identity());
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Warning, error);
  }
  if (Type != CU_HIST_PIPE && !role_names<Type>().is_empty()) {
    params.set_output("Group Count"_ustr, 1);
    params.set_output("Failed Groups"_ustr, 0);
    params.set_output("Success"_ustr, true);
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
  if constexpr (ELEM(Type, CU_HIST_FILLET, CU_HIST_BLEND)) {
    params.set_output("Wall A"_ustr, std::move(wall_a));
    params.set_output("Wall B"_ustr, std::move(wall_b));
  }
  if constexpr (Type == CU_HIST_FILLET) {
    params.set_output("Success"_ustr, true);
  }
  params.set_default_remaining_outputs();
}

template<int Type> static void register_surface(const UString idname, const char *name)
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, idname);
  ntype.ui_name = name;
  ntype.ui_description = "Construct a NURBS sheet from ordered curves and surfaces";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare<Type>;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec<Type>;
  bke::node_register_type(ntype);
}

static void node_register()
{
  register_surface<CU_HIST_FILLET>("GeometryNodeSheetSurfaceFillet"_ustr, "Sheet Surface Fillet");
  register_surface<CU_HIST_BOOLEAN>("GeometryNodeSheetSurfaceBoolean"_ustr,
                                    "Sheet Surface Boolean");
  register_surface<CU_HIST_SHEET_GEM>("GeometryNodeSheetGem"_ustr, "Sheet Gem");
  register_surface<CU_HIST_TPMS_RECONSTRUCT>("GeometryNodeSheetTPMS"_ustr, "Sheet TPMS");
  register_surface<CU_HIST_PLANAR_CURVES>("GeometryNodeSheetPlanarCurves"_ustr,
                                          "Sheet Planar Curves");
  register_surface<CU_HIST_EXTRUDE>("GeometryNodeSheetExtrudeCurve"_ustr, "Sheet Extrude Curve");
  register_surface<CU_HIST_REVOLVE>("GeometryNodeSheetRevolve"_ustr, "Sheet Revolve");
  register_surface<CU_HIST_LOFT>("GeometryNodeSheetLoft"_ustr, "Sheet Loft");
  register_surface<CU_HIST_SWEEP>("GeometryNodeSheetSweep"_ustr, "Sheet Sweep");
  register_surface<CU_HIST_PATCH>("GeometryNodeSheetPatchFill"_ustr, "Sheet Patch Fill");
  register_surface<CU_HIST_MATCH>("GeometryNodeSheetMatch"_ustr, "Sheet Match");
  register_surface<CU_HIST_BLEND>("GeometryNodeSheetBlend"_ustr, "Sheet Blend");
  register_surface<CU_HIST_FLANGE>("GeometryNodeSheetFlange"_ustr, "Sheet Flange");
  register_surface<CU_HIST_HEM>("GeometryNodeSheetHem"_ustr, "Sheet Hem");
  register_surface<CU_HIST_BIRAIL>("GeometryNodeSheetBirail"_ustr, "Sheet Birail");
  register_surface<CU_HIST_TRIRAIL>("GeometryNodeSheetTrirail"_ustr, "Sheet Trirail");
  register_surface<CU_HIST_PIPE>("GeometryNodeSheetPipe"_ustr, "Sheet Pipe");
  register_surface<CU_HIST_SQUARE>("GeometryNodeSheetSquare"_ustr, "Sheet Square");
  register_surface<CU_HIST_XNURBS>("GeometryNodeSheetXNurbs"_ustr, "Sheet XNurbs");
  register_surface<CU_HIST_CONSTRAINED>("GeometryNodeSheetConstrained"_ustr, "Sheet Constrained");
  register_surface<CU_HIST_CORNER_PATCH>("GeometryNodeSheetCornerPatch"_ustr,
                                         "Sheet Corner Patch");
  register_surface<CU_HIST_CENTER_FILL>("GeometryNodeSheetCenterFill"_ustr, "Sheet Center Fill");
  register_surface<CU_HIST_OFFSET_SURFACE>("GeometryNodeSheetOffsetSurface"_ustr,
                                           "Sheet Offset Surface");
  register_surface<CU_HIST_FIT_MESH>("GeometryNodeSheetFitMesh"_ustr, "Sheet Fit Mesh");
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_surface_cc
