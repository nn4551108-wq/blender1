/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BKE_curve_legacy_convert.hh"
#include "BKE_curves.hh"
#include "BKE_geometry_fields.hh"
#include "BKE_mesh.hh"
#include "BKE_pointcloud.hh"
#include "DNA_pointcloud_types.h"
#include "GEO_join_geometries.hh"
#include "NOD_geometry_nodes_list.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"
#include "node_geometry_sheet_paths.hh"

namespace blender::nodes::node_geo_sheet_extract_cc {

enum class Extract { Edges, Faces, Vertices };

template<Extract Type> static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field();
  if constexpr (Type != Extract::Faces) {
    b.add_input<decl::Float>("Value"_ustr)
        .evaluated_geometry_field()
        .description("Field to capture as sheet_value on extracted curves or points");
  }
  b.add_output<decl::Geometry>(Type == Extract::Edges ? "Curves"_ustr :
                               Type == Extract::Faces ? "Sheet"_ustr :
                                                        "Points"_ustr);
  b.add_output<decl::Int>("Count"_ustr);
  b.add_output<decl::Bool>("Valid"_ustr);
  b.add_input<decl::Bool>("All Bodies"_ustr)
      .default_value(false)
      .description("Extract from every selected body; otherwise preserve the legacy Body Index");
  b.add_input<decl::Bool>("Body Selection"_ustr).default_value(true).evaluated_geometry_field();
  if constexpr (Type == Extract::Faces) {
    b.add_input<decl::Bool>("One Face per Item"_ustr).default_value(false);
  }
  b.add_output<decl::Geometry>("Items"_ustr).structure_type(StructureType::List).propagate_all();
}

static void int_attribute(bke::MutableAttributeAccessor attributes,
                          StringRef name,
                          bke::AttrDomain domain,
                          Span<int> values)
{
  auto writer = attributes.lookup_or_add_for_write_only_span<int>(name, domain);
  writer.span.copy_from(values);
  writer.finish();
}

template<Extract Type>
static bool extract_one(GeoNodeExecParams &params,
                        const GeometrySet &geometry,
                        const int index,
                        const Field<bool> &selection,
                        const Field<float> &value,
                        const bool separate_faces,
                        GeometrySet &r_result,
                        int &r_count)
{
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  if (!sheet || index < 0 || index >= sheet->bodies_num()) {
    params.error_message_add(NodeWarningType::Info, TIP_("No sheet body at this index"));
    return false;
  }
  constexpr auto domain = Type == Extract::Edges ? sheet_node::QueryDomain::Edge :
                          Type == Extract::Faces ? sheet_node::QueryDomain::Face :
                                                   sheet_node::QueryDomain::Vertex;
  const Curve &body = *sheet->get(index);
  const float4x4 transform = sheet->transform(index);
  const sheet_node::QueryFieldContext context(body,
                                              sheet_node::tree_to_world(params) * transform,
                                              domain,
                                              sheet->version(index),
                                              index,
                                              sheet);
  fn::FieldEvaluator evaluator(context, context.size());
  evaluator.set_selection(selection);
  if constexpr (Type != Extract::Faces) {
    evaluator.add(value);
  }
  evaluator.evaluate();
  Vector<int> chosen;
  evaluator.get_evaluated_selection_as_mask().foreach_index(
      [&](int64_t i) { chosen.append(int(i)); });
  Vector<int> ids;
  for (const int i : chosen)
    ids.append(context.id(i));
  const int count = int(chosen.size());
  if constexpr (Type == Extract::Faces) {
    std::string error;
    if (separate_faces) {
      auto &output = r_result.get_component_for_write<bke::SheetComponent>();
      for (const int id : ids) {
        Curve *face = sheet_query::extract_faces(body, Span<int>(&id, 1), error);
        if (!face) {
          params.error_message_add(NodeWarningType::Error, error);
          return false;
        }
        output.add(face,
                   transform,
                   bke::GeometryOwnershipType::Owned,
                   sheet_node::derived_version(body, *face, sheet->version(index)));
        auto identity = output.identity(output.bodies_num() - 1);
        identity.owner = sheet->identity(index).owner;
        identity.parent = sheet->identity(index).occurrence;
        output.set_identity(output.bodies_num() - 1, identity);
        output.set_path(output.bodies_num() - 1, sheet->path(index));
      }
      Array<int> source_indices(output.bodies_num(), index);
      output.transfer_attributes(*sheet, source_indices);
      r_count = count;
      return true;
    }
    Curve *copy = sheet_query::extract_faces(body, ids, error);
    if (!copy && count != 0) {
      params.error_message_add(NodeWarningType::Error, error);
      return false;
    }
    GeometrySet result;
    if (copy) {
      auto version = sheet_node::derived_version(body, *copy, sheet->version(index));
      result.get_component_for_write<bke::SheetComponent>().add(
          copy, transform, bke::GeometryOwnershipType::Owned, std::move(version));
    }
    if (copy) {
      auto &output = result.get_component_for_write<bke::SheetComponent>();
      auto identity = sheet->identity(index);
      identity.parent = identity.occurrence;
      identity.occurrence = output.identity().occurrence;
      output.set_identity(0, identity);
      output.set_path(0, sheet->path(index));
      output.transfer_attributes(*sheet, Span<int>(&index, 1));
    }
    r_result = std::move(result);
  }
  else {
    std::optional<bke::MutableAttributeAccessor> attributes;
    GeometrySet result;
    if constexpr (Type == Extract::Edges) {
      Curve legacy{};
      Vector<int> kinds;
      Vector<int> sampled;
      for (const int id : ids) {
        int kind = 0;
        bool approximation = false;
        Nurb *nu = sheet_query::edge_curve(body, id, kind, approximation);
        if (!nu) {
          BKE_nurbList_free(&legacy.nurb);
          params.error_message_add(NodeWarningType::Error,
                                   TIP_("A selected edge has no extractable curve"));
          return false;
        }
        BLI_addtail(&legacy.nurb, nu);
        kinds.append(kind);
        sampled.append(approximation);
      }
      if (count) {
        Curves *curves = bke::curve_legacy_to_curves(legacy, legacy.nurb);
        BKE_nurbList_free(&legacy.nurb);
        if (!curves) {
          return false;
        }
        curves->geometry.wrap().transform(transform);
        attributes = curves->geometry.wrap().attributes_for_write();
        int_attribute(*attributes, "sheet_extraction_kind", bke::AttrDomain::Curve, kinds);
        int_attribute(*attributes, "sheet_sampled", bke::AttrDomain::Curve, sampled);
        result = GeometrySet::from_curves(curves);
      }
    }
    else {
      PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points, count);
      MutableSpan<float3> positions = points->positions_for_write();
      const sheet_query::Topology local = sheet_query::topology(body, transform, false, false);
      for (const int i : chosen.index_range()) {
        positions[i] = float3(local.vertices[chosen[i]].position);
      }
      attributes = points->attributes_for_write();
      result = GeometrySet::from_pointcloud(points);
    }
    if (count) {
      constexpr auto attr_domain = Type == Extract::Edges ? bke::AttrDomain::Curve :
                                                            bke::AttrDomain::Point;
      const auto source_attributes = *sheet->attributes();
      constexpr auto logical_domain = Type == Extract::Edges ? bke::AttrDomain::SheetEdge :
                                                               bke::AttrDomain::SheetVertex;
      const auto range = sheet->domain_range(logical_domain, index);
      source_attributes.foreach_attribute([&](const bke::AttributeIter &attribute) {
        if (attribute.is_builtin ||
            !ELEM(attribute.domain, logical_domain, bke::AttrDomain::SheetBody))
        {
          return;
        }
        auto writer = attributes->lookup_or_add_for_write_only_span(
            attribute.name, attr_domain, attribute.data_type);
        if (!writer) {
          return;
        }
        const auto values = attribute.get().varray;
        for (const int i : chosen.index_range()) {
          values.get(attribute.domain == bke::AttrDomain::SheetBody ? index :
                                                                      range.start() + chosen[i],
                     writer.span[i]);
        }
        writer.finish();
      });
      Vector<Vector<int>> paths(count, sheet->path(index));
      sheet_node::write_paths(*attributes, attr_domain, paths);
      int_attribute(*attributes, "sheet_source_id", attr_domain, ids);
      Array<int> body_indices(count, index);
      int_attribute(*attributes, "sheet_source_body", attr_domain, body_indices);
      const auto &identity = sheet->identity(index);
      const std::pair<const char *, uint64_t> tokens[] = {{"owner", identity.owner},
                                                          {"occurrence", identity.occurrence},
                                                          {"parent", identity.parent}};
      for (auto [name, token] : tokens) {
        for (int high = 0; high < 2; high++) {
          Array<int> values(count, int32_t(uint32_t(token >> (high * 32))));
          int_attribute(*attributes,
                        std::string("sheet_") + name + (high ? "_high" : "_low"),
                        attr_domain,
                        values);
        }
      }
      sheet_node::CacheKey version;
      version.add_body(body);
      /* A session content signature accompanies the local source IDs. The cache signature
       * includes external ID addresses, so this metadata is neither a persistent reference nor
       * a promise to resolve an ID on a different body. Sheet Capture checks runtime identity. */
      for (int lane = 0; lane < 4; lane++) {
        const uint64_t word = lane < 2 ? version.a : version.b;
        const uint32_t bits = uint32_t(word >> ((lane % 2) * 32));
        int signed_bits;
        memcpy(&signed_bits, &bits, sizeof(bits));
        Array<int> hashes(count, signed_bits);
        int_attribute(
            *attributes, "sheet_source_version_" + std::to_string(lane), attr_domain, hashes);
      }
      static const char *source_attribute_names[] = {"sheet_source_step",
                                                     "sheet_source_kind",
                                                     "sheet_source_key",
                                                     "sheet_source_tag_count",
                                                     "sheet_source_role",
                                                     "sheet_source_sub_depth",
                                                     "sheet_source_split_path_0",
                                                     "sheet_source_split_path_1",
                                                     "sheet_source_split_path_2",
                                                     "sheet_source_split_path_3"};
      for (int query = 0; query < 10; query++) {
        fn::FieldEvaluator tags(context, context.size());
        tags.add(sheet_node::source_query_field(query));
        tags.evaluate();
        const VArray<int> input = tags.get_evaluated<int>(0);
        Array<int> values(count);
        for (const int i : chosen.index_range())
          values[i] = input[chosen[i]];
        int_attribute(*attributes, source_attribute_names[query], attr_domain, values);
      }
      auto values = attributes->lookup_or_add_for_write_only_span<float>("sheet_value",
                                                                         attr_domain);
      const VArray<float> input = evaluator.get_evaluated<float>(0);
      for (const int i : chosen.index_range())
        values.span[i] = input[chosen[i]];
      values.finish();
    }
    r_result = std::move(result);
  }
  r_count = count;
  return true;
}

template<Extract Type> static void node_exec(GeoNodeExecParams params)
{
  const GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int index = params.extract_input<int>("Body Index"_ustr);
  const bool all = params.extract_input<bool>("All Bodies"_ustr);
  const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);
  const Field<bool> body_selection = params.extract_input<Field<bool>>("Body Selection"_ustr);
  Field<float> value(0);
  if constexpr (Type != Extract::Faces) {
    value = params.extract_input<Field<float>>("Value"_ustr);
  }
  bool separate_faces = false;
  if constexpr (Type == Extract::Faces) {
    separate_faces = params.extract_input<bool>("One Face per Item"_ustr);
  }
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  Vector<GeometrySet> results;
  int count = 0;
  bool valid = sheet != nullptr;
  Vector<Vector<int>> empty_paths;
  if (sheet) {
    empty_paths = sheet->empty_paths;
    const bke::GeometryFieldContext context(*sheet, bke::AttrDomain::SheetBody);
    fn::FieldEvaluator evaluator(context, sheet->bodies_num());
    evaluator.set_selection(body_selection);
    evaluator.evaluate();
    if (!all && (index < 0 || index >= sheet->bodies_num())) {
      valid = false;
    }
    evaluator.get_evaluated_selection_as_mask().foreach_index([&](int body) {
      if (!all && body != index) {
        return;
      }
      GeometrySet result;
      int extracted = 0;
      if (!extract_one<Type>(
              params, geometry, body, selection, value, separate_faces, result, extracted))
      {
        valid = false;
        return;
      }
      count += extracted;
      if (!extracted) {
        empty_paths.append_non_duplicates(sheet->path(body));
      }
      if constexpr (Type == Extract::Faces) {
        if (separate_faces) {
          const auto *faces = result.get_component<bke::SheetComponent>();
          if (faces) {
            for (const int face : IndexRange(faces->bodies_num())) {
              GeometrySet item;
              auto component = faces->gather_bodies(Span<int>(&face, 1));
              item.add(*component);
              results.append(std::move(item));
            }
          }
          return;
        }
      }
      if (extracted) {
        results.append(std::move(result));
      }
    });
  }
  if (!valid) {
    results.clear();
    count = 0;
  }
  GeometrySet joined = geometry::join_geometries(results, {});
  if (valid && !empty_paths.is_empty()) {
    auto &component = joined.get_component_for_write<bke::SheetComponent>();
    for (const auto &path : empty_paths) {
      bool occupied = false;
      for (const int i : IndexRange(component.bodies_num())) {
        occupied |= component.path(i) == path;
      }
      if (!occupied) {
        component.empty_paths.append_non_duplicates(path);
      }
    }
  }
  params.set_output(Type == Extract::Edges ? "Curves"_ustr :
                    Type == Extract::Faces ? "Sheet"_ustr :
                                             "Points"_ustr,
                    std::move(joined));
  params.set_output("Count"_ustr, count);
  params.set_output("Valid"_ustr, valid);
  params.set_output("Items"_ustr, GList::from_container(std::move(results)));
}

template<Extract Type> static void register_type(UString id, const char *name)
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, id);
  ntype.ui_name = name;
  ntype.ui_description = "Extract selected Sheet elements with their geometry and source metadata";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare<Type>;
  ntype.geometry_node_execute = node_exec<Type>;
  bke::node_register_type(ntype);
}

static void node_register()
{
  register_type<Extract::Edges>("GeometryNodeSheetEdgesToCurves"_ustr, "Sheet Edges to Curves");
  register_type<Extract::Faces>("GeometryNodeSheetFacesToSheet"_ustr, "Sheet Faces to Sheet");
  register_type<Extract::Vertices>("GeometryNodeSheetVerticesToPoints"_ustr,
                                   "Sheet Vertices to Points");
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_extract_cc
