/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curves.hh"
#include "BKE_geometry_fields.hh"
#include "BKE_instances.hh"
#include "BKE_pointcloud.hh"
#include "BLI_set.hh"
#include "DNA_pointcloud_types.h"
#include "GEO_join_geometries.hh"
#include "NOD_geometry_nodes_list.hh"
#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_paths.hh"
#include <cmath>

namespace blender::nodes::node_geo_sheet_data_cc {

enum class Metric {
  Index,
  Area,
  Volume,
  Centroid,
  AreaCentroid,
  AreaValid,
  VolumeValid,
  CentroidValid,
  AreaCentroidValid,
  Closed,
  Sampled,
  Success,
  Skipped,
  Faces,
  Edges,
  Vertices,
  OwnerLow,
  OwnerHigh,
  OccurrenceLow,
  OccurrenceHigh,
  ParentLow,
  ParentHigh
};

template<typename T> class BodyField final : public bke::GeometryFieldInput {
  Metric metric_;
  float4x4 world_;

 public:
  BodyField(Metric metric, const float4x4 &world)
      : bke::GeometryFieldInput(CPPType::get<T>(), "Sheet Body Data"),
        metric_(metric),
        world_(world)
  {
  }
  fn::FieldInputValues get_values_for_context(const bke::GeometryFieldContext &context,
                                              const IndexMask & /*mask*/) const final
  {
    const auto *sheet = context.sheet();
    if (!sheet) {
      return {};
    }
    const Metric metric = metric_;
    const float4x4 world = world_;
    const auto values = VArray<T>::from_func(
        sheet->bodies_num(), [sheet, metric, world](int64_t i) -> T {
          if constexpr (std::is_same_v<T, int>) {
            if (metric == Metric::Index) {
              return int(i);
            }
            if (metric >= Metric::OwnerLow) {
              const auto &id = sheet->identity(i);
              const uint64_t token = metric <= Metric::OwnerHigh      ? id.owner :
                                     metric <= Metric::OccurrenceHigh ? id.occurrence :
                                                                        id.parent;
              const bool high = ELEM(
                  metric, Metric::OwnerHigh, Metric::OccurrenceHigh, Metric::ParentHigh);
              return int32_t(uint32_t(token >> (high ? 32 : 0)));
            }
            const auto topology = sheet_query::topology(
                *sheet->get(i), world * sheet->transform(i), false, false);
            return metric == Metric::Faces ? topology.faces.size() :
                   metric == Metric::Edges ? topology.edges.size() :
                                             topology.vertices.size();
          }
          else if constexpr (std::is_same_v<T, bool>) {
            if (metric == Metric::Success) {
              return sheet->status(i).success;
            }
            if (metric == Metric::Skipped) {
              return sheet->status(i).skipped;
            }
            const auto mass = sheet_query::mass(*sheet->get(i), world * sheet->transform(i));
            switch (metric) {
              case Metric::AreaValid:
                return mass.area.valid;
              case Metric::VolumeValid:
                return mass.volume.valid;
              case Metric::CentroidValid:
                return mass.centroid_valid;
              case Metric::AreaCentroidValid:
                return mass.area_centroid_valid;
              case Metric::Closed:
                return mass.closed;
              default:
                return mass.area.sampled || mass.volume.sampled;
            }
          }
          else {
            const auto mass = sheet_query::mass(*sheet->get(i), world * sheet->transform(i));
            if constexpr (std::is_same_v<T, float3>) {
              if (metric == Metric::AreaCentroid) {
                return mass.area_centroid_valid ? float3(mass.area_centroid) : float3(0);
              }
              return mass.centroid_valid ? float3(mass.centroid) : float3(0);
            }
            else {
              const auto value = metric == Metric::Area ? mass.area : mass.volume;
              return value.valid && std::isfinite(float(value.value)) ? float(value.value) : 0;
            }
          }
        });
    return sheet->attributes()->adapt_domain<T>(
        values, bke::AttrDomain::SheetBody, context.domain());
  }
  std::optional<bke::AttrDomain> preferred_domain(const GeometryComponent &component) const final
  {
    return component.type() == GeometryComponent::Type::Sheet ?
               std::optional(bke::AttrDomain::SheetBody) :
               std::nullopt;
  }
  void hash_unique(UniqueHashBytes &hash, fn::FieldHashDeep & /*cache*/) const final
  {
    hash.add(&metric_);
    hash.add(&world_);
  }
};

static void data_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Int>("Index"_ustr).structure_type(StructureType::Field);
  for (auto name : {"Area"_ustr, "Volume"_ustr}) {
    b.add_output<decl::Float>(name).structure_type(StructureType::Field);
  }
  b.add_output<decl::Vector>("Centroid"_ustr).structure_type(StructureType::Field);
  for (auto name : {"Area Valid"_ustr,
                    "Volume Valid"_ustr,
                    "Centroid Valid"_ustr,
                    "Is Closed"_ustr,
                    "Sampled"_ustr,
                    "Success"_ustr,
                    "Skipped"_ustr})
  {
    b.add_output<decl::Bool>(name).structure_type(StructureType::Field);
  }
  for (auto name : {"Face Count"_ustr, "Edge Count"_ustr, "Vertex Count"_ustr}) {
    b.add_output<decl::Int>(name).structure_type(StructureType::Field);
  }
  for (auto name : {"Owner Low"_ustr,
                    "Owner High"_ustr,
                    "Occurrence Low"_ustr,
                    "Occurrence High"_ustr,
                    "Parent Low"_ustr,
                    "Parent High"_ustr})
  {
    b.add_output<decl::Int>(name).structure_type(StructureType::Field);
  }
  b.add_output<decl::Vector>("Area Centroid"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Area Centroid Valid"_ustr).structure_type(StructureType::Field);
}

static void data_exec(GeoNodeExecParams params)
{
  const float4x4 world = sheet_node::tree_to_world(params);
  params.set_output("Index"_ustr, Field<int>::from_input<BodyField<int>>(Metric::Index, world));
  params.set_output("Area"_ustr, Field<float>::from_input<BodyField<float>>(Metric::Area, world));
  params.set_output("Volume"_ustr,
                    Field<float>::from_input<BodyField<float>>(Metric::Volume, world));
  params.set_output("Centroid"_ustr,
                    Field<float3>::from_input<BodyField<float3>>(Metric::Centroid, world));
  params.set_output("Area Centroid"_ustr,
                    Field<float3>::from_input<BodyField<float3>>(Metric::AreaCentroid, world));
  const std::pair<UString, Metric> bools[] = {
      {"Area Valid"_ustr, Metric::AreaValid},
      {"Volume Valid"_ustr, Metric::VolumeValid},
      {"Centroid Valid"_ustr, Metric::CentroidValid},
      {"Is Closed"_ustr, Metric::Closed},
      {"Area Centroid Valid"_ustr, Metric::AreaCentroidValid},
      {"Sampled"_ustr, Metric::Sampled},
      {"Success"_ustr, Metric::Success},
      {"Skipped"_ustr, Metric::Skipped}};
  for (auto [name, metric] : bools) {
    params.set_output(name, Field<bool>::from_input<BodyField<bool>>(metric, world));
  }
  const std::pair<UString, Metric> ints[] = {{"Face Count"_ustr, Metric::Faces},
                                             {"Edge Count"_ustr, Metric::Edges},
                                             {"Vertex Count"_ustr, Metric::Vertices},
                                             {"Owner Low"_ustr, Metric::OwnerLow},
                                             {"Owner High"_ustr, Metric::OwnerHigh},
                                             {"Occurrence Low"_ustr, Metric::OccurrenceLow},
                                             {"Occurrence High"_ustr, Metric::OccurrenceHigh},
                                             {"Parent Low"_ustr, Metric::ParentLow},
                                             {"Parent High"_ustr, Metric::ParentHigh}};
  for (auto [name, metric] : ints) {
    params.set_output(name, Field<int>::from_input<BodyField<int>>(metric, world));
  }
}

static void list_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Bool>("Selection"_ustr).default_value(true).evaluated_geometry_field();
  b.add_output<decl::Geometry>("Bodies"_ustr).structure_type(StructureType::List).propagate_all();
  b.add_output<decl::Int>("Count"_ustr);
}

static void list_exec(GeoNodeExecParams params)
{
  const GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);
  Vector<GeometrySet> items;
  if (const auto *sheet = geometry.get_component<bke::SheetComponent>()) {
    const bke::GeometryFieldContext context(*sheet, bke::AttrDomain::SheetBody);
    fn::FieldEvaluator evaluator(context, sheet->bodies_num());
    evaluator.set_selection(selection);
    evaluator.evaluate();
    evaluator.get_evaluated_selection_as_mask().foreach_index([&](int index) {
      GeometrySet item;
      auto component = sheet->gather_bodies(Span<int>(&index, 1));
      item.add(*component);
      items.append(std::move(item));
    });
  }
  params.set_output("Count"_ustr, int(items.size()));
  params.set_output("Bodies"_ustr, GList::from_container(std::move(items)));
}

static void join_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Bodies"_ustr).structure_type(StructureType::List).hide_value();
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all();
}

static void join_exec(GeoNodeExecParams params)
{
  const auto list = params.extract_input<GListPtr>("Bodies"_ustr);
  Vector<GeometrySet> items;
  if (list) {
    const auto values = list->varray().typed<GeometrySet>();
    for (const int i : IndexRange(list->size())) {
      items.append(values[i]);
    }
  }
  params.set_output("Sheet"_ustr, geometry::join_geometries(items, {}));
}

static void map_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Geometry>("Items"_ustr).supported_type(GeometryComponent::Type::PointCloud);
  b.add_input<decl::Bool>("All Matches"_ustr)
      .default_value(true)
      .description("Duplicate items for copied occurrences; otherwise reject ambiguous owners");
  b.add_output<decl::Geometry>("Items"_ustr).propagate_all();
  b.add_output<decl::Int>("Mapped Count"_ustr);
  b.add_output<decl::Int>("Lost Count"_ustr);
  b.add_output<decl::Int>("Ambiguous Count"_ustr);
  b.add_output<decl::Bool>("Valid"_ustr);
}

static void map_exec(GeoNodeExecParams params)
{
  const auto geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const auto items = params.extract_input<GeometrySet>("Items"_ustr);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  const PointCloud *points = items.get_pointcloud();
  const bool all_matches = params.extract_input<bool>("All Matches"_ustr);
  GeometrySet result;
  int lost = 0, ambiguous = 0;
  bool valid = sheet && points;
  Vector<int> source_indices, body_indices;
  if (valid) {
    const auto attributes = points->attributes();
    auto owner_low = attributes.lookup<int>("sheet_owner_low", bke::AttrDomain::Point);
    auto owner_high = attributes.lookup<int>("sheet_owner_high", bke::AttrDomain::Point);
    auto occurrence_low = attributes.lookup<int>("sheet_occurrence_low", bke::AttrDomain::Point);
    auto occurrence_high = attributes.lookup<int>("sheet_occurrence_high", bke::AttrDomain::Point);
    valid = owner_low && owner_high && occurrence_low && occurrence_high;
    if (valid) {
      Set<uint64_t> source_occurrences;
      for (const int point : IndexRange(points->totpoint)) {
        source_occurrences.add(uint64_t(uint32_t(occurrence_low.varray[point])) |
                               (uint64_t(uint32_t(occurrence_high.varray[point])) << 32));
      }
      Array<Vector<int>> matches(points->totpoint);
      for (const int point : IndexRange(points->totpoint)) {
        const uint64_t owner = uint64_t(uint32_t(owner_low.varray[point])) |
                               (uint64_t(uint32_t(owner_high.varray[point])) << 32);
        const uint64_t occurrence = uint64_t(uint32_t(occurrence_low.varray[point])) |
                                    (uint64_t(uint32_t(occurrence_high.varray[point])) << 32);
        for (const int body : IndexRange(sheet->bodies_num())) {
          const auto &id = sheet->identity(body);
          /* A target already represented in Items belongs to its own source row. Only a new
           * occurrence may fall back to its parent; otherwise an earlier duplicate's Seats
           * would also attach to the later duplicate after a harmless sort. */
          if (id.owner == owner &&
              (id.occurrence == occurrence ||
               (id.parent == occurrence && !source_occurrences.contains(id.occurrence))))
          {
            matches[point].append(body);
          }
        }
        lost += matches[point].is_empty();
        ambiguous += matches[point].size() > 1;
      }
      for (const int body : IndexRange(sheet->bodies_num())) {
        for (const int point : IndexRange(points->totpoint)) {
          if (matches[point].contains(body) && (all_matches || matches[point].size() == 1)) {
            source_indices.append(point);
            body_indices.append(body);
          }
        }
      }
      PointCloud *output = BKE_pointcloud_new_nomain(PointCloudType::Points,
                                                     source_indices.size());
      pointcloud_copy_parameters(*points, *output);
      auto destination = output->attributes_for_write();
      bke::gather_attributes(attributes,
                             bke::AttrDomain::Point,
                             bke::AttrDomain::Point,
                             {},
                             source_indices,
                             destination);
      auto indices = destination.lookup_or_add_for_write_only_span<int>("sheet_body_index",
                                                                        bke::AttrDomain::Point);
      indices.span.copy_from(body_indices);
      indices.finish();
      Vector<Vector<int>> paths;
      for (const int body : body_indices) {
        paths.append(sheet->path(body));
      }
      sheet_node::write_paths(destination, bke::AttrDomain::Point, paths);
      for (int high = 0; high < 2; high++) {
        auto token = destination.lookup_or_add_for_write_only_span<int>(
            high ? "sheet_occurrence_high" : "sheet_occurrence_low", bke::AttrDomain::Point);
        for (const int i : body_indices.index_range()) {
          token.span[i] = int32_t(
              uint32_t(sheet->identity(body_indices[i]).occurrence >> (high * 32)));
        }
        token.finish();
      }
      result = GeometrySet::from_pointcloud(output);
    }
  }
  if (!valid) {
    params.error_message_add(
        NodeWarningType::Error,
        TIP_("Items require owner and occurrence attributes from Sheet extraction or Stones"));
  }
  params.set_output("Items"_ustr, std::move(result));
  params.set_output("Mapped Count"_ustr, int(source_indices.size()));
  params.set_output("Lost Count"_ustr, lost);
  params.set_output("Ambiguous Count"_ustr, ambiguous);
  params.set_output("Valid"_ustr, valid && (all_matches || ambiguous == 0));
}

static const EnumPropertyItem path_operations[] = {
    {0, "GRAFT", 0, N_("Graft"), N_("Append a field-valued segment to each body's path")},
    {1, "FLATTEN", 0, N_("Flatten"), N_("Remove paths while retaining item order")},
    {2, "SIMPLIFY", 0, N_("Simplify"), N_("Remove the common prefix of all branches")},
    {3,
     "SHIFT",
     0,
     N_("Shift Paths"),
     N_("Remove leading path segments and stably merge branches")},
    {4, "SET", 0, N_("Set Branch"), N_("Replace each path with its field-valued segment")},
    {0, nullptr, 0, nullptr, nullptr}};

static void paths_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type({GeometryComponent::Type::Sheet,
                       GeometryComponent::Type::Curve,
                       GeometryComponent::Type::PointCloud});
  b.add_input<decl::Menu>("Operation"_ustr)
      .static_items(path_operations)
      .default_value(MenuValue(0));
  b.add_input<decl::Int>("Segment"_ustr).evaluated_geometry_field();
  b.add_input<decl::Int>("Shift"_ustr).default_value(1).min(0).max(64);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all();
  b.add_output<decl::Int>("Branch Count"_ustr);
}
static void paths_exec(GeoNodeExecParams params)
{
  auto geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int mode = params.extract_input<MenuValue>("Operation"_ustr).value;
  const auto segment = params.extract_input<Field<int>>("Segment"_ustr);
  const int shift = std::clamp(params.extract_input<int>("Shift"_ustr), 0, 64);
  Vector<Vector<int>> branches;
  bool too_deep = false;
  if (mode == 0) {
    if (const auto *sheet = geometry.get_component<bke::SheetComponent>()) {
      for (const int i : IndexRange(sheet->bodies_num())) {
        too_deep |= sheet->path(i).size() >= 64;
      }
      for (const auto &path : sheet->empty_paths) {
        too_deep |= path.size() >= 64;
      }
    }
    for (const auto type : {GeometryComponent::Type::Curve, GeometryComponent::Type::PointCloud}) {
      if (const auto *component = geometry.get_component(type)) {
        const auto attrs = *component->attributes();
        const auto domain = type == GeometryComponent::Type::Curve ? bke::AttrDomain::Curve :
                                                                     bke::AttrDomain::Point;
        const auto depth = attrs.lookup_or_default<int>("sheet_path_depth", domain, 0);
        for (const int i : IndexRange(attrs.domain_size(domain))) {
          too_deep |= depth.varray[i] >= 64;
        }
      }
    }
  }
  if (too_deep) {
    params.error_message_add(
        NodeWarningType::Error,
        TIP_("Graft would exceed the 64-segment path limit; input is unchanged"));
    params.set_output("Sheet"_ustr, std::move(geometry));
    params.set_output("Branch Count"_ustr, 0);
    return;
  }
  if (geometry.has<bke::SheetComponent>()) {
    auto &sheet = geometry.get_component_for_write<bke::SheetComponent>();
    const bke::GeometryFieldContext context(sheet, bke::AttrDomain::SheetBody);
    fn::FieldEvaluator evaluator(context, sheet.bodies_num());
    evaluator.add(segment);
    evaluator.evaluate();
    for (int i = 0; i < sheet.bodies_num(); i++) {
      branches.append_non_duplicates(sheet.path(i));
    }
    for (const auto &path : sheet.empty_paths) {
      branches.append_non_duplicates(path);
    }
    int prefix = 0;
    if (mode == 2 && !branches.is_empty()) {
      prefix = branches[0].size();
      for (const auto &path : branches) {
        prefix = std::min<int>(prefix, path.size());
        for (int j = 0; j < prefix; j++) {
          if (path[j] != branches[0][j]) {
            prefix = j;
            break;
          }
        }
      }
    }
    auto transform = [&](Vector<int> path, const int value) {
      if (mode == 1) {
        path.clear();
      }
      else if (mode == 0) {
        if (path.size() < 64) {
          path.append(value);
        }
        else {
          params.error_message_add(NodeWarningType::Error,
                                   TIP_("Sheet branch depth is limited to 64"));
        }
      }
      else if (mode == 4) {
        path = {value};
      }
      else {
        path = path.as_span().drop_front(std::min<int>(path.size(), mode == 2 ? prefix : shift));
      }
      return path;
    };
    branches.clear();
    for (const int i : IndexRange(sheet.bodies_num())) {
      const auto path = transform(sheet.path(i), evaluator.get_evaluated<int>(0)[i]);
      sheet.set_path(i, path);
      branches.append_non_duplicates(path);
    }
    Vector<Vector<int>> empty;
    for (const auto &path : sheet.empty_paths) {
      const auto changed = transform(path, 0);
      if (!branches.contains(changed)) {
        empty.append_non_duplicates(changed);
      }
    }
    sheet.empty_paths = std::move(empty);
    for (const auto &path : sheet.empty_paths) {
      branches.append_non_duplicates(path);
    }
  }
  for (const auto type : {GeometryComponent::Type::Curve, GeometryComponent::Type::PointCloud}) {
    if (!geometry.has(type)) {
      continue;
    }
    auto &component = geometry.get_component_for_write(type);
    const auto domain = type == GeometryComponent::Type::Curve ? bke::AttrDomain::Curve :
                                                                 bke::AttrDomain::Point;
    const auto attributes = *component.attributes();
    Vector<Vector<int>> paths;
    for (const int i : IndexRange(attributes.domain_size(domain))) {
      paths.append(sheet_node::read_path(attributes, domain, i));
    }
    const bke::GeometryFieldContext context(component, domain);
    fn::FieldEvaluator evaluator(context, paths.size());
    evaluator.add(segment);
    evaluator.evaluate();
    int prefix = mode == 2 && !paths.is_empty() ? paths[0].size() : 0;
    for (const auto &path : paths) {
      prefix = std::min<int>(prefix, path.size());
      for (int j = 0; j < prefix; j++) {
        if (path[j] != paths[0][j]) {
          prefix = j;
          break;
        }
      }
    }
    for (const int i : paths.index_range()) {
      auto &path = paths[i];
      if (mode == 0) {
        path.append(evaluator.get_evaluated<int>(0)[i]);
      }
      else if (mode == 1) {
        path.clear();
      }
      else if (mode == 4) {
        path = {evaluator.get_evaluated<int>(0)[i]};
      }
      else {
        path = path.as_span().drop_front(std::min<int>(path.size(), mode == 2 ? prefix : shift));
      }
      branches.append_non_duplicates(path);
    }
    sheet_node::write_paths(*component.attributes_for_write(), domain, paths);
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
  params.set_output("Branch Count"_ustr, int(branches.size()));
}

static void match_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("A"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Geometry>("B"_ustr).supported_type(GeometryComponent::Type::Sheet);
  sheet_node::declare_matching(b, 2);
  b.add_input<decl::Bool>("Match Paths"_ustr)
      .default_value(true)
      .description(
          "Match equal branch paths before matching items; otherwise match branches in insertion "
          "order");
  b.add_input<decl::Int>("Pair Limit"_ustr).default_value(1000).min(1).max(100000);
  b.add_input<decl::Int>("Memory Limit (MiB)"_ustr)
      .default_value(256)
      .min(1)
      .max(16384)
      .description(
          "Estimated output body and attribute payload; excludes temporary kernel allocations");
  b.add_output<decl::Geometry>("A"_ustr).propagate_all();
  b.add_output<decl::Geometry>("B"_ustr).propagate_all();
  b.add_output<decl::Int>("Pair Count"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}
static void match_exec(GeoNodeExecParams params)
{
  const auto a = params.extract_input<GeometrySet>("A"_ustr),
             b = params.extract_input<GeometrySet>("B"_ustr);
  const auto *sa = a.get_component<bke::SheetComponent>(),
             *sb = b.get_component<bke::SheetComponent>();
  const int mode = params.extract_input<MenuValue>("Matching"_ustr).value;
  const bool same_paths = params.extract_input<bool>("Match Paths"_ustr);
  const int limit = std::clamp(params.extract_input<int>("Pair Limit"_ustr), 1, 100000);
  const int64_t memory_limit =
      int64_t(std::clamp(params.extract_input<int>("Memory Limit (MiB)"_ustr), 1, 16384)) * 1024 *
      1024;
  int64_t memory_estimate = 0;
  auto payload = [](const bke::SheetComponent &sheet, const int body) {
    int64_t size = bke::curve_io::memory_usage(*sheet.get(body)) + 1024;
    sheet.attributes()->foreach_attribute([&](const bke::AttributeIter &attr) {
      if (!attr.is_builtin) {
        size += sheet.domain_range(attr.domain, body).size() * attr.get().varray.type().size;
      }
    });
    return size;
  };
  Vector<Vector<int>> pa, pb;
  auto branches = [](const bke::SheetComponent *s, Vector<Vector<int>> &paths) {
    if (!s) {
      return;
    }
    for (const int i : IndexRange(s->bodies_num())) {
      paths.append_non_duplicates(s->path(i));
    }
    for (const auto &p : s->empty_paths) {
      paths.append_non_duplicates(p);
    }
  };
  branches(sa, pa);
  branches(sb, pb);
  Vector<int> ia, ib;
  std::string error;
  if (mode == 0) {
    error = "All Tools is a sequential operation, not an independent pair mapping";
  }
  if (!same_paths && pa.size() != pb.size()) {
    error = "Ordered branch matching requires equal branch counts";
  }
  for (const int branch : pa.index_range()) {
    if (G.is_break) {
      error = "Branch matching cancelled";
      break;
    }
    if (!error.empty()) {
      break;
    }
    const int other = same_paths ? pb.as_span().first_index_try(pa[branch]) : branch;
    if (other < 0) {
      continue;
    }
    Vector<int> ai, bi;
    for (const int i : IndexRange(sa->bodies_num())) {
      if (sa->path(i) == pa[branch]) {
        ai.append(i);
      }
    }
    for (const int i : IndexRange(sb->bodies_num())) {
      if (sb->path(i) == pb[other]) {
        bi.append(i);
      }
    }
    /* Empty/missing branches produce no pairs in this explicit adapter, including Longest. */
    if (ai.is_empty() || bi.is_empty()) {
      continue;
    }
    const int64_t predicted = mode == 3 ? int64_t(ai.size()) * bi.size() :
                              mode == 4 ? std::min(ai.size(), bi.size()) :
                                          std::max(ai.size(), bi.size());
    if (ia.size() + predicted > limit) {
      error = "Branch matching exceeds Pair Limit";
      break;
    }
    Vector<std::pair<int, int>> pairs;
    if (!sheet_node::body_pairs(ai.size(), bi.size(), mode, pairs, error)) {
      break;
    }
    for (const auto &[x, y] : pairs) {
      memory_estimate += payload(*sa, ai[x]) + payload(*sb, bi[y]);
      if (memory_estimate > memory_limit) {
        error = "Branch matching exceeds Memory Limit (estimated output payload)";
        break;
      }
      ia.append(ai[x]);
      ib.append(bi[y]);
    }
  }
  GeometrySet ra, rb;
  if (error.empty() && sa && sb) {
    auto ca = sa->gather_bodies(ia), cb = sb->gather_bodies(ib);
    ra.add(*ca);
    rb.add(*cb);
    if (!same_paths) {
      auto &aligned = rb.get_component_for_write<bke::SheetComponent>();
      for (const int i : ib.index_range()) {
        aligned.set_path(i, sa->path(ia[i]));
      }
    }
  }
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Error, error);
  }
  params.set_output("A"_ustr, std::move(ra));
  params.set_output("B"_ustr, std::move(rb));
  params.set_output("Pair Count"_ustr, error.empty() ? int(ia.size()) : 0);
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Error"_ustr, std::move(error));
}

static void transfer_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Geometry>("Source"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Source Body"_ustr).default_value(0).evaluated_geometry_field();
  b.add_input<decl::String>("Name"_ustr).description("Attribute to transfer; empty transfers all");
  static const EnumPropertyItem modes[] = {
      {0, "DEFAULT", 0, N_("Default on Conflict"), N_("Report multiple origins and use defaults")},
      {1, "FIRST", 0, N_("First"), N_("Take the first origin in source domain order")},
      {2, "LAST", 0, N_("Last"), N_("Take the last origin in source domain order")},
      {3, "SUM", 0, N_("Sum"), N_("Sum numeric origins; overflow is rejected")},
      {4,
       "AVERAGE",
       0,
       N_("Average"),
       N_("Mean numeric origins; integer halves round away from zero")},
      {5, "MINIMUM", 0, N_("Minimum"), N_("Component minimum; boolean AND")},
      {6, "MAXIMUM", 0, N_("Maximum"), N_("Component maximum; boolean OR")},
      {0, nullptr, 0, nullptr, nullptr}};
  b.add_input<decl::Menu>("Merge"_ustr).static_items(modes).default_value(MenuValue(0));
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Int>("Conflict Count"_ustr);
  b.add_output<decl::Int>("Unmapped Count"_ustr);
  b.add_output<decl::Int>("Rejected Count"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
}

static void transfer_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const GeometrySet source_geometry = params.extract_input<GeometrySet>("Source"_ustr);
  const Field<int> source_body = params.extract_input<Field<int>>("Source Body"_ustr);
  const std::string name = params.extract_input<std::string>("Name"_ustr);
  const auto merge = bke::SheetComponent::AttributeMerge(
      params.extract_input<MenuValue>("Merge"_ustr).value);
  const auto *source = source_geometry.get_component<bke::SheetComponent>();
  bke::SheetComponent::AttributeTransferResult result;
  bool success = true;
  if (geometry.has<bke::SheetComponent>() && source) {
    auto &sheet = geometry.get_component_for_write<bke::SheetComponent>();
    const bke::GeometryFieldContext context(sheet, bke::AttrDomain::SheetBody);
    fn::FieldEvaluator evaluator(context, sheet.bodies_num());
    evaluator.add(source_body);
    evaluator.evaluate();
    const VArray<int> indices = evaluator.get_evaluated<int>(0);
    Vector<int> mapping;
    for (const int body : IndexRange(sheet.bodies_num())) {
      const int index = indices[body];
      bool related = false;
      if (index >= 0 && index < source->bodies_num()) {
        int depth = 0;
        for (auto v = sheet.version(body); v && depth++ < 1024; v = v->parent) {
          if (bke::sheet_versions_equal(v, source->version(index))) {
            related = true;
            break;
          }
        }
      }
      mapping.append(related ? index : -1);
      success &= related;
    }
    result = sheet.transfer_attributes(*source, mapping, merge, name);
  }
  else {
    success = false;
  }
  if (!success) {
    params.error_message_add(NodeWarningType::Error,
                             "Source Body must name an ancestor of each target body");
  }
  if (result.rejected ||
      (merge == bke::SheetComponent::AttributeMerge::Default && result.conflicts))
  {
    params.error_message_add(
        NodeWarningType::Warning,
        "Attribute merge has unresolved origins, unsupported types or numeric "
        "overflow; affected values use defaults. Select a compatible policy");
    success = false;
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
  params.set_output("Conflict Count"_ustr, result.conflicts);
  params.set_output("Unmapped Count"_ustr, result.unmapped);
  params.set_output("Rejected Count"_ustr, result.rejected);
  params.set_output("Success"_ustr, success);
}

static void node_register()
{
  static bke::bNodeType paths;
  geo_node_type_base(&paths, "GeometryNodeSheetPaths"_ustr);
  paths.ui_name = "Sheet Branch Paths";
  paths.nclass = NODE_CLASS_CONVERTER;
  paths.ui_description = "Graft, flatten, simplify, shift or group ordered Sheet branch paths";
  paths.declare = paths_declare;
  paths.geometry_node_execute = paths_exec;
  bke::node_register_type(paths);
  static bke::bNodeType match;
  geo_node_type_base(&match, "GeometryNodeSheetMatchBodies"_ustr);
  match.ui_name = "Sheet Match Bodies";
  match.nclass = NODE_CLASS_CONVERTER;
  match.ui_description =
      "Match branches and body items with explicit pairing and a bounded output size";
  match.declare = match_declare;
  match.geometry_node_execute = match_exec;
  bke::node_register_type(match);
  static bke::bNodeType mapping;
  geo_node_type_base(&mapping, "GeometryNodeSheetMapItems"_ustr);
  mapping.ui_name = "Sheet Map Items";
  mapping.ui_description =
      "Rebind extracted points and stone seats by owner and occurrence after sorting, filtering "
      "or copying bodies";
  mapping.nclass = NODE_CLASS_CONVERTER;
  mapping.declare = map_declare;
  mapping.geometry_node_execute = map_exec;
  bke::node_register_type(mapping);
  static bke::bNodeType data;
  geo_node_type_base(&data, "GeometryNodeSheetBodyData"_ustr);
  data.ui_name = "Sheet Body Data";
  data.ui_description = "Read measurements and status as fields on the native Sheet Body domain";
  data.nclass = NODE_CLASS_INPUT;
  data.declare = data_declare;
  data.geometry_node_execute = data_exec;
  bke::node_register_type(data);
  static bke::bNodeType list;
  geo_node_type_base(&list, "GeometryNodeSheetBodiesToList"_ustr);
  list.ui_name = "Sheet Bodies to List";
  list.ui_description = "Extract each selected exact body into a native Geometry list";
  list.nclass = NODE_CLASS_CONVERTER;
  list.declare = list_declare;
  list.geometry_node_execute = list_exec;
  bke::node_register_type(list);
  static bke::bNodeType join;
  geo_node_type_base(&join, "GeometryNodeSheetListToBodies"_ustr);
  join.ui_name = "Sheet List to Bodies";
  join.ui_description = "Join a native Geometry list, preserving body order and data";
  join.nclass = NODE_CLASS_CONVERTER;
  join.declare = join_declare;
  join.geometry_node_execute = join_exec;
  bke::node_register_type(join);
  static bke::bNodeType transfer;
  geo_node_type_base(&transfer, "GeometryNodeSheetTransferAttributes"_ustr);
  transfer.ui_name = "Sheet Transfer Attributes";
  transfer.ui_description =
      "Transfer named data through topology lineage with explicit merge policies and diagnostics";
  transfer.nclass = NODE_CLASS_CONVERTER;
  transfer.declare = transfer_declare;
  transfer.geometry_node_execute = transfer_exec;
  bke::node_register_type(transfer);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_data_cc
