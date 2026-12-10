/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

#include <array>
#include <cmath>
#include <map>
#include <tuple>
#include <vector>

#include "BKE_curve.hh"
#include "BKE_curve_legacy_convert.hh"
#include "BKE_curves.hh"
#include "BLI_set.hh"

namespace blender::nodes::sheet_node {

namespace {

using TagSource = std::tuple<int, short, int>;
using TagKey = std::tuple<int, short, int, short>;
using TagPath = std::tuple<TagSource, short, std::array<short, 4>>;

TagKey tag_key(const CurveSheetTag &tag)
{
  return {tag.step_id, tag.source_kind, tag.source_key, tag.role};
}

TagSource tag_source(const CurveSheetTag &tag)
{
  return {tag.step_id, tag.source_kind, tag.source_key};
}

bool sourced(const CurveSheetTag &tag)
{
  return tag.step_id != 0 || tag.source_kind != 0 || tag.source_key != 0;
}

struct Elements {
  Vector<int> ids;
  Map<int, int> canonical;
  Map<int, int> partner;
  Map<int, Vector<const CurveSheetTag *>> rows;
};

std::array<Elements, 3> elements(const Curve &body)
{
  const auto topology = sheet_query::topology(body, float4x4::identity(), false, false);
  std::array<Elements, 3> result;
  for (const auto &edge : topology.edges) {
    result[0].ids.append(edge.id);
    result[0].canonical.add(edge.id, edge.id);
    if (edge.partner_id) {
      result[0].canonical.add(edge.partner_id, edge.id);
      result[0].partner.add(edge.id, edge.partner_id);
    }
  }
  for (const auto &face : topology.faces) {
    result[1].ids.append(face.id);
    result[1].canonical.add(face.id, face.id);
  }
  for (const auto &vertex : topology.vertices) {
    result[2].ids.append(vertex.id);
    result[2].canonical.add(vertex.id, vertex.id);
  }
  for (const CurveSheetTag &row : body.sheet_tags) {
    if (!sourced(row)) {
      continue;
    }
    const int domain = row.elem_kind == CU_SHEET_TAG_EDGE ? 0 :
                       row.elem_kind == CU_SHEET_TAG_FACE ? 1 :
                       row.elem_kind == CU_SHEET_TAG_VERT ? 2 :
                                                            -1;
    if (domain < 0) {
      continue;
    }
    Elements &items = result[domain];
    if (const int *id = items.canonical.lookup_ptr(row.elem_id)) {
      items.rows.lookup_or_add_default(*id).append(&row);
    }
  }
  return result;
}

std::vector<TagPath> signature(Span<const CurveSheetTag *> rows)
{
  std::vector<TagPath> keys;
  for (const CurveSheetTag *row : rows) {
    keys.emplace_back(tag_source(*row),
                      row->sub_depth,
                      std::array<short, 4>{
                          row->sub_path[0], row->sub_path[1], row->sub_path[2], row->sub_path[3]});
  }
  std::sort(keys.begin(), keys.end());
  keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
  return keys;
}

/** Positive path extensions describe splits. Zero describes generated geometry, which is not
 * a surviving piece of its parent. At the four-level storage limit, ambiguous paths stay so. */
bool path_descends(const CurveSheetTag &source, const CurveSheetTag &target)
{
  if (source.sub_depth < 0 || source.sub_depth > 4 || target.sub_depth < source.sub_depth ||
      target.sub_depth > 4 || tag_source(source) != tag_source(target))
  {
    return false;
  }
  for (int i = 0; i < source.sub_depth; i++) {
    if (source.sub_path[i] != target.sub_path[i]) {
      return false;
    }
  }
  for (int i = source.sub_depth; i < target.sub_depth; i++) {
    if (target.sub_path[i] <= 0) {
      return false;
    }
  }
  return true;
}

void map_elements(const Elements &source,
                  const Elements &target,
                  Vector<std::pair<int, int>> &links,
                  Vector<int> &ambiguous,
                  const bool vertex_domain)
{
  std::map<TagSource, Vector<int>> candidates;
  std::map<std::vector<TagPath>, int> source_duplicates;
  for (const int id : source.ids) {
    source_duplicates[signature(source.rows.lookup_default(id, {}))]++;
  }
  for (const int id : target.ids) {
    for (const CurveSheetTag *row : target.rows.lookup_default(id, {})) {
      candidates[tag_source(*row)].append_non_duplicates(id);
    }
  }
  for (const int id : source.ids) {
    Vector<int> strong, weak;
    const int partner = source.partner.lookup_default(id, 0);
    /* IDs are monotonic within one owner. Both coedges represent one edge, including a subset
     * that kept the other side. IDs are never compared between unrelated version roots. */
    for (const int alias : {id, partner}) {
      if (const int *survivor = target.canonical.lookup_ptr(alias)) {
        strong.append_non_duplicates(*survivor);
      }
    }
    const auto rows = source.rows.lookup_default(id, {});
    if (!rows.is_empty()) {
      Vector<int> possible;
      for (const CurveSheetTag *row : rows) {
        const auto found = candidates.find(tag_source(*row));
        if (found != candidates.end()) {
          for (const int candidate : found->second) {
            possible.append_non_duplicates(candidate);
          }
        }
      }
      {
        for (const int candidate : possible) {
          if (strong.contains(candidate)) {
            continue;
          }
          bool all = true, split = true, exact = true, parent = false;
          const auto other = target.rows.lookup_default(candidate, {});
          for (const CurveSheetTag *row : rows) {
            bool hit = false, deeper = false, exact_row = false;
            for (const CurveSheetTag *to : other) {
              const bool direct = to->parent_elem == id || (partner && to->parent_elem == partner);
              if (path_descends(*row, *to)) {
                hit = true;
                deeper |= to->sub_depth > row->sub_depth;
                parent |= direct;
                exact_row |= tag_key(*row) == tag_key(*to) && row->sub_depth == to->sub_depth;
              }
              /* At the DNA path-depth limit, an explicit parent still identifies a split.
               * A zero final ordinal denotes generated geometry and must not inherit. */
              else if (direct && row->sub_depth == 4 && to->sub_depth == 4 &&
                       tag_source(*row) == tag_source(*to) && to->sub_path[3] > 0 &&
                       std::equal(row->sub_path, row->sub_path + 3, to->sub_path))
              {
                hit = true;
                parent = true;
              }
            }
            all &= hit;
            split &= deeper;
            exact &= exact_row;
          }
          /* New vertices inherit tags of incident edges. A new point along a split edge
           * is not a descendant of its endpoints without an explicit vertex parent. */
          if (all &&
              (parent || (!vertex_domain && split && source_duplicates[signature(rows)] == 1)))
          {
            strong.append_non_duplicates(candidate);
          }
          else if (!vertex_domain && all && (exact || split)) {
            weak.append_non_duplicates(candidate);
          }
        }
      }
    }
    if (strong.is_empty() && !weak.is_empty()) {
      if (weak.size() == 1 && source_duplicates[signature(rows)] == 1) {
        strong = weak;
      }
      else {
        ambiguous.append(id);
      }
    }
    std::sort(strong.begin(), strong.end());
    for (const int to : strong) {
      links.append({id, to});
    }
  }
}

struct FrozenData {
  bke::SheetBodyVersionPtr version;
  int body_index;
  uint64_t owner = 0, occurrence = 0;
  QueryDomain domain;
  Array<bool> selection, valid, split;
  Array<float> value;
  Array<int> count;

  explicit FrozenData(const QueryFieldContext &context)
      : version(context.version),
        body_index(context.body_index),
        domain(context.domain),
        selection(context.size(), false),
        valid(context.size(), false),
        split(context.size(), false),
        value(context.size(), 0.0f),
        count(context.size(), 0)
  {
    if (context.component) {
      owner = context.component->identity(body_index).owner;
      occurrence = context.component->identity(body_index).occurrence;
    }
  }
};

enum class FrozenQuery { Selection, Value, Valid, Split, Count };

template<typename T> class FrozenInput final : public fn::FieldInput {
  std::shared_ptr<const FrozenData> data_;
  FrozenQuery query_;

 public:
  FrozenInput(std::shared_ptr<const FrozenData> data, FrozenQuery query)
      : fn::FieldInput(CPPType::get<T>(), "Sheet Source Mapping"),
        data_(std::move(data)),
        query_(query)
  {
  }

  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet) {
      return {};
    }
    const bool same_item = data_->occurrence && sheet->component ?
                               sheet->component->identity(sheet->body_index).owner ==
                                       data_->owner &&
                                   sheet->component->identity(sheet->body_index).occurrence ==
                                       data_->occurrence :
                               sheet->body_index == data_->body_index;
    if (!bke::sheet_versions_equal(sheet->version, data_->version) ||
        sheet->domain != data_->domain || !same_item || sheet->size() != data_->selection.size())
    {
      return VArray<T>::from_single(T(), sheet->size());
    }
    const auto data = data_;
    const auto query = query_;
    return VArray<T>::from_func(sheet->size(), [data, query](int64_t i) -> T {
      switch (query) {
        case FrozenQuery::Selection:
          return T(data->selection[i]);
        case FrozenQuery::Value:
          return T(data->value[i]);
        case FrozenQuery::Valid:
          return T(data->valid[i]);
        case FrozenQuery::Split:
          return T(data->split[i]);
        case FrozenQuery::Count:
          return T(data->count[i]);
      }
      return T();
    });
  }
};

CapturedFields frozen_fields(const std::shared_ptr<const FrozenData> &data)
{
  return {fn::Field<bool>::from_input<FrozenInput<bool>>(data, FrozenQuery::Selection),
          fn::Field<float>::from_input<FrozenInput<float>>(data, FrozenQuery::Value),
          fn::Field<bool>::from_input<FrozenInput<bool>>(data, FrozenQuery::Valid)};
}

}  // namespace

bke::SheetBodyVersionPtr derived_version(const Curve &source,
                                         const Curve &result,
                                         bke::SheetBodyVersionPtr parent)
{
  auto version = std::make_shared<bke::SheetBodyVersion>();
  version->parent = std::move(parent);
  const auto before = elements(source), after = elements(result);
  for (int domain = 0; domain < 3; domain++) {
    map_elements(before[domain],
                 after[domain],
                 version->links[domain],
                 version->ambiguous[domain],
                 domain == 2);
  }
  return version;
}

CapturedFields capture_ids(const QueryFieldContext &context, const Span<int> ids)
{
  auto data = std::make_shared<FrozenData>(context);
  const Set<int> selected(ids);
  for (const int i : data->selection.index_range()) {
    data->selection[i] = selected.contains(context.id(i));
    data->valid[i] = true;
  }
  return frozen_fields(data);
}

RemappedFields remap_fields(const QueryFieldContext &source,
                            const QueryFieldContext &target,
                            const fn::Field<bool> &selection,
                            const fn::Field<float> &value)
{
  auto data = std::make_shared<FrozenData>(target);
  RemappedFields result;
  result.fields = frozen_fields(data);
  result.match_count = fn::Field<int>::from_input<FrozenInput<int>>(data, FrozenQuery::Count);
  result.split = fn::Field<bool>::from_input<FrozenInput<bool>>(data, FrozenQuery::Split);
  Vector<const bke::SheetBodyVersion *> path;
  auto ancestor = target.version;
  while (ancestor && !bke::sheet_versions_equal(ancestor, source.version)) {
    path.append(ancestor.get());
    ancestor = ancestor->parent;
  }
  result.compatible = bke::sheet_versions_equal(ancestor, source.version) &&
                      source.domain == target.domain;
  if (!result.compatible) {
    return result;
  }
  std::reverse(path.begin(), path.end());
  fn::FieldEvaluator evaluator(source, source.size());
  evaluator.add(selection);
  evaluator.add(value);
  evaluator.evaluate();
  const auto selected = evaluator.get_evaluated<bool>(0);
  const auto values = evaluator.get_evaluated<float>(1);
  Map<int, int> target_indices;
  for (int i = 0; i < target.size(); i++) {
    target_indices.add(target.id(i), i);
  }
  const int domain = int(source.domain);
  /* Compose per-edit correspondences. Keeping the intermediate relations avoids treating a
   * later generated edge with a similar tag as a descendant of an earlier, deleted edge. */
  Vector<Map<int, Vector<int>>> next_ids;
  for (const auto *version : path) {
    Map<int, Vector<int>> next;
    for (const auto &[from, to] : version->links[domain]) {
      next.lookup_or_add_default(from).append_non_duplicates(to);
    }
    next_ids.append(std::move(next));
  }
  Array<double> sums(target.size(), 0.0);
  Array<int> value_counts(target.size(), 0);
  for (int i = 0; i < source.size(); i++) {
    Vector<int> current{source.id(i)};
    bool ambiguous = false;
    for (const int step : path.index_range()) {
      Vector<int> next;
      for (const int id : current) {
        if (path[step]->ambiguous[domain].contains(id)) {
          ambiguous = true;
        }
        if (const auto *children = next_ids[step].lookup_ptr(id)) {
          for (const int child : *children) {
            next.append_non_duplicates(child);
          }
        }
      }
      current = std::move(next);
    }
    if (ambiguous) {
      result.ambiguous += selected[i];
      continue;
    }
    Vector<int> indices;
    for (const int id : current) {
      if (const int *index = target_indices.lookup_ptr(id)) {
        indices.append_non_duplicates(*index);
      }
    }
    result.lost += selected[i] && indices.is_empty();
    for (const int index : indices) {
      data->selection[index] = data->selection[index] || selected[i];
      data->split[index] = data->split[index] || indices.size() > 1;
      data->count[index]++;
      if (selected[i]) {
        sums[index] += values[i];
        value_counts[index]++;
      }
    }
  }
  for (const int i : data->selection.index_range()) {
    data->valid[i] = data->count[i] > 0;
    if (value_counts[i] > 0) {
      const float mean = float(sums[i] / value_counts[i]);
      data->valid[i] &= std::isfinite(mean);
      if (data->valid[i]) {
        data->value[i] = mean;
      }
    }
    result.count += data->selection[i];
  }
  return result;
}

Vector<int> boolean_new_edges(const Curve &source, const Curve &result, const int step_id)
{
  const auto version = derived_version(source, result, {});
  const auto topology = sheet_query::topology(result, float4x4::identity(), false, false);
  Set<int> old_edges, old_faces;
  for (const auto &[from, to] : version->links[0]) {
    old_edges.add(to);
  }
  for (const auto &[from, to] : version->links[1]) {
    old_faces.add(to);
  }
  Map<int, int> groups;
  for (const auto &face : topology.faces) {
    if (old_faces.contains(face.id)) {
      groups.add(face.id, -1);
      continue;
    }
    for (const CurveSheetTag &tag : result.sheet_tags) {
      if (tag.elem_id == face.id && tag.source_kind == CU_SHEET_SRC_TOOL && tag.step_id == step_id)
      {
        groups.add_overwrite(face.id, tag.source_key / 4096);
        break;
      }
    }
  }
  Vector<int> ids;
  for (const auto &edge : topology.edges) {
    const int a = groups.lookup_default(edge.face_a, -2);
    const int b = groups.lookup_default(edge.face_b, -2);
    if (!old_edges.contains(edge.id) && edge.face_a && edge.face_b && a != -2 && b != -2 && a != b)
    {
      ids.append(edge.id);
    }
  }
  return ids;
}

GeometrySet extracted_edge_curves(const QueryFieldContext &context,
                                  const float4x4 &to_tree,
                                  const Span<int> ids,
                                  std::string &r_error)
{
  if (ids.is_empty()) {
    return {};
  }
  Curve legacy{};
  Vector<int> sampled, kinds;
  for (const int id : ids) {
    int kind;
    bool approximation;
    Nurb *nu = sheet_query::edge_curve(context.body, id, kind, approximation);
    if (!nu) {
      BKE_nurbList_free(&legacy.nurb);
      r_error = "A Boolean edge has no extractable curve";
      return {};
    }
    BLI_addtail(&legacy.nurb, nu);
    sampled.append(approximation);
    kinds.append(kind);
  }
  Curves *curves = bke::curve_legacy_to_curves(legacy, legacy.nurb);
  BKE_nurbList_free(&legacy.nurb);
  if (!curves) {
    r_error = "Could not construct Boolean edge curves";
    return {};
  }
  auto &geometry = curves->geometry.wrap();
  geometry.transform(to_tree);
  auto attributes = geometry.attributes_for_write();
  auto source_ids = attributes.lookup_or_add_for_write_only_span<int>("sheet_source_id",
                                                                      bke::AttrDomain::Curve);
  source_ids.span.copy_from(ids);
  source_ids.finish();
  auto sampled_attribute = attributes.lookup_or_add_for_write_only_span<int>(
      "sheet_sampled", bke::AttrDomain::Curve);
  sampled_attribute.span.copy_from(sampled);
  sampled_attribute.finish();
  auto kind_attribute = attributes.lookup_or_add_for_write_only_span<int>("sheet_extraction_kind",
                                                                          bke::AttrDomain::Curve);
  kind_attribute.span.copy_from(kinds);
  kind_attribute.finish();
  CacheKey signature;
  signature.add_body(context.body);
  for (int lane = 0; lane < 4; lane++) {
    const uint64_t word = lane < 2 ? signature.a : signature.b;
    const uint32_t bits = uint32_t(word >> ((lane % 2) * 32));
    int signed_bits;
    memcpy(&signed_bits, &bits, sizeof(bits));
    Array<int> hashes(ids.size(), signed_bits);
    auto writer = attributes.lookup_or_add_for_write_only_span<int>(
        "sheet_source_version_" + std::to_string(lane), bke::AttrDomain::Curve);
    writer.span.copy_from(hashes);
    writer.finish();
  }
  Map<int, int> indices;
  for (const int i : IndexRange(context.size())) {
    indices.add(context.id(i), i);
  }
  fn::FieldEvaluator source_evaluator(context, context.size());
  for (int query = 0; query < 10; query++) {
    source_evaluator.add(source_query_field(query));
  }
  source_evaluator.evaluate();
  static const char *attribute_names[] = {"sheet_source_step",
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
    const VArray<int> input = source_evaluator.get_evaluated<int>(query);
    Array<int> values(ids.size(), 0);
    for (const int i : ids.index_range()) {
      if (const int *index = indices.lookup_ptr(ids[i])) {
        values[i] = input[*index];
      }
    }
    auto writer = attributes.lookup_or_add_for_write_only_span<int>(attribute_names[query],
                                                                    bke::AttrDomain::Curve);
    writer.span.copy_from(values);
    writer.finish();
  }
  Array<int> body_indices(ids.size(), context.body_index);
  auto body_writer = attributes.lookup_or_add_for_write_only_span<int>("sheet_source_body",
                                                                       bke::AttrDomain::Curve);
  body_writer.span.copy_from(body_indices);
  body_writer.finish();
  return GeometrySet::from_curves(curves);
}

}  // namespace blender::nodes::sheet_node
