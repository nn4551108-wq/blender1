/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_sheet_fields.hh"

#include <cmath>
#include <tuple>

#include "BLI_map.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::sheet_node {

QueryFieldContext::QueryFieldContext(const Curve &body,
                                     const float4x4 &to_world,
                                     const QueryDomain domain,
                                     bke::SheetBodyVersionPtr version,
                                     const int body_index,
                                     const bke::SheetComponent *component)
    : domain(domain),
      body(body),
      to_world(to_world),
      version(std::move(version)),
      body_index(body_index),
      component(component),
      topology(sheet_query::topology(
          body, to_world, domain == QueryDomain::Edge, domain == QueryDomain::Face))
{
  edge_to_face.reinitialize(topology.edges.size());
  edge_to_vertex.reinitialize(topology.edges.size());
  face_to_edge.reinitialize(topology.faces.size());
  face_to_vertex.reinitialize(topology.faces.size());
  vertex_to_edge.reinitialize(topology.vertices.size());
  vertex_to_face.reinitialize(topology.vertices.size());

  Map<int, int> edge_index, face_index, vertex_index;
  for (const int i : topology.edges.index_range()) {
    edge_index.add(topology.edges[i].id, i);
  }
  for (const int i : topology.faces.index_range()) {
    face_index.add(topology.faces[i].id, i);
  }
  for (const int i : topology.vertices.index_range()) {
    vertex_index.add(topology.vertices[i].id, i);
  }
  auto append_if_found = [](const Map<int, int> &map, const int id, Vector<int> &items) {
    if (id == 0) {
      return -1;
    }
    const int *index = map.lookup_ptr(id);
    if (index) {
      items.append(*index);
      return *index;
    }
    return -1;
  };
  for (const int i : topology.edges.index_range()) {
    const sheet_query::Edge &edge = topology.edges[i];
    const int face_a = append_if_found(face_index, edge.face_a, edge_to_face[i]);
    const int face_b = edge.face_a == edge.face_b ?
                           -1 :
                           append_if_found(face_index, edge.face_b, edge_to_face[i]);
    append_if_found(vertex_index, edge.vertex_a, edge_to_vertex[i]);
    if (edge.vertex_a != edge.vertex_b) {
      append_if_found(vertex_index, edge.vertex_b, edge_to_vertex[i]);
    }
    if (face_a >= 0) {
      face_to_edge[face_a].append(i);
      for (const int vertex : edge_to_vertex[i]) {
        face_to_vertex[face_a].append_non_duplicates(vertex);
      }
    }
    if (face_b >= 0) {
      face_to_edge[face_b].append(i);
      for (const int vertex : edge_to_vertex[i]) {
        face_to_vertex[face_b].append_non_duplicates(vertex);
      }
    }
    for (const int vertex : edge_to_vertex[i]) {
      vertex_to_edge[vertex].append(i);
      if (face_a >= 0) {
        vertex_to_face[vertex].append_non_duplicates(face_a);
      }
      if (face_b >= 0) {
        vertex_to_face[vertex].append_non_duplicates(face_b);
      }
    }
  }
}

int64_t QueryFieldContext::size() const
{
  switch (domain) {
    case QueryDomain::Edge:
      return topology.edges.size();
    case QueryDomain::Face:
      return topology.faces.size();
    case QueryDomain::Vertex:
      return topology.vertices.size();
  }
  return 0;
}

static bke::AttrDomain native_domain(const QueryDomain domain)
{
  return domain == QueryDomain::Edge ? bke::AttrDomain::SheetEdge :
         domain == QueryDomain::Face ? bke::AttrDomain::SheetFace :
                                       bke::AttrDomain::SheetVertex;
}
fn::FieldInputValues QueryFieldContext::get_values_for_input(const fn::FieldInput &input,
                                                              const IndexMask &mask,
                                                              ResourceScope &scope) const
{
  if (component) {
    if (const auto *field = dynamic_cast<const bke::GeometryFieldInput *>(&input)) {
      if (field->preferred_domain(*component) == bke::AttrDomain::SheetBody) {
        const bke::GeometryFieldContext context(*component, bke::AttrDomain::SheetBody);
        const fn::FieldInputValues packed = field->get_values_for_context(
            context, IndexMask(IndexRange(body_index, 1)));
        const GVArray *values = std::get_if<GVArray>(&packed);
        if (values && *values) {
          GArray<> value(values->type(), 1), result(values->type(), size());
          values->get(body_index, value[0]);
          values->type().fill_assign_n(value[0], result.data(), size());
          return GVArray::from_garray(std::move(result));
        }
      }
      const auto d = native_domain(domain);
      const auto range = component->domain_range(d, body_index);
      const bke::GeometryFieldContext context(*component, d);
      const fn::FieldInputValues packed = field->get_values_for_context(
          context, IndexMask(component->domain_size(d)));
      const GVArray *values = std::get_if<GVArray>(&packed);
      if (values && *values) {
        GArray<> result(values->type(), size());
        for (const int i : IndexRange(size())) {
          values->get(range.start() + i, result[i]);
        }
        return GVArray::from_garray(std::move(result));
      }
    }
  }
  return fn::FieldContext::get_values_for_input(input, mask, scope);
}

class NativeLogicalInput final : public bke::GeometryFieldInput {
  fn::GField field_;
  QueryDomain domain_;
  float4x4 world_;

 public:
  NativeLogicalInput(fn::GField field, QueryDomain domain, const float4x4 &world)
      : bke::GeometryFieldInput(field.cpp_type(), "Sheet logical field"),
        field_(std::move(field)),
        domain_(domain),
        world_(world)
  {
  }
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const override
  {
    const fn::FieldContext &context = params.context;
    const IndexMask &mask = params.mask;
    if (const auto *local = dynamic_cast<const QueryFieldContext *>(&context)) {
      fn::FieldEvaluator evaluator(*local, &mask);
      evaluator.add(field_);
      evaluator.evaluate();
      const GVArray values = evaluator.get_evaluated(0);
      GArray<> result(field_.cpp_type(), values.size());
      values.materialize(result.data());
      return GVArray::from_garray(std::move(result));
    }
    const auto *native = dynamic_cast<const bke::GeometryFieldContext *>(&context);
    const auto *sheet = native ? native->sheet() : nullptr;
    if (!sheet || native->domain() != native_domain(domain_)) {
      return {};
    }
    GArray<> result(field_.cpp_type(), sheet->domain_size(native->domain()));
    for (const int body : IndexRange(sheet->bodies_num())) {
      const QueryFieldContext local(*sheet->get(body),
                                    world_ * sheet->transform(body),
                                    domain_,
                                    sheet->version(body),
                                    body,
                                    sheet);
      fn::FieldEvaluator evaluator(local, local.size());
      evaluator.add(field_);
      evaluator.evaluate();
      evaluator.get_evaluated(0).materialize(
          result.as_mutable_span().slice(sheet->domain_range(native->domain(), body)).data());
    }
    return GVArray::from_garray(std::move(result));
  }
  void foreach_recursive_field(FunctionRef<void(const fn::GField &)> fn) const override
  {
    fn(field_);
  }
  fn::FieldInputValues get_values_for_context(const bke::GeometryFieldContext &context,
                                             const IndexMask &mask) const override
  {
    ResourceScope scope;
    return this->get_values_for_context({context, mask, scope});
  }
  std::optional<bke::AttrDomain> preferred_domain(
      const GeometryComponent &component) const override
  {
    return component.type() == GeometryComponent::Type::Sheet ?
               std::optional(native_domain(domain_)) :
               std::nullopt;
  }
  void hash_unique(UniqueHashBytes &hash, fn::FieldHashDeep &cache) const override
  {
    hash.add(cache.ensure(field_));
    hash.add(&domain_);
    hash.add(&world_);
  }
};
fn::GField native_logical_field(fn::GField field, QueryDomain domain, const float4x4 &world)
{
  return fn::GField::from_input<NativeLogicalInput>(std::move(field), domain, world);
}

int QueryFieldContext::id(const int64_t index) const
{
  switch (domain) {
    case QueryDomain::Edge:
      return topology.edges[index].id;
    case QueryDomain::Face:
      return topology.faces[index].id;
    case QueryDomain::Vertex:
      return topology.vertices[index].id;
  }
  return 0;
}

Vector<int> QueryFieldContext::neighbors(const QueryDomain source, const int64_t index) const
{
  if (index < 0 || index >= this->size()) {
    return {};
  }
  if (source == domain) {
    return {int(index)};
  }
  if (domain == QueryDomain::Edge) {
    return source == QueryDomain::Face ? edge_to_face[index] : edge_to_vertex[index];
  }
  if (domain == QueryDomain::Face) {
    return source == QueryDomain::Edge ? face_to_edge[index] : face_to_vertex[index];
  }
  return source == QueryDomain::Edge ? vertex_to_edge[index] : vertex_to_face[index];
}

template<typename T> class EdgeFieldInput final : public fn::FieldInput {
  EdgeQuery query_;

 public:
  EdgeFieldInput(const EdgeQuery query)
      : fn::FieldInput(CPPType::get<T>(), "Sheet Edge"), query_(query)
  {
  }

  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (sheet == nullptr || sheet->domain != QueryDomain::Edge) {
      return {};
    }
    const Span<sheet_query::Edge> edges = sheet->topology.edges;
    const EdgeQuery query = query_;
    return VArray<T>::from_func(edges.size(), [edges, query](const int64_t i) -> T {
      const sheet_query::Edge &edge = edges[i];
      switch (query) {
        case EdgeQuery::Length:
          return T(edge.length.valid && std::isfinite(float(edge.length.value)) ?
                       edge.length.value :
                       0.0);
        case EdgeQuery::Boundary:
          return T(edge.boundary);
        case EdgeQuery::Seam:
          return T(edge.seam);
        case EdgeQuery::Valid:
          return T(edge.length.valid && std::isfinite(float(edge.length.value)));
        case EdgeQuery::Sampled:
          return T(edge.length.sampled);
        case EdgeQuery::ID:
          return T(edge.id);
        case EdgeQuery::VertexA:
          return T(edge.vertex_a);
        case EdgeQuery::VertexB:
          return T(edge.vertex_b);
        case EdgeQuery::FaceA:
          return T(edge.face_a);
        case EdgeQuery::FaceB:
          return T(edge.face_b);
      }
      return T();
    });
  }

  void hash_unique(UniqueHashBytes &hash, fn::FieldHashDeep & /*deep_hash_cache*/) const final
  {
    hash.add(&query_);
  }
};

template<typename T> class FaceFieldInput final : public fn::FieldInput {
  FaceQuery query_;

 public:
  FaceFieldInput(const FaceQuery query)
      : fn::FieldInput(CPPType::get<T>(), "Sheet Face"), query_(query)
  {
  }

  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (sheet == nullptr || sheet->domain != QueryDomain::Face) {
      return {};
    }
    const Span<sheet_query::Face> faces = sheet->topology.faces;
    int largest = -1;
    if (query_ == FaceQuery::Largest) {
      /* A missing measurement could be the largest. Do not silently choose from a partial set. */
      for (const int i : faces.index_range()) {
        if (!faces[i].area.valid || !std::isfinite(float(faces[i].area.value))) {
          largest = -1;
          break;
        }
        if (largest < 0) {
          largest = i;
          continue;
        }
        const double tolerance = 1.0e-10 *
                                 std::max(faces[i].area.value, faces[largest].area.value);
        const double delta = faces[i].area.value - faces[largest].area.value;
        if (delta > tolerance || (std::abs(delta) <= tolerance && faces[i].id < faces[largest].id))
        {
          largest = i;
        }
      }
    }
    const FaceQuery query = query_;
    if (query == FaceQuery::EdgeCount) {
      Array<T> values(faces.size());
      for (const int i : faces.index_range()) {
        values[i] = T(sheet->neighbors(QueryDomain::Edge, i).size());
      }
      return VArray<T>::from_container(std::move(values));
    }
    return VArray<T>::from_func(faces.size(), [faces, query, largest](const int64_t i) -> T {
      const sheet_query::Face &face = faces[i];
      switch (query) {
        case FaceQuery::Area:
          return T(face.area.valid && std::isfinite(float(face.area.value)) ? face.area.value :
                                                                              0.0);
        case FaceQuery::Largest:
          return T(i == largest);
        case FaceQuery::Valid:
          return T(face.area.valid && std::isfinite(float(face.area.value)));
        case FaceQuery::Sampled:
          return T(face.area.sampled);
        case FaceQuery::ID:
          return T(face.id);
        case FaceQuery::EdgeCount:
          break;
      }
      return T();
    });
  }

  void hash_unique(UniqueHashBytes &hash, fn::FieldHashDeep & /*deep_hash_cache*/) const final
  {
    hash.add(&query_);
  }
};

fn::GField edge_query_field(const EdgeQuery query)
{
  if (query == EdgeQuery::Length) {
    return fn::Field<float>::from_input<EdgeFieldInput<float>>(query);
  }
  if (ELEM(query,
           EdgeQuery::ID,
           EdgeQuery::VertexA,
           EdgeQuery::VertexB,
           EdgeQuery::FaceA,
           EdgeQuery::FaceB))
  {
    return fn::Field<int>::from_input<EdgeFieldInput<int>>(query);
  }
  return fn::Field<bool>::from_input<EdgeFieldInput<bool>>(query);
}

fn::GField face_query_field(const FaceQuery query)
{
  if (query == FaceQuery::Area) {
    return fn::Field<float>::from_input<FaceFieldInput<float>>(query);
  }
  if (ELEM(query, FaceQuery::ID, FaceQuery::EdgeCount)) {
    return fn::Field<int>::from_input<FaceFieldInput<int>>(query);
  }
  return fn::Field<bool>::from_input<FaceFieldInput<bool>>(query);
}

bool selection_is_linked(const bNode &node, const UString name)
{
  const bNodeSocket *socket = node.input_by_identifier(name);
  return socket != nullptr && socket->is_logically_linked();
}

bool field_selection(GeoNodeExecParams &params,
                     const GeometrySet &geometry,
                     const fn::Field<bool> &field,
                     const QueryDomain domain,
                     Vector<int> &r_ids)
{
  r_ids.clear();
  const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
  if (sheet == nullptr || sheet->is_empty()) {
    return true;
  }
  if (const char *why = single_body_refusal(*sheet)) {
    params.error_message_add(NodeWarningType::Error, why);
    return false;
  }
  const QueryFieldContext context(
      *sheet->get(), tree_to_world(params) * sheet->transform(), domain, sheet->version());
  fn::FieldEvaluator evaluator(context, context.size());
  evaluator.set_selection(field);
  evaluator.evaluate();
  evaluator.get_evaluated_selection_as_mask().foreach_index(
      [&](const int64_t i) { r_ids.append(context.id(i)); });
  return true;
}

void declare_selection(NodeDeclarationBuilder &b, const UString name)
{
  b.add_input<decl::Bool>(name)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field()
      .description("Connected: evaluate on this input body. Unconnected: use stored tags or IDs");
}

bool local_selection(GeoNodeExecParams &params,
                     const GeometrySet &geometry,
                     const QueryDomain domain,
                     Vector<CurveHistRef> &r_refs,
                     Vector<int> &r_ids,
                     const bool single)
{
  const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);
  if (!selection_is_linked(params.node())) {
    r_refs = node_refs(params.node());
    r_ids = node_ids(params.node());
    return true;
  }
  r_refs.clear();
  if (!field_selection(params, geometry, selection, domain, r_ids)) {
    return false;
  }
  if (single && (r_ids.size() > 1 || r_refs.size() > 1)) {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("This operation needs exactly one selected element"));
    return false;
  }
  return true;
}

void selection_key(const bNode &node, const Span<int> ids, CacheKey &key)
{
  key.add(selection_is_linked(node));
  key.add(ids.size());
  for (const int id : ids) {
    key.add(id);
  }
}

class VertexFieldInput final : public fn::FieldInput {
  VertexQuery query_;

 public:
  VertexFieldInput(VertexQuery query)
      : fn::FieldInput(CPPType::get<int>(), "Sheet Vertex"), query_(query)
  {
  }
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet || sheet->domain != QueryDomain::Vertex)
      return {};
    Array<int> result(sheet->size());
    for (const int i : result.index_range()) {
      result[i] = query_ == VertexQuery::ID ?
                      sheet->id(i) :
                      int(sheet
                              ->neighbors(query_ == VertexQuery::EdgeCount ? QueryDomain::Edge :
                                                                             QueryDomain::Face,
                                          i)
                              .size());
    }
    return VArray<int>::from_container(std::move(result));
  }
};

fn::GField vertex_query_field(const VertexQuery query)
{
  return fn::Field<int>::from_input<VertexFieldInput>(query);
}

class VertexPositionInput final : public fn::FieldInput {
 public:
  VertexPositionInput() : fn::FieldInput(CPPType::get<float3>(), "Sheet Vertex Position") {}
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet || sheet->domain != QueryDomain::Vertex)
      return {};
    const Span<sheet_query::Vertex> vertices = sheet->topology.vertices;
    return VArray<float3>::from_func(
        vertices.size(), [vertices](int64_t i) { return float3(vertices[i].position); });
  }
};

fn::GField vertex_position_field()
{
  return fn::Field<float3>::from_input<VertexPositionInput>();
}

class SourceFieldInput final : public fn::FieldInput {
  int query_;

 public:
  SourceFieldInput(int query) : fn::FieldInput(CPPType::get<int>(), "Sheet Source"), query_(query)
  {
  }
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet)
      return {};
    Array<int> values(sheet->size(), 0);
    for (const int i : values.index_range()) {
      const int id = sheet->id(i);
      const int partner = sheet->domain == QueryDomain::Edge ?
                              sheet->topology.edges[i].partner_id :
                              0;
      const CurveSheetTag *first = nullptr;
      int count = 0;
      for (const CurveSheetTag &tag : sheet->body.sheet_tags) {
        if (tag.elem_id == id || (partner != 0 && tag.elem_id == partner)) {
          count++;
          if (!first ||
              std::tie(tag.step_id, tag.source_kind, tag.source_key, tag.role) <
                  std::tie(first->step_id, first->source_kind, first->source_key, first->role))
            first = &tag;
        }
      }
      if (query_ == 3) {
        values[i] = count;
      }
      else if (!first) {
        values[i] = 0;
      }
      else if (query_ == 0) {
        values[i] = first->step_id;
      }
      else if (query_ == 1) {
        values[i] = first->source_kind;
      }
      else if (query_ == 2) {
        values[i] = first->source_key;
      }
      else if (query_ == 4) {
        values[i] = first->role;
      }
      else if (query_ == 5) {
        values[i] = first->sub_depth;
      }
      else if (query_ >= 6 && query_ < 10) {
        values[i] = first->sub_path[query_ - 6];
      }
    }
    return VArray<int>::from_container(std::move(values));
  }
};

fn::GField source_query_field(const int query)
{
  return fn::Field<int>::from_input<SourceFieldInput>(query);
}

template<typename T> class AdaptFieldInput final : public fn::FieldInput {
  fn::Field<T> field_;
  QueryDomain source_;
  bool all_;

 public:
  AdaptFieldInput(fn::Field<T> field, QueryDomain source, bool all)
      : fn::FieldInput(CPPType::get<T>(), "Sheet Evaluate on Domain"),
        field_(std::move(field)),
        source_(source),
        all_(all)
  {
  }
  void foreach_recursive_field(FunctionRef<void(const fn::GField &)> fn) const final
  {
    fn(field_);
  }
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet)
      return {};
    QueryFieldContext source(sheet->body,
                             sheet->to_world,
                             source_,
                             sheet->version,
                             sheet->body_index,
                             sheet->component);
    fn::FieldEvaluator evaluator(source, source.size());
    evaluator.add(field_);
    evaluator.evaluate();
    const VArray<T> values = evaluator.get_evaluated<T>(0);
    Array<T> result(sheet->size(), T());
    for (const int i : result.index_range()) {
      const Vector<int> neighbors = sheet->neighbors(source_, i);
      if constexpr (std::is_same_v<T, bool>) {
        bool v = all_ && !neighbors.is_empty();
        for (const int n : neighbors)
          v = all_ ? v && values[n] : v || values[n];
        result[i] = v;
      }
      else {
        double sum = 0;
        for (const int n : neighbors)
          sum += values[n];
        result[i] = neighbors.is_empty() ? 0.0f : float(sum / neighbors.size());
      }
    }
    return VArray<T>::from_container(std::move(result));
  }
};

fn::GField adapt_field(fn::GField field, const QueryDomain source, const bool all)
{
  if (field.cpp_type().is<bool>())
    return fn::Field<bool>::from_input<AdaptFieldInput<bool>>(field.typed<bool>(), source, all);
  return fn::Field<float>::from_input<AdaptFieldInput<float>>(field.typed<float>(), source, all);
}

struct CaptureData {
  bke::SheetBodyVersionPtr version;
  int body_index = 0;
  uint64_t owner = 0, occurrence = 0;
  QueryDomain domain;
  Array<bool> selection;
  Array<float> value;
};

template<typename T> class CaptureFieldInput final : public fn::FieldInput {
  std::shared_ptr<const CaptureData> data_;
  bool validity_;

 public:
  CaptureFieldInput(std::shared_ptr<const CaptureData> data, bool validity)
      : fn::FieldInput(CPPType::get<T>(), "Captured Sheet Field"),
        data_(std::move(data)),
        validity_(validity)
  {
  }
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet)
      return {};
    const bool same_item = data_->occurrence && sheet->component ?
                               sheet->component->identity(sheet->body_index).owner ==
                                       data_->owner &&
                                   sheet->component->identity(sheet->body_index).occurrence ==
                                       data_->occurrence :
                               sheet->body_index == data_->body_index;
    const bool valid = bke::sheet_versions_equal(sheet->version, data_->version) && same_item &&
                       sheet->domain == data_->domain && sheet->size() == data_->selection.size();
    if (validity_)
      return VArray<T>::from_single(T(valid), sheet->size());
    if (!valid)
      return VArray<T>::from_single(T(), sheet->size());
    const auto data = data_;
    return VArray<T>::from_func(sheet->size(), [data](int64_t i) -> T {
      if constexpr (std::is_same_v<T, bool>)
        return data->selection[i];
      else
        return data->value[i];
    });
  }
};

CapturedFields capture_fields(const QueryFieldContext &context,
                              const fn::Field<bool> &selection,
                              const fn::Field<float> &value)
{
  auto data = std::make_shared<CaptureData>();
  data->version = context.version;
  data->body_index = context.body_index;
  if (context.component) {
    data->owner = context.component->identity(context.body_index).owner;
    data->occurrence = context.component->identity(context.body_index).occurrence;
  }
  data->domain = context.domain;
  data->selection.reinitialize(context.size());
  data->value.reinitialize(context.size());
  fn::FieldEvaluator evaluator(context, context.size());
  evaluator.add_with_destination(selection, data->selection.as_mutable_span());
  evaluator.add_with_destination(value, data->value.as_mutable_span());
  evaluator.evaluate();
  return {fn::Field<bool>::from_input<CaptureFieldInput<bool>>(data, false),
          fn::Field<float>::from_input<CaptureFieldInput<float>>(data, false),
          fn::Field<bool>::from_input<CaptureFieldInput<bool>>(data, true)};
}

Vector<BodySelection> local_selections(GeoNodeExecParams &params,
                                       const GeometrySet &geometry,
                                       const QueryDomain domain,
                                       const bool single,
                                       const UString name)
{
  const Field<bool> field = params.extract_input<Field<bool>>(name);
  const bool linked = selection_is_linked(params.node(), name);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  Vector<BodySelection> selections(sheet ? sheet->bodies_num() : 0);
  for (const int i : selections.index_range()) {
    BodySelection &selection = selections[i];
    if (linked) {
      const QueryFieldContext context(*sheet->get(i),
                                      tree_to_world(params) * sheet->transform(i),
                                      domain,
                                      sheet->version(i),
                                      i,
                                      sheet);
      fn::FieldEvaluator evaluator(context, context.size());
      evaluator.set_selection(field);
      evaluator.evaluate();
      evaluator.get_evaluated_selection_as_mask().foreach_index(
          [&](const int64_t index) { selection.ids.append(context.id(index)); });
    }
    else {
      const NodeGeometrySheet *storage = node_storage(params.node());
      if (storage && storage->selection_body != 0 && storage->selection_body != i + 1) {
        selection.skip = true;
        continue;
      }
      selection.refs = node_refs(params.node());
      selection.ids = node_ids(params.node());
    }
    const int count = selection.refs.is_empty() ? int(selection.ids.size()) :
                                                  int(selection.refs.size());
    selection.skip = count == 0;
    if (single && count > 1) {
      selection.error = "This operation needs exactly one selected element per body";
    }
  }
  return selections;
}

class BodyIndexFieldInput final : public fn::FieldInput {
 public:
  BodyIndexFieldInput() : fn::FieldInput(CPPType::get<int>(), "Sheet Body Index") {}

  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const IndexMask &mask = params.mask;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    return VArray<int>::from_single(sheet ? sheet->body_index : -1, mask.min_array_size());
  }
  void hash_unique(UniqueHashBytes &hash, fn::FieldHashDeep & /*cache*/) const final
  {
    const int type = 0x53484249;
    hash.add(&type);
  }
};

template<typename T> class MergedCaptureInput final : public fn::FieldInput {
  Vector<fn::Field<T>> fields_;

 public:
  MergedCaptureInput(Vector<fn::Field<T>> fields)
      : fn::FieldInput(CPPType::get<T>(), "Sheet Item Captures"), fields_(std::move(fields))
  {
  }
  void foreach_recursive_field(FunctionRef<void(const fn::GField &)> fn) const final
  {
    for (const auto &field : fields_) {
      fn(field);
    }
  }
  fn::FieldInputValues get_values_for_context(
      const fn::FieldInput::GetValuesParams &params) const final
  {
    const fn::FieldContext &context = params.context;
    const IndexMask &mask = params.mask;
    const auto *sheet = dynamic_cast<const QueryFieldContext *>(&context);
    if (!sheet) {
      return {};
    }
    Array<T> result(sheet->size(), T());
    fn::FieldEvaluator evaluator(context, &mask);
    for (const auto &field : fields_) {
      evaluator.add(field);
    }
    evaluator.evaluate();
    for (const int f : fields_.index_range()) {
      const VArray<T> values = evaluator.get_evaluated<T>(f);
      mask.foreach_index([&](const int64_t i) {
        if constexpr (std::is_same_v<T, bool>) {
          result[i] |= values[i];
        }
        else {
          result[i] += values[i];
        }
      });
    }
    return VArray<T>::from_container(std::move(result));
  }
};

CapturedFields merge_captures(const Span<CapturedFields> fields)
{
  Vector<fn::Field<bool>> selections, validity;
  Vector<fn::Field<float>> values;
  for (const auto &field : fields) {
    selections.append(field.selection);
    validity.append(field.valid);
    values.append(field.value);
  }
  return {fn::Field<bool>::from_input<MergedCaptureInput<bool>>(std::move(selections)),
          fn::Field<float>::from_input<MergedCaptureInput<float>>(std::move(values)),
          fn::Field<bool>::from_input<MergedCaptureInput<bool>>(std::move(validity))};
}

fn::GField body_index_field()
{
  return fn::Field<int>::from_input<BodyIndexFieldInput>();
}

}  // namespace blender::nodes::sheet_node
