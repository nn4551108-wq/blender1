/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BKE_geometry_fields.hh"
#include "DNA_curve_types.h"
#include "FN_field.hh"

#include "GEO_sheet_query.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::sheet_node {

enum class QueryDomain { Edge, Face, Vertex };
enum class EdgeQuery {
  Length,
  Boundary,
  Seam,
  Valid,
  Sampled,
  ID,
  VertexA,
  VertexB,
  FaceA,
  FaceB
};
enum class FaceQuery { Area, Largest, Valid, Sampled, ID, EdgeCount };
enum class VertexQuery { ID, EdgeCount, FaceCount };

/** Native field evaluation on a single current body. Generic Index, Compare, Math and Boolean
 * Math work without a second expression runtime. Sheet domain adaptation and captures use this
 * context; a mesh face field is not a Sheet face field. */
class QueryFieldContext final : public fn::FieldContext {
 public:
  const QueryDomain domain;
  const Curve &body;
  const float4x4 to_world;
  const bke::SheetBodyVersionPtr version;
  const int body_index;
  const bke::SheetComponent *component;
  const sheet_query::Topology topology;
  Vector<Vector<int>> edge_to_face;
  Vector<Vector<int>> edge_to_vertex;
  Vector<Vector<int>> face_to_edge;
  Vector<Vector<int>> face_to_vertex;
  Vector<Vector<int>> vertex_to_edge;
  Vector<Vector<int>> vertex_to_face;

  QueryFieldContext(const Curve &body,
                    const float4x4 &to_world,
                    QueryDomain domain,
                    bke::SheetBodyVersionPtr version = {},
                    int body_index = 0,
                    const bke::SheetComponent *component = nullptr);
  fn::FieldInputValues get_values_for_input(const fn::FieldInput &input,
                                           const IndexMask &mask,
                                           ResourceScope &scope) const override;
  int64_t size() const;
  int id(int64_t index) const;
  /** Indices on source incident to an element of this domain, unique and in domain order. */
  Vector<int> neighbors(QueryDomain source, int64_t index) const;
};

fn::GField edge_query_field(EdgeQuery query);
fn::GField native_logical_field(fn::GField field, QueryDomain domain, const float4x4 &world);
fn::GField face_query_field(FaceQuery query);
fn::GField vertex_query_field(VertexQuery query);
fn::GField vertex_position_field();
fn::GField source_query_field(int query);
fn::GField adapt_field(fn::GField field, QueryDomain source, bool all);
struct CapturedFields {
  fn::Field<bool> selection;
  fn::Field<float> value;
  fn::Field<bool> valid;
};
CapturedFields capture_fields(const QueryFieldContext &context,
                              const fn::Field<bool> &selection,
                              const fn::Field<float> &value);
CapturedFields capture_ids(const QueryFieldContext &context, Span<int> ids);
CapturedFields merge_captures(Span<CapturedFields> fields);

struct RemappedFields {
  CapturedFields fields;
  fn::Field<int> match_count;
  fn::Field<bool> split;
  int count = 0;
  int lost = 0;
  int ambiguous = 0;
  bool compatible = false;
};
RemappedFields remap_fields(const QueryFieldContext &source,
                            const QueryFieldContext &target,
                            const fn::Field<bool> &selection,
                            const fn::Field<float> &value);
GeometrySet extracted_edge_curves(const QueryFieldContext &context,
                                  const float4x4 &to_tree,
                                  Span<int> ids,
                                  std::string &r_error);
Vector<int> boolean_new_edges(const Curve &source, const Curve &result, int step_id);

/** Evaluate on the consumer's input version, in world Blender units, matching local operation
 * parameters. The result IDs never leave this execution or become a cross-body reference. */
bool field_selection(GeoNodeExecParams &params,
                     const GeometrySet &geometry,
                     const fn::Field<bool> &field,
                     QueryDomain domain,
                     Vector<int> &r_ids);

bool selection_is_linked(const bNode &node, UString name = "Selection"_ustr);
void declare_selection(NodeDeclarationBuilder &b, UString name = "Selection"_ustr);
/** Read fields or legacy storage. False reports an unsupported selection without changing input.
 */
bool local_selection(GeoNodeExecParams &params,
                     const GeometrySet &geometry,
                     QueryDomain domain,
                     Vector<CurveHistRef> &r_refs,
                     Vector<int> &r_ids,
                     bool single = false);
void selection_key(const bNode &node, Span<int> ids, struct CacheKey &key);

/** One consumer's selection for each body. IDs and captured fields never cross bodies. */
struct BodySelection {
  Vector<CurveHistRef> refs;
  Vector<int> ids;
  std::string error;
  bool skip = false;
};
Vector<BodySelection> local_selections(GeoNodeExecParams &params,
                                       const GeometrySet &geometry,
                                       QueryDomain domain,
                                       bool single = false,
                                       UString name = "Selection"_ustr);
fn::GField body_index_field();

}  // namespace blender::nodes::sheet_node
