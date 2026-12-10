/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup nodes
 *
 * What the sheet nodes share (GN1, GN4, GN5 of memo/geometry_nodes_port_plan.md): running a
 * kernel step on a copy of the body, and what a node works on, in its storage
 * (#NodeGeometrySheet):
 * - the elements by their tags, as a history step keeps them; what a converted step carries;
 * - element ids of the body coming in, when there are no references: a tree made by hand;
 * - the sketch regions of a sketch feature, by their curves;
 * - the history step id the node stands for, for the tags of what it makes.
 */

#include "DNA_curve_types.h"
#include "DNA_modifier_types.h"
#include "DNA_node_types.h"
#include "DNA_object_types.h"

#include <type_traits>

#include "BKE_global.hh"
#include "BLI_lazy_threading.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_string_ref.hh"
#include "BLI_time.hh"

#include "BKE_compute_contexts.hh"
#include "BKE_curve_geometry_io.hh"
#include "BKE_lib_id.hh"
#include "BKE_sheet_kernel.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph_query.hh"

#include "BLT_translation.hh"

#include "GEO_sheet_solve.hh"
#include "NOD_sheet_cache.hh"
#include "node_geometry_sheet_fields.hh"
#include "node_geometry_util.hh"

namespace blender::nodes::sheet_node {

/** The curve holding the sketch: the evaluated one, else the original's (only read). */
inline const Curve *sketch_curve(const Object &ob)
{
  if (ob.data == nullptr || !ELEM(ob.type, OB_CURVES_LEGACY, OB_SURF)) {
    return nullptr;
  }
  if (BKE_sketch_id_has(static_cast<const ID *>(ob.data))) {
    return id_cast<const Curve *>(ob.data);
  }
  const Object *orig = DEG_get_original(&ob);
  if (orig != nullptr && orig->data != nullptr &&
      BKE_sketch_id_has(static_cast<const ID *>(orig->data)))
  {
    return id_cast<const Curve *>(orig->data);
  }
  return nullptr;
}

/**
 * The sketch a sheet node reads (GN9): from a sketch geometry (the Sketch node's) when it has one,
 * else from a sketch object, as the kernel reads one: the curve holding it, where it is in the
 * world, and the original object, which the tags of what is made from it name.
 */
struct SketchSource {
  const Curve *curve = nullptr;
  float4x4 to_world = float4x4::identity();
  const Object *object = nullptr;
};

/**
 * The sketch of `geometry`, else of `ob`. False when there is none: with a message when what was
 * given is not a sketch, quietly when nothing was given.
 */
inline bool sketch_source(GeoNodeExecParams &params,
                          const Object *ob,
                          const GeometrySet &geometry,
                          SketchSource &r_source)
{
  if (const bke::SketchComponent *sketch = geometry.get_component<bke::SketchComponent>()) {
    if (sketch->get() != nullptr) {
      const Object *self = params.self_object();
      r_source.curve = sketch->get();
      r_source.to_world = (self != nullptr ? self->object_to_world() : float4x4::identity()) *
                          sketch->transform();
      r_source.object = sketch->source();
      return true;
    }
  }
  if (ob == nullptr) {
    return false;
  }
  if (!DEG_object_transform_is_evaluated(*ob) || !DEG_object_geometry_is_evaluated(*ob)) {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Cannot access the sketch because it is not evaluated yet"));
    return false;
  }
  r_source.curve = sketch_curve(*ob);
  if (r_source.curve == nullptr) {
    params.error_message_add(NodeWarningType::Error, TIP_("The object is not a sketch"));
    return false;
  }
  r_source.to_world = ob->object_to_world();
  r_source.object = DEG_get_original(ob);
  return true;
}

/**
 * What a sheet step was made from, hashed (GN8): node_geometry_sheet_cache.cc. Two lanes of 64
 * bits; a step's key takes its node's kind and storage, its socket values, and the content and
 * place of its body and tools.
 */
struct CacheKey {
  uint64_t a = 0xcbf29ce484222325ULL;
  uint64_t b = 0x6a09e667f3bcc908ULL;
  /** Ownership is separate from content so identical immutable results can be shared. */
  uint32_t object_uid = 0;
  int modifier_uid = 0;
  const NodesModifierData *modifier = nullptr;
  ComputeContextHash context = {0, 0};
  int node_id = 0;
  int64_t budget = 256LL * 1024 * 1024;
  int timeout_ms = 0;
  bool measure_resources = false;
  uint64_t dependency_epoch = bke::sheet::main_ids_freed();
  Vector<uint32_t> dependencies;
  std::shared_ptr<std::atomic_bool> cancelled;

  void add_bytes(const void *data, size_t size);
  template<typename T> void add(const T &value)
  {
    static_assert(std::is_trivially_copyable_v<T>);
    this->add_bytes(&value, sizeof(T));
  }
  void add_string(const StringRef str)
  {
    this->add(str.size());
    this->add_bytes(str.data(), size_t(str.size()));
  }
  void add_matrix(const float4x4 &m)
  {
    this->add_bytes(m.base_ptr(), sizeof(float) * 16);
  }
  /** Every field of a sheet body the kernel reads. */
  void add_body(const Curve &cu);
  /** A sketch: its solver data and its curves. */
  void add_sketch(const Curve &sketch);
  void add_id(ID *id);
  void add_dependencies(const Curve &curve);
};

/** A kept result: a body for the caller to own (null: the step failed, with `error`). */
struct CacheResult {
  Curve *body = nullptr;
  float4x4 transform = float4x4::identity();
  std::string error;
};

/** False when `key` is not kept (or the cache is off: SHEET_NODE_CACHE=0). */
bool cache_lookup(const CacheKey &key, CacheResult &r_result);
/** Keep a copy of `body` (null: the step failed with `error`). */
void cache_store(const CacheKey &key,
                 const Curve *body,
                 const float4x4 &transform,
                 const std::string &error);
void cache_clear();
void record_evaluation(const CacheKey &key, double seconds, int64_t peak_bytes);

/** Times a body solve and optionally measures its actual MEM allocations. Also establishes the
 * cancellation scope used inside SSI, fillet, relief and nested sheet_op calls. */
class EvaluationScope {
 public:
  explicit EvaluationScope(const CacheKey &key);
  ~EvaluationScope();
  EvaluationScope(const EvaluationScope &) = delete;
  EvaluationScope &operator=(const EvaluationScope &) = delete;
  void finish(int64_t payload_bytes = 0);

 private:
  const CacheKey &key_;
  double started_;
  void *memory_ = nullptr;
  void *solve_ = nullptr;
};

/** A successful edit's parent and conservative tag/path correspondences, including cache hits. */
bke::SheetBodyVersionPtr derived_version(const Curve &source,
                                         const Curve &result,
                                         bke::SheetBodyVersionPtr parent);

/** Give a node type the storage (#NodeGeometrySheet) and its init, copy, free and file I/O. */
void node_type_sheet_storage(bke::bNodeType &ntype);

/** The storage; null only for a node that never got one. */
inline const NodeGeometrySheet *node_storage(const bNode &node)
{
  return static_cast<const NodeGeometrySheet *>(node.storage);
}

inline Vector<CurveHistRef> node_refs(const bNode &node)
{
  Vector<CurveHistRef> refs;
  if (const NodeGeometrySheet *storage = node_storage(node)) {
    for (const CurveHistRef &ref : listbase_typed<const CurveHistRef>(storage->refs)) {
      refs.append(ref);
    }
  }
  return refs;
}

/** The element ids a tree made by hand names, when there are no references. */
inline Vector<int> node_ids(const bNode &node)
{
  const NodeGeometrySheet *storage = node_storage(node);
  if (storage == nullptr || storage->elem_ids == nullptr) {
    return {};
  }
  return Vector<int>(Span<int>(storage->elem_ids, storage->elem_ids_num));
}

/** The sketch regions a sketch feature was built from. */
inline Vector<CurveHistRegion> node_regions(const bNode &node)
{
  Vector<CurveHistRegion> regions;
  if (const NodeGeometrySheet *storage = node_storage(node)) {
    for (const CurveHistRegion &region : listbase_typed<const CurveHistRegion>(storage->regions)) {
      regions.append(region);
    }
  }
  return regions;
}

inline int node_step(const bNode &node)
{
  const NodeGeometrySheet *storage = node_storage(node);
  return storage != nullptr ? storage->step_id : 0;
}

/** The start of the key of a step of `node`: its kind and its storage. */
inline CacheKey node_key(GeoNodeExecParams &params)
{
  const bNode &node = params.node();
  CacheKey key;
  key.node_id = node.identifier;
  if (const Object *self = params.self_object()) {
    const Object *original = DEG_get_original(self);
    key.object_uid = original->id.session_uid;
    if (const auto *user_data = params.user_data()) {
      key.cancelled = user_data->call_data->sheet_cancelled;
      key.context = user_data->compute_context->hash();
      for (const ComputeContext *context = user_data->compute_context; context;
           context = context->parent())
      {
        if (const auto *modifier_context =
                dynamic_cast<const bke::GeometryNodesModifierComputeContext *>(context))
        {
          key.modifier_uid = modifier_context->modifier_uid();
          for (const ModifierData &modifier : original->modifiers) {
            if (modifier.persistent_uid == key.modifier_uid &&
                modifier.type == eModifierType_Nodes)
            {
              key.modifier = reinterpret_cast<const NodesModifierData *>(&modifier);
              key.budget = int64_t(cache_limit_mb(*key.modifier)) * 1024 * 1024;
              key.timeout_ms = solve_timeout_ms(*key.modifier);
              key.measure_resources = track_resources(*key.modifier);
              break;
            }
          }
          break;
        }
      }
    }
  }
  key.add_string(node.idname);
  if (const NodeGeometrySheet *storage = node_storage(node)) {
    constexpr size_t skip = 2 * sizeof(void *);
    for (const CurveHistRef &ref : listbase_typed<const CurveHistRef>(storage->refs)) {
      key.add_bytes(reinterpret_cast<const uint8_t *>(&ref) + skip, sizeof(CurveHistRef) - skip);
    }
    key.add(BLI_listbase_count(&storage->refs));
    for (const CurveHistRegion &region : listbase_typed<const CurveHistRegion>(storage->regions)) {
      key.add_bytes(reinterpret_cast<const uint8_t *>(&region) + skip,
                    sizeof(CurveHistRegion) - skip);
    }
    key.add(BLI_listbase_count(&storage->regions));
    if (storage->elem_ids != nullptr) {
      key.add_bytes(storage->elem_ids, sizeof(int) * size_t(storage->elem_ids_num));
    }
    key.add(storage->elem_ids_num);
    key.add(storage->step_id);
    key.add(storage->selection_body);
  }
  return key;
}

/** Equal lengths for Pairwise; Broadcast additionally accepts either side of length one.
 * Cross is ordered A-major, B-minor. All Tools is the legacy sequential Boolean mode. */
inline void declare_matching(NodeDeclarationBuilder &b, const int default_value = 0)
{
  static const EnumPropertyItem items[] = {
      {0, "ALL_TOOLS", 0, N_("All Tools"), N_("Each body with all tools in order")},
      {1, "PAIRWISE", 0, N_("Pairwise"), N_("Equal lengths, item by item")},
      {2, "BROADCAST", 0, N_("Broadcast"), N_("Equal lengths or repeat the single item")},
      {3, "CROSS", 0, N_("Cross Product"), N_("Every body with every tool independently")},
      {4, "SHORTEST", 0, N_("Shortest"), N_("Stop at the shorter list")},
      {5, "LONGEST", 0, N_("Longest"), N_("Repeat the last item of the shorter nonempty list")},
      {0, nullptr, 0, nullptr, nullptr},
  };
  b.add_input<decl::Menu>("Matching"_ustr)
      .static_items(items)
      .default_value(MenuValue(default_value));
}

inline bool body_pairs(const int a,
                       const int b,
                       const int mode,
                       Vector<std::pair<int, int>> &pairs,
                       std::string &error)
{
  if (G.is_break) {
    error = "Body matching cancelled";
    return false;
  }
  if (a < 0 || b < 0 || (mode == 3 && int64_t(a) * b > 100000)) {
    error = "Body matching exceeds the 100000-pair budget";
    return false;
  }
  if (a == 0) {
    return true;
  }
  if ((mode == 4 || mode == 5) && b == 0) {
    return true;
  }
  if (mode == 4 || mode == 5) {
    const int count = mode == 4 ? std::min(a, b) : std::max(a, b);
    for (int i = 0; i < count; i++) {
      pairs.append({std::min(i, a - 1), std::min(i, b - 1)});
    }
  }
  else if (mode == 0 || b == 0) {
    for (int i = 0; i < a; i++) {
      pairs.append({i, -1});
    }
  }
  else if (mode == 3) {
    for (int i = 0; i < a; i++) {
      if (G.is_break) {
        pairs.clear();
        error = "Body matching cancelled";
        return false;
      }
      for (int j = 0; j < b; j++) {
        pairs.append({i, j});
      }
    }
  }
  else if (a == b || (mode == 2 && (a == 1 || b == 1))) {
    for (int i = 0; i < std::max(a, b); i++) {
      pairs.append({a == 1 ? 0 : i, b == 1 ? 0 : i});
    }
  }
  else {
    error =
        "Incompatible list lengths: Pairwise requires equal lengths; Broadcast also accepts one "
        "item";
    return false;
  }
  return true;
}

/** Record this node's result even when no kernel call is needed. */
inline void set_body_status(GeometrySet &geometry,
                            const bool success,
                            const bool skipped,
                            const std::string &error = {})
{
  if (geometry.get_component<bke::SheetComponent>()) {
    auto &bodies = geometry.get_component_for_write<bke::SheetComponent>();
    for (const int i : IndexRange(bodies.bodies_num())) {
      bodies.set_status(i, {success, skipped, i, -1, error});
    }
  }
}

/** Preserve the bodies on an invalid batch request and expose the refusal per item. */
inline void set_body_failure(GeometrySet &geometry, const std::string &error)
{
  set_body_status(geometry, false, false, error);
}

/**
 * The world matrix of the space the tree's geometry is in: the modifier's object. The kernel
 * places bodies in the world, as the operators do; a body's own matrix only says where it is in
 * the geometry (#bke::SheetComponent::transform).
 */
inline float4x4 tree_to_world(const GeoNodeExecParams &params)
{
  const Object *self = params.self_object();
  return self != nullptr ? self->object_to_world() : float4x4::identity();
}

/**
 * Why the body of `sheet` cannot go to the kernel, or null: a step works on one body, placed by
 * a rotation, a move and one scale.
 */
inline const char *single_body_refusal(const bke::SheetComponent &sheet)
{
  if (sheet.bodies_num() > 1) {
    return TIP_("The geometry has more than one sheet body: a step works on one");
  }
  if (!bke::sheet::transform_is_similarity(sheet.transform())) {
    return TIP_("The sheet body is scaled unevenly: the sheet operations need one scale");
  }
  return nullptr;
}

/**
 * Run `fn(Curve &body, const float4x4 &to_world, std::string &r_error) -> bool` on a copy of the
 * body in `geometry`, placed in the world. When it works the copy is the body; when it does not
 * the body stays as it came in, and the node says why. Calls run on many threads at once: the
 * kernel keeps each call's state to itself.
 */
template<typename Fn>
inline bool run_on_copy(GeoNodeExecParams &params,
                        GeometrySet &geometry,
                        CacheKey base_key,
                        Fn &&fn,
                        const bool use_cache = true,
                        const Span<BodySelection> selections = {})
{
  const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
  if (sheet == nullptr || sheet->is_empty()) {
    params.error_message_add(NodeWarningType::Info, TIP_("No sheet body in the input"));
    return false;
  }
  /* Keep the input component alive until every callback finishes. Copying the geometry set only
   * shares components, but asking for a writable Sheet component would deep-copy every input body
   * before clearing it again. Remove that shared component first and create an empty output; the
   * input component remains available through `sheet` for source data and attribute transfer. */
  GeometrySet result = geometry;
  result.remove<bke::SheetComponent>();
  auto &output = result.get_component_for_write<bke::SheetComponent>();
  const float4x4 world = tree_to_world(params);
  bool all_ok = true;
  /* A conservative payload estimate, not a process allocator high-water mark. Include
   * every input and accumulated output, rather than only the current body in a batch. */
  int64_t input_bytes = 0;
  int64_t output_bytes = 0;
  int64_t attribute_bytes = 0;
  for (const int i : IndexRange(sheet->bodies_num())) {
    input_bytes += bke::curve_io::memory_usage(*sheet->get(i));
  }
  sheet->attributes()->foreach_attribute([&](const bke::AttributeIter &attr) {
    if (!attr.is_builtin) {
      attribute_bytes += sheet->domain_size(attr.domain) * attr.get().varray.type().size;
    }
  });
  input_bytes += attribute_bytes;
  for (const int i : IndexRange(sheet->bodies_num())) {
    const Curve &source = *sheet->get(i);
    const float4x4 transform = sheet->transform(i);
    const BodySelection empty_selection;
    const BodySelection &selection = selections.is_empty() ? empty_selection : selections[i];
    CacheKey key = base_key;
    EvaluationScope evaluation(key);
    key.add_body(source);
    key.add_matrix(transform);
    key.add_matrix(world);
    key.add(i);
    for (const int id : selection.ids) {
      key.add(id);
    }
    key.add(int(selection.ids.size()));
    std::string error = selection.error;
    if (sheet_solve_cancelled(true)) {
      error = "Sheet evaluation cancelled before the next body";
    }
    Curve *copy = nullptr;
    const bool unchanged = selection.skip;
    if (!unchanged && error.empty() && !bke::sheet::transform_is_similarity(transform)) {
      error = "The sheet body is scaled unevenly: the sheet operations need one scale";
    }
    CacheResult kept;
    if (!unchanged && error.empty()) {
      if (use_cache && cache_lookup(key, kept)) {
        copy = kept.body;
        error = kept.error;
        if (!copy && error.empty()) {
          error = "The step failed";
        }
      }
      else {
        lazy_threading::send_hint();
        copy = id_cast<Curve *>(BKE_id_copy_ex(
            nullptr, &source.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
        bool ok;
        if constexpr (std::is_invocable_r_v<bool,
                                            Fn,
                                            Curve &,
                                            const float4x4 &,
                                            std::string &,
                                            const BodySelection &,
                                            int>)
        {
          ok = fn(*copy, world * transform, error, selection, i);
        }
        else {
          ok = fn(*copy, world * transform, error);
        }
        if (sheet_solve_cancelled(true)) {
          ok = false;
          error = "Sheet solve cancelled; original input retained";
        }
        if (!ok) {
          BKE_id_free(nullptr, copy);
          copy = nullptr;
          if (error.empty()) {
            error = "The step failed";
          }
        }
        else {
          error.clear();
        }
        if (use_cache) {
          cache_store(key, copy, transform, error);
        }
      }
    }
    if (copy) {
      output.add(copy,
                 transform,
                 bke::GeometryOwnershipType::Owned,
                 derived_version(source, *copy, sheet->version(i)));
    }
    else {
      output.add_copy(source, transform, sheet->version(i));
      if (!unchanged) {
        all_ok = false;
        params.error_message_add(NodeWarningType::Error,
                                 "Body " + std::to_string(i) + ": " + error);
      }
    }
    output.set_status(i, {unchanged || copy != nullptr, unchanged, i, -1, error});
    output.set_identity(i, sheet->identity(i));
    output.set_path(i, sheet->path(i));
    output_bytes += bke::curve_io::memory_usage(*output.get(i));
    evaluation.finish(input_bytes + output_bytes + attribute_bytes);
    if (G.is_break || (key.cancelled && key.cancelled->load(std::memory_order_relaxed))) {
      auto &unchanged_input = geometry.get_component_for_write<bke::SheetComponent>();
      for (const int body : IndexRange(unchanged_input.bodies_num())) {
        unchanged_input.set_status(
            body, {false, false, body, -1, "Sheet solve cancelled; original input retained"});
      }
      return false;
    }
  }
  output.empty_paths = sheet->empty_paths;
  Array<int> source_indices(sheet->bodies_num());
  for (const int i : source_indices.index_range()) {
    source_indices[i] = i;
  }
  output.transfer_attributes(*sheet, source_indices);
  geometry = std::move(result);
  return all_ok;
}

/**
 * The bodies of the tool geometries, placed in the world, as the kernel takes tools. False with
 * a message on a body it cannot take.
 */
inline bool gather_tools(GeoNodeExecParams &params,
                         const Span<GeometrySet> geometries,
                         Vector<bke::sheet::ToolBody> &r_tools,
                         CacheKey *r_key = nullptr)
{
  const float4x4 to_world = tree_to_world(params);
  for (const GeometrySet &tool : geometries) {
    const bke::SheetComponent *sheet = tool.get_component<bke::SheetComponent>();
    if (sheet == nullptr) {
      continue;
    }
    for (const int i : IndexRange(sheet->bodies_num())) {
      const Curve *cu = sheet->get(i);
      if (BLI_listbase_is_empty(&cu->sheet_faces)) {
        continue;
      }
      if (!bke::sheet::transform_is_similarity(sheet->transform(i))) {
        params.error_message_add(
            NodeWarningType::Error,
            TIP_("A tool body is scaled unevenly: the sheet operations need one scale"));
        return false;
      }
      r_tools.append({cu, to_world * sheet->transform(i)});
      if (r_key != nullptr) {
        r_key->add_body(*cu);
        r_key->add_matrix(sheet->transform(i));
      }
    }
  }
  return true;
}

}  // namespace blender::nodes::sheet_node
