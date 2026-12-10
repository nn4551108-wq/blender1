/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * The results of sheet steps, kept by what they were made from (GN8 of
 * memo/geometry_nodes_port_plan.md). The key is a 128 bit hash of the step: its kind, its
 * parameters, the elements it names, and the content of the body and of each tool, with where
 * each lies. A tree evaluated again after one of its sockets changed finds every step before that
 * socket's node here, and runs only that node and the ones after it, as the history's replay
 * cache runs only from the dirty step on. A step that failed is kept too, with its reason.
 *
 * The bodies kept point to objects of the file (the sketch a feature came from, the tools of a
 * history's steps). A bounded Main ID deletion journal invalidates only entries using the freed
 * session UIDs. Journal overflow conservatively clears the cache.
 */

#include <cstring>
#include <mutex>

#include "DNA_ID.h"
#include "DNA_curve_types.h"

#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_set.hh"

#include "BKE_curve.hh"
#include "BKE_curve_geometry_io.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "GEO_sheet_solve.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::sheet_node {

/* -------------------------------------------------------------------- */
/** \name The key
 * \{ */

/** Two independent 64 bit lanes: a wrong hit would give a wrong body without a word. */
void CacheKey::add_bytes(const void *data, const size_t size)
{
  const uint8_t *p = static_cast<const uint8_t *>(data);
  for (size_t i = 0; i < size; i++) {
    a = (a ^ p[i]) * 0x100000001b3ULL;
    b = (b + p[i] + 0x9e3779b97f4a7c15ULL) * 0xff51afd7ed558ccdULL;
    b ^= b >> 29;
  }
}

/** The bytes of a list's elements after their `next` and `prev`, which differ in every copy. */
template<typename T> static void add_list(CacheKey &k, const ListBaseT<T> &list)
{
  constexpr size_t skip = 2 * sizeof(void *);
  int n = 0;
  for (const T &item : listbase_typed<const T>(list)) {
    k.add_bytes(reinterpret_cast<const uint8_t *>(&item) + skip, sizeof(T) - skip);
    n++;
  }
  k.add(n);
}

static void add_nurb(CacheKey &k, const Nurb &nu);
static void add_property(CacheKey &k, const IDProperty &prop);

void CacheKey::add_id(ID *id)
{
  if (!id) {
    this->add(uint32_t(0));
    return;
  }
  const ID *original = DEG_get_original_id(id);
  if ((original->tag & ID_TAG_NO_MAIN) == 0) {
    this->add(original->session_uid);
    dependencies.append_non_duplicates(original->session_uid);
  }
  else {
    /* Localized intermediate curves have fresh session UIDs on every evaluation. */
    this->add(uint32_t(0));
  }
}

void CacheKey::add_dependencies(const Curve &curve)
{
  /* Include the source data-block and every native link, including nested IDProperties. */
  this->add_id(const_cast<ID *>(&curve.id));
  BKE_library_foreach_ID_link(
      nullptr,
      const_cast<ID *>(&curve.id),
      [](LibraryIDLinkCallbackData *data) {
        static_cast<CacheKey *>(data->user_data)->add_id(*data->id_pointer);
        return IDWALK_RET_NOP;
      },
      this,
      IDWALK_READONLY);
}

static void add_nurbs(CacheKey &k, const ListBaseT<Nurb> &nurbs)
{
  int n = 0;
  for (const Nurb &nu : listbase_typed<const Nurb>(nurbs)) {
    add_nurb(k, nu);
    n++;
  }
  k.add(n);
}

static void add_nurb(CacheKey &k, const Nurb &nu)
{
  k.add(nu.type);
  k.add(nu.flag);
  k.add(nu.hide);
  k.add(nu.flagu);
  k.add(nu.flagv);
  k.add(nu.orderu);
  k.add(nu.orderv);
  k.add(nu.pntsu);
  k.add(nu.pntsv);
  k.add(nu.resolu);
  k.add(nu.resolv);
  k.add(nu.mat_nr);
  if (nu.bp != nullptr) {
    k.add_bytes(nu.bp, sizeof(BPoint) * size_t(nu.pntsu) * size_t(std::max<short>(nu.pntsv, 1)));
  }
  if (nu.bezt != nullptr) {
    k.add_bytes(nu.bezt, sizeof(BezTriple) * size_t(nu.pntsu));
  }
  if (nu.knotsu != nullptr) {
    k.add_bytes(nu.knotsu, sizeof(float) * size_t(KNOTSU(&nu)));
  }
  if (nu.knotsv != nullptr) {
    k.add_bytes(nu.knotsv, sizeof(float) * size_t(KNOTSV(&nu)));
  }
  int trims = 0;
  for (const NurbTrim &trim : listbase_typed<const NurbTrim>(nu.trims)) {
    k.add(trim.type);
    k.add(trim.flag);
    k.add(trim.owner_id);
    k.add(trim.surf_curve_id);
    add_nurbs(k, trim.nurb_list);
    trims++;
  }
  k.add(trims);
}

/** Every field of the body the kernel reads: its surfaces, its topology, its tags, its notes. */
void CacheKey::add_body(const Curve &cu)
{
  this->add_dependencies(cu);
  this->add(cu.sheet_kind);
  this->add(cu.sheet_tol);
  this->add(cu.flag);
  add_nurbs(*this, cu.nurb);
  add_list(*this, cu.sheet_faces);
  add_list(*this, cu.sheet_loops);
  add_list(*this, cu.sheet_edges);
  add_list(*this, cu.sheet_verts);
  add_list(*this, cu.sheet_carriers);
  add_list(*this, cu.sheet_tags);
  int n = 0;
  for (const CurveSheetCurve &sc : listbase_typed<const CurveSheetCurve>(cu.sheet_curves)) {
    this->add_bytes(&sc.curve_id,
                    offsetof(CurveSheetCurve, co) - offsetof(CurveSheetCurve, curve_id));
    this->add_bytes(&sc.curve_kind,
                    offsetof(CurveSheetCurve, geometry) - offsetof(CurveSheetCurve, curve_kind));
    add_nurbs(*this, sc.geometry);
    if (sc.co != nullptr) {
      this->add_bytes(sc.co, sizeof(float[3]) * size_t(sc.co_num));
    }
    if (sc.uv_a != nullptr) {
      this->add_bytes(sc.uv_a, sizeof(float[2]) * size_t(sc.co_num));
    }
    if (sc.uv_b != nullptr) {
      this->add_bytes(sc.uv_b, sizeof(float[2]) * size_t(sc.co_num));
    }
    n++;
  }
  this->add(n);
  n = 0;
  for (const CurveSharedEdge &edge : listbase_typed<const CurveSharedEdge>(cu.shared_edges)) {
    this->add_bytes(&edge.edge_id,
                    offsetof(CurveSharedEdge, ob_a) - offsetof(CurveSharedEdge, edge_id));
    this->add_bytes(&edge.nu_index_a,
                    sizeof(CurveSharedEdge) - offsetof(CurveSharedEdge, nu_index_a));
    this->add(uintptr_t(edge.ob_a));
    this->add(uintptr_t(edge.ob_b));
    n++;
  }
  this->add(n);
  n = 0;
  for (const CurveOnSurf &cos : listbase_typed<const CurveOnSurf>(cu.curves_on_surf)) {
    this->add(uintptr_t(cos.host));
    this->add_bytes(&cos.host_nu_index,
                    offsetof(CurveOnSurf, nurb_list) - offsetof(CurveOnSurf, host_nu_index));
    add_nurbs(*this, cos.nurb_list);
    n++;
  }
  this->add(n);
  /* The notes a body keeps of the steps that made it: #profile_sketch reads them. */
  n = 0;
  for (const CurveHistStep &step : listbase_typed<const CurveHistStep>(cu.hist_steps)) {
    this->add(step.type);
    this->add(step.step_id);
    this->add(step.param_operation);
    this->add(step.flag);
    for (const CurveHistInput &in : listbase_typed<const CurveHistInput>(step.inputs)) {
      this->add(uintptr_t(in.ob));
      this->add(in.nu_index);
      this->add(in.role);
    }
    n++;
  }
  this->add(n);
  if (cu.id.properties) {
    add_property(*this, *cu.id.properties);
  }
  if (cu.id.system_properties) {
    add_property(*this, *cu.id.system_properties);
  }
}

static void add_property_ui(CacheKey &k, const IDProperty &prop)
{
  k.add(prop.ui_data != nullptr);
  if (!prop.ui_data) {
    return;
  }
  const auto text = [&](const char *value) {
    k.add(value != nullptr);
    if (value) {
      k.add_string(value);
    }
  };
  const auto array = [&](const auto *data, const int size) {
    k.add(size);
    if (data && size > 0) {
      k.add_bytes(data, sizeof(*data) * size_t(size));
    }
  };
  const IDPropertyUIData &base = *prop.ui_data;
  text(base.description);
  k.add(base.rna_subtype);
  switch (IDP_ui_data_type(&prop)) {
    case IDP_UI_DATA_TYPE_INT: {
      const auto &ui = reinterpret_cast<const IDPropertyUIDataInt &>(base);
      for (const int value : {ui.min, ui.max, ui.soft_min, ui.soft_max, ui.step, ui.default_value})
      {
        k.add(value);
      }
      array(ui.default_array, ui.default_array_len);
      k.add(ui.enum_items_num);
      for (const int i : IndexRange(ui.enum_items_num)) {
        const auto &item = ui.enum_items[i];
        text(item.identifier);
        text(item.name);
        text(item.description);
        k.add(item.value);
        k.add(item.icon);
      }
      break;
    }
    case IDP_UI_DATA_TYPE_BOOLEAN: {
      const auto &ui = reinterpret_cast<const IDPropertyUIDataBool &>(base);
      k.add(ui.default_value);
      array(ui.default_array, ui.default_array_len);
      break;
    }
    case IDP_UI_DATA_TYPE_FLOAT: {
      const auto &ui = reinterpret_cast<const IDPropertyUIDataFloat &>(base);
      for (const double value : {ui.min, ui.max, ui.soft_min, ui.soft_max, ui.default_value}) {
        k.add(value);
      }
      k.add(ui.step);
      k.add(ui.precision);
      array(ui.default_array, ui.default_array_len);
      break;
    }
    case IDP_UI_DATA_TYPE_STRING:
      text(reinterpret_cast<const IDPropertyUIDataString &>(base).default_value);
      break;
    case IDP_UI_DATA_TYPE_ID:
      k.add(reinterpret_cast<const IDPropertyUIDataID &>(base).id_type);
      break;
    default:
      break;
  }
}

static void add_property(CacheKey &k, const IDProperty &prop)
{
  k.add(prop.type);
  k.add(prop.subtype);
  k.add(prop.len);
  k.add(prop.flag);
  k.add_string(prop.name);
  add_property_ui(k, prop);
  switch (prop.type) {
    case IDP_INT:
      k.add(IDP_int_get(&prop));
      break;
    case IDP_FLOAT:
      k.add(IDP_float_get(&prop));
      break;
    case IDP_DOUBLE:
      k.add(IDP_double_get(&prop));
      break;
    case IDP_BOOLEAN:
      k.add(IDP_bool_get(&prop));
      break;
    case IDP_STRING:
      k.add_bytes(IDP_string_get(&prop), size_t(prop.len));
      break;
    case IDP_ARRAY: {
      const size_t item = prop.subtype == IDP_DOUBLE  ? sizeof(double) :
                          prop.subtype == IDP_BOOLEAN ? sizeof(int8_t) :
                                                        sizeof(int);
      k.add(prop.subtype);
      if (prop.data.pointer != nullptr && prop.subtype != IDP_GROUP) {
        k.add_bytes(prop.data.pointer, item * size_t(prop.len));
      }
      else if (prop.data.pointer) {
        for (const int i : IndexRange(prop.len)) {
          add_property(k, *static_cast<IDProperty **>(prop.data.pointer)[i]);
        }
      }
      break;
    }
    case IDP_ID:
      k.add_id(IDP_ID_get(&prop));
      break;
    case IDP_IDPARRAY:
      for (const int i : IndexRange(prop.len)) {
        add_property(k, IDP_property_array_get(&prop)[i]);
      }
      break;
    case IDP_GROUP:
      for (const IDProperty &child : listbase_typed<const IDProperty>(prop.data.group)) {
        add_property(k, child);
      }
      break;
    default:
      break;
  }
}

void CacheKey::add_sketch(const Curve &sketch)
{
  this->add_dependencies(sketch);
  /* A sketch is kept in its curve's system properties (#BKE_sketch_write_id), its picks too;
   * its curves in the curve. */
  if (sketch.id.system_properties != nullptr) {
    add_property(*this, *sketch.id.system_properties);
  }
  if (sketch.id.properties != nullptr) {
    add_property(*this, *sketch.id.properties);
  }
  add_nurbs(*this, sketch.nurb);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The cache
 * \{ */

namespace {
using ContentKey = std::pair<uint64_t, uint64_t>;
using OwnerKey = std::pair<uint32_t, int>;
struct CacheValue {
  std::shared_ptr<Curve> body;
  float4x4 transform = float4x4::identity();
  std::string error;
  int64_t bytes = 0;
  int owners = 0;
  uint64_t used = 0;
  Vector<uint32_t> dependencies;
};
struct CacheUse {
  uint64_t used = 0;
  Set<std::pair<ComputeContextHash, int>> nodes;
};
struct OwnerCache {
  struct Control {
    std::weak_ptr<std::atomic_bool> token;
    int scopes = 0;
    bool expired() const
    {
      return token.expired();
    }
    std::shared_ptr<std::atomic_bool> lock() const
    {
      return token.lock();
    }
  };
  const NodesModifierData *modifier = nullptr;
  Map<ContentKey, CacheUse> uses;
  CacheStats stats;
  int64_t budget = 0;
  Vector<Control> controls;
};
struct Cache {
  std::mutex mutex;
  Map<ContentKey, CacheValue> values;
  Map<OwnerKey, OwnerCache> owners;
  uint64_t clock = 0;
  uint64_t freed_seen = 0;
  int64_t bytes = 0;

  void clear()
  {
    values.clear();
    bytes = 0;
    Vector<OwnerKey> inactive;
    for (auto item : owners.items()) {
      OwnerCache &owner = item.value;
      owner.uses.clear();
      owner.stats = {};
      owner.controls.remove_if([](const auto &weak) { return weak.expired(); });
      if (owner.controls.is_empty()) {
        inactive.append(item.key);
      }
    }
    for (const OwnerKey &key : inactive) {
      owners.remove(key);
    }
  }
  void check_freed()
  {
    Vector<uint32_t> freed;
    if (!bke::sheet::main_id_frees_since(freed_seen, freed)) {
      clear();
      return;
    }
    if (freed.is_empty()) {
      return;
    }
    Set<uint32_t> removed;
    for (const uint32_t uid : freed) {
      removed.add(uid);
    }
    Vector<OwnerKey> dead_owners;
    for (const OwnerKey &owner : owners.keys()) {
      if (removed.contains(owner.first)) {
        dead_owners.append(owner);
      }
    }
    for (const OwnerKey &owner : dead_owners) {
      clear_owner(owner, true);
    }
    Vector<ContentKey> invalid;
    for (const auto item : values.items()) {
      for (const uint32_t dependency : item.value.dependencies) {
        if (removed.contains(dependency)) {
          invalid.append(item.key);
          break;
        }
      }
    }
    for (const ContentKey &content : invalid) {
      for (OwnerCache &owner : owners.values()) {
        if (owner.uses.contains(content)) {
          drop(owner, content);
        }
      }
    }
  }
  void drop(OwnerCache &owner, const ContentKey &key)
  {
    CacheUse use = owner.uses.pop(key);
    CacheValue &value = values.lookup(key);
    owner.stats.bytes -= value.bytes + int64_t(use.nodes.size()) * 64;
    if (--value.owners == 0) {
      bytes -= value.bytes;
      values.remove(key);
    }
  }
  void clear_owner(const OwnerKey &key, const bool release = false)
  {
    if (OwnerCache *owner = owners.lookup_ptr(key)) {
      Vector<ContentKey> keys;
      for (const auto &content : owner->uses.keys()) {
        keys.append(content);
      }
      for (const auto &content : keys) {
        drop(*owner, content);
      }
      owner->controls.remove_if([](const auto &weak) { return weak.expired(); });
      if (release) {
        for (const auto &weak : owner->controls) {
          if (const auto active = weak.lock()) {
            active->store(true, std::memory_order_relaxed);
          }
        }
      }
      if (release || owner->controls.is_empty()) {
        owners.remove(key);
      }
      else {
        owner->stats = {};
      }
    }
  }
  void remember(const CacheKey &key)
  {
    OwnerCache &owner = owners.lookup_or_add_default({key.object_uid, key.modifier_uid});
    owner.modifier = key.modifier;
    owner.budget = key.budget;
    const ContentKey content{key.a, key.b};
    CacheValue &value = values.lookup(content);
    const bool new_reference = !owner.uses.contains(content);
    CacheUse &use = owner.uses.lookup_or_add_default(content);
    use.used = value.used = ++clock;
    if (use.nodes.add({key.context, key.node_id})) {
      owner.stats.bytes += 64;
    }
    if (new_reference) {
      owner.stats.bytes += value.bytes;
      value.owners++;
    }
    while (owner.stats.bytes > owner.budget && !owner.uses.is_empty()) {
      ContentKey oldest;
      uint64_t age = UINT64_MAX;
      for (const auto item : owner.uses.items()) {
        if (item.value.used < age) {
          oldest = item.key;
          age = item.value.used;
        }
      }
      drop(owner, oldest);
    }
    /* Bound total shared payload as well as each modifier. Drop a global LRU entry from every
     * owner; references currently being read remain alive through shared_ptr. */
    while (bytes > (1LL << 30) && !values.is_empty()) {
      ContentKey oldest;
      uint64_t age = UINT64_MAX;
      for (const auto item : values.items()) {
        if (item.value.used < age) {
          oldest = item.key;
          age = item.value.used;
        }
      }
      for (OwnerCache &other : owners.values()) {
        if (other.uses.contains(oldest)) {
          drop(other, oldest);
        }
      }
    }
  }
};

Cache &cache()
{
  static Cache cache;
  return cache;
}

bool cache_enabled(const CacheKey &key)
{
  const char *environment = getenv("SHEET_NODE_CACHE");
  return key.modifier && key.budget > 0 && (!environment || environment[0] != '0');
}
}  // namespace

static Curve *curve_copy(const Curve &cu)
{
  return id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &cu.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
}

bool cache_lookup(const CacheKey &key, CacheResult &r_result)
{
  if (!cache_enabled(key) || (key.cancelled && key.cancelled->load(std::memory_order_relaxed))) {
    return false;
  }
  std::shared_ptr<Curve> body;
  {
    Cache &c = cache();
    std::scoped_lock lock(c.mutex);
    c.check_freed();
    OwnerCache &owner = c.owners.lookup_or_add_default({key.object_uid, key.modifier_uid});
    owner.modifier = key.modifier;
    CacheValue *value = c.values.lookup_ptr({key.a, key.b});
    if (!value) {
      owner.stats.misses++;
      return false;
    }
    owner.stats.hits++;
    body = value->body;
    r_result.transform = value->transform;
    r_result.error = value->error;
    c.remember(key);
  }
  r_result.body = body ? curve_copy(*body) : nullptr;
  return true;
}

void cache_store(const CacheKey &key,
                 const Curve *body,
                 const float4x4 &transform,
                 const std::string &error)
{
  if (!cache_enabled(key) || sheet_solve_cancelled(true) ||
      (key.cancelled && key.cancelled->load(std::memory_order_relaxed)))
  {
    return;
  }
  const int64_t bytes = (body ? bke::curve_io::memory_usage(*body) : 0) + error.size() + 256;
  if (bytes > key.budget) {
    return;
  }
  std::shared_ptr<Curve> copy(body ? curve_copy(*body) : nullptr, [](Curve *curve) {
    if (curve)
      BKE_id_free(nullptr, curve);
  });
  Vector<uint32_t> dependencies = key.dependencies;
  if (copy) {
    CacheKey references;
    references.add_dependencies(*copy);
    for (const uint32_t uid : references.dependencies) {
      dependencies.append_non_duplicates(uid);
    }
  }
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  c.check_freed();
  uint64_t epoch = key.dependency_epoch;
  Vector<uint32_t> freed;
  if (!bke::sheet::main_id_frees_since(epoch, freed)) {
    return;
  }
  for (const uint32_t uid : freed) {
    if (uid == key.object_uid || dependencies.contains(uid)) {
      return;
    }
  }
  if (!c.values.contains({key.a, key.b})) {
    CacheValue value;
    value.body = std::move(copy);
    value.transform = transform;
    value.error = error;
    value.bytes = bytes;
    value.dependencies = std::move(dependencies);
    c.values.add({key.a, key.b}, std::move(value));
    c.bytes += bytes;
  }
  c.remember(key);
}

void cache_clear()
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  c.clear();
}

CacheStats cache_stats(const uint32_t object_uid, const int modifier_uid)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  c.check_freed();
  if (const OwnerCache *owner = c.owners.lookup_ptr({object_uid, modifier_uid})) {
    CacheStats stats = owner->stats;
    stats.entries = owner->uses.size();
    return stats;
  }
  return {};
}

void record_evaluation(const CacheKey &key, const double seconds, const int64_t peak_bytes)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  if (auto *owner = c.owners.lookup_ptr({key.object_uid, key.modifier_uid})) {
    owner->stats.evaluated_bodies++;
    owner->stats.evaluation_seconds += seconds;
    owner->stats.maximum_seconds = std::max(owner->stats.maximum_seconds, seconds);
    owner->stats.peak_bytes = std::max(owner->stats.peak_bytes, peak_bytes + owner->stats.bytes);
  }
}

EvaluationScope::EvaluationScope(const CacheKey &key) : key_(key), started_(BLI_time_now_seconds())
{
  if (key.cancelled && key.modifier) {
    register_solve_control(key.object_uid, key.modifier_uid, key.cancelled);
  }
  solve_ = new SheetSolveScope(
      [control = key.cancelled]() { return control && control->load(std::memory_order_relaxed); },
      double(key.timeout_ms) / 1000.0);
  if (key.measure_resources) {
    memory_ = MEM_memory_scope_begin();
  }
}

EvaluationScope::~EvaluationScope()
{
  finish();
}

void EvaluationScope::finish(const int64_t payload_bytes)
{
  if (!solve_) {
    return;
  }
  const bool cancelled = sheet_solve_cancelled(true);
  if (cancelled && key_.cancelled) {
    key_.cancelled->store(true, std::memory_order_relaxed);
  }
  MEMMemoryScopeStats memory{};
  if (memory_) {
    memory = MEM_memory_scope_end(memory_);
    memory_ = nullptr;
  }
  delete static_cast<SheetSolveScope *>(solve_);
  solve_ = nullptr;
  record_evaluation(key_, BLI_time_now_seconds() - started_, payload_bytes);
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  auto *owner_ptr = c.owners.lookup_ptr({key_.object_uid, key_.modifier_uid});
  if (!owner_ptr) {
    /* A released owner must not be resurrected when its cancelled solve unwinds. */
    return;
  }
  auto &owner = *owner_ptr;
  owner.controls.remove_if([&](auto &control) {
    return control.expired() || (control.lock() == key_.cancelled && --control.scopes == 0);
  });
  auto &stats = owner.stats;
  stats.cancelled_bodies += cancelled;
  if (key_.measure_resources) {
    stats.scratch_peak_bytes = std::max<int64_t>(stats.scratch_peak_bytes,
                                                 memory.temporary_peak_bytes);
    stats.kernel_peak_bytes = std::max<int64_t>(stats.kernel_peak_bytes, memory.peak_bytes);
    stats.kernel_retained_bytes = std::max<int64_t>(stats.kernel_retained_bytes,
                                                    memory.retained_bytes);
    stats.resources_complete &= memory.complete;
  }
}

void register_solve_control(const uint32_t object_uid,
                            const int modifier_uid,
                            const std::shared_ptr<std::atomic_bool> &control)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  /* Undo preserves session UIDs. Consume deletions of the previous incarnation before a
   * restored modifier registers its new token; otherwise its first lookup cancels that token. */
  c.check_freed();
  auto &controls = c.owners.lookup_or_add_default({object_uid, modifier_uid}).controls;
  controls.remove_if([](const auto &entry) { return entry.expired(); });
  for (auto &entry : controls) {
    if (entry.lock() == control) {
      entry.scopes++;
      return;
    }
  }
  controls.append({control, 1});
}

int request_solve_cancel(const uint32_t object_uid, const int modifier_uid)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  int count = 0;
  if (const OwnerCache *owner = c.owners.lookup_ptr({object_uid, modifier_uid})) {
    for (const auto &weak : owner->controls) {
      if (const auto active = weak.lock()) {
        active->store(true, std::memory_order_relaxed);
        count++;
      }
    }
  }
  return count;
}

int active_solves(const uint32_t object_uid, const int modifier_uid)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  int count = 0;
  if (const OwnerCache *owner = c.owners.lookup_ptr({object_uid, modifier_uid})) {
    for (const auto &weak : owner->controls) {
      count += !weak.expired();
    }
  }
  return count;
}

static int modifier_setting(const NodesModifierData &modifier, const char *name)
{
  if (IDProperty *properties = modifier.modifier.system_properties) {
    if (const auto *property = IDP_GetPropertyTypeFromGroup(properties, name, IDP_INT)) {
      return IDP_int_get(property);
    }
  }
  return 0;
}

static void set_modifier_setting(NodesModifierData &modifier, const char *name, const int value)
{
  if (!modifier.modifier.system_properties) {
    modifier.modifier.system_properties = bke::idprop::create_group("System").release();
  }
  IDP_ReplaceInGroup(modifier.modifier.system_properties,
                     bke::idprop::create(name, value).release());
}

int solve_timeout_ms(const NodesModifierData &modifier)
{
  return std::clamp(modifier_setting(modifier, "sheet_solve_timeout_ms"), 0, 3600000);
}

void set_solve_timeout_ms(NodesModifierData &modifier, const int timeout)
{
  set_modifier_setting(modifier, "sheet_solve_timeout_ms", timeout);
}

bool track_resources(const NodesModifierData &modifier)
{
  return modifier_setting(modifier, "sheet_track_resources") != 0;
}

void set_track_resources(NodesModifierData &modifier, const bool enabled)
{
  set_modifier_setting(modifier, "sheet_track_resources", enabled);
}

void cache_clear_owner(const uint32_t object_uid, const int modifier_uid)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  c.clear_owner({object_uid, modifier_uid});
}

void cache_release_modifier(const NodesModifierData *modifier)
{
  Cache &c = cache();
  std::scoped_lock lock(c.mutex);
  Vector<OwnerKey> keys;
  for (const auto owner : c.owners.items()) {
    if (owner.value.modifier == modifier) {
      for (const auto &weak : owner.value.controls) {
        if (const auto active = weak.lock()) {
          active->store(true, std::memory_order_relaxed);
        }
      }
      keys.append(owner.key);
    }
  }
  for (const auto &key : keys) {
    c.clear_owner(key, true);
  }
}

int cache_limit_mb(const NodesModifierData &modifier)
{
  if (IDProperty *properties = modifier.modifier.system_properties) {
    if (const IDProperty *limit = IDP_GetPropertyTypeFromGroup(
            properties, "sheet_cache_limit_mb", IDP_INT))
    {
      return std::clamp(IDP_int_get(limit), 0, 16384);
    }
  }
  return 256;
}

void cache_set_limit_mb(NodesModifierData &modifier, const int limit)
{
  if (!modifier.modifier.system_properties) {
    modifier.modifier.system_properties = bke::idprop::create_group("System").release();
  }
  IDP_ReplaceInGroup(modifier.modifier.system_properties,
                     bke::idprop::create("sheet_cache_limit_mb", limit).release());
  cache_release_modifier(&modifier);
}

/** \} */

}  // namespace blender::nodes::sheet_node
