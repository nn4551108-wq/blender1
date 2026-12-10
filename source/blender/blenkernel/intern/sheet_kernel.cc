/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <array>
#include <cstring>
#include <mutex>

#include "DNA_curve_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"

#include "BKE_sheet_kernel.hh"

namespace blender::bke::sheet {

struct IDFreeJournal {
  std::mutex mutex;
  std::array<uint32_t, 4096> uids{};
  uint64_t count = 0;
};

static IDFreeJournal &id_free_journal()
{
  static IDFreeJournal journal;
  return journal;
}

void note_main_id_freed(const uint32_t session_uid)
{
  IDFreeJournal &journal = id_free_journal();
  std::scoped_lock lock(journal.mutex);
  journal.uids[journal.count++ % journal.uids.size()] = session_uid;
}

uint64_t main_ids_freed()
{
  IDFreeJournal &journal = id_free_journal();
  std::scoped_lock lock(journal.mutex);
  return journal.count;
}

bool main_id_frees_since(uint64_t &cursor, Vector<uint32_t> &freed)
{
  IDFreeJournal &journal = id_free_journal();
  std::scoped_lock lock(journal.mutex);
  const bool complete = journal.count >= cursor && journal.count - cursor <= journal.uids.size();
  if (complete) {
    for (uint64_t i = cursor; i < journal.count; i++) {
      freed.append(journal.uids[i % journal.uids.size()]);
    }
  }
  cursor = journal.count;
  return complete;
}

bool transform_is_similarity(const float4x4 &transform)
{
  const float3x3 m(transform);
  const float lx = math::length(m.x), ly = math::length(m.y), lz = math::length(m.z);
  const float scale = std::max({lx, ly, lz});
  if (scale <= 0.0f) {
    return false;
  }
  const float tol = 1.0e-5f * scale;
  return std::abs(lx - ly) <= tol && std::abs(lx - lz) <= tol &&
         std::abs(math::dot(m.x, m.y)) <= tol * scale &&
         std::abs(math::dot(m.x, m.z)) <= tol * scale &&
         std::abs(math::dot(m.y, m.z)) <= tol * scale;
}

void remap_objects(Curve &cu, const FunctionRef<Object *(Object *)> map)
{
  auto remap = [&](Object *&ob) {
    if (ob != nullptr) {
      ob = map(ob);
    }
  };
  remap(cu.fillet_ob_a);
  remap(cu.fillet_ob_b);
  for (CurveOnSurf &cos : listbase_typed<CurveOnSurf>(cu.curves_on_surf).items_mutable()) {
    remap(cos.host);
  }
  for (CurveSharedEdge &edge : listbase_typed<CurveSharedEdge>(cu.shared_edges).items_mutable()) {
    remap(edge.ob_a);
    remap(edge.ob_b);
  }
  for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu.hist_steps).items_mutable()) {
    for (CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs).items_mutable()) {
      remap(in.ob);
    }
    remap(step.out_surf);
  }
}

/** The fields of a #CurveHistRef after its links, floats by their bits, sub-paths two to an
 * integer, and two spare. */
static constexpr int REF_INTS = 20;

static int float_bits(const float f)
{
  int i;
  memcpy(&i, &f, sizeof(i));
  return i;
}

static float bits_float(const int i)
{
  float f;
  memcpy(&f, &i, sizeof(f));
  return f;
}

Vector<int> refs_to_ints(const Span<CurveHistRef> refs)
{
  Vector<int> ints;
  ints.reserve(refs.size() * REF_INTS);
  for (const CurveHistRef &ref : refs) {
    ints.append(ref.elem_kind);
    ints.append(ref.role);
    ints.append(ref.fallback_id);
    for (int s = 0; s < 2; s++) {
      ints.append(ref.source_kind[s]);
      ints.append(ref.source_key[s]);
      ints.append(ref.step_id[s]);
      ints.append(ref.sub_depth[s]);
    }
    for (int s = 0; s < 2; s++) {
      /* Two paths of four, two to an integer. */
      ints.append((int(uint16_t(ref.sub_path[s][0])) << 16) | uint16_t(ref.sub_path[s][1]));
      ints.append((int(uint16_t(ref.sub_path[s][2])) << 16) | uint16_t(ref.sub_path[s][3]));
    }
    for (int i = 0; i < 3; i++) {
      ints.append(float_bits(ref.probe[i]));
    }
    /* Room to grow without a version. */
    ints.append(0);
    ints.append(0);
  }
  return ints;
}

Vector<CurveHistRef> refs_from_ints(const Span<int> ints)
{
  Vector<CurveHistRef> refs;
  if (ints.size() % REF_INTS != 0) {
    return refs;
  }
  for (int at = 0; at < ints.size(); at += REF_INTS) {
    CurveHistRef ref;
    memset(&ref, 0, sizeof(ref));
    int i = at;
    ref.elem_kind = short(ints[i++]);
    ref.role = short(ints[i++]);
    ref.fallback_id = ints[i++];
    for (int s = 0; s < 2; s++) {
      ref.source_kind[s] = short(ints[i++]);
      ref.source_key[s] = ints[i++];
      ref.step_id[s] = ints[i++];
      ref.sub_depth[s] = short(ints[i++]);
    }
    for (int s = 0; s < 2; s++) {
      const uint32_t a = uint32_t(ints[i++]);
      const uint32_t b = uint32_t(ints[i++]);
      ref.sub_path[s][0] = short(int16_t(a >> 16));
      ref.sub_path[s][1] = short(int16_t(a & 0xffff));
      ref.sub_path[s][2] = short(int16_t(b >> 16));
      ref.sub_path[s][3] = short(int16_t(b & 0xffff));
    }
    for (int k = 0; k < 3; k++) {
      ref.probe[k] = bits_float(ints[i++]);
    }
    refs.append(ref);
  }
  return refs;
}

/** #CurveHistRegion.keys_num, the inside point by its bits, and the keys. */
static constexpr int REGION_KEYS = int(sizeof(CurveHistRegion::keys) / sizeof(int));
static constexpr int REGION_INTS = 1 + 3 + REGION_KEYS;

Vector<int> regions_to_ints(const Span<CurveHistRegion> regions)
{
  Vector<int> ints;
  ints.reserve(regions.size() * REGION_INTS);
  for (const CurveHistRegion &region : regions) {
    ints.append(region.keys_num);
    for (int i = 0; i < 3; i++) {
      ints.append(float_bits(region.inside[i]));
    }
    for (const int key : region.keys) {
      ints.append(key);
    }
  }
  return ints;
}

Vector<CurveHistRegion> regions_from_ints(const Span<int> ints)
{
  Vector<CurveHistRegion> regions;
  if (ints.size() % REGION_INTS != 0) {
    return regions;
  }
  for (int at = 0; at < ints.size(); at += REGION_INTS) {
    CurveHistRegion region;
    memset(&region, 0, sizeof(region));
    region.keys_num = std::clamp(ints[at], 0, REGION_KEYS);
    for (int i = 0; i < 3; i++) {
      region.inside[i] = bits_float(ints[at + 1 + i]);
    }
    for (int k = 0; k < REGION_KEYS; k++) {
      region.keys[k] = ints[at + 4 + k];
    }
    regions.append(region);
  }
  return regions;
}

}  // namespace blender::bke::sheet
