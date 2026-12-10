/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Solve results kept on the preview object, one record per level. A record is
 * found again by a hash of everything its level solves from: reference mesh,
 * seams, start positions, body, fabric, and gravity. A changed pattern,
 * placement, avatar, or fabric therefore misses it. Records are ID properties,
 * so they are saved with the file.
 */

#include <cstdio>

#include "DNA_ID.h"
#include "DNA_object_types.h"

#include "BLI_hash_md5.hh"

#include "BKE_idprop.hh"

#include "GEO_garment_mesh.hh"
#include "GEO_garment_solver.hh"

#include "garment_intern.hh"

namespace blender {

/** Raise when a solver change moves results, so saved records stop matching. */
constexpr int GARMENT_SOLVER_REVISION = 10;

template<typename T> static void garment_append_pod(Vector<uint8_t> &bytes, const T &value)
{
  const uint8_t *data = reinterpret_cast<const uint8_t *>(&value);
  bytes.extend(Span<uint8_t>(data, int64_t(sizeof(T))));
}

static void garment_append_double3(Vector<uint8_t> &bytes, const double3 &value)
{
  garment_append_pod(bytes, value.x);
  garment_append_pod(bytes, value.y);
  garment_append_pod(bytes, value.z);
}

std::string garment_solve_key(const int level,
                              const geometry::GEO_GarmentMesh &mesh,
                              const Span<geometry::GEO_GarmentSeamLink> links,
                              const Span<double3> start_m,
                              const Span<int> vertex_piece,
                              const Span<double3> body_m,
                              const Span<int3> body_tris,
                              const geometry::GEO_GarmentMaterial &material,
                              const double3 &accel_m_s2,
                              const int strategy)
{
  Vector<uint8_t> bytes;
  garment_append_pod(bytes, GARMENT_SOLVER_REVISION);
  garment_append_pod(bytes, level);
  garment_append_pod(bytes, int64_t(mesh.vertices.size()));
  for (const geometry::GEO_GarmentMeshVertex &vertex : mesh.vertices) {
    garment_append_pod(bytes, vertex.rest_mm_x);
    garment_append_pod(bytes, vertex.rest_mm_y);
    garment_append_pod(bytes, vertex.mass_kg);
  }
  garment_append_pod(bytes, int64_t(mesh.triangles.size()));
  for (const geometry::GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    garment_append_pod(bytes, tri.v0);
    garment_append_pod(bytes, tri.v1);
    garment_append_pod(bytes, tri.v2);
    garment_append_pod(bytes, tri.warp_x);
    garment_append_pod(bytes, tri.warp_y);
  }
  garment_append_pod(bytes, int64_t(links.size()));
  for (const geometry::GEO_GarmentSeamLink &link : links) {
    garment_append_pod(bytes, link.vertex);
    garment_append_pod(bytes, link.target0);
    garment_append_pod(bytes, link.target1);
    garment_append_pod(bytes, link.seam_id);
    garment_append_pod(bytes, link.target_u);
  }
  garment_append_pod(bytes, int64_t(start_m.size()));
  for (const double3 &point : start_m) {
    garment_append_double3(bytes, point);
  }
  for (const int piece : vertex_piece) {
    garment_append_pod(bytes, piece);
  }
  garment_append_pod(bytes, int64_t(body_m.size()));
  for (const double3 &point : body_m) {
    garment_append_double3(bytes, point);
  }
  garment_append_pod(bytes, int64_t(body_tris.size()));
  for (const int3 &tri : body_tris) {
    garment_append_pod(bytes, tri.x);
    garment_append_pod(bytes, tri.y);
    garment_append_pod(bytes, tri.z);
  }
  garment_append_pod(bytes, material.density_kg_m2);
  garment_append_pod(bytes, material.thickness_m);
  garment_append_pod(bytes, material.warp_n_per_m);
  garment_append_pod(bytes, material.weft_n_per_m);
  garment_append_pod(bytes, material.shear_n_per_m);
  garment_append_pod(bytes, material.bend_n_m);
  garment_append_pod(bytes, material.friction);
  garment_append_double3(bytes, accel_m_s2);
  garment_append_pod(bytes, strategy);

  uint8_t digest[16];
  BLI_hash_md5_buffer(reinterpret_cast<const char *>(bytes.data()), size_t(bytes.size()), digest);
  char hex[33];
  BLI_hash_md5_to_hexdigest(digest, hex);
  return std::string(hex);
}

static void garment_cache_name(char *r_name, const size_t len, const int level, const char *field)
{
  std::snprintf(r_name, len, "garment_cache_%d_%s", level, field);
}

static const IDProperty *garment_cache_prop(const ID *id, const int level, const char *field)
{
  if (id == nullptr || id->properties == nullptr) {
    return nullptr;
  }
  char name[64];
  garment_cache_name(name, sizeof(name), level, field);
  return IDP_GetPropertyFromGroup(
      const_cast<IDProperty *>(static_cast<const IDProperty *>(id->properties)), name);
}

void garment_cache_collect(const Object *preview, Vector<GarmentCacheRecord> &r_records)
{
  r_records.clear();
  if (preview == nullptr) {
    return;
  }
  for (const int level : {GARMENT_LEVEL_COARSE, GARMENT_LEVEL_FINE}) {
    const IDProperty *key = garment_cache_prop(&preview->id, level, "key");
    const IDProperty *count = garment_cache_prop(&preview->id, level, "count");
    const IDProperty *forms = garment_cache_prop(&preview->id, level, "forms");
    if (key == nullptr || key->type != IDP_STRING || count == nullptr || count->type != IDP_INT ||
        forms == nullptr || forms->type != IDP_ARRAY || forms->subtype != IDP_DOUBLE)
    {
      continue;
    }
    GarmentCacheRecord record;
    record.level = level;
    record.key = IDP_string_get(key);
    record.count = count->data.val;
    const double *values = IDP_array_double_get(forms);
    record.forms_m.extend(Span<double>(values, forms->len));
    r_records.append(std::move(record));
  }
}

const GarmentCacheRecord *garment_cache_find(const Span<GarmentCacheRecord> records,
                                             const int level,
                                             const StringRef key,
                                             const int verts_num)
{
  for (const GarmentCacheRecord &record : records) {
    if (record.level == level && record.key == key && record.count >= 1 &&
        record.forms_m.size() == int64_t(record.count) * verts_num * 3)
    {
      return &record;
    }
  }
  return nullptr;
}

void garment_cache_snapshots(const GarmentCacheRecord &record,
                             Vector<Vector<double3>> &r_snapshots)
{
  r_snapshots.clear();
  const int64_t verts_num = record.forms_m.size() / (3 * std::max(record.count, 1));
  for (const int stage : IndexRange(record.count)) {
    r_snapshots.append_as();
    Vector<double3> &snapshot = r_snapshots.last();
    snapshot.reserve(verts_num);
    const double *values = record.forms_m.data() + stage * verts_num * 3;
    for (const int64_t i : IndexRange(verts_num)) {
      snapshot.append(double3(values[i * 3], values[i * 3 + 1], values[i * 3 + 2]));
    }
  }
}

GarmentCacheRecord garment_cache_record(const int level,
                                        std::string key,
                                        const Span<Vector<double3>> snapshots)
{
  GarmentCacheRecord record;
  record.level = level;
  record.key = std::move(key);
  record.count = int(snapshots.size());
  for (const Vector<double3> &snapshot : snapshots) {
    for (const double3 &point : snapshot) {
      record.forms_m.append(point.x);
      record.forms_m.append(point.y);
      record.forms_m.append(point.z);
    }
  }
  return record;
}

void garment_cache_store(Object *preview, const Span<GarmentCacheRecord> records)
{
  if (preview == nullptr) {
    return;
  }
  IDProperty *group = IDP_EnsureProperties(&preview->id);
  for (const GarmentCacheRecord &record : records) {
    char name[64];
    garment_cache_name(name, sizeof(name), record.level, "key");
    IDP_ReplaceInGroup(group,
                       bke::idprop::create(name, StringRefNull(record.key.c_str())).release());
    garment_cache_name(name, sizeof(name), record.level, "count");
    IDP_ReplaceInGroup(group, bke::idprop::create(name, int32_t(record.count)).release());
    garment_cache_name(name, sizeof(name), record.level, "forms");
    IDP_ReplaceInGroup(group, bke::idprop::create(name, record.forms_m.as_span()).release());
  }
}

}  // namespace blender
