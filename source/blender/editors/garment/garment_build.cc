/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Build the 3D garment from the placed pieces: couple the seams, start the
 * cloth on the body, solve each level, and write the preview mesh with its
 * sew-progress snapshots and seam lines.
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

#include "DNA_ID.h"
#include "DNA_action_types.h"
#include "DNA_curve_types.h"
#include "DNA_material_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_sketch_types.h"

#include "MEM_guardedalloc.h"

#include "BLI_array.hh"
#include "BLI_fileops.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_listbase.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_path_utils.hh"
#include "BLI_string.hh"
#include "BLI_time.hh"
#include "BLI_vector.hh"

#include "BKE_attribute.hh"
#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_garment.hh"
#include "BKE_global.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_material.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_assembly.hh"
#include "GEO_garment_solver.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_screen.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** A boundary sample belongs to a seam entity inside this distance. */
constexpr double GARMENT_CHAIN_HIT_MM = 3.0;
/** A larger jump is the next piece's own pattern origin, not the next stitch. */
constexpr double GARMENT_CHAIN_SPLIT_MM = 20.0;
/** Polyline length of the reference mesh against the designed ease. */
constexpr double GARMENT_EASE_TOL_MM = 1.5;
/** Closed shoulder. The sleeve underarm is solved in the same pass, so the
 * shoulder is allowed a little more than one display edge. */
constexpr double GARMENT_SHOULDER_GAP_M = 0.003;
/** Cap seam after the Newton loop stops. The 40 mm ease cannot lie flat on the armhole. */
constexpr double GARMENT_SEAM_GAP_M = 0.032;
/**
 * Sew-progress snapshots. t = 0 is the placed flat panels. Later entries are
 * solves whose seam rest length shortens to 0 and whose seam stiffness
 * rises to #GARMENT_SEAM_STIFFNESS. Scrubbing copies one entry. It does not
 * blend them.
 */
constexpr int GARMENT_FORM_COUNT = 5;
/** A start vertex deeper than this behind a body face counts as inside, millimetres. */
constexpr double GARMENT_INSIDE_MM = 1.0;
/** Where a start vertex found inside the body goes, millimetres in front of the face. */
constexpr double GARMENT_PUSH_CLEARANCE_MM = 5.0;

/** Mesh edge of the initialize and coarse levels, in millimetres. */
constexpr double GARMENT_COARSE_EDGE_MM = 20.0;
/** Mesh edge of the fine level. Long enough for a sleeve fold. */
constexpr double GARMENT_FINE_EDGE_MM = 8.0;
/** Largest move of one cloth vertex in one Newton step, less than a limb radius. */
constexpr double GARMENT_MAX_STEP_M = 0.02;
/**
 * Finishing iterations of the fine level, per closing round. On the tee 12 and
 * 48 end within 0.003 mm of each other; each costs one factor of the 8 mm system.
 */
constexpr int GARMENT_FINE_ITERATIONS = 12;
constexpr double GARMENT_GRAVITY_M_S2 = 9.81;
constexpr double GARMENT_SEAM_STIFFNESS = 5.0e5;
/**
 * Cloth rests this far outside the skin, beyond the fabric thickness.
 * A positive seam rest would hold the two sides apart, so the closed length
 * stays 0. The seam can still fold because this spring is not stiffened
 * above the cloth.
 */
constexpr double GARMENT_BODY_CLEARANCE_M = 0.003;
constexpr char GARMENT_PREVIEW_NAME[] = "GarmentPreview";
constexpr char GARMENT_PREVIEW_MARK[] = "uncalibrated preview";
constexpr char GARMENT_PREVIEW_LABEL[] = "未校准预览";

/** One seam side on the cloth: preview mesh vertices in walk order, one polyline per piece. */
struct GarmentSeamPolyline {
  int seam_id = 0;
  /** 0 for side A, 1 for side B. */
  int side = 0;
  Vector<int> verts;
};

struct GarmentSolveScratch {
  GarmentDocument *work = nullptr;
  Vector<Sketch *> sketches;
  Vector<GarmentSketchHold> held;

  ~GarmentSolveScratch()
  {
    for (Sketch *sketch : sketches) {
      BKE_sketch_free(sketch);
    }
    sketches.clear();
    held.clear();
    if (work != nullptr) {
      BKE_garment_document_free(work);
      work = nullptr;
    }
  }
};

struct GarmentPieceSlot {
  int piece_id = 0;
  int offset = 0;
  int count = 0;
  Object *worn = nullptr;
  Object *source = nullptr;
};

struct GarmentChainSample {
  int index = -1;
  int piece_id = 0;
  int entity_uid = 0;
  double frac = 0.0;
  double2 original = {0.0, 0.0};
  double2 placed = {0.0, 0.0};
  int notch_id = 0;
};

static void garment_id_string_set(ID *id, const char *name, const char *value)
{
  if (id == nullptr || name == nullptr || value == nullptr) {
    return;
  }
  IDProperty *group = IDP_EnsureProperties(id);
  IDProperty *prop = IDP_GetPropertyFromGroup(group, name);
  if (prop != nullptr) {
    IDP_FreeFromGroup(group, prop);
  }
  IDPropertyTemplate val{};
  val.string.str = value;
  val.string.len = int(strlen(value)) + 1;
  val.string.subtype = IDP_STRING_SUB_UTF8;
  IDP_AddToGroup(group, IDP_New(IDP_STRING, &val, name));
}

static bool garment_boundary_entity(const Sketch *sketch, int uid)
{
  if (sketch == nullptr || sketch->entities == nullptr || uid <= 0) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    const SketchEntity &entity = sketch->entities[i];
    if (entity.uid != uid) {
      continue;
    }
    if ((entity.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) != 0) {
      return false;
    }
    return entity.type == SKETCH_ENT_LINE || entity.type == SKETCH_ENT_ARC ||
           entity.type == SKETCH_ENT_ELLIPSE || entity.type == SKETCH_ENT_CONIC ||
           entity.type == SKETCH_ENT_SPLINE;
  }
  return false;
}

static void garment_promote_boundary(GarmentDocument *work, const Vector<GarmentSketchHold> &held)
{
  for (GarmentPiece &piece : work->pieces) {
    bool has_outer = false;
    for (const GarmentGeometryRef &ref : piece.refs) {
      if (ref.role == GARMENT_REF_OUTER && (ref.flags & GARMENT_LINK_INVALID) == 0) {
        has_outer = true;
        break;
      }
    }
    if (has_outer) {
      continue;
    }
    const Sketch *sketch = garment_held_sketch(held, piece.id);
    for (GarmentGeometryRef &ref : piece.refs) {
      if (ref.role == GARMENT_REF_CURVE && garment_boundary_entity(sketch, ref.entity_uid)) {
        ref.role = GARMENT_REF_OUTER;
      }
    }
  }
}

static Object *garment_worn_for_piece(Main *bmain, const GarmentPiece &piece)
{
  if (bmain == nullptr || piece.sketch_object == nullptr || piece.sketch_object->data == nullptr) {
    return nullptr;
  }
  /* The copy tagged with this piece. A clone shares its original's curve, so the data does not
   * tell them apart. */
  for (Object &object : bmain->objects) {
    if (garment_id_int(&object.id, "garment_worn", 0) == 1 &&
        garment_id_int(&object.id, GARMENT_WORN_PIECE_PROP, 0) == piece.id)
    {
      return &object;
    }
  }
  /* Copies placed before they were tagged: the one on the piece's curve, not its mirror. */
  for (Object &object : bmain->objects) {
    if (garment_id_int(&object.id, "garment_worn", 0) != 1 ||
        garment_id_int(&object.id, "garment_mirror", 0) == 1 ||
        garment_id_int(&object.id, GARMENT_WORN_PIECE_PROP, 0) != 0)
    {
      continue;
    }
    if (object.data == piece.sketch_object->data && piece.mirror_piece_id == 0) {
      return &object;
    }
  }
  return nullptr;
}

static const GarmentPieceSlot *garment_slot_id(const Span<GarmentPieceSlot> slots, int piece_id)
{
  for (const GarmentPieceSlot &slot : slots) {
    if (slot.piece_id == piece_id) {
      return &slot;
    }
  }
  return nullptr;
}

static double2 garment_rest2(const geometry::GEO_GarmentMesh &mesh, int index)
{
  return double2(mesh.vertices[index].rest_mm_x, mesh.vertices[index].rest_mm_y);
}

static double garment_dist2(const double2 &a, const double2 &b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

static bool garment_curve_by_uid(const Sketch *sketch, int uid, SketchCurve &r_curve)
{
  if (sketch == nullptr || sketch->entities == nullptr || uid <= 0) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == uid) {
      return BKE_sketch_curve_build(sketch, i, r_curve) && r_curve.valid();
    }
  }
  return false;
}

static bool garment_nearest_frac(const SketchCurve &curve,
                                 const double2 &point,
                                 double &r_dist,
                                 double &r_frac)
{
  constexpr int steps = 64;
  r_dist = 1.0e300;
  r_frac = 0.0;
  double2 prev = curve.eval(curve.at_frac(0.0));
  for (int i = 1; i <= steps; i++) {
    const double f1 = double(i) / double(steps);
    const double f0 = double(i - 1) / double(steps);
    const double2 next = curve.eval(curve.at_frac(f1));
    const double abx = next.x - prev.x;
    const double aby = next.y - prev.y;
    const double ab2 = abx * abx + aby * aby;
    double t = 0.0;
    if (ab2 > 1.0e-18) {
      t = ((point.x - prev.x) * abx + (point.y - prev.y) * aby) / ab2;
      t = std::clamp(t, 0.0, 1.0);
    }
    const double2 hit(prev.x + t * abx, prev.y + t * aby);
    const double dist = garment_dist2(point, hit);
    if (dist < r_dist) {
      r_dist = dist;
      r_frac = f0 + t * (f1 - f0);
    }
    prev = next;
  }
  return std::isfinite(r_dist);
}

static bool garment_collect_side(const geometry::GEO_GarmentMesh &mesh,
                                 const Span<GarmentPieceSlot> slots,
                                 const Vector<GarmentSketchHold> &held,
                                 const GarmentDocument *document,
                                 const ListBaseT<GarmentSeamInterval> &side,
                                 Vector<GarmentChainSample> &r_samples)
{
  r_samples.clear();
  for (const GarmentSeamInterval &interval : side) {
    if ((interval.flags & GARMENT_LINK_INVALID) != 0) {
      return false;
    }
    const GarmentPieceSlot *slot = garment_slot_id(slots, interval.piece_id);
    const Sketch *sketch = garment_held_sketch(held, interval.piece_id);
    SketchCurve curve;
    if (slot == nullptr || !garment_curve_by_uid(sketch, interval.entity_uid, curve)) {
      return false;
    }
    const double lo = std::min(interval.interval_start, interval.interval_end) - 1.0e-3;
    const double hi = std::max(interval.interval_start, interval.interval_end) + 1.0e-3;
    const bool forward = interval.direction != GARMENT_CURVE_DIRECTION_REVERSE;
    Vector<GarmentChainSample> picked;
    for (int index = slot->offset; index < slot->offset + slot->count; index++) {
      const geometry::GEO_GarmentMeshVertex &vertex = mesh.vertices[index];
      if (vertex.loop_index != 0) {
        continue;
      }
      const double2 point = garment_rest2(mesh, index);
      double dist = 0.0;
      double frac = 0.0;
      if (!garment_nearest_frac(curve, point, dist, frac) || dist > GARMENT_CHAIN_HIT_MM) {
        continue;
      }
      if (frac < lo || frac > hi) {
        continue;
      }
      GarmentChainSample sample;
      sample.index = index;
      sample.piece_id = interval.piece_id;
      sample.entity_uid = interval.entity_uid;
      sample.frac = frac;
      sample.original = point;
      sample.placed = point;
      picked.append(sample);
    }
    std::sort(picked.begin(),
              picked.end(),
              [&](const GarmentChainSample &a, const GarmentChainSample &b) {
                if (std::abs(a.frac - b.frac) > 1.0e-9) {
                  return forward ? a.frac < b.frac : a.frac > b.frac;
                }
                return a.index < b.index;
              });
    double2 shift(0.0, 0.0);
    if (!r_samples.is_empty() && !picked.is_empty()) {
      const double2 &prev = r_samples.last().placed;
      const double2 &start = picked[0].original;
      const bool other_piece = r_samples.last().piece_id != picked[0].piece_id;
      if (other_piece || garment_dist2(prev, start) > GARMENT_CHAIN_SPLIT_MM) {
        shift = double2(prev.x - start.x, prev.y - start.y);
      }
    }
    int last_index = r_samples.is_empty() ? -1 : r_samples.last().index;
    for (GarmentChainSample sample : picked) {
      if (sample.index == last_index) {
        continue;
      }
      sample.placed = double2(sample.original.x + shift.x, sample.original.y + shift.y);
      r_samples.append(sample);
      last_index = sample.index;
    }
  }
  if (r_samples.size() < 2) {
    return false;
  }
  if (document == nullptr) {
    return true;
  }
  for (const GarmentNotch &notch : document->notches) {
    if ((notch.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    bool on_side = false;
    for (const GarmentSeamInterval &interval : side) {
      if (interval.piece_id == notch.piece_id && interval.entity_uid == notch.entity_uid) {
        on_side = true;
        break;
      }
    }
    if (!on_side) {
      continue;
    }
    GarmentNotchPlace place;
    if (!BKE_garment_notch_locate(document, &notch, place) || !place.ok) {
      continue;
    }
    const double2 mark(place.x, place.y);
    int best = -1;
    double best_dist = 1.0e300;
    for (int i = 0; i < r_samples.size(); i++) {
      if (r_samples[i].piece_id != notch.piece_id || r_samples[i].entity_uid != notch.entity_uid) {
        continue;
      }
      const double dist = garment_dist2(r_samples[i].original, mark);
      if (dist < best_dist) {
        best_dist = dist;
        best = i;
      }
    }
    if (best >= 0 && best_dist <= GARMENT_CHAIN_HIT_MM + 3.0) {
      r_samples[best].notch_id = notch.pair_id > 0 ? notch.pair_id : notch.id;
    }
  }
  return true;
}

static bool garment_write_chain(geometry::GEO_GarmentMesh &chain,
                                int seam_id,
                                const Span<GarmentChainSample> samples)
{
  if (samples.size() < 2) {
    return false;
  }
  Vector<double> cum;
  cum.append(0.0);
  double length = 0.0;
  for (int i = 1; i < samples.size(); i++) {
    length += garment_dist2(samples[i].placed, samples[i - 1].placed);
    cum.append(length);
  }
  if (!(length > 1.0e-6)) {
    return false;
  }
  for (geometry::GEO_GarmentMeshVertex &vertex : chain.vertices) {
    vertex.seam_id = 0;
    vertex.seam_param = -1.0;
    vertex.notch_id = 0;
  }
  for (int i = 0; i < samples.size(); i++) {
    geometry::GEO_GarmentMeshVertex &vertex = chain.vertices[samples[i].index];
    vertex.rest_mm_x = samples[i].placed.x;
    vertex.rest_mm_y = samples[i].placed.y;
    vertex.seam_id = seam_id;
    vertex.seam_param = cum[i] / length;
    vertex.notch_id = samples[i].notch_id;
  }
  return true;
}

/** One polyline per continuous sewn boundary. A piece change starts a new line. */
static void garment_append_seam_line(Vector<GarmentSeamPolyline> &lines,
                                     const Span<GarmentChainSample> samples,
                                     const int seam_id,
                                     const int side)
{
  Vector<int> current;
  auto flush = [&]() {
    if (current.size() >= 2) {
      lines.append({seam_id, side, current});
    }
    current.clear();
  };
  for (int i = 0; i < samples.size(); i++) {
    if (!current.is_empty()) {
      const GarmentChainSample &prev = samples[i - 1];
      const GarmentChainSample &now = samples[i];
      const bool split = prev.piece_id != now.piece_id ||
                         garment_dist2(prev.original, now.original) > GARMENT_CHAIN_SPLIT_MM;
      if (split) {
        flush();
      }
    }
    const int index = samples[i].index;
    if (current.is_empty() || current.last() != index) {
      current.append(index);
    }
  }
  flush();
}

/** t in [0, 1] picks one stored solve. The index is rounded, never blended. */
static int garment_form_slot(const float t, const int count)
{
  if (count <= 1) {
    return 0;
  }
  const double clamped = std::clamp(double(t), 0.0, 1.0);
  const int slot = int(std::lround(clamped * double(count - 1)));
  return std::clamp(slot, 0, count - 1);
}

static int garment_form_iteration_cap(const int stage)
{
  static const int caps[] = {0, 24, 32, 40, 192};
  static_assert(GARMENT_FORM_COUNT == 5);
  return caps[std::clamp(stage, 0, GARMENT_FORM_COUNT - 1)];
}

/** Copy one snapshot onto the mesh. There is no second position array in this function. */
static bool garment_apply_form_snapshot(Mesh *mesh, const float t, const int count)
{
  if (mesh == nullptr || count < 2 || mesh->verts_num <= 0) {
    return false;
  }
  const int slot = garment_form_slot(t, count);
  char name[32];
  SNPRINTF(name, "garment_form_%d", slot);
  const bke::AttributeAccessor attributes = mesh->attributes();
  const bke::AttributeReader<float3> form = attributes.lookup<float3>(name);
  if (!form || form.domain != bke::AttrDomain::Point || form.varray.size() != mesh->verts_num) {
    return false;
  }
  MutableSpan<float3> positions = mesh->vert_positions_for_write();
  const VArraySpan<float3> snap(form.varray);
  for (const int i : positions.index_range()) {
    positions[i] = snap[i];
  }
  mesh->tag_positions_changed();
  return true;
}

static bool garment_torso_local(const Object *torso, const Object *worn, float r_local[4][4])
{
  if (torso == nullptr || worn == nullptr) {
    return false;
  }
  float torso_world[4][4];
  float worn_world[4][4];
  float torso_inv[4][4];
  BKE_object_where_is_calc_mat4(torso, torso_world);
  BKE_object_where_is_calc_mat4(worn, worn_world);
  if (!invert_m4_m4(torso_inv, torso_world)) {
    return false;
  }
  mul_m4_m4m4(r_local, torso_inv, worn_world);
  return true;
}

/**
 * Torso triangles in the torso's own space, metres. The mesh winding is the
 * outward side, the same side the viewport shows as the front face.
 */
static bool garment_torso_contact(const Object *torso,
                                  Vector<double3> &r_position_m,
                                  Vector<int3> &r_tris)
{
  r_position_m.clear();
  r_tris.clear();
  if (torso == nullptr || torso->type != OB_MESH || torso->data == nullptr) {
    return false;
  }
  const Mesh *body = reinterpret_cast<const Mesh *>(torso->data);
  const Span<float3> positions = body->vert_positions();
  if (positions.is_empty() || body->faces_num <= 0) {
    return false;
  }
  r_position_m.reserve(positions.size());
  for (const float3 &position : positions) {
    r_position_m.append(double3(geometry::GEO_garment_mm_to_m(position.x),
                                geometry::GEO_garment_mm_to_m(position.y),
                                geometry::GEO_garment_mm_to_m(position.z)));
  }

  const OffsetIndices faces = body->faces();
  const Span<int> corners = body->corner_verts();
  for (const int face_index : faces.index_range()) {
    const IndexRange face = faces[face_index];
    if (face.size() < 3) {
      continue;
    }
    const int i0 = corners[face[0]];
    for (const int k : IndexRange(1, face.size() - 2)) {
      const int i1 = corners[face[k]];
      const int i2 = corners[face[k + 1]];
      if (i0 < 0 || i1 < 0 || i2 < 0 || i0 >= r_position_m.size() || i1 >= r_position_m.size() ||
          i2 >= r_position_m.size())
      {
        return false;
      }
      r_tris.append(int3(i0, i1, i2));
    }
  }
  return !r_tris.is_empty();
}

/**
 * Placed panels, including the arrangement tool's cylinder bend. Rest millimetres stay the
 * pattern.
 * Nothing is pinned: a fixed hem cannot reach the shoulder once the torso is in the way.
 */
static bool garment_placed_positions(const Object *torso,
                                     const geometry::GEO_GarmentMesh &mesh,
                                     const Span<GarmentPieceSlot> slots,
                                     Vector<double3> &r_position_m,
                                     Vector<int> &r_piece)
{
  r_position_m.resize(int(mesh.vertices.size()));
  r_piece.resize(int(mesh.vertices.size()));
  for (const GarmentPieceSlot &slot : slots) {
    float local[4][4];
    if (slot.worn == nullptr || !garment_torso_local(torso, slot.worn, local)) {
      return false;
    }
    float cx = 0.0f, width = 0.0f, bend = 0.0f;
    if (garment_arrangement_uses_point(slot.worn) &&
        !garment_arrangement_bend_get(slot.worn, slot.source, cx, width, bend))
    {
      return false;
    }
    Vector<double3> surface;
    if (garment_arrangement_has_surface(slot.worn)) {
      Vector<double2> pattern;
      for (const int index : IndexRange(slot.offset, slot.count)) {
        pattern.append(double2(mesh.vertices[index].rest_mm_x, mesh.vertices[index].rest_mm_y));
      }
      surface.resize(slot.count);
      if (!garment_arrangement_surface_positions(slot.worn, pattern, surface)) {
        return false;
      }
    }
    for (int index = slot.offset; index < slot.offset + slot.count; index++) {
      if (index < 0 || index >= mesh.vertices.size()) {
        return false;
      }
      const geometry::GEO_GarmentMeshVertex &vertex = mesh.vertices[index];
      const float3 pattern_mm(float(vertex.rest_mm_x), float(vertex.rest_mm_y), 0.0f);
      float3 co = garment_arrangement_bend_position(pattern_mm, cx, width, bend);
      if (!surface.is_empty()) {
        co += float3(surface[index - slot.offset]) - pattern_mm;
      }
      mul_m4_v3(local, co);
      r_position_m[index] = double3(geometry::GEO_garment_mm_to_m(co[0]),
                                    geometry::GEO_garment_mm_to_m(co[1]),
                                    geometry::GEO_garment_mm_to_m(co[2]));
      r_piece[index] = slot.piece_id;
    }
  }
  return !r_position_m.is_empty();
}

/**
 * Start positions without a solve. Placed fronts and backs wrap round the
 * torso. Sleeves roll round the arm when the avatar carries an arm axis. The
 * flat copies would otherwise have to bend round the body while sewing.
 * A placed front or back tells which fabric face is out: the seams give each
 * piece the same face as that one, or the other. Placed panels whose face
 * disagrees with the seams get a warning. Returns the number of pieces moved.
 */
static int garment_initial_positions(const Object *torso,
                                     const geometry::GEO_GarmentMesh &mesh,
                                     const Span<GarmentPieceSlot> slots,
                                     const Span<GarmentPieceFace> faces,
                                     const Span<double3> body_position_m,
                                     const Span<int3> body_tris,
                                     const GarmentDocument *document,
                                     ReportList *reports,
                                     MutableSpan<double3> r_position_m)
{
  if (body_position_m.is_empty()) {
    return 0;
  }
  GarmentArmAxis right_arm;
  const bool have_arm = garment_arm_axis_get(torso, right_arm);
  auto face_of = [&](const int piece_id) -> const GarmentPieceFace * {
    for (const GarmentPieceFace &face : faces) {
      if (face.piece_id == piece_id) {
        return &face;
      }
    }
    return nullptr;
  };
  auto centre_of = [&](const GarmentPieceSlot &slot) {
    double3 sum(0.0);
    for (const int i : IndexRange(slot.offset, slot.count)) {
      sum += r_position_m[i];
    }
    return sum / double(std::max(slot.count, 1));
  };
  double2 body(0.0);
  for (const double3 &point : body_position_m) {
    body += double2(point.x, point.y);
  }
  body /= double(body_position_m.size());
  /* +1 when the placed panel's drawn face points away from the body's vertical axis. */
  auto panel_out = [&](const GarmentPieceSlot &slot) {
    float local[4][4];
    if (!garment_torso_local(torso, slot.worn, local)) {
      return 0;
    }
    const double3 centre = centre_of(slot);
    const double2 away = double2(centre.x, centre.y) - body;
    return double(local[2][0]) * away.x + double(local[2][1]) * away.y > 0.0 ? 1 : -1;
  };

  const GarmentPieceFace *reference = nullptr;
  int reference_out = 0;
  for (const GarmentPieceSlot &slot : slots) {
    const int role = garment_id_int(&slot.worn->id, "garment_role", -1);
    if (role != GARMENT_PLACE_FRONT && role != GARMENT_PLACE_BACK) {
      continue;
    }
    const GarmentPieceFace *face = face_of(slot.piece_id);
    const int out = panel_out(slot);
    if (face == nullptr || out == 0) {
      continue;
    }
    if (reference == nullptr) {
      reference = face;
      reference_out = out;
    }
    else if (face->group_piece_id == reference->group_piece_id &&
             out != face->face * reference->face * reference_out)
    {
      BKE_reportf(reports,
                  RPT_WARNING,
                  "%s is placed with the other fabric face out than its seams ask for",
                  garment_piece_label(document, slot.piece_id));
    }
  }

  int moved = 0;
  Vector<IndexRange> panels;
  for (const GarmentPieceSlot &slot : slots) {
    if (!garment_arrangement_uses_point(slot.worn) &&
        garment_id_int(&slot.worn->id, "garment_role", -1) != GARMENT_PLACE_SLEEVE)
    {
      panels.append(IndexRange(slot.offset, slot.count));
    }
  }
  if (garment_wrap_panels(
          body_position_m, body_tris, have_arm ? &right_arm : nullptr, panels, r_position_m))
  {
    moved += int(panels.size());
  }
  if (!have_arm) {
    return moved;
  }
  for (const GarmentPieceSlot &slot : slots) {
    if (garment_arrangement_uses_point(slot.worn) ||
        garment_id_int(&slot.worn->id, "garment_role", -1) != GARMENT_PLACE_SLEEVE)
    {
      continue;
    }
    const GarmentPieceFace *face = face_of(slot.piece_id);
    bool drawn_out = true;
    if (face != nullptr && reference != nullptr &&
        face->group_piece_id == reference->group_piece_id)
    {
      drawn_out = face->face * reference->face * reference_out > 0;
    }
    /* The flat copy already sits on the side of its arm. */
    const GarmentArmAxis arm = centre_of(slot).x < 0.0 ? garment_arm_axis_mirror(right_arm) :
                                                         right_arm;
    Vector<double2> rest;
    for (const int i : IndexRange(slot.offset, slot.count)) {
      rest.append(double2(mesh.vertices[i].rest_mm_x, mesh.vertices[i].rest_mm_y));
    }
    if (garment_roll_sleeve(arm, drawn_out, rest, r_position_m.slice(slot.offset, slot.count))) {
      moved++;
    }
  }
  return moved;
}

/** Gravity in the avatar's own frame, where the cloth is solved. */
static double3 garment_gravity_local(const Object *torso)
{
  const double3 fallback(0.0, 0.0, -GARMENT_GRAVITY_M_S2);
  if (torso == nullptr) {
    return fallback;
  }
  float world[4][4];
  BKE_object_where_is_calc_mat4(torso, world);
  float rotation[3][3];
  float inverse[3][3];
  copy_m3_m4(rotation, world);
  if (!invert_m3_m3(inverse, rotation)) {
    return fallback;
  }
  float down[3] = {0.0f, 0.0f, -1.0f};
  mul_m3_v3(inverse, down);
  if (normalize_v3(down) == 0.0f) {
    return fallback;
  }
  return double3(down[0], down[1], down[2]) * GARMENT_GRAVITY_M_S2;
}

static void garment_print_solve_time(const geometry::GEO_GarmentSolveReport &report)
{
  std::fprintf(stdout,
               "garment solve s assemble=%.2f linear=%.2f search=%.2f energies=%d newton=%d "
               "settle=%d/%d ldlt=%d lu=%d\n",
               report.assemble_s,
               report.linear_s,
               report.line_search_s,
               report.energy_evaluations,
               report.newton_trials,
               report.settle_accepted,
               report.settle_trials,
               report.ldlt_solves,
               report.lu_solves);
  std::fprintf(stdout,
               "garment solve linear s compress=%.2f analyze=%.2f factor=%.2f; gradient=%.2f "
               "waves=%.2f\n",
               report.compress_s,
               report.analyze_s,
               report.factor_s,
               report.gradient_s,
               report.wave_s);
  std::fflush(stdout);
}

/** What one level of GARMENT_OT_build_mesh solves from. */
enum class GarmentPDRelease : int { Immediate = 0, Ramp = 1, Supported = 2 };

struct GarmentBuildInputs {
  GarmentSolveScratch scratch;
  Vector<GarmentPieceSlot> slots;
  geometry::GEO_GarmentMesh joined;
  Vector<geometry::GEO_GarmentSeamLink> links;
  /** The seam with the smallest designed ease, which must close. */
  Vector<geometry::GEO_GarmentSeamLink> closure;
  /** The seam with the largest designed ease. */
  Vector<geometry::GEO_GarmentSeamLink> ease_links;
  Vector<GarmentSeamPolyline> seam_lines;
  /** Each sewing link as (vertex, the target it is drawn to, seam id). */
  Vector<int3> sewing_pairs;
  double pattern_ease_mm = 0.0;
  double designed_ease_mm = 0.0;
  /** Start positions, metres in the avatar frame. */
  Vector<double3> start_m;
  Vector<int> piece_of;
  Vector<double3> body_m;
  Vector<int3> body_tris;
  geometry::GEO_GarmentMaterial material;
  double3 accel_m_s2 = double3(0.0);
  geometry::GEO_GarmentNewtonStrategy strategy = geometry::GEO_GarmentNewtonStrategy::Direct;
  GarmentPDRelease pd_release = GarmentPDRelease::Immediate;
  int contact_iterations = 64;
  double support_stiffness = 100.0;
  Vector<int> support_vertices;
  /** Optional diagnostic JSONL; the build job owns and closes it. */
  FILE *diagnostic_file = nullptr;
  int start_pushed = 0;
  int start_inside = 0;
  int start_intersections = 0;
  double start_ms = 0.0;
  Vector<double> seam_ids;
  Vector<double> start_gaps_mm;
  std::string key;
  /** Set from another thread to stop the solve. */
  const bool *stop = nullptr;

  GarmentBuildInputs() = default;
  GarmentBuildInputs(const GarmentBuildInputs &) = delete;
  GarmentBuildInputs &operator=(const GarmentBuildInputs &) = delete;
};

static void garment_pd_key_options(GarmentBuildInputs &in)
{
  if (in.strategy == geometry::GEO_GarmentNewtonStrategy::Projective) {
    in.key += ":release=" + std::to_string(int(in.pd_release)) +
              ":contacts=" + std::to_string(in.contact_iterations) +
              ":support=" + std::to_string(in.support_stiffness);
  }
}

static void garment_trace_positions(FILE *file, const Span<double3> positions)
{
  std::fprintf(file, "[");
  for (const int i : positions.index_range()) {
    const double3 &p = positions[i];
    std::fprintf(file, "%s[%.12g,%.12g,%.12g]", i == 0 ? "" : ",", p.x, p.y, p.z);
  }
  std::fprintf(file, "]");
}

static void garment_trace_input(const GarmentBuildInputs &in)
{
  FILE *file = in.diagnostic_file;
  if (file == nullptr) {
    return;
  }
  std::fprintf(file, "{\"type\":\"input\",\"positions_m\":");
  garment_trace_positions(file, in.start_m);
  std::fprintf(file, ",\"rest_m\":[");
  for (const int i : in.joined.vertices.index_range()) {
    const auto &v = in.joined.vertices[i];
    std::fprintf(file,
                 "%s[%.12g,%.12g]",
                 i == 0 ? "" : ",",
                 geometry::GEO_garment_mm_to_m(v.rest_mm_x),
                 geometry::GEO_garment_mm_to_m(v.rest_mm_y));
  }
  std::fprintf(file, "],\"mass_kg\":[");
  for (const int i : in.joined.vertices.index_range()) {
    std::fprintf(file, "%s%.12g", i == 0 ? "" : ",", in.joined.vertices[i].mass_kg);
  }
  std::fprintf(file,
               "],\"material\":{\"warp_n_per_m\":%.12g,\"weft_n_per_m\":%.12g,"
               "\"shear_n_per_m\":%.12g,\"bend_n_m\":%.12g}",
               in.material.warp_n_per_m,
               in.material.weft_n_per_m,
               in.material.shear_n_per_m,
               in.material.bend_n_m);
  std::fprintf(file, ",\"body_m\":");
  garment_trace_positions(file, in.body_m);
  std::fprintf(file, ",\"body_triangles\":[");
  for (const int i : in.body_tris.index_range()) {
    const int3 &t = in.body_tris[i];
    std::fprintf(file, "%s[%d,%d,%d]", i == 0 ? "" : ",", t.x, t.y, t.z);
  }
  std::fprintf(file, "],\"triangles\":[");
  for (const int i : in.joined.triangles.index_range()) {
    const auto &t = in.joined.triangles[i];
    std::fprintf(file, "%s[%d,%d,%d]", i == 0 ? "" : ",", t.v0, t.v1, t.v2);
  }
  std::fprintf(file, "],\"triangle_warp\":[");
  for (const int i : in.joined.triangles.index_range()) {
    const auto &t = in.joined.triangles[i];
    std::fprintf(file, "%s[%.12g,%.12g]", i == 0 ? "" : ",", t.warp_x, t.warp_y);
  }
  std::fprintf(file, "],\"piece\":[");
  for (const int i : in.piece_of.index_range()) {
    std::fprintf(file, "%s%d", i == 0 ? "" : ",", in.piece_of[i]);
  }
  std::fprintf(file, "],\"links\":[");
  for (const int i : in.links.index_range()) {
    const auto &s = in.links[i];
    std::fprintf(file,
                 "%s[%d,%d,%d,%.12g,%d]",
                 i == 0 ? "" : ",",
                 s.vertex,
                 s.target0,
                 s.target1,
                 s.target_u,
                 s.seam_id);
  }
  std::fprintf(file, "],\"support_vertices\":[");
  for (const int i : in.support_vertices.index_range()) {
    std::fprintf(file, "%s%d", i == 0 ? "" : ",", in.support_vertices[i]);
  }
  std::fprintf(file, "]}\n");
  std::fflush(file);
}

/** One Newton solve of the joined garment from #start, with #links as they are. */
static geometry::GEO_GarmentSolveReport garment_solve_once(
    const GarmentBuildInputs &in,
    const Span<geometry::GEO_GarmentSeamLink> links,
    const Span<double3> start,
    const int max_iterations,
    Vector<double3> &r_solved,
    const double load_scale = 1.0,
    const Span<geometry::GEO_GarmentSoftAnchor> anchors = {})
{
  const Vector<int> pins;
  geometry::GEO_GarmentSolveInput input;
  input.mesh = &in.joined;
  input.material = in.material;
  input.grain_rad = 0.0;
  input.triangle_grain = true;
  input.accel_m_s2 = in.accel_m_s2 * load_scale;
  input.settings.max_iterations = max_iterations;
  input.settings.dt_s = 0.02;
  input.settings.projective_contact_iterations = in.contact_iterations;
  /* A garment on a body almost never takes the flat-sheet settle step. */
  input.settings.settle_search = false;
  /* The legacy inexact solve let the closing seam drag the shoulder 67 mm into
   * the body, past the reach of the contact penalty, and a full Newton step
   * carried the sleeve through the arm. Exact steps of at most 20 mm do neither.
   * Crossing-count guards refuse every step that closes this tee's seams. */
  input.settings.strategy = in.strategy;
  input.settings.max_step_m = GARMENT_MAX_STEP_M;
  input.seam_links = links;
  input.soft_anchors = anchors;
  input.pin_xyz = pins;
  input.initial_position_m = start;
  input.vertex_piece = in.piece_of;
  input.body_position_m = in.body_m;
  input.body_triangles = in.body_tris;
  input.body_clearance_m = GARMENT_BODY_CLEARANCE_M;
  input.stop = in.stop;
  const geometry::GEO_GarmentSolveReport report = geometry::GEO_garment_solve(input, r_solved);
  garment_print_solve_time(report);
  if (in.diagnostic_file != nullptr) {
    FILE *file = in.diagnostic_file;
    double support_sum = 0.0;
    for (const auto &anchor : anchors) {
      support_sum += anchor.stiffness_n_per_m;
    }
    std::fprintf(file,
                 "{\"type\":\"solve\",\"load\":%.6g,\"support_sum_n_m\":%.6g,"
                 "\"iterations\":%d,\"converged\":%s,\"%s\":%.12g,"
                 "\"contact_residual_m\":%.12g,\"local_residual_m\":%.12g,"
                 "\"membrane_j\":%.12g,\"seconds\":%.8g,\"positions_m\":",
                 load_scale,
                 support_sum,
                 report.iterations,
                 report.converged ? "true" : "false",
                 in.strategy == geometry::GEO_GarmentNewtonStrategy::Direct ? "force_residual_n" :
                                                                            "motion_m",
                 report.residual,
                 report.contact_residual_m,
                 report.local_residual_m,
                 report.energy,
                 report.linear_s);
    garment_trace_positions(file, r_solved);
    std::fprintf(file, "}\n");
    std::fflush(file);
  }
  return report;
}

static bool garment_positions_finite(const Span<double3> positions, const int64_t size)
{
  if (positions.size() != size) {
    return false;
  }
  for (const double3 &position : positions) {
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
      return false;
    }
  }
  return true;
}

/**
 * Closing solves from #current: every seam at rest length 0 and
 * #GARMENT_SEAM_STIFFNESS. After #min_rounds, rounds stop once the shoulder
 * and the ease seam are inside their limits, or when a round no longer closes
 * the shoulder.
 */
static bool garment_relaxation_solver(const geometry::GEO_GarmentNewtonStrategy strategy)
{
  return strategy == geometry::GEO_GarmentNewtonStrategy::Projective ||
         strategy == geometry::GEO_GarmentNewtonStrategy::XPBD;
}

static bool garment_close_seams(const GarmentBuildInputs &in,
                                const int min_rounds,
                                Vector<double3> &current,
                                int &r_iterations,
                                const int max_iterations = 64,
                                const double load_scale = 1.0)
{
  const bool iterative = garment_relaxation_solver(in.strategy);
  bool converged = false;
  Vector<geometry::GEO_GarmentSeamLink> closed_links = in.links;
  for (geometry::GEO_GarmentSeamLink &link : closed_links) {
    link.stiffness_n_per_m = GARMENT_SEAM_STIFFNESS;
    link.rest_m = 0.0;
  }
  for (int round = 0; round < 3; round++) {
    const double shoulder_now = geometry::GEO_garment_seam_gap(current, in.closure);
    const double ease_now = geometry::GEO_garment_seam_gap(current, in.ease_links);
    const double all_now = geometry::GEO_garment_seam_gap(current, closed_links);
    const bool closed = iterative ? all_now <= 0.001 && converged :
                                    shoulder_now <= GARMENT_SHOULDER_GAP_M &&
                                        ease_now <= GARMENT_SEAM_GAP_M;
    if (round >= min_rounds && closed) {
      break;
    }
    Vector<double3> solved;
    const geometry::GEO_GarmentSolveReport report = garment_solve_once(
        in, closed_links, current, max_iterations, solved, load_scale);
    r_iterations += report.iterations;
    if (report.cancelled || !garment_positions_finite(solved, current.size())) {
      return false;
    }
    const double moved = geometry::GEO_garment_seam_gap(solved, in.closure);
    converged = report.converged;
    current = solved;
    std::fprintf(stdout,
                 "garment form t=1.00 shoulder_mm=%.3f iterations=%d all_gap_mm=%.3f "
                 "motion_mm=%.3f converged=%d load=%.1f\n",
                 moved * 1000.0,
                 report.iterations,
                 geometry::GEO_garment_seam_gap(current, closed_links) * 1000.0,
                 report.residual * 1000.0,
                 converged,
                 load_scale);
    std::fflush(stdout);
    if (!iterative && round + 1 >= min_rounds && !(moved < shoulder_now - 1.0e-4)) {
      break;
    }
  }
  return !iterative ||
         (converged && geometry::GEO_garment_seam_gap(current, closed_links) <= 0.001);
}

/** Timed loading schedules share a 192-step maximum with immediate release.
 * Intermediate loads may still be moving. The final state must converge with
 * full gravity and no supports; passing a supported state never passes the build. */
static bool garment_release_pd(const GarmentBuildInputs &in,
                               Vector<double3> &current,
                               int &r_iterations)
{
  if (in.pd_release == GarmentPDRelease::Immediate) {
    return garment_close_seams(in, 1, current, r_iterations);
  }
  Vector<geometry::GEO_GarmentSeamLink> links = in.links;
  for (auto &link : links) {
    link.rest_m = 0.0;
    link.stiffness_n_per_m = GARMENT_SEAM_STIFFNESS;
  }
  Vector<geometry::GEO_GarmentSoftAnchor> anchors;
  if (in.pd_release == GarmentPDRelease::Supported) {
    for (const int vertex : in.support_vertices) {
      anchors.append({vertex, current[vertex], in.support_stiffness});
    }
  }
  for (int stage = 1; stage <= 3; stage++) {
    const double load = 0.25 * stage;
    const double support = stage == 1 ? 1.0 : (stage == 2 ? 0.5 : 0.25);
    for (auto &anchor : anchors) {
      anchor.stiffness_n_per_m = in.support_stiffness * support;
    }
    Vector<double3> solved;
    const auto report = garment_solve_once(in, links, current, 32, solved, load, anchors);
    r_iterations += report.iterations;
    if (report.cancelled || !garment_positions_finite(solved, current.size())) {
      return false;
    }
    current = std::move(solved);
    const double gap = geometry::GEO_garment_seam_gap(current, links);
    std::fprintf(stdout,
                 "garment release load=%.2f supports=%d stiffness=%.3g gap_mm=%.3f "
                 "motion_mm=%.3f contact_mm=%.6f converged=%d\n",
                 load,
                 int(anchors.size()),
                 anchors.is_empty() ? 0.0 : anchors[0].stiffness_n_per_m,
                 gap * 1000.0,
                 report.residual * 1000.0,
                 report.contact_residual_m * 1000.0,
                 report.converged);
    std::fflush(stdout);
    if (gap > 0.001) {
      return false;
    }
  }
  /* Do not carry zero-weight anchors into the final solve or its cache. */
  anchors.clear();
  return garment_close_seams(in, 1, current, r_iterations, 32, 1.0);
}

/** The last snapshot closes the shoulder and holds the ease, and the middle one is between. */
static bool garment_check_snapshots(const GarmentBuildInputs &in,
                                    const Span<Vector<double3>> snapshots,
                                    const int iterations,
                                    char *r_message,
                                    const size_t message_len)
{
  if (snapshots.size() != GARMENT_FORM_COUNT) {
    BLI_snprintf(r_message, message_len, "Garment solve failed");
    return false;
  }
  const int mid = GARMENT_FORM_COUNT / 2;
  const double gap0 = geometry::GEO_garment_seam_gap(snapshots[0], in.closure);
  const double gap_mid = geometry::GEO_garment_seam_gap(snapshots[mid], in.closure);
  const double gap1 = geometry::GEO_garment_seam_gap(snapshots.last(), in.closure);
  const double ease_gap = geometry::GEO_garment_seam_gap(snapshots.last(), in.ease_links);
  if (!(gap_mid < gap0 - 0.001) || !(gap1 <= gap_mid + 1.0e-4) ||
      !(gap1 <= GARMENT_SHOULDER_GAP_M) || !(ease_gap <= GARMENT_SEAM_GAP_M))
  {
    BLI_snprintf(r_message,
                 message_len,
                 "Sew failed. Shoulder mm %.3f -> %.3f -> %.3f, ease gap %.3f mm, iterations %d",
                 gap0 * 1000.0,
                 gap_mid * 1000.0,
                 gap1 * 1000.0,
                 ease_gap * 1000.0,
                 iterations);
    return false;
  }
  if (garment_relaxation_solver(in.strategy)) {
    const int intersections = garment_body_face_intersections(
        in.body_m, in.body_tris, in.joined, snapshots.last());
    if (intersections > 0) {
      BLI_snprintf(r_message,
                   message_len,
                   "Solved cloth intersects the body: %d triangle pairs",
                   intersections);
      return false;
    }
  }
  return true;
}

/**
 * Snapshots from an open seam to the closed seam. Each solved stage shortens
 * the seam rest length and raises the seam stiffness. Positions are copied
 * forward as the next initial guess. They are not mixed.
 */
static bool garment_solve_form_snapshots(const GarmentBuildInputs &in,
                                         const int focus_seam,
                                         Vector<Vector<double3>> &r_snapshots,
                                         int &r_iterations,
                                         char *r_message,
                                         const size_t message_len)
{
  r_snapshots.clear();
  r_iterations = 0;
  if (in.start_m.size() != in.joined.vertices.size() || in.links.is_empty() ||
      in.closure.is_empty())
  {
    BLI_snprintf(r_message, message_len, "Garment solve failed");
    return false;
  }
  Vector<double> open_gap;
  open_gap.reserve(in.links.size());
  for (const geometry::GEO_GarmentSeamLink &link : in.links) {
    open_gap.append(
        geometry::GEO_garment_seam_gap(in.start_m, Span<geometry::GEO_GarmentSeamLink>(&link, 1)));
  }
  Vector<double3> current;
  current.extend(in.start_m);
  r_snapshots.append(current);
  const double open_shoulder = geometry::GEO_garment_seam_gap(current, in.closure);
  std::fprintf(
      stdout, "garment form t=0.00 shoulder_mm=%.3f iterations=0\n", open_shoulder * 1000.0);
  std::fflush(stdout);

  for (int stage = 1; stage < GARMENT_FORM_COUNT; stage++) {
    const double progress = double(stage) / double(GARMENT_FORM_COUNT - 1);
    const bool closing = stage + 1 == GARMENT_FORM_COUNT;
    /* Each stage shortens the gap. The closed spring is the cloth stiffness,
     * not a weld, so a fold can run through the seam. */
    const double stiff = progress * GARMENT_SEAM_STIFFNESS;
    Vector<geometry::GEO_GarmentSeamLink> stage_links = in.links;
    for (int i = 0; i < stage_links.size(); i++) {
      stage_links[i].stiffness_n_per_m = stiff;
      stage_links[i].rest_m = (1.0 - progress) * open_gap[i];
      if (closing || (focus_seam > 0 && stage_links[i].seam_id == focus_seam)) {
        stage_links[i].stiffness_n_per_m = GARMENT_SEAM_STIFFNESS;
        stage_links[i].rest_m = 0.0;
      }
    }
    Vector<double3> solved;
    /* Open panels have no shoulder support yet. Sew in the placed pose, then
     * release the garment under its full weight after every seam is closed. */
    const bool iterative = garment_relaxation_solver(in.strategy);
    const geometry::GEO_GarmentSolveReport report = garment_solve_once(
        in,
        stage_links,
        current,
        garment_form_iteration_cap(stage),
        solved,
        iterative ? 0.0 : 1.0);
    r_iterations += report.iterations;
    if (report.cancelled) {
      BLI_snprintf(r_message, message_len, "Cancelled");
      return false;
    }
    if (!garment_positions_finite(solved, current.size())) {
      BLI_snprintf(r_message, message_len, "Garment solve failed");
      return false;
    }
    current = solved;
    r_snapshots.append(current);
    const double shoulder = geometry::GEO_garment_seam_gap(current, in.closure);
    std::fprintf(stdout,
                 "garment form t=%.2f shoulder_mm=%.3f iterations=%d\n",
                 progress,
                 shoulder * 1000.0,
                 report.iterations);
    std::fflush(stdout);
  }
  if (garment_relaxation_solver(in.strategy) &&
      !garment_close_seams(in, 0, current, r_iterations, 64, 0.0))
  {
    BLI_snprintf(r_message,
                 message_len,
                 "Sewing did not settle before gravity release. Max seam gap %.3f mm",
                 geometry::GEO_garment_seam_gap(current, in.links) * 1000.0);
    return false;
  }
  if (garment_relaxation_solver(in.strategy)) {
    /* Outside vertices do not imply an outside cloth face. Reject a sewn state
     * that has already crossed the body before releasing any gravity or support.
     * This endpoint gate is not a continuous collision response. */
    const int intersections = garment_body_face_intersections(
        in.body_m, in.body_tris, in.joined, current);
    if (in.diagnostic_file != nullptr) {
      std::fprintf(in.diagnostic_file,
                   "{\"type\":\"sewn_body_check\",\"triangle_pairs\":%d}\n",
                   intersections);
      std::fflush(in.diagnostic_file);
    }
    if (intersections > 0) {
      BLI_snprintf(r_message,
                   message_len,
                   "Sewn cloth intersects the body before gravity release: %d triangle pairs",
                   intersections);
      return false;
    }
  }
  /* The last snapshot stays the closed seam. Extra iterations do not add frames. */
  const bool release_ok = in.strategy == geometry::GEO_GarmentNewtonStrategy::Projective ?
                              garment_release_pd(in, current, r_iterations) :
                              garment_close_seams(in, 0, current, r_iterations);
  if (!release_ok) {
    if (garment_relaxation_solver(in.strategy)) {
      BLI_snprintf(r_message,
                   message_len,
                   "Gravity release did not settle. Max seam gap %.3f mm",
                   geometry::GEO_garment_seam_gap(current, in.links) * 1000.0);
    }
    else {
      BLI_snprintf(r_message, message_len, "Garment solve failed");
    }
    return false;
  }
  r_snapshots.last() = current;
  return garment_check_snapshots(in, r_snapshots, r_iterations, r_message, message_len);
}

/**
 * Resew from a stored result: the earlier snapshots stay, and the last one is
 * closed again from where it was instead of from the flat pieces.
 */
static bool garment_resew_warm(const GarmentBuildInputs &in,
                               const int focus_seam,
                               const int max_iterations,
                               Vector<Vector<double3>> &r_snapshots,
                               int &r_iterations,
                               char *r_message,
                               const size_t message_len)
{
  r_iterations = 0;
  if (r_snapshots.is_empty() || r_snapshots.last().size() != in.joined.vertices.size()) {
    BLI_snprintf(r_message, message_len, "Garment solve failed");
    return false;
  }
  Vector<geometry::GEO_GarmentSeamLink> own;
  for (const geometry::GEO_GarmentSeamLink &link : in.links) {
    if (link.seam_id == focus_seam) {
      own.append(link);
    }
  }
  Vector<double3> current = r_snapshots.last();
  const double before = geometry::GEO_garment_seam_gap(current, own);
  if (!garment_close_seams(in, 1, current, r_iterations, max_iterations)) {
    BLI_snprintf(r_message, message_len, "Garment solve failed");
    return false;
  }
  r_snapshots.last() = current;
  std::fprintf(stdout,
               "garment resew seam=%d gap_mm=%.3f -> %.3f iterations=%d\n",
               focus_seam,
               before * 1000.0,
               geometry::GEO_garment_seam_gap(current, own) * 1000.0,
               r_iterations);
  std::fflush(stdout);
  return garment_check_snapshots(in, r_snapshots, r_iterations, r_message, message_len);
}

static bool garment_write_form_attributes(Mesh *mesh,
                                          const Span<Vector<double3>> snapshots_m,
                                          const geometry::GEO_GarmentMesh &joined,
                                          const Span<int> piece_of)
{
  if (mesh == nullptr || snapshots_m.is_empty() ||
      int(joined.vertices.size()) != mesh->verts_num || int(piece_of.size()) != mesh->verts_num)
  {
    return false;
  }
  bke::MutableAttributeAccessor attributes = mesh->attributes_for_write();
  for (int stage = 0; stage < snapshots_m.size(); stage++) {
    if (int(snapshots_m[stage].size()) != mesh->verts_num) {
      return false;
    }
    char name[32];
    SNPRINTF(name, "garment_form_%d", stage);
    bke::SpanAttributeWriter<float3> snap = attributes.lookup_or_add_for_write_only_span<float3>(
        name, bke::AttrDomain::Point);
    if (snap.span.size() != mesh->verts_num) {
      snap.finish();
      return false;
    }
    for (int i = 0; i < mesh->verts_num; i++) {
      const double3 &position = snapshots_m[stage][i];
      snap.span[i] = float3(float(geometry::GEO_garment_m_to_mm(position.x)),
                            float(geometry::GEO_garment_m_to_mm(position.y)),
                            float(geometry::GEO_garment_m_to_mm(position.z)));
    }
    snap.finish();
  }
  bke::SpanAttributeWriter<float2> pattern = attributes.lookup_or_add_for_write_only_span<float2>(
      "garment_pattern_mm", bke::AttrDomain::Point);
  bke::SpanAttributeWriter<int> piece = attributes.lookup_or_add_for_write_only_span<int>(
      "garment_piece", bke::AttrDomain::Point);
  if (pattern.span.size() != mesh->verts_num || piece.span.size() != mesh->verts_num) {
    pattern.finish();
    piece.finish();
    return false;
  }
  for (int i = 0; i < mesh->verts_num; i++) {
    pattern.span[i] = float2(float(joined.vertices[i].rest_mm_x),
                             float(joined.vertices[i].rest_mm_y));
    piece.span[i] = piece_of[i];
  }
  pattern.finish();
  piece.finish();
  /* Show the last snapshot. A single snapshot has nothing to scrub. */
  const int count = int(snapshots_m.size());
  if (count < 2) {
    MutableSpan<float3> positions = mesh->vert_positions_for_write();
    for (const int i : positions.index_range()) {
      const double3 &position = snapshots_m[0][i];
      positions[i] = float3(float(geometry::GEO_garment_m_to_mm(position.x)),
                            float(geometry::GEO_garment_m_to_mm(position.y)),
                            float(geometry::GEO_garment_m_to_mm(position.z)));
    }
    mesh->tag_positions_changed();
    return true;
  }
  return garment_apply_form_snapshot(mesh, 1.0f, count);
}

Object *garment_preview_object(Main *bmain)
{
  if (bmain == nullptr) {
    return nullptr;
  }
  for (Object &object : bmain->objects) {
    if (object.type == OB_MESH && garment_id_int(&object.id, "garment_preview_mesh", 0) == 1) {
      return &object;
    }
  }
  return nullptr;
}

/**
 * Turn faces whose solved normal points into the body. The pattern winding is
 * kept through the solve, so a back panel or a mirrored sleeve stays inside-out
 * and shows up as a flipped strip along the seam.
 */
static void garment_face_outward(Mesh *mesh,
                                 const Span<double3> body_m,
                                 const Span<int3> body_tris)
{
  if (mesh == nullptr || body_m.is_empty() || body_tris.is_empty() || mesh->faces_num <= 0) {
    return;
  }
  Vector<float3> verts;
  verts.reserve(body_m.size());
  for (const double3 &point : body_m) {
    verts.append(float3(float(geometry::GEO_garment_m_to_mm(point.x)),
                        float(geometry::GEO_garment_m_to_mm(point.y)),
                        float(geometry::GEO_garment_m_to_mm(point.z))));
  }
  BVHTree *tree = BLI_bvhtree_new(int(body_tris.size()), 0.0f, 4, 6);
  for (const int i : body_tris.index_range()) {
    const int3 &tri = body_tris[i];
    if (tri.x < 0 || tri.y < 0 || tri.z < 0 || tri.x >= verts.size() || tri.y >= verts.size() ||
        tri.z >= verts.size())
    {
      continue;
    }
    const float co[3][3] = {{verts[tri.x].x, verts[tri.x].y, verts[tri.x].z},
                            {verts[tri.y].x, verts[tri.y].y, verts[tri.y].z},
                            {verts[tri.z].x, verts[tri.z].y, verts[tri.z].z}};
    BLI_bvhtree_insert(tree, i, &co[0][0], 3);
  }
  BLI_bvhtree_balance(tree);

  struct Query {
    Span<float3> verts;
    Span<int3> tris;
  };
  Query query{verts, body_tris};
  auto nearest_normal =
      [](void *userdata, const int index, const float co[3], BVHTreeNearest *nearest) {
        const Query &body = *static_cast<const Query *>(userdata);
        const int3 &tri = body.tris[index];
        float closest[3];
        closest_on_tri_to_point_v3(
            closest, co, body.verts[tri.x], body.verts[tri.y], body.verts[tri.z]);
        const float dist_sq = len_squared_v3v3(co, closest);
        if (dist_sq < nearest->dist_sq) {
          nearest->index = index;
          nearest->dist_sq = dist_sq;
          copy_v3_v3(nearest->co, closest);
          normal_tri_v3(nearest->no, body.verts[tri.x], body.verts[tri.y], body.verts[tri.z]);
        }
      };

  const Span<float3> positions = mesh->vert_positions();
  MutableSpan<int> corners = mesh->corner_verts_for_write();
  int flipped = 0;
  for (int face = 0; face < mesh->faces_num; face++) {
    const int i0 = corners[face * 3];
    const int i1 = corners[face * 3 + 1];
    const int i2 = corners[face * 3 + 2];
    if (i0 < 0 || i1 < 0 || i2 < 0 || i0 >= positions.size() || i1 >= positions.size() ||
        i2 >= positions.size())
    {
      continue;
    }
    float normal[3];
    normal_tri_v3(normal, positions[i0], positions[i1], positions[i2]);
    if (len_squared_v3(normal) < 1.0e-12f) {
      continue;
    }
    const float centre[3] = {
        (positions[i0].x + positions[i1].x + positions[i2].x) / 3.0f,
        (positions[i0].y + positions[i1].y + positions[i2].y) / 3.0f,
        (positions[i0].z + positions[i1].z + positions[i2].z) / 3.0f,
    };
    BVHTreeNearest nearest;
    nearest.index = -1;
    nearest.dist_sq = FLT_MAX;
    BLI_bvhtree_find_nearest(tree, centre, &nearest, nearest_normal, &query);
    if (nearest.index < 0) {
      continue;
    }
    if (dot_v3v3(normal, nearest.no) < 0.0f) {
      std::swap(corners[face * 3 + 1], corners[face * 3 + 2]);
      flipped++;
    }
  }
  BLI_bvhtree_free(tree);
  if (flipped > 0) {
    std::fprintf(stdout, "garment faces flipped outward: %d\n", flipped);
    std::fflush(stdout);
  }
}

static Mesh *garment_display_mesh(const geometry::GEO_GarmentMesh &joined,
                                  const Span<double3> solved,
                                  const Span<geometry::GEO_GarmentSeamLink> closure,
                                  const Span<double3> body_m,
                                  const Span<int3> body_tris)
{
  const int verts_num = int(solved.size());
  const int faces_num = int(joined.triangles.size());
  if (verts_num <= 0 || faces_num <= 0 || joined.vertices.size() != verts_num) {
    return nullptr;
  }
  for (const geometry::GEO_GarmentMeshTriangle &tri : joined.triangles) {
    if (tri.v0 < 0 || tri.v1 < 0 || tri.v2 < 0 || tri.v0 >= verts_num || tri.v1 >= verts_num ||
        tri.v2 >= verts_num)
    {
      return nullptr;
    }
  }
  Mesh *mesh = BKE_mesh_new_nomain(verts_num, 0, faces_num, faces_num * 3);
  MutableSpan<float3> positions = mesh->vert_positions_for_write();
  for (int i = 0; i < verts_num; i++) {
    positions[i] = float3(float(geometry::GEO_garment_m_to_mm(solved[i].x)),
                          float(geometry::GEO_garment_m_to_mm(solved[i].y)),
                          float(geometry::GEO_garment_m_to_mm(solved[i].z)));
  }
  MutableSpan<int> offsets = mesh->face_offsets_for_write();
  MutableSpan<int> corners = mesh->corner_verts_for_write();
  for (int face = 0; face < faces_num; face++) {
    const geometry::GEO_GarmentMeshTriangle &tri = joined.triangles[face];
    offsets[face] = face * 3;
    corners[face * 3] = tri.v0;
    corners[face * 3 + 1] = tri.v1;
    corners[face * 3 + 2] = tri.v2;
  }
  offsets[faces_num] = faces_num * 3;

  bke::MutableAttributeAccessor attributes = mesh->attributes_for_write();
  bke::SpanAttributeWriter<int> shoulder = attributes.lookup_or_add_for_write_only_span<int>(
      "garment_shoulder", bke::AttrDomain::Point);
  bke::SpanAttributeWriter<int> target0 = attributes.lookup_or_add_for_write_only_span<int>(
      "garment_seam_target0", bke::AttrDomain::Point);
  bke::SpanAttributeWriter<int> target1 = attributes.lookup_or_add_for_write_only_span<int>(
      "garment_seam_target1", bke::AttrDomain::Point);
  bke::SpanAttributeWriter<float> target_u = attributes.lookup_or_add_for_write_only_span<float>(
      "garment_seam_u", bke::AttrDomain::Point);
  shoulder.span.fill(0);
  target0.span.fill(-1);
  target1.span.fill(-1);
  target_u.span.fill(0.0f);
  for (const geometry::GEO_GarmentSeamLink &link : closure) {
    if (link.vertex < 0 || link.vertex >= verts_num) {
      continue;
    }
    shoulder.span[link.vertex] = 1;
    target0.span[link.vertex] = link.target0;
    target1.span[link.vertex] = link.target1;
    target_u.span[link.vertex] = float(link.target_u);
    auto mark_b = [&](int index) {
      if (index < 0 || index >= verts_num || shoulder.span[index] != 0) {
        return;
      }
      shoulder.span[index] = 2;
    };
    mark_b(link.target0);
    mark_b(link.target1);
  }
  shoulder.finish();
  target0.finish();
  target1.finish();
  target_u.finish();
  garment_face_outward(mesh, body_m, body_tris);
  bke::mesh_calc_edges(*mesh, false, false);
  bke::mesh_smooth_set(*mesh, true);
  mesh->tag_positions_changed();
  mesh->tag_overlapping_none();
  return mesh;
}

static void garment_tag_seam_edges(Mesh *mesh, const Span<int> seam_vertices)
{
  if (mesh == nullptr || mesh->edges_num <= 0 || mesh->verts_num <= 0) {
    return;
  }
  const Span<int2> edges = mesh->edges();
  if (edges.is_empty()) {
    return;
  }
  Array<char> on_seam(mesh->verts_num, 0);
  for (const int index : seam_vertices) {
    if (index >= 0 && index < on_seam.size()) {
      on_seam[index] = 1;
    }
  }
  Array<int> users(edges.size(), 0);
  for (const int edge : mesh->corner_edges()) {
    if (edge >= 0 && edge < users.size()) {
      users[edge]++;
    }
  }
  bke::MutableAttributeAccessor attributes = mesh->attributes_for_write();
  bke::SpanAttributeWriter<bool> seam = attributes.lookup_or_add_for_write_only_span<bool>(
      "garment_seam_edge", bke::AttrDomain::Edge);
  if (seam.span.size() != edges.size()) {
    seam.finish();
    return;
  }
  for (int i = 0; i < edges.size(); i++) {
    const int2 edge = edges[i];
    const bool both = edge.x >= 0 && edge.y >= 0 && edge.x < on_seam.size() &&
                      edge.y < on_seam.size() && on_seam[edge.x] != 0 && on_seam[edge.y] != 0;
    seam.span[i] = users[i] == 1 && both;
  }
  seam.finish();
}

static void garment_apply_seam_crease(Mesh *mesh, const bool show)
{
  if (mesh == nullptr) {
    return;
  }
  bke::MutableAttributeAccessor attributes = mesh->attributes_for_write();
  if (!show || mesh->edges_num <= 0) {
    attributes.remove("sharp_edge");
    return;
  }
  const bke::AttributeReader<bool> seam = attributes.lookup<bool>("garment_seam_edge");
  if (!seam || seam.domain != bke::AttrDomain::Edge || seam.varray.size() != mesh->edges_num) {
    attributes.remove("sharp_edge");
    return;
  }
  bke::SpanAttributeWriter<bool> sharp = attributes.lookup_or_add_for_write_only_span<bool>(
      "sharp_edge", bke::AttrDomain::Edge);
  if (sharp.span.size() != mesh->edges_num) {
    sharp.finish();
    attributes.remove("sharp_edge");
    return;
  }
  const VArraySpan<bool> seam_edges(seam.varray);
  for (int i = 0; i < mesh->edges_num; i++) {
    sharp.span[i] = seam_edges[i];
  }
  sharp.finish();
}

/**
 * Files from before the seams were drawn by the overlay kept them as curve
 * objects. Remove them when a new preview is written.
 */
static void garment_delete_legacy_seam_curves(Main *bmain)
{
  Vector<Object *> previous;
  for (Object &object : bmain->objects) {
    if (garment_id_int(&object.id, "garment_seam_line", 0) == 1) {
      previous.append(&object);
    }
  }
  for (Object *object : previous) {
    Curve *old_curve = (object->type == OB_CURVES_LEGACY) ?
                           reinterpret_cast<Curve *>(object->data) :
                           nullptr;
    BKE_id_delete(bmain, object);
    if (old_curve != nullptr && old_curve->id.us == 0) {
      BKE_id_delete(bmain, old_curve);
    }
  }
}

static void garment_append_sewing_pair(Vector<int3> &pairs,
                                       const geometry::GEO_GarmentSeamLink &link)
{
  if (link.vertex < 0 || link.target0 < 0) {
    return;
  }
  const int other = (link.target1 >= 0 && link.target_u >= 0.5) ? link.target1 : link.target0;
  pairs.append(int3(link.vertex, other, link.seam_id));
}

/** Write the seam polylines and sewing pairs the 3D overlay draws, see #GARMENT_SEAM_LINES_PROP.
 */
static void garment_store_seam_overlay(Object *preview,
                                       const Span<GarmentSeamPolyline> lines,
                                       const Span<int3> pairs,
                                       const Span<geometry::GEO_GarmentSeamLink> links)
{
  Vector<double> link_values;
  for (const geometry::GEO_GarmentSeamLink &link : links) {
    link_values.extend({double(link.vertex),
                        double(link.target0),
                        double(link.target1),
                        link.target_u,
                        double(link.seam_id)});
  }
  IDP_ReplaceInGroup(
      IDP_EnsureProperties(&preview->id),
      bke::idprop::create(GARMENT_SEAM_LINKS_PROP, link_values.as_span()).release());
  Vector<int> packed;
  for (const GarmentSeamPolyline &line : lines) {
    packed.append(line.seam_id);
    packed.append(line.side);
    packed.append(int(line.verts.size()));
    packed.extend(line.verts);
  }
  Vector<int> pair_values;
  for (const int3 &pair : pairs) {
    pair_values.extend({pair.x, pair.y, pair.z});
  }
  IDProperty *group = IDP_EnsureProperties(&preview->id);
  IDP_ReplaceInGroup(group,
                     bke::idprop::create(GARMENT_SEAM_LINES_PROP, packed.as_span()).release());
  IDP_ReplaceInGroup(
      group, bke::idprop::create(GARMENT_SEWING_PAIRS_PROP, pair_values.as_span()).release());
}

static void garment_discard_object(Main *bmain, Object *object)
{
  if (bmain == nullptr || object == nullptr) {
    return;
  }
  ID *data = static_cast<ID *>(object->data);
  BKE_id_delete(bmain, object);
  if (data != nullptr && data->us == 0) {
    BKE_id_delete(bmain, data);
  }
}

/**
 * Until the new preview is committed, a cancel or a failed solve drops every
 * object this attempt added and writes the previous preview vertices back.
 */
struct GarmentBuildRollback {
  Main *bmain = nullptr;
  Vector<Object *> objects;
  Object *preview = nullptr;
  Mesh *mesh = nullptr;
  Vector<float3> positions;
  bool committed = false;

  void capture(Main *main)
  {
    bmain = main;
    if (bmain == nullptr) {
      return;
    }
    for (Object &object : bmain->objects) {
      objects.append(&object);
      if (preview == nullptr && object.type == OB_MESH &&
          garment_id_int(&object.id, "garment_preview_mesh", 0) == 1)
      {
        preview = &object;
      }
    }
    if (preview != nullptr && preview->data != nullptr) {
      mesh = reinterpret_cast<Mesh *>(preview->data);
      positions.extend(mesh->vert_positions());
    }
  }

  void commit()
  {
    committed = true;
  }

  ~GarmentBuildRollback()
  {
    if (committed || bmain == nullptr) {
      return;
    }
    Vector<Object *> extra;
    for (Object &object : bmain->objects) {
      if (!objects.contains(&object)) {
        extra.append(&object);
      }
    }
    for (Object *object : extra) {
      garment_discard_object(bmain, object);
    }
    if (!extra.is_empty()) {
      DEG_relations_tag_update(bmain);
    }
    bool alive = false;
    for (Object &object : bmain->objects) {
      if (&object == preview) {
        alive = true;
        break;
      }
    }
    if (!alive || preview == nullptr || mesh == nullptr || preview->type != OB_MESH ||
        reinterpret_cast<Mesh *>(preview->data) != mesh || mesh->verts_num != positions.size())
    {
      return;
    }
    const Span<float3> current = mesh->vert_positions();
    for (int i = 0; i < positions.size(); i++) {
      const float3 &got = current[i];
      const float3 &want = positions[i];
      if (got.x != want.x || got.y != want.y || got.z != want.z) {
        MutableSpan<float3> dst = mesh->vert_positions_for_write();
        for (int j = 0; j < positions.size(); j++) {
          dst[j] = positions[j];
        }
        mesh->tag_positions_changed();
        return;
      }
    }
  }
};

static double garment_level_edge_mm(const int level)
{
  return level == GARMENT_LEVEL_FINE ? GARMENT_FINE_EDGE_MM : GARMENT_COARSE_EDGE_MM;
}

/**
 * Read the document and the avatar into what one level solves from: the joined
 * reference mesh at #edge_mm, the seam links, and the start positions on the body.
 * Reports and returns false when the pieces or seams cannot be built.
 */
static bool garment_build_inputs(
    Main *bmain, Scene *scene, const int level, ReportList *reports, GarmentBuildInputs &r_in)
{
  GarmentSolveScratch &scratch = r_in.scratch;
  scratch.work = BKE_garment_document_copy(scene->garment);
  if (scratch.work == nullptr) {
    BKE_report(reports, RPT_ERROR, "Could not read the garment document");
    return false;
  }
  for (GarmentPiece &piece : scratch.work->pieces) {
    if (piece.sketch_object == nullptr || piece.sketch_object->data == nullptr) {
      BKE_report(reports, RPT_ERROR, "A pattern piece has no sketch");
      return false;
    }
    const char *error = nullptr;
    Sketch *sketch = BKE_sketch_read_id(static_cast<ID *>(piece.sketch_object->data), &error);
    if (sketch == nullptr) {
      BKE_report(reports, RPT_ERROR, error != nullptr ? error : "Could not read a pattern sketch");
      return false;
    }
    scratch.sketches.append(sketch);
    scratch.held.append({piece.id, sketch});
    BKE_garment_sketch_bind(scratch.work, piece.id, sketch);
  }
  garment_promote_boundary(scratch.work, scratch.held);
  /* A seam sewn with a length difference waits for the user to call it ease or an error. */
  for (const GarmentSeam &seam : scratch.work->seams) {
    if ((seam.flags & GARMENT_SEAM_PENDING) != 0) {
      BKE_reportf(reports,
                  RPT_ERROR,
                  "Seam %d has a length difference that is neither ease nor a kept error yet: "
                  "set it in the garment panel",
                  seam.id);
      return false;
    }
  }
  /* A side that doubles back sews pattern points that do not belong together. */
  double junction_offset_mm = 0.0;
  if (garment_report_seam_turns(scratch.work, reports, RPT_ERROR, 0, junction_offset_mm) > 0) {
    return false;
  }
  /* A twisted seam needs a piece to show both faces of the fabric. */
  Vector<GarmentPieceFace> faces;
  Vector<GarmentFaceConflict> face_conflicts;
  BKE_garment_piece_faces(scratch.work, faces, face_conflicts);
  for (const GarmentFaceConflict &conflict : face_conflicts) {
    BKE_reportf(reports,
                RPT_ERROR,
                "Seam %d is twisted: sewing %s to %s would need one piece to show both faces of "
                "the fabric. Reverse one of the intervals",
                conflict.seam_id,
                garment_piece_label(scratch.work, conflict.piece_a),
                garment_piece_label(scratch.work, conflict.piece_b));
  }
  if (!face_conflicts.is_empty()) {
    return false;
  }
  const double edge_mm = garment_level_edge_mm(level);
  Vector<geometry::GEO_GarmentMesh> piece_meshes;
  for (GarmentPiece &piece : scratch.work->pieces) {
    Object *worn = garment_worn_for_piece(bmain, piece);
    if (worn == nullptr) {
      BKE_report(reports, RPT_ERROR, "Place every piece on the body before sewing");
      return false;
    }
    geometry::GEO_GarmentMesh piece_mesh;
    if (!BKE_garment_piece_reference_mesh(scratch.work, piece.id, edge_mm, piece_mesh) ||
        piece_mesh.vertices.is_empty() || piece_mesh.triangles.is_empty())
    {
      BKE_report(reports, RPT_ERROR, "Could not build a reference mesh for a placed piece");
      return false;
    }
    GarmentPieceSlot slot;
    slot.piece_id = piece.id;
    slot.worn = worn;
    slot.source = piece.sketch_object;
    slot.count = int(piece_mesh.vertices.size());
    r_in.slots.append(slot);
    piece_meshes.append(std::move(piece_mesh));
  }

  int offset = 0;
  for (int i = 0; i < r_in.slots.size(); i++) {
    r_in.slots[i].offset = offset;
    offset += r_in.slots[i].count;
    if (i == 0) {
      r_in.joined = piece_meshes[i];
      continue;
    }
    geometry::GEO_GarmentMesh next;
    Vector<double3> ignored;
    if (!geometry::GEO_garment_mesh_join(
            r_in.joined, piece_meshes[i], double3(0.0, 0.0, 0.0), next, ignored))
    {
      BKE_report(reports, RPT_ERROR, "Could not join the placed pieces");
      return false;
    }
    r_in.joined = std::move(next);
  }
  if (r_in.joined.vertices.size() != offset || r_in.joined.triangles.is_empty()) {
    BKE_report(reports, RPT_ERROR, "The joined garment mesh is empty");
    return false;
  }

  double closure_ease = 1.0e300;
  double largest_designed = -1.0;
  for (const GarmentSeam &seam : scratch.work->seams) {
    Vector<GarmentChainSample> side_a;
    Vector<GarmentChainSample> side_b;
    if (!garment_collect_side(
            r_in.joined, r_in.slots, scratch.held, scratch.work, seam.side_a, side_a) ||
        !garment_collect_side(
            r_in.joined, r_in.slots, scratch.held, scratch.work, seam.side_b, side_b))
    {
      BKE_reportf(reports, RPT_ERROR, "Could not walk seam %d along the pattern", seam.id);
      return false;
    }
    geometry::GEO_GarmentMesh chain_a = r_in.joined;
    geometry::GEO_GarmentMesh chain_b = r_in.joined;
    if (!garment_write_chain(chain_a, seam.id, side_a) ||
        !garment_write_chain(chain_b, seam.id, side_b))
    {
      BKE_reportf(reports, RPT_ERROR, "Seam %d has no arc length", seam.id);
      return false;
    }
    geometry::GEO_GarmentSeamChain couple_a;
    geometry::GEO_GarmentSeamChain couple_b;
    couple_a.mesh = &chain_a;
    couple_b.mesh = &chain_b;
    couple_a.seam_id = seam.id;
    couple_b.seam_id = seam.id;
    geometry::GEO_GarmentSeamCouple couple;
    couple.designed_ease_mm = seam.designed_ease_mm;
    couple.stiffness_n_per_m = GARMENT_SEAM_STIFFNESS;
    if (!geometry::GEO_garment_seam_couple(couple_a, couple_b, 0, couple) ||
        couple.links.is_empty())
    {
      BKE_reportf(reports, RPT_ERROR, "Could not couple seam %d by arc length", seam.id);
      return false;
    }
    const double designed = std::abs(seam.designed_ease_mm);
    const double got = std::abs(couple.pattern_ease_mm);
    if (std::abs(got - designed) > GARMENT_EASE_TOL_MM) {
      BKE_reportf(reports,
                  RPT_ERROR,
                  "Seam %d pattern ease is %.3f mm, designed %.3f mm",
                  seam.id,
                  got,
                  designed);
      return false;
    }
    if (designed < closure_ease) {
      closure_ease = designed;
      r_in.closure = couple.links;
    }
    if (designed >= largest_designed) {
      largest_designed = designed;
      r_in.pattern_ease_mm = got;
      r_in.designed_ease_mm = designed;
      r_in.ease_links = couple.links;
    }
    for (geometry::GEO_GarmentSeamLink link : couple.links) {
      link.seam_id = seam.id;
      r_in.links.append(link);
      garment_append_sewing_pair(r_in.sewing_pairs, link);
    }
    garment_append_seam_line(r_in.seam_lines, side_a, seam.id, 0);
    garment_append_seam_line(r_in.seam_lines, side_b, seam.id, 1);
  }
  if (r_in.links.is_empty() || r_in.closure.is_empty()) {
    BKE_report(reports, RPT_ERROR, "The document seams did not couple");
    return false;
  }

  /* The start positions are the t = 0 snapshot. Later snapshots raise seam
   * stiffness and shorten the seam rest length. Pattern rest coordinates are
   * not moved. */
  Object *torso = scene->garment->avatar_object;
  if (!garment_placed_positions(torso, r_in.joined, r_in.slots, r_in.start_m, r_in.piece_of)) {
    BKE_report(reports, RPT_ERROR, "Place every piece on the body before sewing");
    return false;
  }
  if (!garment_torso_contact(torso, r_in.body_m, r_in.body_tris)) {
    BKE_report(reports, RPT_ERROR, "The avatar has no mesh");
    return false;
  }
  const double start_clock = BLI_time_now_seconds();
  garment_initial_positions(torso,
                            r_in.joined,
                            r_in.slots,
                            faces,
                            r_in.body_m,
                            r_in.body_tris,
                            scratch.work,
                            reports,
                            r_in.start_m);
  r_in.start_pushed = garment_push_outside(
      r_in.body_m, r_in.body_tris, r_in.start_m, GARMENT_INSIDE_MM, GARMENT_PUSH_CLEARANCE_MM);
  if (garment_relaxation_solver(r_in.strategy)) {
    r_in.start_pushed += garment_clear_initial_contacts(
        r_in.body_m, r_in.body_tris, r_in.joined, GARMENT_PUSH_CLEARANCE_MM, r_in.start_m);
    r_in.start_intersections = garment_body_face_intersections(
        r_in.body_m, r_in.body_tris, r_in.joined, r_in.start_m);
    std::fprintf(stdout, "garment initial body_face_intersections=%d\n", r_in.start_intersections);
    std::fflush(stdout);
    if (r_in.start_intersections > 0) {
      BKE_reportf(reports,
                  RPT_ERROR,
                  "Initial cloth intersects the body in %d face pairs",
                  r_in.start_intersections);
      return false;
    }
  }
  r_in.start_inside = garment_count_inside(
      r_in.body_m,
      r_in.body_tris,
      r_in.start_m,
      garment_relaxation_solver(r_in.strategy) ? 0.001 : GARMENT_INSIDE_MM);
  if (garment_relaxation_solver(r_in.strategy) && r_in.start_inside > 0) {
    BKE_reportf(
        reports, RPT_ERROR, "Initial cloth has %d vertices inside the body", r_in.start_inside);
    return false;
  }
  r_in.start_ms = (BLI_time_now_seconds() - start_clock) * 1000.0;
  /* Largest start gap of each seam, so the pairing can be judged before a solve. */
  for (const GarmentSeam &seam : scratch.work->seams) {
    Vector<geometry::GEO_GarmentSeamLink> own;
    for (const geometry::GEO_GarmentSeamLink &link : r_in.links) {
      if (link.seam_id == seam.id) {
        own.append(link);
      }
    }
    r_in.seam_ids.append(double(seam.id));
    r_in.start_gaps_mm.append(geometry::GEO_garment_seam_gap(r_in.start_m, own) * 1000.0);
    std::fprintf(
        stdout, "garment start seam=%d gap_mm=%.3f\n", seam.id, r_in.start_gaps_mm.last());
  }
  std::fprintf(stdout,
               "garment start ms=%.2f pushed=%d inside=%d\n",
               r_in.start_ms,
               r_in.start_pushed,
               r_in.start_inside);
  std::fflush(stdout);

  r_in.material = BKE_garment_material_from_profile(scene->garment->fabric);
  r_in.accel_m_s2 = garment_gravity_local(torso);
  r_in.key = garment_solve_key(level,
                               r_in.joined,
                               r_in.links,
                               r_in.start_m,
                               r_in.piece_of,
                               r_in.body_m,
                               r_in.body_tris,
                               r_in.material,
                               r_in.accel_m_s2,
                               int(r_in.strategy));
  return true;
}

bool garment_arrangement_surfaces_from_placement(bContext *C,
                                                 ReportList *reports,
                                                 Vector<GarmentArrangementSurface> &r_surfaces)
{
  r_surfaces.clear();
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  if (scene == nullptr || scene->garment == nullptr || bmain == nullptr) {
    return false;
  }
  GarmentBuildInputs in;
  in.strategy = geometry::GEO_GarmentNewtonStrategy::Projective;
  if (!garment_build_inputs(bmain, scene, GARMENT_LEVEL_INIT, reports, in)) {
    return false;
  }
  for (const GarmentPieceSlot &slot : in.slots) {
    float frame[4][4], inverse[4][4];
    if (!garment_torso_local(scene->garment->avatar_object, slot.worn, frame) ||
        !invert_m4_m4(inverse, frame))
    {
      r_surfaces.clear();
      return false;
    }
    GarmentArrangementSurface surface;
    surface.worn = slot.worn;
    surface.source = slot.source;
    surface.piece_id = slot.piece_id;
    for (const int index : IndexRange(slot.offset, slot.count)) {
      const auto &vertex = in.joined.vertices[index];
      surface.pattern_mm.append(double2(vertex.rest_mm_x, vertex.rest_mm_y));
      float3 local = float3(in.start_m[index] * 1000.0);
      mul_m4_v3(inverse, local);
      surface.local_mm.append(double3(local));
    }
    for (const auto &tri : in.joined.triangles) {
      if (tri.v0 >= slot.offset && tri.v0 < slot.offset + slot.count) {
        surface.triangles.append(
            int3(tri.v0 - slot.offset, tri.v1 - slot.offset, tri.v2 - slot.offset));
      }
    }
    r_surfaces.append(std::move(surface));
  }
  return !r_surfaces.is_empty();
}

/** Where the snapshots of a level came from, for the report and the preview properties. */
struct GarmentSolveOrigin {
  /** A stored result of the same inputs was used without a solve. */
  bool reused = false;
  /** Resewn from a stored result instead of from the start positions. */
  bool warm = false;
  int iterations = 0;
  double solve_s = 0.0;
};

/**
 * Replace the preview with a mesh of #snapshots and draw its seams. Seam lines,
 * labels, and the stored records go with the new preview. #C is null at the
 * end of a job.
 */
static Object *garment_write_preview(bContext *C,
                                     Main *bmain,
                                     Scene *scene,
                                     ViewLayer *view_layer,
                                     const GarmentBuildInputs &in,
                                     const int level,
                                     const Span<Vector<double3>> snapshots,
                                     const Span<GarmentCacheRecord> records,
                                     const GarmentSolveOrigin &origin)
{
  const double shoulder_gap = geometry::GEO_garment_seam_gap(snapshots.last(), in.closure);
  const int form_count = int(snapshots.size());
  Object *torso = scene->garment->avatar_object;

  Mesh *preview_mesh = garment_display_mesh(
      in.joined, snapshots.last(), in.closure, in.body_m, in.body_tris);
  if (preview_mesh == nullptr ||
      !garment_write_form_attributes(preview_mesh, snapshots, in.joined, in.piece_of))
  {
    if (preview_mesh != nullptr) {
      BKE_id_free(nullptr, preview_mesh);
    }
    return nullptr;
  }
  Vector<int> seam_vertices;
  for (const GarmentSeamPolyline &line : in.seam_lines) {
    seam_vertices.extend(line.verts);
  }
  garment_tag_seam_edges(preview_mesh, seam_vertices);
  const int show_seams = garment_id_int(&scene->id, "garment_show_seams", 1);
  garment_id_int_set(&scene->id, "garment_show_seams", show_seams);
  garment_apply_seam_crease(preview_mesh, show_seams != 0);

  Object *created = BKE_object_add(bmain, scene, view_layer, OB_MESH, GARMENT_PREVIEW_NAME);
  Mesh *mesh_in_main = reinterpret_cast<Mesh *>(created->data);
  BKE_mesh_nomain_to_mesh(preview_mesh, mesh_in_main, created);
  mesh_in_main->tag_positions_changed();
  created->parent = torso;
  unit_m4(created->parentinv);
  zero_v3(created->loc);
  zero_v3(created->rot);
  created->rotmode = ROT_MODE_EUL;
  created->scale[0] = created->scale[1] = created->scale[2] = 1.0f;
  garment_id_int_set(&created->id, "garment_preview_mesh", 1);
  garment_id_int_set(&created->id, "garment_uncalibrated", 1);
  garment_id_int_set(&created->id, "garment_result_class", geometry::GEO_GARMENT_RESULT_PREVIEW);
  garment_id_int_set(&created->id, "garment_worn", 1);
  garment_id_int_set(&created->id, "garment_role", -1);
  garment_id_string_set(&created->id, "garment_mark", GARMENT_PREVIEW_MARK);
  garment_id_string_set(&created->id, "garment_preview_label", GARMENT_PREVIEW_LABEL);
  garment_id_double_set(&created->id, "garment_pattern_ease_mm", in.pattern_ease_mm);
  garment_id_double_set(&created->id, "garment_designed_ease_mm", in.designed_ease_mm);
  garment_id_double_set(&created->id, "garment_shoulder_gap_mm", shoulder_gap * 1000.0);
  garment_id_int_set(&created->id, "garment_form_count", form_count);
  /* Start positions show the open seams, so the sewing pairs stay visible. */
  garment_id_double_set(&created->id, "garment_form_t", level == GARMENT_LEVEL_INIT ? 0.0 : 1.0);
  garment_id_int_set(&created->id, "garment_level", level);
  garment_id_double_set(&created->id, "garment_edge_mm", garment_level_edge_mm(level));
  garment_id_double_set(&created->id, "garment_start_ms", in.start_ms);
  garment_id_int_set(&created->id, "garment_start_inside", in.start_inside);
  garment_id_int_set(&created->id, "garment_start_pushed", in.start_pushed);
  garment_id_int_set(&created->id, "garment_start_face_intersections", in.start_intersections);
  garment_id_int_set(&created->id, "garment_cache_hit", origin.reused ? 1 : 0);
  garment_id_int_set(&created->id, "garment_warm_start", origin.warm ? 1 : 0);
  garment_id_int_set(&created->id, "garment_iterations", origin.iterations);
  garment_id_double_set(&created->id, "garment_solve_s", origin.solve_s);
  garment_id_string_set(&created->id, "garment_key", in.key.c_str());
  {
    IDProperty *group = IDP_EnsureProperties(&created->id);
    IDP_ReplaceInGroup(group,
                       bke::idprop::create("garment_seam_ids", in.seam_ids.as_span()).release());
    IDP_ReplaceInGroup(
        group, bke::idprop::create("garment_start_gap_mm", in.start_gaps_mm.as_span()).release());
  }
  garment_cache_store(created, records);
  for (Material &mat : bmain->materials) {
    if (STREQ(mat.id.name + 2, "ClothViewport")) {
      BKE_object_material_assign(bmain, created, &mat, 1, BKE_MAT_ASSIGN_OBDATA);
      break;
    }
  }
  /* The overlay draws them on the cloth in the board's seam colours. */
  garment_store_seam_overlay(created, in.seam_lines, in.sewing_pairs, in.links);

  Vector<Object *> previous;
  for (Object &object : bmain->objects) {
    if (&object != created && garment_id_int(&object.id, "garment_preview_mesh", 0) == 1) {
      previous.append(&object);
    }
  }
  for (Object *object : previous) {
    Mesh *old_mesh = (object->type == OB_MESH) ? reinterpret_cast<Mesh *>(object->data) : nullptr;
    BKE_id_delete(bmain, object);
    if (old_mesh != nullptr && old_mesh->id.us == 0) {
      BKE_id_delete(bmain, old_mesh);
    }
  }
  BKE_id_rename(*bmain, created->id, GARMENT_PREVIEW_NAME);
  garment_delete_legacy_seam_curves(bmain);
  std::fprintf(stdout,
               "garment seams lines=%d points=%d\n",
               int(in.seam_lines.size()),
               int(seam_vertices.size()));
  std::fflush(stdout);
  garment_workspace_visibility(bmain, scene);
  DEG_id_tag_update(&created->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  if (C == nullptr) {
    WM_main_add_notifier(NC_SCENE | ND_OB_ACTIVE, scene);
    WM_main_add_notifier(NC_OBJECT | ND_DRAW, created);
    return created;
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, created);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return created;
}

/** Keep the records of other levels and put #record in place of its own level's. */
static void garment_records_put(Vector<GarmentCacheRecord> &records, GarmentCacheRecord record)
{
  for (int i = 0; i < records.size(); i++) {
    if (records[i].level == record.level) {
      records.remove(i);
      break;
    }
  }
  records.append(std::move(record));
}

/** One GARMENT_OT_build_mesh call, from the inputs read on the main thread to the snapshots. */
struct GarmentBuildJob {
  int level = GARMENT_LEVEL_COARSE;
  geometry::GEO_GarmentNewtonStrategy strategy = geometry::GEO_GarmentNewtonStrategy::Direct;
  int focus_seam = 0;
  bool use_cache = true;
  bool force_fail = false;
  GarmentPDRelease pd_release = GarmentPDRelease::Immediate;
  int contact_iterations = 64;
  double support_stiffness = 100.0;
  /** Opt-in diagnostic output, independent of committing or rolling back the preview. */
  std::unique_ptr<FILE, decltype(&std::fclose)> diagnostic_file{nullptr, std::fclose};
  GarmentBuildInputs in;
  /** Coarse inputs the fine level starts from. Empty for the other levels. */
  std::unique_ptr<GarmentBuildInputs> coarse;
  Vector<GarmentCacheRecord> records;
  Vector<Vector<double3>> snapshots;
  GarmentSolveOrigin origin;
  bool solved = false;
  char message[240] = {};
  /** Job bookkeeping, set while the job runs. */
  Scene *scene = nullptr;
  ViewLayer *view_layer = nullptr;
  wmJobWorkerStatus *worker_status = nullptr;
};

static bool garment_job_stopped(const GarmentBuildInputs &in, char *r_message, const size_t len)
{
  if (in.stop != nullptr && *in.stop) {
    BLI_snprintf(r_message, len, "Cancelled");
    return true;
  }
  return false;
}

/**
 * Coarse snapshots for #in: the stored record of the same inputs, a resew
 * from it, or a solve from the start positions. The record is put back.
 */
static bool garment_solve_coarse(GarmentBuildInputs &in,
                                 const int focus_seam,
                                 const bool use_cache,
                                 Vector<GarmentCacheRecord> &records,
                                 Vector<Vector<double3>> &r_snapshots,
                                 GarmentSolveOrigin &origin,
                                 char *r_message,
                                 const size_t len)
{
  const GarmentCacheRecord *stored = garment_cache_find(
      records, GARMENT_LEVEL_COARSE, in.key, int(in.joined.vertices.size()));
  bool solved = false;
  if (stored != nullptr && focus_seam > 0) {
    garment_cache_snapshots(*stored, r_snapshots);
    origin.warm = true;
    solved = garment_resew_warm(
        in, focus_seam, 64, r_snapshots, origin.iterations, r_message, len);
  }
  else if (stored != nullptr && use_cache) {
    garment_cache_snapshots(*stored, r_snapshots);
    origin.reused = true;
    solved = true;
  }
  else {
    solved = garment_solve_form_snapshots(
        in, focus_seam, r_snapshots, origin.iterations, r_message, len);
  }
  if (solved) {
    garment_records_put(records, garment_cache_record(GARMENT_LEVEL_COARSE, in.key, r_snapshots));
  }
  return solved;
}

/**
 * Fine snapshots: the coarse ones carried onto the fine mesh by pattern
 * coordinates, then the last one closed again with finishing iterations.
 */
static bool garment_solve_fine(GarmentBuildJob &job, char *r_message, const size_t len)
{
  GarmentBuildInputs &in = job.in;
  GarmentBuildInputs &coarse = *job.coarse;
  Vector<Vector<double3>> coarse_snapshots;
  GarmentSolveOrigin coarse_origin;
  if (!garment_solve_coarse(
          coarse, 0, job.use_cache, job.records, coarse_snapshots, coarse_origin, r_message, len))
  {
    return false;
  }
  job.snapshots.clear();
  for (const Vector<double3> &coarse_m : coarse_snapshots) {
    Vector<double3> fine_m = in.start_m;
    garment_carry_positions(
        coarse.joined, coarse.piece_of, coarse_m, in.joined, in.piece_of, fine_m);
    job.snapshots.append(std::move(fine_m));
  }
  /* The fine result depends on the carried coarse shape, so the key does too. */
  in.start_m = job.snapshots.last();
  in.key = garment_solve_key(GARMENT_LEVEL_FINE,
                             in.joined,
                             in.links,
                             in.start_m,
                             in.piece_of,
                             in.body_m,
                             in.body_tris,
                             in.material,
                             in.accel_m_s2,
                             int(in.strategy));
  garment_pd_key_options(in);
  in.start_inside = garment_count_inside(in.body_m, in.body_tris, in.start_m, GARMENT_INSIDE_MM);
  std::fprintf(stdout,
               "garment fine carried verts=%d shoulder_mm=%.3f inside=%d coarse_s=%.2f\n",
               int(in.start_m.size()),
               geometry::GEO_garment_seam_gap(in.start_m, in.closure) * 1000.0,
               in.start_inside,
               coarse_origin.solve_s);
  std::fflush(stdout);
  const GarmentCacheRecord *stored = garment_cache_find(
      job.records, GARMENT_LEVEL_FINE, in.key, int(in.joined.vertices.size()));
  if (stored != nullptr && (job.use_cache || job.focus_seam > 0)) {
    garment_cache_snapshots(*stored, job.snapshots);
    if (job.focus_seam > 0) {
      job.origin.warm = true;
      return garment_resew_warm(in,
                                job.focus_seam,
                                GARMENT_FINE_ITERATIONS,
                                job.snapshots,
                                job.origin.iterations,
                                r_message,
                                len);
    }
    job.origin.reused = true;
    return true;
  }
  Vector<double3> current = job.snapshots.last();
  if (!garment_close_seams(in, 1, current, job.origin.iterations, GARMENT_FINE_ITERATIONS)) {
    if (!garment_job_stopped(in, r_message, len)) {
      BLI_snprintf(r_message, len, "Garment solve failed");
    }
    return false;
  }
  job.snapshots.last() = current;
  return garment_check_snapshots(in, job.snapshots, job.origin.iterations, r_message, len);
}

/** The solve of one build. Reads only #job, so it may run off the main thread. */
static void garment_build_solve(GarmentBuildJob &job)
{
  const double clock = BLI_time_now_seconds();
  if (job.force_fail) {
    job.solved = false;
  }
  else if (job.level == GARMENT_LEVEL_INIT) {
    job.snapshots.append(job.in.start_m);
    job.solved = true;
  }
  else if (job.level == GARMENT_LEVEL_COARSE) {
    job.solved = garment_solve_coarse(job.in,
                                      job.focus_seam,
                                      job.use_cache,
                                      job.records,
                                      job.snapshots,
                                      job.origin,
                                      job.message,
                                      sizeof(job.message));
  }
  else {
    job.solved = garment_solve_fine(job, job.message, sizeof(job.message));
    if (job.solved) {
      garment_records_put(job.records,
                          garment_cache_record(GARMENT_LEVEL_FINE, job.in.key, job.snapshots));
    }
  }
  if (!job.solved && job.message[0] == '\0') {
    garment_job_stopped(job.in, job.message, sizeof(job.message));
  }
  job.origin.solve_s = BLI_time_now_seconds() - clock;
  if (job.diagnostic_file) {
    std::fprintf(job.diagnostic_file.get(),
                 "{\"type\":\"finish\",\"solved\":%s,\"seconds\":%.8g}\n",
                 job.solved ? "true" : "false",
                 job.origin.solve_s);
    std::fflush(job.diagnostic_file.get());
  }
}

static void garment_pd_options(const GarmentBuildJob &job,
                               const Object *avatar,
                               GarmentBuildInputs &in)
{
  in.pd_release = job.pd_release;
  in.contact_iterations = job.contact_iterations;
  in.support_stiffness = job.support_stiffness;
  in.diagnostic_file = job.diagnostic_file.get();
  if (!garment_relaxation_solver(in.strategy)) {
    garment_trace_input(in);
    return;
  }
  if (in.strategy == geometry::GEO_GarmentNewtonStrategy::XPBD) {
    garment_trace_input(in);
    return;
  }
  garment_pd_key_options(in);
  GarmentArmAxis arm;
  if (garment_arm_axis_get(avatar, arm)) {
    for (const GarmentPieceSlot &slot : in.slots) {
      const int role = garment_id_int(&slot.worn->id, "garment_role", -1);
      if (role != GARMENT_PLACE_FRONT && role != GARMENT_PLACE_BACK &&
          role != GARMENT_PLACE_SLEEVE)
      {
        continue;
      }
      const double centre_x = in.start_m[slot.offset].x;
      for (const int side : {-1, 1}) {
        if (role == GARMENT_PLACE_SLEEVE && (centre_x < 0.0 ? -1 : 1) != side) {
          continue;
        }
        const double3 goal(side * std::abs(arm.root.x) * 0.001,
                           arm.root.y * 0.001,
                           (arm.root.z + arm.root_radius_mm) * 0.001);
        int best = -1;
        double best_distance = DBL_MAX;
        for (const auto &link : in.links) {
          for (const int vertex : {link.vertex, link.target0, link.target1}) {
            if (vertex < slot.offset || vertex >= slot.offset + slot.count) {
              continue;
            }
            const double3 p = in.start_m[vertex];
            if ((p.x < 0.0 ? -1 : 1) != side) {
              continue;
            }
            const double3 d = p - goal;
            const double distance = d.x * d.x + d.y * d.y + d.z * d.z;
            if (distance < best_distance) {
              best = vertex;
              best_distance = distance;
            }
          }
        }
        if (best >= 0 && !in.support_vertices.contains(best)) {
          in.support_vertices.append(best);
        }
      }
    }
  }
  garment_trace_input(in);
}

/** Read the scene into #job on the main thread. Reports and returns false on bad input. */
static bool garment_build_prepare(Main *bmain,
                                  Scene *scene,
                                  ReportList *reports,
                                  GarmentBuildJob &job)
{
  if (scene->garment->pieces.is_empty() || scene->garment->seams.is_empty()) {
    BKE_report(reports, RPT_ERROR, "Place the pattern pieces and seams before sewing");
    return false;
  }
  garment_cache_collect(garment_preview_object(bmain), job.records);
  job.in.strategy = job.strategy;
  if (!garment_build_inputs(bmain, scene, job.level, reports, job.in)) {
    return false;
  }
  garment_pd_options(job, scene->garment->avatar_object, job.in);
  if (job.strategy == geometry::GEO_GarmentNewtonStrategy::Projective &&
      job.pd_release == GarmentPDRelease::Supported && job.in.support_vertices.is_empty())
  {
    BKE_report(reports, RPT_ERROR, "No shoulder or sleeve-cap support vertices were found");
    return false;
  }
  if (job.level == GARMENT_LEVEL_FINE) {
    job.coarse = std::make_unique<GarmentBuildInputs>();
    job.coarse->strategy = job.strategy;
    if (!garment_build_inputs(bmain, scene, GARMENT_LEVEL_COARSE, reports, *job.coarse)) {
      return false;
    }
    garment_pd_options(job, scene->garment->avatar_object, *job.coarse);
  }
  return true;
}

/** Write the preview and report on the main thread. False when nothing was written. */
static bool garment_build_finish(bContext *C,
                                 Main *bmain,
                                 Scene *scene,
                                 ViewLayer *view_layer,
                                 GarmentBuildJob &job,
                                 ReportList *reports)
{
  if (!job.solved) {
    if (job.message[0] == '\0') {
      BLI_snprintf(job.message, sizeof(job.message), "Garment solve failed");
    }
    BKE_report(reports, STREQ(job.message, "Cancelled") ? RPT_WARNING : RPT_ERROR, job.message);
    return false;
  }
  const GarmentBuildInputs &in = job.in;
  if (garment_write_preview(
          C, bmain, scene, view_layer, in, job.level, job.snapshots, job.records, job.origin) ==
      nullptr)
  {
    BKE_report(reports, RPT_ERROR, "Could not build the preview mesh");
    return false;
  }
  if (job.level == GARMENT_LEVEL_INIT) {
    int widest = 0;
    for (const int i : in.start_gaps_mm.index_range()) {
      widest = in.start_gaps_mm[i] > in.start_gaps_mm[widest] ? i : widest;
    }
    BKE_reportf(reports,
                in.start_inside > 0 ? RPT_WARNING : RPT_INFO,
                "Start positions in %.1f ms, not solved. %d cloth vertices inside the body. "
                "Widest open seam %d: %.1f mm",
                in.start_ms,
                in.start_inside,
                in.start_gaps_mm.is_empty() ? 0 : int(in.seam_ids[widest]),
                in.start_gaps_mm.is_empty() ? 0.0 : in.start_gaps_mm[widest]);
    return true;
  }
  const Span<Vector<double3>> snapshots = job.snapshots;
  const int form_mid = int(snapshots.size()) / 2;
  BKE_reportf(reports,
              RPT_INFO,
              "Uncalibrated preview, %s %.0f mm mesh%s. Form t %.2f shoulder %.3f mm, t=1 "
              "shoulder %.3f mm, pattern ease %.3f mm, iterations %d, %.1f s",
              job.level == GARMENT_LEVEL_FINE ? "fine" : "coarse",
              garment_level_edge_mm(job.level),
              job.origin.reused ? ", stored result of the same inputs" :
                                  (job.origin.warm ? ", resewn from the stored result" : ""),
              double(form_mid) / double(std::max(int(snapshots.size()) - 1, 1)),
              geometry::GEO_garment_seam_gap(snapshots[form_mid], in.closure) * 1000.0,
              geometry::GEO_garment_seam_gap(snapshots.last(), in.closure) * 1000.0,
              in.pattern_ease_mm,
              job.origin.iterations,
              job.origin.solve_s);
  return true;
}

static void garment_build_job_free(void *customdata)
{
  MEM_delete(static_cast<GarmentBuildJob *>(customdata));
}

static void garment_build_job_start(void *customdata, wmJobWorkerStatus *worker_status)
{
  GarmentBuildJob *job = static_cast<GarmentBuildJob *>(customdata);
  job->worker_status = worker_status;
  job->in.stop = &worker_status->stop;
  if (job->coarse) {
    job->coarse->stop = &worker_status->stop;
  }
  garment_build_solve(*job);
  worker_status->do_update = true;
}

static void garment_build_job_end(void *customdata)
{
  GarmentBuildJob *job = static_cast<GarmentBuildJob *>(customdata);
  Main *bmain = G_MAIN;
  WM_locked_interface_set(bmain->wm.first(), false);
  garment_build_finish(
      nullptr, bmain, job->scene, job->view_layer, *job, job->worker_status->reports);
}

static wmOperatorStatus garment_build_mesh_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (scene == nullptr || bmain == nullptr || view_layer == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentBuildJob *job = MEM_new<GarmentBuildJob>(__func__);
  job->level = RNA_enum_get(op->ptr, "level");
  PropertyRNA *solver_prop = RNA_struct_find_property(op->ptr, "solver");
  const int solver = (solver_prop != nullptr && RNA_property_is_set(op->ptr, solver_prop)) ?
                         RNA_enum_get(op->ptr, "solver") :
                         garment_id_int(&scene->id,
                                        "garment_dynamics",
                                        int(geometry::GEO_GarmentNewtonStrategy::Direct));
  job->strategy = geometry::GEO_GarmentNewtonStrategy(solver);
  std::fprintf(stdout, "garment dynamics choice=%d\n", solver);
  std::fflush(stdout);
  job->focus_seam = RNA_int_get(op->ptr, "focus_seam");
  job->use_cache = RNA_boolean_get(op->ptr, "use_cache");
  /* force_fail takes the same return as a solve that did not produce a mesh. */
  job->force_fail = RNA_boolean_get(op->ptr, "force_fail");
  job->pd_release = GarmentPDRelease(RNA_enum_get(op->ptr, "projective_release"));
  job->contact_iterations = RNA_int_get(op->ptr, "projective_contact_iterations");
  job->support_stiffness = RNA_float_get(op->ptr, "projective_support_stiffness");
  char diagnostic_path[FILE_MAX];
  RNA_string_get(op->ptr, "diagnostic_path", diagnostic_path);
  if (diagnostic_path[0] != '\0') {
    job->diagnostic_file.reset(BLI_fopen(diagnostic_path, "wb"));
    if (!job->diagnostic_file) {
      BKE_report(op->reports, RPT_ERROR, "Could not open the diagnostic output file");
      MEM_delete(job);
      return OPERATOR_CANCELLED;
    }
  }
  job->scene = scene;
  job->view_layer = view_layer;
  const double prepare_clock = BLI_time_now_seconds();
  if (!garment_build_prepare(bmain, scene, op->reports, *job)) {
    MEM_delete(job);
    return OPERATOR_CANCELLED;
  }
  std::fprintf(stdout, "garment prepare s=%.2f\n", BLI_time_now_seconds() - prepare_clock);
  std::fflush(stdout);

  /* From a button, a solve runs as a job that the status bar can cancel. A
   * script, a test, or the start positions alone run here and now. */
  const bool background = (op->flag & OP_IS_INVOKE) != 0 && job->level != GARMENT_LEVEL_INIT &&
                          !job->force_fail && CTX_wm_window(C) != nullptr;
  if (background) {
    wmJob *wm_job = WM_jobs_get(CTX_wm_manager(C),
                                CTX_wm_window(C),
                                scene,
                                job->level == GARMENT_LEVEL_FINE ? "Garment fine solve" :
                                                                   "Garment coarse solve",
                                WM_JOB_PROGRESS,
                                WM_JOB_TYPE_GARMENT_SOLVE);
    WM_jobs_customdata_set(wm_job, job, garment_build_job_free);
    WM_jobs_timer(wm_job, 0.2, NC_SCENE | ND_OB_ACTIVE, NC_SCENE | ND_OB_ACTIVE);
    WM_jobs_callbacks(wm_job, garment_build_job_start, nullptr, nullptr, garment_build_job_end);
    WM_locked_interface_set(CTX_wm_manager(C), true);
    WM_jobs_start(CTX_wm_manager(C), wm_job);
    return OPERATOR_FINISHED;
  }

  GarmentBuildRollback rollback;
  rollback.capture(bmain);
  garment_build_solve(*job);
  const double finish_clock = BLI_time_now_seconds();
  const bool written = garment_build_finish(C, bmain, scene, view_layer, *job, op->reports);
  std::fprintf(stdout,
               "garment solve total s=%.2f finish s=%.2f\n",
               job->origin.solve_s,
               BLI_time_now_seconds() - finish_clock);
  std::fflush(stdout);
  MEM_delete(job);
  if (!written) {
    return OPERATOR_CANCELLED;
  }
  rollback.commit();
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_build_mesh_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent * /*event*/)
{
  return garment_build_mesh_exec(C, op);
}

static wmOperatorStatus garment_form_factor_exec(bContext *C, wmOperator *op)
{
  Object *preview = garment_preview_object(CTX_data_main(C));
  if (preview == nullptr || preview->type != OB_MESH || preview->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Sew the garment before changing the form");
    return OPERATOR_CANCELLED;
  }
  const int count = garment_id_int(&preview->id, "garment_form_count", 0);
  Mesh *mesh = reinterpret_cast<Mesh *>(preview->data);
  const float t = RNA_float_get(op->ptr, "t");
  if (count < 2 || !garment_apply_form_snapshot(mesh, t, count)) {
    BKE_report(op->reports, RPT_ERROR, "The preview has no sew snapshots");
    return OPERATOR_CANCELLED;
  }
  /* The seam overlay reads the mesh and garment_form_t, so it follows without a resync. */
  garment_id_double_set(&preview->id, "garment_form_t", double(t));
  DEG_id_tag_update(&mesh->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&preview->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, mesh);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, preview);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static bool garment_form_poll(bContext *C)
{
  const Object *preview = garment_preview_object(CTX_data_main(C));
  return preview != nullptr && preview->type == OB_MESH &&
         garment_id_int(&preview->id, "garment_form_count", 0) >= 2;
}

void GARMENT_OT_form_factor(wmOperatorType *ot)
{
  ot->name = "Garment Form";
  ot->idname = "GARMENT_OT_form_factor";
  ot->description =
      "Sew progress from 0 to 1. Selects one stored solve snapshot and does not blend poses";
  ot->exec = garment_form_factor_exec;
  ot->poll = garment_form_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_float(ot->srna,
                "t",
                1.0f,
                0.0f,
                1.0f,
                "Form",
                "Sew progress. Selects a stored solve snapshot",
                0.0f,
                1.0f);
}

static wmOperatorStatus garment_seam_display_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  if (scene == nullptr || bmain == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const bool show = RNA_boolean_get(op->ptr, "show");
  garment_id_int_set(&scene->id, "garment_show_seams", show ? 1 : 0);
  garment_workspace_visibility(bmain, scene);
  Object *preview = garment_preview_object(bmain);
  if (preview != nullptr && preview->type == OB_MESH && preview->data != nullptr) {
    Mesh *mesh = reinterpret_cast<Mesh *>(preview->data);
    garment_apply_seam_crease(mesh, show);
    DEG_id_tag_update(&mesh->id, ID_RECALC_GEOMETRY);
    WM_event_add_notifier(C, NC_GEOM | ND_DATA, mesh);
  }
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_seam_display(wmOperatorType *ot)
{
  ot->name = "Garment Seams";
  ot->idname = "GARMENT_OT_seam_display";
  ot->description = "Show or hide the sewn boundary. The cloth solve does not change";
  ot->exec = garment_seam_display_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_boolean(ot->srna, "show", true, "Show", "Draw the sewn boundary");
}

static const EnumPropertyItem *garment_dynamics_items()
{
  static const EnumPropertyItem items[] = {
      {int(geometry::GEO_GarmentNewtonStrategy::Direct),
       "DIRECT",
       0,
       "牛顿",
       "Sparse LDLT on the grain-frame energy"},
      {int(geometry::GEO_GarmentNewtonStrategy::XPBD),
       "XPBD",
       0,
       "XPBD",
       "Quasi-static XPBD constraint sets, including Blender distance constraints on point seams"},
      {int(geometry::GEO_GarmentNewtonStrategy::Projective),
       "PROJECTIVE",
       0,
       "投影动力学",
       "Jacobi projective dynamics on strain, hinges, seams, and contact"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  return items;
}

static wmOperatorStatus garment_dynamics_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const int solver = RNA_enum_get(op->ptr, "solver");
  garment_id_int_set(&scene->id, "garment_dynamics", solver);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Garment solver %s",
              solver == int(geometry::GEO_GarmentNewtonStrategy::XPBD) ?
                  "XPBD" :
                  (solver == int(geometry::GEO_GarmentNewtonStrategy::Projective) ? "projective" :
                                                                                    "Newton"));
  return OPERATOR_FINISHED;
}

void GARMENT_OT_dynamics(wmOperatorType *ot)
{
  ot->name = "Garment Dynamics";
  ot->idname = "GARMENT_OT_dynamics";
  ot->description = "Choose the integrator used by the next coarse or fine solve";
  ot->exec = garment_dynamics_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "solver",
               garment_dynamics_items(),
               int(geometry::GEO_GarmentNewtonStrategy::Direct),
               "Solver",
               "Integrator for the next build");
}

void GARMENT_OT_build_mesh(wmOperatorType *ot)
{
  ot->name = "Build Garment Mesh";
  ot->idname = "GARMENT_OT_build_mesh";
  ot->description =
      "Couple the placed pieces by arc length, store sew-progress solves, and write one "
      "uncalibrated preview mesh";
  ot->exec = garment_build_mesh_exec;
  ot->invoke = garment_build_mesh_invoke;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_boolean(ot->srna,
                                      "force_fail",
                                      false,
                                      "Force Fail",
                                      "Abort the solve, restore the mesh from before this button, "
                                      "and leave the document unchanged");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
  RNA_def_int(ot->srna,
              "focus_seam",
              0,
              0,
              1000000,
              "Focus Seam",
              "Close this seam immediately. Zero solves every seam on the same schedule",
              0,
              1000000);
  static const EnumPropertyItem level_items[] = {
      {GARMENT_LEVEL_INIT,
       "INIT",
       0,
       "初始化",
       "Wrap the panels round the torso and roll the sleeves round the arms, without a solve. "
       "Shows whether the pieces and seams pair up"},
      {GARMENT_LEVEL_COARSE,
       "COARSE",
       0,
       "粗仿",
       "Solve the sew-progress snapshots on a 20 mm mesh, under gravity, with each piece's grain"},
      {GARMENT_LEVEL_FINE,
       "FINE",
       0,
       "细仿",
       "Carry the coarse result onto an 8 mm mesh by pattern coordinates and finish it there"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "level", level_items, GARMENT_LEVEL_COARSE, "Level", "How far to solve");
  RNA_def_enum(ot->srna,
               "solver",
               garment_dynamics_items(),
               int(geometry::GEO_GarmentNewtonStrategy::Direct),
               "Solver",
               "Integrator. Unset uses the solver chosen in the sidebar");
  RNA_def_boolean(
      ot->srna,
      "use_cache",
      true,
      "Use Stored Result",
      "Take the stored result of this level when nothing it is solved from has changed");
  static const EnumPropertyItem release_items[] = {
      {int(GarmentPDRelease::Immediate),
       "IMMEDIATE",
       0,
       "Immediate",
       "Apply full gravity after sewing"},
      {int(GarmentPDRelease::Ramp),
       "RAMP",
       0,
       "Ramp",
       "Increase gravity after sewing, then settle at full load"},
      {int(GarmentPDRelease::Supported),
       "SUPPORTED",
       0,
       "Supported",
       "Increase gravity while removing temporary shoulder and sleeve-cap supports"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "projective_release",
               release_items,
               int(GarmentPDRelease::Immediate),
               "Gravity Release",
               "Projective loading schedule after all seams have closed");
  RNA_def_int(ot->srna,
              "projective_contact_iterations",
              64,
              1,
              4096,
              "Contact Iterations",
              "Maximum sweeps per Projective contact solve",
              1,
              512);
  RNA_def_float(ot->srna,
                "projective_support_stiffness",
                100.0f,
                0.0f,
                100000.0f,
                "Temporary Support Stiffness",
                "Each temporary support's positional stiffness in N/m",
                0.0f,
                1000.0f);
  prop = RNA_def_string_file_path(
      ot->srna,
      "diagnostic_path",
      nullptr,
      FILE_MAX,
      "Diagnostic Output",
      "Optional JSONL with candidate positions, including failed builds");
  RNA_def_property_flag(prop, PROP_HIDDEN | PROP_SKIP_SAVE);
}

static wmOperatorStatus garment_resew_exec(bContext *C, wmOperator *op)
{
  const int seam_id = RNA_int_get(op->ptr, "seam_id");
  wmOperatorType *build = WM_operatortype_find("GARMENT_OT_build_mesh", true);
  if (build == nullptr || seam_id < 0) {
    BKE_report(op->reports, RPT_ERROR, "Choose a seam to resew");
    return OPERATOR_CANCELLED;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(build);
  RNA_int_set(&ptr, "focus_seam", seam_id);
  /* Resew at the level shown, from its stored result when the inputs still match. */
  const Object *preview = garment_preview_object(CTX_data_main(C));
  const int level = preview != nullptr ?
                        garment_id_int(&preview->id, "garment_level", GARMENT_LEVEL_COARSE) :
                        GARMENT_LEVEL_COARSE;
  RNA_enum_set(&ptr, "level", level == GARMENT_LEVEL_INIT ? GARMENT_LEVEL_COARSE : level);
  RNA_boolean_set(&ptr, "force_fail", false);
  const wmOperatorStatus status = WM_operator_name_call_ptr(
      C, build, wm::OpCallContext::ExecDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
  return status;
}

void GARMENT_OT_resew(wmOperatorType *ot)
{
  ot->name = "Resew";
  ot->idname = "GARMENT_OT_resew";
  ot->description =
      "Solve the selected seam closed again, from the stored result of the shown level when "
      "nothing else changed. Designed ease is not changed";
  ot->exec = garment_resew_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "seam_id", 0, 0, 1000000, "Seam", "Document seam to close", 0, 100);
}

static wmOperatorStatus garment_solve_stop_exec(bContext *C, wmOperator * /*op*/)
{
  WM_jobs_stop_type(CTX_wm_manager(C), CTX_data_scene(C), WM_JOB_TYPE_GARMENT_SOLVE);
  return OPERATOR_FINISHED;
}

static bool garment_solve_stop_poll(bContext *C)
{
  return CTX_wm_manager(C) != nullptr && CTX_data_scene(C) != nullptr &&
         WM_jobs_progress_test(CTX_wm_manager(C), CTX_data_scene(C), WM_JOB_TYPE_GARMENT_SOLVE);
}

void GARMENT_OT_solve_stop(wmOperatorType *ot)
{
  ot->name = "Stop Garment Solve";
  ot->idname = "GARMENT_OT_solve_stop";
  ot->description =
      "Stop the running garment solve before its next Newton step. The preview stays as it was";
  ot->exec = garment_solve_stop_exec;
  ot->poll = garment_solve_stop_poll;
}

}  // namespace blender
