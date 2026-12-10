/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Garment document lifecycle, identity, and edit transactions.
 * The document is owned by a Scene. Callers mutate a candidate and commit
 * once. A failed validation leaves the official document unchanged.
 *
 * Pattern algorithms that do not need DNA live in GEO_garment_*. This module
 * stores the result and talks to sketches.
 */

#pragma once

#include "DNA_garment_types.h"
#include "DNA_sketch_types.h"

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "GEO_garment_material.hh"
#include "GEO_garment_mesh.hh"

namespace blender {

struct BlendDataReader;
struct BlendWriter;
struct LibraryForeachIDData;
struct Mesh;
struct Object;

enum eGarmentTransactionStatus {
  GARMENT_TXN_OK = 0,
  GARMENT_TXN_PRECHECK_FAILED = 1,
  GARMENT_TXN_VALIDATION_FAILED = 2,
};

/** Open edit. #candidate is owned until commit or cancel. */
struct GarmentTransaction {
  GarmentDocument *official = nullptr;
  GarmentDocument *candidate = nullptr;
};

/** Seam walk. #error is the residual after #designed_ease, not a replacement for it. */
struct GarmentEaseReport {
  int seam_id = 0;
  int ok = 0;
  int piece_id = 0;
  int entity_uid = 0;
  double interval_start = 0.0;
  double interval_end = 0.0;
  double side_a_length = 0.0;
  double side_b_length = 0.0;
  double designed_ease = 0.0;
  /** side_a_length - side_b_length. Positive when side A is longer. */
  double length_delta = 0.0;
  /** abs(length_delta) - designed_ease. Zero when the longer side matches the ease. */
  double error = 0.0;
};

struct GarmentCutLine {
  int piece_id = 0;
  int ok = 0;
  int code = GARMENT_DIAG_OK;
  int entity_uid = 0;
  double loc_x = 0.0;
  double loc_y = 0.0;
  double error = 0.0;
};

struct GarmentNotchPlace {
  int ok = 0;
  double x = 0.0;
  double y = 0.0;
  /**
   * Where the notch is, as a fraction of the directed interval: the entity fraction is the start
   * plus this share of the interval, walked in the notch's direction. Distances and ratios are
   * arc lengths, so on a curve this is not the stored ratio.
   */
  double arc_ratio = 0.0;
};

/** Explicit split. New UIDs are supplied by the caller, never chosen by proximity. */
struct GarmentEdgeSplit {
  int piece_id = 0;
  int old_uid = 0;
  int uid_a = 0;
  int uid_b = 0;
  /** Span fraction of the old edge, in (0, 1). */
  double split_param = 0.5;
};

GarmentDocument *BKE_garment_document_new();
GarmentDocument *BKE_garment_document_copy(const GarmentDocument *document);
void BKE_garment_document_free(GarmentDocument *document);

GarmentPiece *BKE_garment_piece_add(GarmentDocument *document,
                                    Object *sketch_object,
                                    const char *name);
GarmentGeometryRef *BKE_garment_geometry_ref_add(GarmentDocument *document,
                                                 GarmentPiece *piece,
                                                 Object *sketch_object,
                                                 int entity_uid,
                                                 double interval_start,
                                                 double interval_end,
                                                 int direction);
GarmentGeometryRef *BKE_garment_geometry_ref_add_role(GarmentDocument *document,
                                                      GarmentPiece *piece,
                                                      Object *sketch_object,
                                                      int entity_uid,
                                                      double interval_start,
                                                      double interval_end,
                                                      int direction,
                                                      int role);

void BKE_garment_piece_set_placement(GarmentPiece *piece,
                                     double x,
                                     double y,
                                     double rotation_deg,
                                     bool flip_x,
                                     bool flip_y);

/**
 * Resolve #ref against the sketch's entity UIDs.
 * Reordering entities does not retarget the reference.
 * The document is not modified.
 */
GarmentDiagnostic BKE_garment_geometry_ref_resolve(const GarmentGeometryRef *ref,
                                                   const Sketch *sketch);

bool BKE_garment_document_validate(const GarmentDocument *document,
                                   char *r_message,
                                   size_t message_len);

bool BKE_garment_transaction_begin(GarmentDocument *official, GarmentTransaction *transaction);
eGarmentTransactionStatus BKE_garment_transaction_commit(GarmentTransaction *transaction,
                                                         char *r_message,
                                                         size_t message_len);
void BKE_garment_transaction_cancel(GarmentTransaction *transaction);

/** One successful commit is one undo step. */
bool BKE_garment_undo(GarmentDocument *document);
bool BKE_garment_redo(GarmentDocument *document);
int BKE_garment_undo_depth(const GarmentDocument *document);
int BKE_garment_redo_depth(const GarmentDocument *document);
void BKE_garment_redo_clear(GarmentDocument *document);

/** Runtime cache. Clearing it does not change persisted fields. */
void BKE_garment_cache_clear(GarmentDocument *document);
void BKE_garment_cache_rebuild(GarmentDocument *document);
bool BKE_garment_cache_is_valid(const GarmentDocument *document);

/** Bind a sketch for length, notch, and cut queries. The document does not own it. */
void BKE_garment_sketch_bind(GarmentDocument *document, int piece_id, const Sketch *sketch);

bool BKE_garment_cache_ease(const GarmentDocument *document, int seam_id, GarmentEaseReport &r_report);
bool BKE_garment_cache_cut(const GarmentDocument *document, int piece_id, GarmentCutLine &r_cut);
bool BKE_garment_cache_cut_points(const GarmentDocument *document,
                                  int piece_id,
                                  Vector<double2> &r_points);

/**
 * In-process save/reopen of persisted fields. Object pointers are stored as
 * session UIDs and come back null; blend file I/O restores the ID pointers.
 * Piece ids and entity UIDs round-trip.
 */
void BKE_garment_document_serialize(const GarmentDocument *document, Vector<uint8_t> &r_bytes);
GarmentDocument *BKE_garment_document_deserialize(Span<uint8_t> bytes);

void BKE_garment_blend_write(BlendWriter *writer, GarmentDocument *document);
void BKE_garment_blend_read_data(BlendDataReader *reader, GarmentDocument *document);
void BKE_garment_foreach_id(GarmentDocument *document, LibraryForeachIDData *data);

GarmentDiagnostic *BKE_garment_diagnostic_add(GarmentDocument *document,
                                              int code,
                                              int severity,
                                              int piece_id,
                                              int entity_uid,
                                              double interval_start,
                                              double interval_end,
                                              const char *message);

GarmentSeam *BKE_garment_seam_add(GarmentDocument *document, double designed_ease_mm);
GarmentSeamInterval *BKE_garment_seam_interval_add(GarmentDocument *document,
                                                   GarmentSeam *seam,
                                                   bool side_a,
                                                   int piece_id,
                                                   int entity_uid,
                                                   double interval_start,
                                                   double interval_end,
                                                   int direction);

GarmentNotch *BKE_garment_notch_add(GarmentDocument *document,
                                    int piece_id,
                                    int entity_uid,
                                    int type,
                                    int anchor,
                                    int direction,
                                    double distance_mm,
                                    double ratio,
                                    int feature_uid,
                                    int pair_id);
GarmentDrill *BKE_garment_drill_add(GarmentDocument *document, int piece_id, double x, double y);

GarmentAllowance *BKE_garment_allowance_add(GarmentDocument *document,
                                            int piece_id,
                                            int entity_uid,
                                            int direction,
                                            double width_start,
                                            double width_end,
                                            int corner_start,
                                            int corner_end);
GarmentHem *BKE_garment_hem_add(GarmentDocument *document,
                                int piece_id,
                                int entity_uid,
                                int direction,
                                double fold_depth_mm);

/**
 * Set a recorded measurement. Changing an existing driving value expires
 * simulation, marker, consumption, and release. It does not change seam ease.
 */
GarmentMeasure *BKE_garment_measure_set(GarmentDocument *document,
                                        int key,
                                        double value_mm,
                                        const char *name);

bool BKE_garment_entity_length(const Sketch *sketch,
                               int entity_uid,
                               double interval_start,
                               double interval_end,
                               double *r_length);
bool BKE_garment_net_point(const Sketch *sketch, int entity_uid, double fraction, double *r_x, double *r_y);
/**
 * The fraction of entity \a entity_uid reached after \a length millimetres of arc walked from
 * fraction \a from toward fraction \a to (either way). Clamped to the walk.
 */
bool BKE_garment_entity_fraction_at_length(const Sketch *sketch,
                                           int entity_uid,
                                           double from,
                                           double to,
                                           double length,
                                           double *r_fraction);

/** Walk both chains. Does not modify #designed_ease_mm. */
bool BKE_garment_seam_walk(const GarmentDocument *document,
                           const GarmentSeam *seam,
                           GarmentEaseReport &r_report);
bool BKE_garment_notch_locate(const GarmentDocument *document,
                              const GarmentNotch *notch,
                              GarmentNotchPlace &r_place);

/* -------------------------------------------------------------------- */
/** \name Edits
 *
 * One call is one business edit: it opens a transaction, checks its input
 * against the candidate, and commits once, so a success is one undo step and
 * a failure leaves the document as it was. Operators and tools call these;
 * the `*_add` functions above only build a candidate.
 * \{ */

/** One directed span of a seam side. #interval_start < #interval_end, both in [0, 1]. */
struct GarmentSeamSpan {
  int piece_id = 0;
  int entity_uid = 0;
  double interval_start = 0.0;
  double interval_end = 1.0;
  /** #GARMENT_CURVE_DIRECTION_FORWARD walks start to end. */
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
};

/**
 * Sew \a side_a to \a side_b. Each span must name an entity its piece references,
 * and both sides need at least one span. Returns the new seam id, or 0 with
 * \a r_message filled.
 */
int BKE_garment_seam_create(GarmentDocument *document,
                            Span<GarmentSeamSpan> side_a,
                            Span<GarmentSeamSpan> side_b,
                            double designed_ease_mm,
                            char *r_message,
                            size_t message_len);

/** Anchor of a new notch. Only the field the anchor names is read. */
struct GarmentNotchSpec {
  int piece_id = 0;
  int entity_uid = 0;
  int type = GARMENT_NOTCH_SLIT;
  int anchor = GARMENT_ANCHOR_RATIO;
  /** #GARMENT_CURVE_DIRECTION_REVERSE measures from the end of the entity. */
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  double distance_mm = 0.0;
  double ratio = 0.0;
  int feature_uid = 0;
  /** Notches with the same nonzero pair id match across a seam. */
  int pair_id = 0;
};

/** Returns the new notch id, or 0 with \a r_message filled. */
int BKE_garment_notch_create(GarmentDocument *document,
                             const GarmentNotchSpec &spec,
                             char *r_message,
                             size_t message_len);

/**
 * Give every reference of \a piece_id to \a entity_uid the role \a role, one of
 * #eGarmentRefRole. Fails when the piece does not reference the entity.
 */
bool BKE_garment_ref_role_set(GarmentDocument *document,
                              int piece_id,
                              int entity_uid,
                              int role,
                              char *r_message,
                              size_t message_len);

/**
 * Move notch \a notch_id to \a spec: its piece, edge, anchor and place, keeping its id, type
 * and pair. Fails when the edge is not the piece's.
 */
bool BKE_garment_notch_move(GarmentDocument *document,
                            int notch_id,
                            const GarmentNotchSpec &spec,
                            char *r_message,
                            size_t message_len);
/** Remove notch \a notch_id. */
bool BKE_garment_notch_delete(GarmentDocument *document,
                              int notch_id,
                              char *r_message,
                              size_t message_len);

/** A body part, one of #eGarmentBodyPart, for one piece. */
struct GarmentPiecePart {
  int piece_id = 0;
  int part = GARMENT_PART_NONE;
};

/**
 * Set piece \a piece_id's warp direction, in degrees from its pattern X axis, kept in (-90, 90]
 * since a grain line has no head. Its symmetric clone, which shares its sketch, takes the same.
 * One transaction.
 */
bool BKE_garment_grain_set(GarmentDocument *document,
                           int piece_id,
                           double angle_deg,
                           char *r_message,
                           size_t message_len);

/** Set the body part of every listed piece in one transaction. */
bool BKE_garment_piece_parts_set(GarmentDocument *document,
                                 Span<GarmentPiecePart> parts,
                                 char *r_message,
                                 size_t message_len);

/** \} */

/**
 * Where one interval of a seam side ends and the next begins. A side is one
 * sewing line, so the two points must be one pattern point, or two points that
 * the ends of seams sew together. Otherwise the side doubles back, as when the
 * back armhole of a sleeve cap is walked from the side seam instead of from the
 * shoulder.
 */
struct GarmentSeamJunction {
  int seam_id = 0;
  /** 0 for side A, 1 for side B. */
  int side = 0;
  /** The junction follows this interval of the side, counted from 0. */
  int interval = 0;
  /** End of the interval, in its piece's sketch millimetres. */
  int piece_end = 0;
  double end_x = 0.0;
  double end_y = 0.0;
  /** Start of the next interval. */
  int piece_start = 0;
  double start_x = 0.0;
  double start_y = 0.0;
  /** 1 when the two points are one point or are sewn together. */
  int joined = 0;
  /** Arc-length fraction of the junction along its side. */
  double param = 0.0;
  /** The junction carried to the other side by arc length between paired notches. */
  double mapped_param = 0.0;
  /** Nearest junction on the other side, or -1 when the other side has none. */
  double other_param = -1.0;
  /** (mapped_param - other_param) times the other side's length. 0 when there is no other junction. */
  double offset_mm = 0.0;
};

/** Junctions of every seam. Sketches must be bound. False when a side cannot be walked. */
bool BKE_garment_seam_junctions(const GarmentDocument *document,
                                Vector<GarmentSeamJunction> &r_junctions);

/**
 * The fabric face a piece shows once sewn. Two edges sewn with the same face
 * out run opposite ways around their outlines, so each seam says whether its
 * two pieces show the same face or opposite faces.
 */
struct GarmentPieceFace {
  int piece_id = 0;
  /** First piece, in document order, of the pieces joined to this one by seams. */
  int group_piece_id = 0;
  /** +1: the drawn face turns the same way as the group's first piece. -1: the other face. */
  int face = 1;
};

/** Sewn spans that ask for opposite answers: the seam is twisted. */
struct GarmentFaceConflict {
  int seam_id = 0;
  int piece_a = 0;
  int piece_b = 0;
};

/** One entry per piece. Sketches must be bound. False when a seam side cannot be walked. */
bool BKE_garment_piece_faces(const GarmentDocument *document,
                             Vector<GarmentPieceFace> &r_faces,
                             Vector<GarmentFaceConflict> &r_conflicts);

/**
 * Rewrite references that contain the old edge. Nothing is matched by nearest
 * curve, similar name, or a new array index.
 */
bool BKE_garment_remap_split(GarmentDocument *document, const GarmentEdgeSplit &split);
bool BKE_garment_remap_delete(GarmentDocument *document, int piece_id, int entity_uid);

/**
 * Derive the cut line: the net with its allowances and hems added (see BKE_garment_allowance.hh,
 * garment_allowance.cc). A tolerance or self-intersection failure leaves no successful polyline.
 */
bool BKE_garment_piece_cut_line(GarmentDocument *document,
                                int piece_id,
                                GarmentCutLine &r_cut,
                                Vector<double2> &r_points,
                                bool write_diagnostic);

bool BKE_garment_export_svg(const GarmentDocument *document, std::string &r_svg, char *r_message, size_t message_len);
bool BKE_garment_export_dxf(const GarmentDocument *document, std::string &r_dxf, char *r_message, size_t message_len);
/**
 * A new document from a DXF written by #BKE_garment_export_dxf, or a narrower one: each piece
 * with its own sketch (owned by the document, see #BKE_garment_import_sketch), edges as exact as
 * the file holds them, notches, allowances, hems, grain and body part. No seams: DXF has none.
 */
GarmentDocument *BKE_garment_import_dxf(const std::string &dxf, char *r_message, size_t message_len);
/** The sketch of imported piece \a index, in file order. */
const ::Sketch *BKE_garment_import_sketch(const GarmentDocument *imported, int index);
/**
 * Add \a imported's pieces to \a document in one transaction, each referencing \a objects[i],
 * which must hold that piece's sketch (same entity UIDs), with its notches, allowances, hems and
 * drills. \a r_piece_ids are the new pieces' ids, in file order.
 */
bool BKE_garment_import_merge(GarmentDocument *document,
                              const GarmentDocument *imported,
                              Span<Object *> objects,
                              Vector<int> &r_piece_ids,
                              char *r_message,
                              size_t message_len);

/** SI material. Thickness is converted from millimetres. Stiffness values are already in newtons. */
geometry::GEO_GarmentMaterial BKE_garment_material_from_profile(const FabricPhysicalProfile &profile);

/**
 * Reference mesh of one piece. Rest lengths, areas, and the grain frame come from the
 * net sketch. #GarmentPiece placement is ignored, so a rigid move does not change them.
 * Mass is areal density times the net area, lumped to vertices.
 */
bool BKE_garment_piece_reference_mesh(const GarmentDocument *document,
                                      int piece_id,
                                      double target_edge_mm,
                                      geometry::GEO_GarmentMesh &r_mesh);

bool BKE_garment_export_svg_file(const GarmentDocument *document,
                                 const char *filepath,
                                 char *r_message,
                                 size_t message_len);
bool BKE_garment_export_dxf_file(const GarmentDocument *document,
                                 const char *filepath,
                                 char *r_message,
                                 size_t message_len);

/**
 * Intermediate bodies from GB/T 1335. Girths are millimetres. Heights are
 * millimetres above the floor. Shoulder width is the biacromial width.
 */
enum GarmentAvatarStandard : int {
  GARMENT_AVATAR_WOMEN_160_84A = 0,
  GARMENT_AVATAR_MEN_170_88A = 1,
};

struct GarmentAvatarSpec {
  char name[32] = {};
  float stature_mm = 0.0f;
  float cervical_z_mm = 0.0f;
  float bust_z_mm = 0.0f;
  float waist_z_mm = 0.0f;
  float hip_z_mm = 0.0f;
  float crotch_z_mm = 0.0f;
  float knee_z_mm = 0.0f;
  float shoulder_width_mm = 0.0f;
  float neck_girth_mm = 0.0f;
  float bust_girth_mm = 0.0f;
  float waist_girth_mm = 0.0f;
  float hip_girth_mm = 0.0f;
  float upper_arm_girth_mm = 0.0f;
  float wrist_girth_mm = 0.0f;
  float arm_length_mm = 0.0f;
  float thigh_girth_mm = 0.0f;
  float knee_girth_mm = 0.0f;
  float ankle_girth_mm = 0.0f;
  float head_girth_mm = 0.0f;
};

struct GarmentAvatarGirth {
  char name[16] = {};
  /** Vertex attribute avatar_station. Zero is not a measured ring. */
  int station = 0;
  float target_mm = 0.0f;
  float measured_mm = 0.0f;
};

GarmentAvatarSpec BKE_garment_avatar_spec(int standard);

/** Right arm, the +X side, millimetres. The left arm is its mirror in X. */
struct GarmentAvatarArm {
  /** Centre of the first arm ring. */
  float3 root = float3(0.0f);
  /** Centre of the wrist ring. */
  float3 tip = float3(0.0f);
  float root_radius_mm = 0.0f;
};

/** One landmark on the built body. #vertex is an index of the returned mesh. */
struct GarmentAvatarPoint {
  char name[16] = {};
  int vertex = -1;
  float3 position = float3(0.0f);
};

/**
 * Build a T-pose body from the installed hm08 assets in \a directory.
 * #spec supplies the sex and the stature, bust, waist and hip to fit.
 * Positions are millimetres, Z up, facing -Y, with the lowest point at Z = 0.
 */
Mesh *BKE_garment_avatar_create_from_dir(const char *directory,
                                         const GarmentAvatarSpec &spec,
                                         Vector<GarmentAvatarGirth> &r_girths,
                                         bool &r_self_hit,
                                         GarmentAvatarArm *r_arm = nullptr,
                                         Vector<GarmentAvatarPoint> *r_points = nullptr);

/**
 * Same build, reading `datafiles/garment/hm08` from the Blender installation.
 * Null when that directory is not installed.
 */
Mesh *BKE_garment_avatar_create(const GarmentAvatarSpec &spec,
                                Vector<GarmentAvatarGirth> &r_girths,
                                bool &r_self_hit,
                                GarmentAvatarArm *r_arm = nullptr,
                                Vector<GarmentAvatarPoint> *r_points = nullptr);

/**
 * The unshaped hm08 body group, in the same millimetre frame as the fitted body.
 * Null when \a directory has no base mesh.
 */
Mesh *BKE_garment_avatar_hm08_base(const char *directory);

/**
 * Triangle pairs that cross without sharing a vertex. Coplanar overlaps are
 * not counted. Zero on the unshaped hm08 body.
 */
int BKE_garment_avatar_crossing_pairs(const Mesh &mesh);

/**
 * Face winding of a body mesh. Cloth contact takes the face winding as the
 * outward side, so a body is usable when #flipped_edges, #nonmanifold_edges,
 * and #inward_parts are all zero.
 */
struct GarmentAvatarWinding {
  /** Edges with one face, such as an open arm root. */
  int boundary_edges = 0;
  /** Edges that both of their faces walk in the same direction. */
  int flipped_edges = 0;
  /** Edges with more than two faces. */
  int nonmanifold_edges = 0;
  /** Edge-connected parts of the mesh. */
  int parts = 0;
  /** Parts whose signed volume about their own centroid is negative. */
  int inward_parts = 0;
};

GarmentAvatarWinding BKE_garment_avatar_winding(const Mesh &mesh);

}  // namespace blender
