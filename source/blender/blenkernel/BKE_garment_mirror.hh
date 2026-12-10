/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Symmetric pieces. Unfolding a half piece about its centre line writes the
 * mirror image of its edges into the same sketch as ordinary entities, each
 * point held to its original by a symmetric constraint about the centre line.
 * Both halves have uids, so both can be sewn and notched, and editing one half
 * moves the other when the sketch is solved. The sketch's own mirror generator
 * is not used: the entities it derives have no uid.
 *
 * A mirrored edge runs the way its original runs, mirrored: the point at
 * fraction t of one is the mirror of the point at fraction t of the other. So
 * the mirror of a seam span or a notch keeps its interval, direction and
 * anchor and only changes its entity.
 *
 * The piece records the centre line in #GarmentPiece.symmetry_entity_uid, and
 * the centre line's reference takes #GARMENT_REF_SYMMETRY: it is inside the
 * piece now, not part of its outline.
 */

#pragma once

#include <utility>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

/* DNA_sketch_types.h keeps the sketch outside the blender namespace. */
struct Sketch;

namespace blender {

struct GarmentDocument;
struct Object;

/** Points closer than this to the centre line are on it, and are shared by both halves. */
constexpr double GARMENT_MIRROR_ON_AXIS_MM = 1.0e-3;
/** An entity is the mirror of another when their ends and middles mirror within this. */
constexpr double GARMENT_MIRROR_MATCH_MM = 1.0e-2;

/** The reflection of \a p about the line through \a a and \a b. */
double2 BKE_garment_mirror_point(const double2 &a, const double2 &b, const double2 &p);

/**
 * Mirror the entities \a uids of \a sketch about its line entity \a axis_uid. New entities take
 * the sketch's next uids and the axis becomes construction geometry. Lines, arcs and
 * control-point splines are mirrored; any other entity, or one that crosses the axis, fails and
 * leaves the sketch as it was. \a r_pairs gets (uid, its mirror's uid) for every entity mirrored.
 */
bool BKE_garment_sketch_unfold(::Sketch *sketch,
                               int axis_uid,
                               Span<int> uids,
                               Vector<std::pair<int, int>> &r_pairs,
                               const char **r_err);

/**
 * The uid of the entity of \a sketch that mirrors \a uid about \a axis_uid, \a uid itself when it
 * lies on the axis, or 0 when there is none.
 */
int BKE_garment_sketch_mirror_uid(const ::Sketch *sketch, int axis_uid, int uid);

/**
 * The edge mirroring (\a piece_id, \a uid) on an unfolded piece, found on the piece's bound
 * sketch about its centre line. 0 when the piece is not unfolded or the edge has no mirror.
 */
int BKE_garment_mirror_uid(const GarmentDocument *document, int piece_id, int uid);

/**
 * Where the edge (\a piece_id, \a uid) has its mirror image: on an unfolded piece, the mirrored
 * edge of the same piece; on a piece with a symmetric clone, the same edge of the clone, which
 * shares its sketch. False when the edge has no mirror yet.
 */
bool BKE_garment_mirror_edge(
    const GarmentDocument *document, int piece_id, int uid, int &r_piece_id, int &r_uid);

/** The body part on the other side: right and left sleeves and cuffs swap, others stay. */
int BKE_garment_mirror_part(int part);

/**
 * Add the linked symmetric clone of piece \a piece_id: a new piece on \a clone_object, which
 * shares the piece's sketch, with the same edges and roles, the body part of the other side,
 * and the table placement flipped. The two record each other in
 * #GarmentPiece::mirror_piece_id. With \a with_seams, every seam and notch pair whose edges
 * all have mirrors is mirrored too: the piece's own edges onto the clone, the other pieces'
 * onto their mirrors (see #BKE_garment_mirror_edge). One transaction. Returns the clone's id,
 * or 0 when the piece already has a clone or is unfolded.
 */
int BKE_garment_piece_clone(GarmentDocument *document,
                            int piece_id,
                            Object *clone_object,
                            const char *name,
                            bool with_seams,
                            int *r_seams,
                            int *r_notches,
                            char *r_message,
                            size_t message_len);

/**
 * Unfold piece \a piece_id about \a axis_uid, after its bound sketch has been unfolded with
 * #BKE_garment_sketch_unfold. One transaction:
 * - the axis reference becomes #GARMENT_REF_SYMMETRY and the piece records it;
 * - each mirrored edge is referenced with its original's role;
 * - each seam, and each notch pair, whose edges all have mirrors now (this piece's about the
 *   axis, the others by #BKE_garment_mirror_edge) gets its mirror image, unless it is its own
 *   mirror or already has one.
 * Fails when the axis is not one of the piece's outer edges, is on a seam, or the piece is
 * already unfolded or has a symmetric clone. \a r_seams and \a r_notches count what was
 * mirrored.
 */
bool BKE_garment_piece_unfold(GarmentDocument *document,
                              int piece_id,
                              int axis_uid,
                              int *r_seams,
                              int *r_notches,
                              char *r_message,
                              size_t message_len);

}  // namespace blender
