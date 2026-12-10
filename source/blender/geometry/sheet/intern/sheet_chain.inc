/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Fillet along a chain of tangent sheet edges. Included by sheet_kernel.cc after
 * sheet_shell.inc, whose edge fillet it builds on.
 */

/* -------------------------------------------------------------------- */
/** \name Tangent chain fillet
 *
 * A chain is a run of shared edges that meet tangentially, with the faces on each side of
 * them meeting tangentially too: the top edges of a block whose upright edges are already
 * rounded. One section rolls along the whole chain. Along a straight edge it is carried
 * along the edge, along a circular edge it turns around the axis of the circle, so that
 * fillet face is an exact patch of a torus. Two neighboring fillet faces share the section
 * at the vertex between them, and on the side where the face changes at that vertex the
 * edge between the two faces is cut back to where the section ends. An open chain ends
 * like a single edge fillet: on the faces beyond its two end vertices.
 * \{ */

#include "sheet_chain_sweep.inc"
#include "sheet_chain_coedge.inc"
#include "sheet_chain_collect.inc"
#include "sheet_chain_fillet.inc"
#include "sheet_chain_ring.inc"
#include "sheet_chain_check.inc"

