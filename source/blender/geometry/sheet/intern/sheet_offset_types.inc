/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Types the offset shares with the other kernel operators: the stage timer, a carrier read as a plane or a cylinder, and a moved corner.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

/** +1 when the solid's outward normal on the axial `face` points away from the axis of `law`
 * (a boss), -1 when it points to it (a bore). In sheet_offset_edit.inc. */
static float k_axial_outward(Curve *cu, const CurveSheetFace *face, const KPlane &law);

struct KMoved {
  int vert_id;
  float3 from;
  float3 to;
};
