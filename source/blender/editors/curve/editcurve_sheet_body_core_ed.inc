/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_core.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** Record the operation that just committed as a history step (`sheet_history.inc`). */
static void sheet_history_record_boolean(
    bContext *C, Object *ob, Span<Object *> tools, int op_type, Object *inside, bool keep);
static void sheet_history_record_fillet(bContext *C,
                                        Object *ob,
                                        Span<CurveHistRef> refs,
                                        float radius,
                                        bool chamfer,
                                        bool tangent_chain,
                                        bool numeric);
static void sheet_history_record_faces(bContext *C,
                                       Object *ob,
                                       int type,
                                       Span<int> face_ids,
                                       float distance,
                                       float angle,
                                       int operation);

static void sheet_tag(bContext *C, Object *ob)
{
  /* A node's body is outside of Main, and the depsgraph is evaluating it: nothing to tag. */
  if (ob == nullptr || ob->data == nullptr || sheet_state().in_node) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  if (C != nullptr) {
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
    WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  }
}
