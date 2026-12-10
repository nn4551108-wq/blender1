/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_report.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"
#include "ED_curve.hh"
#include "MEM_guardedalloc.h"

#include "transform.hh"
#include "transform_convert.hh"

namespace blender::ed::transform {

static void free_sheet_transform(TransInfo *, TransDataContainer *, TransCustomData *custom)
{
  ED_curve_sheet_transform_free(static_cast<SheetElementTransform *>(custom->data));
  custom->data = nullptr;
}

static void create_sheet_transform(bContext *C, TransInfo *t)
{
  if (!ELEM(t->mode, TFM_TRANSLATION, TFM_ROTATION, TFM_RESIZE, TFM_TRACKBALL)) {
    BKE_report(t->reports, RPT_WARNING, "Sheet components support Move, Rotate and Scale");
    return;
  }
  SheetElementTransform *session = ED_curve_sheet_transform_begin(C, t->reports);
  if (!session) {
    return;
  }
  TransDataContainer *tc = t->data_container;
  tc->custom.type.data = session;
  tc->custom.type.free_cb = free_sheet_transform;
  const MutableSpan<SheetTransformGroup> groups = ED_curve_sheet_transform_groups(session);
  tc->data_len = int(groups.size()) * 4;
  tc->data = MEM_new_array_zeroed<TransData>(tc->data_len, "Sheet component transform");
  int i = 0;
  for (SheetTransformGroup &group : groups) {
    for (float3 &point : group.positions) {
      TransData &td = tc->data[i++];
      td.loc = point;
      copy_v3_v3(td.iloc, point);
      copy_v3_v3(td.center, group.center);
      td.flag = TD_SELECTED;
      td.factor = 1.0f;
      unit_m3(td.mtx);
      unit_m3(td.smtx);
      unit_m3(td.axismtx);
      td.extra = group.owner;
    }
  }
}

static void recalc_sheet_transform(TransInfo *t)
{
  auto *session = static_cast<SheetElementTransform *>(t->data_container->custom.type.data);
  if (session && t->state != TRANS_CANCEL) {
    ED_curve_sheet_transform_update(t->context, session);
  }
}

static void finish_sheet_transform(bContext *C, TransInfo *t)
{
  auto *session = static_cast<SheetElementTransform *>(t->data_container->custom.type.data);
  if (session) {
    if (!ED_curve_sheet_transform_end(C, session, t->state == TRANS_CANCEL, t->reports)) {
      t->state = TRANS_CANCEL;
    }
  }
}

TransConvertTypeInfo TransConvertType_Sheet = {
    /*flags*/ T_POINTS | T_NO_PROJECT,
    /*create_trans_data*/ create_sheet_transform,
    /*recalc_data*/ recalc_sheet_transform,
    /*special_aftertrans_update*/ finish_sheet_transform,
};

}  // namespace blender::ed::transform
