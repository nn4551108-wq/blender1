/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edtransform
 *
 * Drag NURBS trim control points and knot breakpoints in the image editor.
 * Breakpoint layout matches #NurbBreakpt: a U breakpoint is edited through
 * `&loc` (x) and a V breakpoint through `&_pad0` (y).
 */

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_space_types.h"

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

#include "BKE_curve.hh"

#include "DEG_depsgraph.hh"

#include "WM_api.hh"

#include "transform.hh"
#include "transform_convert.hh"

namespace blender::ed::transform {

static void nurbs_uv_to_transdata(const float aspect[2],
                                  float *uv,
                                  const float center_x,
                                  const float center_y,
                                  TransData *td,
                                  TransData2D *td2d)
{
  td2d->loc[0] = uv[0] * aspect[0];
  td2d->loc[1] = uv[1] * aspect[1];
  td2d->loc[2] = 0.0f;
  td2d->loc2d = uv;

  td->flag = TD_SELECTED;
  td->loc = td2d->loc;
  td->center[0] = center_x * aspect[0];
  td->center[1] = center_y * aspect[1];
  td->center[2] = 0.0f;
  copy_v3_v3(td->iloc, td->loc);
  td->axismtx[2][2] = 1.0f;
  unit_m3(td->mtx);
  unit_m3(td->smtx);
}

static void clamp_breaks(NurbBreakpt *breaks, const int count)
{
  if (breaks == nullptr || count < 2) {
    return;
  }
  for (int i = 1; i < count; i++) {
    if (breaks[i].loc < breaks[i - 1].loc) {
      breaks[i].loc = breaks[i - 1].loc;
    }
  }
  for (int i = count - 2; i >= 0; i--) {
    if (breaks[i].loc > breaks[i + 1].loc) {
      breaks[i].loc = breaks[i + 1].loc;
    }
  }
}

static void flush_nurbs_uv(TransInfo *t)
{
  const float inv_x = 1.0f / math::max(t->aspect[0], 1.0e-8f);
  const float inv_y = 1.0f / math::max(t->aspect[1], 1.0e-8f);
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    TransData2D *td2d = tc->data_2d;
    for (int i = 0; i < tc->data_len; i++, td2d++) {
      td2d->loc2d[0] = td2d->loc[0] * inv_x;
      td2d->loc2d[1] = td2d->loc[1] * inv_y;
    }
  }
}

static void nurbs_uv_commit(TransInfo *t, const bool keep_edit)
{
  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    if (tc->obedit == nullptr || tc->obedit->type != OB_SURF) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(tc->obedit->data);
    if (cu->editnurb == nullptr) {
      continue;
    }
    for (Nurb &nu : cu->editnurb->nurbs) {
      NurbEditKnot *ek = nu.editknot;
      if (ek != nullptr) {
        clamp_breaks(ek->breaksu, ek->num_breaksu);
        clamp_breaks(ek->breaksv, ek->num_breaksv);
        if (keep_edit) {
          for (int i = 0; i < ek->num_breaksu; i++) {
            if (ek->breaksu[i].flag & SELECT) {
              nu.flagu = eNurbKnotFlag(int(nu.flagu) | int(CU_NURB_CUSTOM));
              break;
            }
          }
          for (int i = 0; i < ek->num_breaksv; i++) {
            if (ek->breaksv[i].flag & SELECT) {
              nu.flagv = eNurbKnotFlag(int(nu.flagv) | int(CU_NURB_CUSTOM));
              break;
            }
          }
        }
        BKE_nurbs_editKnot_propagate_ek2nurb(&nu);
      }
      BKE_nurbs_cached_UV_mesh_clear(&nu, true);
    }
    DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
    WM_event_add_notifier(t->context, NC_GEOM | ND_DATA, cu);
  }
}

static void createTransNurbsUVs(bContext * /*C*/, TransInfo *t)
{
  const float aspect[2] = {math::max(t->aspect[0], 1.0e-8f), math::max(t->aspect[1], 1.0e-8f)};

  FOREACH_TRANS_DATA_CONTAINER (t, tc) {
    if (tc->obedit == nullptr || tc->obedit->type != OB_SURF) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(tc->obedit->data);
    if (cu->editnurb == nullptr) {
      continue;
    }

    int count = 0;
    for (Nurb &nu : cu->editnurb->nurbs) {
      NurbEditKnot *ek = BKE_nurbs_editKnot_get(&nu);
      if (ek != nullptr) {
        for (int i = 0; i < ek->num_breaksu; i++) {
          if (ek->breaksu[i].flag & SELECT) {
            count++;
          }
        }
        for (int i = 0; i < ek->num_breaksv; i++) {
          if (ek->breaksv[i].flag & SELECT) {
            count++;
          }
        }
      }
      for (NurbTrim &nt : nu.trims) {
        for (Nurb &trim_nu : nt.nurb_list) {
          if (trim_nu.bp == nullptr) {
            continue;
          }
          const int n = trim_nu.pntsu * math::max(trim_nu.pntsv, 1);
          for (int i = 0; i < n; i++) {
            if (trim_nu.bp[i].f1 & SELECT) {
              count++;
            }
          }
        }
      }
    }
    if (count == 0) {
      continue;
    }

    tc->data_len = count;
    tc->data = MEM_new_array_zeroed<TransData>(count, "TransNurbsUV");
    tc->data_2d = MEM_new_array_zeroed<TransData2D>(count, "TransNurbsUV2D");
    TransData *td = tc->data;
    TransData2D *td2d = tc->data_2d;

    for (Nurb &nu : cu->editnurb->nurbs) {
      NurbEditKnot *ek = nu.editknot;
      float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
      if (nu.knotsu != nullptr) {
        BKE_nurbs_uvbounds(&nu, &umin, &umax, &vmin, &vmax);
        if (nu.pntsv <= 1) {
          vmin = 0.0f;
          vmax = 1.0f;
        }
      }
      const float mid_u = (umin + umax) * 0.5f;
      const float mid_v = (vmin + vmax) * 0.5f;
      if (ek != nullptr) {
        for (int i = 0; i < ek->num_breaksu; i++) {
          if ((ek->breaksu[i].flag & SELECT) == 0) {
            continue;
          }
          /* x writes `loc`, y writes the following pad. */
          float *uv = &ek->breaksu[i].loc;
          uv[1] = mid_v;
          nurbs_uv_to_transdata(aspect, uv, ek->breaksu[i].loc, mid_v, td++, td2d++);
        }
        for (int i = 0; i < ek->num_breaksv; i++) {
          if ((ek->breaksv[i].flag & SELECT) == 0) {
            continue;
          }
          /* `_pad0, loc` so y writes the breakpoint. */
          float *uv = &ek->breaksv[i]._pad0;
          uv[0] = mid_u;
          nurbs_uv_to_transdata(aspect, uv, mid_u, ek->breaksv[i].loc, td++, td2d++);
        }
      }
      for (NurbTrim &nt : nu.trims) {
        for (Nurb &trim_nu : nt.nurb_list) {
          if (trim_nu.bp == nullptr) {
            continue;
          }
          const int n = trim_nu.pntsu * math::max(trim_nu.pntsv, 1);
          for (int i = 0; i < n; i++) {
            BPoint &bp = trim_nu.bp[i];
            if ((bp.f1 & SELECT) == 0) {
              continue;
            }
            nurbs_uv_to_transdata(aspect, bp.vec, bp.vec[0], bp.vec[1], td++, td2d++);
          }
        }
      }
    }
  }
}

static void recalcData_nurbs_uv(TransInfo *t)
{
  flush_nurbs_uv(t);
  /* Keep the live surface on the clamped knots. The transform's own vector is left
   * alone so the grab delta does not fight the clamp. */
  nurbs_uv_commit(t, false);
}

static void special_aftertrans_update_nurbs_uv(bContext * /*C*/, TransInfo *t)
{
  flush_nurbs_uv(t);
  nurbs_uv_commit(t, t->state != TRANS_CANCEL);
}

TransConvertTypeInfo TransConvertType_NurbsUV = {
    /*flags*/ (T_EDIT | T_POINTS | T_2D_EDIT),
    /*create_trans_data*/ createTransNurbsUVs,
    /*recalc_data*/ recalcData_nurbs_uv,
    /*special_aftertrans_update*/ special_aftertrans_update_nurbs_uv,
};

}  // namespace blender::ed::transform
