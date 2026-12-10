/* SPDX-FileCopyrightText: 2024 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 * \brief NURBS diagnostic operators for debugging spline properties
 */

#include <cstdio>
#include <cstring>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_vector.hh"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_report.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_curve.hh"
#include "ED_screen.hh"

#include "curve_intern.hh"

/* -------------------------------------------------------------------- */
/** \name NURBS Diagnose Operator
 * \{ */


#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

namespace blender {
static wmOperatorStatus curve_nurbs_diagnose_exec(bContext *C, wmOperator *op)
{
  Object *obedit = CTX_data_edit_object(C);
  if (!obedit || !ELEM(obedit->type, OB_CURVES_LEGACY, OB_SURF)) {
    BKE_report(op->reports, RPT_ERROR, "No curve or surface object in edit mode");
    return OPERATOR_CANCELLED;
  }

  Curve *cu = (Curve *)obedit->data;
  if (!cu) {
    BKE_report(op->reports, RPT_ERROR, "No curve data");
    return OPERATOR_CANCELLED;
  }

  printf("\n=== NURBS Diagnostic Report ===\n");
  printf("Object: %s, Type: %s\n", obedit->id.name + 2, 
         (obedit->type == OB_CURVES_LEGACY) ? "CURVE/SURFACE" : "OTHER");
  printf("Curve data: %s\n", cu->id.name + 2);
  printf("Total splines: %d\n", BLI_listbase_count(&cu->nurb));

  int spline_idx = 0;
  for (Nurb &nu_ref : listbase_typed<Nurb>(cu->nurb)) {
    Nurb * nu = &nu_ref;
    printf("\n[Spline %d]\n", spline_idx);
    printf("  Type: %s\n", (nu->type == CU_NURBS) ? "NURBS" : 
                           (nu->type == CU_BEZIER) ? "BEZIER" : 
                           (nu->type == CU_POLY) ? "POLY" : "UNKNOWN");
    
    printf("  Points: U=%d, V=%d\n", nu->pntsu, nu->pntsv);
    printf("  Order: U=%d, V=%d\n", nu->orderu, nu->orderv);
    printf("  Resolution: U=%d, V=%d\n", nu->resolu, nu->resolv);
    
    /* Flags */
    printf("  Flags U: ");
    if (nu->flagu & CU_NURB_CYCLIC) printf("CYCLIC ");
    if (nu->flagu & CU_NURB_ENDPOINT) printf("ENDPOINT ");
    if (nu->flagu & CU_NURB_BEZIER) printf("BEZIER ");
    printf("\n");
    
    printf("  Flags V: ");
    if (nu->flagv & CU_NURB_CYCLIC) printf("CYCLIC ");
    if (nu->flagv & CU_NURB_ENDPOINT) printf("ENDPOINT ");
    if (nu->flagv & CU_NURB_BEZIER) printf("BEZIER ");
    printf("\n");
    
    /* Knots info */
    if (nu->knotsu) {
      int knotsu_count = KNOTSU(nu);
      printf("  Knots U: count=%d, range=[%.3f, %.3f]\n", 
             knotsu_count, nu->knotsu[0], nu->knotsu[knotsu_count-1]);
    } else {
      printf("  Knots U: NULL\n");
    }
    
    if (nu->knotsv) {
      int knotsv_count = KNOTSV(nu);
      printf("  Knots V: count=%d, range=[%.3f, %.3f]\n", 
             knotsv_count, nu->knotsv[0], nu->knotsv[knotsv_count-1]);
    } else {
      printf("  Knots V: NULL\n");
    }
    
    /* What the knots say about a surface against its role: the console and the reports. */
    if (nu->pntsv > 1) {
      namespace nq = bke::nurbs_quality;
      const nq::Quality q = nq::evaluate(
          nu, nq::role_get(CTX_data_main(C), obedit, spline_idx), nq::surface_is_exact(cu, spline_idx));
      char line[256];
      nq::describe(q, line, sizeof(line));
      printf("  Quality: %s\n", line);
      if (spline_idx < 12) {
        BKE_reportf(op->reports,
                    q.status == nq::Status::Ok ? RPT_INFO : RPT_WARNING,
                    "Spline %d: %s",
                    spline_idx,
                    line);
      }
    }

    /* Sample some control points */
    if (nu->bp) {
      printf("  Control Points (first 3):\n");
      int sample_count = min_ii(3, nu->pntsu * nu->pntsv);
      for (int i = 0; i < sample_count; i++) {
        BPoint *bp = &nu->bp[i];
        printf("    [%d]: (%.3f, %.3f, %.3f, %.3f)\n", 
               i, bp->vec[0], bp->vec[1], bp->vec[2], bp->vec[3]);
      }
    }
    
    /* Material and other properties */
    printf("  Material: %d\n", nu->mat_nr);
    printf("  Character index: %d\n", nu->charidx);
    
    spline_idx++;
  }
  
  printf("\n=== End Diagnostic Report ===\n\n");
  
  BKE_report(op->reports, RPT_INFO, "NURBS diagnostic printed to console");
  return OPERATOR_FINISHED;
}

static bool curve_nurbs_diagnose_poll(bContext *C)
{
  Object *obedit = CTX_data_edit_object(C);
  return (obedit && ELEM(obedit->type, OB_CURVES_LEGACY, OB_SURF));
}

void CURVE_OT_nurbs_diagnose(wmOperatorType *ot)
{
  /* identifiers */
  ot->name = "NURBS Diagnose";
  ot->description = "Print diagnostic information about NURBS splines to console";
  ot->idname = "CURVE_OT_nurbs_diagnose";
  
  /* api callbacks */
  ot->exec = curve_nurbs_diagnose_exec;
  ot->poll = curve_nurbs_diagnose_poll;
  
  /* flags */
  ot->flag = OPTYPE_REGISTER;
}

/** \} */
}  // namespace blender
