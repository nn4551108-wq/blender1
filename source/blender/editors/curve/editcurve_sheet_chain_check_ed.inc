/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_chain_check.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */
/**
 * Measure every shared edge on the exact surfaces: G0 is the largest distance between a
 * sample of the edge and either face at the UV its coedge keeps for it, G1 the largest angle
 * between the two face normals there. Edges with a continuity below G1, and edges whose faces
 * meet at more than `sharp`, are left out of G1: they are meant to be creases. The worst values are stored on the object as
 * `sheet_check_g0`, `sheet_check_g1` and `sheet_check_g1_at`.
 */
static void sheet_check(Curve *cu, const float sharp, float &r_g0, float &r_g1, float3 &r_at)
{
  r_g0 = 0.0f;
  r_g1 = 0.0f;
  r_at = float3(0.0f);
  const float cos_sharp = cosf(sharp);
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
    CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
    if (ea == nullptr || eb == nullptr || curve.uv_a == nullptr || curve.uv_b == nullptr) {
      continue;
    }
    /* An edge the modeling made a crease, as where a fillet runs into the face at its end. */
    const bool tangent = ea->continuity >= 1 && eb->continuity >= 1;
    const Nurb *na = nurb_at(cu, ea->nu_index);
    const Nurb *nb = nurb_at(cu, eb->nu_index);
    if (!is_face_nurb(na) || !is_face_nurb(nb)) {
      continue;
    }
    for (int i = 0; i < curve.co_num; i++) {
      const float3 p = curve_co(&curve, i);
      const float2 ua(&curve.uv_a[i * 2]);
      const float2 ub(&curve.uv_b[i * 2]);
      float3 qa, qb;
      sheet_face_point(na, ua.x, ua.y, qa);
      sheet_face_point(nb, ub.x, ub.y, qb);
      r_g0 = std::max({r_g0, math::distance(p, qa), math::distance(p, qb)});
      /* Normals at the ends of an edge sit on a corner of each face, where the parameter
       * lines can be degenerate: the inner samples carry the measure. */
      if (!tangent || i == 0 || i + 1 == curve.co_num) {
        continue;
      }
      /* Exact derivatives, also on a closed face, where #carrier_normal_uv takes differences. */
      RollJet ja, jb;
      if (!roll_jet(na, double2(ua.x, ua.y), ja) || !roll_jet(nb, double2(ub.x, ub.y), jb)) {
        continue;
      }
      const float3 n_a = f3(ja.n), n_b = f3(jb.n);
      const float c = fabsf(math::dot(n_a, n_b));
      if (c < cos_sharp) {
        continue;
      }
      const float angle = acosf(std::min(c, 1.0f));
      if (angle > r_g1) {
        r_g1 = angle;
        r_at = p;
      }
    }
  }
}

/** What #sheet_check_kinds finds on the edges whose kind is known. */
struct SheetKindCheck {
  /** Coedges whose loop does not run on from their end. */
  int loop_breaks = 0;
  /** Coedges whose partner does not point back, or is not the other coedge of the curve. */
  int bad_partners = 0;
  /** Edges farther from a carrier of their faces than their tolerance. */
  int off_carrier = 0;
  /** Largest distance of an edge from a carrier of its faces, and where. */
  float worst = 0.0f;
  float3 worst_at = float3(0.0f);
};

static void sheet_check_kinds(Curve *cu, SheetKindCheck &r);

static wmOperatorStatus sheet_check_exec(bContext *C, wmOperator *op)
{
  const char *err = "Sheet check failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  float g0, g1;
  float3 at;
  sheet_check(cu, RNA_float_get(op->ptr, "sharp_angle"), g0, g1, at);
  SheetKindCheck kinds;
  sheet_check_kinds(cu, kinds);
  IDProperty *group = IDP_EnsureProperties(&ob->id);
  auto set_float = [&](const char *name, const float value) {
    IDPropertyTemplate val{};
    val.f = value;
    IDP_ReplaceInGroup(group, IDP_New(IDP_FLOAT, &val, name));
  };
  auto set_int = [&](const char *name, const int value) {
    IDPropertyTemplate val{};
    val.i = value;
    IDP_ReplaceInGroup(group, IDP_New(IDP_INT, &val, name));
  };
  set_float("sheet_check_g0", g0);
  set_float("sheet_check_g1", RAD2DEGF(g1));
  set_int("sheet_check_loop_breaks", kinds.loop_breaks);
  set_int("sheet_check_bad_partners", kinds.bad_partners);
  set_int("sheet_check_off_carrier", kinds.off_carrier);
  set_float("sheet_check_kind_gap", kinds.worst);
  {
    IDPropertyTemplate val{};
    val.array.len = 3;
    val.array.type = IDP_FLOAT;
    IDProperty *prop = IDP_New(IDP_ARRAY, &val, "sheet_check_g1_at");
    memcpy(IDP_array_float_get(prop), &at.x, sizeof(float) * 3);
    IDP_ReplaceInGroup(group, prop);
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "Largest gap %.2e, largest tangent angle %.3f degrees at (%.3f, %.3f, %.3f)",
              g0,
              RAD2DEGF(g1),
              at.x,
              at.y,
              at.z);
  if (kinds.loop_breaks != 0 || kinds.bad_partners != 0 || kinds.off_carrier != 0) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Typed edges: %d loop breaks, %d unpaired coedges, %d off their carriers "
                "(largest %.2e at (%.3f, %.3f, %.3f))",
                kinds.loop_breaks,
                kinds.bad_partners,
                kinds.off_carrier,
                kinds.worst,
                kinds.worst_at.x,
                kinds.worst_at.y,
                kinds.worst_at.z);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_check(wmOperatorType *ot)
{
  ot->name = "Check Sheet";
  ot->idname = "SURFACE_OT_sheet_check";
  ot->description =
      "Measure the shared edges of the sheet on its surfaces: the largest gap between an edge "
      "and its faces, and the largest angle between the faces where they are meant to be "
      "tangent. Edges of a known kind are also checked against their loops, their partners "
      "and the carriers of their faces";
  ot->exec = sheet_check_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER;
  PropertyRNA *prop = RNA_def_float_rotation(ot->srna,
                                            "sharp_angle",
                                            0,
                                            nullptr,
                                            0.0f,
                                            float(M_PI_2),
                                            "Sharp Angle",
                                            "Edges whose faces meet at more than this are "
                                            "creases, not measured for tangency",
                                            0.0f,
                                            float(M_PI_2));
  RNA_def_property_float_default(prop, DEG2RADF(30.0f));
}
