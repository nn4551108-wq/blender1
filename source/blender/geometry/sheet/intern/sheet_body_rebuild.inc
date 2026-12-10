/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Rebuilding the sheet records from the surfaces, and adopting surfaces from other objects.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

static bool face_has_nu(const Curve *cu, int nu_index)
{
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      return true;
    }
  }
  return false;
}

static void sheet_refresh_geometry(Curve *cu)
{
  const float tol = sheet_tol_of(cu);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id == 0) {
      edge.vert_a_id = vert_find_or_add(cu, edge.a, tol);
    }
    if (edge.vert_b_id == 0) {
      edge.vert_b_id = vert_find_or_add(cu, edge.b, tol);
    }
    Nurb *nu = nurb_at(cu, edge.nu_index);
    /* The ends of an edge on a side are taken from the side, which the net holds exactly: they
     * follow a net that moved, and do not drift with the stored floats. Only an edge whose
     * parameters are on that side (#6 of the side audit, memo/local_edit_core_plan.md): a stale
     * `side` would pull its vertices onto a line it left. */
    if (edge.side >= 0 && nu != nullptr && coedge_side_uv_holds(cu, &edge)) {
      float t0 = 0.0f, t1 = 1.0f, inward[3];
      edge_span(&edge, &t0, &t1);
      side_point(nu, edge.side, t0, edge.a, inward);
      side_point(nu, edge.side, t1, edge.b, inward);
    }
    vert_move(cu, edge.vert_a_id, edge.a);
    vert_move(cu, edge.vert_b_id, edge.b);
  }
}
static bool sheet_fillet_one(
    Object *ob, CurveSheetEdge *edge, float radius, bool chamfer, const char **r_err);
static bool sheet_fillet_ring(Object *ob,
                              CurveSheetEdge *edge,
                              float radius,
                              bool chamfer,
                              bool numeric,
                              const char **r_err);
static bool coedge_is_arc(Curve *cu, const CurveSheetEdge *edge);
static bool carrier_normal_at(const Nurb *nu, const float3 &p, float stol, float3 &r_n);

static const char *fillet_stage_name(const FilletStage stage)
{
  switch (stage) {
    case FILLET_STAGE_CHAIN:
      return "chain";
    case FILLET_STAGE_RAIL:
      return "rail";
    case FILLET_STAGE_SECTION:
      return "section";
    case FILLET_STAGE_END:
      return "end";
    case FILLET_STAGE_CORNER:
      return "corner";
    case FILLET_STAGE_COMMIT:
      return "commit";
  }
  return "chain";
}

/* #CornerTrace is in sheet_state.inc: the kernel state collects them. */

/** Start a trace for the hole next to `vert`; -1 when no run is collecting. */
static int corner_trace_begin(const int vert, const float3 &co)
{
  Vector<CornerTrace> *traces = sheet_state().corner_traces;
  if (traces == nullptr) {
    return -1;
  }
  CornerTrace t;
  t.vert = vert;
  t.co = co;
  traces->append(std::move(t));
  return int(traces->size()) - 1;
}

static void corner_trace_step(const int trace, const char *name, const char *result)
{
  Vector<CornerTrace> *traces = sheet_state().corner_traces;
  if (traces == nullptr || trace < 0 || trace >= traces->size()) {
    return;
  }
  (*traces)[trace].steps.append(std::string(name) + ": " +
                                ((result != nullptr) ? result : "failed"));
}

static void corner_trace_built(const int trace, const char *name)
{
  Vector<CornerTrace> *traces = sheet_state().corner_traces;
  if (traces == nullptr || trace < 0 || trace >= traces->size()) {
    return;
  }
  (*traces)[trace].built = name;
  corner_trace_step(trace, name, "ok");
}

/**
 * A vertex where three or more fillets meet. Each chain stops short of it, and the corner is
 * closed once, by one patch, after all of them are made: a corner closed by the first two
 * leaves the third no face to end on.
 */
struct FilletBlend {
  /** The vertices the chains stop short of. */
  Vector<int> verts;
  /** How far each chain at a vertex stopped short, the least of them. */
  Map<int, float> setback;
  /** The fillet faces made so far, which the corner patches leave as they are. */
  Vector<int> faces;
  /** How much further than a plain corner the chains stop short: room for the patch. */
  float scale = 1.0f;
  /** How far the chains stop short, when it was asked for (K5); zero for the plain setback. */
  float setback_fixed = 0.0f;
  /** Chamfers meet their faces at an angle, and so does the patch between them. */
  bool chamfer = false;
};

static bool sheet_fillet_chain(Object *ob,
                               const Vector<CurveSheetEdge *> &chain,
                               bool closed,
                               float radius,
                               bool chamfer,
                               bool numeric,
                               const char **r_err,
                               FilletBlend *blend = nullptr,
                               bool in_group = false,
                               FilletStage *r_stage = nullptr);
static bool sheet_fillet_blend_close(Object *ob, FilletBlend &blend, const char **r_err);
static void sheet_detach_shared(Object *ob);

void sheet_rebuild(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const bool was_empty = BLI_listbase_is_empty(&cu->sheet_faces);
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (is_face_nurb(&nu) && !face_has_nu(cu, index)) {
      CurveSheetFace *face = MEM_callocN<CurveSheetFace>("CurveSheetFace");
      face->nu_index = index;
      const IDProperty *props = IDP_GetProperties(const_cast<ID *>(&cu->id));
      const IDProperty *imported = (props != nullptr) ?
                                       IDP_GetPropertyTypeFromGroup(props, "sheet_imported", IDP_INT) :
                                       nullptr;
      if (was_empty && imported != nullptr && IDP_int_get(imported) != 0) {
        SheetDeltaOp source(cu, 0, CU_SHEET_SRC_IMPORT, index + 1);
        face->face_id = sheet_id(cu);
        sheet_delta_root(cu, face->face_id, SROLE_IMPORTED);
      }
      else {
        face->face_id = sheet_id(cu);
        sheet_delta_root(cu, face->face_id);
      }
      face->tolerance = sheet_tol_of(cu);
      /* The surfaces of a curve with no sheet yet keep the role they were given: being put in a
       * face does not change what they are for. A surface that joins a sheet that already has
       * faces is new there and starts without a role, or a body edited later would be judged
       * as the faces around it are; whoever brings it from somewhere sets what it was. */
      face->role = was_empty ? cu->surf_role : char(CU_SURF_ROLE_UNSET);
      BLI_addtail(&cu->sheet_faces, face);
      if (!add_trim_edges(cu, face, &nu)) {
        add_param_edges(cu, face, &nu);
      }
    }
    index++;
  }
  sheet_refresh_geometry(cu);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
}

bool ed_sheet_is_body(const Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return false;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  return cu->sheet_kind != 0 || !BLI_listbase_is_empty(&cu->sheet_faces);
}

void object_to_object(Object *src, Object *dst, Nurb *nu)
{
  float dst_inv[4][4], xform[4][4];
  if (!invert_m4_m4(dst_inv, dst->object_to_world().ptr())) {
    unit_m4(dst_inv);
  }
  mul_m4_m4m4(xform, dst_inv, src->object_to_world().ptr());
  const int n = nu->pntsu * std::max(nu->pntsv, 1);
  for (int i = 0; i < n; i++) {
    mul_m4_v3(xform, nu->bp[i].vec);
  }
}
