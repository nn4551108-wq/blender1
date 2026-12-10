/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The kernel as geometry nodes call it (M2 of GN1 in memo/geometry_nodes_port_plan.md): the
 * functions of GEO_sheet_nodes.hh. Each one runs the operation a history replay runs
 * (`sheet_op.inc`), on a curve outside of Main. Unlike a replay, nothing is hidden,
 * tagged or reported: the node says what went wrong.
 * Part of sheet_kernel.cc.
 */

void ed_sheet_node_curve_free(Curve *cu)
{
  if (cu != nullptr) {
    sheet_delta_forget(cu);
    BKE_id_free(nullptr, cu);
  }
}

void ed_sheet_unlink_object(Curve *cu, const Object *gone)
{
  if (cu != nullptr && gone != nullptr) {
    bke::sheet::remap_objects(*cu, [&](Object *ob) { return (ob == gone) ? nullptr : ob; });
  }
}

void ed_sheet_node_surface_free(Object *ob)
{
  if (ob == nullptr) {
    return;
  }
  /* The curve first: it may point to the object. */
  Curve *cu = id_cast<Curve *>(ob->data);
  ob->data = nullptr;
  ed_sheet_node_curve_free(cu);
  BKE_id_free(nullptr, ob);
}

/** A node runs the kernel: its body is evaluated in the depsgraph. */
static sheet_op::Context sheet_node_context(const int step_id = 0)
{
  sheet_op::Context ctx;
  ctx.step_id = step_id;
  ctx.replaying = step_id != 0;
  ctx.in_node = true;
  return ctx;
}

/** A body in a tree: it belongs to no object and points to itself with null. */
static sheet_op::Body sheet_node_body(Curve &body, const float4x4 &to_world)
{
  sheet_op::Body b;
  b.cu = &body;
  b.to_world = to_world;
  return b;
}

bool sheet_node_boolean(Curve &body,
                               const float4x4 &to_world,
                               const Span<bke::sheet::ToolBody> tools,
                               const int operation,
                               const float tolerance,
                               const int step_id,
                               std::string &r_error)
{
  if (tools.is_empty()) {
    r_error = "No tool body";
    return false;
  }
  Vector<sheet_op::Tool> tool_in;
  for (const bke::sheet::ToolBody &tool : tools) {
    if (tool.curve == nullptr || BLI_listbase_is_empty(&tool.curve->sheet_faces)) {
      r_error = "A tool has no sheet body";
      return false;
    }
    sheet_op::Tool t;
    t.cu = tool.curve;
    t.to_world = tool.to_world;
    tool_in.append(t);
  }
  sheet_op::Body b = sheet_node_body(body, to_world);
  sheet_op::BooleanParams p;
  p.operation = operation;
  p.tolerance = tolerance;
  const sheet_op::Result r = sheet_op::boolean(b, tool_in, p, sheet_node_context(step_id));
  if (!r.ok) {
    r_error = r.why;
  }
  return r.ok;
}

bool sheet_node_fillet(Curve &body,
                              const float4x4 &to_world,
                              const Span<CurveHistRef> refs,
                              const Span<int> edge_ids,
                              const bke::sheet::FilletParams &params,
                              std::string &r_error)
{
  sheet_op::FilletParams p;
  p.edge_radii = params.edge_radii;
  p.edge_laws = params.edge_laws;
  p.radius = params.radius;
  p.radius_end = params.radius_end;
  p.law_dir = params.law_dir;
  p.chamfer = params.chamfer;
  p.distance_b = params.chamfer ? params.distance_b : 0.0f;
  p.tangent_chain = params.tangent_chain;
  p.setback = params.setback;
  p.numeric = params.numeric;
  sheet_op::Body b = sheet_node_body(body, to_world);
  const sheet_op::Result r = sheet_op::fillet(b, refs, edge_ids, p, sheet_node_context());
  if (!r.ok) {
    r_error = r.why;
  }
  return r.ok;
}

bool sheet_node_pull(Curve &body,
                            const float4x4 &to_world,
                            const Span<CurveHistRef> refs,
                            const Span<int> face_ids,
                            const float distance,
                            std::string &r_error)
{
  sheet_op::Body b = sheet_node_body(body, to_world);
  sheet_op::PullParams p;
  p.distance = distance;
  /* The first reference names the face, as a pull step keeps it. */
  const sheet_op::Result r = sheet_op::pull(b,
                                            refs.take_front(std::min<int64_t>(refs.size(), 1)),
                                            face_ids.is_empty() ? 0 : face_ids[0],
                                            p,
                                            sheet_node_context());
  if (!r.ok) {
    r_error = r.why;
  }
  return r.ok;
}

/**
 * What #ed_curve_history_append_sheet_feature keeps on a body for #profile_sketch: a feature step
 * that read `params.sketch_object`. Nothing replays it; the body only says where it came from.
 */
static void sheet_node_note_feature(Curve *cu, const bke::sheet::FeatureParams &params)
{
  if (params.sketch_object == nullptr) {
    return;
  }
  CurveHistStep *step = MEM_callocN<CurveHistStep>(__func__);
  step->type = CU_HIST_SHEET_FEATURE;
  step->step_id = params.step_id;
  step->param_operation = params.operation;
  CurveHistInput *in = MEM_callocN<CurveHistInput>(__func__);
  in->ob = const_cast<Object *>(params.sketch_object);
  BLI_addtail(&step->inputs, in);
  BLI_addtail(&cu->hist_steps, step);
}

bool sheet_node_sketch_feature(Curve *body,
                                      const float4x4 &body_to_world,
                                      const Curve &sketch,
                                      const float4x4 &sketch_to_world,
                                      const Span<CurveHistRegion> regions,
                                      const bke::sheet::FeatureParams &params,
                                      Curve **r_new_body,
                                      std::string &r_error)
{
  if (params.operation != 0 && body == nullptr) {
    r_error = "Join, cut and intersect need a body";
    return false;
  }
  if (params.through_all && body == nullptr) {
    r_error = "Through All needs a body to go through";
    return false;
  }
  sheet_op::Call call(sheet_node_context(params.step_id));
  /* The sketch is only read: #sketch_region_faces writes nothing in a node. */
  Object *sketch_ob = BKE_object_add_only_object(nullptr, OB_CURVES_LEGACY, "SheetNodeSketch");
  sketch_ob->data = const_cast<ID *>(&sketch.id);
  BKE_object_apply_mat4(sketch_ob, sketch_to_world.ptr(), false, false);
  sketch_ob->runtime->object_to_world = sketch_to_world;
  sketch_ob->runtime->world_to_object = math::invert(sketch_to_world);
  Object *host = nullptr;
  if (body != nullptr) {
    sheet_op::Body b = sheet_node_body(*body, body_to_world);
    host = call.body(b);
  }
  SketchFeatureParams fp;
  const float3 dir = params.direction;
  if (math::length_squared(dir) > 1.0e-12f) {
    copy_v3_v3(fp.dir, math::normalize(dir) * params.depth);
  }
  else {
    zero_v3(fp.dir);
    fp.normal_depth = params.depth;
  }
  fp.start = params.start;
  fp.operation = params.operation;
  fp.through_all = params.through_all;
  fp.symmetric = params.symmetric;
  fp.draft = params.draft;
  fp.section = params.section;
  fp.face_id = params.face_id;
  fp.face_from = params.face_from;
  fp.face_to = params.face_to;
  if (fp.face_id != 0) {
    fp.face_ob = host;
    if (params.face_body) {
      sheet_op::Tool face;
      face.cu = params.face_body->curve;
      face.to_world = params.face_body->to_world;
      fp.face_ob = call.tool(face);
    }
    if (fp.face_ob == nullptr) {
      sketch_ob->data = nullptr;
      BKE_id_free(nullptr, sketch_ob);
      r_error = "A supporting face needs a sheet body";
      return false;
    }
    if (params.face_ref) {
      fp.face_id = ed_sheet_ref_face_resolve(fp.face_ob, *params.face_ref);
      if (fp.face_id == 0) {
        sketch_ob->data = nullptr;
        BKE_id_free(nullptr, sketch_ob);
        r_error = "The face the sketch stands on is gone";
        return false;
      }
    }
  }
  if (params.pillow) {
    fp.pillow = *params.pillow;
  }
  fp.regions = regions;
  /* A new body of recorded regions is their one merged face. */
  if (params.operation == 0 && !regions.is_empty()) {
    fp.only_region = 0;
  }
  Curve *made = nullptr;
  fp.r_node_body = &made;
  const char *msg = "Sketch feature failed";
  const int done = ed_sketch_feature_run(sketch_ob, host, fp, &msg);
  sketch_ob->data = nullptr;
  BKE_id_free(nullptr, sketch_ob);
  if (done < 0) {
    r_error = msg;
    return false;
  }
  /* The sketch object is the file's, not one of the call: the note may point to it. */
  call.keep(params.sketch_object);
  if (params.operation == 0) {
    if (made == nullptr) {
      r_error = "No body was made";
      return false;
    }
    /* Its tags are written; it goes on as a curve the caller owns, pointing to none of ours. */
    call.adopt(made);
    sheet_node_note_feature(made, params);
    *r_new_body = made;
  }
  else {
    sheet_node_note_feature(body, params);
  }
  return true;
}

/**
 * The references a node names: `refs`, else references made now to the elements `ids` of the
 * body coming in (faces or edges by `kind`), so that the step finds them as a replay would.
 */
static Vector<CurveHistRef> sheet_node_refs(Curve &body,
                                            const Span<CurveHistRef> refs,
                                            const Span<int> ids,
                                            const short kind)
{
  if (!refs.is_empty() || ids.is_empty()) {
    return Vector<CurveHistRef>(refs);
  }
  Vector<CurveHistRef> made;
  if (kind == CU_SHEET_TAG_EDGE) {
    sheet_refs_of_edges(&body, ids, made);
  }
  else {
    sheet_refs_of_faces(&body, ids, made);
  }
  return made;
}

bool sheet_node_local(Curve &body,
                      const float4x4 &to_world,
                      const Span<CurveHistRef> refs,
                      const Span<int> ids,
                      const SheetNodeLocal &params,
                      const int step_id,
                      std::string &r_error)
{
  const short kind = (params.kind == SheetNodeLocal::Kind::Extend) ? CU_SHEET_TAG_EDGE :
                                                                     CU_SHEET_TAG_FACE;
  const Vector<CurveHistRef> elems = sheet_node_refs(body, refs, ids, kind);
  sheet_op::Body b = sheet_node_body(body, to_world);
  const sheet_op::Context ctx = sheet_node_context(step_id);
  sheet_op::Result r;
  switch (params.kind) {
    case SheetNodeLocal::Kind::Offset: {
      sheet_op::OffsetParams p;
      p.distance = params.distance;
      p.with_tangent = params.with_tangent;
      p.radius_grows = params.radius_grows;
      p.face_distances = params.face_distances;
      r = sheet_op::offset(b, elems, p, ctx);
      break;
    }
    case SheetNodeLocal::Kind::Draft:
      r = sheet_op::draft(b, elems, params.angle, ctx, params.face_angles);
      break;
    case SheetNodeLocal::Kind::Shell: {
      sheet_op::ShellParams p;
      p.mode = params.shell_mode;
      p.thickness = params.distance;
      p.face_thicknesses = params.face_thicknesses;
      r = sheet_op::shell(b, elems, p, ctx);
      break;
    }
    case SheetNodeLocal::Kind::Extend: {
      sheet_op::ExtendParams p;
      p.distance = params.distance;
      p.side_plus_one = params.extend_side;
      /* As the operator records it: the side of the face the open edge is on, which finds the
       * edge when its tags name no source (an open edge has no partner to be named by). */
      if (refs.is_empty() && !ids.is_empty()) {
        if (const CurveSheetEdge *edge = edge_by_id(&body, ids[0])) {
          p.side_plus_one = edge->side + 1;
        }
      }
      r = sheet_op::extend(b, elems, p, ctx);
      break;
    }
    case SheetNodeLocal::Kind::DeleteFace:
      r = sheet_op::heal(b, elems, ctx);
      break;
  }
  if (!r.ok) {
    r_error = r.why.empty() ? "The step failed" : r.why;
  }
  return r.ok;
}

bool sheet_node_mirror(Curve &body,
                       const float4x4 &to_world,
                       const float3 &origin,
                       const float3 &normal,
                       const bool unite,
                       const int step_id,
                       std::string &r_error)
{
  sheet_op::Tool source;
  source.cu = &body;
  source.to_world = to_world;
  sheet_op::MirrorParams p;
  p.origin = origin;
  p.normal = normal;
  p.unite = unite;
  sheet_op::Body b = sheet_node_body(body, to_world);
  /* The source is read into a copy before the body changes. */
  const sheet_op::Result r = sheet_op::mirror(b, source, p, sheet_node_context(step_id));
  if (!r.ok) {
    r_error = r.why;
  }
  return r.ok;
}

/** An empty surface curve outside of Main, as #ed_sheet_node_surface_new makes them. */
static Curve *sheet_node_curve_new(const char *name)
{
  Curve *cu = static_cast<Curve *>(BKE_libblock_alloc(
      nullptr, ID_CU_LEGACY, name, LIB_ID_CREATE_NO_MAIN | LIB_ID_CREATE_NO_USER_REFCOUNT));
  BKE_curve_init(cu, OB_SURF);
  cu->flag |= CU_3D;
  return cu;
}

bool sheet_node_ring(const float4x4 &to_world,
                     const float inner,
                     const float thickness,
                     const float width,
                     const float shank,
                     const float cavity,
                     const int step_id,
                     Curve **r_body,
                     std::string &r_error)
{
  Curve *cu = sheet_node_curve_new("Ring");
  sheet_op::Body b = sheet_node_body(*cu, to_world);
  sheet_op::RingParams p;
  p.inner = inner;
  p.thickness = thickness;
  p.width = width;
  p.shank = shank;
  p.cavity = cavity;
  const sheet_op::Result r = sheet_op::ring(b, p, sheet_node_context(step_id));
  if (!r.ok) {
    r_error = r.why;
    ed_sheet_node_curve_free(cu);
    return false;
  }
  *r_body = cu;
  return true;
}

bool sheet_node_wrap(Curve &body,
                     const float4x4 &to_world,
                     const float radius,
                     const float overlap,
                     const int step_id,
                     std::string &r_error)
{
  sheet_op::Body b = sheet_node_body(body, to_world);
  const sheet_op::Result r = sheet_op::wrap(b, radius, overlap, sheet_node_context(step_id));
  if (!r.ok) {
    r_error = r.why;
  }
  return r.ok;
}

bool sheet_node_imprint(Curve &body,
                        const float4x4 &to_world,
                        const Curve &sketch,
                        const float4x4 &sketch_to_world,
                        const Span<CurveHistRef> refs,
                        const Span<int> ids,
                        const Span<CurveHistRegion> regions,
                        const int step_id,
                        std::string &r_error)
{
  const Vector<CurveHistRef> face = sheet_node_refs(body, refs, ids, CU_SHEET_TAG_FACE);
  if (face.is_empty()) {
    r_error = "Name the face to press the sketch into";
    return false;
  }
  /* The sketch is only read. */
  Object *sketch_ob = BKE_object_add_only_object(nullptr, OB_CURVES_LEGACY, "SheetNodeSketch");
  sketch_ob->data = const_cast<ID *>(&sketch.id);
  BKE_object_apply_mat4(sketch_ob, sketch_to_world.ptr(), false, false);
  sketch_ob->runtime->object_to_world = sketch_to_world;
  sketch_ob->runtime->world_to_object = math::invert(sketch_to_world);
  sheet_op::Body b = sheet_node_body(body, to_world);
  const sheet_op::Result r = sheet_op::imprint(
      b, sketch_ob, face[0], regions, sheet_node_context(step_id));
  sketch_ob->data = nullptr;
  BKE_id_free(nullptr, sketch_ob);
  if (!r.ok) {
    r_error = r.why;
  }
  return r.ok;
}
