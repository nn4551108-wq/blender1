/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The sheet operations as pure functions (GN2 of memo/geometry_nodes_port_plan.md): one per kind
 * of construction-history step, each `body + inputs + parameters + context -> result`. A replay
 * and a geometry node run the same function; the first takes its parameters from the step
 * (`*_params_from_step`), the second from its sockets.
 *
 * A function changes nothing but its body. It reads its tools and never writes them: the kernel
 * writes the bodies it works with (their kind, their sense, a rebuilt sheet), so it gets copies.
 * It does not touch Main, the context, the depsgraph or the window manager, reports nothing and
 * hides nothing; what it made besides the body (the inside of a split) comes back in the result
 * for the caller to place. Its kernel state is its own (#SheetStateScope).
 *
 * The kernel takes objects. #sheet_op::Call puts each body on an object outside of Main for the
 * call, with the name and the transform of the object it belongs to, and at the end points every
 * reference the body got to one of those objects back at that owner (null in a node tree: a body
 * there points to itself with null).
 *
 * The functions of the other kinds are in the fragments of those kinds; this one has the frame,
 * and the Boolean and the fillet.
 * Part of sheet_kernel.cc; included after the kernel and before the history and node
 * fragments that call it.
 */

namespace sheet_op {

/* #Body, #Tool, #Context and #Result are in GEO_sheet_op.hh. */

Body body_of(Object *ob)
{
  Body body;
  body.cu = id_cast<Curve *>(ob->data);
  body.to_world = ob->object_to_world();
  body.owner = ob;
  return body;
}

Tool tool_of(const Object *ob)
{
  Tool tool;
  tool.cu = id_cast<const Curve *>(ob->data);
  tool.to_world = ob->object_to_world();
  tool.owner = ob;
  return tool;
}

Context replay_context(const CurveHistStep &step)
{
  Context ctx;
  ctx.step_id = step.step_id;
  ctx.replaying = true;
  return ctx;
}

/**
 * One call of an operation: its kernel state and the objects outside of Main the kernel gets for
 * its bodies. When it ends, the pointers the bodies got to one of its objects point to that
 * object's owner, the pointers they had before stay, and any other (to an object the kernel made
 * and freed in the call) is cleared; its objects and tool copies are freed.
 */
class Call {
 public:
  explicit Call(const Context &ctx)
  {
    scope_.state.in_node = ctx.in_node;
    scope_.state.replay_step = ctx.replaying ? ctx.step_id : 0;
    /* A node's bodies are copies for one evaluation, and nodes run on many threads at once:
     * their epochs live and go with the call. */
    if (ctx.in_node && scope_.state.delta_tables == nullptr) {
      own_tables_ = std::make_unique<SheetDeltaTables>();
      scope_.state.delta_tables = own_tables_.get();
    }
  }

  ~Call()
  {
    auto map = [&](Object *ob) -> Object * {
      for (const Held &h : held_) {
        if (ob == h.ob) {
          return const_cast<Object *>(h.owner);
        }
      }
      return kept_.contains(ob) ? ob : nullptr;
    };
    for (const Held &h : held_) {
      if (!h.copy) {
        bke::sheet::remap_objects(*h.cu, map);
      }
    }
    for (Curve *cu : adopted_) {
      bke::sheet::remap_objects(*cu, map);
      sheet_delta_forget(cu);
    }
    for (Held &h : held_) {
      h.ob->data = nullptr;
      BKE_id_free(nullptr, h.ob);
      /* Copies, the bodies the call made and a node's body (a copy for one evaluation) do not go
       * on as they are: their epochs go too. The caller starts one on the object a new body
       * goes to. */
      if (h.copy || h.made || h.owner == nullptr) {
        sheet_delta_forget(h.cu);
      }
      if (h.copy) {
        BKE_id_free(nullptr, h.cu);
      }
      if (h.snapshot) {
        BKE_id_free(nullptr, h.snapshot);
      }
    }
    for (Curve *curve : discarded_) {
      BKE_id_free(nullptr, curve);
    }
  }

  Call(const Call &) = delete;
  Call &operator=(const Call &) = delete;

  /** The object the kernel changes `body` on. */
  Object *body(Body &body)
  {
    Object *host = wrap(body.cu, body.to_world, body.owner, false);
    held_.last().snapshot = sheet_snapshot(host);
    return host;
  }

  /** A copy of `tool` on an object of its own: the kernel writes the bodies it works with. */
  Object *tool(const Tool &tool)
  {
    Curve *copy = id_cast<Curve *>(BKE_id_copy_ex(
        nullptr, &tool.cu->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
    return wrap(copy, tool.to_world, tool.owner, true);
  }

  /**
   * `cu`, a body the call makes outside of Main, on an object named and placed as `owner`, the
   * object it will go to (null: none yet). Like the body, it is the caller's after the call.
   */
  Object *extra(Curve *cu, const float4x4 &to_world, const Object *owner)
  {
    Object *ob = wrap(cu, to_world, owner, false);
    held_.last().made = true;
    return ob;
  }

  /**
   * `cu`, a body the call makes for its own use (a mirror image) and frees with it, on an object
   * named `name` at the origin.
   */
  Object *scratch(Curve *cu,
                  const char *name,
                  const float4x4 &to_world = float4x4::identity())
  {
    return wrap(cu, to_world, nullptr, true, name);
  }

  /**
   * A body the kernel made on an object of its own, which is gone: what it points to is cleared
   * at the end like a pointer of the call's bodies, none of it is kept.
   */
  void adopt(Curve *cu)
  {
    adopted_.append(cu);
  }

  /** An object the bodies may point to after the call. */
  void keep(const Object *ob)
  {
    kept_.add(ob);
  }

  /** What the call's kernel state leaves for its caller. */
  void finish(Result &r)
  {
    if (sheet_solve_cancelled(true)) {
      for (const Held &held : held_) {
        if (held.snapshot) {
          sheet_restore(held.ob, held.snapshot);
        }
      }
      for (Curve *curve : r.extra) {
        discarded_.append_non_duplicates(curve);
      }
      r.extra.clear();
      r.ok = false;
      r.why = "Sheet solve cancelled; original input retained";
      r.has_track = false;
      return;
    }
    r.seam_dirty = scope_.state.seam_dirty;
    if (scope_.state.has_local_last) {
      r.has_track = true;
      r.track = scope_.state.local_last;
    }
  }

 private:
  struct Held {
    Object *ob;
    Curve *cu;
    const Object *owner;
    /** A tool copy: the call's, freed with it. */
    bool copy;
    /** A body the call made (#extra). */
    bool made = false;
    Curve *snapshot = nullptr;
  };
  std::unique_ptr<SheetDeltaTables> own_tables_;
  SheetStateScope scope_;
  Vector<Held> held_;
  Vector<Curve *> adopted_;
  Vector<Curve *> discarded_;
  Set<const Object *> kept_;

  Object *wrap(Curve *cu,
               const float4x4 &to_world,
               const Object *owner,
               const bool copy,
               const char *name = nullptr)
  {
    if (name == nullptr) {
      name = (owner != nullptr) ? owner->id.name + 2 : "SheetNode";
    }
    Object *ob = BKE_object_add_only_object(nullptr, OB_SURF, name);
    ob->data = &cu->id;
    /* The kernel reads both: Boolean tools by their channels, most routes by the matrix. */
    if (owner != nullptr) {
      BKE_object_transform_copy(ob, owner);
    }
    else {
      BKE_object_apply_mat4(ob, to_world.ptr(), false, false);
    }
    ob->runtime->object_to_world = to_world;
    ob->runtime->world_to_object = math::invert(to_world);
    /* What each body pointed to stays an object it may point to. A pointer to an owner is one to
     * the object of that owner's body, in every body of the call: the kernel compares them. */
    bke::sheet::remap_objects(*cu, [&](Object *other) {
      kept_.add(other);
      return other;
    });
    if (owner != nullptr) {
      for (const Held &h : held_) {
        bke::sheet::remap_objects(*h.cu,
                                  [&](Object *other) { return (other == owner) ? ob : other; });
      }
    }
    bke::sheet::remap_objects(*cu, [&](Object *other) {
      if (owner != nullptr && other == owner) {
        return ob;
      }
      for (const Held &h : held_) {
        if (h.owner != nullptr && other == h.owner) {
          return h.ob;
        }
      }
      return other;
    });
    if (owner == nullptr) {
      /* In a tree a body points to itself with null. */
      for (CurveOnSurf &cos : listbase_typed<CurveOnSurf>(cu->curves_on_surf).items_mutable()) {
        if (cos.host == nullptr) {
          cos.host = ob;
        }
      }
      for (CurveSharedEdge &edge :
           listbase_typed<CurveSharedEdge>(cu->shared_edges).items_mutable())
      {
        edge.ob_a = edge.ob_a ? edge.ob_a : ob;
        edge.ob_b = edge.ob_b ? edge.ob_b : ob;
      }
    }
    held_.append({ob, cu, owner, copy, false});
    return ob;
  }
};

Result run(Body &body, const Context &ctx, const FunctionRef<void(Object *host, Result &r)> fn)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  fn(host, r);
  call.finish(r);
  return r;
}

/** The ids `refs` name on `cu`, in order and once each; how many of them name nothing. */
static int resolve(Curve *cu, const Span<CurveHistRef> refs, Vector<int> &r_ids)
{
  int lost = 0;
  for (const CurveHistRef &ref : refs) {
    Vector<int> ids;
    if (sheet_ref_resolve(cu, ref, ids) == SREF_LOST) {
      lost++;
      continue;
    }
    for (const int id : ids) {
      if (!r_ids.contains(id)) {
        r_ids.append(id);
      }
    }
  }
  return lost;
}

BooleanParams boolean_params_from_step(const CurveHistStep &step)
{
  BooleanParams p;
  p.operation = step.param_operation;
  p.tolerance = step.sheet_tol;
  return p;
}

/**
 * Union, difference or intersection of `body` with `tools`, one after the other. The faces each
 * tool brings are named by its number and by the step. On failure the body is as it was.
 */
Result boolean(Body &body, const Span<Tool> tools, const BooleanParams &p, const Context &ctx)
{
  if (tools.is_empty()) {
    return Result::failed("No tool body");
  }
  Call call(ctx);
  Object *host = call.body(body);
  Curve *cu = body.cu;
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    sheet_rebuild(host);
  }
  if (p.tolerance > 0.0f) {
    cu->sheet_tol = p.tolerance;
  }
  Vector<Object *> tool_obs;
  for (const Tool &tool : tools) {
    tool_obs.append(call.tool(tool));
  }
  Curve *snapshot = sheet_snapshot(host);
  const char *msg = "Sheet boolean failed";
  const int status = sheet_boolean_run(host, tool_obs, p.operation, ctx.step_id, &msg);
  Result r;
  r.why = msg;
  if (status < 0) {
    sheet_restore(host, snapshot);
    sheet_validate(host, "boolean.rollback");
  }
  else {
    sheet_validate(host, "boolean.commit");
    r.ok = true;
  }
  BKE_id_free(nullptr, snapshot);
  call.finish(r);
  return r;
}

/** Put a copy of the sheet of `src` on `dst`, whose epoch starts again at it. */
static bool sheet_copy_body(Object *dst, Object *src)
{
  if (dst == nullptr || src == nullptr || dst->data == nullptr || src->data == nullptr) {
    return false;
  }
  Curve *tmp = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, static_cast<ID *>(src->data), nullptr, LIB_ID_COPY_LOCALIZE));
  if (tmp == nullptr) {
    return false;
  }
  BKE_curve_sheet_swap(id_cast<Curve *>(dst->data), tmp);
  BKE_id_free(nullptr, tmp);
  /* None of the elements `dst` had are left, and the copy brought its tags along: the epoch
   * starts again at the copy, as after a clear. */
  sheet_delta_begin(id_cast<Curve *>(dst->data));
  return true;
}

/**
 * Split `body` by `tools`: what is outside of them stays in the body, what is inside comes back
 * as `extra[0]`, a copy of `inside` (the object it goes to; null: none, the body is copied)
 * whose sheet is the inside. A split the Boolean refuses goes as polygons when there is one
 * tool, with the plane of the cut block's face nearest the body (K6). On failure the body is as
 * it was.
 */
Result split(Body &body, const Span<Tool> tools, const Object *inside, const Context &ctx)
{
  if (tools.is_empty()) {
    return Result::failed("the splitting body is gone");
  }
  Call call(ctx);
  Object *host = call.body(body);
  Vector<Object *> tool_obs;
  for (const Tool &tool : tools) {
    tool_obs.append(call.tool(tool));
  }
  Curve *host_snap = sheet_snapshot(host);
  /* The inside is a copy of the object it goes to (without one, of the body and none of its
   * history) holding the whole body to begin with. */
  const Curve *from = (inside != nullptr) ? id_cast<const Curve *>(inside->data) : body.cu;
  Curve *inner_cu = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &from->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  if (inside == nullptr) {
    sheet_hist_clear(inner_cu);
  }
  Object *inner = call.extra(
      inner_cu, inside != nullptr ? inside->object_to_world() : body.to_world, inside);
  const char *msg = "Split failed";
  bool ok = host_snap != nullptr && sheet_copy_body(inner, host);
  for (Object *tool : tool_obs) {
    ok = ok && ed_sheet_boolean_tool(inner, tool, 2, &msg) >= 0;
    if (!ok) {
      break;
    }
  }
  for (Object *tool : tool_obs) {
    ok = ok && ed_sheet_boolean_tool(host, tool, 1, &msg) >= 0;
    if (!ok) {
      break;
    }
  }
  if (!ok && host_snap != nullptr && tool_obs.size() == 1) {
    sheet_restore(host, host_snap);
    float3 origin(0.0f), normal(0.0f);
    const bool plane = split_plane_of_block(tool_obs[0], host, origin, normal);
    if (std::getenv("SHEET_SPLIT_WHY") != nullptr) {
      fprintf(stderr,
              "SHEET_SPLIT_WHY replay plane=%d origin=(%g %g %g) normal=(%g %g %g)\n",
              int(plane),
              origin.x,
              origin.y,
              origin.z,
              normal.x,
              normal.y,
              normal.z);
    }
    if (plane && sheet_copy_body(inner, host)) {
      const char *why = msg;
      Curve *again = sheet_snapshot(host);
      if (sheet_split_planar(host, inner, origin, normal, &why) > 0) {
        ok = true;
      }
      else {
        msg = why;
        if (again != nullptr) {
          sheet_restore(host, again);
        }
      }
      if (again != nullptr) {
        BKE_id_free(nullptr, again);
      }
    }
  }
  ok = ok && sheet_split_verify(host, inner, host_snap, &msg);
  Result r;
  if (!ok) {
    if (host_snap != nullptr) {
      sheet_restore(host, host_snap);
      BKE_id_free(nullptr, host_snap);
    }
    BKE_id_free(nullptr, inner_cu);
    r.why = msg;
    call.finish(r);
    return r;
  }
  BKE_id_free(nullptr, host_snap);
  sheet_validate(host, "boolean-split.commit");
  sheet_validate(inner, "boolean-split.commit");
  r.ok = true;
  r.extra.append(inner_cu);
  call.finish(r);
  return r;
}

/** The parameters of `step`, its radius as the caller evaluated it at the frame. */
FilletParams fillet_params_from_step(const CurveHistStep &step, const float radius)
{
  FilletParams p;
  p.radius = radius;
  /* A step from before A4 kept the end radius in its depth and the law in its direction. */
  const bool law_fields = step.sheet_radius_end > 0.0f;
  p.radius_end = law_fields ? step.sheet_radius_end : step.param_depth;
  p.law_dir = float3(law_fields ? step.sheet_law_dir : step.extrude_dir);
  p.chamfer = step.param_profile == 1;
  /* A chamfer by two distances or by a distance and an angle; zero on older steps. */
  p.distance_b = p.chamfer ? step.sheet_distance_b : 0.0f;
  p.tangent_chain = step.param_operation != 0;
  p.numeric = step.param_count != 0;
  /* A step from before A4 kept the setback in its angle. */
  p.setback = std::max(step.sheet_setback > 0.0f ? step.sheet_setback : step.param_angle, 0.0f);
  return p;
}

/**
 * Round (or chamfer) the edges `refs` name by their tags, or with no references the edges with
 * the ids `edge_ids`. The body is sewn first and stays sewn; a fillet that fails is undone.
 */
Result fillet(Body &body,
              const Span<CurveHistRef> refs,
              const Span<int> edge_ids,
              const FilletParams &p,
              const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Curve *cu = body.cu;
  auto trace = [&](const char *when, const Span<int> ids) {
    if (getenv("HIST_TRACE") == nullptr) {
      return;
    }
    for (const int id : ids) {
      const CurveSheetEdge *e = edge_by_id(cu, id);
      const CurveSheetEdge *q = (e != nullptr) ? edge_by_id(cu, e->partner_edge_id) : nullptr;
      fprintf(stderr,
              "HIST_FILLET %s shared=%d coedges=%d/%d rows:",
              when,
              id,
              e ? e->edge_id : 0,
              q ? q->edge_id : 0);
      for (const CurveSheetTag &t : cu->sheet_tags) {
        if ((e && t.elem_id == e->edge_id) || (q && t.elem_id == q->edge_id)) {
          fprintf(stderr,
                  " [%d r%d s%d k%d d%d]",
                  t.elem_id,
                  t.role,
                  t.source_kind,
                  t.source_key,
                  t.sub_depth);
        }
      }
      fprintf(stderr, "\n");
    }
  };
  {
    Vector<int> before;
    resolve(cu, refs, before);
    trace("before-sew", before);
  }
  sheet_sew(host);
  Result r;
  Vector<int> todo;
  if (!refs.is_empty()) {
    r.lost_refs = resolve(cu, refs, todo);
    if (r.lost_refs > 0 || todo.is_empty()) {
      r.lost_refs = std::max(r.lost_refs, 1);
      r.why = "An edge it rounds can no longer be found";
      call.finish(r);
      return r;
    }
  }
  else {
    for (const int id : edge_ids) {
      if (edge_by_id(cu, id) == nullptr) {
        r.why = "An edge id is not on the body";
        call.finish(r);
        return r;
      }
      todo.append(id);
    }
  }
  if (todo.is_empty()) {
    r.why = "No edge to round";
    call.finish(r);
    return r;
  }
  trace("resolved", todo);
  if (!p.edge_laws.is_empty()) {
    const char *why = "Variable fillet batch failed";
    if (p.chamfer || p.radius_end > 0.0f || p.edge_laws.size() != todo.size()) {
      r.why = "Explicit edge laws require one row per selected edge and cannot be a chamfer";
    }
    else {
      bool complete = true;
      for (const int id : todo) {
        complete &= std::any_of(p.edge_laws.begin(), p.edge_laws.end(), [&](const auto &law) {
          return law.edge_id == id;
        });
      }
      r.ok = complete && sheet_fillet_variable_batch(host, p.edge_laws, &why);
      if (!r.ok) {
        r.why = complete ? why : "An explicit edge law does not name the selected edge";
      }
    }
    call.finish(r);
    return r;
  }
  if (p.radius_end > 0.0f) {
    const char *why = "Variable fillet failed";
    r.ok = todo.size() == 1 &&
           sheet_fillet_variable(host,
                                 todo[0],
                                 p.radius,
                                 p.radius_end,
                                 math::length_squared(p.law_dir) > 0.0f ? &p.law_dir : nullptr,
                                 nullptr,
                                 &why);
    if (!r.ok) {
      r.why = why;
    }
    call.finish(r);
    return r;
  }
  FilletOpts opts;
  opts.edge_radii = p.edge_radii;
  opts.radius = p.radius;
  opts.chamfer = p.chamfer;
  opts.distance_b = p.chamfer ? p.distance_b : 0.0f;
  opts.tangent_chain = p.tangent_chain;
  opts.numeric = p.numeric;
  opts.setback = p.setback;
  if (!p.edge_radii.is_empty()) {
    SheetKernelState &state = sheet_state();
    const bool previous_has_track = state.has_local_last;
    const SheetLocalTrack previous_track = state.local_last;
    const SheetLocalResult result = sheet_local_commit(
        host, [&](Curve *before, SheetLocalCheck &check) {
          check.name = "fillet-table";
          check.solid = before->sheet_kind == CU_SHEET_KIND_SOLID;
          check.validate_stage = "fillet-table.commit";
          check.why = "The edge radius table did not produce a valid complete body";
          const FilletResult res = sheet_fillet_apply(host, todo, opts);
          if (res.made == 0 || res.skipped != 0 || !res.degraded_verts.is_empty()) {
            return SheetLocalResult::failed(res.why);
          }
          return SheetLocalResult::done();
        });
    r.ok = result.ok();
    if (!r.ok) {
      state.has_local_last = previous_has_track;
      state.local_last = previous_track;
      r.why = result.why;
    }
  }
  else {
    const FilletResult res = sheet_fillet_apply(host, todo, opts);
    r.ok = res.made != 0;
    for (const FilletSkip &skip : res.skipped_edges) {
      r.skipped_fillets.append({skip.end_vert[0],
                                skip.end_vert[1],
                                skip.why != nullptr ? skip.why : "Fillet could not be rebuilt"});
    }
    if (!r.ok) {
      r.why = res.why;
    }
  }
  call.finish(r);
  return r;
}

/** \} */

}  // namespace sheet_op
