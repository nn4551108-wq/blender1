/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup overlay
 *
 * Boundary edges of NURBS surfaces (OB_SURF) in object and edit mode: sheet
 * edges, natural boundaries and trim loops. Edges are sampled on the exact
 * surface and subdivided until the chord is within half a pixel on screen, so
 * they stay smooth at any zoom independent of the tessellation resolution.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <memory>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_view3d_types.h"

#include "BKE_geometry_set.hh"
#include "BKE_geometry_set_instances.hh"

#include "BKE_curve.hh"

#include "GPU_batch.hh"
#include "GPU_vertex_buffer.hh"
#include "GPU_vertex_format.hh"

#include "DRW_render.hh"
#include "ED_curve.hh"
#include "UI_resources.hh"

#include "overlay_base.hh"

namespace blender::draw::overlay {

class NurbsEdges : Overlay {
 private:
  using OwnedBatch = BatchPtr;

  struct Vert {
    float3 pos;
    float4 color;
  };
  static_assert(sizeof(Vert) == sizeof(float) * 7, "Edge vertex must be tightly packed");

  /** Per object view data for the screen error test. */
  struct Projector {
    float4x4 local_to_object;
    float4x4 obj_to_clip;
    float2 half_size;
    float3 eye;
    float3 toward_eye;
    bool persp;
    float bias;
  };

  PassSimple ps_ = {"NURBS Edges"};
  Vector<OwnedBatch> owned_batches_;
  bool has_draw_ = false;
  bool select_edges_ = false;
  bool source_colors_ = false;

  float4x4 persmat_ = float4x4::identity();
  float4x4 viewinv_ = float4x4::identity();
  float2 viewport_size_ = float2(1.0f);
  bool persp_ = true;
  /** World size of one pixel: per unit of eye distance in perspective, absolute in ortho. */
  float px_world_ = 1.0e-3f;
  float tol_px_ = 0.5f;

  /* Subdivision limits: 2^12 pieces per starting segment, and a vertex budget per object. */
  static constexpr int max_depth = 12;
  static constexpr int max_verts = 400000;
  /* Depth lift of the lines, in pixel footprints. A cap seen at 15 degrees changes depth by
   * about 2 footprints per pixel, so a fraction of a footprint lost to it every few pixels. */
  static constexpr float lift_px = 3.0f;

 public:
  void begin_sync(Resources &res, const State &state) final
  {
    ps_.init();
    owned_batches_.clear();
    has_draw_ = false;
    enabled_ = state.is_space_v3d() && state.v3d != nullptr && state.rv3d != nullptr &&
               !state.hide_overlays && !res.is_selection() && !state.is_depth_only_drawing;
    if (!enabled_) {
      return;
    }
    source_colors_ = state.v3d->overlay.sheet_edge_sources;
    select_edges_ = state.scene->toolsettings->sheet_select_mode == CU_SHEET_SEL_EDGE;
    const RegionView3D &rv3d = *state.rv3d;
    persmat_ = float4x4(rv3d.persmat);
    viewinv_ = float4x4(rv3d.viewinv);
    persp_ = rv3d.is_persp != 0;
    viewport_size_ = math::max(DRWContext::get_active().viewport_size_get(), float2(1.0f));
    /* winmat[1][1] is 1 / tan(half fov) in perspective and 1 / half height in ortho. */
    px_world_ = 2.0f / (std::max(fabsf(rv3d.winmat[1][1]), 1.0e-6f) * viewport_size_.y);
    /* Coarser while orbiting; the half pixel pass comes back when the view stops. */
    tol_px_ = (rv3d.runtime->tags & bke::RV3D_TAG_NAVIGATING) ? 1.5f : 0.5f;

    ps_.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_DEPTH | DRW_STATE_DEPTH_LESS_EQUAL,
                  state.clipping_plane_count);
    ps_.shader_set(res.shaders->nurbs_edge.get());
    ps_.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
    ps_.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
    /* Read at submit time; the instance sets it from the view before drawing. */
    ps_.push_constant("ndc_offset_factor", &state.ndc_offset_factor);
  }

  void object_sync(Manager &manager,
                   const ObjectRef &ob_ref,
                   Resources &res,
                   const State &state) final
  {
    if (!enabled_) {
      return;
    }
    Object *ob = ob_ref.object;
    if (ob->type != OB_SURF || ob->data == nullptr || (ob->base_flag & BASE_FROM_DUPLI) != 0) {
      return;
    }
    Vector<Vert> verts;
    /* Bodies a node tree made (GN6 of memo/geometry_nodes_port_plan.md): the object's own data
     * holds none of them, each lies by its matrix in the object's space. */
    const bke::GeometrySet evaluated = bke::object_get_evaluated_geometry_set(*ob);
    if (const bke::SheetComponent *sheets = evaluated.get_component<bke::SheetComponent>()) {
      for (const int i : IndexRange(sheets->bodies_num())) {
        const Curve &body = *sheets->get(i);
        if (!BLI_listbase_is_empty(&body.sheet_edges)) {
          append_sheet_edges(body, make_projector(*ob, sheets->transform(i)), false, verts);
        }
      }
      if (!verts.is_empty()) {
        Batch *batch = upload(verts);
        if (batch != nullptr) {
          ps_.draw(batch, manager.unique_handle(ob_ref));
          has_draw_ = true;
        }
        return;
      }
    }

    Curve &curve = DRW_object_get_data_for_drawing<Curve>(*ob);
    ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(&curve);
    if (nurbs == nullptr) {
      return;
    }

    const Projector proj = make_projector(*ob);
    if (!BLI_listbase_is_empty(&curve.sheet_edges)) {
      const Object *original = DEG_get_original(ob);
      const bool selected_owner = select_edges_ && BLI_listbase_is_empty(&original->modifiers) &&
                                  ED_curve_sheet_selection_owner_matches(
                                      *DEG_get_original(state.scene),
                                      *state.view_layer,
                                      *original);
      append_sheet_edges(curve, proj, selected_owner, verts);
    }
    else {
      const float4 color = res.object_wire_color(ob_ref, state);
      for (const Nurb &nu : *nurbs) {
        if (!surface_nurb(nu) || nu.hide != 0) {
          continue;
        }
        append_surface_edges(nu, proj, color, verts);
      }
    }

    Batch *batch = upload(verts);
    if (batch != nullptr) {
      ps_.draw(batch, manager.unique_handle(ob_ref));
      has_draw_ = true;
    }
  }

  void draw_line(Framebuffer &framebuffer, Manager &manager, View &view) final
  {
    if (!enabled_ || !has_draw_) {
      return;
    }
    GPU_framebuffer_bind(framebuffer);
    manager.submit(ps_, view);
  }

 private:
  static bool surface_nurb(const Nurb &nu)
  {
    return nu.type == CU_NURBS && nu.pntsu > 1 && nu.pntsv > 1 && nu.bp != nullptr &&
           nu.knotsu != nullptr && nu.knotsv != nullptr && nu.orderu >= 2 && nu.orderv >= 2 &&
           nu.orderu <= NURBS_MAX_ORDER && nu.orderv <= NURBS_MAX_ORDER &&
           nu.orderu <= nu.pntsu && nu.orderv <= nu.pntsv;
  }

  /** Same evaluator and cyclic handling as the surface tessellation. */
  static float3 eval(const Nurb &nu, const float u, const float v)
  {
    BPoint out[1];
    BKE_nurbs_surf_eval(u,
                        v,
                        nu.pntsu,
                        nu.orderu,
                        nu.knotsu,
                        nu.pntsv,
                        nu.orderv,
                        nu.knotsv,
                        nu.bp,
                        0,
                        out,
                        nullptr,
                        (nu.flagu & CU_NURB_CYCLIC) != 0,
                        (nu.flagv & CU_NURB_CYCLIC) != 0);
    return float3(out[0].vec[0], out[0].vec[1], out[0].vec[2]);
  }

  /** `local` takes the coordinates drawn into the object's space (a body's matrix). */
  Projector make_projector(const Object &ob, const float4x4 &local = float4x4::identity()) const
  {
    Projector proj;
    proj.local_to_object = local;
    proj.obj_to_clip = persmat_ * ob.object_to_world() * local;
    proj.half_size = viewport_size_ * 0.5f;
    proj.persp = persp_;
    const float4x4 to_local = math::invert(ob.object_to_world() * local);
    proj.eye = math::transform_point(to_local, viewinv_.location());
    /* Lines lie on the surface. Pull them toward the eye along the view ray, which
     * keeps their screen position, so they do not fight with the surface depth. The
     * pull is a few pixel footprints: a fraction of the eye distance in perspective, a
     * world space offset in ortho (kept unnormalized so object scale does not change it). */
    proj.bias = lift_px * px_world_;
    proj.toward_eye = math::transform_direction(to_local, viewinv_.z_axis() * proj.bias);
    return proj;
  }

  static bool project(const Projector &proj, const float3 &p, float2 &r_px)
  {
    const float4 c = proj.obj_to_clip * float4(p, 1.0f);
    if (!(c.w > 1.0e-6f)) {
      return false;
    }
    r_px = (float2(c.x, c.y) / c.w + 1.0f) * proj.half_size;
    return true;
  }

  static float3 lift(const Projector &proj, const float3 &p)
  {
    if (proj.persp) {
      return p + (proj.eye - p) * proj.bias;
    }
    return p + proj.toward_eye;
  }

  static void append_segment(const Projector &proj,
                             const float3 &a,
                             const float3 &b,
                             const float4 &color,
                             Vector<Vert> &verts)
  {
    /* Projection and depth lift use the body's coordinates. The draw handle only applies
     * the object's matrix, so also move the uploaded vertices into the object's space. */
    verts.append(Vert{math::transform_point(proj.local_to_object, lift(proj, a)), color});
    verts.append(Vert{math::transform_point(proj.local_to_object, lift(proj, b)), color});
  }

  /**
   * Split [t0, t1] of `curve` until the middle point is within the pixel tolerance
   * of the projected chord. Segments behind the eye split a few times only.
   */
  template<typename CurveFn>
  void subdivide(const CurveFn &curve,
                 const Projector &proj,
                 const float t0,
                 const float3 &p0,
                 const float t1,
                 const float3 &p1,
                 const int depth,
                 const float4 &color,
                 Vector<Vert> &verts) const
  {
    const float tm = 0.5f * (t0 + t1);
    const float3 pm = curve(tm);
    bool split = false;
    if (depth < max_depth && verts.size() < max_verts) {
      float2 s0, s1, sm;
      if (project(proj, p0, s0) && project(proj, p1, s1) && project(proj, pm, sm)) {
        split = dist_squared_to_line_segment_v2(sm, s0, s1) > tol_px_ * tol_px_;
      }
      else {
        split = depth < 3;
      }
    }
    if (!split) {
      append_segment(proj, p0, p1, color, verts);
      return;
    }
    subdivide(curve, proj, t0, p0, tm, pm, depth + 1, color, verts);
    subdivide(curve, proj, tm, pm, t1, p1, depth + 1, color, verts);
  }

  /** Start from `starts` (sorted), split each piece in two so one span never hides an S bend. */
  template<typename CurveFn>
  void append_curve(const CurveFn &curve,
                    const Span<float> starts,
                    const Projector &proj,
                    const float4 &color,
                    Vector<Vert> &verts) const
  {
    for (int i = 0; i + 1 < starts.size(); i++) {
      const float a = starts[i];
      const float b = starts[i + 1];
      if (!(b > a)) {
        continue;
      }
      const float m = 0.5f * (a + b);
      const float3 pa = curve(a);
      const float3 pm = curve(m);
      const float3 pb = curve(b);
      subdivide(curve, proj, a, pa, m, pm, 0, color, verts);
      subdivide(curve, proj, m, pm, b, pb, 0, color, verts);
    }
  }

  /** Distinct knots of one direction inside [lo, hi], plus both ends. */
  static Vector<float> knot_starts(const float *knots, const int knots_num, float lo, float hi)
  {
    Vector<float> starts;
    starts.append(lo);
    for (int i = 0; i < knots_num; i++) {
      const float k = knots[i];
      if (k > starts.last() + 1.0e-7f * (hi - lo) && k < hi) {
        starts.append(k);
      }
    }
    starts.append(hi);
    /* A single span still needs a few pieces to start the test. */
    while (starts.size() < 5) {
      Vector<float> denser;
      for (int i = 0; i + 1 < starts.size(); i++) {
        denser.append(starts[i]);
        denser.append(0.5f * (starts[i] + starts[i + 1]));
      }
      denser.append(starts.last());
      starts = std::move(denser);
    }
    return starts;
  }

  /** Isoparm at `fixed` of one direction, over [lo, hi] of the other. */
  void append_isoparm(const Nurb &nu,
                      const bool along_u,
                      const float fixed,
                      const float lo,
                      const float hi,
                      const Projector &proj,
                      const float4 &color,
                      Vector<Vert> &verts) const
  {
    const Vector<float> starts = along_u ? knot_starts(nu.knotsu, KNOTSU(&nu), lo, hi) :
                                           knot_starts(nu.knotsv, KNOTSV(&nu), lo, hi);
    auto curve = [&](const float t) {
      return along_u ? eval(nu, t, fixed) : eval(nu, fixed, t);
    };
    append_curve(curve, starts, proj, color, verts);
  }

  static float control_size(const Nurb &nu)
  {
    float3 lo(1.0e30f), hi(-1.0e30f);
    for (int i = 0; i < nu.pntsu * nu.pntsv; i++) {
      const float3 p(nu.bp[i].vec);
      lo = math::min(lo, p);
      hi = math::max(hi, p);
    }
    return math::distance(lo, hi);
  }

  /** True when the whole side collapses to a point, such as the pole of a sphere. */
  static bool side_collapsed(
      const Nurb &nu, const bool along_u, const float fixed, const float lo, const float hi, float eps)
  {
    const float3 first = along_u ? eval(nu, lo, fixed) : eval(nu, fixed, lo);
    for (int i = 1; i <= 8; i++) {
      const float t = lo + (hi - lo) * float(i) / 8.0f;
      const float3 p = along_u ? eval(nu, t, fixed) : eval(nu, fixed, t);
      if (math::distance(p, first) > eps) {
        return false;
      }
    }
    return true;
  }

  void append_surface_edges(const Nurb &nu,
                            const Projector &proj,
                            const float4 &color,
                            Vector<Vert> &verts) const
  {
    float umin, umax, vmin, vmax;
    BKE_nurbs_domain(const_cast<Nurb *>(&nu), &umin, &umax, &vmin, &vmax);
    if (!(umax > umin) || !(vmax > vmin)) {
      return;
    }

    /* An exterior (AND) loop replaces the natural boundary. Holes and islands do not. */
    bool natural = true;
    for (const NurbTrim &trim : nu.trims) {
      if (trim.type == CU_TRIM_EXTERIOR) {
        natural = false;
      }
      append_trim_loop(nu, trim, umin, umax, vmin, vmax, proj, color, verts);
    }
    if (!natural) {
      return;
    }

    const float eps = std::max(control_size(nu) * 1.0e-5f, 1.0e-7f);
    const bool cyc_u = (nu.flagu & CU_NURB_CYCLIC) != 0;
    const bool cyc_v = (nu.flagv & CU_NURB_CYCLIC) != 0;
    /* A cyclic direction has no boundary on its own sides, only a seam. */
    if (!cyc_v) {
      for (const float v : {vmin, vmax}) {
        if (!side_collapsed(nu, true, v, umin, umax, eps)) {
          append_isoparm(nu, true, v, umin, umax, proj, color, verts);
        }
      }
    }
    if (!cyc_u) {
      for (const float u : {umin, umax}) {
        if (!side_collapsed(nu, false, u, vmin, vmax, eps)) {
          append_isoparm(nu, false, u, vmin, vmax, proj, color, verts);
        }
      }
    }
  }

  /** A trim loop is a UV polyline in [0, 1]^2. Each UV segment is followed on the surface. */
  void append_trim_loop(const Nurb &nu,
                        const NurbTrim &trim,
                        const float umin,
                        const float umax,
                        const float vmin,
                        const float vmax,
                        const Projector &proj,
                        const float4 &color,
                        Vector<Vert> &verts) const
  {
    if (BLI_listbase_is_empty(&trim.nurb_list)) {
      return;
    }
    CurveOnSurf probe = {};
    probe.nurb_list = trim.nurb_list;
    float *uv = nullptr;
    const int n = BKE_curve_on_surf_sample_uv(&probe, &uv);
    if (n < 2 || uv == nullptr) {
      if (uv != nullptr) {
        MEM_freeN(uv);
      }
      return;
    }
    Vector<float2> loop;
    for (int i = 0; i < n; i++) {
      loop.append(float2(uv[i * 2 + 0], uv[i * 2 + 1]));
    }
    MEM_freeN(uv);
    if (math::distance(loop.first(), loop.last()) > 1.0e-6f) {
      loop.append(loop.first());
    }
    const float2 lo(umin, vmin);
    const float2 span(umax - umin, vmax - vmin);
    for (int i = 0; i + 1 < loop.size(); i++) {
      const float2 a = loop[i];
      const float2 b = loop[i + 1];
      auto curve = [&](const float t) {
        const float2 st = lo + math::interpolate(a, b, t) * span;
        return eval(nu, st.x, st.y);
      };
      subdivide(curve, proj, 0.0f, curve(0.0f), 1.0f, curve(1.0f), 0, color, verts);
    }
  }

  static const Nurb *nurb_at(const Curve &curve, const int index)
  {
    const ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(const_cast<Curve *>(&curve));
    if (nurbs == nullptr || index < 0) {
      return nullptr;
    }
    return static_cast<const Nurb *>(BLI_findlink(nurbs, index));
  }

  /**
   * Sheet edges keep the colors of the old immediate mode drawing: plain, imprint
   * and selected. An edge on a side of its surface follows that side on the
   * surface. Imprints follow the samples of their sheet curve. Edges with neither
   * are the stored segment.
   */
  void append_sheet_edges(const Curve &curve,
                          const Projector &proj,
                          const bool selected_owner,
                          Vector<Vert> &verts) const
  {
    float4 plain, imprint, selected;
    ui::theme::get_color_4fv(TH_WIRE, plain);
    ui::theme::get_color_4fv(TH_SEAM, imprint);
    ui::theme::get_color_4fv(TH_EDGE_SELECT, selected);
    Map<int, const CurveSheetCurve *> curve_by_id;
    for (const CurveSheetCurve &sc : curve.sheet_curves) {
      curve_by_id.add(sc.curve_id, &sc);
    }
    for (const CurveSheetEdge &edge : curve.sheet_edges) {
      if (edge.partner_edge_id > 0 && edge.edge_id > edge.partner_edge_id) {
        continue;
      }
      const float4 &color = (selected_owner && (edge.flag & CU_SHEET_EDGE_SELECT)) ? selected :
                            (source_colors_ && edge.side < 0)                      ? imprint :
                                                                                     plain;
      const float3 a(edge.a);
      const float3 b(edge.b);
      const Nurb *nu = (edge.side >= 0) ? nurb_at(curve, edge.nu_index) : nullptr;
      if (nu != nullptr && surface_nurb(*nu) && nu->hide == 0) {
        float umin, umax, vmin, vmax;
        BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
        const bool along_u = edge.side == CU_SHEET_SIDE_V0 || edge.side == CU_SHEET_SIDE_V1;
        const float fixed = edge.side == CU_SHEET_SIDE_V0 ? vmin :
                            edge.side == CU_SHEET_SIDE_V1 ? vmax :
                            edge.side == CU_SHEET_SIDE_U0 ? umin :
                                                            umax;
        const float p0 = along_u ? umin : vmin;
        const float p1 = along_u ? umax : vmax;
        /* (0, 0) is a full side in old files. A split keeps its half in t0, t1. */
        const bool full = edge.t0 == 0.0f && edge.t1 == 0.0f;
        const float t0 = full ? 0.0f : std::min(edge.t0, edge.t1);
        const float t1 = full ? 1.0f : std::max(edge.t0, edge.t1);
        /* The stored a, b come from the control net (`side_point`), which is off
         * the surface on a curved side: on a circle they are two polygon corners.
         * Always follow the side on the surface; a, b only pick which way t runs,
         * since V1 and U0 count t backwards there. */
        auto range = [&](const bool reversed, float &r_lo, float &r_hi) {
          const float s0 = reversed ? 1.0f - t1 : t0;
          const float s1 = reversed ? 1.0f - t0 : t1;
          r_lo = p0 + (p1 - p0) * s0;
          r_hi = p0 + (p1 - p0) * s1;
        };
        auto mismatch = [&](const float lo, const float hi) {
          const float3 e0 = along_u ? eval(*nu, lo, fixed) : eval(*nu, fixed, lo);
          const float3 e1 = along_u ? eval(*nu, hi, fixed) : eval(*nu, fixed, hi);
          return std::min(math::distance(e0, a) + math::distance(e1, b),
                          math::distance(e0, b) + math::distance(e1, a));
        };
        float lo, hi, lo_r, hi_r;
        range(false, lo, hi);
        range(true, lo_r, hi_r);
        if (!full && mismatch(lo_r, hi_r) < mismatch(lo, hi)) {
          lo = lo_r;
          hi = hi_r;
        }
        /* A stale nu_index still inside the list evaluates some other surface. The stored
         * samples are the edge itself; if the isoparm ends miss them, draw those instead. */
        bool on_this_surface = hi > lo;
        if (on_this_surface && edge.curve_id != 0) {
          const CurveSheetCurve *held = curve_by_id.lookup_default(edge.curve_id, nullptr);
          if (held != nullptr && held->co != nullptr && held->co_num >= 2) {
            const float3 e0 = along_u ? eval(*nu, lo, fixed) : eval(*nu, fixed, lo);
            const float3 e1 = along_u ? eval(*nu, hi, fixed) : eval(*nu, fixed, hi);
            const float3 s0(&held->co[0]);
            const float3 s1(&held->co[(held->co_num - 1) * 3]);
            const float gap = std::min(math::distance(e0, s0) + math::distance(e1, s1),
                                       math::distance(e0, s1) + math::distance(e1, s0));
            const float tol = std::max(edge.tolerance * 20.0f, 1.0e-4f);
            if (gap > tol) {
              on_this_surface = false;
            }
          }
        }
        if (on_this_surface) {
          append_isoparm(*nu, along_u, fixed, lo, hi, proj, color, verts);
          continue;
        }
      }
      /* An imprint is the sampled intersection curve. Its a, b are only the ends, so the
       * chord would cut through a cylinder, and a closed rim would not show at all. */
      const CurveSheetCurve *sc = (edge.curve_id != 0) ? curve_by_id.lookup_default(edge.curve_id,
                                                                                    nullptr) :
                                                         nullptr;
      if (sc != nullptr && sc->co != nullptr && sc->co_num >= 2) {
        for (int i = 0; i + 1 < sc->co_num; i++) {
          append_segment(
              proj, float3(&sc->co[i * 3]), float3(&sc->co[(i + 1) * 3]), color, verts);
        }
        continue;
      }
      if (math::distance_squared(a, b) > 1.0e-12f) {
        append_segment(proj, a, b, color, verts);
      }
    }
  }

  Batch *upload(const Vector<Vert> &verts)
  {
    if (verts.size() < 2) {
      return nullptr;
    }
    GPUVertFormat format = {0};
    GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    GPU_vertformat_attr_add(&format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
    gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
    GPU_vertbuf_data_alloc(*vbo, verts.size());
    vbo->data<Vert>().copy_from(verts);
    owned_batches_.append(
        make_batch(GPU_batch_create_ex(GPU_PRIM_LINES, vbo, nullptr, GPU_BATCH_OWNS_VBO)));
    return owned_batches_.last().get();
  }
};

}  // namespace blender::draw::overlay
