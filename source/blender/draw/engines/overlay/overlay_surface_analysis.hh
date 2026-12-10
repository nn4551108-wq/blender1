/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup overlay
 *
 * Viewport analysis for existing NURBS surfaces (OB_SURF).
 * Every image shares #bke::nurbs_bezier. Zebra, highlight, environment, draft and curvature
 * shade the display mesh, then project each pixel's view ray onto the Bézier patch so the
 * normal is the surface normal, not the interpolated mesh normal. Curvature combs and
 * sections sample that same evaluation, subdivided until the chord is small.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <memory>

#include "BLI_array.hh"
#include "BLI_kdtree.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_base.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_bezier.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_object.hh"

#include "DEG_depsgraph_query.hh"

#include "GPU_batch.hh"
#include "GPU_storage_buffer.hh"
#include "GPU_vertex_buffer.hh"
#include "GPU_vertex_format.hh"

#include "draw_cache.hh"

#include "overlay_base.hh"

namespace blender::draw::overlay {

/**
 * Curvature comb, zebra stripes, section curvature, surface deviation and
 * isophote lines for NURBS surfaces. Drawn in object mode and edit mode.
 */
class SurfaceAnalysis : Overlay {
 private:
  using OwnedBatch = BatchPtr;

  struct SsboDeleter {
    void operator()(gpu::StorageBuf *buffer) const
    {
      if (buffer != nullptr) {
        GPU_storagebuf_free(buffer);
      }
    }
  };
  using OwnedSsbo = std::unique_ptr<gpu::StorageBuf, SsboDeleter>;

  struct Vert {
    float3 pos;
    float4 color;
  };
  static_assert(sizeof(Vert) == sizeof(float) * 7, "Analysis vertex must be tightly packed");

  struct SurfDeriv {
    float3 p, du, dv, duu, duv, dvv, n;
    bool ok;
  };

  struct SurfRef {
    Object *object;
    ResourceHandleRange handle;
  };

  struct TreeFree {
    KDTreeLegacy<float3> *tree = nullptr;
    ~TreeFree()
    {
      if (tree != nullptr) {
        kdtree_free(tree);
      }
    }
  };

  PassSimple stripes_ps_ = {"Surface Stripes"};
  PassSimple::Sub *zebra_ = nullptr;
  PassSimple::Sub *highlight_ = nullptr;
  PassSimple::Sub *environment_ = nullptr;
  PassSimple::Sub *draft_ = nullptr;
  PassSimple::Sub *curvature_ = nullptr;

  PassSimple fill_ps_ = {"Surface Deviation"};
  PassSimple::Sub *deviation_ = nullptr;
  PassSimple::Sub *curvature_fill_ = nullptr;

  PassSimple line_ps_ = {"Surface Analysis Lines"};
  PassSimple::Sub *lines_ = nullptr;

  Vector<OwnedBatch> owned_batches_;
  Vector<SurfRef> surfaces_;
  /** Selected mesh objects: a surface's deviation is then its signed distance to them. */
  Vector<Object *> meshes_;

  /** The analysis batch of one surface object, kept while its tessellation and points are. */
  struct DenseCache {
    uint64_t hash = 0;
    OwnedBatch batch;
    OwnedSsbo ssbo;
    float diag = 1.0f;
    bool analytic = false;
    bool used = false;
  };
  Map<const Object *, DenseCache> dense_cache_;
  /** Bézier form of each surface touched this sync. Combs and the field batch share it. */
  Map<const Nurb *, bke::nurbs_bezier::Surface> bezier_frame_;
  const bke::nurbs_bezier::Surface *active_bez_ = nullptr;
  float chord_tol_ = 1.0e-4f;

  bool show_comb_ = false;
  bool show_zebra_ = false;
  bool show_section_ = false;
  bool show_deviation_ = false;
  bool show_highlight_ = false;
  bool show_environment_ = false;
  bool show_draft_ = false;
  bool show_curvature_ = false;
  bool show_rate_ = false;
  bool show_curves_ = false;
  bool show_edges_ = false;
  bool show_conflict_ = false;
  bool stripes_has_draw_ = false;
  bool deviation_has_draw_ = false;
  bool curvature_has_draw_ = false;
  bool lines_has_draw_ = false;
  float comb_user_ = 1.0f;
  float comb_gain_ = 0.0f;
  float rate_gain_ = 0.0f;
  float3 light_dir_ = float3(0.0f);
  /** Scene unit in metres, for the default seam tolerance a mesh deviation is colored by. */
  double unit_scale_ = 1.0;
  float zebra_count_ = 16.0f;
  float highlight_count_ = 12.0f;
  float deviation_range_ = 0.0f;

  static constexpr int iso_stations = 5;
  static constexpr int iso_samples = 32;
  static constexpr int section_intervals = 16;

 public:
  void begin_sync(Resources &res, const State &state) final
  {
    stripes_ps_.init();
    fill_ps_.init();
    line_ps_.init();
    bezier_frame_.clear();
    active_bez_ = nullptr;
    owned_batches_.clear();
    surfaces_.clear();
    meshes_.clear();
    for (DenseCache &entry : dense_cache_.values()) {
      entry.used = false;
    }
    zebra_ = nullptr;
    highlight_ = nullptr;
    environment_ = nullptr;
    draft_ = nullptr;
    curvature_ = nullptr;
    deviation_ = nullptr;
    curvature_fill_ = nullptr;
    lines_ = nullptr;
    stripes_has_draw_ = false;
    deviation_has_draw_ = false;
    curvature_has_draw_ = false;
    lines_has_draw_ = false;

    const View3DOverlay &ov = state.overlay;
    const int flag = ov.flag;
    show_comb_ = (flag & V3D_OVERLAY_SURF_CURVATURE_COMB) != 0;
    show_zebra_ = (flag & V3D_OVERLAY_SURF_ZEBRA) != 0;
    show_section_ = (flag & V3D_OVERLAY_SURF_SECTION_CURVATURE) != 0;
    show_deviation_ = (flag & V3D_OVERLAY_SURF_DEVIATION) != 0;
    show_highlight_ = (flag & V3D_OVERLAY_SURF_HIGHLIGHT) != 0;
    show_environment_ = (flag & V3D_OVERLAY_SURF_ENVIRONMENT) != 0;
    show_draft_ = (flag & V3D_OVERLAY_SURF_DRAFT) != 0;
    show_curvature_ = (flag & V3D_OVERLAY_SURF_CURVATURE) != 0;
    show_rate_ = (flag & V3D_OVERLAY_SURF_CURVATURE_RATE) != 0;
    show_curves_ = (flag & V3D_OVERLAY_SURF_CURVES) != 0;
    show_edges_ = (flag & V3D_OVERLAY_SURF_EDGES) != 0;
    show_conflict_ = state.is_space_v3d() && state.v3d && !state.hide_overlays && !res.is_selection() &&
                     !state.is_depth_only_drawing;
    comb_user_ = ov.surface_comb_scale > 0.05f ? ov.surface_comb_scale : 1.0f;
    comb_gain_ = ov.surface_comb_gain;
    rate_gain_ = ov.surface_rate_gain;
    light_dir_ = float3(ov.surface_light_dir);
    unit_scale_ = (state.scene != nullptr && state.scene->unit.system != USER_UNIT_NONE &&
                   state.scene->unit.scale_length > 0.0f) ?
                      double(state.scene->unit.scale_length) :
                      1.0;
    zebra_count_ = ov.surface_zebra_count > 0 ? float(ov.surface_zebra_count) : 16.0f;
    highlight_count_ = ov.surface_highlight_count > 0 ? float(ov.surface_highlight_count) : 12.0f;
    deviation_range_ = ov.surface_deviation_range;

    enabled_ = state.is_space_v3d() && state.v3d && !state.hide_overlays && !res.is_selection() &&
               !state.is_depth_only_drawing &&
               (show_comb_ || show_zebra_ || show_section_ || show_deviation_ || show_highlight_ ||
                show_environment_ || show_draft_ || show_curvature_ || show_curves_ ||
                show_edges_ || show_conflict_);
    if (!enabled_) {
      return;
    }

    const bool solid = state.v3d->shading.type == OB_SOLID;
    const DRWState depth_test = solid ? DRW_STATE_DEPTH_EQUAL : DRW_STATE_DEPTH_LESS_EQUAL;
    const DRWState fill_state = DRW_STATE_WRITE_COLOR | depth_test;
    /* The analysis batch has the display triangles' corners but more points inside them, which
     * rasterise to depths a rounding off the solid pass: less-equal with a hair of bias. */
    const DRWState stripes_state = DRW_STATE_WRITE_COLOR | DRW_STATE_DEPTH_LESS_EQUAL;
    const DRWState line_state = DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_DEPTH |
                                DRW_STATE_DEPTH_LESS_EQUAL;

    if ((show_zebra_ || show_highlight_ || show_environment_ || show_draft_ || show_curvature_) &&
        res.shaders->surface_stripes.get() != nullptr)
    {
      auto &pass = stripes_ps_;
      pass.init();
      auto make_sub = [&](const char *name, int mode, float count) {
        auto &sub = pass.sub(name);
        sub.state_set(stripes_state, state.clipping_plane_count);
        sub.shader_set(res.shaders->surface_stripes.get());
        sub.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
        sub.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
        sub.push_constant("analysis_mode", mode);
        sub.push_constant("stripe_count", count);
        sub.push_constant("light_dir", light_dir_);
        sub.push_constant("depth_bias", solid ? 4.0e-6f : 0.0f);
        sub.push_constant("surf_diag", 1.0f);
        return &sub;
      };
      if (show_zebra_) {
        zebra_ = make_sub("Zebra", 0, zebra_count_);
      }
      if (show_highlight_) {
        highlight_ = make_sub("Highlight", 1, highlight_count_);
      }
      if (show_environment_) {
        environment_ = make_sub("Environment", 2, 1.0f);
      }
      if (show_draft_) {
        draft_ = make_sub("Draft", 3, 1.0f);
      }
      if (show_curvature_) {
        curvature_ = make_sub("Curvature", 4, 1.0f);
      }
    }

    if (show_deviation_ || show_curvature_) {
      auto &pass = fill_ps_;
      pass.init();
      auto bind_fill = [&](const char *name) {
        auto &sub = pass.sub(name);
        sub.state_set(fill_state, state.clipping_plane_count);
        sub.shader_set(res.shaders->surface_analysis_fill.get());
        sub.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
        sub.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
        return &sub;
      };
      if (show_deviation_) {
        deviation_ = bind_fill("Deviation");
      }
      if (show_curvature_) {
        curvature_fill_ = bind_fill("Curvature");
      }
    }

    if (show_comb_ || show_section_ || show_curves_ || show_edges_ || show_conflict_) {
      auto &pass = line_ps_;
      pass.init();
      auto &sub = pass.sub("Lines");
      sub.state_set(line_state, state.clipping_plane_count);
      sub.shader_set(res.shaders->surface_analysis_line.get());
      sub.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
      sub.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
      lines_ = &sub;
    }
  }

  void object_sync(Manager &manager,
                   const ObjectRef &ob_ref,
                   Resources & /*res*/,
                   const State & /*state*/) final
  {
    if (!enabled_) {
      return;
    }
    Object *ob = ob_ref.object;
    if (show_deviation_ && ob->type == OB_MESH && (ob->base_flag & BASE_SELECTED) != 0 &&
        (ob->base_flag & BASE_FROM_DUPLI) == 0)
    {
      meshes_.append(ob);
      return;
    }
    if (ob->type != OB_SURF || ob->data == nullptr || (ob->base_flag & BASE_FROM_DUPLI) != 0) {
      return;
    }

    ResourceHandleRange handle = manager.unique_handle(ob_ref);

    if (zebra_ != nullptr || highlight_ != nullptr || environment_ != nullptr || draft_ != nullptr ||
        curvature_ != nullptr)
    {
      const FieldDraw field = field_draw(*ob);
      auto draw_mode = [&](PassSimple::Sub *sub) {
        if (sub == nullptr || field.batch == nullptr || field.ssbo == nullptr) {
          return;
        }
        sub->bind_ssbo("analysis_buf", field.ssbo);
        sub->push_constant("surf_diag", field.diag);
        sub->draw(field.batch, handle);
        stripes_has_draw_ = true;
      };
      draw_mode(zebra_);
      draw_mode(highlight_);
      draw_mode(environment_);
      draw_mode(draft_);
      if (field.analytic) {
        draw_mode(curvature_);
      }
      else if (show_curvature_ && curvature_fill_ != nullptr) {
        draw_curvature_fill(*ob, handle);
      }
    }

    if (lines_ != nullptr) {
      sync_curves(*ob, handle);
    }

    if (show_deviation_) {
      surfaces_.append(SurfRef{ob, handle});
    }
  }

  void end_sync(Resources & /*res*/, const State &state) final
  {
    /* Batches of surfaces no longer drawn go. */
    Vector<const Object *> gone;
    for (const auto item : dense_cache_.items()) {
      if (!item.value.used) {
        gone.append(item.key);
      }
    }
    for (const Object *ob : gone) {
      dense_cache_.remove(ob);
    }
    if (enabled_ && show_deviation_ && deviation_ != nullptr && !meshes_.is_empty()) {
      for (const SurfRef &surf : surfaces_) {
        draw_mesh_deviation(surf);
      }
      return;
    }
    if (!enabled_ || !show_deviation_ || deviation_ == nullptr || surfaces_.size() < 2) {
      return;
    }

    Vector<int> ids;
    int selected = 0;
    for (const int i : surfaces_.index_range()) {
      if ((surfaces_[i].object->base_flag & BASE_SELECTED) != 0) {
        selected++;
      }
    }
    for (const int i : surfaces_.index_range()) {
      if (selected >= 2 && (surfaces_[i].object->base_flag & BASE_SELECTED) == 0) {
        continue;
      }
      ids.append(i);
    }
    if (ids.size() < 2) {
      return;
    }

    int ref = ids[0];
    for (const int index : ids) {
      if (is_active_object(*surfaces_[index].object, state)) {
        ref = index;
        break;
      }
    }
    int other = ids[0] == ref ? ids[1] : ids[0];

    TreeFree ref_tree;
    TreeFree other_tree;
    ref_tree.tree = make_world_tree(*surfaces_[ref].object);
    other_tree.tree = make_world_tree(*surfaces_[other].object);
    const float diag = std::max(world_diag(*surfaces_[ref].object),
                                 world_diag(*surfaces_[other].object));
    const float range = std::max(
        deviation_range_ > 1.0e-8f ? deviation_range_ : 0.05f * diag, 1.0e-6f);

    for (const int index : ids) {
      KDTreeLegacy<float3> *tree = (index == ref) ? other_tree.tree : ref_tree.tree;
      if (tree == nullptr) {
        continue;
      }
      draw_deviation(surfaces_[index], tree, range);
    }
  }

  void draw_line(Framebuffer &framebuffer, Manager &manager, View &view) final
  {
    if (!enabled_ || !lines_has_draw_) {
      return;
    }
    GPU_framebuffer_bind(framebuffer);
    manager.submit(line_ps_, view);
  }

  void draw(Framebuffer &framebuffer, Manager &manager, View &view) final
  {
    if (!enabled_) {
      return;
    }
    if (!stripes_has_draw_ && !deviation_has_draw_ && !curvature_has_draw_) {
      return;
    }
    GPU_framebuffer_bind(framebuffer);
    if (stripes_has_draw_) {
      manager.submit(stripes_ps_, view);
    }
    if (deviation_has_draw_ || curvature_has_draw_) {
      manager.submit(fill_ps_, view);
    }
  }

 private:
  static bool is_active_object(const Object &ob, const State &state)
  {
    if (state.object_active == nullptr) {
      return false;
    }
    if (&ob == state.object_active) {
      return true;
    }
    return DEG_get_original(&ob) == state.object_active;
  }

  static bool surface_nurb(const Nurb &nu)
  {
    return nu.type == CU_NURBS && nu.pntsu > 1 && nu.pntsv > 1 && nu.bp != nullptr &&
           nu.knotsu != nullptr && nu.knotsv != nullptr && nu.orderu >= 2 && nu.orderv >= 2 &&
           nu.orderu <= NURBS_MAX_ORDER && nu.orderv <= NURBS_MAX_ORDER;
  }

  static float param_at(float a, float b, int i, int n, bool cyclic)
  {
    if (!(b > a) || n <= 1) {
      return (a + b) * 0.5f;
    }
    if (cyclic) {
      return a + (b - a) * (float(i) / float(n));
    }
    const float eps = (b - a) * 1.0e-4f;
    const float t = float(i) / float(n - 1);
    return std::clamp(a + (b - a) * t, a + eps, b - eps);
  }

  static SurfDeriv eval_surface(const Nurb &nu, float u, float v)
  {
    SurfDeriv e{};
    bke::nurbs_deriv::Deriv3<double> d;
    if (!bke::nurbs_deriv::eval_surface<double>(&nu, double(u), double(v), d)) {
      e.ok = false;
      e.n = float3(0.0f, 0.0f, 1.0f);
      return e;
    }
    e.p = float3(d.point);
    e.du = float3(d.du);
    e.dv = float3(d.dv);
    e.duu = float3(d.duu);
    e.duv = float3(d.duv);
    e.dvv = float3(d.dvv);
    const double3 c = math::cross(d.du, d.dv);
    const double len = math::length(c);
    e.ok = std::isfinite(len) && len > 1.0e-12;
    e.n = e.ok ? float3(c / len) : float3(0.0f, 0.0f, 1.0f);
    return e;
  }

  /** Normal curvature of iso direction `vary_u` at (u, v), from double derivatives. */
  static bool iso_curvature(const Nurb &nu,
                            const double u,
                            const double v,
                            const bool vary_u,
                            double &r_kappa,
                            double &r_speed)
  {
    bke::nurbs_deriv::Deriv3<double> d;
    if (!bke::nurbs_deriv::eval_surface<double>(&nu, u, v, d)) {
      return false;
    }
    const double3 n = math::cross(d.du, d.dv);
    const double nl = math::length(n);
    const double3 d1 = vary_u ? d.du : d.dv;
    const double3 d2 = vary_u ? d.duu : d.dvv;
    r_speed = math::length(d1);
    if (!(nl > 1.0e-14) || !(r_speed > 1.0e-14)) {
      return false;
    }
    r_kappa = math::dot(d2, n / nl) / (r_speed * r_speed);
    return std::isfinite(r_kappa);
  }

  /**
   * Rate of the iso curvature by arc length at (u, v): central differences of the double
   * evaluator, a step a ten-thousandth of the domain. A knot inside the step blurs the jump over
   * the step, which is how a C2 knot shows.
   */
  static bool iso_rate(const Nurb &nu,
                       const double u,
                       const double v,
                       const bool vary_u,
                       const double lo,
                       const double hi,
                       double &r_rate)
  {
    const double h = (hi - lo) * 1.0e-4;
    const double t = vary_u ? u : v;
    const double t0 = std::max(t - h, lo), t1 = std::min(t + h, hi);
    double k0, k1, s0, s1;
    if (!(t1 > t0) || !iso_curvature(nu, vary_u ? t0 : u, vary_u ? v : t0, vary_u, k0, s0) ||
        !iso_curvature(nu, vary_u ? t1 : u, vary_u ? v : t1, vary_u, k1, s1))
    {
      return false;
    }
    const double ds = 0.5 * (s0 + s1) * (t1 - t0);
    r_rate = ds > 0.0 ? (k1 - k0) / ds : 0.0;
    return std::isfinite(r_rate);
  }

  static float gaussian_curvature(const SurfDeriv &e)
  {
    if (!e.ok) {
      return 0.0f;
    }
    const float E = math::dot(e.du, e.du);
    const float F = math::dot(e.du, e.dv);
    const float G = math::dot(e.dv, e.dv);
    const float L = math::dot(e.duu, e.n);
    const float M = math::dot(e.duv, e.n);
    const float Nff = math::dot(e.dvv, e.n);
    const float det1 = E * G - F * F;
    if (std::fabs(det1) < 1.0e-14f) {
      return 0.0f;
    }
    const float k = (L * Nff - M * M) / det1;
    return std::isfinite(k) ? k : 0.0f;
  }

  static float4 curvature_color(const float gauss)
  {
    const float k = std::clamp(gauss * 8.0f, -1.0f, 1.0f);
    const float3 mid(0.92f, 0.90f, 0.85f);
    const float3 neg(0.15f, 0.35f, 0.90f);
    const float3 posc(0.90f, 0.22f, 0.15f);
    const float3 col = (k < 0.0f) ? math::interpolate(mid, neg, -k) : math::interpolate(mid, posc, k);
    return float4(col.x, col.y, col.z, 0.92f);
  }

  void draw_curvature_fill(Object &ob, ResourceHandleRange handle)
  {
    Curve &curve = DRW_object_get_data_for_drawing<Curve>(ob);
    ListBase *nurbs = BKE_curve_nurbs_get(&curve);
    if (nurbs == nullptr) {
      return;
    }
    constexpr int n = 24;
    Vector<Vert> verts;
    for (Nurb &nu_ref : listbase_typed<Nurb>(*nurbs)) {
      Nurb *nu = &nu_ref;
      if (!surface_nurb(*nu)) {
        continue;
      }
      float umin, umax, vmin, vmax;
      BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
      if (!(umax > umin) || !(vmax > vmin)) {
        continue;
      }
      const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
      const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
      Array<SurfDeriv> grid(n * n);
      Array<float4> color(n * n);
      for (int j = 0; j < n; j++) {
        const float v = param_at(vmin, vmax, j, n, cyc_v);
        for (int i = 0; i < n; i++) {
          const float u = param_at(umin, umax, i, n, cyc_u);
          const int id = j * n + i;
          grid[id] = eval_surface(*nu, u, v);
          color[id] = curvature_color(gaussian_curvature(grid[id]));
        }
      }
      const int nu_count = cyc_u ? n : n - 1;
      const int nv_count = cyc_v ? n : n - 1;
      for (int j = 0; j < nv_count; j++) {
        for (int i = 0; i < nu_count; i++) {
          const int i1 = (i + 1) % n;
          const int j1 = (j + 1) % n;
          const int a = j * n + i;
          const int b = j * n + i1;
          const int c = j1 * n + i;
          const int d = j1 * n + i1;
          if (!grid[a].ok || !grid[b].ok || !grid[c].ok || !grid[d].ok) {
            continue;
          }
          verts.append(Vert{grid[a].p, color[a]});
          verts.append(Vert{grid[b].p, color[b]});
          verts.append(Vert{grid[c].p, color[c]});
          verts.append(Vert{grid[b].p, color[b]});
          verts.append(Vert{grid[d].p, color[d]});
          verts.append(Vert{grid[c].p, color[c]});
        }
      }
    }
    Batch *batch = upload(verts, GPU_PRIM_TRIS);
    if (batch == nullptr) {
      return;
    }
    curvature_fill_->draw(batch, handle);
    curvature_has_draw_ = true;
  }

  static float normal_curvature(const SurfDeriv &e, const float3 &d1, const float3 &d2)
  {
    const float denom = math::dot(d1, d1);
    if (denom < 1.0e-12f) {
      return 0.0f;
    }
    const float kappa = math::dot(d2, e.n) / denom;
    return std::isfinite(kappa) ? kappa : 0.0f;
  }

  static bool section_curvature(const SurfDeriv &e, const float3 &plane_no, float &kappa, float3 &dir)
  {
    float3 T = math::cross(e.n, plane_no);
    const float tlen = math::length(T);
    if (tlen < 1.0e-8f) {
      return false;
    }
    T /= tlen;
    const float E = math::dot(e.du, e.du);
    const float F = math::dot(e.du, e.dv);
    const float G = math::dot(e.dv, e.dv);
    const float det = E * G - F * F;
    if (std::fabs(det) < 1.0e-14f) {
      return false;
    }
    const float ru = math::dot(e.du, T);
    const float rv = math::dot(e.dv, T);
    const float a = (G * ru - F * rv) / det;
    const float b = (E * rv - F * ru) / det;
    const float L = math::dot(e.duu, e.n);
    const float M = math::dot(e.duv, e.n);
    const float Nff = math::dot(e.dvv, e.n);
    kappa = a * a * L + 2.0f * a * b * M + b * b * Nff;
    if (!std::isfinite(kappa)) {
      return false;
    }
    dir = e.n - plane_no * math::dot(e.n, plane_no);
    const float dlen = math::length(dir);
    dir = (dlen > 1.0e-8f) ? dir / dlen : e.n;
    return true;
  }

  static bool on_tessellation(KDTreeLegacy<float3> *tree, float thresh, const float3 &p)
  {
    if (tree == nullptr) {
      return true;
    }
    KDTreeNearest<float3> nearest;
    if (kdtree_find_nearest(tree, p, &nearest) == -1) {
      return false;
    }
    return nearest.dist <= thresh;
  }

  static KDTreeLegacy<float3> *make_tree(Span<float3> positions, const float4x4 *world, int max_points)
  {
    if (positions.is_empty()) {
      return nullptr;
    }
    const int step = std::max(1, int(positions.size() / std::max(max_points, 1)));
    int count = 0;
    for (int i = 0; i < positions.size(); i += step) {
      count++;
    }
    KDTreeLegacy<float3> *tree = kdtree_new<float3>(uint(count));
    int id = 0;
    for (int i = 0; i < positions.size(); i += step) {
      float3 p = positions[i];
      if (world != nullptr) {
        p = math::transform_point(*world, p);
      }
      kdtree_insert(tree, id++, p);
    }
    kdtree_balance(tree);
    return tree;
  }

  static KDTreeLegacy<float3> *make_world_tree(const Object &ob)
  {
    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(&ob);
    if (mesh == nullptr) {
      return nullptr;
    }
    const float4x4 world = ob.object_to_world();
    return make_tree(mesh->vert_positions(), &world, 80000);
  }

  static float world_diag(const Object &ob)
  {
    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(&ob);
    if (mesh == nullptr) {
      return 1.0f;
    }
    const auto box = mesh->bounds_min_max();
    if (!box) {
      return 1.0f;
    }
    const float4x4 &world = ob.object_to_world();
    float3 mn(1.0e30f);
    float3 mx(-1.0e30f);
    for (int i = 0; i < 8; i++) {
      const float3 corner((i & 1) ? box->max.x : box->min.x,
                          (i & 2) ? box->max.y : box->min.y,
                          (i & 4) ? box->max.z : box->min.z);
      const float3 w = math::transform_point(world, corner);
      mn = math::min(mn, w);
      mx = math::max(mx, w);
    }
    return std::max(math::distance(mn, mx), 1.0e-6f);
  }

  static float4 heat_color(float t)
  {
    t = std::clamp(t, 0.0f, 1.0f);
    const float3 c0(0.15f, 0.25f, 0.85f);
    const float3 c1(0.15f, 0.75f, 0.85f);
    const float3 c2(0.25f, 0.75f, 0.25f);
    const float3 c3(0.95f, 0.85f, 0.15f);
    const float3 c4(0.85f, 0.15f, 0.12f);
    float3 c;
    if (t < 0.25f) {
      c = math::interpolate(c0, c1, t / 0.25f);
    }
    else if (t < 0.5f) {
      c = math::interpolate(c1, c2, (t - 0.25f) / 0.25f);
    }
    else if (t < 0.75f) {
      c = math::interpolate(c2, c3, (t - 0.5f) / 0.25f);
    }
    else {
      c = math::interpolate(c3, c4, (t - 0.75f) / 0.25f);
    }
    return float4(c.x, c.y, c.z, 0.9f);
  }

  static void add_line(Vector<Vert> &verts, const float3 &a, const float3 &b, const float4 &color)
  {
    if (!std::isfinite(a.x) || !std::isfinite(b.x)) {
      return;
    }
    verts.append(Vert{a, color});
    verts.append(Vert{b, color});
  }

  Batch *upload(const Vector<Vert> &verts, GPUPrimType prim)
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
        make_batch(GPU_batch_create_ex(prim, vbo, nullptr, GPU_BATCH_OWNS_VBO)));
    return owned_batches_.last().get();
  }

  static void append_conflicts(Curve &curve, const float diag, Vector<Vert> &verts)
  {
    IDProperty *group = curve.id.properties;
    if (group == nullptr) {
      return;
    }
    IDProperty *prop = IDP_GetPropertyFromGroup(group, "patch_conflicts");
    if (prop == nullptr || prop->type != IDP_ARRAY || prop->subtype != IDP_FLOAT || prop->len < 3) {
      return;
    }
    const float *data = static_cast<const float *>(prop->data.pointer);
    const int n = prop->len / 3;
    const float s = std::max(diag * 0.02f, 0.02f);
    const float4 color(0.95f, 0.15f, 0.15f, 1.0f);
    for (int i = 0; i < n; i++) {
      const float3 p(data[i * 3], data[i * 3 + 1], data[i * 3 + 2]);
      append_segment(p + float3(-s, 0.0f, 0.0f), p + float3(s, 0.0f, 0.0f), color, verts);
      append_segment(p + float3(0.0f, -s, 0.0f), p + float3(0.0f, s, 0.0f), color, verts);
      append_segment(p + float3(0.0f, 0.0f, -s), p + float3(0.0f, 0.0f, s), color, verts);
    }
  }

  static void append_segment(const float3 &a, const float3 &b, const float4 &color, Vector<Vert> &verts)
  {
    verts.append(Vert{a, color});
    verts.append(Vert{b, color});
  }

  static bool same_object(const Object *a, const Object *b)
  {
    if (a == nullptr || b == nullptr) {
      return false;
    }
    if (a == b) {
      return true;
    }
    const Object *ao = (a->id.orig_id != nullptr) ? reinterpret_cast<const Object *>(a->id.orig_id) : a;
    const Object *bo = (b->id.orig_id != nullptr) ? reinterpret_cast<const Object *>(b->id.orig_id) : b;
    return ao == bo;
  }

  static Nurb *nurb_at(ListBase *nurbs, int index)
  {
    if (nurbs == nullptr || index < 0) {
      return nullptr;
    }
    return static_cast<Nurb *>(BLI_findlink(nurbs, index));
  }

  void append_uv_curve(const Nurb *host,
                       ListBase *uv_curves,
                       const float4x4 &to_local,
                       const float4 &color,
                       float radius,
                       Vector<Vert> &verts)
  {
    if (host == nullptr || uv_curves == nullptr || BLI_listbase_is_empty(uv_curves)) {
      return;
    }
    CurveOnSurf probe = {};
    probe.nurb_list = listbase_typed<Nurb>(*uv_curves);
    float *uv = nullptr;
    const int n = BKE_curve_on_surf_sample_uv(&probe, &uv);
    if (n < 2 || uv == nullptr) {
      if (uv != nullptr) {
        MEM_freeN(uv);
      }
      return;
    }
    float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
    BKE_nurbs_domain(const_cast<Nurb *>(host), &umin, &umax, &vmin, &vmax);
    const float du = umax - umin;
    const float dv = vmax - vmin;
    Vector<float3> co(n);
    int mid = n / 2;
    float3 mid_n(0.0f, 0.0f, 1.0f);
    for (int i = 0; i < n; i++) {
      const float u = (fabsf(du) < 1.0e-8f) ? umin : umin + uv[i * 2 + 0] * du;
      const float v = (fabsf(dv) < 1.0e-8f) ? vmin : vmin + uv[i * 2 + 1] * dv;
      float p[3], Su[3], Sv[3];
      BKE_nurb_eval_surface(host, u, v, p, Su, Sv, nullptr, nullptr, nullptr);
      co[i] = math::transform_point(to_local, float3(p[0], p[1], p[2]));
      if (i == mid) {
        float3 n = math::cross(float3(Su[0], Su[1], Su[2]), float3(Sv[0], Sv[1], Sv[2]));
        n = math::transform_direction(to_local, n);
        if (math::length(n) > 1.0e-8f) {
          mid_n = math::normalize(n);
        }
      }
    }
    MEM_freeN(uv);
    for (int i = 0; i < n - 1; i++) {
      append_segment(co[i], co[i + 1], color, verts);
    }
    if (radius > 1.0e-8f) {
      const float3 tip = co[mid] + mid_n * radius;
      append_segment(co[mid], tip, float4(1.0f, 0.95f, 0.75f, 1.0f), verts);
    }
  }

  void append_curves_on_surface(Object &ob, Curve &curve, Vector<Vert> &verts)
  {
    if (!show_curves_) {
      return;
    }
    const float4 color(0.95f, 0.45f, 0.85f, 1.0f);
        for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(curve.curves_on_surf)) {
      CurveOnSurf * cos = &cos_ref;
      if (cos == nullptr) {
        continue;
      }
      Object *host_ob = (cos->host != nullptr) ? cos->host : &ob;
      Nurb *host = nullptr;
      if (host_ob->type == OB_SURF && host_ob->data != nullptr) {
        Curve *host_cu = id_cast<Curve *>(host_ob->data);
        ListBaseT<Nurb> *host_nurbs = BKE_curve_nurbs_get(host_cu);
        host = nurb_at(host_nurbs, cos->host_nu_index);
      }
      /* An invalid host index used to fall through to the first surface, which drew the old
       * UV on an unrelated face and, for the same object, with no transform at all. */
      if (host == nullptr) {
        continue;
      }
      const float4x4 to_local = same_object(host_ob, &ob) ?
                                   float4x4::identity() :
                                   ob.world_to_object() * host_ob->object_to_world();
      BKE_curve_on_surf_eval_display(host, cos);
      if (cos->disp_co != nullptr && cos->disp_count >= 2) {
        Vector<float3> drawn(cos->disp_count);
        for (int i = 0; i < cos->disp_count; i++) {
          const float *src = &cos->disp_co[i * 3];
        drawn[i] = math::transform_point(to_local, float3(src[0], src[1], src[2]));
        }
        for (int i = 0; i < cos->disp_count - 1; i++) {
          append_segment(drawn[i], drawn[i + 1], color, verts);
        }
      }
    }
  }

  void append_shared_edges(Object &ob, Curve &curve, Vector<Vert> &verts)
  {
    if (!show_edges_) {
      return;
    }
        for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(curve.shared_edges)) {
      CurveSharedEdge * edge = &edge_ref;
      if (edge == nullptr || !same_object(edge->ob_a, &ob)) {
        continue;
      }
      if (edge->ob_a == nullptr || edge->ob_a->data == nullptr) {
        continue;
      }
      Curve *cu_a = id_cast<Curve *>(edge->ob_a->data);
      ListBase *nurbs = BKE_curve_nurbs_get(cu_a);
      Nurb *host = nurb_at(nurbs, edge->nu_index_a);
      if (host == nullptr) {
        continue;
      }
      NurbTrim *trim = (edge->trim_index_a >= 0) ?
                           static_cast<NurbTrim *>(BLI_findlink(&host->trims, edge->trim_index_a)) :
                           nullptr;
      if (trim == nullptr) {
        continue;
      }
      const bool selected = (edge->flag & CU_SHARED_EDGE_SELECT) != 0;
      const float4 color = selected ? float4(1.0f, 0.85f, 0.2f, 1.0f) :
                                      float4(0.25f, 0.9f, 0.45f, 1.0f);
      const float4x4 to_local = float4x4::identity();
      const float radius = (edge->flag & CU_SHARED_EDGE_HAS_RADIUS) ? edge->radius : 0.0f;
      append_uv_curve(host, &trim->nurb_list, to_local, color, radius, verts);
    }
  }

  void sync_curves(Object &ob, ResourceHandleRange handle)
  {
    Curve &curve = DRW_object_get_data_for_drawing<Curve>(ob);
    ListBase *nurbs = BKE_curve_nurbs_get(&curve);
    if (nurbs == nullptr) {
      return;
    }
    if (!show_comb_ && !show_section_ && !show_curves_ && !show_edges_) {
      Vector<Vert> verts;
      append_conflicts(curve, 1.0f, verts);
      Batch *batch = upload(verts, GPU_PRIM_LINES);
      if (batch != nullptr) {
        lines_->draw(batch, handle);
        lines_has_draw_ = true;
      }
      return;
    }

    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(&ob);
    TreeFree mask;
    float mask_dist = 1.0e30f;
    float diag = 1.0f;
    if (mesh != nullptr) {
      const Span<float3> positions = mesh->vert_positions();
      const auto box = mesh->bounds_min_max();
      if (box) {
        diag = std::max(math::distance(box->min, box->max), 1.0e-6f);
      }
      if (!positions.is_empty()) {
        mask.tree = make_tree(positions, nullptr, 80000);
        const float spacing = diag / std::sqrt(float(std::max(int(positions.size()), 1)));
        mask_dist = std::max(spacing * 3.0f, diag * 0.02f);
      }
    }

    /* Tooth length: the gain times the curvature, with no size in it, or for a gain of zero the
     * old size-relative scale (files from before the gain keep their picture). A tooth stops at
     * the size of the object, so a near-singular point does not draw a line across the scene. */
    const float comb_scale = comb_gain_ > 0.0f ? comb_gain_ : diag * 0.08f * comb_user_;
    const float max_len = comb_gain_ > 0.0f ? diag : diag * 0.28f * comb_user_;
    /* The rate comb: its own gain, or as long as the curvature comb at a rate of one curvature
     * over a tenth of the object. */
    const float rate_scale = !show_rate_ ? 0.0f : (rate_gain_ > 0.0f ? rate_gain_ : comb_scale * diag * 0.1f);
    const float lift = std::max(diag * 0.006f, 1.0e-4f);
    const float4 spine_col(0.82f, 0.84f, 0.88f, 1.0f);
    const float4 section_col(0.95f, 0.82f, 0.15f, 1.0f);
    const float4 pos_col(0.15f, 0.75f, 0.95f, 1.0f);
    const float4 neg_col(0.95f, 0.42f, 0.12f, 1.0f);

    Vector<Vert> verts;
        for (Nurb &nu_ref : listbase_typed<Nurb>((*(nurbs)))) {
      Nurb * nu = &nu_ref;
      if (nu == nullptr || !surface_nurb(*nu)) {
        continue;
      }
      float umin, umax, vmin, vmax;
      BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
      if (!(umax > umin) || !(vmax > vmin)) {
        continue;
      }
      const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
      const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
      active_bez_ = cached_bezier(*nu);
      chord_tol_ = std::max(diag * 2.0e-4f, 1.0e-5f);

      if (show_comb_) {
        append_combs(*nu,
                     umin,
                     umax,
                     vmin,
                     vmax,
                     cyc_u,
                     cyc_v,
                     mask.tree,
                     mask_dist,
                     comb_scale,
                     max_len,
                     lift,
                     spine_col,
                     pos_col,
                     neg_col,
                     verts);
        if (rate_scale > 0.0f) {
          append_rate_combs(*nu, umin, umax, vmin, vmax, cyc_u, cyc_v, mask.tree, mask_dist, rate_scale, max_len,
                            lift, verts);
        }
      }
      if (show_section_) {
        append_section(*nu,
                       umin,
                       umax,
                       vmin,
                       vmax,
                       cyc_u,
                       cyc_v,
                       mask.tree,
                       mask_dist,
                       comb_scale,
                       max_len,
                       lift,
                       section_col,
                       pos_col,
                       neg_col,
                       verts,
                       rate_scale);
      }
    }

    append_curves_on_surface(ob, curve, verts);
    append_shared_edges(ob, curve, verts);
    append_conflicts(curve, diag, verts);

    Batch *batch = upload(verts, GPU_PRIM_LINES);
    if (batch != nullptr) {
      lines_->draw(batch, handle);
      lines_has_draw_ = true;
    }
  }

  bool eval_for_draw(const Nurb &nu, const float u, const float v, SurfDeriv &r) const
  {
    if (active_bez_ != nullptr) {
      const bke::nurbs_bezier::Eval ev = bke::nurbs_bezier::evaluate(*active_bez_, u, v);
      if (!ev.ok) {
        return false;
      }
      r.p = ev.p;
      r.du = ev.du;
      r.dv = ev.dv;
      r.duu = ev.duu;
      r.duv = ev.duv;
      r.dvv = ev.dvv;
      r.n = ev.n;
      r.ok = true;
      return true;
    }
    r = eval_surface(nu, u, v);
    return r.ok;
  }

  struct IsoNode {
    float t;
    SurfDeriv e;
    float kappa;
  };

  bool iso_node(const Nurb &nu,
                const bool vary_u,
                const float fixed,
                const float t,
                const float comb_scale,
                IsoNode &r) const
  {
    const float u = vary_u ? t : fixed;
    const float v = vary_u ? fixed : t;
    if (!eval_for_draw(nu, u, v, r.e)) {
      return false;
    }
    r.t = t;
    r.kappa = vary_u ? normal_curvature(r.e, r.e.du, r.e.duu) : normal_curvature(r.e, r.e.dv, r.e.dvv);
    (void)comb_scale;
    return true;
  }

  void subdivide_iso(const Nurb &nu,
                     const bool vary_u,
                     const float fixed,
                     const IsoNode &a,
                     const IsoNode &b,
                     const float comb_scale,
                     const float max_len,
                     const int depth,
                     int &budget,
                     Vector<IsoNode> &out) const
  {
    IsoNode mid;
    bool split = false;
    if (depth > 0 && budget > 0 &&
        iso_node(nu, vary_u, fixed, 0.5f * (a.t + b.t), comb_scale, mid))
    {
      const float err_p = math::distance(mid.e.p, (a.e.p + b.e.p) * 0.5f);
      const auto tip = [&](const IsoNode &n) {
        const float len = std::clamp(n.kappa * comb_scale, -max_len, max_len);
        return n.e.p + n.e.n * len;
      };
      const float err_t = math::distance(tip(mid), (tip(a) + tip(b)) * 0.5f);
      if (std::max(err_p, err_t) > chord_tol_) {
        split = true;
      }
    }
    if (!split) {
      out.append(b);
      return;
    }
    budget--;
    subdivide_iso(nu, vary_u, fixed, a, mid, comb_scale, max_len, depth - 1, budget, out);
    subdivide_iso(nu, vary_u, fixed, mid, b, comb_scale, max_len, depth - 1, budget, out);
  }

  void append_iso(const Nurb &nu,
                         float umin,
                         float umax,
                         float vmin,
                         float vmax,
                         bool vary_u,
                         bool cyclic_varying,
                         bool cyclic_fixed,
                         KDTreeLegacy<float3> *mask,
                         float mask_dist,
                         float comb_scale,
                         float max_len,
                         float lift,
                         const float4 &spine_col,
                         const float4 &pos_col,
                         const float4 &neg_col,
                         Vector<Vert> &verts)
  {
    for (int station = 0; station < iso_stations; station++) {
      const float fixed = vary_u ? param_at(vmin, vmax, station, iso_stations, cyclic_fixed) :
                                   param_at(umin, umax, station, iso_stations, cyclic_fixed);
      const float lo = vary_u ? umin : vmin;
      const float hi = vary_u ? umax : vmax;
      const float t0 = param_at(lo, hi, 0, 64, cyclic_varying);
      const float t1 = param_at(lo, hi, 63, 64, cyclic_varying);
      IsoNode a, b;
      if (!iso_node(nu, vary_u, fixed, t0, comb_scale, a) ||
          !iso_node(nu, vary_u, fixed, t1, comb_scale, b))
      {
        continue;
      }
      Vector<IsoNode> nodes;
      nodes.append(a);
      int budget = 80;
      subdivide_iso(nu, vary_u, fixed, a, b, comb_scale, max_len, 6, budget, nodes);
      bool drawing = false;
      bool all_on = true;
      float3 prev(0.0f);
      float3 first(0.0f);
      bool have_first = false;
      for (const IsoNode &node : nodes) {
        if (!node.e.ok || !on_tessellation(mask, mask_dist, node.e.p)) {
          drawing = false;
          all_on = false;
          continue;
        }
        const float3 sp = node.e.p + node.e.n * lift;
        if (!have_first) {
          first = sp;
          have_first = true;
        }
        if (drawing) {
          add_line(verts, prev, sp, spine_col);
        }
        const float len = std::clamp(node.kappa * comb_scale, -max_len, max_len);
        if (std::fabs(len) > max_len * 0.02f) {
          add_line(verts, sp, sp + node.e.n * len, len >= 0.0f ? pos_col : neg_col);
        }
        prev = sp;
        drawing = true;
      }
      if (cyclic_varying && all_on && have_first && drawing) {
        add_line(verts, prev, first, spine_col);
      }
    }
  }

  void append_combs(const Nurb &nu,
                           float umin,
                           float umax,
                           float vmin,
                           float vmax,
                           bool cyc_u,
                           bool cyc_v,
                           KDTreeLegacy<float3> *mask,
                           float mask_dist,
                           float comb_scale,
                           float max_len,
                           float lift,
                           const float4 &spine_col,
                           const float4 &pos_col,
                           const float4 &neg_col,
                           Vector<Vert> &verts)
  {
    append_iso(nu,
               umin,
               umax,
               vmin,
               vmax,
               true,
               cyc_u,
               cyc_v,
               mask,
               mask_dist,
               comb_scale,
               max_len,
               lift,
               spine_col,
               pos_col,
               neg_col,
               verts);
    append_iso(nu,
               umin,
               umax,
               vmin,
               vmax,
               false,
               cyc_v,
               cyc_u,
               mask,
               mask_dist,
               comb_scale,
               max_len,
               lift,
               spine_col,
               pos_col,
               neg_col,
               verts);
  }

  /** The rate comb's teeth and the envelope through their tips. */
  static constexpr float4 rate_col = float4(0.85f, 0.35f, 0.95f, 1.0f);

  /**
   * dk/ds along the iso lines the curvature comb uses, teeth along the normal on the far side of
   * the spine from the curvature teeth' lift, and a line through their tips: a G3 break is a jump
   * in that line where the curvature comb only bends.
   */
  void append_rate_combs(const Nurb &nu,
                                const float umin,
                                const float umax,
                                const float vmin,
                                const float vmax,
                                const bool cyc_u,
                                const bool cyc_v,
                                KDTreeLegacy<float3> *mask,
                                const float mask_dist,
                                const float rate_scale,
                                const float max_len,
                                const float lift,
                                Vector<Vert> &verts)
  {
    for (const bool vary_u : {true, false}) {
      const bool cyclic_varying = vary_u ? cyc_u : cyc_v;
      const bool cyclic_fixed = vary_u ? cyc_v : cyc_u;
      for (int station = 0; station < iso_stations; station++) {
        const float fixed = vary_u ? param_at(vmin, vmax, station, iso_stations, cyclic_fixed) :
                                     param_at(umin, umax, station, iso_stations, cyclic_fixed);
        bool have_prev = false;
        float3 prev_tip(0.0f);
        /* Denser than the curvature comb: the rate changes faster, and the envelope is the line. */
        const int samples = iso_samples * 4;
        for (int i = 0; i < samples; i++) {
          const float varying = vary_u ? param_at(umin, umax, i, samples, cyclic_varying) :
                                         param_at(vmin, vmax, i, samples, cyclic_varying);
          const float u = vary_u ? varying : fixed;
          const float v = vary_u ? fixed : varying;
          SurfDeriv e;
          double rate = 0.0;
          if (!eval_for_draw(nu, u, v, e) || !on_tessellation(mask, mask_dist, e.p) ||
              !iso_rate(nu, u, v, vary_u, vary_u ? umin : vmin, vary_u ? umax : vmax, rate))
          {
            have_prev = false;
            continue;
          }
          const float3 sp = e.p + e.n * lift;
          const float len = std::clamp(float(rate) * rate_scale, -max_len, max_len);
          const float3 tip = sp + e.n * len;
          if (std::fabs(len) > max_len * 0.01f) {
            add_line(verts, sp, tip, rate_col);
          }
          if (have_prev) {
            add_line(verts, prev_tip, tip, rate_col);
          }
          prev_tip = tip;
          have_prev = true;
        }
      }
    }
  }

  /**
   * dk/ds of the section by plane `plane_no` at (u, v): the section curvature a hair either way
   * along the section's tangent, over the arc between.
   */
  static bool section_rate(const Nurb &nu,
                           const float u,
                           const float v,
                           const float3 &plane_no,
                           const float2 &du_lim,
                           const float2 &dv_lim,
                           double &r_rate)
  {
    const SurfDeriv e = eval_surface(nu, u, v);
    if (!e.ok) {
      return false;
    }
    float3 T = math::cross(e.n, plane_no);
    if (!(math::length(T) > 1.0e-8f)) {
      return false;
    }
    T = math::normalize(T);
    const float E = math::dot(e.du, e.du), F = math::dot(e.du, e.dv), G = math::dot(e.dv, e.dv);
    const float det = E * G - F * F;
    if (!(std::fabs(det) > 1.0e-14f)) {
      return false;
    }
    const float ru = math::dot(e.du, T), rv = math::dot(e.dv, T);
    /* Parameter velocity of unit speed along T. */
    const float a = (G * ru - F * rv) / det, b = (E * rv - F * ru) / det;
    const float h = 1.0e-4f * std::max(du_lim.y - du_lim.x, dv_lim.y - dv_lim.x) /
                    std::max(std::sqrt(a * a + b * b), 1.0e-12f);
    float k[2];
    float3 dir;
    for (const int side : {0, 1}) {
      const float sgn = side ? 1.0f : -1.0f;
      const float uu = std::clamp(u + sgn * h * a, du_lim.x, du_lim.y);
      const float vv = std::clamp(v + sgn * h * b, dv_lim.x, dv_lim.y);
      if (!section_curvature(eval_surface(nu, uu, vv), plane_no, k[side], dir)) {
        return false;
      }
    }
    r_rate = double(k[1] - k[0]) / double(2.0f * h);
    return std::isfinite(r_rate);
  }

  void add_section_curve(const Nurb &nu,
                          float u0,
                          float v0,
                          float u1,
                          float v1,
                          const float3 &p0,
                          const float3 &p1,
                          const float3 &plane_co,
                          const float3 &plane_no,
                          const float lift,
                          const float4 &color,
                          const int depth,
                          int &budget,
                          Vector<Vert> &verts) const
  {
    if (active_bez_ == nullptr || depth <= 0 || budget <= 0) {
      add_line(verts, p0, p1, color);
      return;
    }
    float um = 0.5f * (u0 + u1);
    float vm = 0.5f * (v0 + v1);
    SurfDeriv mid;
    if (!eval_for_draw(nu, um, vm, mid)) {
      add_line(verts, p0, p1, color);
      return;
    }
    for (int step = 0; step < 4; step++) {
      const float f = math::dot(mid.p - plane_co, plane_no);
      const float gu = math::dot(mid.du, plane_no);
      const float gv = math::dot(mid.dv, plane_no);
      const float g2 = gu * gu + gv * gv;
      if (!(g2 > 1.0e-18f) || std::fabs(f) <= chord_tol_ * 0.25f) {
        break;
      }
      um -= f * gu / g2;
      vm -= f * gv / g2;
      if (!eval_for_draw(nu, um, vm, mid)) {
        add_line(verts, p0, p1, color);
        return;
      }
    }
    const float3 pm = mid.p + mid.n * lift;
    if (math::distance(pm, (p0 + p1) * 0.5f) <= chord_tol_) {
      add_line(verts, p0, p1, color);
      return;
    }
    budget--;
    add_section_curve(nu, u0, v0, um, vm, p0, pm, plane_co, plane_no, lift, color, depth - 1, budget, verts);
    add_section_curve(nu, um, vm, u1, v1, pm, p1, plane_co, plane_no, lift, color, depth - 1, budget, verts);
  }

  bool append_section_on_plane(const Nurb &nu,
                                      float umin,
                                      float umax,
                                      float vmin,
                                      float vmax,
                                      bool cyc_u,
                                      bool cyc_v,
                                      const float3 &plane_co,
                                      const float3 &plane_no,
                                      KDTreeLegacy<float3> *mask,
                                      float mask_dist,
                                      float comb_scale,
                                      float max_len,
                                      float lift,
                                      const float4 &section_col,
                                      const float4 &pos_col,
                                      const float4 &neg_col,
                                      Vector<Vert> &verts,
                                      const float rate_scale)
  {
    const int nu_s = section_intervals + 1;
    const int nv_s = section_intervals + 1;
    Array<float3> pts(nu_s * nv_s);
    Array<float> sd(nu_s * nv_s);
    Array<float2> uv(nu_s * nv_s);

    for (int j = 0; j < nv_s; j++) {
      const float v = cyc_v ? vmin + (vmax - vmin) * float(j % section_intervals) /
                                       float(section_intervals) :
                              param_at(vmin, vmax, j, nv_s, false);
      for (int i = 0; i < nu_s; i++) {
        const float u = cyc_u ? umin + (umax - umin) * float(i % section_intervals) /
                                         float(section_intervals) :
                                param_at(umin, umax, i, nu_s, false);
        const int idx = j * nu_s + i;
        const SurfDeriv e = eval_surface(nu, u, v);
        pts[idx] = e.p;
        uv[idx] = float2(u, v);
        sd[idx] = math::dot(e.p - plane_co, plane_no);
      }
    }

    auto edge_hit = [&](int ia, int ib, float &u, float &v, float3 &p) -> bool {
      const float a = sd[ia];
      const float b = sd[ib];
      if (!((a < 0.0f && b > 0.0f) || (a > 0.0f && b < 0.0f))) {
        return false;
      }
      const float t = a / (a - b);
      u = math::interpolate(uv[ia].x, uv[ib].x, t);
      v = math::interpolate(uv[ia].y, uv[ib].y, t);
      p = math::interpolate(pts[ia], pts[ib], t);
      return true;
    };

    bool any = false;
    for (int j = 0; j < section_intervals; j++) {
      for (int i = 0; i < section_intervals; i++) {
        const int i00 = j * nu_s + i;
        const int i10 = i00 + 1;
        const int i01 = i00 + nu_s;
        const int i11 = i01 + 1;
        float us[4], vs[4];
        float3 ps[4];
        int hits = 0;
        auto push = [&](int ia, int ib) {
          if (hits >= 4) {
            return;
          }
          if (edge_hit(ia, ib, us[hits], vs[hits], ps[hits])) {
            hits++;
          }
        };
        push(i00, i10);
        push(i10, i11);
        push(i01, i11);
        push(i00, i01);
        if (hits < 2) {
          continue;
        }
        const int pairs = hits / 2;
        for (int pair = 0; pair < pairs; pair++) {
          const int h0 = pair * 2;
          const int h1 = h0 + 1;
          SurfDeriv e0, e1;
          if (!eval_for_draw(nu, us[h0], vs[h0], e0) || !eval_for_draw(nu, us[h1], vs[h1], e1)) {
            continue;
          }
          if (!on_tessellation(mask, mask_dist, e0.p) && !on_tessellation(mask, mask_dist, e1.p)) {
            continue;
          }
          const float3 s0 = e0.p + e0.n * lift;
          const float3 s1 = e1.p + e1.n * lift;
          int curve_budget = 48;
          add_section_curve(nu,
                            us[h0],
                            vs[h0],
                            us[h1],
                            vs[h1],
                            s0,
                            s1,
                            plane_co,
                            plane_no,
                            lift,
                            section_col,
                            6,
                            curve_budget,
                            verts);
          float k0 = 0.0f, k1 = 0.0f;
          float3 d0 = e0.n, d1 = e1.n;
          const bool curved = section_curvature(e0, plane_no, k0, d0) &&
                              section_curvature(e1, plane_no, k1, d1);
          if (curved) {
            const float len0 = std::clamp(k0 * comb_scale, -max_len, max_len);
            const float len1 = std::clamp(k1 * comb_scale, -max_len, max_len);
            if (std::fabs(len0) > max_len * 0.02f) {
              add_line(verts, s0, s0 + d0 * len0, len0 >= 0.0f ? pos_col : neg_col);
            }
            if (std::fabs(len1) > max_len * 0.02f) {
              add_line(verts, s1, s1 + d1 * len1, len1 >= 0.0f ? pos_col : neg_col);
            }
            double r0 = 0.0, r1 = 0.0;
            if (rate_scale > 0.0f &&
                section_rate(nu, us[h0], vs[h0], plane_no, float2(umin, umax), float2(vmin, vmax), r0) &&
                section_rate(nu, us[h1], vs[h1], plane_no, float2(umin, umax), float2(vmin, vmax), r1))
            {
              const float3 t0 = s0 + d0 * std::clamp(float(r0) * rate_scale, -max_len, max_len);
              const float3 t1 = s1 + d1 * std::clamp(float(r1) * rate_scale, -max_len, max_len);
              add_line(verts, s0, t0, rate_col);
              add_line(verts, t0, t1, rate_col);
            }
          }
          any = true;
        }
      }
    }
    return any;
  }

  void append_section(const Nurb &nu,
                             float umin,
                             float umax,
                             float vmin,
                             float vmax,
                             bool cyc_u,
                             bool cyc_v,
                             KDTreeLegacy<float3> *mask,
                             float mask_dist,
                             float comb_scale,
                             float max_len,
                             float lift,
                             const float4 &section_col,
                             const float4 &pos_col,
                             const float4 &neg_col,
                             Vector<Vert> &verts,
                             const float rate_scale)
  {
    float3 bmin(1.0e30f);
    float3 bmax(-1.0e30f);
    constexpr int coarse = 8;
    for (int j = 0; j < coarse; j++) {
      const float v = param_at(vmin, vmax, j, coarse, cyc_v);
      for (int i = 0; i < coarse; i++) {
        const float u = param_at(umin, umax, i, coarse, cyc_u);
        const SurfDeriv e = eval_surface(nu, u, v);
        if (!e.ok) {
          continue;
        }
        bmin = math::min(bmin, e.p);
        bmax = math::max(bmax, e.p);
      }
    }
    if (!(bmax.x >= bmin.x)) {
      return;
    }
    const float3 size = bmax - bmin;
    const float3 center = (bmin + bmax) * 0.5f;
    int axes[3] = {0, 1, 2};
    if (size[axes[0]] < size[axes[1]]) {
      std::swap(axes[0], axes[1]);
    }
    if (size[axes[0]] < size[axes[2]]) {
      std::swap(axes[0], axes[2]);
    }
    if (size[axes[1]] < size[axes[2]]) {
      std::swap(axes[1], axes[2]);
    }
    for (const int axis : axes) {
      float3 plane_no(0.0f);
      plane_no[axis] = 1.0f;
      if (append_section_on_plane(nu,
                                  umin,
                                  umax,
                                  vmin,
                                  vmax,
                                  cyc_u,
                                  cyc_v,
                                  center,
                                  plane_no,
                                  mask,
                                  mask_dist,
                                  comb_scale,
                                  max_len,
                                  lift,
                                  section_col,
                                  pos_col,
                                  neg_col,
                                  verts, rate_scale))
      {
        return;
      }
    }
  }

  /** A normalized tessellation parameter in the knot domain, including unwrapped seam UVs. */
  static float uv_param(const float t, const float lo, const float hi, const bool cyclic)
  {
    const float normalized = cyclic ? t - std::floor(t) : t;
    return lo + normalized * (hi - lo);
  }

  struct FieldVert {
    float3 pos;
    float4 uv_id;
    float4 nor;
  };
  static_assert(sizeof(FieldVert) == sizeof(float) * 11, "Field vertex must be tightly packed");

  struct FieldDraw {
    Batch *batch = nullptr;
    gpu::StorageBuf *ssbo = nullptr;
    float diag = 1.0f;
    bool analytic = false;
  };

  const bke::nurbs_bezier::Surface *cached_bezier(const Nurb &nu)
  {
    if (const bke::nurbs_bezier::Surface *found = bezier_frame_.lookup_ptr(&nu)) {
      return found->ok ? found : nullptr;
    }
    bke::nurbs_bezier::Surface built;
    bke::nurbs_bezier::build(nu, built);
    bezier_frame_.add_new(&nu, std::move(built));
    const bke::nurbs_bezier::Surface *stored = bezier_frame_.lookup_ptr(&nu);
    return (stored != nullptr && stored->ok) ? stored : nullptr;
  }

  /**
   * Display triangles of \a ob, split once at edge midpoints. When the surface converts to
   * Bézier patches, midpoints lie on the patch and each corner carries its knot-domain parameter
   * so the fragment shader can project the view ray. Otherwise the corner normal is the
   * evaluator's, which is the previous image. Cached until the mesh or the points change.
   */
  FieldDraw field_draw(const Object &ob)
  {
    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(&ob);
    const Curve &curve = DRW_object_get_data_for_drawing<Curve>(ob);
    const ListBase *nurbs = BKE_curve_nurbs_get(const_cast<Curve *>(&curve));
    if (mesh == nullptr || nurbs == nullptr) {
      return {};
    }
    const Span<float3> positions = mesh->vert_positions();
    const Span<int> corner_verts = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    const Span<int> tri_faces = mesh->corner_tri_faces();
    const VArraySpan<float2> uvs = *mesh->attributes().lookup<float2>("UVMap", bke::AttrDomain::Corner);
    const VArraySpan<int> face_nurbs = *mesh->attributes().lookup<int>(".sheet_nu",
                                                                     bke::AttrDomain::Face);
    const VArraySpan<bool> grid_uvs = *mesh->attributes().lookup<bool>(".sheet_grid_uv",
                                                                    bke::AttrDomain::Face);
    if (positions.is_empty() || tris.is_empty() || uvs.is_empty() || tris.size() > 400000) {
      return {};
    }
    /* What the batch depends on. */
    uint64_t hash = 1469598103934665603ull;
    auto mix = [&](const void *data, const size_t size) {
      const uint8_t *b = static_cast<const uint8_t *>(data);
      for (size_t i = 0; i < size; i++) {
        hash = (hash ^ b[i]) * 1099511628211ull;
      }
    };
    mix(positions.data(), positions.size_in_bytes());
    mix(uvs.data(), uvs.size_in_bytes());
    mix(corner_verts.data(), corner_verts.size_in_bytes());
    mix(tris.data(), tris.size_in_bytes());
    mix(tri_faces.data(), tri_faces.size_in_bytes());
    mix(face_nurbs.data(), face_nurbs.size() * sizeof(int));
    mix(grid_uvs.data(), grid_uvs.size() * sizeof(bool));
    Vector<const Nurb *> surfs;
    Vector<int> nurb_to_surface;
    for (const Nurb &nu : listbase_typed<Nurb>(*const_cast<ListBase *>(nurbs))) {
      nurb_to_surface.append(surface_nurb(nu) ? int(surfs.size()) : -1);
      if (surface_nurb(nu)) {
        surfs.append(&nu);
        mix(nu.bp, sizeof(BPoint) * size_t(nu.pntsu * nu.pntsv));
        if (nu.knotsu != nullptr) {
          mix(nu.knotsu, sizeof(float) * size_t(KNOTSU(&nu)));
        }
        if (nu.knotsv != nullptr) {
          mix(nu.knotsv, sizeof(float) * size_t(KNOTSV(&nu)));
        }
      }
    }
    if (surfs.is_empty()) {
      return {};
    }
    DenseCache &entry = dense_cache_.lookup_or_add_default(&ob);
    entry.used = true;
    if (entry.batch && entry.ssbo && entry.hash == hash) {
      return {entry.batch.get(), entry.ssbo.get(), entry.diag, entry.analytic};
    }
    entry.batch.reset();
    entry.ssbo.reset();
    entry.hash = hash;
    entry.analytic = false;

    struct Domain {
      float lo[2], hi[2];
      bool cyclic[2];
    };
    Vector<Domain> domains;
    for (const Nurb *nu : surfs) {
      Domain d;
      BKE_nurbs_domain(const_cast<Nurb *>(nu), &d.lo[0], &d.hi[0], &d.lo[1], &d.hi[1]);
      d.cyclic[0] = (nu->flagu & CU_NURB_CYCLIC) != 0;
      d.cyclic[1] = (nu->flagv & CU_NURB_CYCLIC) != 0;
      domains.append(d);
    }
    const auto box = mesh->bounds_min_max();
    const float diag = box ? std::max(math::distance(box->min, box->max), 1.0e-6f) : 1.0f;
    const float match_tol = std::max(diag * 1.0e-4f, 1.0e-6f);
    entry.diag = diag;

    Vector<bke::nurbs_bezier::Surface> bez(surfs.size());
    Vector<int> packed_index;
    packed_index.resize(surfs.size(), -1);
    Vector<float4> surf_recs;
    Vector<float4> patch_recs;
    Vector<float4> cps;
    for (const int s : surfs.index_range()) {
      if (!bke::nurbs_bezier::build(*surfs[s], bez[s])) {
        bez[s].ok = false;
        continue;
      }
      const bke::nurbs_bezier::Surface &src = bez[s];
      const int patch_base = int(patch_recs.size() / 2);
      const float flags = float((src.cyclic_u ? 1 : 0) + (src.cyclic_v ? 2 : 0));
      surf_recs.append(float4(float(src.spans_u), float(src.spans_v), float(patch_base), flags));
      surf_recs.append(float4(float(src.u0), float(src.u1), float(src.v0), float(src.v1)));
      for (const bke::nurbs_bezier::Patch &patch : src.patches) {
        const int ncp = (patch.degree_u + 1) * (patch.degree_v + 1);
        const int cp_off = int(cps.size());
        patch_recs.append(float4(float(patch.u0), float(patch.u1), float(patch.v0), float(patch.v1)));
        patch_recs.append(float4(float(patch.degree_u), float(patch.degree_v), float(cp_off), 0.0f));
        for (int i = 0; i < ncp; i++) {
          const double4 c = src.cp[patch.cp_offset + i];
          cps.append(float4(float(c.x), float(c.y), float(c.z), float(c.w)));
        }
      }
      packed_index[s] = int(surf_recs.size() / 2) - 1;
      entry.analytic = true;
      if (bezier_frame_.lookup_ptr(surfs[s]) == nullptr) {
        bezier_frame_.add_new(surfs[s], src);
      }
    }

    auto eval_at = [&](const int s, const float2 &uv, float3 &r_p, float3 &r_n) {
      const Domain &d = domains[s];
      const SurfDeriv e = eval_surface(*surfs[s],
                                       uv_param(uv.x, d.lo[0], d.hi[0], d.cyclic[0]),
                                       uv_param(uv.y, d.lo[1], d.hi[1], d.cyclic[1]));
      r_p = e.p;
      r_n = e.n;
      return e.ok;
    };
    const Span<float3> corner_normals = mesh->corner_normals();
    Vector<FieldVert> verts;
    verts.reserve(tris.size() * 12);
    int surf = 0;
    for (const int tri_index : tris.index_range()) {
      const int3 &tri = tris[tri_index];
      const int c[3] = {tri.x, tri.y, tri.z};
      float3 p[3], n[3];
      float ku[3], kv[3];
      bool matched = false;
      /* Untrimmed displist grids store the V row in uv.x and the U column in uv.y.
       * Trimmed meshes store (u, v). A miss keeps the interpolated displist normal. */
      bool swap_uv = false;
      /* Sheet conversion preserves face provenance through seam welding. Its inserted corners
       * have interpolated UVs and snapped positions, so a strict position test can reject the
       * correct surface. Use the recorded source and leave projection to the fragment shader. */
      if (!face_nurbs.is_empty() && !grid_uvs.is_empty()) {
        const int face = tri_faces[tri_index];
        const int nu = face_nurbs[face];
        if (nu >= 0 && nu < nurb_to_surface.size() && nurb_to_surface[nu] >= 0) {
          surf = nurb_to_surface[nu];
          swap_uv = grid_uvs[face];
          matched = true;
          for (int k = 0; k < 3; k++) {
            const float2 uv = swap_uv ? float2(uvs[c[k]].y, uvs[c[k]].x) : uvs[c[k]];
            float3 q;
            matched &= eval_at(surf, uv, q, n[k]);
          }
        }
      }
      for (int attempt = 0; attempt <= surfs.size() && !matched; attempt++) {
        const int s = (attempt == 0) ? surf : attempt - 1;
        if (attempt > 0 && s == surf) {
          continue;
        }
        for (const bool swap : {false, true}) {
          bool ok = true;
          for (int k = 0; k < 3 && ok; k++) {
            float2 uv = uvs[c[k]];
            if (swap) {
              std::swap(uv.x, uv.y);
            }
            float3 q;
            ok = eval_at(s, uv, q, n[k]) &&
                 math::distance(q, positions[corner_verts[c[k]]]) <= match_tol;
          }
          if (ok) {
            matched = true;
            swap_uv = swap;
            surf = s;
            break;
          }
        }
      }
      float u01[3], v01[3];
      for (int k = 0; k < 3; k++) {
        p[k] = positions[corner_verts[c[k]]];
        u01[k] = swap_uv ? uvs[c[k]].y : uvs[c[k]].x;
        v01[k] = swap_uv ? uvs[c[k]].x : uvs[c[k]].y;
        if (!matched) {
          n[k] = corner_normals[c[k]];
        }
      }
      if (matched) {
        auto unwrap = [](float &a, float &b, float &c) {
          const float mn = std::min({a, b, c});
          const float mx = std::max({a, b, c});
          if (mx - mn > 0.5f) {
            if (a < 0.5f) {
              a += 1.0f;
            }
            if (b < 0.5f) {
              b += 1.0f;
            }
            if (c < 0.5f) {
              c += 1.0f;
            }
          }
        };
        if (domains[surf].cyclic[0]) {
          unwrap(u01[0], u01[1], u01[2]);
        }
        if (domains[surf].cyclic[1]) {
          unwrap(v01[0], v01[1], v01[2]);
        }
        const float ulo = domains[surf].lo[0], uhi = domains[surf].hi[0];
        const float vlo = domains[surf].lo[1], vhi = domains[surf].hi[1];
        for (int k = 0; k < 3; k++) {
          ku[k] = ulo + u01[k] * (uhi - ulo);
          kv[k] = vlo + v01[k] * (vhi - vlo);
          if (bez[surf].ok) {
            const bke::nurbs_bezier::Eval ev = bke::nurbs_bezier::evaluate(bez[surf], ku[k], kv[k]);
            if (ev.ok) {
              n[k] = ev.n;
            }
          }
        }
      }
      else {
        for (int k = 0; k < 3; k++) {
          ku[k] = 0.0f;
          kv[k] = 0.0f;
        }
      }
      float3 mp[3], mn[3];
      float mku[3], mkv[3];
      for (int k = 0; k < 3; k++) {
        const int a = k, b = (k + 1) % 3;
        mp[k] = (p[a] + p[b]) * 0.5f;
        mn[k] = math::normalize(n[a] + n[b]);
        mku[k] = (ku[a] + ku[b]) * 0.5f;
        mkv[k] = (kv[a] + kv[b]) * 0.5f;
        /* Stay on the display triangle so the depth test still matches the solid mesh.
         * The parameter is what the fragment shader projects onto the patch. */
        if (matched && bez[surf].ok) {
          const bke::nurbs_bezier::Eval ev = bke::nurbs_bezier::evaluate(bez[surf], mku[k], mkv[k]);
          if (ev.ok) {
            mn[k] = ev.n;
          }
        }
      }
      const float sid = (matched && packed_index[surf] >= 0) ? float(packed_index[surf]) : -1.0f;
      auto put = [&](const float3 &pos, const float u, const float v, const float3 &nor) {
        verts.append(FieldVert{pos, float4(u, v, sid, 0.0f), float4(nor.x, nor.y, nor.z, 0.0f)});
      };
      /* Four triangles, keeping the winding. */
      put(p[0], ku[0], kv[0], n[0]), put(mp[0], mku[0], mkv[0], mn[0]), put(mp[2], mku[2], mkv[2], mn[2]);
      put(mp[0], mku[0], mkv[0], mn[0]), put(p[1], ku[1], kv[1], n[1]), put(mp[1], mku[1], mkv[1], mn[1]);
      put(mp[2], mku[2], mkv[2], mn[2]), put(mp[1], mku[1], mkv[1], mn[1]), put(p[2], ku[2], kv[2], n[2]);
      put(mp[0], mku[0], mkv[0], mn[0]), put(mp[1], mku[1], mkv[1], mn[1]), put(mp[2], mku[2], mkv[2], mn[2]);
    }
    Vector<float4> data;
    const float cp_base = float(1 + surf_recs.size() + patch_recs.size());
    data.append(float4(float(surf_recs.size() / 2), float(patch_recs.size() / 2), cp_base, 0.0f));
    for (const float4 &rec : surf_recs) {
      data.append(rec);
    }
    for (const float4 &rec : patch_recs) {
      data.append(rec);
    }
    for (const float4 &cp : cps) {
      data.append(cp);
    }
    entry.ssbo.reset(GPU_storagebuf_create_ex(
        data.size() * sizeof(float4), data.data(), GPU_USAGE_STATIC, "surface_bezier"));

    GPUVertFormat format = {0};
    GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    GPU_vertformat_attr_add(&format, "uv_id", gpu::VertAttrType::SFLOAT_32_32_32_32);
    GPU_vertformat_attr_add(&format, "nor", gpu::VertAttrType::SFLOAT_32_32_32_32);
    gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
    GPU_vertbuf_data_alloc(*vbo, verts.size());
    vbo->data<FieldVert>().copy_from(verts);
    entry.batch = make_batch(GPU_batch_create_ex(GPU_PRIM_TRIS, vbo, nullptr, GPU_BATCH_OWNS_VBO));
    return {entry.batch.get(), entry.ssbo.get(), entry.diag, entry.analytic};
  }

  /** Signed distance as a tolerance map: green within, yellow to red outside, cyan to blue inside. */
  static float4 signed_color(const float d, const float range)
  {
    const float t = d / range;
    const float a = std::fabs(t);
    const float3 ok(0.25f, 0.8f, 0.3f);
    if (a <= 1.0f) {
      return float4(ok.x, ok.y, ok.z, 0.9f);
    }
    /* One to ten tolerances, on a log scale. */
    const float f = std::clamp(std::log10(a), 0.0f, 1.0f);
    const float3 near = t > 0.0f ? float3(0.95f, 0.85f, 0.15f) : float3(0.15f, 0.8f, 0.9f);
    const float3 far = t > 0.0f ? float3(0.85f, 0.12f, 0.1f) : float3(0.15f, 0.25f, 0.85f);
    const float3 c = math::interpolate(near, far, f);
    return float4(c.x, c.y, c.z, 0.9f);
  }

  /**
   * The surface's tessellation colored by its signed distance to the nearest of the selected mesh
   * objects (positive along the mesh's face normal). The meshes are compared where they are: a
   * scan is aligned first, nothing is registered here. The color range is the deviation range,
   * or the surface's seam tolerance (0.001 mm by default).
   */
  void draw_mesh_deviation(const SurfRef &src)
  {
    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(src.object);
    if (mesh == nullptr) {
      return;
    }
    const Span<float3> positions = mesh->vert_positions();
    const Span<int> corner_verts = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    if (positions.is_empty() || tris.is_empty()) {
      return;
    }
    const Curve &curve = DRW_object_get_data_for_drawing<Curve>(*src.object);
    const float range = deviation_range_ > 1.0e-12f ?
                            deviation_range_ :
                            float(curve.seam_tol > 0.0f ? double(curve.seam_tol) :
                                                          bke::nurbs_seam::default_distance(unit_scale_));
    struct Target {
      const Object *ob;
      bke::BVHTreeFromMesh bvh;
      float4x4 to_local;
    };
    Vector<Target> targets;
    for (const Object *ob : meshes_) {
      const Mesh *m = BKE_object_get_evaluated_mesh(ob);
      if (m == nullptr || m->faces_num == 0) {
        continue;
      }
      targets.append({ob, m->bvh_corner_tris(), math::invert(ob->object_to_world())});
    }
    const float4x4 &world = src.object->object_to_world();
    Array<float4> colors(positions.size());
    for (const int i : positions.index_range()) {
      const float3 w = math::transform_point(world, positions[i]);
      float best = FLT_MAX, signed_dist = 0.0f;
      for (const Target &t : targets) {
        if (t.bvh.tree == nullptr) {
          continue;
        }
        const float3 local = math::transform_point(t.to_local, w);
        BVHTreeNearest nearest;
        nearest.index = -1;
        nearest.dist_sq = FLT_MAX;
        BLI_bvhtree_find_nearest(t.bvh.tree, local, &nearest, t.bvh.nearest_callback,
                                 const_cast<bke::BVHTreeFromMesh *>(&t.bvh));
        if (nearest.index < 0) {
          continue;
        }
        const float3 q = math::transform_point(t.ob->object_to_world(), float3(nearest.co));
        const float3 nw = math::normalize(math::transform_direction(math::transpose(t.to_local), float3(nearest.no)));
        const float dist = math::distance(w, q);
        if (dist < best) {
          best = dist;
          signed_dist = math::dot(w - q, nw) >= 0.0f ? dist : -dist;
        }
      }
      colors[i] = (best == FLT_MAX) ? float4(0.5f, 0.5f, 0.5f, 0.6f) : signed_color(signed_dist, range);
    }
    Vector<Vert> verts;
    verts.reserve(tris.size() * 3);
    for (const int3 &tri : tris) {
      for (const int corner : {tri.x, tri.y, tri.z}) {
        const int v = corner_verts[corner];
        verts.append(Vert{positions[v], colors[v]});
      }
    }
    Batch *batch = upload(verts, GPU_PRIM_TRIS);
    if (batch != nullptr) {
      deviation_->draw(batch, src.handle);
      deviation_has_draw_ = true;
    }
  }

  void draw_deviation(const SurfRef &src, KDTreeLegacy<float3> *tree, float range)
  {
    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(src.object);
    if (mesh == nullptr || tree == nullptr) {
      return;
    }
    const Span<float3> positions = mesh->vert_positions();
    const Span<int> corner_verts = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    if (positions.is_empty() || tris.is_empty()) {
      return;
    }

    const float4x4 &world = src.object->object_to_world();
    Array<float4> colors(positions.size(), float4(0.15f, 0.25f, 0.85f, 0.9f));
    for (const int i : positions.index_range()) {
      const float3 w = math::transform_point(world, positions[i]);
      KDTreeNearest<float3> nearest;
      float dist = 0.0f;
      if (kdtree_find_nearest(tree, w, &nearest) != -1) {
        dist = nearest.dist;
      }
      colors[i] = heat_color(dist / range);
    }

    const int tri_step = std::max(1, int(tris.size() / 120000));
    Vector<Vert> verts;
    verts.reserve(std::min(int(tris.size()), 120000) * 3);
    for (int t = 0; t < tris.size(); t += tri_step) {
      const int3 tri = tris[t];
      const int corners[3] = {int(tri.x), int(tri.y), int(tri.z)};
      for (const int corner : corners) {
        if (corner < 0 || corner >= corner_verts.size()) {
          verts.clear();
          return;
        }
        const int v = corner_verts[corner];
        if (v < 0 || v >= positions.size()) {
          verts.clear();
          return;
        }
        verts.append(Vert{positions[v], colors[v]});
      }
    }
    Batch *batch = upload(verts, GPU_PRIM_TRIS);
    if (batch != nullptr) {
      deviation_->draw(batch, src.handle);
      deviation_has_draw_ = true;
    }
  }
};

}  // namespace blender::draw::overlay
