/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup overlay
 *
 * NURBS parameter-space control net in the image editor: U and V knot lines,
 * trim curves and their control points. Positions stay in UV so the image
 * view matrix can pan and zoom them.
 */

#pragma once

#include <memory>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_color_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_space_types.h"
#include "DNA_theme_types.h"

#include "BKE_curve.hh"

#include "DEG_depsgraph_query.hh"

#include "GPU_batch.hh"
#include "GPU_shader_builtin.hh"
#include "GPU_vertex_buffer.hh"
#include "GPU_vertex_format.hh"

#include "UI_resources.hh"

#include "overlay_base.hh"

namespace blender::draw::overlay {

class NurbsUV : Overlay {
 private:
  using OwnedBatch = BatchPtr;

  struct Vert {
    float3 pos;
    float4 color;
  };
  static_assert(sizeof(Vert) == sizeof(float) * 7, "NURBS UV vertex must be tightly packed");

  PassSimple lines_ps_ = {"NURBS UV Lines"};
  PassSimple points_ps_ = {"NURBS UV Points"};
  Vector<OwnedBatch> owned_;
  Batch *lines_batch_ = nullptr;
  Batch *points_batch_ = nullptr;
  float4x4 mvp_ = float4x4::identity();
  float point_size_ = 6.0f;

  static float4 theme_color(const int id)
  {
    float4 color;
    ui::theme::get_color_4fv(id, color);
    return color;
  }

  static void nurbs_span(Nurb &nu, float &umin, float &umax, float &vmin, float &vmax)
  {
    BKE_nurbs_uvbounds(&nu, &umin, &umax, &vmin, &vmax);
    if (nu.pntsv <= 1) {
      vmin = 0.0f;
      vmax = 1.0f;
    }
  }

  Batch *upload(const Vector<Vert> &verts, const GPUPrimType prim)
  {
    if (verts.size() < 2 && prim != GPU_PRIM_POINTS) {
      return nullptr;
    }
    if (verts.is_empty()) {
      return nullptr;
    }
    GPUVertFormat format = {0};
    GPU_vertformat_attr_add(&format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    GPU_vertformat_attr_add(&format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
    gpu::VertBuf *vbo = GPU_vertbuf_create_with_format(format);
    GPU_vertbuf_data_alloc(*vbo, verts.size());
    vbo->data<Vert>().copy_from(verts);
    owned_.append(make_batch(GPU_batch_create_ex(prim, vbo, nullptr, GPU_BATCH_OWNS_VBO)));
    return owned_.last().get();
  }

  static void add_line(Vector<Vert> &verts,
                       const float ax,
                       const float ay,
                       const float bx,
                       const float by,
                       const float4 &color)
  {
    verts.append({float3(ax, ay, 0.0f), color});
    verts.append({float3(bx, by, 0.0f), color});
  }

 public:
  void begin_sync(Resources &res, const State &state) final
  {
    lines_batch_ = nullptr;
    points_batch_ = nullptr;
    owned_.clear();
    enabled_ = false;

    /* The draw context hands out the evaluated object, which has no edit nurbs.
     * The control net lives on the original. */
    const Object *ob = state.object_active ? DEG_get_original(state.object_active) : nullptr;
    if (state.space_type != SPACE_IMAGE || state.hide_overlays || state.is_depth_only_drawing ||
        res.is_selection() || ob == nullptr || ob->type != OB_SURF ||
        (ob->mode & OB_MODE_EDIT) == 0)
    {
      return;
    }
    const SpaceImage *sima = reinterpret_cast<const SpaceImage *>(state.space_data);
    if (sima == nullptr || sima->mode == SI_MODE_PAINT ||
        (sima->overlay.flag & SI_OVERLAY_SHOW_OVERLAYS) == 0)
    {
      return;
    }

    Curve *cu = id_cast<Curve *>(const_cast<Object *>(ob)->data);
    if (cu->editnurb == nullptr) {
      return;
    }

    const float4 u_color = theme_color(TH_NURB_ULINE);
    const float4 u_sel = theme_color(TH_NURB_SEL_ULINE);
    const float4 v_color = theme_color(TH_NURB_VLINE);
    const float4 v_sel = theme_color(TH_NURB_SEL_VLINE);
    const float4 cv_color = theme_color(TH_VERTEX);
    const float4 cv_sel = theme_color(TH_VERTEX_SELECT);
    /* The point shader writes its color through unchanged. The line shader
     * converts sRGB, so points are converted here. */
    float4 cv_color_lin = cv_color;
    float4 cv_sel_lin = cv_sel;
    srgb_to_linearrgb_v4(cv_color_lin, cv_color_lin);
    srgb_to_linearrgb_v4(cv_sel_lin, cv_sel_lin);

    Vector<Vert> lines;
    Vector<Vert> points;
    for (Nurb &nu : cu->editnurb->nurbs) {
      if (nu.knotsu == nullptr) {
        continue;
      }
      NurbEditKnot *ek = BKE_nurbs_editKnot_get(&nu);
      float umin, umax, vmin, vmax;
      nurbs_span(nu, umin, umax, vmin, vmax);
      if (ek != nullptr) {
        for (int i = 0; i < ek->num_breaksu; i++) {
          const float u = ek->breaksu[i].loc;
          const bool selected = (ek->breaksu[i].flag & SELECT) != 0;
          add_line(lines, u, vmin, u, vmax, selected ? u_sel : u_color);
        }
        for (int i = 0; i < ek->num_breaksv; i++) {
          const float v = ek->breaksv[i].loc;
          const bool selected = (ek->breaksv[i].flag & SELECT) != 0;
          add_line(lines, umin, v, umax, v, selected ? v_sel : v_color);
        }
      }
      for (NurbTrim &nt : nu.trims) {
        const float4 trim_color = (nt.flag & SELECT) ? v_sel : v_color;
        float (*trim_uv)[2] = nullptr;
        const int count = BKE_nurbTrim_tess(&nt, &trim_uv);
        for (int i = 0; i + 1 < count; i++) {
          add_line(lines,
                   trim_uv[i][0],
                   trim_uv[i][1],
                   trim_uv[i + 1][0],
                   trim_uv[i + 1][1],
                   trim_color);
        }
        if (trim_uv != nullptr) {
          MEM_freeN(trim_uv);
        }
        for (Nurb &trim_nu : nt.nurb_list) {
          if (trim_nu.bp == nullptr) {
            continue;
          }
          const int n = trim_nu.pntsu * math::max(trim_nu.pntsv, 1);
          const bool cyclic = (trim_nu.flagu & CU_NURB_CYCLIC) != 0;
          for (int i = 0; i < n; i++) {
            const BPoint &bp = trim_nu.bp[i];
            const bool selected = (bp.f1 & SELECT) != 0;
            points.append({float3(bp.vec[0], bp.vec[1], 0.0f), selected ? cv_sel_lin : cv_color_lin});
            const int next = i + 1;
            if (next < n || (cyclic && n > 2)) {
              const BPoint &bp_next = trim_nu.bp[next % n];
              add_line(lines, bp.vec[0], bp.vec[1], bp_next.vec[0], bp_next.vec[1], cv_color);
            }
          }
        }
      }
    }

    lines_batch_ = upload(lines, GPU_PRIM_LINES);
    points_batch_ = upload(points, GPU_PRIM_POINTS);
    if (lines_batch_ == nullptr && points_batch_ == nullptr) {
      return;
    }
    enabled_ = true;
    point_size_ = ui::theme::get_value_f(TH_VERTEX_SIZE) * UI_SCALE_FAC;

    if (lines_batch_ != nullptr) {
      lines_ps_.init();
      lines_ps_.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_BLEND_ALPHA);
      lines_ps_.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_FLAT_COLOR));
      lines_ps_.push_constant("ModelViewProjectionMatrix", &mvp_);
      lines_ps_.draw(lines_batch_);
    }
    if (points_batch_ != nullptr) {
      points_ps_.init();
      points_ps_.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_BLEND_ALPHA);
      points_ps_.shader_set(GPU_shader_get_builtin_shader(GPU_SHADER_3D_POINT_FLAT_COLOR));
      points_ps_.push_constant("ModelViewProjectionMatrix", &mvp_);
      points_ps_.push_constant("size", &point_size_);
      points_ps_.draw(points_batch_);
    }
  }

  void draw(Framebuffer &framebuffer, Manager &manager, View &view)
  {
    if (!enabled_) {
      return;
    }
    mvp_ = float4x4(view.winmat()) * float4x4(view.viewmat());
    GPU_framebuffer_bind(framebuffer);
    if (lines_batch_ != nullptr) {
      manager.submit(lines_ps_);
    }
    if (points_batch_ != nullptr) {
      manager.submit(points_ps_);
    }
  }
};

}  // namespace blender::draw::overlay
