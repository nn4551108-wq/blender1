/* SPDX-FileCopyrightText: 2017-2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "draw_debug_draw.bsl.hh"
#include "draw_model.bsl.hh"
#include "draw_view.bsl.hh"
#include "gpu_shader_fullscreen.bsl.hh"
#include "gpu_shader_math_vector_compare.bsl.hh"
#include "gpu_shader_math_vector_reduce.bsl.hh"
#include "gpu_shader_utildefines.bsl.hh"
#include "overlay_common.bsl.hh"

namespace overlay::edit_mesh {

struct EditVertData {
  uint face_uv_flag;
  uint vert_edge_flag;
  float vertex_crease;
  float edge_crease;
  float bevel_weight;
};

struct Resources {
  [[resource_table]] Uniform uni;
  [[resource_table]] Clipping clip;
  [[resource_table]] draw::View views;
  [[resource_table]] draw::Model models;
  [[resource_table]] draw::Resource resources;

  [[sampler(0)]] sampler2DDepth depth_tx;

  /* Per view factor. */
  [[push_constant]] float ndc_offset_factor;

  /* Per pass factor. */
  [[push_constant]] float ndc_offset;
  [[push_constant]] bool wire_shading;
  [[push_constant]] bool select_face;
  [[push_constant]] bool select_edge;
  [[push_constant]] float alpha;
  [[push_constant]] float retopology_offset;
  [[push_constant]] int4 data_mask;

  float4 edge_color_outer(EditVertData edit) const
  {
    const UniformData &theme = uni.uniform_buf;
    float4 color = float4(0.0f);
    color = flag_test(edit.vert_edge_flag, EDGE_FREESTYLE) ? theme.colors.edge_freestyle : color;
    color = flag_test(edit.vert_edge_flag, EDGE_SHARP) ? theme.colors.edge_sharp : color;
    color = (edit.edge_crease > 0.0f) ? float4(theme.colors.edge_crease.rgb, edit.edge_crease) :
                                        color;
    color = (edit.bevel_weight > 0.0f) ? float4(theme.colors.edge_bweight.rgb, edit.bevel_weight) :
                                         color;
    color = flag_test(edit.vert_edge_flag, EDGE_SEAM) ? theme.colors.edge_seam : color;
    return color;
  }

  float4 edge_color_inner(EditVertData edit) const
  {
    const UniformData &theme = uni.uniform_buf;
    float4 color = theme.colors.wire_edit;
    float4 selected_edge_col = (select_edge) ? theme.colors.edge_mode_select :
                                               theme.colors.edge_select;
    color = flag_test(edit.vert_edge_flag, EDGE_SELECTED) ? selected_edge_col : color;
    color = flag_test(edit.vert_edge_flag, EDGE_ACTIVE) ? theme.colors.edit_mesh_active : color;
    color.a = 1.0f;
    return color;
  }

  float4 edge_vertex_color(EditVertData edit) const
  {
    const UniformData &theme = uni.uniform_buf;
    /* Edge color in vertex selection mode. */
    float4 selected_edge_col = (select_edge) ? theme.colors.edge_mode_select :
                                               theme.colors.edge_select;
    bool edge_selected = flag_test(edit.vert_edge_flag, (VERT_ACTIVE | VERT_SELECTED));
    float4 color = (edge_selected) ? selected_edge_col : theme.colors.wire_edit;
    color.a = 1.0f;
    return color;
  }

  float4 vertex_color(EditVertData edit) const
  {
    const UniformData &theme = uni.uniform_buf;
    if (flag_test(edit.vert_edge_flag, VERT_ACTIVE)) {
      return float4(theme.colors.edit_mesh_active.xyz, 1.0f);
    }
    if (flag_test(edit.vert_edge_flag, VERT_SELECTED)) {
      return theme.colors.vert_select;
    }
    /* Full crease color if not selected nor active. */
    if (edit.vertex_crease > 0.0f) {
      return mix(theme.colors.vert, theme.colors.edge_crease, edit.vertex_crease);
    }
    return theme.colors.vert;
  }

  float4 face_color(EditVertData edit) const
  {
    const UniformData &theme = uni.uniform_buf;
    bool face_freestyle = flag_test(edit.face_uv_flag, FACE_FREESTYLE);
    bool face_selected = flag_test(edit.face_uv_flag, FACE_SELECTED);
    bool face_active = flag_test(edit.face_uv_flag, FACE_ACTIVE);
    bool face_retopo = (retopology_offset > 0.0f);
    float4 selected_face_col = (select_face) ? theme.colors.face_mode_select :
                                               theme.colors.face_select;
    float4 color = theme.colors.face;
    color = face_retopo ? theme.colors.face_retopology : color;
    color = face_freestyle ? theme.colors.face_freestyle : color;
    color = face_selected ? selected_face_col : color;
    if (select_face && face_active) {
      color = mix(selected_face_col, theme.colors.edit_mesh_active, 0.5f);
      color.a = selected_face_col.a;
    }
    if (wire_shading) {
      /* Lower face selection opacity for better wireframe visibility. */
      color.a = (face_selected) ? color.a * 0.6f : color.a;
    }
    else {
      /* Don't always fill 'theme.colors.face'. */
      color.a = (select_face || face_selected || face_active || face_freestyle || face_retopo) ?
                    color.a :
                    0.0f;
    }
    return color;
  }

  float4 facedot_color(float facedot_flag) const
  {
    const UniformData &theme = uni.uniform_buf;
    if (facedot_flag < 0.0f) {
      return float4(theme.colors.edit_mesh_active.xyz, 1.0f);
    }
    if (facedot_flag > 0.0f) {
      return theme.colors.facedot;
    }
    return theme.colors.vert;
  }

  bool test_occlusion_edge(float3 ndc_P,
                           float2 subpixel_co,
                           bool horizontal_edge,
                           bool &concave_) const
  {
    const float sub = horizontal_edge ? subpixel_co.y : subpixel_co.x;
    const float2 bilinear = float2(sub, 1.0f - sub);
    const float2 half_pixel_ofs = float2(1.0f) * uni.uniform_buf.size_viewport_inv *
                                  float2(!horizontal_edge, horizontal_edge);

    /* Bias to fight quantization error caused by depth buffer precision. */
    const float4 samp0 = textureGather(depth_tx, ndc_P.xy + half_pixel_ofs);
    const float4 samp1 = textureGather(depth_tx, ndc_P.xy - half_pixel_ofs);

    const float4 depths0 = mix(samp0, float4(1e10f), equal(samp0, float4(1.0f)));
    const float4 depths1 = mix(samp1, float4(1e10f), equal(samp1, float4(1.0f)));

    /* Lines of pixels from bottom-to-top or left-to-right order. */
    const float4 edge0 = horizontal_edge ? float4(depths1.w, depths1.x, depths0.w, depths0.x) :
                                           float4(depths1.x, depths1.y, depths0.x, depths0.y);
    const float4 edge1 = horizontal_edge ? float4(depths1.z, depths1.y, depths0.z, depths0.y) :
                                           float4(depths1.w, depths1.z, depths0.w, depths0.z);
    /* All four nearest neighbors or the sample. */
    const float4 neighbors = float4(edge0.yz, edge1.yz);
    /* Gradient towards the center. */
    const float2 grad0 = edge0.yz - edge0.xw;
    const float2 grad1 = edge1.yz - edge1.xw;
    /* Extrapolated depth from neighbor gradients at subpixel location.
     * One result for each side. */
    const float2 extra0 = edge0.yz + grad0 * bilinear;
    const float2 extra1 = edge1.yz + grad1 * bilinear;
    /* Interpolated depth at edge location. */
    const float2 interp = float2(edge0.y, edge1.y) * bilinear.y +
                          float2(edge0.z, edge1.z) * bilinear.x;

    const float quad_max = reduce_max(neighbors);

    float ref_depth = quad_max;

    /* Consider the edge connection concave if the linearly interpolated depth is above the
     * extrapolated depth */
    const bool concave0 = all(lessThan(interp.xx, extra0));
    const bool concave1 = all(lessThan(interp.yy, extra1));
    if (concave0) {
      ref_depth = reduce_min(extra0);
    }
    if (concave1) {
      ref_depth = reduce_min(extra1);
    }
    concave_ = grad0.x + grad0.y > 0.0000001f;

    const float max_grad = reduce_max(float4(grad0, grad1));

    constexpr float bias = 4.2e-7f;
    const bool occluded = ndc_P.z > ref_depth + bias;

    return occluded;
  }

  bool test_occlusion(float3 ndc_P) const
  {
    float2 half_pixel_size = float2(0.49f) * uni.uniform_buf.size_viewport_inv;
    float4 depths0 = textureGather(depth_tx, ndc_P.xy + half_pixel_size);
    float4 depths1 = textureGather(depth_tx, ndc_P.xy - half_pixel_size);
    float depth_center = depths0.w;
    /* Clockwise order: Top, right, bottom, left. */
    float4 depth_neighbors = float4(depths0.x, depths0.z, depths1.z, depths1.x);
    return ndc_P.z > max(depth_center, reduce_max(depth_neighbors));
  }

  bool test_occlusion(float4 hs_P) const
  {
    float3 ndc = (hs_P.xyz / hs_P.w) * 0.5f + 0.5f;
    return test_occlusion(ndc);
  }

  bool test_fragment_occlusion(float4 frag_co) const
  {
    return frag_co.z > texelFetch(depth_tx, int2(frag_co.xy), 0).r;
  }

  float4 facing_coloring(float4 color, float3 vN, float3 vV) const
  {
    const UniformData &theme = uni.uniform_buf;
    /* Facing based color blend */
    vN = normalize(vN + 1e-4f);
    float facing = 1.0f - abs(dot(vN, vV)) * 0.2f;

    /* Do interpolation in a non-linear space to have a better visual result. */
    color.rgb = mix(color.rgb,
                    non_linear_blend_color(theme.colors.edit_mesh_middle.rgb, color.rgb, facing),
                    theme.fresnel_mix_edit);

    return color;
  }

  EditVertData unpack_vert_data(uint4 in_data) const
  {
    uint4 m_data = in_data & uint4(data_mask);
    return {
        .face_uv_flag = m_data.x,
        .vert_edge_flag = m_data.y,
        .vertex_crease = float(m_data.z >> 4) / 15.0f,
        .edge_crease = float(m_data.z & 0xFu) / 15.0f,
        .bevel_weight = float(m_data.w) / 255.0f,
    };
  }
};

/* -------------------------------------------------------------------- */
/** \name Vertices
 * \{ */

namespace vertex {

struct VertIn {
  [[attribute(0)]] float3 pos;
  [[attribute(1)]] uint4 data;
  [[attribute(2)]] float3 vnor;
};

struct VertOut {
  [[flat]] float4 color;
  [[flat]] float vertex_crease;
};

[[vertex]]
void vert_main([[resource_table]] const Resources &srt,
               [[instance_index]] const int inst_index,
               [[in]] const VertIn &v_in,
               [[out]] VertOut &v_out,
               [[point_size]] float &out_point_size,
               [[clip_distance, condition(use_clipping)]] float (&clip_distances)[6],
               [[position]] float4 &out_pos)
{
  const UniformData &theme = srt.uni.uniform_buf;

  uint id = srt.resources.get(inst_index).resource_id<1>();
  ObjectMatrices model = srt.models.get(id);
  ViewMatrices view = srt.views.get(0);
  EditVertData edit = srt.unpack_vert_data(v_in.data);

  float3 N = model.normal_object_to_world(v_in.vnor);
  float3 P = model.point_object_to_world(v_in.pos);
  float3 vN = view.normal_world_to_view(N);
  float3 vP = view.point_world_to_view(P);
  out_pos = view.point_view_to_homogenous(vP);
  /* Offset Z position for retopology overlay. */
  out_pos.z += get_homogenous_z_offset(view.winmat, vP.z, out_pos.w, srt.retopology_offset);
  /* Make selected and active vertex always on top. */
  if (flag_test(edit.vert_edge_flag, VERT_SELECTED)) {
    out_pos.z -= 5e-7f * abs(out_pos.w);
  }
  if (flag_test(edit.vert_edge_flag, VERT_ACTIVE)) {
    out_pos.z -= 5e-7f * abs(out_pos.w);
  }
  /* NDC offset to avoid Z fighting. */
  out_pos.z -= srt.ndc_offset_factor * srt.ndc_offset;

  v_out.vertex_crease = edit.vertex_crease;
  v_out.color = srt.vertex_color(edit);
  /* Occluded geometry fading. */
  v_out.color.a *= srt.test_occlusion(out_pos) ? srt.alpha : 1.0f;
  /* Viewing angle dependent (aka "Fresnel") coloring. */
  v_out.color = srt.facing_coloring(v_out.color, vN, view.view_incident_vector(vP));

  /* Make point bigger when crease is visible. */
  out_point_size = theme.sizes.vert * ((edit.vertex_crease > 0.0f) ? 3.0f : 2.0f);

  if (srt.clip.constants.use_clipping) [[static_branch]] {
    srt.clip.set_clipping_distances(P,
                                    clip_distances[0],
                                    clip_distances[1],
                                    clip_distances[2],
                                    clip_distances[3],
                                    clip_distances[4],
                                    clip_distances[5]);
  }
}

[[fragment]]
void frag_main([[resource_table]] const Resources &srt,
               [[in]] const VertOut &v_out,
               [[out]] FragOut &frag_out,
               [[point_coord]] const float2 point_co)
{
  const UniformData &theme = srt.uni.uniform_buf;

  float2 centered = point_co - float2(0.5f);
  float dist_squared = dot(centered, centered);
  constexpr float rad_squared = 0.25f;
  /* Round point with jagged edges. */
  if (dist_squared > rad_squared || v_out.color.a == 0.0f) {
    gpu_discard_fragment();
    return;
  }

  frag_out.color = v_out.color;
  float midStroke = 0.5f * rad_squared;
  if (v_out.vertex_crease > 0.0f && dist_squared > midStroke) {
    frag_out.color.rgb = mix(
        frag_out.color.rgb, theme.colors.edge_crease.rgb, v_out.vertex_crease);
  }

  frag_out.line_output = float4(0.0f);
}

}  // namespace vertex

PipelineGraphic vert(vertex::vert_main,
                     vertex::frag_main,
                     ClippingConstant{.use_clipping = false});
PipelineGraphic vert_clipped(vertex::vert_main,
                             vertex::frag_main,
                             ClippingConstant{.use_clipping = true});

/** \} */

/* -------------------------------------------------------------------- */
/** \name Edges
 * \{ */

namespace edges {

struct EditEdge {
  [[push_constant]] const bool use_vertex_selection;
};

struct VertIn {
  [[attribute(0)]] float3 pos;
  [[attribute(1)]] float3 vnor;
  [[attribute(2)]] uint4 data;
};

struct VertOut {
  /* TODO(fclem): Reduce size of varying. */
  [[smooth]] float4 color_vertex;
  [[flat]] float4 color_inner;
  [[flat]] float4 color_outer;
  [[flat]] bool use_edge_color;
  /* Edge AA data. */
  [[flat]] float2 edge_start;
  [[no_perspective]] float2 edge_pos;
};

[[vertex]]
void vert_main([[resource_table]] const Resources &srt,
               [[resource_table]] const EditEdge &edges,
               [[instance_index]] const int inst_index,
               [[vertex_id]] const int vert_id,
               [[in]] const VertIn &v_in,
               [[out]] VertOut &v_out,
               [[clip_distance, condition(use_clipping)]] float (&clip_distances)[6],
               [[position]] float4 &out_pos)
{
  uint id = srt.resources.get(inst_index).resource_id<1>();
  ObjectMatrices model = srt.models.get(id);
  ViewMatrices view = srt.views.get(0);
  EditVertData edit = srt.unpack_vert_data(v_in.data);

  float3 ws_P = model.point_object_to_world(v_in.pos);
  float3 vs_P = view.point_world_to_view(ws_P);
  out_pos = view.point_view_to_homogenous(vs_P);
  /* Offset Z position for retopology overlay. */
  out_pos.z += get_homogenous_z_offset(view.winmat, vs_P.z, out_pos.w, srt.retopology_offset);
  out_pos.z -= srt.ndc_offset_factor * srt.ndc_offset;

  v_out.color_vertex = srt.edge_vertex_color(edit);
  v_out.color_inner = srt.edge_color_inner(edit);
  v_out.color_outer = srt.edge_color_outer(edit);
  /* Quirk of the subdivision algorithm. Subdivided segment points are not tagged with
   * VERT_SELECTED even if both end vertices are selected. */
  v_out.use_edge_color = edges.use_vertex_selection ?
                             flag_test(edit.vert_edge_flag, EDGE_SELECTED) :
                             true;

  v_out.edge_start = v_out.edge_pos = srt.uni.proj(out_pos);

  if (srt.clip.constants.use_clipping) [[static_branch]] {
    srt.clip.set_clipping_distances(ws_P,
                                    clip_distances[0],
                                    clip_distances[1],
                                    clip_distances[2],
                                    clip_distances[3],
                                    clip_distances[4],
                                    clip_distances[5]);
  }
}

struct FragOut {
  [[frag_color(0)]] float4 color_inner;
  [[frag_color(1)]] float4 line_output;
  [[frag_color(2)]] float4 color_outer;
};

[[fragment]]
void frag_main([[resource_table]] const Resources &srt,
               [[in]] const VertOut &v_out,
               [[out]] FragOut &frag_out,
               [[frag_coord]] const float4 frag_co)
{
  frag_out.color_inner = (v_out.use_edge_color) ? v_out.color_inner : v_out.color_vertex;
  frag_out.color_outer = v_out.color_outer;
  frag_out.line_output = pack_line_data(frag_co.xy, v_out.edge_start, v_out.edge_pos);

  float2 dir = abs(v_out.edge_pos - v_out.edge_start);
  bool horizontal_edge = dir.x > dir.y;

  float3 ndc_P = float3(v_out.edge_pos / srt.uni.uniform_buf.size_viewport, frag_co.z);
  bool concave;
  if (srt.test_occlusion_edge(ndc_P, fract(v_out.edge_pos), horizontal_edge, concave)) {
    frag_out.color_inner *= srt.alpha;
    frag_out.color_outer *= srt.alpha;

    if (srt.alpha == 0.0f) {
      frag_out.line_output = float4(0.0f);
      gpu_discard_fragment();
    }
  }
#if 0
  frag_out.color_inner.r = concave;
  frag_out.color_inner.g = !concave;
  frag_out.color_inner.b = 0.0f;
#endif
}

}  // namespace edges

PipelineGraphic edge(edges::vert_main, edges::frag_main, ClippingConstant{.use_clipping = false});
PipelineGraphic edge_clipped(edges::vert_main,
                             edges::frag_main,
                             ClippingConstant{.use_clipping = true});

/** \} */

/* -------------------------------------------------------------------- */
/** \name Face
 * \{ */

namespace faces {

struct VertIn {
  [[attribute(0)]] float3 pos;
  [[attribute(1)]] uint4 data;
};

struct VertOut {
  [[flat]] float4 color;
};

[[vertex]]
void vert_main([[resource_table]] const Resources &srt,
               [[instance_index]] const int inst_index,
               [[in]] const VertIn &v_in,
               [[out]] VertOut &v_out,
               [[clip_distance, condition(use_clipping)]] float (&clip_distances)[6],
               [[position]] float4 &out_pos)
{
  uint id = srt.resources.get(inst_index).resource_id<1>();
  ObjectMatrices model = srt.models.get(id);
  ViewMatrices view = srt.views.get(0);
  EditVertData edit = srt.unpack_vert_data(v_in.data);

  float3 P = model.point_object_to_world(v_in.pos);
  float3 vP = view.point_world_to_view(P);
  out_pos = view.point_view_to_homogenous(vP);
  /* Offset Z position for retopology overlay. */
  out_pos.z += get_homogenous_z_offset(view.winmat, vP.z, out_pos.w, srt.retopology_offset);
#ifdef GPU_METAL
  /* Apply depth bias to overlay in order to prevent z-fighting on Apple Silicon GPUs. */
  out_pos.z -= 5e-5f;
#endif
  /* NDC offset to avoid Z fighting. */
  out_pos.z -= srt.ndc_offset_factor * srt.ndc_offset;

  v_out.color = srt.face_color(edit);
  v_out.color.a *= srt.alpha;

  if (srt.clip.constants.use_clipping) [[static_branch]] {
    srt.clip.set_clipping_distances(P,
                                    clip_distances[0],
                                    clip_distances[1],
                                    clip_distances[2],
                                    clip_distances[3],
                                    clip_distances[4],
                                    clip_distances[5]);
  }
}

[[fragment]]
void frag_main([[in]] const VertOut &v_out, [[out]] FragOut &frag_out)
{
  frag_out.color = v_out.color;
  frag_out.line_output = float4(0.0f);
}

}  // namespace faces

PipelineGraphic face(faces::vert_main, faces::frag_main, ClippingConstant{.use_clipping = false});
PipelineGraphic face_clipped(faces::vert_main,
                             faces::frag_main,
                             ClippingConstant{.use_clipping = true});

/** \} */

/* -------------------------------------------------------------------- */
/** \name Face Dot
 * \{ */

namespace face_dot {

struct VertIn {
  [[attribute(0)]] float3 pos;
  [[attribute(1)]] uint4 data;
  [[attribute(2)]] float4 norAndFlag;
};

struct VertOut {
  [[flat]] float4 color;
};

[[vertex]]
void vert_main([[resource_table]] const Resources &srt,
               [[instance_index]] const int inst_index,
               [[in]] const VertIn &v_in,
               [[out]] VertOut &v_out,
               [[point_size]] float &out_point_size,
               [[clip_distance, condition(use_clipping)]] float (&clip_distances)[6],
               [[position]] float4 &out_pos)
{
  const UniformData &theme = srt.uni.uniform_buf;

  uint id = srt.resources.get(inst_index).resource_id<1>();
  ObjectMatrices model = srt.models.get(id);
  ViewMatrices view = srt.views.get(0);

  float3 P = model.point_object_to_world(v_in.pos);
  float3 vP = view.point_world_to_view(P);
  out_pos = view.point_view_to_homogenous(vP);
  /* Offset Z position for retopology overlay. */
  out_pos.z += get_homogenous_z_offset(view.winmat, vP.z, out_pos.w, srt.retopology_offset);
  /* Bias Face-dot Z position in clip-space. */
  out_pos.z -= (view.winmat[3][3] == 0.0f) ? 0.00035f : 1e-6f;
  /* NDC offset to avoid Z fighting. */
  out_pos.z -= srt.ndc_offset_factor * srt.ndc_offset;

  v_out.color = srt.facedot_color(v_in.norAndFlag.w);
  /* Occluded geometry fading. */
  v_out.color.a *= srt.test_occlusion(out_pos) ? srt.alpha : 1.0f;
  /* Viewing angle dependent (aka "Fresnel") coloring. */
  float3 vN = view.normal_world_to_view(model.normal_object_to_world(v_in.norAndFlag.xyz));
  v_out.color = srt.facing_coloring(v_out.color, vN, view.view_incident_vector(vP));

  out_point_size = theme.sizes.face_dot;

  if (srt.clip.constants.use_clipping) [[static_branch]] {
    srt.clip.set_clipping_distances(P,
                                    clip_distances[0],
                                    clip_distances[1],
                                    clip_distances[2],
                                    clip_distances[3],
                                    clip_distances[4],
                                    clip_distances[5]);
  }
}

[[fragment]]
void frag_main([[in]] const VertOut &v_out,
               [[out]] FragOut &frag_out,
               [[point_coord]] const float2 point_co)
{
  float2 centered = point_co - float2(0.5f);
  float dist_squared = dot(centered, centered);
  constexpr float rad_squared = 0.25f;

  /* Round point with jagged edges. */
  if (dist_squared > rad_squared) {
    gpu_discard_fragment();
    return;
  }

  frag_out.color = v_out.color;
  frag_out.line_output = float4(0.0f);
}

}  // namespace face_dot

PipelineGraphic facedot(face_dot::vert_main,
                        face_dot::frag_main,
                        ClippingConstant{.use_clipping = false});
PipelineGraphic facedot_clipped(face_dot::vert_main,
                                face_dot::frag_main,
                                ClippingConstant{.use_clipping = true});

/** \} */

/* -------------------------------------------------------------------- */
/** \name Resolve
 * \{ */

[[vertex]]
void resolve_vert([[vertex_id]] const int vert_id, [[position]] float4 &out_pos)
{
  fullscreen_vertex(vert_id, out_pos);
}

struct Resolve {
  [[sampler(0)]] sampler2DDepth depth_tx;
  [[sampler(1)]] sampler2D color_inner_tx;
  [[sampler(2)]] sampler2D color_outer_tx;
  [[sampler(3)]] sampler2D line_tx;

  struct Sample {
    float depth;
    float4 color_inner;
    float4 color_outer;
    float4 line;
  };

  Sample fetch_sample(int2 texel) const
  {
    if (in_texture_range(texel, depth_tx)) {
      return {
          .depth = texelFetch(depth_tx, texel, 0).x,
          .color_inner = texelFetch(color_inner_tx, texel, 0),
          .color_outer = texelFetch(color_outer_tx, texel, 0),
          .line = texelFetch(line_tx, texel, 0),
      };
    }
    return {};
  }
};

/* Return b over center. */
Resolve::Sample gather_line_sample(Resolve::Sample center,
                                   Resolve::Sample samp,
                                   bool horizontal_ofs)
{
  if (samp.color_outer.a == 0.0f || is_zero(samp.line.xy)) {
    return center;
  }

  float2 samp_perp;
  float samp_dist_unused;
  unpack_line_data(samp.line.xy, samp_perp, samp_dist_unused);
  bool samp_dir_is_vertical = abs(samp_perp.x) > abs(samp_perp.y);

  if (horizontal_ofs != samp_dir_is_vertical) {
    return center;
  }
  /* Return the closest one. */
  if (samp.depth < center.depth) {
    /* Set color to the outer color. */
    samp.color_inner = samp.color_outer;
    return samp;
  }
  return center;
}

[[fragment]]
void resolve_frag([[resource_table]] const Resolve &srt,
                  [[in]] const VertOut &v_out,
                  [[out]] overlay::FragOut &frag_out,
                  [[frag_coord]] const float4 frag_co,
                  [[frag_depth(any)]] float &out_depth)
{
  int2 texel = int2(frag_co.xy);

  Resolve::Sample samp = srt.fetch_sample(texel);

  /* Expand neighbor edges. */
  const int line_width = 2;
  Resolve::Sample samp_px = srt.fetch_sample(texel + int2(line_width, 0));
  Resolve::Sample samp_nx = srt.fetch_sample(texel + int2(-line_width, 0));
  Resolve::Sample samp_py = srt.fetch_sample(texel + int2(0, line_width));
  Resolve::Sample samp_ny = srt.fetch_sample(texel + int2(0, -line_width));

  /* Take the closest sample. */
  samp = gather_line_sample(samp, samp_px, true);
  samp = gather_line_sample(samp, samp_nx, true);
  samp = gather_line_sample(samp, samp_py, false);
  samp = gather_line_sample(samp, samp_ny, false);

  frag_out.color = samp.color_inner;
  frag_out.line_output = samp.line;
  out_depth = samp.depth;

  if (samp.depth == 1.0f && frag_out.color.a == 0.0f) {
    gpu_discard_fragment();
  }
}

PipelineGraphic resolve(resolve_vert, resolve_frag);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Depth Pass
 * \{ */

namespace depth_pass {

struct Resources {
  [[resource_table]] Uniform uni;
  [[resource_table]] Clipping clip;
  [[resource_table]] draw::View views;
  [[resource_table]] draw::Model models;
  [[resource_table]] draw::Resource resources;

  [[push_constant]] float retopology_offset;
};

struct VertIn {
  [[attribute(0)]] float3 pos;
};

[[vertex]]
void vert_main([[resource_table]] const Resources &srt,
               [[instance_index]] const int inst_index,
               [[in]] const VertIn &v_in,
               [[clip_distance, condition(use_clipping)]] float (&clip_distances)[6],
               [[position]] float4 &out_pos)
{
  uint id = srt.resources.get(inst_index).resource_id<1>();
  ObjectMatrices model = srt.models.get(id);
  ViewMatrices view = srt.views.get(0);

  float3 P = model.point_object_to_world(v_in.pos);
  float3 vP = view.point_world_to_view(P);
  out_pos = view.point_view_to_homogenous(vP);
  /* Offset Z position for retopology overlay. */
  out_pos.z += get_homogenous_z_offset(view.winmat, vP.z, out_pos.w, srt.retopology_offset);

  if (srt.clip.constants.use_clipping) [[static_branch]] {
    srt.clip.set_clipping_distances(P,
                                    clip_distances[0],
                                    clip_distances[1],
                                    clip_distances[2],
                                    clip_distances[3],
                                    clip_distances[4],
                                    clip_distances[5]);
  }
}

[[fragment]]
void frag_main()
{
  /* NOOP. */
}

}  // namespace depth_pass

PipelineGraphic depth(depth_pass::vert_main,
                      depth_pass::frag_main,
                      ClippingConstant{.use_clipping = false});
PipelineGraphic depth_clipped(depth_pass::vert_main,
                              depth_pass::frag_main,
                              ClippingConstant{.use_clipping = true});

/** \} */

/* -------------------------------------------------------------------- */
/** \name Mesh Analysis
 * \{ */

namespace mesh_analysis {

struct VertIn {
  [[attribute(0)]] float3 pos;
  [[attribute(1)]] float weight;
};

struct VertOut {
  [[smooth]] float4 final_color;
};

struct Resources {
  [[resource_table]] Uniform uni;
  [[resource_table]] Clipping clip;
  [[resource_table]] draw::View views;
  [[resource_table]] draw::Model models;
  [[resource_table]] draw::Resource resources;

  [[sampler(0)]] sampler1D weight_tx;

  float3 weight_to_rgb(float weight) const
  {
    if (weight < 0.0f) {
      /* Minimum color, gray */
      return float3(0.25f, 0.25f, 0.25f);
    }
    if (weight > 1.0f) {
      /* Error color. */
      return float3(1.0f, 0.0f, 1.0f);
    }
    return texture(weight_tx, weight).rgb;
  }
};

[[vertex]] void vert_main([[resource_table]] const Resources &srt,
                          [[instance_index]] const int inst_index,
                          [[in]] const VertIn &v_in,
                          [[clip_distance, condition(use_clipping)]] float (&clip_distances)[6],
                          [[out]] VertOut &v_out,
                          [[position]] float4 &out_pos)
{
  uint id = srt.resources.get(inst_index).resource_id<1>();
  ObjectMatrices model = srt.models.get(id);
  ViewMatrices view = srt.views.get(0);

  float3 P = model.point_object_to_world(v_in.pos);
  out_pos = view.point_world_to_homogenous(P);
  v_out.final_color = float4(srt.weight_to_rgb(v_in.weight), 1.0f);

  if (srt.clip.constants.use_clipping) [[static_branch]] {
    srt.clip.set_clipping_distances(P,
                                    clip_distances[0],
                                    clip_distances[1],
                                    clip_distances[2],
                                    clip_distances[3],
                                    clip_distances[4],
                                    clip_distances[5]);
  }
}

[[fragment]] void frag_main([[in]] const VertOut &v_out, [[out]] FragOut &frag_out)
{
  frag_out.color = v_out.final_color;
  frag_out.line_output = float4(0.0f);
}

}  // namespace mesh_analysis

/** \} */

PipelineGraphic analysis(mesh_analysis::vert_main,
                         mesh_analysis::frag_main,
                         ClippingConstant{.use_clipping = false});
PipelineGraphic analysis_clipped(mesh_analysis::vert_main,
                                 mesh_analysis::frag_main,
                                 ClippingConstant{.use_clipping = true});

}  // namespace overlay::edit_mesh
