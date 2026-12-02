/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 */

#include <cmath>
#include <cstdlib>

#include "DNA_material_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "DNA_brush_types.h"
#include "DNA_scene_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_color_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_rect.hh"
#include "BLI_string_utf8.hh"
#include "BLI_utildefines.hh"

#include "BLT_translation.hh"

#include "BKE_brush.hh"
#include "BKE_bvh.hh"
#include "BKE_bvhutils.hh"
#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_global.hh"
#include "BKE_image.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_material.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_sample.hh"
#include "BKE_object.hh"
#include "BKE_paint.hh"
#include "BKE_paint_types.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph_query.hh"
#include "ED_gizmo_utils.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_prototypes.hh"

#include "IMB_imbuf_types.hh"
#include "IMB_interp.hh"

#include "ED_grease_pencil.hh"
#include "ED_image.hh"
#include "ED_screen.hh"
#include "ED_view3d.hh"

#include "ED_mesh.hh" /* for face mask functions */
#include "GPU_immediate.hh"
#include "GPU_immediate_util.hh"
#include "GPU_state.hh"
#include "GPU_vertex_format.hh"

#include "UI_interface_types.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "IMB_colormanagement.hh"
#include "IMB_imbuf.hh"
#include "IMB_partial_update.hh"

#include "paint_intern.hh"

#include "mesh/sculpt_color.hh"
#include "mesh/sculpt_intern.hh"

/* -------------------------------------------------------------------- */
/** \name Sample Color Operator
 * \{ */

namespace blender::ed::sculpt_paint {

/* compute uv coordinates of mouse in face */
static float2 imapaint_calc_uv(const Mesh *mesh_eval,
                               Scene &scene,
                               Object *ob_eval,
                               const int tri_index,
                               const float3 &bary_coord)
{
  const ePaintCanvasSource mode = ePaintCanvasSource(scene.toolsettings->imapaint.mode);

  const Span<int3> tris = mesh_eval->corner_tris();
  const Span<int> tri_faces = mesh_eval->corner_tri_faces();

  const bke::AttributeAccessor attributes = mesh_eval->attributes();
  const VArray<int> material_indices = *attributes.lookup_or_default<int>(
      "material_index", bke::AttrDomain::Face, 0);

  /* face means poly here, not triangle, indeed */
  const int face_i = tri_faces[tri_index];

  VArraySpan<float2> uv_map;

  if (mode == PAINT_CANVAS_SOURCE_MATERIAL) {
    const Material *ma = BKE_object_material_get(ob_eval, material_indices[face_i] + 1);
    const TexPaintSlot *slot = &ma->texpaintslot[ma->paint_active_slot];
    if (slot && slot->uvname) {
      uv_map = *attributes.lookup<float2>(slot->uvname, bke::AttrDomain::Corner);
    }
  }

  if (uv_map.is_empty()) {
    uv_map = *attributes.lookup<float2>(mesh_eval->active_uv_map_name(), bke::AttrDomain::Corner);
  }

  return bke::mesh_surface_sample::sample_corner_attribute_with_bary_coords(
      bary_coord, tris[tri_index], uv_map);
}

static float2 imapaint_calc_uv(const Mesh *mesh_eval,
                               const Span<float2> uv_map,
                               const int tri_index,
                               const float3 &bary_coord)
{
  const Span<int3> tris = mesh_eval->corner_tris();
  return bke::mesh_surface_sample::sample_corner_attribute_with_bary_coords(
      bary_coord, tris[tri_index], uv_map);
}

/* returns 0 if not found, otherwise 1 */
static bool imapaint_pick_face(ViewContext *vc,
                               const float mval[2],
                               int *r_tri_index,
                               int *r_face_index,
                               float3 *r_bary_coord,
                               const Mesh &mesh)
{
  if (mesh.faces_num == 0) {
    return false;
  }

  float3 start_world;
  float3 end_world;
  ED_view3d_win_to_segment_clipped(
      vc->depsgraph, vc->region, vc->v3d, float2(mval[0], mval[1]), start_world, end_world, true);

  const float4x4 &world_to_object = vc->obact->world_to_object();
  const float3 start_object = math::transform_point(world_to_object, start_world);
  const float3 end_object = math::transform_point(world_to_object, end_world);

  const bke::bvh::Tree &mesh_bvh = mesh.bvh_tris();
  const bke::bvh::Ray ray(start_object, math::normalize(end_object - start_object));
  const std::optional<bke::bvh::RayHit> ray_hit = mesh_bvh.ray_intersect(ray);
  if (!ray_hit) {
    return false;
  }

  *r_bary_coord = bke::mesh_surface_sample::compute_bary_coord_in_triangle(
      mesh.vert_positions(),
      mesh.corner_verts(),
      mesh.corner_tris()[ray_hit->index],
      ray_hit->position(ray));

  *r_tri_index = ray_hit->index;
  *r_face_index = mesh.corner_tri_faces()[ray_hit->index];
  return true;
}

static void refresh_all_material_slots(const Depsgraph &depsgraph, Scene &scene, Object &object)
{
  Object *ob_eval = DEG_get_evaluated(&depsgraph, &object);

  for (const int i : IndexRange(BKE_object_material_count_eval(ob_eval))) {
    Material *ma = BKE_object_material_get(ob_eval, i + 1);
    BKE_texpaint_slot_refresh_cache(&scene, ma, &object);
  }
}

static std::optional<float3> sample_texture_paint_color(
    const Depsgraph &depsgraph, Scene &scene, ViewContext &vc, Object *object, const float2 mval)
{
  if (!object) {
    return std::nullopt;
  }

  Object *ob_eval = DEG_get_evaluated(&depsgraph, object);

  const Mesh *mesh_eval = BKE_object_get_evaluated_mesh(ob_eval);
  const bke::AttributeAccessor attributes = mesh_eval->attributes();
  const VArray<int> material_indices = *attributes.lookup_or_default<int>(
      "material_index", bke::AttrDomain::Face, 0);

  if (mesh_eval->uv_map_names().is_empty()) {
    return std::nullopt;
  }

  int tri_index;
  float3 bary_coord;
  int face_index;
  const VArray<bool> hide_poly = *mesh_eval->attributes().lookup_or_default<bool>(
      ".hide_poly", bke::AttrDomain::Face, false);
  const bool is_hit = imapaint_pick_face(
                          &vc, mval, &tri_index, &face_index, &bary_coord, *mesh_eval) &&
                      !hide_poly[face_index];

  if (!is_hit) {
    return std::nullopt;
  }

  ImagePaintSettings *imapaint = &scene.toolsettings->imapaint;
  bool use_material = imapaint->mode == IMAGEPAINT_MODE_MATERIAL;
  Image *image = nullptr;
  int interp = SHD_INTERP_LINEAR;
  if (use_material) {
    /* Image and texture interpolation from material. */
    Material *ma = BKE_object_material_get(ob_eval, material_indices[face_index] + 1);

    if (ma && ma->texpaintslot) {
      image = ma->texpaintslot[ma->paint_active_slot].ima;
      interp = ma->texpaintslot[ma->paint_active_slot].interp;
    }
  }
  else {
    /* Image and texture interpolation from tool settings. */
    image = imapaint->canvas;
    interp = imapaint->interp;
  }

  if (!image) {
    return std::nullopt;
  }

  /* XXX get appropriate ImageUser instead */
  ImageUser iuser;
  BKE_imageuser_default(&iuser);
  iuser.framenr = image->lastframe;

  float2 uv = imapaint_calc_uv(mesh_eval, scene, ob_eval, tri_index, bary_coord);
  if (image->source == IMA_SRC_TILED) {
    float new_uv[2];
    iuser.tile = BKE_image_get_tile_from_pos(image, uv, new_uv, nullptr);
    uv[0] = new_uv[0];
    uv[1] = new_uv[1];
  }

  ImBuf *ibuf = BKE_image_acquire_ibuf(image, &iuser, nullptr);
  BLI_SCOPED_DEFER([&]() { BKE_image_release_ibuf(image, ibuf, nullptr); });
  if (!ibuf || (!ibuf->byte_data() && !ibuf->float_data())) {
    return std::nullopt;
  }

  float u = uv[0] * ibuf->x;
  float v = uv[1] * ibuf->y;
  if (interp != SHD_INTERP_CLOSEST) {
    u -= 0.5f;
    v -= 0.5f;
  }

  float4 rgba_f;
  if (ibuf->float_data()) {
    rgba_f = interp == SHD_INTERP_CLOSEST ? imbuf::interpolate_nearest_wrap_fl(ibuf, u, v) :
                                            imbuf::interpolate_bilinear_wrap_fl(ibuf, u, v);
    rgba_f = math::clamp(rgba_f, 0.0f, 1.0f);
    straight_to_premul_v4(rgba_f);
  }
  else {
    uchar4 rgba = interp == SHD_INTERP_CLOSEST ? imbuf::interpolate_nearest_wrap_byte(ibuf, u, v) :
                                                 imbuf::interpolate_bilinear_wrap_byte(ibuf, u, v);
    rgba_uchar_to_float(rgba_f, rgba);

    if (!ibuf->colorspace_is_data()) {
      IMB_colormanagement_colorspace_to_scene_linear_v3(rgba_f, ibuf->byte_buffer.colorspace);
    }
  }
  return rgba_f.xyz();
}

static std::optional<float3> sample_texture_paint_color(ViewContext &vc,
                                                        const Mesh &mesh_eval,
                                                        const Span<bool> hide_poly,
                                                        const Span<float2> uv_map,
                                                        const Image *image,
                                                        const ImBuf *ibuf,
                                                        eNodeInterp_Image interp,
                                                        const float2 mval)
{
  int tri_index;
  float3 bary_coord;
  int face_index;
  const bool is_hit = imapaint_pick_face(
                          &vc, mval, &tri_index, &face_index, &bary_coord, mesh_eval) &&
                      !hide_poly[face_index];

  if (!is_hit) {
    return std::nullopt;
  }

  /* XXX get appropriate ImageUser instead */
  ImageUser iuser;
  BKE_imageuser_default(&iuser);
  iuser.framenr = image->lastframe;

  const Span<int3> tris = mesh_eval.corner_tris();
  float2 uv = bke::mesh_surface_sample::sample_corner_attribute_with_bary_coords(
      bary_coord, tris[tri_index], uv_map);

  if (image->source == IMA_SRC_TILED) {
    float new_uv[2];
    iuser.tile = BKE_image_get_tile_from_pos(const_cast<Image *>(image), uv, new_uv, nullptr);
    uv[0] = new_uv[0];
    uv[1] = new_uv[1];
  }

  float u = uv[0] * ibuf->x;
  float v = uv[1] * ibuf->y;
  if (interp != SHD_INTERP_CLOSEST) {
    u -= 0.5f;
    v -= 0.5f;
  }

  float4 rgba_f;
  if (ibuf->float_data()) {
    rgba_f = interp == SHD_INTERP_CLOSEST ? imbuf::interpolate_nearest_wrap_fl(ibuf, u, v) :
                                            imbuf::interpolate_bilinear_wrap_fl(ibuf, u, v);
    rgba_f = math::clamp(rgba_f, 0.0f, 1.0f);
    straight_to_premul_v4(rgba_f);
  }
  else {
    uchar4 rgba = interp == SHD_INTERP_CLOSEST ? imbuf::interpolate_nearest_wrap_byte(ibuf, u, v) :
                                                 imbuf::interpolate_bilinear_wrap_byte(ibuf, u, v);
    rgba_uchar_to_float(rgba_f, rgba);

    if (!ibuf->colorspace_is_data()) {
      IMB_colormanagement_colorspace_to_scene_linear_v3(rgba_f, ibuf->byte_buffer.colorspace);
    }
  }
  return rgba_f.xyz();
}

static std::optional<float3> sample_mesh_attribute_color(ViewContext &vc,
                                                         Object &object,
                                                         float2 mval)
{
  const Mesh &mesh = *id_cast<const Mesh *>(object.data);
  const OffsetIndices<int> faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  const GroupedSpan<int> vert_to_face_map = mesh.vert_to_face_map();
  const bke::GAttributeReader color_attribute = color::active_color_attribute(mesh);

  std::optional<ActiveElementInfo> active_element = active_element_info_get(vc, float2(mval));

  if (!color_attribute || !active_element || !std::holds_alternative<int>(active_element->vert)) {
    return std::nullopt;
  }

  const GVArraySpan colors = *color_attribute;
  const int vert = std::get<int>(active_element->vert);
  const int face = active_element->active_face_idx;

  if ((color_attribute.domain == bke::AttrDomain::Corner) && (face != -1)) {
    const int corner = bke::mesh::face_find_corner_from_vert(faces[face], corner_verts, vert);
    float4 sampled_color = color::color_corner_get(colors, corner);
    return sampled_color.xyz();
  }
  else if (color_attribute.domain == bke::AttrDomain::Point) {
    return color::color_vert_get(
               faces, corner_verts, vert_to_face_map, colors, color_attribute.domain, vert)
        .xyz();
  }
  return std::nullopt;
}

static void apply_sampled_color(Main &bMain,
                                Paint &paint,
                                const float3 &sampled_color,
                                const bool use_palette)
{
  if (use_palette) {
    Palette *palette = BKE_paint_palette(&paint);
    if (!palette) {
      palette = BKE_palette_add(&bMain, "Palette");
      BKE_paint_palette_set(&paint, palette);
    }

    PaletteColor *color = BKE_palette_color_add(palette);
    palette->active_color = palette->colors.count() - 1;
    BKE_palette_color_set(color, sampled_color);
  }
  else {
    Brush *br = BKE_paint_brush(&paint);
    BKE_brush_color_set(&paint, br, sampled_color);
  }
}

static float3 paint_sample_color(bContext *C,
                                 ARegion *region,
                                 const float2 mval,
                                 const bool use_merged_texture)
{
  const Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  const PaintMode mode = BKE_paintmode_get_active_from_context(C);

  SpaceImage *sima = CTX_wm_space_image(C);
  const View3D *v3d = CTX_wm_view3d(C);
  ViewContext vc = ED_view3d_viewcontext_init(C, depsgraph);

  std::optional<float3> sampled_color;
  if (v3d && !use_merged_texture) {
    ViewLayer *view_layer = CTX_data_view_layer(C);
    BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
    Object *ob = BKE_view_layer_active_object_get(view_layer);

    if (mode == PaintMode::Texture3D) {
      /* Attempt to sample from the mesh & active texture */

      refresh_all_material_slots(*depsgraph, *scene, *ob);
      sampled_color = sample_texture_paint_color(*depsgraph, *scene, vc, ob, mval);
    }
    else if (ELEM(mode, PaintMode::Sculpt, PaintMode::Vertex)) {
      BKE_sculptsession_update_for_edit(depsgraph, ob, false);
      sampled_color = sample_mesh_attribute_color(vc, *ob, mval);
    }
  }
  else if (sima != nullptr) {
    /* Sample from the active image buffer. The sampled color is in
     * Linear Scene Reference Space. */
    float3 rgba_f;
    bool is_data;
    if (ED_space_image_color_sample(sima, region, int2(mval), rgba_f, &is_data)) {
      sampled_color = rgba_f;
    }
  }

  /* No sample found; sample directly from the GPU front buffer. */
  if (!sampled_color) {
    float3 rgb_f;
    WM_window_pixels_read_sample(C,
                                 CTX_wm_window(C),
                                 int2(mval.x + region->winrct.xmin, mval.y + region->winrct.ymin),
                                 rgb_f);

    /* The sampled color is in display colorspace, convert to scene linear. */
    const ColorManagedDisplay *display = IMB_colormanagement_display_get_named(
        scene->display_settings.display_device);
    IMB_colormanagement_display_to_scene_linear_v3(rgb_f, display);
    sampled_color = rgb_f;
  }

  BLI_assert(sampled_color);
  return sampled_color.value_or(float3(0.0f));
}

struct SampleColorData {
  bool show_cursor;
  short launch_event;
  float3 initial_color;
  bool sample_palette;
  float3 accum_color;
  int num_samples;
};

static void sample_color_update_header(SampleColorData *data, bContext *C)
{
  char msg[UI_MAX_DRAW_STR];
  ScrArea *area = CTX_wm_area(C);

  if (area) {
    SNPRINTF_UTF8(msg,
                  IFACE_("Sample color for %s"),
                  !data->sample_palette ?
                      IFACE_("Brush. Use Left Click to sample for palette instead") :
                      IFACE_("Palette. Use Left Click to sample more colors"));
    ED_workspace_status_text(C, msg);
  }
}

static float3 sample_average_color(SampleColorData *data, const float3 &sampled_color)
{
  if (data == nullptr) {
    return sampled_color;
  }

  data->accum_color += sampled_color;
  data->num_samples++;

  return data->accum_color / float(data->num_samples);
}

static wmOperatorStatus sample_color_exec(bContext *C, wmOperator *op)
{
  Scene &scene = *CTX_data_scene(C);
  Object &object = *CTX_data_active_object(C);
  SampleColorData *data = static_cast<SampleColorData *>(op->customdata);
  Paint *paint = BKE_paint_get_active_from_context(C);
  Brush *brush = BKE_paint_brush(paint);
  ARegion *region = CTX_wm_region(C);
  wmWindow *win = CTX_wm_window(C);

  const bool use_merged_texture = RNA_boolean_get(op->ptr, "merged");
  const PaintMode mode = BKE_paintmode_get_active_from_context(C);
  if (ELEM(mode, PaintMode::Vertex, PaintMode::Sculpt) && !use_merged_texture) {
    if (!color_supported_check(scene, object, op->reports)) {
      return OPERATOR_CANCELLED;
    }
  }

  const bool show_cursor = ((paint->flags & PAINT_SHOW_BRUSH) != 0);
  paint->flags &= ~PAINT_SHOW_BRUSH;

  /* force redraw without cursor */
  WM_cursor_overlay_tag_redraw(win, region);
  WM_redraw_windows(C);

  int2 location;
  RNA_int_get_array(op->ptr, "location", location);
  location.x = std::clamp(location.x, 0, int(region->winx));
  location.y = std::clamp(location.y, 0, int(region->winy));

  const bool use_palette = RNA_boolean_get(op->ptr, "palette");

  const float3 sampled_color = paint_sample_color(C, region, float2(location), use_merged_texture);
  const float3 average_color = sample_average_color(data, sampled_color);
  apply_sampled_color(*CTX_data_main(C), *paint, average_color, use_palette);

  if (show_cursor) {
    paint->flags |= PAINT_SHOW_BRUSH;
  }

  WM_event_add_notifier(C, NC_BRUSH | NA_EDITED, brush);

  return OPERATOR_FINISHED;
}

static wmOperatorStatus sample_color_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene &scene = *CTX_data_scene(C);
  Object &object = *CTX_data_active_object(C);
  Paint *paint = BKE_paint_get_active_from_context(C);
  Brush *brush = BKE_paint_brush(paint);
  ARegion *region = CTX_wm_region(C);
  wmWindow *win = CTX_wm_window(C);

  const bool use_merged_texture = RNA_boolean_get(op->ptr, "merged");
  const PaintMode mode = BKE_paintmode_get_active_from_context(C);
  if (ELEM(mode, PaintMode::Vertex, PaintMode::Sculpt) && !use_merged_texture) {
    if (!color_supported_check(scene, object, op->reports)) {
      return OPERATOR_CANCELLED;
    }
  }

  SampleColorData *data = MEM_new<SampleColorData>(__func__);

  data->launch_event = WM_userdef_event_type_from_keymap_type(event->type);
  data->show_cursor = ((paint->flags & PAINT_SHOW_BRUSH) != 0);
  data->initial_color = BKE_brush_color_get(paint, brush);
  data->sample_palette = false;
  op->customdata = data;
  paint->flags &= ~PAINT_SHOW_BRUSH;

  data->accum_color = float3(0.0f);
  data->num_samples = 0;

  sample_color_update_header(data, C);

  WM_event_add_modal_handler(C, op);

  /* force redraw without cursor */
  WM_cursor_overlay_tag_redraw(win, region);
  WM_redraw_windows(C);

  RNA_int_set_array(op->ptr, "location", event->mval);

  int2 mval(std::clamp(event->mval[0], 0, int(region->winx)),
            std::clamp(event->mval[1], 0, int(region->winy)));
  const float3 sampled_color = paint_sample_color(C, region, float2(mval), use_merged_texture);
  const float3 average_color = sample_average_color(data, sampled_color);
  /* On initial invoke, we never sample to the palette. */
  apply_sampled_color(*CTX_data_main(C), *paint, average_color, false);

  WM_cursor_modal_set(win, WM_CURSOR_EYEDROPPER);

  WM_event_add_notifier(C, NC_BRUSH | NA_EDITED, brush);

  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus sample_color_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SampleColorData *data = static_cast<SampleColorData *>(op->customdata);
  Paint *paint = BKE_paint_get_active_from_context(C);
  Brush *brush = BKE_paint_brush(paint);
  Main &bmain = *CTX_data_main(C);

  if ((event->type == data->launch_event) && (event->val == KM_RELEASE)) {
    if (data->show_cursor) {
      paint->flags |= PAINT_SHOW_BRUSH;
    }

    if (data->sample_palette) {
      /* If we sampled any colors to the palette, reset the brush to its initial color */
      BKE_brush_color_set(paint, brush, data->initial_color);
      RNA_boolean_set(op->ptr, "palette", true);
      WM_event_add_notifier(C, NC_BRUSH | NA_EDITED, brush);
    }
    WM_cursor_modal_restore(CTX_wm_window(C));
    MEM_delete(data);
    ED_workspace_status_text(C, nullptr);

    return OPERATOR_FINISHED;
  }
  ARegion *region = CTX_wm_region(C);
  int2 mval(std::clamp(event->mval[0], 0, int(region->winx)),
            std::clamp(event->mval[1], 0, int(region->winy)));

  const bool use_merged_texture = RNA_boolean_get(op->ptr, "merged");

  switch (event->type) {
    case MOUSEMOVE: {
      RNA_int_set_array(op->ptr, "location", event->mval);
      const float3 sampled_color = paint_sample_color(C, region, float2(mval), use_merged_texture);
      const float3 average_color = sample_average_color(data, sampled_color);
      apply_sampled_color(bmain, *paint, average_color, false);
      WM_event_add_notifier(C, NC_BRUSH | NA_EDITED, brush);
      break;
    }

    case LEFTMOUSE:
      if (event->val == KM_PRESS) {
        RNA_int_set_array(op->ptr, "location", event->mval);
        const float3 sampled_color = paint_sample_color(
            C, region, float2(mval), use_merged_texture);
        const float3 average_color = sample_average_color(data, sampled_color);
        apply_sampled_color(bmain, *paint, average_color, true);
        if (!data->sample_palette) {
          data->sample_palette = true;
          sample_color_update_header(data, C);
          BKE_report(op->reports, RPT_INFO, "Sampling color for palette");
        }
        WM_event_add_notifier(C, NC_BRUSH | NA_EDITED, brush);
      }
      break;
    default: {
      break;
    }
  }

  return OPERATOR_RUNNING_MODAL;
}

static bool sample_color_poll(bContext *C)
{
  /* Requires a window with pixel-data. */
  if (G.background) {
    return false;
  }
  return (image_paint_poll_ignore_tool(C) || vertex_paint_poll_ignore_tool(C) ||
          sculpt_mode_poll(C) || ed::greasepencil::grease_pencil_painting_poll(C) ||
          ed::greasepencil::grease_pencil_vertex_painting_poll(C));
}

void PAINT_OT_sample_color(wmOperatorType *ot)
{
  /* identifiers */
  ot->name = "Sample Color";
  ot->idname = "PAINT_OT_sample_color";
  ot->description = "Use the mouse to sample a color in the image";

  /* API callbacks. */
  ot->exec = sample_color_exec;
  ot->invoke = sample_color_invoke;
  ot->modal = sample_color_modal;
  ot->poll = sample_color_poll;

  /* flags */
  ot->flag = OPTYPE_REGISTER | OPTYPE_DEPENDS_ON_CURSOR;

  /* properties */
  PropertyRNA *prop;

  prop = RNA_def_int_vector(
      ot->srna, "location", 2, nullptr, 0, INT_MAX, "Location", "", 0, 16384);
  RNA_def_property_flag(prop, (PROP_SKIP_SAVE | PROP_HIDDEN));

  RNA_def_boolean(ot->srna, "merged", false, "Sample Merged", "Sample the output display color");
  RNA_def_boolean(ot->srna, "palette", false, "Add to Palette", "");
}

static wmOperatorStatus sample_to_texture_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Main &bmain = *CTX_data_main(C);
  Scene &scene = *CTX_data_scene(C);
  Depsgraph &depsgraph = *CTX_data_ensure_evaluated_depsgraph(C);
  ViewContext vc = ED_view3d_viewcontext_init(C, &depsgraph);

  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(bmain, &scene, view_layer);
  Object &object = *BKE_view_layer_active_object_get(view_layer);
  const Mesh &mesh = *id_cast<const Mesh *>(object.data);

  Object *ob_eval = DEG_get_evaluated(&depsgraph, &object);

  const Mesh *mesh_eval = BKE_object_get_evaluated_mesh(ob_eval);
  const bke::AttributeAccessor attributes_eval = mesh_eval->attributes();
  const VArraySpan<bool> hide_poly = *attributes_eval.lookup_or_default<bool>(
      ".hide_poly", bke::AttrDomain::Face, false);

  const StringRef active_uv_name = mesh.active_uv_map_name();
  const bke::AttributeAccessor attributes = mesh.attributes();
  const VArraySpan uv_map = *attributes.lookup<float2>(active_uv_name, bke::AttrDomain::Corner);

  const ImagePaintSettings &image_paint_settings = scene.toolsettings->imapaint;
  const std::optional<CanvasImageData> image_data = BKE_paint_canvas_image_get(
      image_paint_settings, object);
  if (!image_data) {
    return OPERATOR_CANCELLED;
  }

  ImageUser source_user;
  if (std::holds_alternative<ImageUser *>(image_data->image_user)) {
    source_user = *std::get<ImageUser *>(image_data->image_user);
  }
  else {
    source_user = std::get<ImageUser>(image_data->image_user);
  }

  ImBuf *source_imbuf = BKE_image_acquire_ibuf(image_data->image, &source_user, nullptr);
  BLI_SCOPED_DEFER([&]() { BKE_image_release_ibuf(image_data->image, source_imbuf, nullptr); });

  const float2 center = float2(event->mval);
  const int sample_width = image_paint_settings.paint.unified_paint_settings.size;

  Bounds<float2> sample_region(center - sample_width / 2.0f, center + sample_width / 2.0f);

  Image &dest = *image_paint_settings.target_sample_texture;

  /* Assumes square texture */
  ImageUser default_user;
  ImBuf *dest_imbuf = BKE_image_acquire_ibuf(&dest, &default_user, nullptr);
  BLI_SCOPED_DEFER([&]() { BKE_image_release_ibuf(&dest, dest_imbuf, nullptr); });

  if (!BKE_image_buffer_format_writable(dest_imbuf)) {
    return OPERATOR_CANCELLED;
  }

  refresh_all_material_slots(depsgraph, scene, object);

  const int width = dest_imbuf->x;
  const int height = dest_imbuf->y;

  BLI_assert(width == height);

  const float dx = float(sample_width) / width;
  const float dy = float(sample_width) / height;

  const float2 max_sample = sample_region.min + float2(width * dx, height * dy);
  BLI_assert(math::is_equal(max_sample, sample_region.max));

  {
    PRF_scope_with_name("sample_to_texture", ProfileCategory::Editor);
    MutableSpan<float4> float_buffer(
        reinterpret_cast<float4 *>(dest_imbuf->float_data_for_write()),
        IMB_get_pixel_count(dest_imbuf));
    threading::parallel_for(IndexRange(height), 1, [&](const IndexRange y_range) {
      for (const int y : y_range) {
        threading::parallel_for(IndexRange(width), 256, [&](const IndexRange x_range) {
          for (const int x : x_range) {
            const float2 sample_position = sample_region.min + float2(x * dx, y * dy);
            const std::optional<float3> sampled_color = sample_texture_paint_color(
                vc,
                *mesh_eval,
                hide_poly,
                uv_map,
                image_data->image,
                source_imbuf,
                image_data->interp,
                sample_position);
            if (sampled_color) {
              float_buffer[y * width + x] = float4(sampled_color.value(), 1.0f);
            }
            else {
              float_buffer[y * width + x] = float4(0.0f);
            }
          }
        });
      }
    });
  }

  /*
  int sampled_count = 0;
  for (const int i : IndexRange(IMB_get_pixel_count(imbuf))) {
    if (!math::is_equal(float_buffer[i], float4(0.0f))) {
      sampled_count++;
    }
  }
  printf("Sampled %d of %d pixels\n", sampled_count, height * width);
  */

  IMB_partial_update_mark_full(dest_imbuf);
  IMB_mark_dirty(dest_imbuf);
  WM_event_add_notifier(C, NC_IMAGE | NA_EDITED, &dest);

  DEG_id_tag_update(&dest.id, ID_RECALC_SYNC_TO_EVAL);
  return OPERATOR_FINISHED;
}

static bool sample_to_texture_poll(bContext *C)
{
  /* Requires a window with pixel-data. */
  if (G.background) {
    return false;
  }

  const Scene &scene = *CTX_data_scene(C);
  const ImagePaintSettings &image_paint_settings = scene.toolsettings->imapaint;
  Image *dest_image = image_paint_settings.target_sample_texture;

  if (!dest_image) {
    return false;
  }

  return image_paint_poll_ignore_tool(C);
}

void PAINT_OT_sample_to_texture(wmOperatorType *ot)
{
  /* identifiers */
  ot->name = "Sample to Texture";
  ot->idname = "PAINT_OT_sample_to_texture";
  ot->description = "Use the mouse to sample a region of the viewport to a texture";

  /* API callbacks. */
  ot->invoke = sample_to_texture_invoke;
  ot->poll = sample_to_texture_poll;

  /* flags */
  ot->flag = OPTYPE_REGISTER | OPTYPE_DEPENDS_ON_CURSOR;

  /* properties */
  PropertyRNA *prop;

  prop = RNA_def_int_vector(
      ot->srna, "location", 2, nullptr, 0, INT_MAX, "Location", "", 0, 16384);
  RNA_def_property_flag(prop, (PROP_SKIP_SAVE | PROP_HIDDEN));
  prop = RNA_def_int(ot->srna, "width", 0, INT_MIN, INT_MAX, "width", "", INT_MIN, INT_MAX);
  RNA_def_property_flag(prop, (PROP_SKIP_SAVE | PROP_HIDDEN));
}

static bool sample_to_texture_cursor_poll(bContext *C)
{
  ScrArea *area = CTX_wm_area(C);
  const bToolRef *tref = area->runtime.tool;
  if (tref == nullptr || !STREQ(tref->idname, "builtin.sample_to_texture")) {
    return false;
  }
  return true;
}

static void sample_to_texture_cursor_free(void *customdata)
{
  if (G_MAIN->wm.first()) {
    WM_cursor_overlay_end(static_cast<wmCursorOverlay *>(customdata));
  }
}

static void sample_to_texture_cursor_draw(bContext *C,
                                          const int2 &xy,
                                          const float2 & /*tilt*/,
                                          void *customdata)
{
  const ARegion *region = CTX_wm_region(C);
  if (region != customdata) {
    return;
  }

  const Scene *scene = CTX_data_scene(C);
  const float radius = scene->toolsettings->imapaint.paint.unified_paint_settings.size / 2.0f;

  GPU_line_width(2.0f);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_line_smooth(true);
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);

  blender::gpu::imm_draw_rounded_box_wire_2d(
      pos, float(xy.x), float(xy.y), float2(radius), float2(0.0f), 80);

  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  GPU_line_smooth(false);
}

static void sample_to_texture_setup(const bContext *C, wmGizmoGroup *gzgroup)
{
  ARegion *region = CTX_wm_region(C);
  gzgroup->customdata = WM_cursor_overlay_activate(SPACE_VIEW3D,
                                                   RGN_TYPE_WINDOW,
                                                   sample_to_texture_cursor_poll,
                                                   sample_to_texture_cursor_draw,
                                                   region);
  gzgroup->customdata_free = sample_to_texture_cursor_free;
}

void PAINT_GGT_sample_to_texture(wmGizmoGroupType *gzgt)
{
  gzgt->name = "Sample to Texture Widget";
  gzgt->idname = "PAINT_GGT_sample_to_texture";

  gzgt->gzmap_params.spaceid = SPACE_VIEW3D;
  gzgt->gzmap_params.regionid = RGN_TYPE_WINDOW;

  gzgt->poll = ED_gizmo_poll_or_unlink_delayed_from_tool;
  gzgt->setup = sample_to_texture_setup;
}

}  // namespace blender::ed::sculpt_paint

/** \} */
