/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Seams on the sewn preview, in the board's seam colours. Each seam side is a
 * line over the cloth with chevrons the way it walks and its label, read from
 * the preview's #GARMENT_SEAM_LINES_PROP and the mesh as it is now, so a form
 * factor change moves them with the cloth. While the seams are still open
 * (form below 1) the sewing pairs join the two sides. "缝线" in the panel
 * hides them all. This file does not call Python.
 */

#include <cstring>

#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"

#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_garment_board.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_screen.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "UI_interface.hh"

#include "garment_intern.hh"

namespace blender {

/** Toward the viewer, so the line sits on the shaded cloth from either side. */
constexpr float SEAM_LIFT_MM = 0.6f;
constexpr float SEAM_LINE_PX = 3.0f;
constexpr float SEAM_PAIR_PX = 1.0f;
constexpr float SEAM_ARROW_STEP_MM = 40.0f;
constexpr float SEAM_ARROW_SIZE_MM = 7.0f;
/** At or above this form the seams are closed and the sewing pairs are hidden. */
constexpr double SEAM_CLOSED_FORM = 0.999;

struct SeamLine {
  int seam_id = 0;
  int side = 0;
  Vector<float3> points;
  Vector<float3> normals;
};

struct SeamScene {
  Vector<SeamLine> lines;
  /** Pairs of world points, with their seam id. */
  Vector<std::pair<float3, float3>> pairs;
  Vector<int> pair_seams;
};

static Span<int> seam_ints(const Object *object, const char *name)
{
  if (object->id.properties == nullptr) {
    return {};
  }
  const IDProperty *prop = IDP_GetPropertyFromGroup(object->id.properties, name);
  if (prop == nullptr || prop->type != IDP_ARRAY || prop->subtype != IDP_INT || prop->len <= 0) {
    return {};
  }
  return Span<int>(static_cast<const int *>(IDP_array_int_get(prop)), prop->len);
}

/** Visible preview with seam data, its mesh, and the scene's seam toggle. */
static const Object *seam_preview(const bContext *C)
{
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  const View3D *v3d = CTX_wm_view3d(C);
  Main *bmain = CTX_data_main(C);
  if (scene == nullptr || scene->garment == nullptr || view_layer == nullptr || v3d == nullptr ||
      bmain == nullptr || (v3d->flag2 & V3D_HIDE_OVERLAYS) != 0 ||
      garment_id_int(&scene->id, "garment_show_seams", 1) == 0)
  {
    return nullptr;
  }
  Object *preview = garment_preview_object(bmain);
  if (preview == nullptr || preview->type != OB_MESH || preview->data == nullptr) {
    return nullptr;
  }
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Base *base = BKE_view_layer_base_find(view_layer, preview);
  if (base == nullptr || !BKE_base_is_visible(v3d, base)) {
    return nullptr;
  }
  return preview;
}

/** \a point lifted along its normal on the side facing the viewer. */
static float3 seam_lift(const RegionView3D *rv3d, const float3 &point, float3 normal)
{
  const float3 eye = rv3d->is_persp ? float3(rv3d->viewinv[3]) - point : float3(rv3d->viewinv[2]);
  if (math::dot(normal, eye) < 0.0f) {
    normal = -normal;
  }
  return point + normal * SEAM_LIFT_MM;
}

static bool seam_collect(const bContext *C, const RegionView3D *rv3d, SeamScene &r_scene)
{
  const Object *preview = seam_preview(C);
  if (preview == nullptr) {
    return false;
  }
  const Mesh *mesh = reinterpret_cast<const Mesh *>(preview->data);
  const Span<float3> positions = mesh->vert_positions();
  const Span<float3> normals = mesh->vert_normals();
  const float4x4 &to_world = preview->object_to_world();
  const float3x3 normal_to_world = math::transpose(math::invert(float3x3(to_world)));
  auto world_point = [&](const int v) {
    const float3 p = math::transform_point(to_world, positions[v]);
    const float3 n = math::normalize(normal_to_world * normals[v]);
    return seam_lift(rv3d, p, n);
  };

  const Span<int> packed = seam_ints(preview, GARMENT_SEAM_LINES_PROP);
  for (int i = 0; i + 3 <= packed.size();) {
    SeamLine line;
    line.seam_id = packed[i];
    line.side = packed[i + 1];
    const int count = packed[i + 2];
    i += 3;
    if (count < 0 || i + count > packed.size()) {
      break;
    }
    for (const int v : packed.slice(i, count)) {
      if (v < 0 || v >= positions.size()) {
        continue;
      }
      line.points.append(world_point(v));
      line.normals.append(math::normalize(normal_to_world * normals[v]));
    }
    i += count;
    if (line.points.size() >= 2) {
      r_scene.lines.append(std::move(line));
    }
  }

  const double form_t = garment_id_double(&preview->id, "garment_form_t", 1.0);
  if (form_t < SEAM_CLOSED_FORM) {
    const Span<int> pairs = seam_ints(preview, GARMENT_SEWING_PAIRS_PROP);
    for (int i = 0; i + 3 <= pairs.size(); i += 3) {
      const int a = pairs[i];
      const int b = pairs[i + 1];
      if (a < 0 || b < 0 || a >= positions.size() || b >= positions.size()) {
        continue;
      }
      r_scene.pairs.append({world_point(a), world_point(b)});
      r_scene.pair_seams.append(pairs[i + 2]);
    }
  }
  return !r_scene.lines.is_empty();
}

static float4 seam_color(const int seam_id, const float alpha)
{
  const float3 rgb = BKE_garment_seam_color(seam_id);
  return float4(rgb.x, rgb.y, rgb.z, alpha);
}

static float seam_length(const Span<float3> points)
{
  float length = 0.0f;
  for (int i = 1; i < points.size(); i++) {
    length += math::distance(points[i - 1], points[i]);
  }
  return length;
}

/** Point, unit tangent, and the segment index at arc length \a s. */
static int seam_at(const Span<float3> points, float s, float3 &r_point, float3 &r_tangent)
{
  for (int i = 1; i < points.size(); i++) {
    const float3 d = points[i] - points[i - 1];
    const float len = math::length(d);
    if (len <= 1.0e-6f) {
      continue;
    }
    if (s <= len || i == points.size() - 1) {
      r_tangent = d / len;
      r_point = points[i - 1] + r_tangent * std::min(s, len);
      return i;
    }
    s -= len;
  }
  r_point = points.last();
  r_tangent = float3(1.0f, 0.0f, 0.0f);
  return int(points.size()) - 1;
}

static void seam_lines_draw(const Span<std::pair<float3, float3>> segments,
                            const Span<float4> colors,
                            const float width_px)
{
  if (segments.is_empty()) {
    return;
  }
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  const uint col = GPU_vertformat_attr_add(format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_FLAT_COLOR);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", width_px * UI_SCALE_FAC);
  immBegin(GPU_PRIM_LINES, uint(segments.size() * 2));
  for (const int i : segments.index_range()) {
    immAttr4fv(col, colors[i]);
    immVertex3fv(pos, segments[i].first);
    immAttr4fv(col, colors[i]);
    immVertex3fv(pos, segments[i].second);
  }
  immEnd();
  immUnbindProgram();
}

static void seam_draw_view(const bContext *C, ARegion *region, void * /*arg*/)
{
  const RegionView3D *rv3d = static_cast<const RegionView3D *>(region->regiondata);
  SeamScene scene;
  if (rv3d == nullptr || !seam_collect(C, rv3d, scene)) {
    return;
  }
  Vector<std::pair<float3, float3>> lines;
  Vector<float4> line_colors;
  for (const SeamLine &line : scene.lines) {
    const float4 color = seam_color(line.seam_id, 1.0f);
    for (int i = 1; i < line.points.size(); i++) {
      lines.append({line.points[i - 1], line.points[i]});
      line_colors.append(color);
    }
    /* Chevrons the way the side walks, across the cloth. */
    const float length = seam_length(line.points);
    const int count = std::max(1, int(length / SEAM_ARROW_STEP_MM));
    const float step = length / float(count);
    for (int k = 0; k < count; k++) {
      float3 point;
      float3 tangent;
      const int segment = seam_at(line.points, step * (k + 0.5f), point, tangent);
      const float3 across = math::normalize(math::cross(line.normals[segment], tangent));
      const float3 tip = point + tangent * (0.5f * SEAM_ARROW_SIZE_MM);
      const float3 back = point - tangent * (0.5f * SEAM_ARROW_SIZE_MM);
      lines.append({back + across * (0.6f * SEAM_ARROW_SIZE_MM), tip});
      lines.append({back - across * (0.6f * SEAM_ARROW_SIZE_MM), tip});
      line_colors.append(color);
      line_colors.append(color);
    }
  }
  Vector<float4> pair_colors;
  for (const int seam_id : scene.pair_seams) {
    pair_colors.append(seam_color(seam_id, 0.7f));
  }
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  seam_lines_draw(scene.pairs, pair_colors, SEAM_PAIR_PX);
  seam_lines_draw(lines, line_colors, SEAM_LINE_PX);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_NONE);
}

/** The seam number and side letter at the middle of each line, as on the board. */
static void seam_draw_pixel(const bContext *C, ARegion *region, void * /*arg*/)
{
  const RegionView3D *rv3d = region != nullptr ?
                                 static_cast<const RegionView3D *>(region->regiondata) :
                                 nullptr;
  SeamScene scene;
  if (rv3d == nullptr || !seam_collect(C, rv3d, scene)) {
    return;
  }
  const int font = BLF_default();
  BLF_size(font, 12.0f * UI_SCALE_FAC);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {1.0f, 1.0f, 1.0f, 0.9f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  GPU_blend(GPU_BLEND_ALPHA);
  for (const SeamLine &line : scene.lines) {
    float3 middle;
    float3 tangent;
    seam_at(line.points, 0.5f * seam_length(line.points), middle, tangent);
    float2 px;
    if (ED_view3d_project_float_global(region, middle, px, V3D_PROJ_TEST_CLIP_NEAR) !=
        V3D_PROJ_RET_OK)
    {
      continue;
    }
    char text[16];
    SNPRINTF(text, "%d%c", line.seam_id, line.side == 0 ? 'A' : 'B');
    const float3 rgb = BKE_garment_seam_color(line.seam_id);
    const float w = BLF_width(font, text, strlen(text));
    BLF_color4f(font, rgb.x, rgb.y, rgb.z, 1.0f);
    BLF_position(font, px.x - 0.5f * w, px.y + 6.0f * UI_SCALE_FAC, 0.0f);
    BLF_draw(font, text, strlen(text));
  }
  GPU_blend(GPU_BLEND_NONE);
  BLF_disable(font, BLF_SHADOW);
}

void garment_seam_draw_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, seam_draw_view, nullptr, REGION_DRAW_POST_VIEW);
    ED_region_draw_cb_activate(art, seam_draw_pixel, nullptr, REGION_DRAW_POST_PIXEL);
  }
}

}  // namespace blender
