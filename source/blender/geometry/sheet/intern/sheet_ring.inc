/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Stones seated along a curve, and a planar sheet bent onto a cylinder.
 * Included by sheet_kernel.cc.
 */

void ring_id_float(ID *id, const char *name, const float value)
{
  IDProperty *props = IDP_EnsureProperties(id);
  IDProperty *existing = IDP_GetPropertyTypeFromGroup(props, name, IDP_FLOAT);
  if (existing != nullptr) {
    IDP_float_set(existing, value);
    return;
  }
  IDPropertyTemplate val{};
  val.f = value;
  IDProperty *prop = IDP_New(IDP_FLOAT, &val, name);
  if (prop != nullptr) {
    IDP_AddToGroup(props, prop);
  }
}

void ring_id_int(ID *id, const char *name, const int value)
{
  IDProperty *props = IDP_EnsureProperties(id);
  IDProperty *existing = IDP_GetPropertyTypeFromGroup(props, name, IDP_INT);
  if (existing != nullptr) {
    IDP_int_set(existing, value);
    return;
  }
  IDPropertyTemplate val{};
  val.i = value;
  IDProperty *prop = IDP_New(IDP_INT, &val, name);
  if (prop != nullptr) {
    IDP_AddToGroup(props, prop);
  }
}

bool ring_id_float_get(ID *id, const char *name, float &r_value)
{
  IDProperty *props = IDP_GetProperties(id);
  if (props == nullptr) {
    return false;
  }
  IDProperty *prop = IDP_GetPropertyTypeFromGroup(props, name, IDP_FLOAT);
  if (prop == nullptr) {
    return false;
  }
  r_value = IDP_float_get(prop);
  return true;
}

/** A rational circle, in world space: center, unit axis, a radial direction, and the radius. */
static bool ring_circle_world(Object *ob, float3 &center, float3 &axis, float3 &side, float &radius)
{
  if (ob == nullptr || (ob->type != OB_CURVES_LEGACY && ob->type != OB_SURF) || ob->data == nullptr) {
    return false;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  const Nurb *nu = static_cast<const Nurb *>(cu->nurb.first());
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu != 8 || nu->orderu != 3 ||
      (nu->flagu & CU_NURB_CYCLIC) == 0)
  {
    return false;
  }
  const float4x4 mat = ob->object_to_world();
  float3 p[4];
  for (int i = 0; i < 4; i++) {
    p[i] = math::transform_point(mat, float3(nu->bp[i * 2].vec));
  }
  center = (p[0] + p[1] + p[2] + p[3]) * 0.25f;
  radius = math::distance(p[0], center);
  if (radius < 1.0e-6f) {
    return false;
  }
  side = math::normalize(p[0] - center);
  const float3 other = p[1] - center;
  axis = math::cross(side, other);
  if (math::length_squared(axis) < 1.0e-12f) {
    return false;
  }
  axis = math::normalize(axis);
  return true;
}

static Object *ring_drill_cylinder(const float3 &origin,
                                   const float3 &axis,
                                   const float radius,
                                   const float depth,
                                   const float sink = 0.05f)
{
  float3 side = math::cross(axis, float3(1.0f, 0.0f, 0.0f));
  if (math::length_squared(side) < 1.0e-8f) {
    side = math::cross(axis, float3(0.0f, 1.0f, 0.0f));
  }
  side = math::normalize(side);
  const float3 side_b = math::cross(axis, side);
  Object *tool = sheet_tool_surface_new("StoneDrill");
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  const float h0 = -std::max(sink, 0.0f);
  const float h1 = std::max(depth, 0.05f);
  Nurb *wall = k_cylinder_nurb(origin, axis, side, side_b, radius, h0, h1, false, side);
  Nurb *cap0 = k_cylinder_nurb(origin, axis, side, side_b, radius, h0, h0, true, -axis);
  Nurb *cap1 = k_cylinder_nurb(origin, axis, side, side_b, radius, h1, h1, true, axis);
  if (wall == nullptr || cap0 == nullptr || cap1 == nullptr) {
    if (wall != nullptr) {
      BKE_nurb_free(wall);
    }
    if (cap0 != nullptr) {
      BKE_nurb_free(cap0);
    }
    if (cap1 != nullptr) {
      BKE_nurb_free(cap1);
    }
    sheet_tool_surface_free(tool);
    return nullptr;
  }
  BLI_addtail(&tool_cu->nurb, wall);
  BLI_addtail(&tool_cu->nurb, cap0);
  BLI_addtail(&tool_cu->nurb, cap1);
  sheet_rebuild(tool);
  tool_cu = id_cast<Curve *>(tool->data);
  sheet_assign_kind(tool_cu);
  if (tool_cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    sheet_tool_surface_free(tool);
    return nullptr;
  }
  return tool;
}

/** Diameter, wall, gap and whether the band is still a closed solid. */
static void ring_note_report(Curve *cu, const float gap, const float spacing)
{
  float inner = 0.0f;
  float thick = 0.0f;
  bool have = false;
  for (const CurveHistStep &step : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    if (step.type != CU_HIST_SHEET_RING) {
      continue;
    }
    inner = (step.flag & CU_HIST_DIM_RADIUS) ? step.dim_radius : step.param_radius;
    thick = (step.flag & CU_HIST_DIM_DEPTH) ? step.dim_depth : step.param_depth;
    have = true;
  }
  if (have) {
    ring_id_float(&cu->id, "ring_diameter", inner * 2.0f);
    ring_id_float(&cu->id, "wall_thickness", thick);
  }
  ring_id_float(&cu->id, "stone_gap", gap);
  ring_id_float(&cu->id, "stone_spacing", spacing);
  ring_id_int(&cu->id, "ring_closed", cu->sheet_kind == CU_SHEET_KIND_SOLID ? 1 : 0);
}

/** World samples of one open or closed curve, in order. A full circle is handled elsewhere. */
static bool ring_curve_polyline(Object *ob, Vector<float3> &r_pts)
{
  if (ob == nullptr || ob->data == nullptr ||
      !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF))
  {
    return false;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  const float4x4 mat = ob->object_to_world();
  for (const Nurb &nu : cu->nurb) {
    if (nu.type == CU_NURBS && nu.bp != nullptr && nu.pntsu >= 2 && nu.pntsv <= 1 &&
        nu.knotsu != nullptr)
    {
      const int resolu = std::max(4, int(nu.resolu));
      float *points = MEM_new_array_zeroed<float>(3 * size_t(nu.pntsu) * size_t(resolu), __func__);
      BKE_nurb_makeCurve(&nu, points, nullptr, nullptr, nullptr, resolu, int(sizeof(float[3])));
      const int n = int(SEGMENTSU(&nu)) * resolu;
      for (int i = 0; i < n; i++) {
        r_pts.append(math::transform_point(mat, float3(&points[i * 3])));
      }
      if ((nu.flagu & CU_NURB_CYCLIC) != 0 && !r_pts.is_empty()) {
        r_pts.append(r_pts[r_pts.size() - n]);
      }
      MEM_delete(points);
    }
    else if (nu.bp != nullptr && nu.pntsu >= 2 && nu.pntsv <= 1) {
      for (int i = 0; i < nu.pntsu; i++) {
        r_pts.append(math::transform_point(mat, float3(nu.bp[i].vec)));
      }
    }
  }
  return r_pts.size() >= 2;
}

/**
 * `count` seats along a curve that is not a circle. `start` and `span` are arc lengths.
 * A zero span uses the whole curve. The stones are refused when diameter and gap do not fit.
 */
static bool ring_curve_seats(Object *path,
                             const int count,
                             const float diameter,
                             const float gap,
                             const float start,
                             const float span,
                             Vector<float3> &r_seats,
                             const char **r_msg)
{
  Vector<float3> pts;
  if (!ring_curve_polyline(path, pts)) {
    *r_msg = "Stones follow a circle or a curve";
    return false;
  }
  Vector<float> acc;
  acc.append(0.0f);
  for (int i = 1; i < pts.size(); i++) {
    acc.append(acc.last() + math::distance(pts[i], pts[i - 1]));
  }
  const float total = acc.last();
  const float need = float(count) * diameter + float(std::max(count - 1, 0)) * std::max(gap, 0.0f);
  const float begin = std::max(start, 0.0f);
  float use = (span > 1.0e-6f) ? span : (total - begin);
  if (begin + use > total + 1.0e-4f) {
    use = std::max(total - begin, 0.0f);
  }
  if (use < need - 1.0e-4f) {
    *r_msg = "The stones do not fit on this curve";
    return false;
  }
  const float step = diameter + std::max(gap, 0.0f);
  for (int i = 0; i < count; i++) {
    const float dist = begin + diameter * 0.5f + float(i) * step;
    int seg = 0;
    while (seg + 1 < acc.size() && acc[seg + 1] < dist) {
      seg++;
    }
    const float denom = acc[seg + 1] - acc[seg];
    const float t = (denom > 1.0e-8f) ? (dist - acc[seg]) / denom : 0.0f;
    r_seats.append(math::interpolate(pts[seg], pts[std::min(seg + 1, int(pts.size()) - 1)], t));
  }
  return true;
}

/**
 * Drill a seat into `host` for each stone of the row along `path`. `gems` are the stones' Gem
 * empties as they are (one for each stone, `exists` false for a new one); `r_seats` says, stone
 * by stone, what each is to be set to, whether its drill cut or not. The counts and the metal
 * mass go on the body. \return How many seats cut, or -1 with `r_msg` (then `r_seats` is empty).
 */
int jewel_stones(Object *host,
                        Object *path,
                        const StonesParams &p,
                        const Span<StoneGemIn> gems,
                        Vector<StoneSeat> &r_seats,
                        const char **r_msg)
{
  const int count = p.count;
  const float diameter = p.diameter;
  const float gap = p.gap;
  const float depth = p.depth;
  const float density = p.density;
  const float angle_start = p.angle_start;
  const float angle_span = p.angle_span;
  r_seats.clear();
  float3 center, axis, side;
  float radius = 0.0f;
  Vector<float3> seats;
  if (!ring_circle_world(path, center, axis, side, radius)) {
    if (!ring_curve_seats(path, count, diameter, gap, angle_start, angle_span, seats, r_msg)) {
      return -1;
    }
    center = float3(0.0f);
    axis = float3(0.0f, 0.0f, 1.0f);
    side = float3(1.0f, 0.0f, 0.0f);
    radius = 1.0f;
  }
  const float3 side_b = math::normalize(math::cross(axis, side));
  float3 drill = p.direction;
  if (math::length_squared(drill) < 1.0e-12f) {
    drill = float3(0.0f, 0.0f, -1.0f);
  }
  drill = math::normalize(drill);
  float host_inv[4][4];
  float host_mat[4][4];
  BKE_object_to_mat4(host, host_mat);
  if (!invert_m4_m4(host_inv, host_mat)) {
    unit_m4(host_inv);
  }
  float3 drill_local = drill;
  mul_mat3_m4_v3(host_inv, drill_local);
  if (math::length_squared(drill_local) < 1.0e-12f) {
    drill_local = float3(0.0f, 0.0f, -1.0f);
  }
  drill_local = math::normalize(drill_local);
  const float step = diameter + std::max(gap, 0.0f);
  if (seats.is_empty() && angle_span > 1.0e-6f) {
    const float need = float(count) * diameter + float(std::max(count - 1, 0)) * std::max(gap, 0.0f);
    if (angle_span * radius < need - 1.0e-4f) {
      *r_msg = "The stones do not fit on this arc";
      return -1;
    }
  }
  int failed = 0;
  int seated = 0;
  Curve *cu = id_cast<Curve *>(host->data);
  for (int i = 0; i < count; i++) {
    float3 seat;
    if (!seats.is_empty()) {
      seat = seats[i];
    }
    else {
      const float along = (angle_span > 1.0e-6f) ? (diameter * 0.5f) + float(i) * step :
                                                    float(i) * step;
      const float ang = ((angle_span > 1.0e-6f) ? angle_start : 0.0f) + along / radius;
      seat = center + side * (std::cos(ang) * radius) + side_b * (std::sin(ang) * radius);
    }
    const StoneGemIn gem = (i < gems.size()) ? gems[i] : StoneGemIn();
    r_seats.append({});
    StoneSeat &out = r_seats.last();
    out.manual = gem.exists && gem.manual;
    const float3 place = out.manual ? gem.loc : seat;
    out.loc = place;
    /* A gem whose diameter was edited away from the row keeps that diameter. */
    out.own_diameter = gem.exists && gem.own_diameter;
    const float use_d = out.own_diameter ? gem.diameter : diameter;
    out.diameter = use_d;
    float local[3];
    copy_v3_v3(local, place);
    mul_m4_v3(host_inv, local);
    /* A horizontal drill is a seat on the cylinder, one per stone, aimed at the axis.
     * The vertical drill stays the single direction used on the flat top face. */
    float3 world_drill = drill;
    float3 from_axis(place.x, place.y, 0.0f);
    if (math::length(from_axis) > 1.0e-4f && fabsf(drill.z) < 0.35f) {
      from_axis = math::normalize(from_axis);
      world_drill = -from_axis;
    }
    float3 drill_i = world_drill;
    mul_mat3_m4_v3(host_inv, drill_i);
    if (math::length_squared(drill_i) < 1.0e-12f) {
      drill_i = drill_local;
    }
    else {
      drill_i = math::normalize(drill_i);
    }
    out.drill = world_drill;
    if (fabsf(world_drill.z) < 0.35f) {
      const float3 outward = -math::normalize(world_drill);
      const float3 z_axis(0.0f, 0.0f, 1.0f);
      const float cosine = std::clamp(math::dot(z_axis, outward), -1.0f, 1.0f);
      float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
      if (cosine < 0.9999f) {
        if (cosine < -0.9999f) {
          quat[0] = 0.0f;
          quat[1] = 1.0f;
        }
        else {
          float3 axis = math::normalize(math::cross(z_axis, outward));
          const float half = 0.5f * acosf(cosine);
          const float s = sinf(half);
          quat[0] = cosf(half);
          quat[1] = axis.x * s;
          quat[2] = axis.y * s;
          quat[3] = axis.z * s;
        }
      }
      out.turn = true;
      out.quat = float4(quat);
    }
    SheetMass before;
    const bool had = sheet_mass_compute(cu, before);
    Object *tool = ring_drill_cylinder(float3(local), drill_i, use_d * 0.5f, depth);
    if (tool == nullptr) {
      failed++;
      continue;
    }
    const char *msg = "Stone drill failed";
    const int status = ed_sheet_boolean_tool(host, tool, 1, &msg);
    sheet_tool_surface_free(tool);
    cu = id_cast<Curve *>(host->data);
    SheetMass after;
    const bool has_after = sheet_mass_compute(cu, after);
    if (status < 0 || !had || !has_after || std::fabs(after.volume - before.volume) <= 1.0e-6) {
      failed++;
      continue;
    }
    seated++;
    out.seated = true;
  }
  SheetMass mass;
  const double volume = sheet_mass_compute(cu, mass) ? mass.volume : 0.0;
  ring_id_int(&cu->id, "stone_count", count);
  ring_id_int(&cu->id, "stone_seated", seated);
  ring_id_int(&cu->id, "stone_failed", failed);
  ring_id_float(&cu->id, "stone_diameter", diameter);
  ring_id_float(&cu->id, "stone_gap", gap);
  ring_id_float(&cu->id, "metal_density", density);
  ring_id_float(&cu->id, "metal_mass", float(volume) * density);
  ring_note_report(cu, gap, diameter + std::max(gap, 0.0f));
  *r_msg = (seated > 0) ? "Seated the stones" : "No stone cut the body";
  return seated;
}

namespace sheet_op {

/**
 * Drill the row of stones `p` along `path` into `body` (#jewel_stones): a body with a second
 * output, `r_seats`, what each stone's Gem empty is to be set to. `gems` are those empties as
 * they are. On failure the body is as it was.
 */
Result stones(Body &body,
                     Object *path,
                     const StonesParams &p,
                     const Span<StoneGemIn> gems,
                     Vector<StoneSeat> &r_seats,
                     const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *msg = "Stones failed";
  r.ok = jewel_stones(host, path, p, gems, r_seats, &msg) >= 0;
  r.why = msg;
  call.finish(r);
  return r;
}
}  // namespace sheet_op

/** One row on a ring edge, naming which of the four circles it is. */
static void ring_tag_one(Curve *cu, const int edge_id, const int key)
{
  if (edge_id == 0) {
    return;
  }
  for (const CurveSheetTag &row : cu->sheet_tags) {
    if (row.elem_id == edge_id && row.elem_kind == CU_SHEET_TAG_EDGE &&
        row.source_kind == CU_SHEET_SRC_PRIMITIVE && row.source_key == key)
    {
      return;
    }
  }
  CurveSheetTag *row = MEM_callocN<CurveSheetTag>("RingSeam");
  row->elem_id = edge_id;
  row->elem_kind = CU_SHEET_TAG_EDGE;
  row->role = CU_SHEET_ROLE_WALL;
  row->source_kind = CU_SHEET_SRC_PRIMITIVE;
  row->source_key = key;
  BLI_addtail(&cu->sheet_tags, row);
}

/**
 * Name the inner and outer circles, top and bottom. Keys are 1 outer top, 2 outer bottom,
 * 3 inner top, 4 inner bottom. A vertical seam has no turn around the axis and is left alone.
 * The top of a tapered band is not at one height; the higher circle at a radius is the top.
 */
static void ring_tag_seams(Curve *cu, const float inner, const float outer)
{
  struct Seam {
    int edge_a;
    int edge_b;
    float radius;
    float z;
  };
  Vector<Seam> seams;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.co == nullptr || curve.co_num < 8 || curve.coedge_a == 0) {
      continue;
    }
    float r_min = 1.0e30f;
    float r_max = -1.0e30f;
    float z_sum = 0.0f;
    float sweep = 0.0f;
    float prev = atan2f(curve.co[1], curve.co[0]);
    for (int i = 0; i < curve.co_num; i++) {
      const float x = curve.co[i * 3];
      const float y = curve.co[i * 3 + 1];
      const float z = curve.co[i * 3 + 2];
      const float radius = sqrtf(x * x + y * y);
      r_min = std::min(r_min, radius);
      r_max = std::max(r_max, radius);
      z_sum += z;
      const float ang = atan2f(y, x);
      float step = ang - prev;
      if (step > float(M_PI)) {
        step -= float(2.0 * M_PI);
      }
      if (step < float(-M_PI)) {
        step += float(2.0 * M_PI);
      }
      if (i > 0) {
        sweep += step;
      }
      prev = ang;
    }
    const float radius = 0.5f * (r_min + r_max);
    if (r_max - r_min > std::max(0.05f, 0.02f * radius) || fabsf(sweep) < 4.0f) {
      continue;
    }
    const float tol = std::max(0.05f, 0.05f * std::max(outer - inner, 1.0e-4f));
    if (fabsf(radius - outer) > tol && fabsf(radius - inner) > tol) {
      continue;
    }
    seams.append({curve.coedge_a, curve.coedge_b, radius, z_sum / float(curve.co_num)});
  }
  for (const bool want_outer : {true, false}) {
    float z_lo = 1.0e30f;
    float z_hi = -1.0e30f;
    bool any = false;
    for (const Seam &seam : seams) {
      const bool outer_r = fabsf(seam.radius - outer) <= fabsf(seam.radius - inner);
      if (outer_r != want_outer) {
        continue;
      }
      any = true;
      z_lo = std::min(z_lo, seam.z);
      z_hi = std::max(z_hi, seam.z);
    }
    if (!any) {
      continue;
    }
    for (const Seam &seam : seams) {
      const bool outer_r = fabsf(seam.radius - outer) <= fabsf(seam.radius - inner);
      if (outer_r != want_outer) {
        continue;
      }
      const bool top = fabsf(seam.z - z_hi) <= fabsf(seam.z - z_lo);
      const int key = want_outer ? (top ? 1 : 2) : (top ? 3 : 4);
      ring_tag_one(cu, seam.edge_a, key);
      ring_tag_one(cu, seam.edge_b, key);
    }
  }
}

/**
 * Name the faces of the band by what they are, in the order the band adds them: key 11 the outer
 * wall, 12 the inner wall, 13 the top, 14 the bottom, 15 to 18 the faces of the hollow in the
 * same order. A pattern flowed onto the outer wall finds it again after the band is rebuilt at
 * another size; the face ids do not survive that.
 */
static void ring_tag_faces(Curve *cu)
{
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const int slot = face.nu_index % 4;
    CurveSheetTag *row = MEM_callocN<CurveSheetTag>("RingFace");
    row->elem_id = face.face_id;
    row->elem_kind = CU_SHEET_TAG_FACE;
    row->role = (slot == 2) ? CU_SHEET_ROLE_CAP_END :
                (slot == 3) ? CU_SHEET_ROLE_CAP_START :
                              CU_SHEET_ROLE_WALL;
    row->source_kind = CU_SHEET_SRC_PRIMITIVE;
    row->source_key = 11 + face.nu_index;
    BLI_addtail(&cu->sheet_tags, row);
  }
}

/** Height of the face edge. `shank` is the width opposite the face; zero keeps `width`. */
static float ring_taper_z(const float x, const float y, const float width, const float shank)
{
  if (shank <= 1.0e-6f) {
    return width;
  }
  const float c = cosf(atan2f(y, x));
  return shank + (width - shank) * (0.5f * (c + 1.0f));
}

/**
 * A ruled face between two circles. Same weights as #k_cylinder_nurb, so the edges sew.
 * `taper_mask` bit 0 and bit 1 choose which row follows the face-to-shank width.
 */
static Nurb *ring_band_face(const float3 &origin,
                            const float3 &axis,
                            const float3 &side,
                            const float3 &side_b,
                            const float radius0,
                            const float height0,
                            const float radius1,
                            const float height1,
                            const float3 &aim,
                            const float width = 0.0f,
                            const float shank = 0.0f,
                            const int taper_mask = 0)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 8;
  nu->pntsv = 2;
  nu->orderu = 3;
  nu->orderv = 2;
  nu->resolu = 8;
  nu->resolv = 4;
  nu->flag = CU_SMOOTH;
  nu->flagu = eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  nu->flagv = CU_NURB_ENDPOINT;
  nu->bp = MEM_calloc_arrayN<BPoint>(16, __func__);
  const float radius[2] = {radius0, radius1};
  const float height[2] = {height0, height1};
  for (int v = 0; v < 2; v++) {
    for (int u = 0; u < 8; u++) {
      BPoint &bp = nu->bp[u + v * 8];
      const float3 radial = side * k_nurb_circle[u][0] + side_b * k_nurb_circle[u][1];
      float z = height[v];
      if (shank > 1.0e-6f && (taper_mask & (1 << v)) != 0) {
        z = height[v] + (ring_taper_z(radial.x, radial.y, width, shank) - width);
      }
      const float3 p = origin + axis * z + radial * radius[v];
      copy_v3_v3(bp.vec, p);
      bp.vec[3] = (u & 1) ? 0.70710678118f : 1.0f;
    }
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  k_aim_nurb(nu, aim);
  return nu;
}

static Object *ring_stone_path(Object *host)
{
  if (host == nullptr || host->data == nullptr) {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(host->data);
  for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    if (step.type != CU_HIST_SHEET_STONES) {
      continue;
    }
    for (CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
      return in.ob;
    }
  }
  return nullptr;
}

/** Move every control point of `ob` out from the Z axis by `delta`, so a free curve stays on the wall. */
static void ring_grow_radial(Object *ob, const float delta)
{
  if (ob == nullptr || ob->data == nullptr || fabsf(delta) < 1.0e-8f) {
    return;
  }
  float world[4][4];
  float inv[4][4];
  BKE_object_to_mat4(ob, world);
  if (!invert_m4_m4(inv, world)) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const float3 axis(0.0f, 0.0f, 1.0f);
  for (Nurb &nu : cu->nurb) {
    BPoint *bp = nu.bp;
    const int count = (bp != nullptr) ? nu.pntsu * std::max(int(nu.pntsv), 1) : 0;
    for (int i = 0; i < count; i++) {
      float p[3];
      copy_v3_v3(p, bp[i].vec);
      mul_m4_v3(world, p);
      const float along = p[2];
      float3 radial(p[0], p[1], 0.0f);
      const float r = math::length(radial);
      if (r > 1.0e-6f) {
        radial = radial * ((r + delta) / r);
      }
      const float3 moved = axis * along + radial;
      copy_v3_v3(p, moved);
      mul_m4_v3(inv, p);
      copy_v3_v3(bp[i].vec, p);
    }
  }
}

/** Grow the circle's radius by `delta`, keeping its center and plane. */
static bool ring_grow_circle(Object *ob, const float delta)
{
  float3 center, axis, side;
  float radius = 0.0f;
  if (!ring_circle_world(ob, center, axis, side, radius) || radius < 1.0e-6f) {
    return false;
  }
  const float factor = (radius + delta) / radius;
  if (factor < 1.0e-4f) {
    return false;
  }
  float world[4][4];
  float inv[4][4];
  BKE_object_to_mat4(ob, world);
  if (!invert_m4_m4(inv, world)) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *nu = static_cast<Nurb *>(cu->nurb.first());
  if (nu == nullptr || nu->bp == nullptr) {
    return false;
  }
  const int count = nu->pntsu * std::max(int(nu->pntsv), 1);
  for (int i = 0; i < count; i++) {
    float p[3];
    copy_v3_v3(p, nu->bp[i].vec);
    mul_m4_v3(world, p);
    const float3 rel = float3(p) - center;
    const float along = math::dot(rel, axis);
    const float3 radial = rel - axis * along;
    const float3 moved = center + axis * along + radial * factor;
    copy_v3_v3(p, moved);
    mul_m4_v3(inv, p);
    copy_v3_v3(nu->bp[i].vec, p);
  }
  return true;
}

/**
 * Replace the body with an annular band. Axis is Z, the inner radius sits on that axis.
 * A stone circle already recorded on this body grows by the same amount as the inner radius,
 * so the seats stay on the metal and keep their arc spacing.
 */
int sheet_ring_apply(Object *ob,
                            const float inner,
                            const float thickness,
                            const float width,
                            const char **r_msg,
                            const float shank,
                            const float cavity)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || inner < 1.0e-4f ||
      thickness < 1.0e-4f || width < 1.0e-4f)
  {
    *r_msg = "A ring needs an inner radius, a wall thickness and a width";
    return -1;
  }
  if (cavity > 1.0e-6f && (cavity * 2.0f >= thickness - 1.0e-4f || cavity * 2.0f >= width - 1.0e-4f)) {
    *r_msg = "The hollow wall does not fit inside the band";
    return -1;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  float previous = inner;
  const bool had_inner = ring_id_float_get(&cu->id, "ring_inner", previous);
  BKE_curve_sheet_clear(cu);
  BKE_nurbList_free(&cu->nurb);
  const float3 origin(0.0f);
  const float3 axis(0.0f, 0.0f, 1.0f);
  const float3 side(1.0f, 0.0f, 0.0f);
  const float3 side_b = math::cross(axis, side);
  const float outer = inner + thickness;
  const bool tapered = shank > 1.0e-6f;
  const int top_row = tapered ? 2 : 0;
  const int both_rows = tapered ? 3 : 0;
  /* The first corner of this point order sits on -side_b, and its unflipped normal is +side_b.
   * The outer wall points away from the axis. The inner wall points into the hole. */
  Nurb *outer_wall = ring_band_face(
      origin, axis, side, side_b, outer, 0.0f, outer, width, -side_b, width, shank, top_row);
  Nurb *inner_wall = ring_band_face(
      origin, axis, side, side_b, inner, 0.0f, inner, width, side_b, width, shank, top_row);
  Nurb *top = ring_band_face(
      origin, axis, side, side_b, inner, width, outer, width, axis, width, shank, both_rows);
  Nurb *bottom = ring_band_face(
      origin, axis, side, side_b, inner, 0.0f, outer, 0.0f, -axis, width, shank, 0);
  Nurb *void_outer = nullptr;
  Nurb *void_inner = nullptr;
  Nurb *void_top = nullptr;
  Nurb *void_bottom = nullptr;
  if (cavity > 1.0e-6f) {
    const float vr0 = inner + cavity;
    const float vr1 = outer - cavity;
    const float vz0 = cavity;
    const float vz1 = width - cavity;
    /* The void's faces point into the empty, out of the metal. */
    void_outer = ring_band_face(
        origin, axis, side, side_b, vr1, vz0, vr1, vz1, side_b, width, shank, top_row);
    void_inner = ring_band_face(
        origin, axis, side, side_b, vr0, vz0, vr0, vz1, -side_b, width, shank, top_row);
    void_top = ring_band_face(
        origin, axis, side, side_b, vr0, vz1, vr1, vz1, -axis, width, shank, both_rows);
    void_bottom = ring_band_face(
        origin, axis, side, side_b, vr0, vz0, vr1, vz0, axis, width, shank, 0);
  }
  if (outer_wall == nullptr || inner_wall == nullptr || top == nullptr || bottom == nullptr ||
      (cavity > 1.0e-6f &&
       (void_outer == nullptr || void_inner == nullptr || void_top == nullptr || void_bottom == nullptr)))
  {
    if (outer_wall != nullptr) {
      BKE_nurb_free(outer_wall);
    }
    if (inner_wall != nullptr) {
      BKE_nurb_free(inner_wall);
    }
    if (top != nullptr) {
      BKE_nurb_free(top);
    }
    if (bottom != nullptr) {
      BKE_nurb_free(bottom);
    }
    if (void_outer != nullptr) {
      BKE_nurb_free(void_outer);
    }
    if (void_inner != nullptr) {
      BKE_nurb_free(void_inner);
    }
    if (void_top != nullptr) {
      BKE_nurb_free(void_top);
    }
    if (void_bottom != nullptr) {
      BKE_nurb_free(void_bottom);
    }
    *r_msg = "The ring band could not be built";
    return -1;
  }
  BLI_addtail(&cu->nurb, outer_wall);
  BLI_addtail(&cu->nurb, inner_wall);
  BLI_addtail(&cu->nurb, top);
  BLI_addtail(&cu->nurb, bottom);
  if (void_outer != nullptr) {
    BLI_addtail(&cu->nurb, void_outer);
    BLI_addtail(&cu->nurb, void_inner);
    BLI_addtail(&cu->nurb, void_top);
    BLI_addtail(&cu->nurb, void_bottom);
  }
  sheet_rebuild(ob);
  cu = id_cast<Curve *>(ob->data);
  SheetMass mass;
  if (sheet_mass_compute(cu, mass) && mass.volume < 0.0) {
    for (Nurb &nu : cu->nurb) {
      flip_face_nurb(&nu);
    }
    BKE_curve_sheet_clear(cu);
    sheet_rebuild(ob);
    cu = id_cast<Curve *>(ob->data);
  }
  sheet_assign_kind(cu);
  /* The old faces were freed above. Start the audit at this band, or the next boolean
   * reports every previous id as vanished. */
  ed_sheet_delta_reset(cu);
  /* The four circles keep a stable source, so a fillet recorded on one is found again after
   * the band is rebuilt. The edge ids themselves do not survive that rebuild. */
  ring_tag_seams(cu, inner, outer);
  ring_tag_faces(cu);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    *r_msg = "The ring band did not close";
    return -1;
  }
  if (had_inner && std::fabs(inner - previous) > 1.0e-6f) {
    Object *path = ring_stone_path(ob);
    if (path != nullptr && !ring_grow_circle(path, inner - previous)) {
      ring_grow_radial(path, inner - previous);
    }
  }
  ring_id_float(&cu->id, "ring_inner", inner);
  ring_id_float(&cu->id, "ring_width", width);
  ring_id_float(&cu->id, "ring_thickness", thickness);
  ring_id_float(&cu->id, "ring_shank", shank);
  float gap = 0.0f;
  float spacing = 0.0f;
  for (const CurveHistStep &step : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    if (step.type == CU_HIST_SHEET_STONES) {
      const float diameter = (step.flag & CU_HIST_DIM_RADIUS) ? step.dim_radius : step.param_radius;
      gap = step.param_angle;
      spacing = diameter + std::max(gap, 0.0f);
    }
  }
  ring_note_report(cu, gap, spacing);
  *r_msg = "Built the ring";
  return 1;
}

namespace sheet_op {

/** `body` becomes the band of `p` (#sheet_ring_apply). On failure the body is as it was. */
RingParams ring_params_from_step(const CurveHistStep &step,
                                 const float inner,
                                 const float thickness)
{
  RingParams p;
  p.inner = inner;
  p.thickness = thickness;
  p.width = step.param_angle;
  /* Shank width and hollow-wall thickness; zero keeps a constant solid band. */
  p.shank = step.patch_tension;
  p.cavity = step.patch_tol_g0;
  return p;
}

Result ring(Body &body, const RingParams &p, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *msg = "Ring failed";
  r.ok = sheet_ring_apply(host, p.inner, p.thickness, p.width, &msg, p.shank, p.cavity) >= 0;
  if (!r.ok) {
    r.why = msg;
  }
  call.finish(r);
  return r;
}
}  // namespace sheet_op

static float3 ring_to_local(Object *host, const float3 &world, float3 *r_dir)
{
  float mat[4][4];
  float inv[4][4];
  BKE_object_to_mat4(host, mat);
  if (!invert_m4_m4(inv, mat)) {
    unit_m4(inv);
  }
  float p[3];
  copy_v3_v3(p, world);
  mul_m4_v3(inv, p);
  if (r_dir != nullptr) {
    float d[3];
    copy_v3_v3(d, *r_dir);
    mul_mat3_m4_v3(inv, d);
    if (len_v3(d) > 1.0e-8f) {
      normalize_v3(d);
    }
    copy_v3_v3(*r_dir, d);
  }
  return float3(p);
}

/** A tapered claw. The base circle is `c0`/`r0`, the tip is `c1`/`r1`, leaning over the stone. */
static Object *jewel_claw(const float3 &c0, const float r0, const float3 &c1, const float r1)
{
  float3 axis = c1 - c0;
  const float h = math::length(axis);
  if (h < 1.0e-5f || r0 < 1.0e-5f) {
    return nullptr;
  }
  axis = axis / h;
  float3 side = math::cross(axis, float3(0.0f, 0.0f, 1.0f));
  if (math::length_squared(side) < 1.0e-8f) {
    side = math::cross(axis, float3(1.0f, 0.0f, 0.0f));
  }
  side = math::normalize(side);
  const float3 side_b = math::normalize(math::cross(axis, side));
  Object *tool = sheet_tool_surface_new("Prong");
  Curve *cu = id_cast<Curve *>(tool->data);
  Nurb *wall = MEM_callocN<Nurb>(__func__);
  wall->type = CU_NURBS;
  wall->pntsu = 8;
  wall->pntsv = 2;
  wall->orderu = 3;
  wall->orderv = 2;
  wall->resolu = 8;
  wall->resolv = 4;
  wall->flag = CU_SMOOTH;
  wall->flagu = eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  wall->flagv = CU_NURB_ENDPOINT;
  wall->bp = MEM_calloc_arrayN<BPoint>(16, __func__);
  const float3 center[2] = {c0, c1};
  const float radius[2] = {r0, r1};
  for (int v = 0; v < 2; v++) {
    for (int u = 0; u < 8; u++) {
      BPoint &bp = wall->bp[u + v * 8];
      const float3 p = center[v] + side * (k_nurb_circle[u][0] * radius[v]) +
                       side_b * (k_nurb_circle[u][1] * radius[v]);
      copy_v3_v3(bp.vec, p);
      bp.vec[3] = (u & 1) ? 0.70710678118f : 1.0f;
    }
  }
  BKE_nurb_knot_calc_u(wall);
  BKE_nurb_knot_calc_v(wall);
  k_aim_nurb(wall, side);
  Nurb *cap0 = k_cylinder_nurb(c0, axis, side, side_b, r0, 0.0f, 0.0f, true, -axis);
  Nurb *cap1 = k_cylinder_nurb(c1, axis, side, side_b, r1, 0.0f, 0.0f, true, axis);
  if (cap0 == nullptr || cap1 == nullptr || wall->knotsu == nullptr) {
    BKE_nurb_free(wall);
    if (cap0 != nullptr) {
      BKE_nurb_free(cap0);
    }
    if (cap1 != nullptr) {
      BKE_nurb_free(cap1);
    }
    sheet_tool_surface_free(tool);
    return nullptr;
  }
  BLI_addtail(&cu->nurb, wall);
  BLI_addtail(&cu->nurb, cap0);
  BLI_addtail(&cu->nurb, cap1);
  sheet_rebuild(tool);
  cu = id_cast<Curve *>(tool->data);
  sheet_assign_kind(cu);
  return tool;
}

/**
 * Four or six claws round the stone of `seat`, joined to `host`. \return How many joined, or -1
 * with `r_msg`. Nothing is recorded or tagged.
 */
int jewel_prongs(Object *host,
                        const JewelSeat &seat,
                        int count,
                        const float height,
                        const float thick,
                        const float lean,
                        const char **r_msg)
{
  if (!ELEM(count, 4, 6)) {
    count = 4;
  }
  const float diameter = seat.diameter;
  const float3 at = seat.at;
  float3 drill_dir = seat.drill;
  if (math::length_squared(drill_dir) < 1.0e-8f) {
    drill_dir = float3(0.0f, 0.0f, -1.0f);
  }
  drill_dir = math::normalize(drill_dir);
  float3 up;
  float3 tangent;
  float3 girdle_u;
  if (fabsf(drill_dir.z) < 0.35f) {
    up = -drill_dir;
    tangent = math::cross(float3(0.0f, 0.0f, 1.0f), up);
    if (math::length_squared(tangent) < 1.0e-8f) {
      tangent = float3(0.0f, 1.0f, 0.0f);
    }
    tangent = math::normalize(tangent);
    girdle_u = math::normalize(math::cross(up, tangent));
  }
  else {
    up = float3(0.0f, 0.0f, 1.0f);
    girdle_u = float3(at.x, at.y, 0.0f);
    if (math::length(girdle_u) < 1.0e-4f) {
      girdle_u = float3(1.0f, 0.0f, 0.0f);
    }
    girdle_u = math::normalize(girdle_u);
    tangent = math::normalize(math::cross(up, girdle_u));
  }
  const float stone_r = std::max(diameter * 0.5f, 1.0e-4f);
  /* JewelCraft seats the claw on the girdle and bends the tip over the crown.
   * A height taller than the stone is the old absolute default: use the crown instead. */
  const float crown = diameter * 0.162f;
  const float rise = (height > 1.0e-4f && height <= diameter * 1.2f) ? height : crown * 0.85f;
  const float prong_r = std::max(thick * 0.5f, diameter * 0.12f);
  /* The wire stands outside the stone. Its inner face bites the girdle by part of
   * its own thickness, the tip leans onto the crown, and the foot is in the metal
   * below the girdle, clear of the pavilion. JewelCraft and a bench prong sit the
   * same way: beside the girdle, not through the stone. */
  const float grip = std::min(prong_r * 0.40f, std::max(stone_r * 0.08f, 0.04f));
  const float shaft_r = stone_r + prong_r - grip;
  const float tip_r = std::max(stone_r * 0.62f - ((lean > 1.0e-4f) ? lean : 0.0f), stone_r * 0.40f);
  const float bury = std::clamp(prong_r * 1.4f, 0.18f, std::max(stone_r * 0.30f, 0.18f));
  int added = 0;
  for (int i = 0; i < count; i++) {
    const float ang = float(i) * float(2.0 * M_PI) / float(count);
    const float3 out = girdle_u * cosf(ang) + tangent * sinf(ang);
    const float3 base = at - up * bury + out * shaft_r;
    const float3 tip = at + up * rise + out * tip_r;
    Curve *cu = id_cast<Curve *>(host->data);
    SheetMass before;
    const bool had = sheet_mass_compute(cu, before);
    Object *tool = jewel_claw(ring_to_local(host, base, nullptr), prong_r, ring_to_local(host, tip, nullptr),
                              prong_r * 0.45f);
    if (tool == nullptr) {
      continue;
    }
    ListBaseT<Nurb> saved = {nullptr, nullptr};
    for (Nurb &nu : id_cast<Curve *>(tool->data)->nurb) {
      BLI_addtail(&saved, BKE_nurb_duplicate(&nu));
    }
    const int status = ed_sheet_boolean_tool(host, tool, 0, r_msg);
    if (status < 0) {
      /* The post is in the metal but the boolean will not sew it. Keep the post as its own
       * closed shell in this object so the added metal is still there. */
      cu = id_cast<Curve *>(host->data);
      while (Nurb *nu = static_cast<Nurb *>(BLI_pophead(&saved))) {
        BLI_addtail(&cu->nurb, nu);
      }
      sheet_rebuild(host);
      cu = id_cast<Curve *>(host->data);
      sheet_assign_kind(cu);
    }
    else {
      BKE_nurbList_free(&saved);
    }
    sheet_tool_surface_free(tool);
    cu = id_cast<Curve *>(host->data);
    SheetMass after;
    const bool grew = had && sheet_mass_compute(cu, after) && after.volume > before.volume + 1.0e-4;
    if (grew && cu->sheet_kind == CU_SHEET_KIND_SOLID) {
      added++;
    }
    else if (std::getenv("SEAT_MASS") != nullptr) {
      fprintf(stderr, "PRONG status=%d grew=%d msg=%s\n", status, grew ? 1 : 0, *r_msg);
    }
  }
  if (added == 0) {
    return -1;
  }
  *r_msg = "Added the prongs";
  return added;
}

/**
 * A thin wall round the stone of `seat`, joined to `host`. \return 1, or -1 with `r_msg`.
 * Nothing is recorded or tagged.
 */
int jewel_bezel(Object *host,
                       const JewelSeat &seat,
                       const float height,
                       const float wall,
                       const char **r_msg)
{
  const float diameter = seat.diameter;
  const float inner = std::max(diameter * 0.5f, 1.0e-4f) + 0.05f;
  const float outer = inner + std::max(wall, 1.0e-4f);
  const float3 at = seat.at;
  Object *tool = sheet_tool_surface_new("Bezel");
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  const float3 origin(at.x, at.y, at.z);
  const float3 axis(0.0f, 0.0f, 1.0f);
  const float3 side(1.0f, 0.0f, 0.0f);
  const float3 side_b(0.0f, 1.0f, 0.0f);
  Nurb *outer_wall = ring_band_face(origin, axis, side, side_b, outer, 0.0f, outer, height, -side_b);
  Nurb *inner_wall = ring_band_face(origin, axis, side, side_b, inner, 0.0f, inner, height, side_b);
  Nurb *top = ring_band_face(origin, axis, side, side_b, inner, height, outer, height, axis);
  Nurb *bottom = ring_band_face(origin, axis, side, side_b, inner, 0.0f, outer, 0.0f, -axis);
  if (outer_wall == nullptr || inner_wall == nullptr || top == nullptr || bottom == nullptr) {
    sheet_tool_surface_free(tool);
    *r_msg = "The bezel could not be built";
    return -1;
  }
  BLI_addtail(&tool_cu->nurb, outer_wall);
  BLI_addtail(&tool_cu->nurb, inner_wall);
  BLI_addtail(&tool_cu->nurb, top);
  BLI_addtail(&tool_cu->nurb, bottom);
  sheet_rebuild(tool);
  tool_cu = id_cast<Curve *>(tool->data);
  sheet_assign_kind(tool_cu);
  Curve *cu = id_cast<Curve *>(host->data);
  SheetMass before;
  const bool had = sheet_mass_compute(cu, before);
  const int status = ed_sheet_boolean_tool(host, tool, 0, r_msg);
  sheet_tool_surface_free(tool);
  cu = id_cast<Curve *>(host->data);
  SheetMass after;
  if (status < 0 || !had || !sheet_mass_compute(cu, after) || after.volume <= before.volume + 1.0e-6) {
    *r_msg = "The bezel did not join the ring";
    return -1;
  }
  *r_msg = "Added the bezel";
  return 1;
}

static Nurb *jewel_quad(const float3 &a, const float3 &b, const float3 &c, const float3 &d, const float3 &aim)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 2;
  nu->pntsv = 2;
  nu->orderu = 2;
  nu->orderv = 2;
  nu->resolu = 1;
  nu->resolv = 1;
  nu->flag = CU_SMOOTH;
  nu->flagu = CU_NURB_ENDPOINT;
  nu->flagv = CU_NURB_ENDPOINT;
  nu->bp = MEM_calloc_arrayN<BPoint>(4, __func__);
  const float3 p[4] = {a, b, d, c};
  for (int i = 0; i < 4; i++) {
    copy_v3_v3(nu->bp[i].vec, p[i]);
    nu->bp[i].vec[3] = 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  k_aim_nurb(nu, aim);
  return nu;
}

int sheet_gem_build(Object *gem, const float3 &center, const float diameter)
{
  if (gem == nullptr || gem->type != OB_SURF || gem->data == nullptr || diameter < 1.0e-4f) {
    return -1;
  }
  Curve *cu = id_cast<Curve *>(gem->data);
  BKE_curve_sheet_clear(cu);
  BKE_nurbList_free(&cu->nurb);
  const int n = 8;
  const float radius = diameter * 0.5f;
  const float table_r = diameter * 0.265f;
  const float culet_r = diameter * 0.02f;
  const float crown = diameter * 0.162f;
  const float pavilion = diameter * 0.431f;
  float3 girdle[8], table[8], culet[8];
  for (int i = 0; i < n; i++) {
    const float ang = float(i) * float(2.0 * M_PI) / float(n);
    const float c = cosf(ang);
    const float s = sinf(ang);
    girdle[i] = center + float3(c * radius, s * radius, 0.0f);
    table[i] = center + float3(c * table_r, s * table_r, crown);
    culet[i] = center + float3(c * culet_r, s * culet_r, -pavilion);
  }
  const float3 up(0.0f, 0.0f, 1.0f);
  for (int i = 0; i < n; i++) {
    const int j = (i + 1) % n;
    const float3 crown_aim = math::normalize(girdle[i] - center + up);
    const float3 pav_aim = math::normalize(girdle[i] - center - up);
    BLI_addtail(&cu->nurb, jewel_quad(girdle[i], girdle[j], table[j], table[i], crown_aim));
    BLI_addtail(&cu->nurb, jewel_quad(girdle[i], culet[i], culet[j], girdle[j], pav_aim));
  }
  const float3 table_aim = up;
  const float3 culet_aim = -up;
  BLI_addtail(&cu->nurb, jewel_quad(table[0], table[1], table[2], table[3], table_aim));
  BLI_addtail(&cu->nurb, jewel_quad(table[0], table[3], table[4], table[7], table_aim));
  BLI_addtail(&cu->nurb, jewel_quad(table[7], table[4], table[5], table[6], table_aim));
  BLI_addtail(&cu->nurb, jewel_quad(culet[0], culet[3], culet[2], culet[1], culet_aim));
  BLI_addtail(&cu->nurb, jewel_quad(culet[0], culet[7], culet[4], culet[3], culet_aim));
  BLI_addtail(&cu->nurb, jewel_quad(culet[7], culet[6], culet[5], culet[4], culet_aim));
  sheet_rebuild(gem);
  cu = id_cast<Curve *>(gem->data);
  SheetMass mass;
  if (sheet_mass_compute(cu, mass) && mass.volume < 0.0) {
    for (Nurb &nu : cu->nurb) {
      flip_face_nurb(&nu);
    }
    BKE_curve_sheet_clear(cu);
    sheet_rebuild(gem);
    cu = id_cast<Curve *>(gem->data);
  }
  sheet_assign_kind(cu);
  return cu->sheet_kind == CU_SHEET_KIND_SOLID ? 1 : -1;
}

/** The outline of `text` in the font of `font_cu` (a text curve with a font), as curves. */
static bool jewel_text_outline(const Curve &font_cu, const char *text, ListBaseT<Nurb> &r_nubase)
{
  if (font_cu.vfont == nullptr) {
    return false;
  }
  /* A copy with the text, on an object outside of Main: the font object is only read. */
  Curve *copy = id_cast<Curve *>(BKE_id_copy_ex(
      nullptr, &font_cu.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  if (copy->str != nullptr) {
    MEM_freeN(copy->str);
  }
  copy->str = BLI_strdup(text);
  copy->len = int(strlen(copy->str));
  copy->len_char32 = BLI_strlen_utf8(copy->str);
  Object *font = BKE_object_add_only_object(nullptr, OB_FONT, "Engraving");
  font->data = &copy->id;
  const bool ok = BKE_vfont_to_curve_nubase(font, FO_EDIT, &r_nubase);
  font->data = nullptr;
  BKE_id_free(nullptr, font);
  BKE_id_free(nullptr, copy);
  return ok;
}

/**
 * Cut `text`, in the font of the text curve `font_cu`, `depth` into the inner wall of the ring
 * `host`. \return How many cuts went in, or -1 with `r_msg`. Nothing is recorded or tagged.
 */
int jewel_engrave(Object *host,
                         const Curve &font_cu,
                         const char *text,
                         const float depth,
                         const char **r_msg)
{
  if (text == nullptr || text[0] == '\0') {
    *r_msg = "Engraving needs the ring and a short line of text";
    return -1;
  }
  ListBaseT<Nurb> nubase = {nullptr, nullptr};
  if (!jewel_text_outline(font_cu, text, nubase)) {
    *r_msg = "The text did not become curves";
    return -1;
  }
  float min_x = 1.0e30f, max_x = -1.0e30f, min_y = 1.0e30f, max_y = -1.0e30f;
  Vector<float3> samples;
  for (Nurb &nu : nubase) {
    if (nu.pntsu < 2) {
      continue;
    }
    const int resolu = 3;
    if (nu.bezt != nullptr && nu.pntsu >= 2) {
      const int seg = (nu.flagu & CU_NURB_CYCLIC) ? nu.pntsu : nu.pntsu - 1;
      const int it = 2;
      const int pts_per = 1 << it;
      for (int s = 0; s < seg; s++) {
        const BezTriple &a = nu.bezt[s];
        const BezTriple &b = nu.bezt[(s + 1) % nu.pntsu];
        float px[8], py[8];
        BKE_curve_forward_diff_bezier(a.vec[1][0], a.vec[2][0], b.vec[0][0], b.vec[1][0], px, it, int(sizeof(float)));
        BKE_curve_forward_diff_bezier(a.vec[1][1], a.vec[2][1], b.vec[0][1], b.vec[1][1], py, it, int(sizeof(float)));
        for (int i = 0; i < pts_per; i += 2) {
          samples.append(float3(px[i], py[i], 0.0f));
          min_x = std::min(min_x, px[i]);
          max_x = std::max(max_x, px[i]);
          min_y = std::min(min_y, py[i]);
          max_y = std::max(max_y, py[i]);
        }
      }
    }
    else if (nu.type == CU_NURBS && nu.bp != nullptr && nu.knotsu != nullptr && nu.pntsv <= 1) {
      float *points = MEM_new_array_zeroed<float>(3 * size_t(nu.pntsu) * size_t(resolu), __func__);
      BKE_nurb_makeCurve(&nu, points, nullptr, nullptr, nullptr, resolu, int(sizeof(float[3])));
      const int n = std::max(int(SEGMENTSU(&nu)) * resolu, 1);
      for (int i = 0; i < n; i += 2) {
        samples.append(float3(&points[i * 3]));
        min_x = std::min(min_x, points[i * 3]);
        max_x = std::max(max_x, points[i * 3]);
        min_y = std::min(min_y, points[i * 3 + 1]);
        max_y = std::max(max_y, points[i * 3 + 1]);
      }
      MEM_delete(points);
    }
  }
  BKE_nurbList_free(&nubase);
  if (samples.is_empty() || max_x <= min_x) {
    *r_msg = "The text has no outline";
    return -1;
  }
  Curve *host_cu = id_cast<Curve *>(host->data);
  float inner = 1.0f;
  ring_id_float_get(&host_cu->id, "ring_inner", inner);
  float width = 2.0f;
  float thickness = 1.0f;
  float shank = 0.0f;
  ring_id_float_get(&host_cu->id, "ring_width", width);
  ring_id_float_get(&host_cu->id, "ring_thickness", thickness);
  ring_id_float_get(&host_cu->id, "ring_shank", shank);
  for (const CurveHistStep &step : listbase_typed<CurveHistStep>(host_cu->hist_steps)) {
    if (step.type == CU_HIST_SHEET_RING) {
      width = step.param_angle;
      thickness = step.param_depth;
      shank = step.patch_tension;
    }
  }
  const float span = std::min(inner * 0.85f, max_x - min_x);
  const float scale = span / (max_x - min_x);
  const float back_h = ring_taper_z(-1.0f, 0.0f, width, shank);
  const float yscale = std::min(scale, (back_h * 0.62f) / std::max(max_y - min_y, 1.0e-4f));
  if (samples.size() > 20) {
    Vector<float3> kept;
    const float step = float(samples.size()) / 20.0f;
    for (int i = 0; i < 20; i++) {
      kept.append(samples[int(float(i) * step)]);
    }
    samples = kept;
  }
  const float mid_x = 0.5f * (min_x + max_x);
  const float mid_y = 0.5f * (min_y + max_y);
  /* On the inner cylinder. Small enough to stay inside the wall. */
  const float drill_r = std::clamp(back_h * 0.08f, 0.10f, 0.18f);
  const float bite = std::min(depth + 0.08f, thickness * 0.45f);
  SheetMass before;
  const bool had = sheet_mass_compute(host_cu, before);
  int cut = 0;
  for (const float3 &sample : samples) {
    const float x = (sample.x - mid_x) * scale;
    const float y = (sample.y - mid_y) * yscale;
    const float ang = float(M_PI) + x / std::max(inner, 1.0e-3f);
    const float band_h = ring_taper_z(cosf(ang), sinf(ang), width, shank);
    const float z = std::clamp(band_h * 0.5f + y, drill_r + 0.05f, std::max(band_h - drill_r - 0.05f, drill_r + 0.05f));
    const float3 radial(cosf(ang), sinf(ang), 0.0f);
    const float3 at = radial * (inner - 0.04f) + float3(0.0f, 0.0f, z);
    float3 dir = radial;
    const float3 local = ring_to_local(host, at, &dir);
    Object *tool = ring_drill_cylinder(local, dir, drill_r, bite);
    if (tool == nullptr) {
      continue;
    }
    const char *drill_msg = "Engrave drill failed";
    const int status = ed_sheet_boolean_tool(host, tool, 1, &drill_msg);
    if (cut == 0 && status < 0) {
      *r_msg = drill_msg;
    }
    sheet_tool_surface_free(tool);
    if (status >= 0) {
      cut++;
    }
    host_cu = id_cast<Curve *>(host->data);
  }
  SheetMass after;
  const bool closed = host_cu->sheet_kind == CU_SHEET_KIND_SOLID;
  const bool measured = had && sheet_mass_compute(host_cu, after);
  /* A periodic cap's mass integral can rise while the holes are really there.
   * The committed cuts and a still-closed body are the check. */
  if (cut == 0 || !closed || (measured && after.volume > before.volume + 0.5)) {
    if (cut != 0) {
      *r_msg = "The engraving did not cut a closed ring";
    }
    return -1;
  }
  *r_msg = "Cut the engraving";
  return cut;
}

namespace sheet_op {

/** Claws round the stone of `seat`, joined to `body` (#jewel_prongs). */
Result prongs(Body &body, const JewelSeat &seat, const JewelParams &p, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *msg = "Jewel step failed";
  r.ok = jewel_prongs(host, seat, p.count, p.height, p.thickness, p.lean, &msg) >= 0;
  r.why = msg;
  call.finish(r);
  return r;
}

/** A wall round the stone of `seat`, joined to `body` (#jewel_bezel). */
Result bezel(Body &body, const JewelSeat &seat, const JewelParams &p, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *msg = "Jewel step failed";
  r.ok = jewel_bezel(host, seat, p.height, p.thickness, &msg) >= 0;
  r.why = msg;
  call.finish(r);
  return r;
}

/** `body` becomes a round brilliant of `diameter` about its origin (#sheet_gem_build). */
Result gem(Body &body, const float diameter, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  r.ok = sheet_gem_build(host, float3(0.0f), diameter) >= 0;
  if (!r.ok) {
    r.why = "The brilliant did not close";
  }
  call.finish(r);
  return r;
}

/** `text` in the font of `font_cu` cut `depth` into the inner wall of `body` (#jewel_engrave). */
Result engrave(Body &body,
                      const Curve &font_cu,
                      const char *text,
                      const float depth,
                      const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *msg = "Jewel step failed";
  r.ok = jewel_engrave(host, font_cu, text, depth, &msg) >= 0;
  r.why = msg;
  call.finish(r);
  return r;
}
}  // namespace sheet_op
