/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Start positions for the cloth, without a solve: bodice panels wrapped round
 * the torso and sleeves rolled round the arm, instead of flat copies that have
 * to bend round the body during the solve. The arm axis is data on the avatar
 * object. Positions are in the avatar's own space.
 */

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "MEM_guardedalloc.h"

#include "DNA_ID.h"
#include "DNA_object_types.h"

#include "BLI_kdopbvh.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_vector.hh"

#include "BKE_idprop.hh"

#include "GEO_garment_material.hh"
#include "GEO_garment_mesh.hh"

#include "garment_intern.hh"

namespace blender {

constexpr char GARMENT_ARM_ROOT[] = "garment_arm_root";
constexpr char GARMENT_ARM_TIP[] = "garment_arm_tip";
constexpr char GARMENT_ARM_RADIUS[] = "garment_arm_radius";
/** Room between the arm and the rolled sleeve, millimetres. */
constexpr double GARMENT_ROLL_CLEARANCE_MM = 10.0;
/** Room between the torso and a wrapped panel, millimetres. */
constexpr double GARMENT_WRAP_CLEARANCE_MM = 10.0;
/** Height between torso sections, millimetres. */
constexpr double GARMENT_WRAP_SECTION_MM = 5.0;
/** Steps over half an ellipse when turning arc length into a point. */
constexpr int GARMENT_WRAP_ARC_STEPS = 512;
/** Body triangles this close to an arm axis, in arm radii, belong to the arm. */
constexpr double GARMENT_ARM_REACH = 1.25;
/** Times one point may be pushed out before it is left where it is. */
constexpr int GARMENT_PUSH_PASSES = 4;

static bool idprop_number(const IDProperty *prop, const int index, double &r_value)
{
  if (prop == nullptr) {
    return false;
  }
  if (prop->type == IDP_ARRAY) {
    if (index < 0 || index >= prop->len) {
      return false;
    }
    switch (prop->subtype) {
      case IDP_DOUBLE:
        r_value = static_cast<const double *>(prop->data.pointer)[index];
        return true;
      case IDP_FLOAT:
        r_value = static_cast<const float *>(prop->data.pointer)[index];
        return true;
      case IDP_INT:
        r_value = static_cast<const int *>(prop->data.pointer)[index];
        return true;
      default:
        return false;
    }
  }
  if (index != 0) {
    return false;
  }
  switch (prop->type) {
    case IDP_DOUBLE:
      r_value = IDP_double_get(prop);
      return true;
    case IDP_FLOAT:
      r_value = IDP_float_get(prop);
      return true;
    case IDP_INT:
      r_value = IDP_int_get(prop);
      return true;
    default:
      return false;
  }
}

static bool idprop_point(const IDProperty *group, const char *name, double3 &r_point)
{
  const IDProperty *prop = IDP_GetPropertyFromGroup(group, name);
  if (prop == nullptr || prop->type != IDP_ARRAY || prop->len != 3) {
    return false;
  }
  return idprop_number(prop, 0, r_point.x) && idprop_number(prop, 1, r_point.y) &&
         idprop_number(prop, 2, r_point.z);
}

bool garment_arm_axis_get(const Object *avatar, GarmentArmAxis &r_axis)
{
  if (avatar == nullptr || avatar->id.properties == nullptr) {
    return false;
  }
  const IDProperty *group = avatar->id.properties;
  return idprop_point(group, GARMENT_ARM_ROOT, r_axis.root) &&
         idprop_point(group, GARMENT_ARM_TIP, r_axis.tip) &&
         idprop_number(
             IDP_GetPropertyFromGroup(group, GARMENT_ARM_RADIUS), 0, r_axis.root_radius_mm) &&
         math::distance(r_axis.root, r_axis.tip) > 1.0;
}

void garment_arm_axis_put(Object *avatar, const GarmentArmAxis &axis)
{
  IDProperty *group = IDP_EnsureProperties(&avatar->id);
  const double root[3] = {axis.root.x, axis.root.y, axis.root.z};
  const double tip[3] = {axis.tip.x, axis.tip.y, axis.tip.z};
  const double radius[1] = {axis.root_radius_mm};
  IDP_ReplaceInGroup(group,
                     bke::idprop::create(GARMENT_ARM_ROOT, Span<double>(root, 3)).release());
  IDP_ReplaceInGroup(group, bke::idprop::create(GARMENT_ARM_TIP, Span<double>(tip, 3)).release());
  IDP_ReplaceInGroup(group,
                     bke::idprop::create(GARMENT_ARM_RADIUS, Span<double>(radius, 1)).release());
}

GarmentArmAxis garment_arm_axis_mirror(const GarmentArmAxis &axis)
{
  GarmentArmAxis mirrored = axis;
  mirrored.root.x = -axis.root.x;
  mirrored.tip.x = -axis.tip.x;
  return mirrored;
}

bool garment_roll_sleeve(const GarmentArmAxis &arm,
                         const bool drawn_face_out,
                         const Span<double2> rest_mm,
                         MutableSpan<double3> r_position_m)
{
  if (rest_mm.is_empty() || rest_mm.size() != r_position_m.size()) {
    return false;
  }
  const double3 along = arm.tip - arm.root;
  if (!(math::length(along) > 1.0)) {
    return false;
  }
  const double3 axis = math::normalize(along);
  /* Up across the arm. A raised or lowered arm still has a top. */
  double3 up = double3(0.0, 0.0, 1.0) - axis * axis.z;
  if (!(math::length(up) > 1.0e-3)) {
    up = double3(0.0, -1.0, 0.0) - axis * -axis.y;
  }
  up = math::normalize(up);
  double3 back = math::cross(up, axis);
  if (back.y < 0.0) {
    back = -back;
  }

  /* The cap top is the highest pattern point. Pattern y runs down the arm from it. */
  int top = 0;
  double min_x = rest_mm[0].x;
  double max_x = rest_mm[0].x;
  for (const int i : rest_mm.index_range()) {
    if (rest_mm[i].y > rest_mm[top].y) {
      top = i;
    }
    min_x = std::min(min_x, rest_mm[i].x);
    max_x = std::max(max_x, rest_mm[i].x);
  }
  /* The widest row closes under the arm. A narrower arm keeps the clearance. */
  const double radius = std::max((max_x - min_x) / (2.0 * M_PI),
                                 arm.root_radius_mm + GARMENT_ROLL_CLEARANCE_MM);

  /* At the top the drawn face points along -sense * (back x axis). Pick the
   * sense that turns it up, away from the arm, or down when the seams ask for
   * the other face. */
  const double face_up = math::dot(math::cross(back, axis), up);
  double sense = face_up < 0.0 ? 1.0 : -1.0;
  if (!drawn_face_out) {
    sense = -sense;
  }
  for (const int i : rest_mm.index_range()) {
    const double down = rest_mm[top].y - rest_mm[i].y;
    const double angle = sense * (rest_mm[i].x - rest_mm[top].x) / radius;
    const double3 point = arm.root + axis * down +
                          radius * (std::cos(angle) * up + std::sin(angle) * back);
    r_position_m[i] = double3(geometry::GEO_garment_mm_to_m(point.x),
                              geometry::GEO_garment_mm_to_m(point.y),
                              geometry::GEO_garment_mm_to_m(point.z));
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Torso wrap
 * \{ */

static double3 to_mm(const double3 &m)
{
  return double3(geometry::GEO_garment_m_to_mm(m.x),
                 geometry::GEO_garment_m_to_mm(m.y),
                 geometry::GEO_garment_m_to_mm(m.z));
}

static double3 to_m(const double3 &mm)
{
  return double3(geometry::GEO_garment_mm_to_m(mm.x),
                 geometry::GEO_garment_mm_to_m(mm.y),
                 geometry::GEO_garment_mm_to_m(mm.z));
}

static bool on_arm(const double3 &point_mm, const GarmentArmAxis *arm)
{
  if (arm == nullptr) {
    return false;
  }
  for (const GarmentArmAxis &side : {*arm, garment_arm_axis_mirror(*arm)}) {
    const double3 along = side.tip - side.root;
    const double len_sq = math::length_squared(along);
    if (!(len_sq > 1.0)) {
      continue;
    }
    /* The wrist cap reaches a little past the tip. */
    const double t = math::dot(point_mm - side.root, along) / len_sq;
    if (t < 0.0 || t > 1.1) {
      continue;
    }
    if (math::distance(point_mm, side.root + along * t) <= GARMENT_ARM_REACH * side.root_radius_mm)
    {
      return true;
    }
  }
  return false;
}

/** Torso section: centre, half width in x, half depth in y. Millimetres. */
struct WrapSection {
  double2 centre = double2(0.0);
  double2 half = double2(0.0);
  bool found = false;
};

static double2 ellipse_point(const WrapSection &section, const double theta)
{
  return section.centre +
         double2(section.half.x * std::cos(theta), section.half.y * std::sin(theta));
}

/** Arc length of a quarter ellipse, from the front or back to the side. */
static double quarter_length(const double2 &half)
{
  double length = 0.0;
  double2 prev(0.0, -half.y);
  for (int i = 1; i <= GARMENT_WRAP_ARC_STEPS / 2; i++) {
    const double theta = -0.5 * M_PI + M_PI * double(i) / double(GARMENT_WRAP_ARC_STEPS);
    const double2 point(half.x * std::cos(theta), half.y * std::sin(theta));
    length += math::distance(prev, point);
    prev = point;
  }
  return length;
}

/**
 * Point at arc length #s from the front (or the back) of the ellipse, going
 * toward +x. Negative #s goes toward -x. Stops at the opposite end.
 */
static double2 ellipse_at_length(const WrapSection &section, const bool back, const double s)
{
  const double target = std::abs(s);
  const double start = back ? 0.5 * M_PI : -0.5 * M_PI;
  const double step = (back ? -M_PI : M_PI) / double(GARMENT_WRAP_ARC_STEPS);
  double walked = 0.0;
  double theta = start;
  double2 prev = ellipse_point(section, theta);
  for (int i = 1; i <= GARMENT_WRAP_ARC_STEPS; i++) {
    const double next_theta = start + step * double(i);
    const double2 next = ellipse_point(section, next_theta);
    const double piece = math::distance(prev, next);
    if (walked + piece >= target) {
      const double f = piece > 1.0e-12 ? (target - walked) / piece : 0.0;
      theta = theta + (next_theta - theta) * f;
      break;
    }
    walked += piece;
    theta = next_theta;
    prev = next;
  }
  double2 point = ellipse_point(section, theta);
  if (s < 0.0) {
    point.x = 2.0 * section.centre.x - point.x;
  }
  return point;
}

bool garment_wrap_panels(const Span<double3> body_m,
                         const Span<int3> body_tris,
                         const GarmentArmAxis *arm,
                         const Span<IndexRange> panels,
                         MutableSpan<double3> r_position_m)
{
  if (panels.is_empty() || body_tris.is_empty()) {
    return false;
  }
  double z_lo = DBL_MAX;
  double z_hi = -DBL_MAX;
  for (const IndexRange panel : panels) {
    for (const int i : panel) {
      const double z = geometry::GEO_garment_m_to_mm(r_position_m[i].z);
      z_lo = std::min(z_lo, z);
      z_hi = std::max(z_hi, z);
    }
  }
  if (!(z_hi >= z_lo)) {
    return false;
  }
  const int count = int(std::ceil((z_hi - z_lo) / GARMENT_WRAP_SECTION_MM)) + 1;
  Vector<WrapSection> sections(count);
  auto section_z = [&](const int k) { return z_lo + GARMENT_WRAP_SECTION_MM * double(k); };

  /* Torso sections, arms left out. */
  Vector<double2> lo(count, double2(DBL_MAX));
  Vector<double2> hi(count, double2(-DBL_MAX));
  for (const int3 &tri : body_tris) {
    const double3 p[3] = {to_mm(body_m[tri.x]), to_mm(body_m[tri.y]), to_mm(body_m[tri.z])};
    if (on_arm((p[0] + p[1] + p[2]) / 3.0, arm)) {
      continue;
    }
    const double tri_lo = std::min({p[0].z, p[1].z, p[2].z});
    const double tri_hi = std::max({p[0].z, p[1].z, p[2].z});
    const int k0 = std::max(0, int(std::ceil((tri_lo - z_lo) / GARMENT_WRAP_SECTION_MM)));
    const int k1 = std::min(count - 1, int(std::floor((tri_hi - z_lo) / GARMENT_WRAP_SECTION_MM)));
    for (int k = k0; k <= k1; k++) {
      const double z = section_z(k);
      for (int e = 0; e < 3; e++) {
        const double3 &a = p[e];
        const double3 &b = p[(e + 1) % 3];
        if ((a.z - z) * (b.z - z) > 0.0) {
          continue;
        }
        const double dz = b.z - a.z;
        const double f = std::abs(dz) > 1.0e-12 ? (z - a.z) / dz : 0.0;
        const double2 cut(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f);
        lo[k] = math::min(lo[k], cut);
        hi[k] = math::max(hi[k], cut);
        sections[k].found = true;
      }
    }
  }
  /* Panels above or below the body take the nearest section. */
  int first = -1;
  for (const int k : sections.index_range()) {
    if (sections[k].found) {
      first = first < 0 ? k : first;
      sections[k].centre = (lo[k] + hi[k]) * 0.5;
      sections[k].half = (hi[k] - lo[k]) * 0.5 + double2(GARMENT_WRAP_CLEARANCE_MM);
    }
  }
  if (first < 0) {
    return false;
  }
  for (int k = first - 1; k >= 0; k--) {
    sections[k] = sections[k + 1];
  }
  for (int k = first + 1; k < count; k++) {
    if (!sections[k].found) {
      sections[k] = sections[k - 1];
    }
  }

  /* A panel in front of the body centre starts at the front of the section. */
  double body_y = 0.0;
  for (const WrapSection &section : sections) {
    body_y += section.centre.y;
  }
  body_y /= double(count);
  Vector<bool> back(panels.size());
  Vector<double> width(count, 0.0);
  for (const int p : panels.index_range()) {
    double mean_y = 0.0;
    for (const int i : panels[p]) {
      mean_y += geometry::GEO_garment_m_to_mm(r_position_m[i].y);
    }
    back[p] = mean_y / double(std::max<int64_t>(panels[p].size(), 1)) > body_y;
    /* Placement puts the centre line at x = 0, so |x| is the distance round the body. */
    Vector<double> panel_width(count, -1.0);
    for (const int i : panels[p]) {
      const double3 point = to_mm(r_position_m[i]);
      const int k = std::clamp(
          int(std::lround((point.z - z_lo) / GARMENT_WRAP_SECTION_MM)), 0, count - 1);
      panel_width[k] = std::max(panel_width[k], std::abs(point.x));
    }
    /* Rows between mesh rows take the width of their neighbours. */
    int last = -1;
    for (int k = 0; k < count; k++) {
      if (panel_width[k] < 0.0) {
        continue;
      }
      if (last >= 0) {
        for (int g = last + 1; g < k; g++) {
          const double f = double(g - last) / double(k - last);
          panel_width[g] = panel_width[last] + (panel_width[k] - panel_width[last]) * f;
        }
      }
      last = k;
    }
    for (int k = 0; k < count; k++) {
      width[k] = std::max(width[k], panel_width[k]);
    }
  }
  /* Grow each section until the widest panel reaches the side, so equal fronts and backs meet. */
  for (int k = 0; k < count; k++) {
    const double quarter = quarter_length(sections[k].half);
    if (width[k] > quarter && quarter > 1.0e-9) {
      sections[k].half *= width[k] / quarter;
    }
  }

  for (const int p : panels.index_range()) {
    for (const int i : panels[p]) {
      const double3 point = to_mm(r_position_m[i]);
      const double f = std::clamp(
          (point.z - z_lo) / GARMENT_WRAP_SECTION_MM, 0.0, double(count - 1));
      const int k = std::min(int(f), std::max(count - 2, 0));
      const double t = count > 1 ? f - double(k) : 0.0;
      const WrapSection &a = sections[k];
      const WrapSection &b = sections[std::min(k + 1, count - 1)];
      WrapSection section;
      section.centre = a.centre + (b.centre - a.centre) * t;
      section.half = a.half + (b.half - a.half) * t;
      const double2 wrapped = ellipse_at_length(section, back[p], point.x);
      r_position_m[i] = to_m(double3(wrapped.x, wrapped.y, point.z));
    }
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Inside the body
 * \{ */

struct BodyNearest {
  Span<float3> verts;
  Span<int3> tris;
};

static void body_nearest_tri(void *userdata,
                             const int index,
                             const float co[3],
                             BVHTreeNearest *nearest)
{
  const BodyNearest &body = *static_cast<const BodyNearest *>(userdata);
  const int3 &tri = body.tris[index];
  float closest[3];
  closest_on_tri_to_point_v3(closest, co, body.verts[tri.x], body.verts[tri.y], body.verts[tri.z]);
  const float dist_sq = len_squared_v3v3(co, closest);
  if (dist_sq < nearest->dist_sq) {
    nearest->index = index;
    nearest->dist_sq = dist_sq;
    copy_v3_v3(nearest->co, closest);
    normal_tri_v3(nearest->no, body.verts[tri.x], body.verts[tri.y], body.verts[tri.z]);
  }
}

/** Body triangles in millimetres with a nearest-face tree. */
class BodySurface {
 public:
  Vector<float3> verts;
  Span<int3> tris;
  BVHTree *tree = nullptr;

  BodySurface(const Span<double3> body_m, const Span<int3> body_tris) : tris(body_tris)
  {
    verts.reserve(body_m.size());
    for (const double3 &point : body_m) {
      verts.append(float3(to_mm(point)));
    }
    tree = BLI_bvhtree_new(int(tris.size()), 0.0f, 4, 6);
    for (const int i : tris.index_range()) {
      const int3 &tri = tris[i];
      const float co[3][3] = {{verts[tri.x].x, verts[tri.x].y, verts[tri.x].z},
                              {verts[tri.y].x, verts[tri.y].y, verts[tri.y].z},
                              {verts[tri.z].x, verts[tri.z].y, verts[tri.z].z}};
      BLI_bvhtree_insert(tree, i, &co[0][0], 3);
    }
    BLI_bvhtree_balance(tree);
  }

  ~BodySurface()
  {
    BLI_bvhtree_free(tree);
  }

  /**
   * Signed distance in millimetres from the nearest body face, negative
   * inside, with that face's nearest point and outward normal. False when the
   * body has no faces.
   */
  bool nearest(const float3 &co, float &r_signed, float3 &r_point, float3 &r_normal) const
  {
    BodyNearest body{verts, tris};
    BVHTreeNearest nearest;
    nearest.index = -1;
    nearest.dist_sq = FLT_MAX;
    BLI_bvhtree_find_nearest(tree, co, &nearest, body_nearest_tri, &body);
    if (nearest.index < 0) {
      return false;
    }
    r_point = float3(nearest.co);
    r_normal = float3(nearest.no);
    /* Body faces wind outward, so a point behind its nearest face is inside. */
    r_signed = math::dot(co - r_point, r_normal);
    return true;
  }
};

int garment_count_inside(const Span<double3> body_m,
                         const Span<int3> body_tris,
                         const Span<double3> cloth_m,
                         const double depth_mm)
{
  if (body_tris.is_empty() || cloth_m.is_empty()) {
    return 0;
  }
  const BodySurface body(body_m, body_tris);
  int inside = 0;
  for (const double3 &point : cloth_m) {
    float signed_mm = 0.0f;
    float3 surface;
    float3 normal;
    if (body.nearest(float3(to_mm(point)), signed_mm, surface, normal) &&
        signed_mm < -float(depth_mm))
    {
      inside++;
    }
  }
  return inside;
}

int garment_push_outside(const Span<double3> body_m,
                         const Span<int3> body_tris,
                         MutableSpan<double3> r_cloth_m,
                         const double depth_mm,
                         const double clearance_mm)
{
  if (body_tris.is_empty() || r_cloth_m.is_empty()) {
    return 0;
  }
  const BodySurface body(body_m, body_tris);
  int moved = 0;
  for (double3 &point : r_cloth_m) {
    /* Leaving one part, such as an arm, can land in another next to it. */
    bool was_moved = false;
    for (int pass = 0; pass < GARMENT_PUSH_PASSES; pass++) {
      float signed_mm = 0.0f;
      float3 surface;
      float3 normal;
      if (!body.nearest(float3(to_mm(point)), signed_mm, surface, normal) ||
          signed_mm >= -float(depth_mm))
      {
        break;
      }
      point = to_m(double3(surface + normal * float(clearance_mm)));
      was_moved = true;
    }
    moved += was_moved ? 1 : 0;
  }
  return moved;
}

int garment_clear_initial_contacts(const Span<double3> body_m,
                                   const Span<int3> body_tris,
                                   const geometry::GEO_GarmentMesh &mesh,
                                   const double clearance_mm,
                                   MutableSpan<double3> cloth_m)
{
  if (body_tris.is_empty() || cloth_m.is_empty()) {
    return 0;
  }
  const BodySurface body(body_m, body_tris);
  Vector<double3> correction(cloth_m.size(), double3(0.0));
  Vector<int> count(cloth_m.size(), 0);
  Vector<bool> moved(cloth_m.size(), false);
  /* A triangle's corners can be outside while its interior cuts through a
   * breast or an arm root. Distribute clearance at barycentric samples back
   * to the corners, keeping the 2D reference mesh unchanged. This is only an
   * initial placement repair; exact triangle intersections are checked below. */
  for (int pass = 0; pass < 16; pass++) {
    correction.fill(double3(0.0));
    count.fill(0);
    int contacts = 0;
    for (const geometry::GEO_GarmentMeshTriangle &tri : mesh.triangles) {
      const int indices[3] = {tri.v0, tri.v1, tri.v2};
      for (int a = 0; a <= 4; a++) {
        for (int b = 0; b <= 4 - a; b++) {
          const double bary[3] = {a / 4.0, b / 4.0, (4 - a - b) / 4.0};
          const double3 point = cloth_m[indices[0]] * bary[0] + cloth_m[indices[1]] * bary[1] +
                                cloth_m[indices[2]] * bary[2];
          float sd;
          float3 surface, normal;
          if (!body.nearest(float3(to_mm(point)), sd, surface, normal) ||
              sd >= clearance_mm - 0.001)
          {
            continue;
          }
          const double denom = bary[0] * bary[0] + bary[1] * bary[1] + bary[2] * bary[2];
          const double3 shift = double3(normal) * ((clearance_mm - sd) * 0.001 / denom);
          for (int k = 0; k < 3; k++) {
            if (bary[k] > 0.0) {
              correction[indices[k]] += shift * bary[k];
              count[indices[k]]++;
            }
          }
          contacts++;
        }
      }
    }
    if (contacts == 0) {
      break;
    }
    for (const int i : cloth_m.index_range()) {
      if (count[i] > 0) {
        cloth_m[i] += correction[i] / double(count[i]);
        moved[i] = true;
      }
    }
  }
  return std::count(moved.begin(), moved.end(), true);
}

int garment_body_face_intersections(const Span<double3> body_m,
                                    const Span<int3> body_tris,
                                    const geometry::GEO_GarmentMesh &mesh,
                                    const Span<double3> cloth_m)
{
  if (body_tris.is_empty() || mesh.triangles.is_empty()) {
    return 0;
  }
  const BodySurface body(body_m, body_tris);
  Vector<float3> cloth;
  for (const double3 &point : cloth_m) {
    cloth.append(float3(to_mm(point)));
  }
  BVHTree *tree = BLI_bvhtree_new(int(mesh.triangles.size()), 0.0f, 4, 6);
  for (const int i : mesh.triangles.index_range()) {
    const geometry::GEO_GarmentMeshTriangle &tri = mesh.triangles[i];
    const float co[3][3] = {{cloth[tri.v0].x, cloth[tri.v0].y, cloth[tri.v0].z},
                            {cloth[tri.v1].x, cloth[tri.v1].y, cloth[tri.v1].z},
                            {cloth[tri.v2].x, cloth[tri.v2].y, cloth[tri.v2].z}};
    BLI_bvhtree_insert(tree, i, co[0], 3);
  }
  BLI_bvhtree_balance(tree);
  struct Query {
    const BodySurface &body;
    Span<float3> cloth;
    Span<geometry::GEO_GarmentMeshTriangle> triangles;
  } query{body, cloth, mesh.triangles};
  uint count = 0;
  BVHTreeOverlap *overlaps = BLI_bvhtree_overlap_ex(
      body.tree,
      tree,
      &count,
      [](void *userdata, const int body_index, const int cloth_index, int) {
        const Query &query = *static_cast<const Query *>(userdata);
        const int3 &body = query.body.tris[body_index];
        const geometry::GEO_GarmentMeshTriangle &cloth = query.triangles[cloth_index];
        float a[3], b[3];
        return isect_tri_tri_v3(query.body.verts[body.x],
                                query.body.verts[body.y],
                                query.body.verts[body.z],
                                query.cloth[cloth.v0],
                                query.cloth[cloth.v1],
                                query.cloth[cloth.v2],
                                a,
                                b);
      },
      &query,
      0,
      BVH_OVERLAP_RETURN_PAIRS);
  if (overlaps != nullptr) {
    MEM_freeN(overlaps);
  }
  BLI_bvhtree_free(tree);
  return int(count);
}

/** \} */

}  // namespace blender
