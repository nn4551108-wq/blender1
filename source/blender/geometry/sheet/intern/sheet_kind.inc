/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The kinds of the surfaces and curves of a sheet. Included by sheet_kernel.cc after
 * sheet_chain.inc.
 *
 * Each face lies on a #CurveSheetCarrier and each edge on a #CurveSheetCurve. Their kind
 * (plane, cylinder, line, circle, ...) is written by the modeling step that makes them. Files
 * from before carry UNKNOWN: the first fillet or pull that needs a kind recognizes it once
 * from the surface or the samples, with the test that step always used, and writes it down
 * with the GUESSED flag. From then on the kind is read, not recognized again.
 */

/* -------------------------------------------------------------------- */
/** \name Carriers
 * \{ */

float3 d3f(const double v[3])
{
  return float3(float(v[0]), float(v[1]), float(v[2]));
}

static void f3d(double r[3], const float3 &v)
{
  r[0] = double(v.x);
  r[1] = double(v.y);
  r[2] = double(v.z);
}

static CurveSheetCarrier *carrier_by_id(Curve *cu, const int carrier_id)
{
  if (carrier_id == 0) {
    return nullptr;
  }
  for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
    if (carrier.carrier_id == carrier_id) {
      return &carrier;
    }
  }
  return nullptr;
}

CurveSheetCarrier *carrier_new(Curve *cu, const int nu_index)
{
  CurveSheetCarrier *carrier = MEM_callocN<CurveSheetCarrier>("CurveSheetCarrier");
  carrier->carrier_id = sheet_id(cu);
  carrier->nu_index = nu_index;
  carrier->kind = CU_SHEET_CARRIER_UNKNOWN;
  BLI_addtail(&cu->sheet_carriers, carrier);
  return carrier;
}

bool carrier_is_analytic(const CurveSheetCarrier *carrier)
{
  return carrier != nullptr && carrier->kind >= CU_SHEET_CARRIER_PLANE &&
         carrier->kind <= CU_SHEET_CARRIER_TORUS;
}

/**
 * Carriers in step with the faces: a carrier follows its faces to another surface index, a
 * face on another surface than the rest of the faces of its carrier gets its own, a face
 * without one takes the carrier of its surface or a new UNKNOWN one, and a carrier no face
 * lies on goes.
 */
static void sheet_carriers_ensure(Curve *cu)
{
  for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
    int nu = -1;
    bool mixed = false;
    bool own = false;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.carrier_id != carrier.carrier_id) {
        continue;
      }
      own |= face.nu_index == carrier.nu_index;
      if (nu < 0) {
        nu = face.nu_index;
      }
      else {
        mixed |= nu != face.nu_index;
      }
    }
    if (nu < 0) {
      continue;
    }
    if (!own) {
      carrier.nu_index = nu;
    }
    if (mixed) {
      for (CurveSheetFace &face : cu->sheet_faces) {
        if (face.carrier_id == carrier.carrier_id && face.nu_index != carrier.nu_index) {
          face.carrier_id = 0;
        }
      }
    }
  }
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (carrier_by_id(cu, face.carrier_id) != nullptr) {
      continue;
    }
    CurveSheetCarrier *found = nullptr;
    for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
      if (carrier.nu_index == face.nu_index) {
        found = &carrier;
        break;
      }
    }
    if (found == nullptr) {
      found = carrier_new(cu, face.nu_index);
    }
    face.carrier_id = found->carrier_id;
  }
  for (CurveSheetCarrier &carrier :
       listbase_typed<CurveSheetCarrier>(cu->sheet_carriers).items_mutable())
  {
    bool used = false;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      used |= face.carrier_id == carrier.carrier_id;
    }
    if (!used) {
      sheet_unlink(cu, &cu->sheet_carriers, &carrier);
      MEM_freeN(&carrier);
    }
  }
}

/** The carrier of `face`, brought in step first when it is not the one of its surface. */
CurveSheetCarrier *face_carrier(Curve *cu, const CurveSheetFace *face)
{
  if (face == nullptr) {
    return nullptr;
  }
  CurveSheetCarrier *carrier = carrier_by_id(cu, face->carrier_id);
  if (carrier == nullptr || carrier->nu_index != face->nu_index) {
    sheet_carriers_ensure(cu);
    carrier = carrier_by_id(cu, face->carrier_id);
  }
  return carrier;
}

CurveSheetCarrier *nurb_carrier(Curve *cu, const int nu_index)
{
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      return face_carrier(cu, &face);
    }
  }
  return nullptr;
}

static void carrier_clear(CurveSheetCarrier *carrier)
{
  CurveSheetCarrier keep = *carrier;
  memset(carrier, 0, sizeof(*carrier));
  carrier->next = keep.next;
  carrier->prev = keep.prev;
  carrier->carrier_id = keep.carrier_id;
  carrier->nu_index = keep.nu_index;
}

/** The kind of `src` on `dst`, a carrier of a copy of the same surface. */
void carrier_kind_copy(CurveSheetCarrier *dst, const CurveSheetCarrier *src)
{
  CurveSheetCarrier keep = *dst;
  *dst = *src;
  dst->next = keep.next;
  dst->prev = keep.prev;
  dst->carrier_id = keep.carrier_id;
  dst->nu_index = keep.nu_index;
}

/** Normal of the #Nurb of a carrier in the middle of its domain, dU x dV. */
static bool carrier_nurb_normal(Curve *cu, const CurveSheetCarrier *carrier, float3 &r_n)
{
  const Nurb *nu = nurb_at(cu, carrier->nu_index);
  return is_face_nurb(nu) && carrier_normal_uv(nu, float2(0.5f), r_n);
}

/** The unbounded flag of the parameter direction of the #Nurb that runs along `axis`. */
static short carrier_axial_flag(Curve *cu, const CurveSheetCarrier *carrier, const float3 &axis)
{
  const Nurb *nu = nurb_at(cu, carrier->nu_index);
  if (!is_face_nurb(nu)) {
    return 0;
  }
  float3 a, b;
  sheet_face_point(nu, 0.45f, 0.5f, a);
  sheet_face_point(nu, 0.55f, 0.5f, b);
  const float3 du = b - a;
  sheet_face_point(nu, 0.5f, 0.45f, a);
  sheet_face_point(nu, 0.5f, 0.55f, b);
  const float3 dv = b - a;
  const float along_u = (math::length(du) > 1.0e-12f) ?
                            fabsf(math::dot(math::normalize(du), axis)) :
                            0.0f;
  const float along_v = (math::length(dv) > 1.0e-12f) ?
                            fabsf(math::dot(math::normalize(dv), axis)) :
                            0.0f;
  if (std::max(along_u, along_v) < 0.999f) {
    return 0;
  }
  return (along_u >= along_v) ? CU_SHEET_CARRIER_UNBOUNDED_U : CU_SHEET_CARRIER_UNBOUNDED_V;
}

void carrier_set_plane(
    Curve *cu, CurveSheetCarrier *carrier, const float3 &origin, float3 normal, const short flag)
{
  carrier_clear(carrier);
  float3 nn;
  if (carrier_nurb_normal(cu, carrier, nn) && math::dot(nn, normal) < 0.0f) {
    normal = -normal;
  }
  carrier->kind = CU_SHEET_CARRIER_PLANE;
  carrier->flag = short(flag | CU_SHEET_CARRIER_UNBOUNDED_U | CU_SHEET_CARRIER_UNBOUNDED_V);
  f3d(carrier->origin, origin);
  f3d(carrier->normal, math::normalize(normal));
  carrier->tol = sheet_tol_of(cu);
}

void carrier_set_cylinder(Curve *cu,
                                 CurveSheetCarrier *carrier,
                                 const float3 &origin,
                                 const float3 &axis,
                                 const float radius,
                                 const short flag)
{
  carrier_clear(carrier);
  const float3 a = math::normalize(axis);
  carrier->kind = CU_SHEET_CARRIER_CYLINDER;
  carrier->flag = short(flag | carrier_axial_flag(cu, carrier, a));
  f3d(carrier->origin, origin);
  f3d(carrier->axis, a);
  carrier->radius = double(radius);
  carrier->tol = sheet_tol_of(cu);
}

static void carrier_set_cone(Curve *cu,
                             CurveSheetCarrier *carrier,
                             const float3 &origin,
                             const float3 &axis,
                             const float radius,
                             const float angle,
                             const short flag)
{
  carrier_clear(carrier);
  const float3 a = math::normalize(axis);
  carrier->kind = CU_SHEET_CARRIER_CONE;
  carrier->flag = short(flag | carrier_axial_flag(cu, carrier, a));
  f3d(carrier->origin, origin);
  f3d(carrier->axis, a);
  carrier->radius = double(radius);
  carrier->angle = double(angle);
  carrier->tol = sheet_tol_of(cu);
}

static void carrier_set_sphere(
    Curve *cu, CurveSheetCarrier *carrier, const float3 &center, const float radius, const short flag)
{
  carrier_clear(carrier);
  carrier->kind = CU_SHEET_CARRIER_SPHERE;
  carrier->flag = flag;
  f3d(carrier->origin, center);
  carrier->radius = double(radius);
  carrier->tol = sheet_tol_of(cu);
}

static void carrier_set_torus(Curve *cu,
                              CurveSheetCarrier *carrier,
                              const float3 &center,
                              const float3 &axis,
                              const float major,
                              const float minor,
                              const short flag)
{
  carrier_clear(carrier);
  carrier->kind = CU_SHEET_CARRIER_TORUS;
  carrier->flag = flag;
  f3d(carrier->origin, center);
  f3d(carrier->axis, math::normalize(axis));
  carrier->radius = double(major);
  carrier->radius2 = double(minor);
  carrier->tol = sheet_tol_of(cu);
}

/**
 * The surface a circle of radius `r` around `c` sweeps when it turns around `axis` through
 * `center`, `c` in a plane through the axis: a sphere when `c` is on the axis, a torus
 * otherwise.
 */
static void carrier_set_round(Curve *cu,
                              CurveSheetCarrier *carrier,
                              const float3 &center,
                              const float3 &axis,
                              const float3 &c,
                              const float r,
                              const float tol,
                              const short flag)
{
  const float3 a = math::normalize(axis);
  const float3 on_axis = center + a * math::dot(c - center, a);
  const float major = math::distance(c, on_axis);
  if (major <= tol) {
    carrier_set_sphere(cu, carrier, on_axis, r, flag);
  }
  else {
    carrier_set_torus(cu, carrier, on_axis, a, major, r, flag);
  }
}

/**
 * The surface the line through `p` along `l` sweeps when it turns around `axis` through
 * `center`, `l` in the plane through the axis and `p`: a plane across the axis, a cylinder or
 * a cone.
 */
static void carrier_set_ruled(Curve *cu,
                              CurveSheetCarrier *carrier,
                              const float3 &center,
                              const float3 &axis,
                              const float3 &p,
                              const float3 &l,
                              const short flag)
{
  const float3 a = math::normalize(axis);
  const float3 on_axis = center + a * math::dot(p - center, a);
  const float r = math::distance(p, on_axis);
  const float3 ln = math::normalize(l);
  const float along = math::dot(ln, a);
  if (fabsf(along) < 1.0e-5f) {
    carrier_set_plane(cu, carrier, p, a, flag);
  }
  else if (fabsf(along) > 1.0f - 5.0e-7f) {
    carrier_set_cylinder(cu, carrier, on_axis, a, r, flag);
  }
  else {
    /* The radius grows by `across / along` per unit along the axis. */
    const float3 radial = (r > 1.0e-9f) ? (p - on_axis) / r : float3(0.0f);
    const float across = math::dot(ln, radial);
    carrier_set_cone(cu, carrier, on_axis, a, r, atanf(across / along), flag);
  }
}

#include "sheet_carrier_round.inc"

/** A carrier moved with its surface by `mat`. A shear or an uneven scale leaves it UNKNOWN. */
void carrier_transform(CurveSheetCarrier *carrier, const float mat[4][4])
{
  if (!carrier_is_analytic(carrier)) {
    return;
  }
  const float3 x(mat[0]), y(mat[1]), z(mat[2]);
  const float sx = math::length(x), sy = math::length(y), sz = math::length(z);
  const float s = (sx + sy + sz) / 3.0f;
  const float eps = 1.0e-5f;
  const bool similar = s > 1.0e-12f && fabsf(sx - s) <= eps * s && fabsf(sy - s) <= eps * s &&
                       fabsf(sz - s) <= eps * s && fabsf(math::dot(x, y)) <= eps * s * s &&
                       fabsf(math::dot(y, z)) <= eps * s * s &&
                       fabsf(math::dot(x, z)) <= eps * s * s;
  if (!similar) {
    carrier_clear(carrier);
    return;
  }
  float3 o = d3f(carrier->origin);
  mul_m4_v3(mat, o);
  f3d(carrier->origin, o);
  for (double *dir : {carrier->axis, carrier->normal}) {
    float3 d = d3f(dir);
    mul_mat3_m4_v3(mat, d);
    if (math::length(d) > 1.0e-12f) {
      d = math::normalize(d);
    }
    f3d(dir, d);
  }
  carrier->radius *= double(s);
  carrier->radius2 *= double(s);
  carrier->tol *= double(s);
}

/** A carrier moved by `d` with its surface. */
static void carrier_translate(CurveSheetCarrier *carrier, const float3 &d)
{
  if (carrier_is_analytic(carrier)) {
    f3d(carrier->origin, d3f(carrier->origin) + d);
  }
}

/**
 * The carrier of a surface #flip_face_nurb turned over: the normal of a plane follows the
 * normal of the surface. #flip_face_nurb runs one direction backwards and swaps none, so the
 * unbounded directions stay.
 */
void carrier_flip(CurveSheetCarrier *carrier)
{
  if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
    f3d(carrier->normal, -d3f(carrier->normal));
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Recognizing the carrier of an old file
 *
 * Each runs the test the operation needing the carrier always ran, and writes what it finds.
 * A carrier the test does not recognize stays UNKNOWN, and the operation fails as before.
 * \{ */

/** #nurb_plane. */
static void carrier_guess_plane(Curve *cu, CurveSheetCarrier *carrier, const float tol)
{
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_UNKNOWN) {
    return;
  }
  const Nurb *nu = nurb_at(cu, carrier->nu_index);
  float3 n;
  if (nurb_plane(nu, tol, n)) {
    carrier_set_plane(cu, carrier, float3(nu->bp[0].vec), n, CU_SHEET_CARRIER_GUESSED);
  }
}

/** #fillet_face_section across a straight edge along `t` through `origin`. */
static void carrier_guess_line(Curve *cu,
                               CurveSheetCarrier *carrier,
                               const float3 &t,
                               const float3 &origin,
                               const float tol)
{
  carrier_guess_plane(cu, carrier, tol);
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_UNKNOWN) {
    return;
  }
  FilletFaceSection fs;
  if (fillet_face_section(nurb_at(cu, carrier->nu_index), t, origin, tol, fs) && fs.round) {
    carrier_set_cylinder(cu, carrier, origin + fs.center, t, fs.radius, CU_SHEET_CARRIER_GUESSED);
  }
}

/** #fillet_face_section_turn around the axis of `sw`. */
static void carrier_guess_turn(Curve *cu,
                               CurveSheetCarrier *carrier,
                               const FilletSweep &sw,
                               const float tol)
{
  carrier_guess_plane(cu, carrier, tol);
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_UNKNOWN) {
    return;
  }
  FilletFaceSection fs;
  if (!fillet_face_section_turn(nurb_at(cu, carrier->nu_index), sw, tol, fs)) {
    return;
  }
  const float3 ro = sw.origin - sw.center;
  const float3 radial = ro - sw.dir * math::dot(ro, sw.dir);
  if (math::length(radial) < 1.0e-9f) {
    return;
  }
  if (fs.round) {
    /* The section circle is around `origin + center`, in the plane through the axis. */
    carrier_set_round(cu,
                      carrier,
                      sw.center,
                      sw.dir,
                      sw.origin + fs.center,
                      fs.radius,
                      tol,
                      CU_SHEET_CARRIER_GUESSED);
    return;
  }
  /* The section line through the origin, across the normal, in the plane through the axis. */
  const float3 er = math::normalize(radial);
  const float3 l = math::cross(fs.normal, math::cross(sw.dir, er));
  carrier_set_ruled(cu, carrier, sw.center, sw.dir, sw.origin, l, CU_SHEET_CARRIER_GUESSED);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Reading the section of a carrier
 * \{ */

/** Cosine two unit directions have to reach to be along each other. */
static constexpr float SHEET_COS_PARALLEL = 1.0f - 5.0e-7f;

/**
 * The carrier seen across `sw`, from its kind alone. Along a straight edge: a plane along it
 * or a cylinder around an axis along it. Around a circular edge: a plane across its axis, a
 * cylinder, cone, sphere or torus around it. False when the carrier is of another kind or
 * does not pass through the origin of the sweep; nothing is sampled. Gives what
 * #fillet_face_section and #fillet_face_section_turn give.
 */
static bool carrier_section(const CurveSheetCarrier *carrier,
                            const FilletSweep &sw,
                            const float tol,
                            FilletFaceSection &r_fs)
{
  if (!carrier_is_analytic(carrier)) {
    return false;
  }
  const float3 o = d3f(carrier->origin);
  const float3 axis = d3f(carrier->axis);
  const float3 normal = d3f(carrier->normal);
  if (!sw.turn) {
    const float3 &t = sw.dir;
    if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
      r_fs.round = false;
      r_fs.normal = normal;
      return fabsf(math::dot(normal, t)) < 1.0e-3f;
    }
    if (carrier->kind != CU_SHEET_CARRIER_CYLINDER ||
        fabsf(math::dot(axis, t)) < SHEET_COS_PARALLEL)
    {
      return false;
    }
    float3 c = o - sw.origin;
    c -= t * math::dot(c, t);
    const float radius = float(carrier->radius);
    if (fabsf(math::length(c) - radius) > 4.0f * tol) {
      return false;
    }
    r_fs.round = true;
    r_fs.center = c;
    r_fs.radius = radius;
    r_fs.normal = math::normalize(-c);
    return true;
  }
  /* Around an axis, seen in the plane through the axis and the origin of the sweep. */
  const float3 ro = sw.origin - sw.center;
  const float3 radial = ro - sw.dir * math::dot(ro, sw.dir);
  const float ro_len = math::length(radial);
  if (ro_len < 1.0e-9f) {
    return false;
  }
  const float3 er = radial / ro_len;
  auto on_axis = [&](const float3 &p) {
    const float3 d = p - sw.center;
    return math::length(d - sw.dir * math::dot(d, sw.dir)) <= tol;
  };
  switch (carrier->kind) {
    case CU_SHEET_CARRIER_PLANE: {
      if (fabsf(math::dot(normal, sw.dir)) < SHEET_COS_PARALLEL ||
          fabsf(math::dot(sw.origin - o, normal)) > tol)
      {
        return false;
      }
      r_fs.round = false;
      r_fs.normal = normal;
      return true;
    }
    case CU_SHEET_CARRIER_SPHERE: {
      if (!on_axis(o) || fabsf(math::distance(sw.origin, o) - float(carrier->radius)) > tol) {
        return false;
      }
      r_fs.round = true;
      r_fs.center = o - sw.origin;
      r_fs.radius = float(carrier->radius);
      r_fs.normal = math::normalize(-r_fs.center);
      return true;
    }
    case CU_SHEET_CARRIER_TORUS: {
      if (fabsf(math::dot(axis, sw.dir)) < SHEET_COS_PARALLEL || !on_axis(o)) {
        return false;
      }
      /* The section circle around the point at the major radius, toward the origin. */
      const float3 c = o + er * float(carrier->radius) - sw.origin;
      if (fabsf(math::length(c) - float(carrier->radius2)) > tol) {
        return false;
      }
      r_fs.round = true;
      r_fs.center = c;
      r_fs.radius = float(carrier->radius2);
      r_fs.normal = math::normalize(-c);
      return true;
    }
    case CU_SHEET_CARRIER_CYLINDER:
    case CU_SHEET_CARRIER_CONE: {
      if (fabsf(math::dot(axis, sw.dir)) < SHEET_COS_PARALLEL || !on_axis(o)) {
        return false;
      }
      const float slope = (carrier->kind == CU_SHEET_CARRIER_CONE) ?
                              tanf(float(carrier->angle)) :
                              0.0f;
      const float r_at = float(carrier->radius) + math::dot(sw.origin - o, axis) * slope;
      if (fabsf(r_at - ro_len) > tol) {
        return false;
      }
      const float3 l = math::normalize(axis + er * slope);
      r_fs.round = false;
      r_fs.normal = math::normalize(math::cross(math::cross(sw.dir, er), l));
      return true;
    }
    default:
      return false;
  }
}

/**
 * #carrier_section of the carrier of `face`. An UNKNOWN carrier is recognized first, once,
 * by the test the edge fillet always used.
 */
static bool face_section(Curve *cu,
                         const CurveSheetFace *face,
                         const FilletSweep &sw,
                         const float tol,
                         FilletFaceSection &r_fs)
{
  CurveSheetCarrier *carrier = face_carrier(cu, face);
  if (carrier == nullptr) {
    return false;
  }
  if (carrier->kind == CU_SHEET_CARRIER_UNKNOWN) {
    if (sw.turn) {
      carrier_guess_turn(cu, carrier, sw, tol);
    }
    else {
      carrier_guess_line(cu, carrier, sw.dir, sw.origin, tol);
    }
  }
  return carrier_section(carrier, sw, tol, r_fs);
}

/** The carrier of `face` is a plane: its normal. */
bool face_plane(Curve *cu, const CurveSheetFace *face, const float tol, float3 &r_normal)
{
  CurveSheetCarrier *carrier = face_carrier(cu, face);
  if (carrier == nullptr) {
    return false;
  }
  carrier_guess_plane(cu, carrier, tol);
  if (carrier->kind != CU_SHEET_CARRIER_PLANE) {
    return false;
  }
  r_normal = d3f(carrier->normal);
  return true;
}

/**
 * The carrier of `face` runs along `dir`: a plane whose normal is across it, or a cylinder
 * whose axis is along it.
 */
static bool face_runs_along(Curve *cu,
                            const CurveSheetFace *face,
                            const float3 &dir,
                            const float tol)
{
  CurveSheetCarrier *carrier = face_carrier(cu, face);
  if (carrier == nullptr) {
    return false;
  }
  if (carrier->kind == CU_SHEET_CARRIER_UNKNOWN) {
    carrier_guess_line(cu, carrier, dir, float3(0.0f), tol);
  }
  if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
    return fabsf(math::dot(d3f(carrier->normal), dir)) < 1.0e-3f;
  }
  if (carrier->kind == CU_SHEET_CARRIER_CYLINDER) {
    return fabsf(math::dot(d3f(carrier->axis), dir)) >= SHEET_COS_PARALLEL;
  }
  return false;
}

/** Distance of `p` from an analytic carrier, or -1 when the carrier is not analytic. */
float carrier_distance(const CurveSheetCarrier *carrier, const float3 &p)
{
  const float3 o = d3f(carrier->origin);
  const float3 a = d3f(carrier->axis);
  const float3 r = p - o;
  switch (carrier->kind) {
    case CU_SHEET_CARRIER_PLANE:
      return fabsf(math::dot(r, d3f(carrier->normal)));
    case CU_SHEET_CARRIER_CYLINDER:
      return fabsf(math::length(r - a * math::dot(r, a)) - float(carrier->radius));
    case CU_SHEET_CARRIER_CONE: {
      /* Distance in the plane through the axis to the line of the cone there. */
      const float h = math::dot(r, a);
      const float rr = math::length(r - a * h);
      const float ang = float(carrier->angle);
      return fabsf((rr - float(carrier->radius) - h * tanf(ang)) * cosf(ang));
    }
    case CU_SHEET_CARRIER_SPHERE:
      return fabsf(math::length(r) - float(carrier->radius));
    case CU_SHEET_CARRIER_TORUS: {
      const float h = math::dot(r, a);
      const float rr = math::length(r - a * h);
      return fabsf(std::hypot(rr - float(carrier->radius), h) - float(carrier->radius2));
    }
    default:
      return -1.0f;
  }
}

/**
 * After the #Nurb at `nu_index` was run on or cut back: an analytic carrier it no longer lies
 * on goes back to UNKNOWN, so no kind is kept that the surface does not have. Running on a
 * plane or a cylinder along a linear direction stays on it.
 */
void carrier_nurb_moved(Curve *cu, const int nu_index)
{
  const Nurb *nu = nurb_at(cu, nu_index);
  if (!is_face_nurb(nu)) {
    return;
  }
  for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
    if (carrier.nu_index != nu_index || !carrier_is_analytic(&carrier)) {
      continue;
    }
    const float tol = std::max(float(carrier.tol), sheet_tol_of(cu));
    bool on = true;
    constexpr int N = 4;
    for (int j = 0; j <= N && on; j++) {
      for (int i = 0; i <= N && on; i++) {
        float3 p;
        sheet_face_point(nu, float(i) / N, float(j) / N, p);
        on = carrier_distance(&carrier, p) <= tol;
      }
    }
    if (!on) {
      carrier_clear(&carrier);
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Curve kinds
 * \{ */

/** Where angle zero of a circle around `axis` points, and the direction a quarter turn on. */
static void circle_frame(const float3 &axis, float3 &r_x, float3 &r_y)
{
  const float3 ref = (fabsf(axis.z) > 0.9f) ? float3(1.0f, 0.0f, 0.0f) :
                                              float3(0.0f, 0.0f, 1.0f);
  r_x = math::normalize(math::cross(axis, ref));
  r_y = math::cross(axis, r_x);
}

static float circle_angle(const CurveSheetCurve *curve, const float3 &p)
{
  float3 x, y;
  circle_frame(d3f(curve->curve_dir), x, y);
  const float3 r = p - d3f(curve->curve_origin);
  return atan2f(math::dot(r, y), math::dot(r, x));
}

/** Point of a LINE or CIRCLE curve at parameter `t`. */
float3 curve_kind_point(const CurveSheetCurve *curve, const double t)
{
  const float3 o = d3f(curve->curve_origin);
  const float3 d = d3f(curve->curve_dir);
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_LINE) {
    return o + d * float(t);
  }
  float3 x, y;
  circle_frame(d, x, y);
  return o + (x * cosf(float(t)) + y * sinf(float(t))) * float(curve->curve_radius);
}

static void curve_kind_clear(CurveSheetCurve *curve)
{
  BKE_nurbList_free(&curve->geometry);
  curve->curve_kind = CU_SHEET_CURVE_KIND_UNKNOWN;
  curve->curve_flag = 0;
  f3d(curve->curve_origin, float3(0.0f));
  f3d(curve->curve_dir, float3(0.0f));
  curve->curve_radius = 0.0;
  curve->curve_t0 = curve->curve_t1 = 0.0;
  curve->curve_tol = 0.0;
  curve->support_a = curve->support_b = 0;
  f3d(curve->seed, float3(0.0f));
}

/**
 * Turn the exact curve the way the samples run and put its range on the first and the last
 * sample. Closed samples make a whole circle.
 */
static void curve_kind_range(CurveSheetCurve *curve)
{
  const int n = curve->co_num;
  if (n < 2) {
    return;
  }
  const float3 first = curve_co(curve, 0);
  const float3 last = curve_co(curve, n - 1);
  switch (curve->curve_kind) {
    case CU_SHEET_CURVE_KIND_LINE: {
      float3 d = d3f(curve->curve_dir);
      if (math::dot(last - first, d) < 0.0f) {
        d = -d;
        f3d(curve->curve_dir, d);
      }
      const float3 o = d3f(curve->curve_origin);
      curve->curve_t0 = double(math::dot(first - o, d));
      curve->curve_t1 = double(math::dot(last - o, d));
      curve->curve_flag &= ~CU_SHEET_CURVE_FLAG_CLOSED;
      break;
    }
    case CU_SHEET_CURVE_KIND_CIRCLE: {
      const bool closed = (curve->flag & CU_SHEET_CURVE_CLOSED) != 0;
      const float3 c = d3f(curve->curve_origin);
      float3 d = d3f(curve->curve_dir);
      /* An open arc turns less than a whole turn, so its middle sample tells the way. */
      const float3 mid = curve_co(curve, closed ? std::max(1, n / 4) : n / 2);
      if (math::dot(math::cross(first - c, mid - c), d) < 0.0f) {
        d = -d;
        f3d(curve->curve_dir, d);
      }
      const float a0 = circle_angle(curve, first);
      float a1 = circle_angle(curve, last);
      if (closed) {
        a1 = a0 + 2.0f * float(M_PI);
        curve->curve_flag |= CU_SHEET_CURVE_FLAG_CLOSED;
      }
      else {
        while (a1 <= a0) {
          a1 += 2.0f * float(M_PI);
        }
        curve->curve_flag &= ~CU_SHEET_CURVE_FLAG_CLOSED;
      }
      curve->curve_t0 = double(a0);
      curve->curve_t1 = double(a1);
      break;
    }
    case CU_SHEET_CURVE_KIND_NURBS:
      if (const Nurb *nu = curve->geometry.first()) {
        const auto prepared = sheet_query::prepare_curve(*nu, float4x4::identity());
        const auto a = sheet_query::curve_closest_point(prepared, double3(first), 1.0e-7, 8192);
        const auto b = sheet_query::curve_closest_point(prepared, double3(last), 1.0e-7, 8192);
        if (a.valid && b.valid) {
          curve->curve_t0 = a.factor;
          curve->curve_t1 = (curve->flag & CU_SHEET_CURVE_CLOSED) ? a.factor + 1.0 : b.factor;
        }
      }
      ATTR_FALLTHROUGH;
    case CU_SHEET_CURVE_KIND_INTERSECTION:
      f3d(curve->seed, curve_co(curve, n / 2));
      break;
    default:
      break;
  }
}

static void curve_set_line(CurveSheetCurve *curve,
                           const float3 &origin,
                           const float3 &dir,
                           const float tol,
                           const short flag)
{
  curve_kind_clear(curve);
  curve->curve_kind = CU_SHEET_CURVE_KIND_LINE;
  curve->curve_flag = flag;
  f3d(curve->curve_origin, origin);
  f3d(curve->curve_dir, math::normalize(dir));
  curve->curve_tol = double(tol);
  curve_kind_range(curve);
}

static void curve_set_circle(CurveSheetCurve *curve,
                             const float3 &center,
                             const float3 &axis,
                             const float radius,
                             const float tol,
                             const short flag)
{
  curve_kind_clear(curve);
  curve->curve_kind = CU_SHEET_CURVE_KIND_CIRCLE;
  curve->curve_flag = flag;
  f3d(curve->curve_origin, center);
  f3d(curve->curve_dir, math::normalize(axis));
  curve->curve_radius = double(radius);
  curve->curve_tol = double(tol);
  curve_kind_range(curve);
}

static void curve_set_intersection(CurveSheetCurve *curve,
                                   const int support_a,
                                   const int support_b,
                                   const float tol,
                                   const short flag)
{
  curve_kind_clear(curve);
  curve->curve_kind = CU_SHEET_CURVE_KIND_INTERSECTION;
  curve->curve_flag = flag;
  curve->support_a = support_a;
  curve->support_b = support_b;
  curve->curve_tol = double(tol);
  curve_kind_range(curve);
}

/** The kind of `src` on `dst`, a piece or a copy of the same curve. */
static void curve_kind_copy(CurveSheetCurve *dst, const CurveSheetCurve *src)
{
  if (dst == src) {
    return;
  }
  BKE_nurbList_free(&dst->geometry);
  BKE_nurbList_duplicate(&dst->geometry, &src->geometry);
  dst->curve_kind = src->curve_kind;
  dst->curve_flag = src->curve_flag;
  copy_v3_v3_db(dst->curve_origin, src->curve_origin);
  copy_v3_v3_db(dst->curve_dir, src->curve_dir);
  dst->curve_radius = src->curve_radius;
  dst->curve_t0 = src->curve_t0;
  dst->curve_t1 = src->curve_t1;
  dst->curve_tol = src->curve_tol;
  dst->support_a = src->support_a;
  dst->support_b = src->support_b;
  copy_v3_v3_db(dst->seed, src->seed);
  curve_kind_range(dst);
}

static void curve_kind_translate(CurveSheetCurve *curve, const float3 &d)
{
  for (Nurb &nu : curve->geometry) {
    for (int i = 0; i < nu.pntsu; i++) {
      add_v3_v3(nu.bp[i].vec, d);
    }
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN) {
    return;
  }
  f3d(curve->curve_origin, d3f(curve->curve_origin) + d);
  f3d(curve->seed, d3f(curve->seed) + d);
}

/** #fillet_sweep_of on `pts`, samples of the curve the way it runs. */
static bool curve_guess_sweep(Curve *cu, CurveSheetCurve *curve, const Span<float3> pts)
{
  FilletSweep sw;
  if (!fillet_sweep_of(pts, sw)) {
    return false;
  }
  const float tol = sheet_tol_of(cu);
  if (!sw.turn) {
    curve_set_line(curve, pts.first(), sw.dir, tol, CU_SHEET_CURVE_FLAG_GUESSED);
  }
  else {
    curve_set_circle(curve,
                     sw.center,
                     sw.dir,
                     math::distance(pts.first(), sw.center),
                     tol,
                     CU_SHEET_CURVE_FLAG_GUESSED);
  }
  return true;
}

/** #ring_sweep_of on the samples of a closed curve. */
static bool curve_guess_ring(Curve *cu, CurveSheetCurve *curve, const float tol)
{
  Vector<float3> pts;
  for (int i = 0; i < curve->co_num; i++) {
    pts.append(curve_co(curve, i));
  }
  FilletSweep sw;
  if (pts.is_empty() || !ring_sweep_of(pts, pts.first(), tol, sw)) {
    return false;
  }
  curve_set_circle(curve,
                   sw.center,
                   sw.dir,
                   math::distance(pts.first(), sw.center),
                   sheet_tol_of(cu),
                   CU_SHEET_CURVE_FLAG_GUESSED);
  return true;
}

/**
 * The LINE or CIRCLE where the two carriers of an INTERSECTION meet, when that follows from
 * their kinds: two planes, a plane along the axis of a cylinder, or a plane across the axis
 * of a cylinder, cone or sphere.
 */
static bool curve_from_supports(Curve *cu, CurveSheetCurve *curve)
{
  const CurveSheetCarrier *a = carrier_by_id(cu, curve->support_a);
  const CurveSheetCarrier *b = carrier_by_id(cu, curve->support_b);
  if (!carrier_is_analytic(a) || !carrier_is_analytic(b) || curve->co_num < 2) {
    return false;
  }
  if (a->kind != CU_SHEET_CARRIER_PLANE) {
    std::swap(a, b);
  }
  if (a->kind != CU_SHEET_CARRIER_PLANE) {
    return false;
  }
  const short flag = ((a->flag | b->flag) & CU_SHEET_CARRIER_GUESSED) ?
                         CU_SHEET_CURVE_FLAG_GUESSED :
                         0;
  const float tol = float(curve->curve_tol);
  const float3 n = d3f(a->normal);
  const float3 pa = d3f(a->origin);
  const float3 mid = curve_co(curve, curve->co_num / 2);
  if (b->kind == CU_SHEET_CARRIER_PLANE) {
    const float3 dir = math::cross(n, d3f(b->normal));
    if (math::length(dir) < 1.0e-6f) {
      return false;
    }
    /* The point of the line closest to the middle sample: on both planes, nearest to it. */
    const float3 nb = d3f(b->normal);
    const float3 u = math::normalize(dir);
    float m[3][3] = {{n.x, nb.x, u.x}, {n.y, nb.y, u.y}, {n.z, nb.z, u.z}};
    float inv[3][3];
    if (!invert_m3_m3(inv, m)) {
      return false;
    }
    float rhs[3] = {math::dot(n, pa), math::dot(nb, d3f(b->origin)), math::dot(u, mid)};
    float3 p;
    mul_v3_m3v3(p, inv, rhs);
    curve_set_line(curve, p, u, tol, flag);
    curve->support_a = a->carrier_id;
    curve->support_b = b->carrier_id;
    return true;
  }
  const float3 axis = d3f(b->axis);
  const float3 ob = d3f(b->origin);
  if (b->kind == CU_SHEET_CARRIER_CYLINDER && fabsf(math::dot(axis, n)) < 1.0e-5f) {
    /* A plane along the axis meets the cylinder in up to two lines along it; a tangent plane
     * in one. */
    const float h = math::dot(ob - pa, n);
    const float r = float(b->radius);
    if (fabsf(h) > r + tol) {
      return false;
    }
    const float3 foot = ob - n * h;
    const float3 across = math::normalize(math::cross(n, axis));
    const float half = sqrtf(std::max(r * r - h * h, 0.0f));
    const float3 l0 = foot + across * half;
    const float3 l1 = foot - across * half;
    auto off = [&](const float3 &p) {
      const float3 q = mid - p;
      return math::length(q - axis * math::dot(q, axis));
    };
    const int a_id = a->carrier_id, b_id = b->carrier_id;
    curve_set_line(curve, (off(l0) <= off(l1)) ? l0 : l1, axis, tol, flag);
    curve->support_a = a_id;
    curve->support_b = b_id;
    return true;
  }
  if (b->kind != CU_SHEET_CARRIER_SPHERE && fabsf(math::dot(axis, n)) < SHEET_COS_PARALLEL) {
    return false;
  }
  /* The point of the axis (or the center) in the plane, and the radius there. */
  const float3 c = ob - n * math::dot(ob - pa, n);
  float radius = 0.0f;
  switch (b->kind) {
    case CU_SHEET_CARRIER_CYLINDER:
      radius = float(b->radius);
      break;
    case CU_SHEET_CARRIER_CONE:
      radius = float(b->radius) + math::dot(c - ob, axis) * tanf(float(b->angle));
      break;
    case CU_SHEET_CARRIER_SPHERE: {
      const float h = math::distance(c, ob);
      if (h >= float(b->radius)) {
        return false;
      }
      radius = sqrtf(float(b->radius * b->radius) - h * h);
      break;
    }
    default:
      return false;
  }
  if (radius <= 0.0f) {
    return false;
  }
  const int a_id = a->carrier_id, b_id = b->carrier_id;
  curve_set_circle(curve, c, n, radius, tol, flag);
  curve->support_a = a_id;
  curve->support_b = b_id;
  return true;
}

/**
 * The direction from `p0` to `p1`, two points of the LINE `curve`: the ends of one of its
 * edges. They bound the edge exactly, where the stored direction was only measured to the
 * tolerance of the curve, so the direction is theirs. False when either is off the line.
 */
static bool line_through(
    Curve *cu, const CurveSheetCurve *curve, const float3 &p0, const float3 &p1, float3 &r_t)
{
  const float len = math::distance(p0, p1);
  if (len <= 0.0f) {
    return false;
  }
  const float3 o = d3f(curve->curve_origin);
  const float3 d = d3f(curve->curve_dir);
  const float tol = std::max(float(curve->curve_tol), sheet_tol_of(cu));
  for (const float3 &p : {p0, p1}) {
    const float3 r = p - o;
    if (math::length(r - d * math::dot(r, d)) > tol) {
      return false;
    }
  }
  r_t = (p1 - p0) / len;
  return true;
}

/**
 * The sweep along the curve of `edge`, running the coedge's way, read from the kind of the
 * curve. A curve of no kind yet is recognized once by #fillet_sweep_of, on `pts` when given
 * (its samples otherwise), and keeps what was found; one of another kind than a line or an
 * open arc fails. Origin of the sweep: the middle of the edge.
 */
static bool coedge_sweep(Curve *cu,
                         const CurveSheetEdge *edge,
                         FilletSweep &r_sw,
                         const Span<float3> pts)
{
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (curve == nullptr || curve->co_num < 2) {
    return false;
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION) {
    curve_from_supports(cu, curve);
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN) {
    Vector<float3> own;
    if (pts.is_empty()) {
      coedge_points(cu, edge, own);
    }
    else {
      own.extend(pts);
    }
    /* `own` runs the coedge's way: back to the curve's before writing the kind. */
    if (edge->reversed) {
      std::reverse(own.begin(), own.end());
    }
    if (!curve_guess_sweep(cu, curve, own)) {
      return false;
    }
  }
  const double tm = 0.5 * (curve->curve_t0 + curve->curve_t1);
  const float sign = edge->reversed ? -1.0f : 1.0f;
  switch (curve->curve_kind) {
    case CU_SHEET_CURVE_KIND_LINE: {
      /* The ends of the edge lie on the line and bound it exactly. */
      const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id);
      if (va == nullptr || vb == nullptr) {
        return false;
      }
      float3 t;
      if (!line_through(cu, curve, float3(va->co), float3(vb->co), t)) {
        return false;
      }
      r_sw.turn = false;
      r_sw.dir = t;
      r_sw.origin = (float3(va->co) + float3(vb->co)) * 0.5f;
      r_sw.center = float3(0.0f);
      return true;
    }
    case CU_SHEET_CURVE_KIND_CIRCLE:
      /* A whole circle is a ring, not a chain edge. */
      if ((curve->curve_flag & CU_SHEET_CURVE_FLAG_CLOSED) != 0) {
        return false;
      }
      r_sw.turn = true;
      r_sw.dir = d3f(curve->curve_dir) * sign;
      r_sw.center = d3f(curve->curve_origin);
      r_sw.origin = curve_kind_point(curve, tm);
      return true;
    default:
      return false;
  }
}

/**
 * The circle of a whole round edge, its axis the way `edge` runs, station zero at `origin`.
 * A curve of no kind yet is recognized once by #ring_sweep_of.
 */
static bool coedge_ring_sweep(Curve *cu,
                              const CurveSheetEdge *edge,
                              const float3 &origin,
                              const float tol,
                              FilletSweep &r_sw)
{
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (curve == nullptr) {
    return false;
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION) {
    curve_from_supports(cu, curve);
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN) {
    curve_guess_ring(cu, curve, tol);
  }
  if (curve->curve_kind != CU_SHEET_CURVE_KIND_CIRCLE ||
      (curve->curve_flag & CU_SHEET_CURVE_FLAG_CLOSED) == 0)
  {
    return false;
  }
  r_sw.turn = true;
  r_sw.center = d3f(curve->curve_origin);
  r_sw.dir = d3f(curve->curve_dir) * (edge->reversed ? -1.0f : 1.0f);
  r_sw.origin = origin;
  return true;
}

/**
 * The straight edge #sheet_fillet_one rounds, from `p0` to `p1`: its unit direction, read from
 * a LINE curve. A curve of no kind yet is recognized once, by the test that fillet always
 * made: every sample within `flat` of the chord.
 */
static bool coedge_line(Curve *cu,
                        const CurveSheetEdge *edge,
                        const float3 &p0,
                        const float3 &p1,
                        const float flat,
                        float3 &r_t)
{
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  const float len = math::distance(p0, p1);
  if (curve == nullptr || len <= 0.0f) {
    return false;
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION) {
    curve_from_supports(cu, curve);
  }
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN) {
    const float3 t = (p1 - p0) / len;
    for (int i = 0; i < curve->co_num; i++) {
      const float3 q = curve_co(curve, i) - p0;
      if (math::length(q - t * math::dot(q, t)) > flat) {
        return false;
      }
    }
    curve_set_line(curve, p0, t, sheet_tol_of(cu), CU_SHEET_CURVE_FLAG_GUESSED);
  }
  return curve->curve_kind == CU_SHEET_CURVE_KIND_LINE && line_through(cu, curve, p0, p1, r_t);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Kinds of what a step makes
 * \{ */

/**
 * A new edge between two faces on different carriers lies where the carriers meet: an
 * INTERSECTION of them, a LINE or CIRCLE when their kinds tell.
 */
void curve_set_between(Curve *cu, CurveSheetCurve *curve)
{
  const CurveSheetEdge *ea = edge_by_id(cu, curve->coedge_a);
  const CurveSheetEdge *eb = edge_by_id(cu, curve->coedge_b);
  const CurveSheetCarrier *ca = face_carrier(cu, (ea != nullptr) ? face_by_id(cu, ea->face_id) : nullptr);
  const CurveSheetCarrier *cb = face_carrier(cu, (eb != nullptr) ? face_by_id(cu, eb->face_id) : nullptr);
  if (ca == nullptr || cb == nullptr || ca == cb) {
    return;
  }
  curve_set_intersection(curve, ca->carrier_id, cb->carrier_id, sheet_tol_of(cu), 0);
  curve_from_supports(cu, curve);
}

/**
 * Where a boolean cut two bodies: every curve made from `first_id` on, with no kind yet,
 * between a face on a surface of `body_a` and one on a surface of `body_b`.
 */
void sheet_kind_cut_curves(Curve *cu,
                                  const int first_id,
                                  const Span<int> body_a,
                                  const Span<int> body_b)
{
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.curve_id < first_id || curve.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN) {
      continue;
    }
    const CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
    const CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
    if (ea == nullptr || eb == nullptr) {
      continue;
    }
    const bool across = (body_a.contains(ea->nu_index) && body_b.contains(eb->nu_index)) ||
                        (body_b.contains(ea->nu_index) && body_a.contains(eb->nu_index));
    if (across) {
      curve_set_between(cu, &curve);
    }
  }
}

/**
 * The kind of a curve joined from `a` and `b`, which ran on the same two faces: theirs when
 * they are the same curve, where the carriers meet otherwise.
 */
static void curve_kind_join(Curve *cu,
                            CurveSheetCurve *curve,
                            const CurveSheetCurve &a,
                            const CurveSheetCurve &b)
{
  const float tol = sheet_tol_of(cu);
  bool same = a.curve_kind == b.curve_kind && a.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN;
  if (same) {
    const float3 oa = d3f(a.curve_origin), ob = d3f(b.curve_origin);
    const float3 da = d3f(a.curve_dir), db = d3f(b.curve_dir);
    switch (a.curve_kind) {
      case CU_SHEET_CURVE_KIND_LINE: {
        const float3 r = ob - oa;
        same = fabsf(math::dot(da, db)) >= SHEET_COS_PARALLEL &&
               math::length(r - da * math::dot(r, da)) <= tol;
        break;
      }
      case CU_SHEET_CURVE_KIND_CIRCLE:
        same = fabsf(math::dot(da, db)) >= SHEET_COS_PARALLEL && math::distance(oa, ob) <= tol &&
               fabs(a.curve_radius - b.curve_radius) <= double(tol);
        break;
      case CU_SHEET_CURVE_KIND_INTERSECTION:
        same = (a.support_a == b.support_a && a.support_b == b.support_b) ||
               (a.support_a == b.support_b && a.support_b == b.support_a);
        break;
      case CU_SHEET_CURVE_KIND_NURBS: {
        const Nurb *na = a.geometry.first(), *nb = b.geometry.first();
        same = na != nullptr && nb != nullptr && na->pntsu == nb->pntsu &&
               na->orderu == nb->orderu && na->flagu == nb->flagu && na->bp != nullptr &&
               nb->bp != nullptr && na->knotsu != nullptr && nb->knotsu != nullptr;
        if (same) {
          for (int i = 0; i < na->pntsu; i++) {
            same &= equals_v4v4(na->bp[i].vec, nb->bp[i].vec);
          }
          for (int i = 0; i < KNOTSU(na); i++) {
            same &= na->knotsu[i] == nb->knotsu[i];
          }
        }
        break;
      }
      default:
        same = false;
        break;
    }
  }
  if (same) {
    const short flag = short((a.curve_flag | b.curve_flag) & CU_SHEET_CURVE_FLAG_GUESSED);
    curve_kind_copy(curve, &a);
    curve->curve_flag = short((curve->curve_flag & ~CU_SHEET_CURVE_FLAG_GUESSED) | flag);
  }
  else if (a.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN ||
           b.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN)
  {
    curve_set_between(cu, curve);
  }
}

/**
 * The carrier of a fillet face: the section `sec` carried along `sw`. A round section
 * (around `center`, radius `radius`) sweeps a cylinder along a straight edge and a torus or
 * sphere around a circular one; a flat section a plane, or a cylinder or cone around a
 * circular edge.
 */
static void carrier_set_fillet(Curve *cu,
                               CurveSheetCarrier *carrier,
                               const FilletSweep &sw,
                               const FilletSection &sec)
{
  const float tol = sheet_tol_of(cu);
  const float3 a = sw.origin + sec.off[0];
  const float3 b = sw.origin + sec.off[sec.count - 1];
  if (sec.count == 2) {
    if (!sw.turn) {
      carrier_set_plane(cu, carrier, a, math::cross(sw.dir, b - a), 0);
    }
    else {
      carrier_set_ruled(cu, carrier, sw.center, sw.dir, a, b - a, 0);
    }
    return;
  }
  const float3 c = sw.origin + sec.center;
  if (!sw.turn) {
    carrier_set_cylinder(cu, carrier, c, sw.dir, sec.radius, 0);
  }
  else {
    carrier_set_round(cu, carrier, sw.center, sw.dir, c, sec.radius, tol, 0);
  }
}

/** A free-form carrier, as a rolling ball fillet face is, its #Nurb within `tol` of it. */
void carrier_set_free(Curve *cu, CurveSheetCarrier *carrier, const float tol)
{
  if (carrier == nullptr) {
    return;
  }
  carrier_clear(carrier);
  carrier->kind = CU_SHEET_CARRIER_NURBS;
  carrier->tol = std::max(double(tol), double(sheet_tol_of(cu)) * 1.0e-3);
}

/** A free-form curve: where a rolling ball touches a face. Its samples are exact. */
void curve_set_free(CurveSheetCurve *curve, const float tol, const short flag)
{
  if (curve == nullptr) {
    return;
  }
  curve_kind_clear(curve);
  curve->curve_kind = CU_SHEET_CURVE_KIND_NURBS;
  curve->curve_flag = flag;
  curve->curve_tol = double(tol);
  curve_kind_range(curve);
}

/** The section of a rolling ball fillet at one station: an arc, or a line for a chamfer. */
static void curve_set_roll_section(Curve *cu,
                                   CurveSheetCurve *curve,
                                   const RollSection &rs,
                                   const bool chamfer)
{
  if (curve == nullptr) {
    return;
  }
  const float tol = sheet_tol_of(cu);
  const float3 a = f3(rs.ta), b = f3(rs.tb);
  if (chamfer) {
    curve_set_line(curve, a, b - a, tol, 0);
    return;
  }
  const float3 c = f3(rs.c);
  const float3 axis = math::cross(a - c, b - c);
  if (math::length(axis) < 1.0e-12f) {
    return;
  }
  curve_set_circle(curve, c, axis, math::distance(a, c), tol, 0);
}

/** The spring of a fillet face on the side `v` (0 or 1) of its section, along `sw`. */
static void curve_set_spring(Curve *cu,
                             CurveSheetCurve *curve,
                             const FilletSweep &sw,
                             const FilletSection &sec,
                             const float v)
{
  const float tol = sheet_tol_of(cu);
  const float3 p = sw.origin + sec.at(v);
  if (!sw.turn) {
    curve_set_line(curve, p, sw.dir, tol, 0);
    return;
  }
  const float3 c = sw.center + sw.dir * math::dot(p - sw.center, sw.dir);
  curve_set_circle(curve, c, sw.dir, math::distance(p, c), tol, 0);
}

/** The section of a fillet face at station `s` of `sw`: an arc, or a line for a chamfer. */
static void curve_set_section(Curve *cu,
                              CurveSheetCurve *curve,
                              const FilletSweep &sw,
                              const FilletSection &sec,
                              const float s)
{
  const float tol = sheet_tol_of(cu);
  const float3 a = sw.carry(sw.origin + sec.off[0], s);
  const float3 b = sw.carry(sw.origin + sec.off[sec.count - 1], s);
  if (sec.count == 2) {
    curve_set_line(curve, a, b - a, tol, 0);
    return;
  }
  const float3 c = sw.carry(sw.origin + sec.center, s);
  const float3 axis = math::cross(a - c, b - c);
  if (math::length(axis) < 1.0e-12f) {
    return;
  }
  curve_set_circle(curve, c, axis, sec.radius, tol, 0);
}

/** \} */

/**
 * The kind of a wall of an extrude: its profile row moved along the other direction. A
 * profile that is a line makes a plane, one that is a circular arc or circle a cylinder
 * around the extrude, any other a NURBS surface. The circle is checked on the profile itself,
 * tight enough that only a real arc passes.
 */
static void carrier_set_extrusion(Curve *cu, CurveSheetCarrier *carrier, const Nurb *nu)
{
  const bool profile_u = nu->pntsv == 2 && nu->orderv == 2;
  const bool profile_v = !profile_u && nu->pntsu == 2 && nu->orderu == 2;
  carrier_clear(carrier);
  carrier->kind = CU_SHEET_CARRIER_NURBS;
  if (!profile_u && !profile_v) {
    return;
  }
  const int count = profile_u ? nu->pntsu : nu->pntsv;
  const short order = profile_u ? nu->orderu : nu->orderv;
  const bool cyclic = ((profile_u ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
  const float3 p0(nu->bp[0].vec);
  const float3 dir = float3(profile_u ? nu->bp[nu->pntsu].vec : nu->bp[1].vec) - p0;
  if (math::length(dir) < 1.0e-9f) {
    return;
  }
  if (((profile_u ? nu->flagv : nu->flagu) & CU_NURB_CYCLIC) != 0) {
    return;
  }
  /* Two rows alone do not imply an extrusion: a ruled surface can taper, twist, or carry
   * different rational laws. Only translated control points with equal weights qualify. */
  for (int i = 0; i < count; i++) {
    const BPoint &a = nu->bp[profile_u ? i : i * nu->pntsu];
    const BPoint &b = nu->bp[profile_u ? nu->pntsu + i : i * nu->pntsu + 1];
    const float tight = std::max({1.0e-6f * math::length(dir),
                                  sheet_float_noise(float3(a.vec)),
                                  sheet_float_noise(float3(b.vec))});
    if (a.vec[3] != b.vec[3] || math::distance(float3(b.vec) - float3(a.vec), dir) > tight) {
      return;
    }
  }
  auto profile_at = [&](const float s) {
    float3 p;
    sheet_face_point(nu, profile_u ? s : 0.0f, profile_u ? 0.0f : s, p);
    return p;
  };
  if (count == 2 && order == 2) {
    const float3 p1 = profile_at(1.0f);
    const float3 n = math::cross(p1 - p0, dir);
    if (math::length(n) > 1.0e-9f * math::length(p1 - p0) * math::length(dir)) {
      carrier_set_plane(cu, carrier, p0, n, 0);
    }
    return;
  }
  /* A circle through three points of the profile, then every point of it on that circle,
   * in the plane across the extrude. */
  const float3 a = profile_at(0.0f);
  const float3 b = profile_at(cyclic ? 1.0f / 3.0f : 0.5f);
  const float3 c = profile_at(cyclic ? 2.0f / 3.0f : 1.0f);
  const float3 e1 = b - a, e2 = c - a;
  const float3 w = math::cross(e1, e2);
  if (math::length_squared(w) < 1.0e-20f) {
    return;
  }
  const float3 center = a + math::cross(e2 * math::length_squared(e1) -
                                            e1 * math::length_squared(e2),
                                        w) /
                                (2.0f * math::length_squared(w));
  const float radius = math::distance(a, center);
  const float3 axis = math::normalize(dir);
  if (fabsf(math::dot(math::normalize(w), axis)) < SHEET_COS_PARALLEL) {
    return;
  }
  /* Far from the origin the stored points of a circle are off it by their rounding. */
  const float tight = std::max({1.0e-6f, 1.0e-5f * radius, sheet_float_noise(center)});
  for (int i = 0; i <= 32; i++) {
    const float3 p = profile_at(float(i) / 32.0f);
    if (fabsf(math::distance(p, center) - radius) > tight ||
        fabsf(math::dot(p - center, axis)) > tight)
    {
      return;
    }
  }
  carrier_set_cylinder(cu, carrier, center, axis, radius, 0);
}

/**
 * Say what each face and edge of an extrusion is for. The faces are the walls and the caps by the
 * position of their surface; the key of a wall is its number in the profile (a sketch uid when the
 * profile came from one, see #CU_SHEET_SRC_SKETCH, is written by the caller through the same
 * rows). An edge has one row for each face it lies between, so that "the edge between wall 2 and
 * the end cap" is the edge that has both: that is how the roles of a fillet are found again.
 */
static void sheet_tags_extrusion(Curve *cu,
                                 const int first_nu,
                                 const int wall_count,
                                 const int cap_count,
                                 const int step_id,
                                 const Span<int> wall_uids)
{
  struct FaceInfo {
    short role;
    short source_kind;
    int key;
  };
  Map<int, FaceInfo> info;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const int at = face.nu_index - first_nu;
    if (at < 0 || at >= wall_count + cap_count) {
      continue;
    }
    if (at < wall_count) {
      const bool named = at < wall_uids.size() && wall_uids[at] > 0;
      info.add(face.face_id,
               {CU_SHEET_ROLE_SIDE,
                named ? short(CU_SHEET_SRC_SKETCH) : short(CU_SHEET_SRC_PROFILE),
                named ? wall_uids[at] : at});
    }
    else {
      const int cap = at - wall_count;
      /* A cap has a negative key: -1 the start, -2 the end, so that no wall is mistaken for it. */
      info.add(face.face_id,
               {cap == 0 ? CU_SHEET_ROLE_CAP_START : CU_SHEET_ROLE_CAP_END,
                short(CU_SHEET_SRC_PROFILE),
                -(cap + 1)});
    }
  }
  if (info.is_empty()) {
    return;
  }
  auto add_row = [&](const int elem_id, const short kind, const short role, const FaceInfo &from) {
    CurveSheetTag *row = MEM_callocN<CurveSheetTag>("CurveSheetTag");
    row->elem_id = elem_id;
    row->elem_kind = kind;
    row->role = role;
    row->step_id = step_id;
    row->source_kind = from.source_kind;
    row->source_key = from.key;
    BLI_addtail(&cu->sheet_tags, row);
  };
  /* The rows of these faces and of their edges are replaced. */
  Set<int> ours;
  for (const auto item : info.items()) {
    ours.add(item.key);
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (ours.contains(edge.face_id)) {
      ours.add(edge.edge_id);
    }
  }
  for (CurveSheetTag &row : listbase_typed<CurveSheetTag>(cu->sheet_tags).items_mutable()) {
    if (ours.contains(row.elem_id)) {
      BLI_remlink(&cu->sheet_tags, &row);
      MEM_freeN(&row);
    }
  }
  for (const auto item : info.items()) {
    add_row(item.key, CU_SHEET_TAG_FACE, item.value.role, item.value);
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const FaceInfo *own = info.lookup_ptr(edge.face_id);
    if (own == nullptr) {
      continue;
    }
    const CurveSheetEdge *partner = (edge.partner_edge_id != 0) ?
                                        edge_by_id(cu, edge.partner_edge_id) :
                                        nullptr;
    const FaceInfo *other = (partner != nullptr) ? info.lookup_ptr(partner->face_id) : nullptr;
    short role = CU_SHEET_ROLE_INTERSECTION_EDGE;
    if (other != nullptr) {
      if (own->role == CU_SHEET_ROLE_SIDE && other->role == CU_SHEET_ROLE_SIDE) {
        role = CU_SHEET_ROLE_LATERAL_EDGE;
      }
      else if (own->role != CU_SHEET_ROLE_SIDE) {
        role = own->role;
      }
      else {
        role = other->role;
      }
    }
    add_row(edge.edge_id, CU_SHEET_TAG_EDGE, role, *own);
    if (other != nullptr) {
      add_row(edge.edge_id, CU_SHEET_TAG_EDGE, role, *other);
    }
  }
  /* A corner takes the sources of an edge that ends there. The epoch closed before these rows
   * existed, so the vertices were left unnamed. */
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (!ours.contains(edge.edge_id)) {
      continue;
    }
    Vector<const CurveSheetTag *> edge_rows;
    for (const CurveSheetTag &row : cu->sheet_tags) {
      if (row.elem_id == edge.edge_id && (row.source_kind != 0 || row.source_key != 0)) {
        edge_rows.append(&row);
      }
    }
    if (edge_rows.is_empty()) {
      continue;
    }
    for (const int vert : {edge.vert_a_id, edge.vert_b_id}) {
      if (vert == 0) {
        continue;
      }
      bool sourced = false;
      for (const CurveSheetTag &row : cu->sheet_tags) {
        if (row.elem_id == vert && (row.source_kind != 0 || row.source_key != 0)) {
          sourced = true;
          break;
        }
      }
      if (sourced) {
        continue;
      }
      for (CurveSheetTag &row : listbase_typed<CurveSheetTag>(cu->sheet_tags).items_mutable()) {
        if (row.elem_id == vert && row.source_kind == 0 && row.source_key == 0) {
          BLI_remlink(&cu->sheet_tags, &row);
          MEM_freeN(&row);
        }
      }
      for (const CurveSheetTag *from : edge_rows) {
        CurveSheetTag *row = MEM_callocN<CurveSheetTag>("CurveSheetTag");
        *row = *from;
        row->next = row->prev = nullptr;
        row->elem_id = vert;
        row->elem_kind = CU_SHEET_TAG_VERT;
        row->parent_elem = edge.edge_id;
        BLI_addtail(&cu->sheet_tags, row);
      }
    }
  }
}

void ed_sheet_note_extrusion(Object *ob,
                             const int first_nu,
                             const int wall_count,
                             const int cap_count,
                             const Span<int> wall_uids)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  /* The faces and edges are made: close their epoch so that they have rows to replace. */
  sheet_delta_stage(ob, "extrusion");
  sheet_tags_extrusion(cu, first_nu, wall_count, cap_count, 0, wall_uids);
  sheet_carriers_ensure(cu);
  const float tol = sheet_tol_of(cu);
  const int end_nu = first_nu + wall_count + cap_count;
  for (int index = first_nu; index < end_nu; index++) {
    CurveSheetCarrier *carrier = nurb_carrier(cu, index);
    const Nurb *nu = nurb_at(cu, index);
    if (carrier == nullptr || !is_face_nurb(nu)) {
      continue;
    }
    if (index < first_nu + wall_count) {
      carrier_set_extrusion(cu, carrier, nu);
      continue;
    }
    float3 n;
    if (nurb_plane(nu, tol, n)) {
      carrier_set_plane(cu, carrier, float3(nu->bp[0].vec), n, 0);
    }
  }
  /* The edges: between two walls a line along the extrude, otherwise where the carriers
   * meet. */
  auto is_wall = [&](const int nu_index) {
    return nu_index >= first_nu && nu_index < first_nu + wall_count;
  };
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    const CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
    const CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
    if (curve.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN || ea == nullptr || eb == nullptr ||
        ea->nu_index < first_nu || ea->nu_index >= end_nu || eb->nu_index < first_nu ||
        eb->nu_index >= end_nu || curve.co_num < 2)
    {
      continue;
    }
    if (is_wall(ea->nu_index) && is_wall(eb->nu_index)) {
      const Nurb *nu = nurb_at(cu, ea->nu_index);
      const bool profile_u = nu->pntsv == 2 && nu->orderv == 2;
      const float3 dir = float3(profile_u ? nu->bp[nu->pntsu].vec : nu->bp[1].vec) -
                         float3(nu->bp[0].vec);
      if (math::length(dir) > 1.0e-9f) {
        curve_set_line(&curve, curve_co(&curve, 0), dir, tol, 0);
      }
      continue;
    }
    curve_set_between(cu, &curve);
  }
}

void sheet_note_ruled_carriers(Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_carriers_ensure(cu);
  for (CurveSheetFace &face : cu->sheet_faces) {
    CurveSheetCarrier *carrier = face_carrier(cu, &face);
    if (carrier == nullptr ||
        !ELEM(carrier->kind, CU_SHEET_CARRIER_UNKNOWN, CU_SHEET_CARRIER_NURBS))
    {
      continue;
    }
    if (const Nurb *nu = nurb_at(cu, face.nu_index)) {
      carrier_set_extrusion(cu, carrier, nu);
    }
  }
}

void sheet_note_curves_after(Curve *cu, const int min_id)
{
  if (cu == nullptr) {
    return;
  }
  const float tol = sheet_tol_of(cu);
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.curve_id <= min_id || curve.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN ||
        curve.co_num < 2)
    {
      continue;
    }
    Vector<float3> pts;
    for (int i = 0; i < curve.co_num; i++) {
      pts.append(curve_co(&curve, i));
    }
    const bool noted = (curve.co_num >= 8 && curve_guess_ring(cu, &curve, tol)) ||
                       curve_guess_sweep(cu, &curve, pts);
    if (!noted || curve.curve_kind == CU_SHEET_CURVE_KIND_UNKNOWN) {
      continue;
    }
    float err = 0.0f;
    const float3 origin = d3f(curve.curve_origin);
    const float3 dir = d3f(curve.curve_dir);
    for (int i = 0; i < curve.co_num; i++) {
      const float3 p = curve_co(&curve, i);
      if (curve.curve_kind == CU_SHEET_CURVE_KIND_LINE) {
        const float3 rel = p - origin;
        err = std::max(err, math::length(rel - dir * math::dot(rel, dir)));
      }
      else if (curve.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
        const float3 rel = p - origin;
        const float3 plane = rel - dir * math::dot(rel, dir);
        err = std::max(err, fabsf(math::length(plane) - float(curve.curve_radius)));
      }
    }
    if (err <= std::max(tol * 8.0f, 1.0e-5f)) {
      curve.curve_flag = short(curve.curve_flag & ~CU_SHEET_CURVE_FLAG_GUESSED);
    }
  }
}
