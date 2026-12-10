/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * A set of faces changed in one call, each with its own parameters (A2 of
 * memo/local_ops_api_plan.md: offset, pull, taper (draft) or
 * delete. So far one kind of change per call. The faces that share their parameters go to the
 * solver of that kind together, as the operators send them; the groups run one after another in
 * one commit frame, so the call lands as a whole or leaves the body as it was. Offset distances
 * are along the outward normal, as the offset operator's.
 *
 * The pull and the draft also check here that they did what was asked (#sheet_face_edit_intent),
 * as the offset always has: the face moved along its normal by the distance, or turned by the
 * angle, and every face the edit did not ask to change stayed on its surface.
 * Part of sheet_kernel.inc; included after the solvers it sends the groups to.
 */

/**
 * The side of the plane face `face` out of the body, found as the pull finds it
 * (#sheet_pull_solid_dir_body): just off the face along the normal is outside the body. Not the
 * face's `sense`, which an imprint can leave the wrong way round.
 */
static float3 sheet_face_out_probe(Curve *cu, const CurveSheetFace *face, float3 n)
{
  Vector<int> carriers;
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const CurveSheetFace &it : cu->sheet_faces) {
    if (carriers.contains(it.nu_index)) {
      continue;
    }
    carriers.append(it.nu_index);
    const Nurb *cnu = nurb_at(cu, it.nu_index);
    for (int i = 0; cnu != nullptr && i < cnu->pntsu * cnu->pntsv; i++) {
      lo = math::min(lo, float3(cnu->bp[i].vec));
      hi = math::max(hi, float3(cnu->bp[i].vec));
    }
  }
  float inside[3];
  face_inside_point(cu, face->face_id, inside);
  const float h = std::max(math::distance(lo, hi) * 1.0e-3f, 2.0f * sheet_tol_of(cu));
  n = math::normalize(n);
  return body_contains(cu, carriers, float3(inside) + n * h) ? -n : n;
}

/** The unit normal of the plane a planar face's patch lies on, and its middle. */
static bool sheet_face_plane_now(Curve *cu, const CurveSheetFace *face, float3 &r_n, float3 &r_mid)
{
  const Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  float3 n;
  if (!is_face_nurb(nu) || !face_plane(cu, face, std::max(sheet_tol_of(cu), 1.0e-4f), n)) {
    return false;
  }
  r_n = math::normalize(n);
  float mid[3];
  sheet_face_point(nu, 0.5f, 0.5f, mid);
  r_mid = float3(mid);
  return true;
}

/**
 * Whether the edit of `intent` against the sheet `before` is the one that was asked for: each
 * planar face asked for moved along its normal by the distance or turned by the angle, and every
 * other face that was on an analytic surface is still on it, the faces tangent to those asked for
 * excepted (they go with them). A move within the face's own plane checks the face only: the
 * faces around it follow its boundary.
 */
static bool sheet_face_edit_intent(Curve *before, Curve *cu, const SheetFaceIntent &intent, const char **r_why)
{
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  const bool report = std::getenv("SHEET_LOCAL_WHY") != nullptr;
  Vector<int> with;
  k_gather_offset_faces(before, intent.faces, true, tol, with);
  bool along_normal = intent.kind == SheetFaceIntent::Kind::Tilted;
  for (const int face_id : intent.faces) {
    float requested_angle = intent.angle;
    for (const auto &[id, value] : intent.face_angles) {
      if (id == face_id) {
        requested_angle = value;
        break;
      }
    }
    const CurveSheetFace *was = face_by_id(before, face_id);
    const CurveSheetFace *now = face_by_id(cu, face_id);
    const CurveSheetCarrier *carrier = (was != nullptr) ? face_carrier(before, was) : nullptr;
    if (now == nullptr || carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE ||
        (carrier->flag & CU_SHEET_CARRIER_GUESSED) != 0)
    {
      continue;
    }
    float3 n_now, mid;
    if (!sheet_face_plane_now(cu, now, n_now, mid)) {
      *r_why = "The face is no longer flat after the edit";
      return false;
    }
    const float3 n = math::normalize(d3f(carrier->normal));
    const float3 o = d3f(carrier->origin);
    const float turn = acosf(std::clamp(fabsf(math::dot(n, n_now)), 0.0f, 1.0f));
    if (intent.kind == SheetFaceIntent::Kind::Moved) {
      const float3 dir = (math::length_squared(intent.dir) > 0.0f) ? math::normalize(intent.dir) :
                                                                       n;
      /* A pull along the normal goes out of the body by the distance, whichever way `dir` points
       * (#sheet_pull_solid_dir_body); a move within the plane leaves the plane where it is. */
      const bool normal_pull = fabsf(math::dot(dir, n)) > 0.9999f;
      along_normal |= normal_pull;
      const float3 out = sheet_face_out_probe(before, was, n);
      const float moved = math::dot(out, mid - o);
      const float want = normal_pull ? intent.distance : 0.0f;
      if (turn > 1.0e-3f || fabsf(moved - want) > tol) {
        if (report) {
          fprintf(stderr,
                  "SHEET_LOCAL_WHY op=%s face=%d turn=%g moved=%g want=%g\n",
                  intent.name,
                  face_id,
                  double(turn),
                  double(moved),
                  double(want));
        }
        *r_why = "The face did not move by the distance asked for";
        return false;
      }
    }
    else if (fabsf(turn - fabsf(requested_angle)) > 1.0e-3f) {
      if (report) {
        fprintf(stderr,
                "SHEET_LOCAL_WHY op=%s face=%d turn=%g want=%g\n",
                intent.name,
                face_id,
                double(turn),
                double(fabsf(requested_angle)));
      }
      *r_why = "The face did not turn by the angle asked for";
      return false;
    }
  }
  if (!along_normal) {
    return true;
  }
  for (const CurveSheetFace &now : cu->sheet_faces) {
    if (with.contains(now.face_id)) {
      continue;
    }
    const CurveSheetFace *was = face_by_id(before, now.face_id);
    const CurveSheetCarrier *carrier = (was != nullptr) ? face_carrier(before, was) : nullptr;
    if (carrier == nullptr || (carrier->flag & CU_SHEET_CARRIER_GUESSED) != 0) {
      continue;
    }
    const float off = k_net_off_carrier(nurb_at(cu, now.nu_index), carrier);
    if (off > tol) {
      if (report) {
        fprintf(stderr,
                "SHEET_LOCAL_WHY op=%s face=%d off its surface by %g\n",
                intent.name,
                now.face_id,
                double(off));
      }
      *r_why = "A face the edit did not ask to change left its surface";
      return false;
    }
  }
  return true;
}
