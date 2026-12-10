/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * GB/T 1335 sizes for the garment body. The mesh itself is the MakeHuman hm08
 * body in garment_avatar_hm08.cc, fitted to one of these sizes and put in a T pose.
 */

#include <cstring>
#include <optional>

#include "BLI_string.hh"

#include "BKE_appdir.hh"
#include "BKE_garment.hh"

namespace blender {

static void copy_name(char *dst, const char *src, const size_t dst_size)
{
  BLI_strncpy(dst, src, dst_size);
}

GarmentAvatarSpec BKE_garment_avatar_spec(const int standard)
{
  GarmentAvatarSpec spec;
  if (standard == GARMENT_AVATAR_MEN_170_88A) {
    /* GB/T 1335.1 intermediate body 170/88A. Chest-waist drop is 14 cm, type A. */
    copy_name(spec.name, "170/88A", sizeof(spec.name));
    spec.stature_mm = 1700.0f;
    spec.cervical_z_mm = 1455.0f;
    spec.bust_z_mm = 1280.0f;
    spec.waist_z_mm = 1025.0f;
    spec.hip_z_mm = 860.0f;
    spec.crotch_z_mm = 790.0f;
    spec.knee_z_mm = 470.0f;
    spec.shoulder_width_mm = 436.0f;
    spec.neck_girth_mm = 368.0f;
    spec.bust_girth_mm = 880.0f;
    spec.waist_girth_mm = 740.0f;
    spec.hip_girth_mm = 902.0f;
    spec.upper_arm_girth_mm = 286.0f;
    spec.wrist_girth_mm = 168.0f;
    spec.arm_length_mm = 555.0f;
    spec.thigh_girth_mm = 540.0f;
    spec.knee_girth_mm = 360.0f;
    spec.ankle_girth_mm = 225.0f;
    spec.head_girth_mm = 570.0f;
    return spec;
  }
  /* GB/T 1335.2 intermediate body 160/84A. Bust-waist drop is 16 cm, type A. */
  copy_name(spec.name, "160/84A", sizeof(spec.name));
  spec.stature_mm = 1600.0f;
  spec.cervical_z_mm = 1360.0f;
  spec.bust_z_mm = 1180.0f;
  spec.waist_z_mm = 980.0f;
  spec.hip_z_mm = 800.0f;
  spec.crotch_z_mm = 730.0f;
  spec.knee_z_mm = 440.0f;
  spec.shoulder_width_mm = 396.0f;
  spec.neck_girth_mm = 336.0f;
  spec.bust_girth_mm = 840.0f;
  spec.waist_girth_mm = 680.0f;
  spec.hip_girth_mm = 900.0f;
  spec.upper_arm_girth_mm = 264.0f;
  spec.wrist_girth_mm = 152.0f;
  spec.arm_length_mm = 505.0f;
  spec.thigh_girth_mm = 520.0f;
  spec.knee_girth_mm = 340.0f;
  spec.ankle_girth_mm = 210.0f;
  spec.head_girth_mm = 540.0f;
  return spec;
}

Mesh *BKE_garment_avatar_create(const GarmentAvatarSpec &spec,
                                Vector<GarmentAvatarGirth> &r_girths,
                                bool &r_self_hit,
                                GarmentAvatarArm *r_arm,
                                Vector<GarmentAvatarPoint> *r_points)
{
  const std::optional<std::string> dir = BKE_appdir_folder_id(BLENDER_DATAFILES, "garment/hm08");
  if (!dir) {
    return nullptr;
  }
  return BKE_garment_avatar_create_from_dir(
      dir->c_str(), spec, r_girths, r_self_hit, r_arm, r_points);
}

}  // namespace blender
