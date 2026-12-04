/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "ANIM_fcurve.hh"

#include "BKE_fcurve.hh"

#include "DNA_curve_enums.h"
#include "testing/testing.h"

namespace blender::animrig::tests {

TEST(animrig_fcurve, fcurve_has_constant_value)
{
  const KeyframeSettings settings = get_keyframe_settings(/*from_userprefs=*/false);

  { /* Different values. */
    FCurve *fcu = BKE_fcurve_create();
    insert_vert_fcurve(fcu, {1.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {2.0f, 13.0f}, settings, INSERTKEY_NOFLAGS);
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 7.0f));
    BKE_fcurve_free(fcu);
  }

  { /* No keys (invalid F-Curve but function shouldn't choke). */
    FCurve *fcu = BKE_fcurve_create();
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 7.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 0.0f));
    BKE_fcurve_free(fcu);
  }

  { /* Single key. */
    FCurve *fcu = BKE_fcurve_create();
    insert_vert_fcurve(fcu, {1.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    EXPECT_TRUE(fcurve_has_constant_value(*fcu, 7.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 0.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 47.0f));
    BKE_fcurve_free(fcu);
  }

  { /* Multiple keys, same value. */
    FCurve *fcu = BKE_fcurve_create();
    insert_vert_fcurve(fcu, {1.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {5.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {10.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    EXPECT_TRUE(fcurve_has_constant_value(*fcu, 7.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 0.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 47.0f));
    BKE_fcurve_free(fcu);
  }

  { /* Multiple keys, same value, but one has its handles tilted. */
    FCurve *fcu = BKE_fcurve_create();
    insert_vert_fcurve(fcu, {1.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {5.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {10.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    fcu->bezt[1].vec[0][1] = 6.0f;
    fcu->bezt[1].vec[2][1] = 8.0f;
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 7.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 6.0f));
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 8.0f));
    BKE_fcurve_free(fcu);
  }

  { /* Multiple keys, same value, but one has elastic interpolation. */
    FCurve *fcu = BKE_fcurve_create();
    insert_vert_fcurve(fcu, {1.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {5.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {10.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    fcu->bezt[1].ipo = BEZT_IPO_ELASTIC;
    fcu->bezt[1].amplitude = 3.0f;
    EXPECT_FALSE(fcurve_has_constant_value(*fcu, 7.0f));
    BKE_fcurve_free(fcu);
  }

  { /* Multiple keys, same value, and one has bounce interpolation. */
    FCurve *fcu = BKE_fcurve_create();
    insert_vert_fcurve(fcu, {1.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {5.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    insert_vert_fcurve(fcu, {10.0f, 7.0f}, settings, INSERTKEY_NOFLAGS);
    fcu->bezt[1].ipo = BEZT_IPO_BOUNCE;
    fcu->bezt[1].amplitude = 3.0f; /* Shouldn't matter for BOUNCE. */
    EXPECT_TRUE(fcurve_has_constant_value(*fcu, 7.0f));
    BKE_fcurve_free(fcu);
  }
}

}  // namespace blender::animrig::tests
