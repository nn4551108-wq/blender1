/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edanimation
 */

#include "float.h"

#include "BLI_bounds_types.hh"
#include "BLI_span.hh"

#include "DNA_anim_types.h"

#include "BKE_fcurve.hh"

#include "ANIM_fcurve.hh"

#include "ED_anim_api.hh"

namespace blender {

float KeyframeIterator::get_next_frame() const
{
  float next_frame = FLT_MAX;
  for (const int i : fcurves_.index_range()) {
    const FCurve *fcurve = fcurves_[i];
    if (key_indices_[i] > fcurve->totvert - 1) {
      continue;
    }
    const float key_frame = fcurve->bezt[key_indices_[i]].vec[1][0];
    if (key_frame >= range_.max) {
      continue;
    }
    if (key_frame < next_frame) {
      next_frame = key_frame;
    }
  }
  return next_frame;
}

KeyframeIterator::KeyframeIterator(Span<const FCurve *> fcurves, const Bounds<float> range)
    : range_(range)
{
  for (const int i : fcurves.index_range()) {
    if (!fcurves[i] || !fcurves[i]->bezt) {
      continue;
    }
    fcurves_.append(fcurves[i]);
  }

  key_indices_.reinitialize(fcurves_.size());
  bool frame_has_key;
  for (const int i : fcurves_.index_range()) {
    const FCurve *fcurve = fcurves_[i];
    const int index = BKE_fcurve_bezt_binarysearch_index(
        fcurve->bezt, range.min, fcurve->totvert, &frame_has_key);
    key_indices_[i] = index;
  }
}

bool KeyframeIterator::can_advance() const
{
  for (const int i : fcurves_.index_range()) {
    const FCurve *fcurve = fcurves_[i];
    if (key_indices_[i] > fcurve->totvert - 1) {
      /* No more keys for that FCurve. */
      continue;
    }
    const float key_frame = fcurve->bezt[key_indices_[i]].vec[1][0];
    if (key_frame < range_.max) {
      return true;
    }
  }
  return false;
}

void KeyframeIterator::advance()
{
  float next_frame = get_next_frame();

  if (next_frame == FLT_MAX) {
    /* No more keys to step in the range. */
    return;
  }

  for (const int i : fcurves_.index_range()) {
    const FCurve *fcurve = fcurves_[i];
    if (key_indices_[i] > fcurve->totvert - 1) {
      continue;
    }
    const float key_frame = fcurve->bezt[key_indices_[i]].vec[1][0];
    if (key_frame <= next_frame) {
      /* Advance all FCurves that have a key at that frame. */
      key_indices_[i]++;
    }
  }
}

float KeyframeIterator::get_frame() const
{
  float next_frame = get_next_frame();

  if (next_frame == FLT_MAX) {
    /* No more keys to step in the range. */
    return 0;
  }
  return next_frame;
}

animrig::KeyframeSettings KeyframeIterator::get_keyframe_settings() const
{
  /* Always return some reasonable defaults. */
  animrig::KeyframeSettings settings = {BEZT_KEYTYPE_KEYFRAME, HD_AUTO, BEZT_IPO_BEZ};
  BezTriple *key = nullptr;
  for (const int i : fcurves_.index_range()) {
    const FCurve *fcurve = fcurves_[i];
    if (key_indices_[i] > fcurve->totvert - 1) {
      continue;
    }
    if (key && fcurve->bezt[key_indices_[i]].vec[1][0] >= key->vec[1][0]) {
      continue;
    }
    key = &fcurve->bezt[key_indices_[i]];
  }
  if (key) {
    settings.handle = eBezTriple_Handle(key->h1);
    settings.interpolation = eBezTriple_Interpolation(key->ipo);
    settings.keyframe_type = BEZKEYTYPE(key);
  }
  return settings;
}

}  // namespace blender
