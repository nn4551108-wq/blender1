/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup editors
 *
 * Temporary bridge for viewport text that still calls the stateful font API.
 * Drawing itself goes through the current stateless BLF functions.
 */

#include "BLF_api.hh"

#include "BLI_string_ref.hh"

namespace blender {

#ifndef BLF_SHADOW
/** Matches the former font flag that turned outline shadow on. */
constexpr int BLF_SHADOW = 1 << 2;
#endif

struct LegacyBLFState {
  BLFStyle style;
  BLFDrawParams params;
};

inline LegacyBLFState &legacy_blf_state()
{
  static LegacyBLFState state = {BLF_default_style(), {}};
  return state;
}

inline int BLF_default()
{
  legacy_blf_state().style = BLF_default_style();
  legacy_blf_state().params = {};
  return 0;
}

inline void BLF_size(int /*font*/, const float size)
{
  legacy_blf_state().style.size = size;
}

inline void BLF_enable(int /*font*/, const int flag)
{
  if (flag == BLF_SHADOW && legacy_blf_state().params.shadow == FontShadowType::None) {
    legacy_blf_state().params.shadow = FontShadowType::Outline;
  }
}

inline void BLF_disable(int /*font*/, const int flag)
{
  if (flag == BLF_SHADOW) {
    legacy_blf_state().params.shadow = FontShadowType::None;
  }
}

inline void BLF_shadow(int /*font*/, const FontShadowType type, const float color[4])
{
  legacy_blf_state().params.shadow = type;
  legacy_blf_state().params.shadow_color = float4(color[0], color[1], color[2], color[3]);
}

inline void BLF_shadow_offset(int /*font*/, const int x, const int y)
{
  legacy_blf_state().params.shadow_offset = int2(x, y);
}

inline void BLF_color4f(int /*font*/, const float r, const float g, const float b, const float a)
{
  legacy_blf_state().params.color = float4(r, g, b, a);
}

inline void BLF_color4fv(int /*font*/, const float color[4])
{
  legacy_blf_state().params.color = float4(color[0], color[1], color[2], color[3]);
}

inline void BLF_position(int /*font*/, const float x, const float y, const float z)
{
  legacy_blf_state().params.position = float3(x, y, z);
}

inline void BLF_draw(int /*font*/, const char *text, const size_t len)
{
  const LegacyBLFState &state = legacy_blf_state();
  BLF_draw(state.style, state.params, StringRef(text, len));
}

inline float BLF_width(int /*font*/, const char *text, const size_t len)
{
  return BLF_width(legacy_blf_state().style, StringRef(text, len));
}

}  // namespace blender
