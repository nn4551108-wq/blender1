/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 */

#pragma once

#include <optional>
#include <string>

#include "BLI_math_vector_types.hh"

namespace blender {

struct ReportList;
struct bContext;

struct AnimationPlayerArgs {
  std::optional<int2> window_position;
  int2 window_min_size = int2(640, 480);

  std::string filepath;

  std::optional<int> fps;
  float fps_base = 1.0f;
  std::optional<int> frame_start;
  std::optional<int> frame_end;
  int frame_step = 1;

  /** Memory cache limit for frames in megabytes, zero for default. */
  int cache_memory = 0;
};

bool ED_animation_player_start(bContext *C, const AnimationPlayerArgs &args, ReportList *reports);

}  // namespace blender
