/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>

namespace blender {
struct NodesModifierData;
namespace nodes::sheet_node {
struct CacheStats {
  int64_t bytes = 0;
  int entries = 0;
  uint64_t hits = 0;
  uint64_t misses = 0;
  int64_t peak_bytes = 0;
  uint64_t evaluated_bodies = 0;
  double evaluation_seconds = 0;
  double maximum_seconds = 0;
  int64_t scratch_peak_bytes = 0;
  int64_t kernel_peak_bytes = 0;
  int64_t kernel_retained_bytes = 0;
  uint64_t cancelled_bodies = 0;
  bool resources_complete = true;
};
CacheStats cache_stats(uint32_t object_uid, int modifier_uid);
void cache_clear_owner(uint32_t object_uid, int modifier_uid);
void cache_release_modifier(const NodesModifierData *modifier);
int cache_limit_mb(const NodesModifierData &modifier);
void cache_set_limit_mb(NodesModifierData &modifier, int limit);
void register_solve_control(uint32_t object_uid,
                            int modifier_uid,
                            const std::shared_ptr<std::atomic_bool> &control);
int request_solve_cancel(uint32_t object_uid, int modifier_uid);
int active_solves(uint32_t object_uid, int modifier_uid);
int solve_timeout_ms(const NodesModifierData &modifier);
void set_solve_timeout_ms(NodesModifierData &modifier, int timeout);
bool track_resources(const NodesModifierData &modifier);
void set_track_resources(NodesModifierData &modifier, bool enabled);
}  // namespace nodes::sheet_node
}  // namespace blender
