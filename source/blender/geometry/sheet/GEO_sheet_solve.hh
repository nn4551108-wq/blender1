/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <cstdint>
#include <functional>

namespace blender {

/** Cooperative solve cancellation shared by nested kernel calls on this thread. A zero timeout
 * has no deadline. The callback must only read thread-safe state. */
class SheetSolveScope {
 public:
  SheetSolveScope(std::function<bool()> requested, double timeout_seconds = 0);
  ~SheetSolveScope();
  SheetSolveScope(const SheetSolveScope &) = delete;
  SheetSolveScope &operator=(const SheetSolveScope &) = delete;
  bool cancelled(bool force = false);

 private:
  SheetSolveScope *previous_;
  std::function<bool()> requested_;
  double deadline_ = 0;
  bool cancelled_ = false;
  uint64_t checks_ = 0;
};
bool sheet_solve_cancelled(bool force = false);

}  // namespace blender
