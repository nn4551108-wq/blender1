/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * What the sheet kernel carries from one stage of an operation to the next (GN2 of
 * memo/geometry_nodes_port_plan.md). These were globals. An operation of `sheet_op.inc`
 * runs in a state of its own, made from its context when it starts and read into its result
 * when it ends; it belongs to the thread that runs the call. Code that runs the kernel outside of
 * an operation (an operator, a modal preview) shares one state per thread, as it shared the
 * globals.
 * Part of sheet_kernel.cc; included before everything else.
 */

/** The state of the operation this thread runs, null outside of one. */
static thread_local SheetKernelState *sheet_state_scoped = nullptr;
static thread_local SheetSolveScope *sheet_solve_scope = nullptr;

SheetSolveScope::SheetSolveScope(std::function<bool()> requested, const double timeout_seconds)
    : previous_(sheet_solve_scope), requested_(std::move(requested))
{
  if (timeout_seconds > 0) {
    deadline_ = BLI_time_now_seconds() + timeout_seconds;
  }
  sheet_solve_scope = this;
}

SheetSolveScope::~SheetSolveScope()
{
  sheet_solve_scope = previous_;
  if (cancelled_ && previous_) {
    previous_->cancelled_ = true;
  }
}

bool SheetSolveScope::cancelled(const bool force)
{
  cancelled_ |= G.is_break || (requested_ && requested_());
  if (!cancelled_ && (force || (checks_++ % 64 == 0))) {
    cancelled_ = (deadline_ > 0 && BLI_time_now_seconds() >= deadline_) ||
                 (previous_ && previous_->cancelled(force));
  }
  return cancelled_;
}

bool sheet_solve_cancelled(const bool force)
{
  return sheet_solve_scope ? sheet_solve_scope->cancelled(force) : G.is_break;
}

SheetKernelState &sheet_state()
{
  if (sheet_state_scoped != nullptr) {
    return *sheet_state_scoped;
  }
  /* Outside of an operation: one for all the calls of this thread. */
  static thread_local SheetKernelState loose;
  return loose;
}

/**
 * An operation's own state for as long as this lives. What it leaves for the editor (the seam
 * table to measure, the last local track) goes on to the state around it at the end.
 */
struct SheetStateScope {
  SheetKernelState state;
  SheetKernelState *outer;

  SheetStateScope() : outer(sheet_state_scoped)
  {
    /* An operation inside another one logs its bodies where the outer one does. */
    if (outer != nullptr) {
      state.delta_tables = outer->delta_tables;
    }
    sheet_state_scoped = &state;
  }
  ~SheetStateScope()
  {
    sheet_state_scoped = outer;
    SheetKernelState &around = sheet_state();
    around.seam_dirty |= state.seam_dirty;
    if (state.has_local_last) {
      around.has_local_last = true;
      around.local_last = state.local_last;
    }
  }
  SheetStateScope(const SheetStateScope &) = delete;
  SheetStateScope &operator=(const SheetStateScope &) = delete;
};
