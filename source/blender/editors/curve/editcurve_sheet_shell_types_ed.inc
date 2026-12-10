/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_types.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

#pragma once


struct SheetPullModal {
  wmOperator *op = nullptr;
  Object *ob = nullptr;
  Curve *orig = nullptr;
  ARegion *region = nullptr;
  RegionView3D *rv3d = nullptr;
  ARegionType *region_type = nullptr;
  wmWindow *window = nullptr;
  ViewOpsData *navigation = nullptr;
  void *draw_handle = nullptr;
  bool dragging = false;
  bool hover = false;
  bool model_changed = false;
  int face_id = 0;
  float3 start_co = float3(0.0f);
  float3 normal = float3(0.0f, 0.0f, 1.0f);
  float2 start_mval = float2(0.0f);
  float2 screen_dir = float2(0.0f, -1.0f);
  float pixels_per_unit = 1.0f;
  float world_per_unit = 1.0f;
  float distance = 0.0f;
  float distance0 = 0.0f;
  bool precision = false;
  bool snap = false;
  bool has_applied = false;
  bool valid = true;
  const char *why = "";
  NumInput num;
  /** Distances along the normal at which another face of the body stands: a drag snaps near one. */
  Vector<float> snaps;
  /** Latest requested distance; pending mouse moves are coalesced until the next preview. */
  float pending = 0.0f;
  bool dirty = false;
  /** When the exact pull last ran; a drag runs it at most once a frame. */
  double last_apply = 0.0;
  wmTimer *timer = nullptr;
  /**
   * A move within the face's plane instead of a pull along its normal: the drag picks one of
   * `in_plane[0..1]` (the two directions on the face that read best on screen) and travels
   * along it, so the face slides the way it is dragged and never leaves its plane.
   */
  bool moving = false;
  float3 in_plane[2] = {float3(1.0f, 0.0f, 0.0f), float3(0.0f, 1.0f, 0.0f)};
  float2 in_plane_screen[2] = {float2(1.0f, 0.0f), float2(0.0f, 1.0f)};
  float in_plane_pixels_per_unit[2] = {1.0f, 1.0f};
  int move_axis = 0;
  bool move_axis_locked = false;
};

/** Shortest gap between two exact pulls while a drag runs: one frame at 30 Hz. */
static constexpr double sheet_pull_apply_seconds = 1.0 / 30.0;
