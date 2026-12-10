/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Offset a sheet face and meet its neighbors again (K1a of
 * `memo/solid_feature_kernel_plan.md`).
 *
 * A face whose neighbors already run along the offset keeps the pull that was written for that
 * shape. Anything else is done here, before the sheet is touched: the carrier moves (a plane
 * along its outward normal, a cylinder or sphere by its radius), and every corner of the moved
 * faces is the meeting of the carriers around it. An edge that would vanish, a face that would
 * disappear, or a moved face that would land on some other carrier is refused with the sheet
 * unchanged.
 *
 * This file is the entry point; the fragments below hold one area each, in the order the code
 * runs. The kernel operators in sheet_kernel.inc use the types, the carrier meetings
 * and the helpers too. Part of sheet_kernel.cc.
 */

#include "sheet_offset_types.inc"
#include "sheet_offset_meet.inc"
#include "sheet_offset_law.inc"
#include "sheet_offset_edit.inc"
#include "sheet_offset_slice.inc"
#include "sheet_offset_state.inc"
#include "sheet_offset_corner.inc"
#include "sheet_offset_route.inc"
#include "sheet_offset_sphere.inc"
#include "sheet_offset_faces.inc"
#include "sheet_offset_intent.inc"
#include "sheet_patch_settle.inc"
#include "sheet_offset_cover.inc"
