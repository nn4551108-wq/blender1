/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup edcurve
 *
 * Working on a body its node tree makes (GN6 of memo/geometry_nodes_port_plan.md); see
 * editcurve_sheet_nodes_edit.inc.
 */

namespace blender {

struct Object;
struct wmOperatorType;

/** Whether an enabled geometry nodes modifier of `ob` makes or changes its sheet body. */
bool ed_sheet_node_driven(const Object *ob);

void SURFACE_OT_sheet_node_pick(wmOperatorType *ot);
void SURFACE_OT_sheet_node_rollback(wmOperatorType *ot);

}  // namespace blender
