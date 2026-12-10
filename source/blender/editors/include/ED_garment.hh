/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 */

#pragma once

namespace blender {

struct wmKeyConfig;

void ED_operatortypes_garment();
void ED_garment_panels_register();
void ED_keymap_garment(wmKeyConfig *keyconf);

}  // namespace blender
