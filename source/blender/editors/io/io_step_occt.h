/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

namespace blender {

struct bContext;
struct ReportList;

/* Returns the number of Blender objects created. */
int occt_import_cad(bContext *C, ReportList *reports, const char *filepath);
/* Returns the number of shapes written. */
int occt_export_cad(bContext *C, ReportList *reports, const char *filepath);

}  // namespace blender
