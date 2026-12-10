/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once
#include "BKE_nurbs_fit.hh"
#include "GEO_sheet.hh"

namespace blender::surface_network {
Nurb *build_pipe(const Nurb *rail, float radius, const char **r_error);
Nurb *build_coons(Span<Nurb *> curves,
                  int points,
                  bool fair,
                  bool pin_extra,
                  bke::nurbs_fit::FitStats *r_stats_u,
                  bke::nurbs_fit::FitStats *r_stats_v,
                  const char **r_error);
}  // namespace blender::surface_network
