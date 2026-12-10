/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once
#include "GEO_sheet.hh"
#include "GEO_sheet_match.hh"

namespace blender::surface_flange {
enum { FL_SIDE_U0 = 0, FL_SIDE_U1 = 1, FL_SIDE_V0 = 2, FL_SIDE_V1 = 3, FL_SIDE_AUTO = 4 };
enum { FL_DIR_NORMAL = 0, FL_DIR_REVERSE = 1, FL_DIR_VECTOR = 2 };

struct EdgeFrame {
  float3 p, e, out, n;
};

bool edge_frame(const Object *ob, const Nurb *nu, int side, float t, EdgeFrame &r);
Nurb *build_flange(const Object *ob,
                   Nurb *src,
                   int side,
                   float length,
                   float angle,
                   int mode,
                   const float3 &vec,
                   const char **r_error,
                   const TrimChain *boundary = nullptr);
Nurb *build_hem(const Object *ob,
                Nurb *src,
                int side,
                float length,
                float angle,
                float thickness,
                float back,
                int mode,
                int segments,
                bool flip,
                const float3 &vec,
                const char **r_error,
                const TrimChain *boundary = nullptr);
}  // namespace blender::surface_flange
