/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BLI_math_matrix_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet_op.hh"

namespace blender {
struct Mesh;
namespace bke {
class CurvesGeometry;
}

/** Read-only construction input, in world space. No Main or evaluated object is retained. */
struct SurfaceSource {
  const Curve *curve = nullptr;
  const Nurb *spline = nullptr;
  const Mesh *mesh = nullptr;
  float4x4 to_world = float4x4::identity();
  int continuity = 0;
  bool point = false;
  /** Explicit coedge owned by curve/spline. Zero retains the legacy parameter-side input. */
  int boundary_edge_id = 0;
};

/** Lossless for NURBS (including custom knots and weights), Bezier and polylines. */
Curve *sheet_curves_to_legacy(const bke::CurvesGeometry &curves);
const Nurb *sheet_surface_input_spline(const Curve &curve, const CurveHistInput &input);
Nurb *sheet_surface_working_curve(const SurfaceSource &source, bool world = true);
/** Match-side index 0..3 only when the coedge really is the complete parameter boundary. */
int sheet_surface_boundary_side(const Curve &curve, const CurveSheetEdge &edge);
bool sheet_surface_is_constructor(int type);
CurveHistStep sheet_surface_defaults(int type);

namespace sheet_op {
/** Build the complete result on private data; failure leaves body untouched. */
Result construct_surface(Body &body,
                         Span<SurfaceSource> sources,
                         const CurveHistStep &parameters,
                         const Context &context);
}  // namespace sheet_op

bool sheet_node_surface(const float4x4 &to_world,
                        Span<SurfaceSource> sources,
                        const CurveHistStep &parameters,
                        Curve **r_body,
                        std::string &r_error);
/** Build topology on a copy of an unsewn surface object. */
Curve *sheet_surface_body_copy(const Curve &curve,
                               const float4x4 &to_world,
                               int generation_step = 0);

}  // namespace blender
