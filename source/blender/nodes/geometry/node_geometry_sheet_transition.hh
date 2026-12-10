/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_sheet_transition.hh"

namespace blender::nodes::sheet_node {

inline bool construct_surface_outputs(const float4x4 &world,
                                      const Span<SurfaceSource> sources,
                                      const CurveHistStep &parameters,
                                      Curve *&surface,
                                      GeometrySet &wall_a,
                                      GeometrySet &wall_b,
                                      std::string &error,
                                      const Span<int> path = {})
{
  if (parameters.type != CU_HIST_FILLET &&
      !(parameters.type == CU_HIST_BLEND && parameters.patch_energy != 0))
  {
    return sheet_node_surface(world, sources, parameters, &surface, error);
  }
  SurfaceTransitionResult result;
  if (!sheet_node_transition(world, sources, parameters, result, error)) {
    return false;
  }
  surface = result.surface;
  auto append = [&](GeometrySet &geometry, Curve *curve) {
    auto &component = geometry.get_component_for_write<bke::SheetComponent>();
    component.add(curve, float4x4::identity());
    component.set_path(component.bodies_num() - 1, path);
  };
  append(wall_a, result.wall_a);
  append(wall_b, result.wall_b);
  return true;
}

}  // namespace blender::nodes::sheet_node
