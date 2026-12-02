/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BLI_math_matrix.hh"

#include "BKE_volume_grid.hh"
#include "BKE_volume_openvdb.hh"

#include "GEO_points_to_volume.hh"
#include "GEO_test_utils.hh"

#include "testing/testing.h"

namespace blender::tests {

#ifdef WITH_OPENVDB

static void test_case()
{
  const float4x4 grid_transform = math::from_scale<float4x4>(float3(0.2f));
  Span<float3> positions = {};
  Span<float> values_f = {};
  Span<float3> values_v = {};

  const Array<float3> weights(positions.size(), float3(1.0f));
  Vector<geometry::PointDataGridAttributeInfo> point_data_grid_attributes;
  Vector<geometry::PointRasterizeAttributeInfo> point_rasterize_attributes;
  point_data_grid_attributes.append({"weight", weights.as_span()});
  point_data_grid_attributes.append({"velocity", values});
  point_rasterize_attributes.append({"weight", geometry::PointRasterizeType::Vector});

  geometry::MappedPointDataGrid point_data_grid = geometry::points_to_point_data_grid(
      positions, point_data_grid_attributes, grid_transform);

  // geometry::points_rasterize(point_data_grid,
  //                            const KernelType kernel_type,
  //                            Span<PointRasterizeAttributeInfo> point_attributes,
  //                            const float4x4 &transform,
  //                            MutableSpan<bke::GVolumeGrid> r_attribute_grids);

  bke::VolumeGrid<float3> velocity_grid;
  bke::VolumeGrid<int> cell_type_grid;
  geometry::points_rasterize();

  GridSpec spec = {VOLUME_GRID_VECTOR_FLOAT, grid_transform};
  spec.coordinates = {};
  spec.values = {};
  EXPECT_GRID_SPEC(spec, velocity_grid);
}

TEST(rasterize_points, nearest_point) {}

TEST(rasterize_points, linear) {}

TEST(rasterize_points, quadratic) {}

TEST(rasterize_points, cubic) {}

#endif

}  // namespace blender::tests
