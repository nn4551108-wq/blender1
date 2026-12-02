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

/**
 * Grid spec utility to reduce test verbosity.
 * Rasterizing adds a layer of empty active voxels around filled voxels, which requires a lot of
 * additional spec entries. This class has utilities to activate upwind/downwind voxels
 * automatically to simplify specs.
 */
struct RasterizeGridSpec {
 private:
  float4x4 transform_;
  VectorSet<int3> coordinates_;
  Vector<float> values_f_;
  Vector<float3> values_v_;

 public:
  RasterizeGridSpec(const float4x4 &transform) : transform_(transform) {}

  const float4x4 &transform() const
  {
    return transform_;
  }

  GridSpec values_f_spec() const
  {
    GridSpec spec = {VOLUME_GRID_FLOAT, transform_};
    static const float background = 0.0f;
    spec.background = &background;
    spec.coordinates = coordinates_;
    spec.values = values_f_.as_span();
    return spec;
  }

  GridSpec values_v_spec() const
  {
    GridSpec spec = {VOLUME_GRID_VECTOR_FLOAT, transform_};
    static const float3 background = float3(0.0f);
    spec.background = &background;
    spec.coordinates = coordinates_;
    spec.values = values_v_.as_span();
    return spec;
  }

  void add_expected(
      const int x, const int y, const int z, const float value_f, const float3 &value_v)
  {
    const int index = coordinates_.index_of_or_add({x, y, z});
    if (index >= values_f_.size()) {
      values_f_.append(value_f);
      values_v_.append(value_v);
    }
    else {
      values_f_[index] += value_f;
      values_v_[index] += value_v;
    }
  }

  void add_expected(const int x, const int y, const int z, const float value_f)
  {
    add_expected(x, y, z, value_f, float3(value_f));
  }

  /* Insert zero values for any new values inside the coordinate box.
   * Already active values remain unchanged. */
  void activate_box(const int x_min,
                    const int y_min,
                    const int z_min,
                    const int x_max,
                    const int y_max,
                    const int z_max)
  {
    for (int i = x_min; i <= x_max; ++i) {
      for (int j = y_min; j <= y_max; ++j) {
        for (int k = z_min; k <= z_max; ++k) {
          add_expected(i, j, k, 0.0f, float3(0.0f));
        }
      }
    }
  }

  template<typename KernelT>
  void add_kernel_weights(const float3 &index, const float weight, const int kernel_width)
  {
    for (int x = int(index.x) - kernel_width; x <= int(index.x) + kernel_width; ++x) {
      for (int y = int(index.y) - kernel_width; y <= int(index.y) + kernel_width; ++y) {
        for (int z = int(index.z) - kernel_width; z <= int(index.z) + kernel_width; ++z) {
          const float factor_x = KernelT::weight(index.x - float(x));
          const float factor_y = KernelT::weight(index.y - float(y));
          const float factor_z = KernelT::weight(index.z - float(z));
          this->add_expected(x, y, z, weight * factor_x * factor_y * factor_z);
        }
      }
    }
  };
};

static void test_case(const geometry::KernelType kernel_type, const RasterizeGridSpec &spec)
{
  Vector<float3> positions = {
      float3(0.1f, 0.1f, 0.1f),
      float3(3.0f, 0.0f, 0.0f),
      float3(3.1f, 0.0f, 0.0f),
  };
  Vector<float> values_f = {1.0f, 1.0f, 1.0f};
  Vector<float3> values_v = {float3(1.0f), float3(1.0f), float3(1.0f)};

  Vector<geometry::PointDataGridAttributeInfo> point_data_grid_attributes;
  Vector<geometry::PointRasterizeAttributeInfo> point_rasterize_attributes;
  point_data_grid_attributes.append({"values_f", values_f.as_span()});
  point_data_grid_attributes.append({"values_v", values_v.as_span()});
  point_rasterize_attributes.append({"values_f", geometry::PointRasterizeType::Scalar});
  point_rasterize_attributes.append({"values_v", geometry::PointRasterizeType::Vector});

  const geometry::MappedPointDataGrid point_data_grid = geometry::points_to_point_data_grid(
      positions, point_data_grid_attributes, spec.transform());

  Array<bke::GVolumeGrid> attribute_grids(2);
  geometry::points_rasterize(
      point_data_grid, kernel_type, point_rasterize_attributes, spec.transform(), attribute_grids);

  // {
  //   bke::VolumeTreeAccessToken tree_token;
  //   std::cout << "Active: [" << std::endl;
  //   for (auto iter = attribute_grids[0].typed<float>().grid(tree_token).cbeginValueOn(); iter;
  //        ++iter)
  //   {
  //     std::cout << iter.getCoord() << " = " << *iter << ", " << std::endl;
  //   }
  //   std::cout << "]" << std::endl;
  // }

  EXPECT_GRID_SPEC(spec.values_f_spec(), attribute_grids[0]);
  EXPECT_GRID_SPEC(spec.values_v_spec(), attribute_grids[1]);
}

TEST(rasterize_points, nearest_point)
{
  /* using KernelT = geometry::grid_sampling::NearestPointKernel; */

  const float4x4 grid_transform = math::from_scale<float4x4>(float3(0.2f));
  RasterizeGridSpec spec(grid_transform);
  /* For nearest-point kernel test explicit weights. The sharp discontinuity at +-0.5 makes the
   * active value depend on exact grid transform and the point at 0.5f is assigned to index (0, 0,
   * 0). Using the kernel weight function would instead assign to index (1, 1, 1) because of
   * rounding. */
  spec.add_expected(0, 0, 0, 1.0f);
  spec.activate_box(-1, -1, -1, 1, 1, 1);

  spec.add_expected(15, 0, 0, 2.0f);
  spec.activate_box(13, -1, -1, 16, 1, 1);

  test_case(geometry::KernelType::NearestPoint, spec);
}

TEST(rasterize_points, linear)
{
  using KernelT = geometry::grid_sampling::LinearKernel;

  const float4x4 grid_transform = math::from_scale<float4x4>(float3(0.2f));
  RasterizeGridSpec spec(grid_transform);

  spec.add_kernel_weights<KernelT>({0.5f, 0.5f, 0.5f}, 1.0f, 1);
  spec.activate_box(-1, -1, -1, 1, 1, 1);

  spec.add_kernel_weights<KernelT>({15.0f, 0.0f, 0.0f}, 1.0f, 1);
  spec.add_kernel_weights<KernelT>({15.5f, 0.0f, 0.0f}, 1.0f, 1);
  spec.activate_box(13, -1, -1, 16, 1, 1);

  test_case(geometry::KernelType::Linear, spec);
}

TEST(rasterize_points, quadratic)
{
  using KernelT = geometry::grid_sampling::QuadraticBSplineKernel;

  const float4x4 grid_transform = math::from_scale<float4x4>(float3(0.2f));
  RasterizeGridSpec spec(grid_transform);

  spec.add_kernel_weights<KernelT>({0.5f, 0.5f, 0.5f}, 1.0f, 2);
  spec.activate_box(-2, -2, -2, 2, 2, 2);

  spec.add_kernel_weights<KernelT>({15.0f, 0.0f, 0.0f}, 1.0f, 2);
  spec.add_kernel_weights<KernelT>({15.5f, 0.0f, 0.0f}, 1.0f, 2);
  spec.activate_box(12, -2, -2, 17, 2, 2);

  test_case(geometry::KernelType::Quadratic, spec);
}

TEST(rasterize_points, cubic)
{
  using KernelT = geometry::grid_sampling::CubicBSplineKernel;

  const float4x4 grid_transform = math::from_scale<float4x4>(float3(0.2f));
  RasterizeGridSpec spec(grid_transform);

  spec.add_kernel_weights<KernelT>(float3(0.5f, 0.5f, 0.5f), 1.0f, 2);
  spec.activate_box(-2, -2, -2, 2, 2, 2);

  spec.add_kernel_weights<KernelT>(float3(15.0f, 0.0f, 0.0f), 1.0f, 2);
  spec.add_kernel_weights<KernelT>(float3(15.5f, 0.0f, 0.0f), 1.0f, 2);
  spec.activate_box(12, -2, -2, 17, 2, 2);

  test_case(geometry::KernelType::Cubic, spec);
}

#endif

}  // namespace blender::tests
