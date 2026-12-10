/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace blender::geometry::implicit {

using Vec3 = std::array<double, 3>;
using Triangle = std::array<int, 3>;

enum class Type { Scalar, Length, Vector, Tensor, Region, Distance };
enum class Op {
  Constant,
  Position,
  Component,
  Add,
  Subtract,
  Multiply,
  Divide,
  Ratio,
  RegionFromScalar,
  Negate,
  Absolute,
  Sine,
  Cosine,
  SquareRoot,
  Minimum,
  Maximum,
  Mix,
  Sphere,
  Box,
  Cylinder,
  Gyroid,
  SchwarzP,
  SchwarzD,
  Grid,
  MeshDistance,
  SurfaceDistance,
  Plane,
  Lidinoid,
  Neovius,
  SplitP,
  ParameterMap,
  Sheet,
  Lookup,
  CylindricalTPMS,
  SphericalTPMS,
  MappedDomain,
  BeamNetwork,
  RoundUnion,
  SkinMask,
};

struct Grid {
  Vec3 origin{}, step{};
  std::array<int, 3> size{};
  int channels = 1;
  bool periodic = false;
  std::vector<float> values;
  double lipschitz = 0;
  double position_error = 0;
  std::string source_key;
};

struct Node {
  std::string id;
  Op op = Op::Constant;
  Type type = Type::Scalar;
  std::vector<std::string> inputs;
  /* Constants, primitive parameters, or a distance grid's period and resolution. */
  std::array<double, 16> parameters{};
  std::shared_ptr<Grid> grid;
  std::vector<Vec3> vertices;
  std::vector<Triangle> triangles;
  std::vector<std::array<int, 2>> edges;
  std::vector<int> face_indices;
  std::string source_key;
  /* Monotone piecewise-linear calibration, packed (input, output) pairs. */
  std::vector<double> curve;
};

struct Definition {
  int version = 1;
  std::string id;
  std::vector<Node> nodes;
  std::string root;
  Vec3 minimum{-1, -1, -1}, maximum{1, 1, 1};
  double millimeters_per_unit = 1;
  double minimum_feature = 0;
  bool clip = true;
};

struct Control {
  std::atomic<bool> cancelled{false};
  std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() +
                                                   std::chrono::seconds(300);
  uint64_t max_points = 20'000'000;
  uint64_t max_triangles = 4'000'000;
  uint64_t max_bytes = 1024ULL * 1024 * 1024;
  void check() const;
};

struct Statistics {
  int nodes = 0, reused_nodes = 0, grids_built = 0, grids_reused = 0;
  uint64_t evaluated_points = 0, skipped_blocks = 0, empty_cells = 0, grid_bytes = 0;
  double compile_seconds = 0, distance_seconds = 0, sample_seconds = 0, mesh_seconds = 0;
  double lipschitz = 0, source_position_error = 0;
  double sampled_material_fraction = -1;
  double vertex_adjustment_error = 0;
  uint64_t locally_refined_edges = 0;
  std::string signature, topology_signature;
};

struct Sample {
  std::array<double, 6> value{};
  bool valid = true;
};

struct Mesh {
  std::vector<Vec3> vertices;
  std::vector<Triangle> triangles;
  Statistics statistics;
  double step = 0;
};

struct MeshTopology {
  uint64_t boundary_edges = 0, nonmanifold_edges = 0, orientation_conflicts = 0;
  uint64_t degenerate_faces = 0, unused_vertices = 0;
  double signed_volume = 0;
  int material_components = 0, cavity_shells = 0;
  std::vector<int64_t> component_euler;
  bool closed() const;
};

struct MeshComparison {
  MeshTopology coarse, fine;
  Statistics coarse_statistics;
  double coarse_step = 0, fine_step = 0;
  double sampled_position_error = 0, volume_delta_percent = 0, seconds = 0;
  int samples_per_direction = 0;
  bool topology_stable = false;
};

struct MaterialReport {
  std::string blend_status = "SHARP_UNION";
  double radius = 0, radius_residual_max = 0, radius_residual_mean = 0;
  double circle_residual_max = 0, blend_width = 0;
  int blend_samples = 0, radius_samples = 0, outside_host_vertices = 0;
  int nonorthogonal_samples = 0, unresolved_radius_samples = 0;
  double host_deviation_max = 0, host_position_allowance = 0;
  double skin_min = 0, skin_max = 0, overlap_min = 0, overlap_max = 0;
  int skin_samples = 0, overlap_samples = 0;
  int void_components = 0, closed_voids = 0, exterior_voids = 0;
  double void_step = 0;
  std::vector<int> port_components;
  std::vector<int> exterior_components;
  /* Face flags: thin=1, sharp=2, open-side core end=4, isolated=8,
   * wall not sampled=16, unresolved inward ray=32. Lengths use graph units. */
  std::vector<int> triangle_risks;
  std::vector<double> triangle_wall;
  double risk_wall_reference = 0;
  int risk_samples = 0, unresolved_wall_samples = 0;
  int thin_faces = 0, sharp_faces = 0, open_core_end_faces = 0, isolated_faces = 0;
  MeshTopology topology;
};

class Graph {
 public:
  struct Impl;
  std::shared_ptr<const Impl> impl;
  Definition definition;
  Statistics statistics;
  Type output_type = Type::Scalar;

  Sample evaluate(const Vec3 &point) const;
  std::vector<Sample> evaluate(const std::vector<Vec3> &points, Control &control) const;
  Vec3 gradient(const Vec3 &point, double step = 0) const;
  /* Programs use a parameter buffer, so changing values does not recompile a shader. */
  std::string shader_source() const;
  std::vector<float> shader_parameters() const;
  std::vector<std::shared_ptr<const Grid>> shader_grids() const;
};

std::shared_ptr<Graph> compile(Definition definition,
                               const std::shared_ptr<const Graph> &previous,
                               Control &control);
std::vector<double> calibrate(const Graph &graph, int resolution, int knots, Control &control);
Mesh extract_mesh(const Graph &graph, double step, Control &control);
MaterialReport inspect_material(const Graph &graph,
                                const Mesh &mesh,
                                int void_resolution,
                                const std::vector<Vec3> &ports,
                                Control &control);
MeshTopology mesh_topology(const Mesh &mesh, Control &control);
MeshComparison compare_meshes(const Mesh &coarse,
                              const Mesh &fine,
                              int samples_per_direction,
                              Control &control);
bool ray_cast(const Graph &graph,
              const Vec3 &origin,
              const Vec3 &direction,
              double tolerance,
              double max_distance,
              Vec3 &point,
              Vec3 &normal,
              Control &control);

struct Network {
  std::vector<Vec3> vertices;
  std::vector<std::array<int, 2>> edges;
  std::vector<Vec3> sites;
};
/* Bounded first iteration: 0=BCC, 1=Octet; or clipped Voronoi edge foam.
 * Node/edge topology is retained separately from the sampled solid representation. */
Network beam_network(int kind, double cell, int count, Control &control);
Network voronoi_network(int seed, int count, double extent, double spacing, Control &control);
std::shared_ptr<Grid> network_distance_grid(const Definition &definition,
                                            const Node &node,
                                            Control &control);

}  // namespace blender::geometry::implicit
