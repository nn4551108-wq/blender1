/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GEO_implicit_field.hh"

#include <algorithm>
#include <bit>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <numbers>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include "BLI_task.hh"

namespace blender::geometry::implicit {

static Vec3 add(const Vec3 &a, const Vec3 &b)
{
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
static Vec3 sub(const Vec3 &a, const Vec3 &b)
{
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
static Vec3 mul(const Vec3 &a, const double b)
{
  return {a[0] * b, a[1] * b, a[2] * b};
}
static double dot(const Vec3 &a, const Vec3 &b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static Vec3 cross(const Vec3 &a, const Vec3 &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
static double length(const Vec3 &a)
{
  return std::sqrt(dot(a, a));
}
static bool finite(const Vec3 &v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}
static double seconds(const std::chrono::steady_clock::time_point start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}
void Control::check() const
{
  if (cancelled.load(std::memory_order_relaxed)) {
    throw std::runtime_error("Implicit task cancelled; previous result retained");
  }
  if (std::chrono::steady_clock::now() > deadline) {
    throw std::runtime_error("Implicit task time budget exceeded");
  }
}
static uint64_t hash_bytes(uint64_t hash, const void *data, size_t size)
{
  const auto *bytes = static_cast<const unsigned char *>(data);
  for (size_t i = 0; i < size; i++) {
    hash = (hash ^ bytes[i]) * 1099511628211ULL;
  }
  return hash;
}
static uint64_t hash_string(uint64_t hash, const std::string &text)
{
  hash = hash_bytes(hash, text.data(), text.size());
  const unsigned char separator = 0xff;
  return hash_bytes(hash, &separator, 1);
}
static std::string hex(const uint64_t value)
{
  std::ostringstream stream;
  stream << std::hex << std::setfill('0') << std::setw(16) << value;
  return stream.str();
}
static int channels(Type type)
{
  return type == Type::Vector ? 3 : type == Type::Tensor ? 6 : 1;
}
static bool length_type(Type type)
{
  return type == Type::Length || type == Type::Distance || type == Type::Region;
}
static double box_value(const Vec3 &p, const Vec3 &center, const Vec3 &half)
{
  const Vec3 q{std::abs(p[0] - center[0]) - half[0],
               std::abs(p[1] - center[1]) - half[1],
               std::abs(p[2] - center[2]) - half[2]};
  return length({std::max(q[0], 0.0), std::max(q[1], 0.0), std::max(q[2], 0.0)}) +
         std::min(std::max({q[0], q[1], q[2]}), 0.0);
}

static double tpms_value(const Op family, const Vec3 &q)
{
  const Vec3 a{std::sin(q[0]), std::sin(q[1]), std::sin(q[2])};
  const Vec3 b{std::cos(q[0]), std::cos(q[1]), std::cos(q[2])};
  if (family == Op::Gyroid) {
    return a[0] * b[1] + a[1] * b[2] + a[2] * b[0];
  }
  if (family == Op::SchwarzP) {
    return b[0] + b[1] + b[2];
  }
  if (family == Op::SchwarzD) {
    return a[0] * a[1] * a[2] + a[0] * b[1] * b[2] + b[0] * a[1] * b[2] + b[0] * b[1] * a[2];
  }
  if (family == Op::Neovius) {
    return 3 * (b[0] + b[1] + b[2]) + 4 * b[0] * b[1] * b[2];
  }
  const Vec3 a2{std::sin(2 * q[0]), std::sin(2 * q[1]), std::sin(2 * q[2])};
  const Vec3 b2{std::cos(2 * q[0]), std::cos(2 * q[1]), std::cos(2 * q[2])};
  const double products = b2[0] * b2[1] + b2[1] * b2[2] + b2[2] * b2[0];
  return family == Op::Lidinoid ?
             .5 * (a2[0] * b[1] * a[2] + a2[1] * b[2] * a[0] + a2[2] * b[0] * a[1]) -
                 .5 * products + .15 :
             1.1 * (a2[0] * a[1] * b[2] + a2[1] * a[2] * b[0] + a2[2] * a[0] * b[1]) -
                 .2 * products - .4 * (b2[0] + b2[1] + b2[2]);
}

/* Integral of 2 pi / cell_size, with constant extensions outside the declared
 * interval. Integrating frequency preserves phase under one-dimensional grading. */
static double integrated_phase(double x, double low, double high, double a, double b)
{
  const double t = std::clamp(x - low, 0.0, high - low);
  const double slope = (b - a) / (high - low);
  const double inside = std::abs(b - a) <= 1e-8 * std::max(a, b) ?
                            t / a :
                            std::log1p(slope * t / a) / slope;
  return 2 * std::numbers::pi *
         (inside + std::min(x - low, 0.0) / a + std::max(x - high, 0.0) / b);
}

static Vec3 mapped_phase(const Node &node, const Vec3 &p)
{
  const auto &v = node.parameters;
  const bool spherical = node.op == Op::SphericalTPMS;
  const double radius = spherical ? length(p) : std::hypot(p[0], p[1]);
  const double axial = spherical ? std::atan2(std::hypot(p[0], p[1]), p[2]) : p[2];
  return {integrated_phase(radius, v[1], v[2], v[6], v[7]) + v[10],
          v[5] * std::atan2(p[1], p[0]) + v[11],
          (spherical ? 2 * std::numbers::pi * v[8] * (axial - v[3]) / (v[4] - v[3]) :
                       integrated_phase(axial, v[3], v[4], v[8], v[9])) +
              v[12]};
}

static Op mapped_family(const double index)
{
  const Op families[] = {
      Op::Gyroid, Op::SchwarzP, Op::SchwarzD, Op::Lidinoid, Op::Neovius, Op::SplitP};
  return families[int(index)];
}

struct CompiledNode {
  Node specification;
  std::array<int, 3> inputs{-1, -1, -1};
  std::shared_ptr<const Grid> grid;
  uint64_t signature = 0;
  double lipschitz = 0, magnitude = 0;
};
struct Graph::Impl {
  std::vector<CompiledNode> nodes;
  int root = -1;
};

static Sample sample_grid(const Grid &grid, const Vec3 &point)
{
  Sample result;
  int base[3];
  double t[3];
  for (int axis = 0; axis < 3; axis++) {
    double q = (point[axis] - grid.origin[axis]) / grid.step[axis];
    if (grid.periodic) {
      q -= std::floor(q / grid.size[axis]) * grid.size[axis];
    }
    else {
      if (q < -1e-6 || q > grid.size[axis] - 1 + 1e-6) {
        result.valid = false;
        return result;
      }
      q = std::clamp(q, 0.0, double(grid.size[axis] - 1));
    }
    base[axis] = std::min(int(std::floor(q)), grid.size[axis] - (grid.periodic ? 1 : 2));
    t[axis] = q - base[axis];
  }
  for (int z = 0; z < 2; z++) {
    for (int y = 0; y < 2; y++) {
      for (int x = 0; x < 2; x++) {
        const int ix = (base[0] + x) % grid.size[0];
        const int iy = (base[1] + y) % grid.size[1];
        const int iz = (base[2] + z) % grid.size[2];
        const size_t index = ((size_t(iz) * grid.size[1] + iy) * grid.size[0] + ix) *
                             grid.channels;
        const double weight = (x ? t[0] : 1 - t[0]) * (y ? t[1] : 1 - t[1]) *
                              (z ? t[2] : 1 - t[2]);
        for (int c = 0; c < grid.channels; c++) {
          result.value[c] += grid.values[index + c] * weight;
        }
      }
    }
  }
  return result;
}

static Sample evaluate_node(const CompiledNode &node,
                            const Vec3 &p,
                            const std::array<Sample, 192> &values)
{
  const Node &spec = node.specification;
  const auto &v = spec.parameters;
  const Sample a = node.inputs[0] < 0 ? Sample{} : values[node.inputs[0]];
  const Sample b = node.inputs[1] < 0 ? Sample{} : values[node.inputs[1]];
  const Sample c = node.inputs[2] < 0 ? Sample{} : values[node.inputs[2]];
  Sample result;
  result.valid = a.valid && b.valid && c.valid;
  if (!result.valid) {
    return result;
  }
  switch (spec.op) {
    case Op::Constant:
      std::copy_n(v.begin(), channels(spec.type), result.value.begin());
      break;
    case Op::Position:
      std::copy(p.begin(), p.end(), result.value.begin());
      break;
    case Op::CylindricalTPMS:
    case Op::SphericalTPMS:
      result.value[0] = tpms_value(mapped_family(v[0]), mapped_phase(spec, p)) - v[13];
      break;
    case Op::MappedDomain: {
      const double rho = std::hypot(p[0], p[1]);
      const double radius = v[15] == 2 ? length(p) : rho;
      const double a = v[15] == 2 ? p[2] * std::sin(v[3]) - rho * std::cos(v[3]) : v[3] - p[2];
      const double b = v[15] == 2 ? rho * std::cos(v[4]) - p[2] * std::sin(v[4]) : p[2] - v[4];
      result.value[0] = std::max({v[1] - radius, radius - v[2], a, b});
      break;
    }
    case Op::Component:
      result.value[0] = a.value[int(v[0])];
      break;
    case Op::Plane:
      result.value[0] = dot(p, {v[0], v[1], v[2]}) - v[3];
      break;
    case Op::ParameterMap: {
      double t = std::clamp((a.value[0] - v[0]) / (v[1] - v[0]), 0.0, 1.0);
      if (v[4] != 0) {
        t = t * t * (3 - 2 * t);
      }
      result.value[0] = v[2] + (v[3] - v[2]) * t;
      break;
    }
    case Op::Sheet:
      result.valid &= b.value[0] <= c.value[0];
      result.value[0] = std::max(b.value[0] - a.value[0], a.value[0] - c.value[0]);
      break;
    case Op::Lookup: {
      const auto &table = spec.curve;
      const double x = a.value[0];
      result.valid &= x >= table[0] && x <= table[table.size() - 2];
      size_t k = 2;
      while (k + 2 < table.size() && x > table[k]) {
        k += 2;
      }
      const double t = std::clamp((x - table[k - 2]) / (table[k] - table[k - 2]), 0.0, 1.0);
      result.value[0] = table[k - 1] * (1 - t) + table[k + 1] * t;
      break;
    }
    case Op::Sphere:
      result.value[0] = length(sub(p, {v[0], v[1], v[2]})) - v[3];
      break;
    case Op::Box:
      result.value[0] = box_value(p, {v[0], v[1], v[2]}, {v[3], v[4], v[5]});
      break;
    case Op::Cylinder: {
      const Vec3 q = sub(p, {v[0], v[1], v[2]});
      const double r = std::hypot(q[0], q[1]) - v[3], z = std::abs(q[2]) - v[4];
      result.value[0] = std::hypot(std::max(r, 0.0), std::max(z, 0.0)) +
                        std::min(std::max(r, z), 0.0);
      break;
    }
    case Op::Gyroid:
    case Op::SchwarzP:
    case Op::SchwarzD:
    case Op::Lidinoid:
    case Op::Neovius:
    case Op::SplitP: {
      const Vec3 q{p[0] * v[0] + v[3], p[1] * v[1] + v[4], p[2] * v[2] + v[5]};
      const Vec3 s{std::sin(q[0]), std::sin(q[1]), std::sin(q[2])};
      const Vec3 co{std::cos(q[0]), std::cos(q[1]), std::cos(q[2])};
      result.value[0] = spec.op == Op::Gyroid   ? s[0] * co[1] + s[1] * co[2] + s[2] * co[0] :
                        spec.op == Op::SchwarzP ? co[0] + co[1] + co[2] :
                                                  s[0] * s[1] * s[2] + s[0] * co[1] * co[2] +
                                                      co[0] * s[1] * co[2] + co[0] * co[1] * s[2];
      if (spec.op == Op::Lidinoid || spec.op == Op::SplitP) {
        const Vec3 s2{std::sin(2 * q[0]), std::sin(2 * q[1]), std::sin(2 * q[2])};
        const Vec3 c2{std::cos(2 * q[0]), std::cos(2 * q[1]), std::cos(2 * q[2])};
        const double products = c2[0] * c2[1] + c2[1] * c2[2] + c2[2] * c2[0];
        result.value[0] =
            spec.op == Op::Lidinoid ?
                0.5 * (s2[0] * co[1] * s[2] + s2[1] * co[2] * s[0] + s2[2] * co[0] * s[1]) -
                    0.5 * products + 0.15 :
                1.1 * (s2[0] * s[1] * co[2] + s2[1] * s[2] * co[0] + s2[2] * s[0] * co[1]) -
                    0.2 * products - 0.4 * (c2[0] + c2[1] + c2[2]);
      }
      else if (spec.op == Op::Neovius) {
        result.value[0] = 3 * (co[0] + co[1] + co[2]) + 4 * co[0] * co[1] * co[2];
      }
      result.value[0] -= v[6] + p[0] * v[7] + p[1] * v[8] + p[2] * v[9];
      if (node.inputs[0] >= 0) {
        result.value[0] -= a.value[0];
      }
      break;
    }
    case Op::Grid:
    case Op::MeshDistance:
    case Op::SurfaceDistance:
    case Op::BeamNetwork:
    case Op::SkinMask:
      return sample_grid(*node.grid, p);
    case Op::RoundUnion: {
      const double r = v[0];
      result.value[0] = r == 0 ? std::min(a.value[0], b.value[0]) :
                                 std::max(std::min(a.value[0], b.value[0]), r) -
                                     std::hypot(std::max(r - a.value[0], 0.0),
                                                std::max(r - b.value[0], 0.0));
      break;
    }
    default:
      for (int i = 0; i < channels(spec.type); i++) {
        const double av = a.value[i],
                     bv = b.value[channels(spec.type) > 1 && spec.op != Op::Multiply &&
                                          spec.op != Op::Divide ?
                                      i :
                                      0];
        switch (spec.op) {
          case Op::Add:
            result.value[i] = av + bv;
            break;
          case Op::Subtract:
            result.value[i] = av - bv;
            break;
          case Op::Multiply:
            result.value[i] = av * bv;
            break;
          case Op::Divide:
            result.value[i] = av / bv;
            break;
          case Op::Ratio:
            result.value[i] = av / bv;
            break;
          case Op::RegionFromScalar:
            result.value[i] = av * spec.parameters[0];
            break;
          case Op::Negate:
            result.value[i] = -av;
            break;
          case Op::Absolute:
            result.value[i] = std::abs(av);
            break;
          case Op::Sine:
            result.value[i] = std::sin(av);
            break;
          case Op::Cosine:
            result.value[i] = std::cos(av);
            break;
          case Op::SquareRoot:
            result.value[i] = std::sqrt(av);
            break;
          case Op::Minimum:
            result.value[i] = std::min(av, bv);
            break;
          case Op::Maximum:
            result.value[i] = std::max(av, bv);
            break;
          case Op::Mix:
            result.value[i] = av * (1 - c.value[0]) + bv * c.value[0];
            break;
          default:
            break;
        }
      }
      break;
  }
  for (int i = 0; i < channels(spec.type); i++) {
    result.valid &= std::isfinite(result.value[i]);
  }
  return result;
}

static Sample evaluate_to(const Graph::Impl &impl, const Vec3 &p, const int root)
{
  std::array<Sample, 192> values;
  for (int i = 0; i <= root; i++) {
    values[i] = evaluate_node(impl.nodes[i], p, values);
  }
  return values[root];
}
Sample Graph::evaluate(const Vec3 &point) const
{
  Sample result = evaluate_to(*impl, point, impl->root);
  if (definition.clip && output_type == Type::Region) {
    const double domain = box_value(point,
                                    mul(add(definition.minimum, definition.maximum), 0.5),
                                    mul(sub(definition.maximum, definition.minimum), 0.5));
    result.value[0] = std::max(result.value[0], domain);
  }
  return result;
}
std::vector<Sample> Graph::evaluate(const std::vector<Vec3> &points, Control &control) const
{
  if (points.size() > control.max_points || points.size() * sizeof(Sample) > control.max_bytes) {
    throw std::runtime_error("Implicit query point/memory budget exceeded");
  }
  std::vector<Sample> result(points.size());
  threading::parallel_for(IndexRange(points.size()), 1024, [&](IndexRange range) {
    control.check();
    for (const int64_t i : range) {
      result[i] = finite(points[i]) ? evaluate(points[i]) : Sample{{}, false};
    }
  });
  return result;
}
Vec3 Graph::gradient(const Vec3 &point, double step) const
{
  if (channels(output_type) != 1) {
    throw std::runtime_error(
        "Implicit gradient currently requires a scalar output; vector Jacobians are not "
        "implemented");
  }
  if (step <= 0) {
    step = std::max(length(sub(definition.maximum, definition.minimum)) * 1e-6, 1e-8);
  }
  Vec3 gradient;
  for (int axis = 0; axis < 3; axis++) {
    Vec3 a = point, b = point;
    a[axis] += step;
    b[axis] -= step;
    const Sample sa = evaluate(a), sb = evaluate(b);
    gradient[axis] = sa.valid && sb.valid ? (sa.value[0] - sb.value[0]) / (2 * step) :
                                            std::numeric_limits<double>::quiet_NaN();
  }
  return gradient;
}

/* A mesh BVH is deliberately independent of Blender IDs and Python objects. Workers own snapshots.
 */
class Surface {
  struct Branch {
    Vec3 minimum, maximum;
    int start = 0, count = 0, left = -1, right = -1;
  };
  const std::vector<Vec3> &vertices_;
  const std::vector<Triangle> &triangles_;
  std::vector<int> order_;
  std::vector<Branch> branches_;
  Control *control_;
  int build(int begin, int end)
  {
    if (control_) {
      control_->check();
    }
    Branch branch;
    branch.minimum.fill(std::numeric_limits<double>::infinity());
    branch.maximum.fill(-std::numeric_limits<double>::infinity());
    for (int i = begin; i < end; i++) {
      for (const int vertex : triangles_[order_[i]]) {
        for (int axis = 0; axis < 3; axis++) {
          branch.minimum[axis] = std::min(branch.minimum[axis], vertices_[vertex][axis]);
          branch.maximum[axis] = std::max(branch.maximum[axis], vertices_[vertex][axis]);
        }
      }
    }
    const int index = int(branches_.size());
    branches_.push_back(branch);
    if (end - begin <= 8) {
      branches_[index].start = begin;
      branches_[index].count = end - begin;
    }
    else {
      const Vec3 extent = sub(branch.maximum, branch.minimum);
      const int axis = int(std::max_element(extent.begin(), extent.end()) - extent.begin());
      const int middle = (begin + end) / 2;
      std::nth_element(
          order_.begin() + begin,
          order_.begin() + middle,
          order_.begin() + end,
          [&](int a, int b) {
            const Triangle &ta = triangles_[a], &tb = triangles_[b];
            return vertices_[ta[0]][axis] + vertices_[ta[1]][axis] + vertices_[ta[2]][axis] <
                   vertices_[tb[0]][axis] + vertices_[tb[1]][axis] + vertices_[tb[2]][axis];
          });
      const int left = build(begin, middle), right = build(middle, end);
      branches_[index].left = left;
      branches_[index].right = right;
    }
    return index;
  }
  static double triangle_distance_squared(const Vec3 &p,
                                          const Vec3 &a,
                                          const Vec3 &b,
                                          const Vec3 &c)
  {
    const Vec3 ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) {
      return dot(ap, ap);
    }
    const Vec3 bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) {
      return dot(bp, bp);
    }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
      const Vec3 q = sub(p, add(a, mul(ab, d1 / (d1 - d3))));
      return dot(q, q);
    }
    const Vec3 cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) {
      return dot(cp, cp);
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
      const Vec3 q = sub(p, add(a, mul(ac, d2 / (d2 - d6))));
      return dot(q, q);
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
      const Vec3 q = sub(p, add(b, mul(sub(c, b), (d4 - d3) / (d4 - d3 + d5 - d6))));
      return dot(q, q);
    }
    const double inverse = 1 / (va + vb + vc);
    const Vec3 q = sub(p, add(a, add(mul(ab, vb * inverse), mul(ac, vc * inverse))));
    return dot(q, q);
  }
  double bound_distance(const Branch &branch, const Vec3 &p) const
  {
    double result = 0;
    for (int axis = 0; axis < 3; axis++) {
      const double d = std::max(
          {branch.minimum[axis] - p[axis], 0.0, p[axis] - branch.maximum[axis]});
      result += d * d;
    }
    return result;
  }
  void nearest(int index, const Vec3 &p, double &best, int *face = nullptr) const
  {
    const Branch &branch = branches_[index];
    if (bound_distance(branch, p) >= best) {
      return;
    }
    if (branch.count) {
      for (int i = 0; i < branch.count; i++) {
        const Triangle &tri = triangles_[order_[branch.start + i]];
        const double distance = triangle_distance_squared(
            p, vertices_[tri[0]], vertices_[tri[1]], vertices_[tri[2]]);
        if (distance < best) {
          best = distance;
          if (face) {
            *face = order_[branch.start + i];
          }
        }
      }
      return;
    }
    const bool left_first = bound_distance(branches_[branch.left], p) <
                            bound_distance(branches_[branch.right], p);
    nearest(left_first ? branch.left : branch.right, p, best, face);
    nearest(left_first ? branch.right : branch.left, p, best, face);
  }
  void intersections(int index,
                     const Vec3 &p,
                     const Vec3 &direction,
                     std::vector<double> &hits) const
  {
    const Branch &branch = branches_[index];
    double lo = 0, hi = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 3; axis++) {
      if (std::abs(direction[axis]) < 1e-30) {
        if (p[axis] < branch.minimum[axis] || p[axis] > branch.maximum[axis]) {
          return;
        }
        continue;
      }
      const double a = (branch.minimum[axis] - p[axis]) / direction[axis];
      const double b = (branch.maximum[axis] - p[axis]) / direction[axis];
      lo = std::max(lo, std::min(a, b));
      hi = std::min(hi, std::max(a, b));
    }
    if (lo > hi) {
      return;
    }
    if (!branch.count) {
      intersections(branch.left, p, direction, hits);
      intersections(branch.right, p, direction, hits);
      return;
    }
    for (int i = 0; i < branch.count; i++) {
      const Triangle &tri = triangles_[order_[branch.start + i]];
      const Vec3 &a = vertices_[tri[0]];
      const Vec3 ab = sub(vertices_[tri[1]], a), ac = sub(vertices_[tri[2]], a);
      const Vec3 h = cross(direction, ac);
      const double determinant = dot(ab, h);
      if (std::abs(determinant) < 1e-16) {
        continue;
      }
      const Vec3 s = sub(p, a), q = cross(s, ab);
      const double u = dot(s, h) / determinant, v = dot(direction, q) / determinant;
      const double t = dot(ac, q) / determinant;
      if (u >= -1e-10 && v >= -1e-10 && u + v <= 1 + 1e-10 && t > 1e-10) {
        hits.push_back(t);
      }
    }
  }

 public:
  Surface(const std::vector<Vec3> &vertices,
          const std::vector<Triangle> &triangles,
          Control *control = nullptr)
      : vertices_(vertices), triangles_(triangles), order_(triangles.size()), control_(control)
  {
    if (triangles.empty()) {
      throw std::runtime_error("Distance source has no surface");
    }
    std::iota(order_.begin(), order_.end(), 0);
    branches_.reserve(triangles.size() / 3 + 16);
    build(0, int(triangles.size()));
  }
  double distance(const Vec3 &point) const
  {
    double best = std::numeric_limits<double>::infinity();
    nearest(0, point, best);
    return std::sqrt(best);
  }
  std::pair<Vec3, int> project(const Vec3 &point) const
  {
    double best = std::numeric_limits<double>::infinity();
    int face = -1;
    nearest(0, point, best, &face);
    const Triangle &tri = triangles_[face];
    const Vec3 &a = vertices_[tri[0]], &b = vertices_[tri[1]], &c = vertices_[tri[2]];
    const Vec3 normal = cross(sub(b, a), sub(c, a));
    Vec3 projected = sub(point, mul(normal, dot(sub(point, a), normal) / dot(normal, normal)));
    if (std::abs(triangle_distance_squared(projected, a, b, c)) > 1e-20) {
      double closest = std::numeric_limits<double>::infinity();
      for (int i = 0; i < 3; i++) {
        const Vec3 &v = vertices_[tri[i]], &w = vertices_[tri[(i + 1) % 3]];
        const Vec3 edge = sub(w, v);
        const Vec3 q = add(
            v, mul(edge, std::clamp(dot(sub(point, v), edge) / dot(edge, edge), 0.0, 1.0)));
        const double d = dot(sub(point, q), sub(point, q));
        if (d < closest) {
          closest = d;
          projected = q;
        }
      }
    }
    return {projected, face};
  }
  std::vector<double> ray_hits(const Vec3 &point, const Vec3 &direction) const
  {
    std::vector<double> hits;
    intersections(0, point, direction, hits);
    std::sort(hits.begin(), hits.end());
    hits.erase(std::unique(hits.begin(),
                           hits.end(),
                           [](double a, double b) {
                             return std::abs(a - b) <
                                    1e-7 * std::max({1.0, std::abs(a), std::abs(b)});
                           }),
               hits.end());
    return hits;
  }
  bool inside(const Vec3 &point) const
  {
    std::vector<double> hits;
    intersections(0, point, {1, 0.371390676354, 0.217398712403}, hits);
    std::sort(hits.begin(), hits.end());
    int count = 0;
    double previous = -1;
    for (double hit : hits) {
      if (hit - previous > 1e-8 * std::max(1.0, std::abs(hit))) {
        count++;
      }
      previous = hit;
    }
    return (count % 2) != 0;
  }
};

/* A globally indexed tetrahedral grid gives every block exactly the same diagonal and edges. */
struct Edge {
  uint64_t a, b;
  bool operator==(const Edge &other) const
  {
    return a == other.a && b == other.b;
  }
};
struct EdgeHash {
  size_t operator()(const Edge &edge) const
  {
    return size_t(edge.a * 0x9e3779b97f4a7c15ULL ^ edge.b);
  }
};
static Mesh triangulate(const Vec3 &minimum,
                        const Vec3 &step,
                        const std::array<int, 3> &size,
                        const std::vector<float> &values,
                        Control &control,
                        Statistics &statistics,
                        const bool regularize_intersections = false)
{
  Mesh mesh;
  std::unordered_map<Edge, int, EdgeHash> edges;
  const int offsets[8][3] = {
      {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
  const int tetrahedra[6][4] = {
      {0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}, {0, 5, 1, 6}};
  for (int z = 0; z < size[2] - 1; z++) {
    control.check();
    for (int y = 0; y < size[1] - 1; y++) {
      for (int x = 0; x < size[0] - 1; x++) {
        uint64_t ids[8];
        Vec3 points[8];
        double field[8];
        bool positive = false, negative = false;
        for (int i = 0; i < 8; i++) {
          const int ix = x + offsets[i][0], iy = y + offsets[i][1], iz = z + offsets[i][2];
          ids[i] = (uint64_t(iz) * size[1] + iy) * size[0] + ix;
          points[i] = {
              minimum[0] + ix * step[0], minimum[1] + iy * step[1], minimum[2] + iz * step[2]};
          field[i] = values[ids[i]];
          /* A shared symbolic perturbation avoids zero edges and degenerate nodal triangles. */
          if (std::abs(field[i]) < 1e-10) {
            field[i] = 1e-10;
          }
          positive |= field[i] > 0;
          negative |= field[i] < 0;
        }
        if (!(positive && negative)) {
          statistics.empty_cells++;
          continue;
        }
        for (const auto &tet : tetrahedra) {
          int inside[4], outside[4], ni = 0, no = 0;
          for (int i : tet) {
            if (field[i] < 0) {
              inside[ni++] = i;
            }
            else {
              outside[no++] = i;
            }
          }
          if (ni == 0 || ni == 4) {
            continue;
          }
          auto vertex = [&](int a, int b) {
            const double exact_t = field[a] / (field[a] - field[b]);
            /* Network unions can cross arbitrarily near a sampling vertex.
             * Keep distinct edge identities and the original triangle topology,
             * but keep intersections away from endpoints before Float32 storage
             * collapses tiny triangles. The displacement is bounded by 1e-4
             * times the longest grid diagonal and recorded for every mesh. */
            const double t = regularize_intersections ? std::clamp(exact_t, 1e-4, 1 - 1e-4) :
                                                        exact_t;
            if (t != exact_t) {
              statistics.vertex_adjustment_error = std::max(statistics.vertex_adjustment_error,
                                                            std::abs(t - exact_t) *
                                                                length(sub(points[b], points[a])));
            }
            const Edge edge{std::min(ids[a], ids[b]), std::max(ids[a], ids[b])};
            const auto found = edges.find(edge);
            if (found != edges.end()) {
              return found->second;
            }
            const int index = int(mesh.vertices.size());
            mesh.vertices.push_back(add(points[a], mul(sub(points[b], points[a]), t)));
            edges.emplace(edge, index);
            return index;
          };
          /* Winding comes from the primal tetrahedron, independent of tiny
           * intersection displacements and the orientation of a sliver face. */
          auto face = [&](int a, int b, int c, const bool reverse) {
            if (reverse) {
              std::swap(b, c);
            }
            mesh.triangles.push_back({a, b, c});
          };
          if (ni == 1 || no == 1) {
            const int one = ni == 1 ? inside[0] : outside[0];
            const int *others = ni == 1 ? outside : inside;
            const double orientation = dot(
                cross(sub(points[others[1]], points[one]), sub(points[others[2]], points[one])),
                sub(points[others[0]], points[one]));
            const bool reverse = (ni == 1 ? orientation : -orientation) < 0;
            face(vertex(one, others[0]), vertex(one, others[1]), vertex(one, others[2]), reverse);
          }
          else {
            const int a = vertex(inside[0], outside[0]), b = vertex(inside[0], outside[1]);
            const int c = vertex(inside[1], outside[1]), d = vertex(inside[1], outside[0]);
            const bool reverse = dot(cross(sub(points[outside[0]], points[inside[0]]),
                                           sub(points[outside[1]], points[inside[0]])),
                                     sub(points[inside[1]], points[inside[0]])) < 0;
            face(a, b, c, reverse);
            face(a, c, d, reverse);
          }
        }
        if (mesh.triangles.size() > control.max_triangles ||
            edges.size() * 64ULL + mesh.vertices.size() * sizeof(Vec3) +
                    mesh.triangles.size() * sizeof(Triangle) + values.size() * sizeof(float) >
                control.max_bytes)
        {
          throw std::runtime_error("Implicit mesh triangle/memory budget exceeded");
        }
      }
    }
  }
  return mesh;
}

static std::vector<float> sample_volume(const Vec3 &minimum,
                                        const Vec3 &step,
                                        const std::array<int, 3> &size,
                                        const std::function<Sample(const Vec3 &)> &evaluate,
                                        Control &control)
{
  const uint64_t count = uint64_t(size[0]) * size[1] * size[2];
  if (count > control.max_points || count * 4 > control.max_bytes) {
    throw std::runtime_error("Implicit sample point/memory budget exceeded");
  }
  std::vector<float> values(count);
  threading::parallel_for(IndexRange(size[2]), 1, [&](IndexRange range) {
    for (int64_t z : range) {
      control.check();
      for (int y = 0; y < size[1]; y++) {
        for (int x = 0; x < size[0]; x++) {
          const Vec3 p{
              minimum[0] + x * step[0], minimum[1] + y * step[1], minimum[2] + z * step[2]};
          const Sample sample = evaluate(p);
          if (!sample.valid || !std::isfinite(float(sample.value[0]))) {
            throw std::runtime_error("Implicit field undefined in sampling domain");
          }
          values[(uint64_t(z) * size[1] + y) * size[0] + x] = float(sample.value[0]);
        }
      }
    }
  });
  return values;
}
/* A conservative block test includes a one-cell halo. No sample replaced by a
 * constant can be incident to a boundary cell; blocks share global edge IDs. */
static std::vector<float> sample_adaptive(const Graph &graph,
                                          const Vec3 &minimum,
                                          const Vec3 &step,
                                          const std::array<int, 3> &size,
                                          Control &control,
                                          Statistics &statistics)
{
  const uint64_t count = uint64_t(size[0]) * size[1] * size[2];
  if (count > control.max_points || count * 4 > control.max_bytes) {
    throw std::runtime_error("Implicit adaptive grid point/memory budget exceeded");
  }
  std::vector<float> values(count);
  std::atomic<uint64_t> evaluations{0}, skipped{0};
  constexpr int block = 8;
  const std::array<int, 3> blocks{
      (size[0] + block - 1) / block, (size[1] + block - 1) / block, (size[2] + block - 1) / block};
  const int64_t total = int64_t(blocks[0]) * blocks[1] * blocks[2];
  threading::parallel_for(IndexRange(total), 1, [&](IndexRange range) {
    for (int64_t index : range) {
      control.check();
      const int begin[3] = {int(index % blocks[0]) * block,
                            int(index / blocks[0] % blocks[1]) * block,
                            int(index / (int64_t(blocks[0]) * blocks[1])) * block};
      int end[3];
      Vec3 center, half;
      for (int axis = 0; axis < 3; axis++) {
        end[axis] = std::min(begin[axis] + block, size[axis]);
        center[axis] = minimum[axis] + (begin[axis] + end[axis] - 1) * 0.5 * step[axis];
        half[axis] = (end[axis] - begin[axis] + 1) * 0.5 * step[axis];
      }
      const Sample middle = graph.evaluate(center);
      if (!middle.valid) {
        throw std::runtime_error("Adaptive field undefined at block center");
      }
      const bool skip = std::isfinite(graph.statistics.lipschitz) &&
                        std::abs(middle.value[0]) >
                            graph.statistics.lipschitz * length(half) + 1e-8;
      uint64_t local_evaluations = 1;
      for (int z = begin[2]; z < end[2]; z++) {
        for (int y = begin[1]; y < end[1]; y++) {
          for (int x = begin[0]; x < end[0]; x++) {
            double value = middle.value[0];
            if (!skip) {
              const Vec3 point{
                  minimum[0] + x * step[0], minimum[1] + y * step[1], minimum[2] + z * step[2]};
              const Sample sample = graph.evaluate(point);
              if (!sample.valid) {
                throw std::runtime_error("Implicit field undefined in active block");
              }
              value = sample.value[0];
              local_evaluations++;
            }
            if (!std::isfinite(float(value))) {
              throw std::runtime_error("Implicit float storage overflow");
            }
            values[(uint64_t(z) * size[1] + y) * size[0] + x] = float(value);
          }
        }
      }
      evaluations.fetch_add(local_evaluations, std::memory_order_relaxed);
      skipped.fetch_add(skip, std::memory_order_relaxed);
    }
  });
  statistics.evaluated_points = evaluations.load();
  statistics.skipped_blocks = skipped.load();
  return values;
}

static void grid_bounds(Grid &grid, Control &control)
{
  Vec3 derivative{};
  for (int z = 0; z < grid.size[2]; z++) {
    control.check();
    for (int y = 0; y < grid.size[1]; y++) {
      for (int x = 0; x < grid.size[0]; x++) {
        const int p[3] = {x, y, z};
        const size_t index = ((size_t(z) * grid.size[1] + y) * grid.size[0] + x) * grid.channels;
        for (int axis = 0; axis < 3; axis++) {
          int q[3] = {x, y, z};
          if (p[axis] + 1 == grid.size[axis] && !grid.periodic) {
            continue;
          }
          q[axis] = (q[axis] + 1) % grid.size[axis];
          const size_t next = ((size_t(q[2]) * grid.size[1] + q[1]) * grid.size[0] + q[0]) *
                              grid.channels;
          for (int c = 0; c < grid.channels; c++) {
            derivative[axis] = std::max(
                derivative[axis],
                std::abs(double(grid.values[next + c]) - grid.values[index + c]) /
                    grid.step[axis]);
          }
        }
      }
    }
  }
  grid.lipschitz = length(derivative) * std::sqrt(double(grid.channels));
}

static std::shared_ptr<Grid> distance_grid(const Definition &definition,
                                           const Graph::Impl &impl,
                                           const CompiledNode &node,
                                           Control &control,
                                           Statistics &statistics)
{
  const auto start = std::chrono::steady_clock::now();
  const auto &parameters = node.specification.parameters;
  auto grid = std::make_shared<Grid>();
  const bool mesh_source = node.specification.op == Op::MeshDistance;
  grid->periodic = !mesh_source && parameters[0] > 0 && parameters[1] > 0 && parameters[2] > 0;
  if (!mesh_source && !grid->periodic &&
      (parameters[0] != 0 || parameters[1] != 0 || parameters[2] != 0))
  {
    throw std::runtime_error("Distance periods must be three positive lengths or three zeros");
  }
  if (grid->periodic) {
    const CompiledNode &compiled_source = impl.nodes[node.inputs[0]];
    const Node &source = compiled_source.specification;
    if ((source.op != Op::Gyroid && source.op != Op::SchwarzP && source.op != Op::SchwarzD &&
         source.op != Op::Lidinoid && source.op != Op::Neovius && source.op != Op::SplitP) ||
        source.parameters[7] != 0 || source.parameters[8] != 0 || source.parameters[9] != 0)
    {
      throw std::runtime_error(
          "Periodic distance requires a verified periodic preset; use bounded reconstruction for "
          "general fields");
    }
    if (compiled_source.inputs[0] >= 0 &&
        impl.nodes[compiled_source.inputs[0]].specification.op != Op::Constant)
    {
      throw std::runtime_error(
          "Periodic surface distance requires a constant formula-level input");
    }
    for (int axis = 0; axis < 3; axis++) {
      const double cycles = source.parameters[axis] * parameters[axis] / (2 * std::numbers::pi);
      if (std::abs(cycles) < 1e-8 || std::abs(cycles - std::round(cycles)) > 1e-8) {
        throw std::runtime_error("Distance period disagrees with source phase frequency");
      }
    }
  }
  const int resolution = int(parameters[3]);
  const bool mapped_source = !mesh_source &&
                             (impl.nodes[node.inputs[0]].specification.op == Op::CylindricalTPMS ||
                              impl.nodes[node.inputs[0]].specification.op == Op::SphericalTPMS);
  Vec3 source_minimum, source_step;
  std::array<int, 3> source_size;
  for (int axis = 0; axis < 3; axis++) {
    if (grid->periodic) {
      grid->origin[axis] = -parameters[axis] * 0.5;
      grid->step[axis] = parameters[axis] / resolution;
      grid->size[axis] = resolution;
      source_minimum[axis] = -parameters[axis];
      source_step[axis] = grid->step[axis];
      source_size[axis] = resolution * 2 + 1;
    }
    else {
      const double extent = definition.maximum[axis] - definition.minimum[axis];
      grid->origin[axis] = definition.minimum[axis] - extent * 0.1;
      grid->step[axis] = extent * 1.2 / resolution;
      grid->size[axis] = resolution + 1;
      /* Mapped charts exclude their singular axis/poles and only need a bounded
       * physical halo. Do not tessellate many irrelevant exterior angular cells
       * and exhaust the source-triangle budget before displaying a default. */
      const double halo = mapped_source ? .1 : .25;
      source_minimum[axis] = grid->origin[axis] - extent * halo;
      source_step[axis] = grid->step[axis];
      source_size[axis] = int(std::ceil(extent * (1.2 + 2 * halo) / source_step[axis])) + 1;
    }
  }
  Mesh generated;
  const std::vector<Vec3> *vertices = &node.specification.vertices;
  const std::vector<Triangle> *triangles = &node.specification.triangles;
  if (!mesh_source) {
    const auto values = sample_volume(
        source_minimum,
        source_step,
        source_size,
        [&](const Vec3 &p) { return evaluate_to(impl, p, node.inputs[0]); },
        control);
    generated = triangulate(source_minimum, source_step, source_size, values, control, statistics);
    vertices = &generated.vertices;
    triangles = &generated.triangles;
    grid->position_error = length(source_step);
    statistics.evaluated_points += values.size();
  }
  else {
    std::unordered_map<Edge, std::pair<int, int>, EdgeHash> edges;
    for (const Triangle &tri : *triangles) {
      for (int i = 0; i < 3; i++) {
        const int a = tri[i], b = tri[(i + 1) % 3];
        if (a < 0 || b < 0 || a >= int(vertices->size()) || b >= int(vertices->size()) || a == b) {
          throw std::runtime_error("Invalid host triangle index");
        }
        const Edge key{uint64_t(std::min(a, b)), uint64_t(std::max(a, b))};
        auto &entry = edges[key];
        entry.first++;
        entry.second += a < b ? 1 : -1;
      }
      if (length(cross(sub((*vertices)[tri[1]], (*vertices)[tri[0]]),
                       sub((*vertices)[tri[2]], (*vertices)[tri[0]]))) <= 1e-16)
      {
        throw std::runtime_error("Degenerate host triangle");
      }
    }
    for (const auto &entry : edges) {
      if (entry.second.first != 2 || entry.second.second != 0) {
        throw std::runtime_error("Host distance requires a closed consistently oriented mesh");
      }
    }
  }
  control.check();
  const Surface surface(*vertices, *triangles, &control);
  grid->values = sample_volume(
      grid->origin,
      grid->step,
      grid->size,
      [&](const Vec3 &p) {
        const double distance = surface.distance(p);
        const bool inside = mesh_source ? surface.inside(p) :
                                          evaluate_to(impl, p, node.inputs[0]).value[0] < 0;
        Sample sample;
        sample.value[0] = inside ? -distance : distance;
        return sample;
      },
      control);
  grid->position_error += length(grid->step);
  grid->source_key = hex(node.signature);
  grid_bounds(*grid, control);
  statistics.distance_seconds += seconds(start);
  statistics.evaluated_points += grid->values.size();
  statistics.grids_built++;
  return grid;
}

#include "implicit_material.inc"

static void validate_type(const Node &node,
                          const std::vector<CompiledNode> &compiled,
                          const std::array<int, 3> &inputs)
{
  auto require = [&](bool condition) {
    if (!condition) {
      throw std::runtime_error("Invalid implicit node type/units/arity: " + node.id);
    }
  };
  const int n = int(node.inputs.size());
  const Type a = n > 0 ? compiled[inputs[0]].specification.type : Type::Scalar;
  const Type b = n > 1 ? compiled[inputs[1]].specification.type : Type::Scalar;
  switch (node.op) {
    case Op::Constant:
      require(n == 0 && node.type != Type::Distance);
      break;
    case Op::Position:
      require(n == 0 && node.type == Type::Vector);
      break;
    case Op::CylindricalTPMS:
    case Op::SphericalTPMS:
    case Op::MappedDomain: {
      const auto &v = node.parameters;
      const bool sphere = node.op == Op::SphericalTPMS ||
                          (node.op == Op::MappedDomain && v[15] == 2);
      require(n == 0 && node.type == (node.op == Op::MappedDomain ? Type::Region : Type::Scalar));
      require(v[0] >= 0 && v[0] <= 5 && v[0] == std::floor(v[0]) && v[1] > 0 && v[2] > v[1] &&
              v[4] > v[3] && v[5] >= 3 && v[5] <= 128 && v[5] == std::floor(v[5]) && v[6] > 0 &&
              v[7] > 0 && v[7] / v[6] >= .5 && v[7] / v[6] <= 2 && v[8] > 0);
      require(!sphere ||
              (v[3] > 0 && v[4] < std::numbers::pi && v[8] <= 64 && v[8] == std::floor(v[8])));
      require(sphere || (v[9] > 0 && v[9] / v[8] >= .5 && v[9] / v[8] <= 2));
      require(node.op != Op::MappedDomain || v[15] == 1 || v[15] == 2);
      break;
    }
    case Op::BeamNetwork:
      require(n == 0 && node.type == Type::Length && !node.vertices.empty() &&
              !node.edges.empty() && node.parameters[3] >= 8 && node.parameters[3] <= 128 &&
              node.parameters[3] == std::floor(node.parameters[3]));
      break;
    case Op::Component:
      require(n == 1 && (a == Type::Vector || a == Type::Tensor) && node.parameters[0] >= 0 &&
              node.parameters[0] < channels(a) &&
              node.parameters[0] == std::floor(node.parameters[0]) &&
              ((a == Type::Vector && node.type == Type::Length) ||
               (a == Type::Tensor && node.type == Type::Scalar)));
      break;
    case Op::Plane:
      require(n == 0 && node.type == Type::Distance &&
              std::abs(length({node.parameters[0], node.parameters[1], node.parameters[2]}) - 1) <
                  1e-10);
      break;
    case Op::ParameterMap:
      require(n == 1 && channels(a) == 1 &&
              (node.type == Type::Scalar || node.type == Type::Length) &&
              node.parameters[1] > node.parameters[0] &&
              (node.parameters[4] == 0 || node.parameters[4] == 1));
      break;
    case Op::Sheet:
      require(n == 3 && length_type(a) && length_type(b) &&
              length_type(compiled[inputs[2]].specification.type) && node.type == Type::Region);
      break;
    case Op::Lookup:
      require(n == 1 && a == Type::Scalar &&
              (node.type == Type::Scalar || node.type == Type::Length) && node.curve.size() >= 4 &&
              node.curve.size() <= 2050 && node.curve.size() % 2 == 0);
      for (size_t i = 0; i < node.curve.size(); i += 2) {
        require(std::isfinite(node.curve[i]) && std::isfinite(node.curve[i + 1]) &&
                (i == 0 ||
                 (node.curve[i] > node.curve[i - 2] && node.curve[i + 1] >= node.curve[i - 1])));
      }
      break;
    case Op::Sphere:
    case Op::Box:
    case Op::Cylinder:
      require(n == 0 && node.type == Type::Distance && node.parameters[3] > 0);
      if (node.op == Op::Box) {
        require(node.parameters[4] > 0 && node.parameters[5] > 0);
      }
      if (node.op == Op::Cylinder) {
        require(node.parameters[4] > 0);
      }
      break;
    case Op::Gyroid:
    case Op::SchwarzP:
    case Op::SchwarzD:
    case Op::Lidinoid:
    case Op::Neovius:
    case Op::SplitP:
      require(n <= 1 && node.type == Type::Scalar && (n == 0 || a == Type::Scalar));
      break;
    case Op::Grid:
      require(n == 0 && node.grid && node.grid->channels == channels(node.type));
      require(node.type != Type::Distance && node.parameters[0] >= 0 && node.parameters[0] <= 16 &&
              node.parameters[0] == std::floor(node.parameters[0]));
      break;
    case Op::MeshDistance:
      require(n == 0 && node.type == Type::Length && node.parameters[3] >= 8 &&
              node.parameters[3] <= 128 && node.parameters[3] == std::floor(node.parameters[3]));
      break;
    case Op::SkinMask:
      require(n == 0 && node.type == Type::Length && node.parameters[3] >= 8 &&
              node.parameters[3] <= 128 && node.parameters[3] == std::floor(node.parameters[3]) &&
              !node.face_indices.empty());
      break;
    case Op::RoundUnion:
      require(n == 2 && length_type(a) && length_type(b) && node.type == Type::Region &&
              node.parameters[0] >= 0);
      require(node.parameters[0] == 0 || (node.parameters[0] <= node.parameters[1] &&
                                          node.parameters[0] <= node.parameters[2] &&
                                          node.parameters[0] <= node.parameters[3] * 0.5));
      break;
    case Op::SurfaceDistance:
      require(n == 1 && channels(a) == 1 && node.type == Type::Length && node.parameters[3] >= 8 &&
              node.parameters[3] <= 128 && node.parameters[3] == std::floor(node.parameters[3]));
      break;
    case Op::Add:
    case Op::Subtract:
    case Op::Minimum:
    case Op::Maximum:
      require(n == 2 && ((a == b && node.type == a && a != Type::Distance) ||
                         (length_type(a) && length_type(b) &&
                          (node.type == Type::Length || node.type == Type::Region))));
      break;
    case Op::Multiply:
    case Op::Divide:
      require(n == 2 && b == Type::Scalar &&
              (node.type == a || (length_type(a) && node.type == Type::Length)) &&
              node.type != Type::Distance);
      break;
    case Op::Ratio:
      require(n == 2 && length_type(a) && length_type(b) && node.type == Type::Scalar);
      break;
    case Op::RegionFromScalar:
      require(n == 1 && a == Type::Scalar && node.type == Type::Region &&
              std::abs(node.parameters[0]) > 0);
      break;
    case Op::Negate:
    case Op::Absolute:
      require(n == 1 && (node.type == a || (length_type(a) && node.type == Type::Length)) &&
              node.type != Type::Distance);
      break;
    case Op::Sine:
    case Op::Cosine:
    case Op::SquareRoot:
      require(n == 1 && a == Type::Scalar && node.type == Type::Scalar);
      break;
    case Op::Mix:
      require(n == 3 && a == b && compiled[inputs[2]].specification.type == Type::Scalar &&
              node.type == a && node.type != Type::Distance);
      break;
  }
}

std::shared_ptr<Graph> compile(Definition definition,
                               const std::shared_ptr<const Graph> &previous,
                               Control &control)
{
  const auto start = std::chrono::steady_clock::now();
  control.check();
  if (definition.version != 1 || definition.id.empty() || definition.nodes.empty() ||
      definition.nodes.size() > 192 || !finite(definition.minimum) ||
      !finite(definition.maximum) || !(definition.millimeters_per_unit > 0) ||
      !std::isfinite(definition.millimeters_per_unit) ||
      !std::isfinite(definition.minimum_feature) || definition.minimum_feature < 0)
  {
    throw std::runtime_error("Invalid implicit graph version, identity, nodes or units");
  }
  for (int axis = 0; axis < 3; axis++) {
    if (definition.minimum[axis] >= definition.maximum[axis]) {
      throw std::runtime_error("Invalid implicit graph domain");
    }
  }
  auto graph = std::make_shared<Graph>();
  auto impl = std::make_shared<Graph::Impl>();
  graph->definition = std::move(definition);
  std::unordered_map<std::string, int> names;
  for (int i = 0; i < int(graph->definition.nodes.size()); i++) {
    const Node &node = graph->definition.nodes[i];
    if (node.id.empty() || !names.emplace(node.id, i).second || node.inputs.size() > 3) {
      throw std::runtime_error("Duplicate/invalid implicit node identity or arity");
    }
    for (double value : node.parameters) {
      if (!std::isfinite(value)) {
        throw std::runtime_error("Nonfinite implicit node parameter");
      }
    }
  }
  std::unordered_map<uint64_t, const CompiledNode *> old;
  if (previous) {
    for (const auto &node : previous->impl->nodes) {
      old[node.signature] = &node;
    }
  }
  std::vector<int> visited(graph->definition.nodes.size(), 0), indices(visited.size(), -1);
  uint64_t topology = 1469598103934665603ULL;
  std::function<int(int)> visit = [&](int index) {
    if (visited[index] == 1) {
      throw std::runtime_error("Implicit dependency cycle");
    }
    if (visited[index] == 2) {
      return indices[index];
    }
    visited[index] = 1;
    const Node &source = graph->definition.nodes[index];
    CompiledNode node;
    node.specification = source;
    uint64_t hash = hash_string(1469598103934665603ULL, source.id);
    hash = hash_bytes(hash, &source.op, sizeof(source.op));
    hash = hash_bytes(hash, &source.type, sizeof(source.type));
    topology = hash_string(topology, source.id);
    topology = hash_bytes(topology, &source.op, sizeof(source.op));
    topology = hash_bytes(topology, &source.type, sizeof(source.type));
    for (int i = 0; i < int(source.inputs.size()); i++) {
      const auto found = names.find(source.inputs[i]);
      if (found == names.end()) {
        throw std::runtime_error("Missing implicit dependency: " + source.inputs[i]);
      }
      node.inputs[i] = visit(found->second);
      const uint64_t input_hash = impl->nodes[node.inputs[i]].signature;
      hash = hash_bytes(hash, &input_hash, sizeof(input_hash));
      topology = hash_string(topology, source.inputs[i]);
    }
    validate_type(source, impl->nodes, node.inputs);
    hash = hash_bytes(hash, source.parameters.data(), sizeof(source.parameters));
    hash = hash_string(hash, source.source_key);
    hash = hash_bytes(hash, source.curve.data(), source.curve.size() * sizeof(double));
    hash = hash_bytes(hash, graph->definition.minimum.data(), sizeof(Vec3));
    hash = hash_bytes(hash, graph->definition.maximum.data(), sizeof(Vec3));
    if (source.grid) {
      hash = hash_bytes(hash, source.grid->origin.data(), sizeof(Vec3));
      hash = hash_bytes(hash, source.grid->step.data(), sizeof(Vec3));
      hash = hash_bytes(hash, source.grid->size.data(), sizeof(source.grid->size));
      hash = hash_bytes(hash, &source.grid->periodic, sizeof(bool));
      hash = hash_bytes(
          hash, source.grid->values.data(), source.grid->values.size() * sizeof(float));
    }
    if (!source.vertices.empty()) {
      hash = hash_bytes(hash, source.vertices.data(), source.vertices.size() * sizeof(Vec3));
      hash = hash_bytes(hash, source.triangles.data(), source.triangles.size() * sizeof(Triangle));
      hash = hash_bytes(hash, source.edges.data(), source.edges.size() * sizeof(source.edges[0]));
      hash = hash_bytes(
          hash, source.face_indices.data(), source.face_indices.size() * sizeof(int));
    }
    if ((source.op == Op::MeshDistance || source.op == Op::SurfaceDistance) &&
        !(source.parameters[0] > 0 && source.parameters[1] > 0 && source.parameters[2] > 0))
    {
      hash = hash_bytes(hash, graph->definition.minimum.data(), sizeof(Vec3));
      hash = hash_bytes(hash, graph->definition.maximum.data(), sizeof(Vec3));
    }
    node.signature = hash;
    const auto reused = old.find(hash);
    if (reused != old.end()) {
      node.grid = reused->second->grid;
      node.lipschitz = reused->second->lipschitz;
      node.magnitude = reused->second->magnitude;
      graph->statistics.reused_nodes++;
      graph->statistics.grids_reused += bool(node.grid);
    }
    else {
      const CompiledNode *a = node.inputs[0] < 0 ? nullptr : &impl->nodes[node.inputs[0]];
      const CompiledNode *b = node.inputs[1] < 0 ? nullptr : &impl->nodes[node.inputs[1]];
      Vec3 domain_absolute;
      for (int axis = 0; axis < 3; axis++) {
        domain_absolute[axis] = std::max(std::abs(graph->definition.minimum[axis]),
                                         std::abs(graph->definition.maximum[axis]));
      }
      const double domain_radius = length(domain_absolute);
      switch (source.op) {
        case Op::Constant:
          node.magnitude = 0;
          for (int i = 0; i < channels(source.type); i++) {
            node.magnitude = std::max(node.magnitude, std::abs(source.parameters[i]));
          }
          break;
        case Op::Position:
          node.lipschitz = 1;
          node.magnitude = domain_radius;
          break;
        case Op::CylindricalTPMS:
        case Op::SphericalTPMS:
          /* Angular coordinates are singular outside the excluded chart. Only
           * physical-space distance reconstruction is displayable as material. */
          node.lipschitz = std::numeric_limits<double>::infinity();
          node.magnitude = 13 + std::abs(source.parameters[13]);
          break;
        case Op::MappedDomain:
          node.lipschitz = 1;
          node.magnitude = domain_radius + source.parameters[2] + std::abs(source.parameters[3]) +
                           std::abs(source.parameters[4]);
          break;
        case Op::BeamNetwork: {
          const auto began = std::chrono::steady_clock::now();
          node.grid = network_distance_grid(graph->definition, source, control);
          grid_bounds(*std::const_pointer_cast<Grid>(node.grid), control);
          std::const_pointer_cast<Grid>(node.grid)->source_key = hex(hash);
          graph->statistics.distance_seconds += seconds(began);
          graph->statistics.grids_built++;
          break;
        }
        case Op::Plane:
          node.lipschitz = 1;
          node.magnitude = domain_radius + std::abs(source.parameters[3]);
          break;
        case Op::ParameterMap:
          node.lipschitz = a->lipschitz *
                           std::abs((source.parameters[3] - source.parameters[2]) /
                                    (source.parameters[1] - source.parameters[0])) *
                           (source.parameters[4] != 0 ? 1.5 : 1);
          node.magnitude = std::max(std::abs(source.parameters[2]),
                                    std::abs(source.parameters[3]));
          break;
        case Op::Sheet: {
          const auto &c = impl->nodes[node.inputs[2]];
          node.lipschitz = a->lipschitz + std::max(b->lipschitz, c.lipschitz);
          node.magnitude = a->magnitude + std::max(b->magnitude, c.magnitude);
          break;
        }
        case Op::Lookup:
          for (size_t i = 2; i < source.curve.size(); i += 2) {
            node.lipschitz = std::max(node.lipschitz,
                                      (source.curve[i + 1] - source.curve[i - 1]) /
                                          (source.curve[i] - source.curve[i - 2]));
          }
          node.lipschitz *= a->lipschitz;
          node.magnitude = std::max(std::abs(source.curve[1]), std::abs(source.curve.back()));
          break;
        case Op::Sphere:
        case Op::Box:
        case Op::Cylinder:
          node.lipschitz = 1;
          node.magnitude =
              domain_radius +
              length({source.parameters[0], source.parameters[1], source.parameters[2]}) +
              std::abs(source.parameters[3]) + std::abs(source.parameters[4]) +
              std::abs(source.parameters[5]);
          break;
        case Op::Gyroid:
        case Op::SchwarzP:
        case Op::SchwarzD:
        case Op::Lidinoid:
        case Op::Neovius:
        case Op::SplitP:
          node.lipschitz =
              length({source.parameters[0], source.parameters[1], source.parameters[2]}) *
                  (source.op == Op::SchwarzP ? 1 :
                   source.op == Op::Gyroid   ? 2 :
                   source.op == Op::SchwarzD ? 4 :
                   source.op == Op::Neovius  ? 7 :
                   source.op == Op::Lidinoid ? 4 :
                                               6) +
              length({source.parameters[7], source.parameters[8], source.parameters[9]});
          node.magnitude = 13 + std::abs(source.parameters[6]) + domain_radius * node.lipschitz;
          if (a) {
            node.lipschitz += a->lipschitz;
            node.magnitude += a->magnitude;
          }
          break;
        case Op::Grid: {
          node.grid = source.grid;
          if (source.parameters[0] > 0) {
            auto smooth = std::make_shared<Grid>(*source.grid);
            for (int iteration = 0; iteration < int(source.parameters[0]); iteration++) {
              control.check();
              auto values = smooth->values;
              for (int z = 0; z < smooth->size[2]; z++)
                for (int y = 0; y < smooth->size[1]; y++)
                  for (int x = 0; x < smooth->size[0]; x++)
                    for (int c = 0; c < smooth->channels; c++) {
                      double sum = 0;
                      for (int axis = 0; axis < 3; axis++)
                        for (int d : {-1, 1}) {
                          int q[3] = {x, y, z};
                          q[axis] += d;
                          q[axis] = smooth->periodic ?
                                        (q[axis] + smooth->size[axis]) % smooth->size[axis] :
                                        std::clamp(q[axis], 0, smooth->size[axis] - 1);
                          sum += smooth->values[((size_t(q[2]) * smooth->size[1] + q[1]) *
                                                     smooth->size[0] +
                                                 q[0]) *
                                                    smooth->channels +
                                                c];
                        }
                      const size_t index = ((size_t(z) * smooth->size[1] + y) * smooth->size[0] +
                                            x) *
                                               smooth->channels +
                                           c;
                      values[index] = float((sum + 2 * smooth->values[index]) / 8);
                    }
              smooth->values = std::move(values);
            }
            node.grid = smooth;
          }
          auto mutable_grid = std::const_pointer_cast<Grid>(node.grid);
          grid_bounds(*mutable_grid, control);
          mutable_grid->source_key = hex(hash);
          graph->statistics.grids_built++;
          break;
        }
        case Op::MeshDistance:
        case Op::SurfaceDistance:
          node.grid = distance_grid(graph->definition, *impl, node, control, graph->statistics);
          break;
        case Op::SkinMask:
          node.grid = skin_mask_grid(graph->definition, node, control);
          graph->statistics.grids_built++;
          break;
        case Op::RoundUnion:
          node.lipschitz = source.parameters[0] == 0 ? std::max(a->lipschitz, b->lipschitz) :
                                                       std::hypot(a->lipschitz, b->lipschitz);
          node.magnitude = a->magnitude + b->magnitude + source.parameters[0];
          break;
        case Op::Multiply:
          node.lipschitz = a->magnitude * b->lipschitz + b->magnitude * a->lipschitz;
          node.magnitude = a->magnitude * b->magnitude;
          break;
        case Op::Divide:
        case Op::Ratio:
          if (b->specification.op != Op::Constant || b->specification.parameters[0] == 0) {
            node.lipschitz = std::numeric_limits<double>::infinity();
            node.magnitude = std::numeric_limits<double>::infinity();
          }
          else {
            node.lipschitz = a->lipschitz / std::abs(b->specification.parameters[0]);
            node.magnitude = a->magnitude / std::abs(b->specification.parameters[0]);
          }
          break;
        case Op::RegionFromScalar:
          node.lipschitz = a->lipschitz * std::abs(source.parameters[0]);
          node.magnitude = a->magnitude * std::abs(source.parameters[0]);
          break;
        case Op::Add:
        case Op::Subtract:
          node.lipschitz = a->lipschitz + b->lipschitz;
          node.magnitude = a->magnitude + b->magnitude;
          break;
        case Op::Minimum:
        case Op::Maximum:
          node.lipschitz = std::max(a->lipschitz, b->lipschitz);
          node.magnitude = std::max(a->magnitude, b->magnitude);
          break;
        case Op::Sine:
        case Op::Cosine:
          node.lipschitz = a->lipschitz;
          node.magnitude = 1;
          break;
        case Op::SquareRoot:
          node.lipschitz = std::numeric_limits<double>::infinity();
          node.magnitude = std::sqrt(a->magnitude);
          break;
        case Op::Mix: {
          const auto &c = impl->nodes[node.inputs[2]];
          node.lipschitz = a->lipschitz * (1 + c.magnitude) + b->lipschitz * c.magnitude +
                           (a->magnitude + b->magnitude) * c.lipschitz;
          node.magnitude = a->magnitude * (1 + c.magnitude) + b->magnitude * c.magnitude;
          break;
        }
        default:
          node.lipschitz = a->lipschitz;
          node.magnitude = a->magnitude;
          break;
      }
      if (node.grid) {
        node.lipschitz = node.grid->lipschitz;
        node.magnitude = 0;
        for (float value : node.grid->values) {
          if (!std::isfinite(value)) {
            throw std::runtime_error("Nonfinite sampled field");
          }
          node.magnitude = std::max(node.magnitude, std::abs(double(value)));
        }
      }
    }
    if (node.grid) {
      graph->statistics.grid_bytes += node.grid->values.size() * sizeof(float);
      graph->statistics.source_position_error = std::max(graph->statistics.source_position_error,
                                                         node.grid->position_error);
      if (graph->statistics.grid_bytes > control.max_bytes) {
        throw std::runtime_error("Implicit distance cache memory budget exceeded");
      }
    }
    /* Resource snapshots are owned by grids, not duplicated in every compiled node. */
    node.specification.vertices.clear();
    node.specification.triangles.clear();
    node.specification.edges.clear();
    node.specification.face_indices.clear();
    const int result = int(impl->nodes.size());
    impl->nodes.push_back(std::move(node));
    visited[index] = 2;
    indices[index] = result;
    return result;
  };
  const auto root = names.find(graph->definition.root);
  if (root == names.end()) {
    throw std::runtime_error("Missing implicit root");
  }
  impl->root = visit(root->second);
  /* Unreachable invalid/cyclic nodes are rejected too: a saved graph has a single clear meaning.
   */
  for (int i = 0; i < int(visited.size()); i++) {
    visit(i);
  }
  graph->output_type = impl->nodes[impl->root].specification.type;
  material_host_safety(graph->definition, *impl, control);
  graph->statistics.nodes = int(impl->nodes.size());
  uint64_t graph_hash = impl->nodes[impl->root].signature;
  graph_hash = hash_bytes(graph_hash, &graph->definition.clip, sizeof(bool));
  graph_hash = hash_bytes(graph_hash, &graph->definition.millimeters_per_unit, sizeof(double));
  graph_hash = hash_bytes(graph_hash, &graph->definition.minimum_feature, sizeof(double));
  graph->statistics.signature = hex(graph_hash);
  graph->statistics.topology_signature = hex(topology);
  graph->statistics.lipschitz = impl->nodes[impl->root].lipschitz;
  if (graph->output_type == Type::Region && graph->definition.clip) {
    graph->statistics.lipschitz = std::max(graph->statistics.lipschitz, 1.0);
  }
  graph->impl = std::move(impl);
  if (graph->output_type == Type::Region) {
    int material = 0, valid = 0;
    /* Incommensurate sampling avoids aliases with integer cell arrays. This is
     * feedback for saturated defaults, not a global porosity certificate. */
    for (int i = 0; i < 1024; i++) {
      if (i % 128 == 0) {
        control.check();
      }
      Vec3 point;
      const double increment[3] = {0.7548776662466927, 0.5698402909980532, 0.438579021167};
      for (int a = 0; a < 3; a++) {
        const double t = std::fmod(0.5 + (i + 1) * increment[a], 1.0);
        point[a] = graph->definition.minimum[a] +
                   (graph->definition.maximum[a] - graph->definition.minimum[a]) * t;
      }
      const Sample sample = graph->evaluate(point);
      valid += sample.valid;
      material += sample.valid && sample.value[0] < 0;
    }
    if (valid == 1024) {
      graph->statistics.sampled_material_fraction = double(material) / valid;
    }
  }
  graph->statistics.compile_seconds = seconds(start);
  return graph;
}

std::vector<double> calibrate(const Graph &graph,
                              const int resolution,
                              const int knots,
                              Control &control)
{
  if (resolution < 8 || resolution > 128 || knots < 3 || knots > 1025 ||
      channels(graph.output_type) != 1 || graph.definition.clip)
  {
    throw std::runtime_error(
        "Calibration requires an unclipped scalar field, resolution 8..128 and 3..1025 knots");
  }
  const size_t count = size_t(resolution) * resolution * resolution;
  if (count > control.max_points || count * sizeof(double) > control.max_bytes) {
    throw std::runtime_error("Calibration budget exceeded");
  }
  std::vector<double> samples(count);
  threading::parallel_for(IndexRange(resolution), 1, [&](IndexRange range) {
    for (const int z : range) {
      control.check();
      for (int y = 0; y < resolution; y++)
        for (int x = 0; x < resolution; x++) {
          const int index[3] = {x, y, z};
          Vec3 point;
          for (int axis = 0; axis < 3; axis++) {
            point[axis] = graph.definition.minimum[axis] +
                          (index[axis] + 0.5) / resolution *
                              (graph.definition.maximum[axis] - graph.definition.minimum[axis]);
          }
          const Sample value = graph.evaluate(point);
          if (!value.valid || value.value[0] < 0) {
            throw std::runtime_error(
                "Calibration needs finite nonnegative magnitude throughout its domain");
          }
          samples[(size_t(z) * resolution + y) * resolution + x] = value.value[0];
        }
    }
  });
  std::sort(samples.begin(), samples.end());
  control.check();
  std::vector<double> table;
  for (int i = 0; i < knots; i++) {
    const double density = double(i) / (knots - 1), q = density * (samples.size() - 1);
    const size_t lo = size_t(q), hi = std::min(lo + 1, samples.size() - 1);
    table.push_back(density);
    table.push_back(samples[lo] + (samples[hi] - samples[lo]) * (q - lo));
  }
  return table;
}

Mesh extract_mesh(const Graph &graph, const double step, Control &control)
{
  control.check();
  if (!std::isfinite(step) || step <= 0 || channels(graph.output_type) != 1) {
    throw std::runtime_error("Invalid implicit mesh step or output type");
  }
  if (graph.definition.minimum_feature > 0 && step * 3 > graph.definition.minimum_feature) {
    throw std::runtime_error("Minimum physical feature requires at least three final samples");
  }
  Vec3 minimum, actual_step;
  std::array<int, 3> size;
  for (int axis = 0; axis < 3; axis++) {
    const double extent = graph.definition.maximum[axis] - graph.definition.minimum[axis];
    const double cells = std::ceil(extent / step);
    if (cells > 2048) {
      throw std::runtime_error("Implicit mesh axis budget exceeded");
    }
    actual_step[axis] = extent / cells;
    minimum[axis] = graph.definition.minimum[axis] - actual_step[axis] * 0.5;
    size[axis] = int(cells) + 2;
  }
  Statistics statistics = graph.statistics;
  statistics.evaluated_points = 0;
  statistics.skipped_blocks = 0;
  statistics.empty_cells = 0;
  const auto sample_start = std::chrono::steady_clock::now();
  auto values = sample_adaptive(graph, minimum, actual_step, size, control, statistics);
  statistics.sample_seconds = seconds(sample_start);
  const auto mesh_start = std::chrono::steady_clock::now();
  const bool regularize = std::any_of(
      graph.definition.nodes.begin(), graph.definition.nodes.end(), [](const Node &n) {
        return n.op == Op::BeamNetwork || n.op == Op::SkinMask ||
               (n.op == Op::RoundUnion && n.parameters[0] > 0);
      });
  Mesh mesh = triangulate(minimum, actual_step, size, values, control, statistics, regularize);
  statistics.mesh_seconds = seconds(mesh_start);
  mesh.statistics = statistics;
  mesh.step = *std::max_element(actual_step.begin(), actual_step.end());
  refine_material(graph, mesh, control);
  return mesh;
}

bool MeshTopology::closed() const
{
  return boundary_edges == 0 && nonmanifold_edges == 0 && orientation_conflicts == 0 &&
         degenerate_faces == 0 && unused_vertices == 0 && !component_euler.empty();
}

MeshTopology mesh_topology(const Mesh &mesh, Control &control)
{
  MeshTopology result;
  std::vector<int> parents(mesh.vertices.size());
  std::iota(parents.begin(), parents.end(), 0);
  std::vector<bool> used(mesh.vertices.size(), false);
  std::unordered_map<Edge, std::pair<int, int>, EdgeHash> edges;
  auto root = [&](int index) {
    while (parents[index] != index) {
      parents[index] = parents[parents[index]];
      index = parents[index];
    }
    return index;
  };
  for (size_t index = 0; index < mesh.triangles.size(); index++) {
    if ((index & 4095) == 0) {
      control.check();
    }
    const Triangle &tri = mesh.triangles[index];
    const Vec3 &a = mesh.vertices[tri[0]], &b = mesh.vertices[tri[1]], &c = mesh.vertices[tri[2]];
    result.degenerate_faces += length(cross(sub(b, a), sub(c, a))) < 1e-18;
    result.signed_volume += dot(a, cross(b, c)) / 6;
    for (int i = 0; i < 3; i++) {
      const int a = tri[i], b = tri[(i + 1) % 3];
      used[a] = true;
      parents[root(a)] = root(b);
      auto &edge = edges[{uint64_t(std::min(a, b)), uint64_t(std::max(a, b))}];
      edge.first++;
      edge.second += a < b ? 1 : -1;
    }
    if (edges.size() * 64ULL + parents.size() * 8ULL > control.max_bytes) {
      throw std::runtime_error("Implicit topology memory budget exceeded");
    }
  }
  std::unordered_map<int, int64_t> euler;
  for (int i = 0; i < int(parents.size()); i++) {
    if (used[i]) {
      euler[root(i)]++;
    }
    else {
      result.unused_vertices++;
    }
  }
  for (const auto &[edge, count] : edges) {
    result.boundary_edges += count.first == 1;
    result.nonmanifold_edges += count.first > 2;
    result.orientation_conflicts += count.first == 2 && count.second != 0;
    euler[root(int(edge.a))]--;
  }
  std::unordered_map<int, double> component_volumes;
  for (const Triangle &tri : mesh.triangles) {
    euler[root(tri[0])]++;
    component_volumes[root(tri[0])] += dot(mesh.vertices[tri[0]],
                                           cross(mesh.vertices[tri[1]], mesh.vertices[tri[2]])) /
                                       6;
  }
  for (const auto &[component, volume] : component_volumes) {
    result.material_components += volume > 0;
    result.cavity_shells += volume < 0;
  }
  for (const auto &[component, value] : euler) {
    result.component_euler.push_back(value);
  }
  std::sort(result.component_euler.begin(), result.component_euler.end());
  return result;
}

MeshComparison compare_meshes(const Mesh &coarse,
                              const Mesh &fine,
                              const int samples_per_direction,
                              Control &control)
{
  const auto started = std::chrono::steady_clock::now();
  if (samples_per_direction < 16 || samples_per_direction > 65536) {
    throw std::runtime_error("Invalid implicit convergence sample budget");
  }
  MeshComparison result;
  result.coarse = mesh_topology(coarse, control);
  result.fine = mesh_topology(fine, control);
  result.coarse_step = coarse.step;
  result.coarse_statistics = coarse.statistics;
  result.fine_step = fine.step;
  result.samples_per_direction = samples_per_direction;
  result.topology_stable = result.coarse.closed() && result.fine.closed() &&
                           result.coarse.component_euler == result.fine.component_euler;
  result.volume_delta_percent = std::abs(result.coarse.signed_volume - result.fine.signed_volume) /
                                std::max(std::abs(result.fine.signed_volume), 1e-30) * 100;
  auto sample = [&](const Mesh &source, const Mesh &target) {
    control.check();
    const Surface surface(target.vertices, target.triangles, &control);
    std::vector<double> cumulative;
    cumulative.reserve(source.triangles.size());
    double area = 0;
    for (const Triangle &tri : source.triangles) {
      area += length(cross(sub(source.vertices[tri[1]], source.vertices[tri[0]]),
                           sub(source.vertices[tri[2]], source.vertices[tri[0]])));
      cumulative.push_back(area);
    }
    if (!(area > 0)) {
      throw std::runtime_error("Convergence requires nonempty surfaces");
    }
    for (int i = 0; i < samples_per_direction; i++) {
      if ((i & 63) == 0) {
        control.check();
      }
      const double id = i + 0.379049;
      const size_t index = std::lower_bound(cumulative.begin(),
                                            cumulative.end(),
                                            id / samples_per_direction * area) -
                           cumulative.begin();
      const Triangle &tri = source.triangles[index];
      const double u = std::sqrt(std::fmod(id * 0.754877666, 1.0));
      const double v = std::fmod(id * 0.569840291, 1.0);
      const Vec3 point = add(
          mul(source.vertices[tri[0]], 1 - u),
          add(mul(source.vertices[tri[1]], u * (1 - v)), mul(source.vertices[tri[2]], u * v)));
      result.sampled_position_error = std::max(result.sampled_position_error,
                                               surface.distance(point));
    }
    for (int axis = 0; axis < 3; axis++) {
      const auto bounds = std::minmax_element(
          source.vertices.begin(), source.vertices.end(), [&](const Vec3 &a, const Vec3 &b) {
            return a[axis] < b[axis];
          });
      for (const Vec3 *point : {&*bounds.first, &*bounds.second}) {
        result.sampled_position_error = std::max(result.sampled_position_error,
                                                 surface.distance(*point));
      }
    }
  };
  sample(coarse, fine);
  sample(fine, coarse);
  result.seconds = seconds(started);
  return result;
}

bool ray_cast(const Graph &graph,
              const Vec3 &origin,
              const Vec3 &direction,
              const double tolerance,
              const double max_distance,
              Vec3 &point,
              Vec3 &normal,
              Control &control)
{
  if (!finite(origin) || !finite(direction) || length(direction) < 1e-12 || tolerance <= 0 ||
      !std::isfinite(tolerance) || !std::isfinite(max_distance) || max_distance <= 0 ||
      !std::isfinite(graph.statistics.lipschitz) || graph.statistics.lipschitz <= 0)
  {
    throw std::runtime_error("Ray query requires finite inputs and a bounded field");
  }
  const Vec3 ray = mul(direction, 1 / length(direction));
  double lo = 0, hi = max_distance;
  for (int axis = 0; axis < 3; axis++) {
    if (std::abs(ray[axis]) < 1e-15) {
      if (origin[axis] < graph.definition.minimum[axis] ||
          origin[axis] > graph.definition.maximum[axis])
      {
        return false;
      }
      continue;
    }
    const double a = (graph.definition.minimum[axis] - origin[axis]) / ray[axis];
    const double b = (graph.definition.maximum[axis] - origin[axis]) / ray[axis];
    lo = std::max(lo, std::min(a, b));
    hi = std::min(hi, std::max(a, b));
  }
  if (lo > hi) {
    return false;
  }
  const double bound = std::max(graph.statistics.lipschitz, 1e-9);
  double previous_t = lo, previous_value = 0;
  for (int i = 0; i < 2048 && lo <= hi; i++) {
    if (i % 32 == 0) {
      control.check();
    }
    point = add(origin, mul(ray, lo));
    const Sample sample = graph.evaluate(point);
    if (!sample.valid) {
      throw std::runtime_error("Ray left the sampled field domain");
    }
    const bool boundary_cap = i == 0 && lo > 0 && graph.definition.clip &&
                              graph.output_type == Type::Region &&
                              evaluate_to(*graph.impl, point, graph.impl->root).value[0] <= 0;
    const bool bracket = i > 0 && (sample.value[0] < 0) != (previous_value < 0);
    if (bracket) {
      double left = previous_t, right = lo;
      for (int iteration = 0; iteration < 16; iteration++) {
        const double middle = (left + right) * 0.5;
        const Sample value = graph.evaluate(add(origin, mul(ray, middle)));
        if (!value.valid) {
          throw std::runtime_error("Ray bracket left valid field domain");
        }
        if ((value.value[0] < 0) == (previous_value < 0)) {
          left = middle;
        }
        else {
          right = middle;
        }
      }
      point = add(origin, mul(ray, (left + right) * 0.5));
    }
    if (sample.value[0] == 0 || bracket || boundary_cap) {
      normal = graph.gradient(point, tolerance * 0.25);
      const double n = length(normal);
      if (!finite(normal) || n < 1e-15) {
        return false;
      }
      normal = mul(normal, 1 / n);
      return true;
    }
    previous_value = sample.value[0];
    previous_t = lo;
    lo += std::max(std::abs(sample.value[0]) / bound * 0.9, tolerance * 0.2);
  }
  return false;
}

std::vector<std::shared_ptr<const Grid>> Graph::shader_grids() const
{
  std::vector<std::shared_ptr<const Grid>> grids;
  for (int i = 0; i <= impl->root; i++) {
    const auto &node = impl->nodes[i];
    if (node.grid) {
      if (node.grid->channels != 1) {
        throw std::runtime_error("Display needs scalar sampled fields");
      }
      grids.push_back(node.grid);
    }
  }
  if (grids.size() > 12) {
    throw std::runtime_error("Implicit display texture budget exceeded");
  }
  return grids;
}
std::vector<float> Graph::shader_parameters() const
{
  std::vector<float> result(192 * 16, 0);
  for (size_t i = 0; i < impl->nodes.size(); i++) {
    std::transform(impl->nodes[i].specification.parameters.begin(),
                   impl->nodes[i].specification.parameters.end(),
                   result.begin() + i * 16,
                   [](double value) {
                     if (!std::isfinite(float(value))) {
                       throw std::runtime_error(
                           "Implicit display parameter exceeds Float32 range");
                     }
                     return float(value);
                   });
  }
  return result;
}
std::string Graph::shader_source() const
{
  if (channels(output_type) != 1 || !std::isfinite(statistics.lipschitz)) {
    throw std::runtime_error("Implicit display requires a scalar field with a conservative bound");
  }
  std::ostringstream s;
  s << std::setprecision(10) << std::scientific;
  s << "float field_box(vec3 p, vec3 c, vec3 h) { vec3 q=abs(p-c)-h; return "
       "length(max(q,vec3(0)))+min(max(q.x,max(q.y,q.z)),0.0); }\n";
  s << "float field_phase(float x,float lo,float hi,float a,float b) { "
       "float t=clamp(x-lo,0.0,hi-lo), k=(b-a)/(hi-lo); "
       "float v=abs(b-a)<1e-8*max(a,b) ? t/a : log(1.0+k*t/a)/k; "
       "return 6.28318530718*(v+min(x-lo,0.0)/a+max(x-hi,0.0)/b); }\n";
  s << "float field_tpms(int family,vec3 q) { vec3 a=sin(q),b=cos(q),a2=sin(2.0*q),b2=cos(2.0*q); "
       "if(family==0) return a.x*b.y+a.y*b.z+a.z*b.x; "
       "if(family==1) return b.x+b.y+b.z; "
       "if(family==2) return a.x*a.y*a.z+a.x*b.y*b.z+b.x*a.y*b.z+b.x*b.y*a.z; "
       "if(family==4) return 3.0*(b.x+b.y+b.z)+4.0*b.x*b.y*b.z; "
       "float products=b2.x*b2.y+b2.y*b2.z+b2.z*b2.x; "
       "if(family==3) return .5*(a2.x*b.y*a.z+a2.y*b.z*a.x+a2.z*b.x*a.y)-.5*products+.15; "
       "return 1.1*(a2.x*a.y*b.z+a2.y*a.z*b.x+a2.z*a.x*b.y)-.2*products-.4*(b2.x+b2.y+b2.z); }\n";
  int grid_index = 0;
  for (int i = 0; i <= impl->root; i++) {
    const auto &node = impl->nodes[i];
    const Node &spec = node.specification;
    const std::string type = channels(spec.type) == 3 ? "vec3" : "float";
    if (channels(spec.type) == 6) {
      throw std::runtime_error("Tensor fields are queried, not displayed as solids");
    }
    const std::string a = "f" + std::to_string(node.inputs[0]) + "(p)";
    const std::string b = "f" + std::to_string(node.inputs[1]) + "(p)";
    const std::string c = "f" + std::to_string(node.inputs[2]) + "(p)";
    const std::string v = "field_params.data[" + std::to_string(i * 4) + "]";
    const std::string w = "field_params.data[" + std::to_string(i * 4 + 1) + "]";
    const std::string u = "field_params.data[" + std::to_string(i * 4 + 2) + "]";
    const std::string tail = "field_params.data[" + std::to_string(i * 4 + 3) + "]";
    s << type << " f" << i << "(vec3 p) { ";
    switch (spec.op) {
      case Op::Constant:
        s << "return " << v << (type == "vec3" ? ".xyz" : ".x");
        break;
      case Op::Position:
        s << "return p";
        break;
      case Op::CylindricalTPMS:
      case Op::SphericalTPMS: {
        const bool sphere = spec.op == Op::SphericalTPMS;
        s << "float r=" << (sphere ? "length(p)" : "length(p.xy)")
          << "; vec3 q=vec3(field_phase(r," << v << ".y," << v << ".z," << w << ".z," << w
          << ".w)+" << u << ".z," << w << ".y*atan(p.y,p.x)+" << u << ".w,";
        if (sphere) {
          s << "6.28318530718*" << u << ".x*(atan(length(p.xy),p.z)-" << v << ".w)/(" << w << ".x-"
            << v << ".w)";
        }
        else {
          s << "field_phase(p.z," << v << ".w," << w << ".x," << u << ".x," << u << ".y)";
        }
        s << "+" << tail << ".x); return field_tpms(int(" << v << ".x+.5),q)-" << tail << ".y";
        break;
      }
      case Op::MappedDomain: {
        const auto &p = spec.parameters;
        if (p[15] == 2) {
          s << "float rho=length(p.xy); return max(max(" << p[1] << "-length(p),length(p)-" << p[2]
            << "),max(p.z*" << std::sin(p[3]) << "-rho*" << std::cos(p[3]) << ",rho*"
            << std::cos(p[4]) << "-p.z*" << std::sin(p[4]) << "))";
        }
        else {
          s << "float r=length(p.xy); return max(max(" << p[1] << "-r,r-" << p[2] << "),max("
            << p[3] << "-p.z,p.z-" << p[4] << "))";
        }
        break;
      }
      case Op::Component:
        s << "return " << a << "[" << int(spec.parameters[0]) << "]";
        break;
      case Op::Add:
        s << "return " << a << "+" << b;
        break;
      case Op::Subtract:
        s << "return " << a << "-" << b;
        break;
      case Op::Multiply:
        s << "return " << a << "*" << b;
        break;
      case Op::Divide:
        s << "return " << a << "/" << b;
        break;
      case Op::Ratio:
        s << "return " << a << "/" << b;
        break;
      case Op::RegionFromScalar:
        s << "return " << a << "*" << v << ".x";
        break;
      case Op::Negate:
        s << "return -" << a;
        break;
      case Op::Absolute:
        s << "return abs(" << a << ")";
        break;
      case Op::Sine:
        s << "return sin(" << a << ")";
        break;
      case Op::Cosine:
        s << "return cos(" << a << ")";
        break;
      case Op::SquareRoot:
        s << "return sqrt(" << a << ")";
        break;
      case Op::Minimum:
        s << "return min(" << a << "," << b << ")";
        break;
      case Op::RoundUnion:
        s << "float r=" << v << ".x; return r==0.0?min(" << a << "," << b << "):max(min(" << a
          << "," << b << "),r)-length(max(vec2(r-" << a << ",r-" << b << "),vec2(0.0)))";
        break;
      case Op::Maximum:
        s << "return max(" << a << "," << b << ")";
        break;
      case Op::Mix:
        s << "return mix(" << a << "," << b << "," << c << ")";
        break;
      case Op::Plane:
        s << "return dot(p," << v << ".xyz)-" << v << ".w";
        break;
      case Op::ParameterMap:
        s << "float t=clamp((" << a << "-" << v << ".x)/(" << v << ".y-" << v << ".x),0.0,1.0); ";
        s << "if (" << w << ".x!=0.0) t=t*t*(3.0-2.0*t); return mix(" << v << ".z," << v
          << ".w,t)";
        break;
      case Op::Sheet:
        s << "return max(" << b << "-" << a << "," << a << "-" << c << ")";
        break;
      case Op::Lookup:
        s << "float x=" << a << "; ";
        for (size_t k = 2; k < spec.curve.size(); k += 2) {
          s << "if(x<=" << spec.curve[k] << ") return mix(" << spec.curve[k - 1] << ","
            << spec.curve[k + 1] << ",clamp((x-" << spec.curve[k - 2] << ")/"
            << spec.curve[k] - spec.curve[k - 2] << ",0.0,1.0)); ";
        }
        s << "return " << spec.curve.back();
        break;
      case Op::Sphere:
        s << "return length(p-" << v << ".xyz)-" << v << ".w";
        break;
      case Op::Box:
        s << "return field_box(p," << v << ".xyz,vec3(" << v << ".w," << w << ".xy))";
        break;
      case Op::Cylinder:
        s << "vec3 q=p-" << v << ".xyz; vec2 d=vec2(length(q.xy)-" << v << ".w,abs(q.z)-" << w
          << ".x); return length(max(d,vec2(0)))+min(max(d.x,d.y),0.0)";
        break;
      case Op::Gyroid:
      case Op::SchwarzP:
      case Op::SchwarzD:
      case Op::Lidinoid:
      case Op::Neovius:
      case Op::SplitP:
        s << "vec3 q=p*" << v << ".xyz+vec3(" << v << ".w," << w
          << ".xy); vec3 a=sin(q),b=cos(q); return ";
        s << (spec.op == Op::Gyroid ?
                  "a.x*b.y+a.y*b.z+a.z*b.x" :
              spec.op == Op::SchwarzP ?
                  "b.x+b.y+b.z" :
              spec.op == Op::SchwarzD ?
                  "a.x*a.y*a.z+a.x*b.y*b.z+b.x*a.y*b.z+b.x*b.y*a.z" :
              spec.op == Op::Neovius ?
                  "3.0*(b.x+b.y+b.z)+4.0*b.x*b.y*b.z" :
              spec.op == Op::Lidinoid ?
                  "0.5*(sin(2.0*q.x)*b.y*a.z+sin(2.0*q.y)*b.z*a.x+sin(2.0*q.z)*b.x*a.y)-0.5*(cos("
                  "2.0*q.x)*cos(2.0*q.y)+cos(2.0*q.y)*cos(2.0*q.z)+cos(2.0*q.z)*cos(2.0*q.x))+0."
                  "15" :
                  "1.1*(sin(2.0*q.x)*a.y*b.z+sin(2.0*q.y)*a.z*b.x+sin(2.0*q.z)*a.x*b.y)-0.2*(cos("
                  "2.0*q.x)*cos(2.0*q.y)+cos(2.0*q.y)*cos(2.0*q.z)+cos(2.0*q.z)*cos(2.0*q.x))-0.4*"
                  "(cos(2.0*q.x)+cos(2.0*q.y)+cos(2.0*q.z))");
        s << "-" << w << ".z-dot(p,vec3(" << w << ".w," << u << ".xy))";
        if (node.inputs[0] >= 0) {
          s << "-" << a;
        }
        break;
      case Op::Grid:
      case Op::MeshDistance:
      case Op::BeamNetwork:
      case Op::SkinMask:
      case Op::SurfaceDistance: {
        const Grid &grid = *node.grid;
        if (!grid.periodic) {
          for (int axis = 0; axis < 3; axis++) {
            if (definition.minimum[axis] < grid.origin[axis] - 1e-8 ||
                definition.maximum[axis] >
                    grid.origin[axis] + grid.step[axis] * (grid.size[axis] - 1) + 1e-8)
            {
              throw std::runtime_error(
                  "Implicit display grid does not cover the valid design domain");
            }
          }
        }
        s << "vec3 q=(p-vec3(" << grid.origin[0] << "," << grid.origin[1] << "," << grid.origin[2]
          << "))/vec3(" << grid.step[0] << "," << grid.step[1] << "," << grid.step[2] << "); ";
        if (grid.periodic) {
          s << "q=mod(q,vec3(" << grid.size[0] << "," << grid.size[1] << "," << grid.size[2]
            << ")); ";
        }
        s << "return texture(field_grid" << grid_index++ << ",(q+vec3(0.5))/vec3(" << grid.size[0]
          << "," << grid.size[1] << "," << grid.size[2] << ")).r";
        break;
      }
    }
    s << "; }\n";
  }
  s << "float field_value(vec3 p) { return f" << impl->root << "(p); }\n";
  s << "float field_material_hint(vec3 p) { ";
  for (const auto &node : impl->nodes) {
    if (node.specification.op == Op::RoundUnion && node.specification.parameters[0] > 0) {
      const double radius = node.specification.parameters[0];
      s << "float a=f" << node.inputs[0] << "(p),b=f" << node.inputs[1] << "(p); if(abs(a)<"
        << radius * 2 << "&&abs(b)<" << radius * 2 << ") return "
        << (statistics.source_position_error > radius * .25 ? 2 : 1) << ".0; ";
      break;
    }
  }
  s << "return 0.0; }\n";
  return s.str();
}

}  // namespace blender::geometry::implicit
