/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/* Included after the snapshot BVH. These operations never access Blender IDs. */
static std::shared_ptr<Grid> skin_mask_grid(const Definition &definition,
                                            const CompiledNode &node,
                                            Control &control)
{
  const Node &source = node.specification;
  std::vector<bool> selected(source.triangles.size(), false);
  for (const int face : source.face_indices) {
    if (face < 0 || face >= int(selected.size()) || selected[face]) {
      throw std::runtime_error("SkinMask has duplicate or invalid triangle identities");
    }
    selected[face] = true;
  }
  std::unordered_map<Edge, std::pair<int, int>, EdgeHash> adjacency;
  for (size_t i = 0; i < source.triangles.size(); i++) {
    control.check();
    const Triangle &triangle = source.triangles[i];
    for (int j = 0; j < 3; j++) {
      const int a = triangle[j], b = triangle[(j + 1) % 3];
      if (a < 0 || b < 0 || a >= int(source.vertices.size()) || b >= int(source.vertices.size()) ||
          a == b)
      {
        throw std::runtime_error("SkinMask has an invalid host triangle");
      }
      auto &entry = adjacency[{uint64_t(std::min(a, b)), uint64_t(std::max(a, b))}];
      entry.first++;
      entry.second += selected[i];
    }
    if (length(cross(sub(source.vertices[triangle[1]], source.vertices[triangle[0]]),
                     sub(source.vertices[triangle[2]], source.vertices[triangle[0]]))) <= 1e-16)
    {
      throw std::runtime_error("SkinMask has a degenerate host triangle");
    }
  }
  std::vector<Edge> boundary;
  for (const auto &[edge, counts] : adjacency) {
    if (counts.first != 2) {
      throw std::runtime_error("SkinMask requires a closed manifold host snapshot");
    }
    if (counts.second == 1) {
      boundary.push_back(edge);
    }
  }
  if (boundary.size() > 100000) {
    throw std::runtime_error("SkinMask boundary budget exceeded");
  }
  std::vector<Triangle> selected_triangles, open_triangles;
  for (size_t i = 0; i < source.triangles.size(); i++) {
    (selected[i] ? selected_triangles : open_triangles).push_back(source.triangles[i]);
  }
  const Surface selected_surface(source.vertices, selected_triangles, &control);
  std::unique_ptr<Surface> open_surface;
  if (!open_triangles.empty()) {
    open_surface = std::make_unique<Surface>(source.vertices, open_triangles, &control);
  }
  auto grid = std::make_shared<Grid>();
  for (int axis = 0; axis < 3; axis++) {
    const double extent = definition.maximum[axis] - definition.minimum[axis];
    grid->origin[axis] = definition.minimum[axis] - extent * .1;
    grid->step[axis] = extent * 1.2 / source.parameters[3];
    grid->size[axis] = int(source.parameters[3]) + 1;
  }
  grid->values = sample_volume(
      grid->origin,
      grid->step,
      grid->size,
      [&](const Vec3 &p) {
        /* The two face-set distances agree on selection boundaries. Their
         * difference extends the surface selection continuously into the host.
         * Assigning a signed magnitude from just the nearest triangle jumps at
         * medial-axis ties and can create artificial sub-voxel cavity shells. */
        Sample result;
        result.value[0] = open_surface ? selected_surface.distance(p) - open_surface->distance(p) :
                                         -length(sub(definition.maximum, definition.minimum));
        return result;
      },
      control);
  grid->position_error = length(grid->step);
  grid->source_key = hex(node.signature);
  grid_bounds(*grid, control);
  return grid;
}

static int material_node(const Graph &graph, const std::string &id)
{
  for (int i = 0; i < int(graph.impl->nodes.size()); i++) {
    if (graph.impl->nodes[i].specification.id == id) {
      return i;
    }
  }
  return -1;
}

static void material_host_safety(const Definition &definition,
                                 const Graph::Impl &impl,
                                 Control &control)
{
  double radius = 0, thickness = 0;
  for (const auto &n : impl.nodes) {
    if (n.specification.op == Op::RoundUnion) {
      radius = std::max(radius, n.specification.parameters[0]);
      thickness = n.specification.parameters[1];
    }
  }
  if (radius <= 0) {
    return;
  }
  for (const Node &host : definition.nodes) {
    if (host.op != Op::MeshDistance) {
      continue;
    }
    const Surface surface(host.vertices, host.triangles, &control);
    const double epsilon = length(sub(definition.maximum, definition.minimum)) * 1e-7;
    const size_t stride = std::max(size_t(1), host.triangles.size() / 512);
    for (size_t i = 0; i < host.triangles.size(); i += stride) {
      control.check();
      const Triangle &t = host.triangles[i];
      const Vec3 &a = host.vertices[t[0]], &b = host.vertices[t[1]], &c = host.vertices[t[2]];
      const Vec3 center = mul(add(add(a, b), c), 1.0 / 3);
      Vec3 normal = cross(sub(b, a), sub(c, a));
      normal = mul(normal, 1 / length(normal));
      const auto hits = surface.ray_hits(sub(center, mul(normal, epsilon)), mul(normal, -1));
      if (!hits.empty() && hits[0] + epsilon < thickness + 2 * radius) {
        throw std::runtime_error(
            "Blend rejected at thin host wall, cavity or end cap: insufficient inward clearance");
      }
    }
    std::unordered_map<Edge, Vec3, EdgeHash> normals;
    for (const Triangle &t : host.triangles) {
      control.check();
      Vec3 normal = cross(sub(host.vertices[t[1]], host.vertices[t[0]]),
                          sub(host.vertices[t[2]], host.vertices[t[0]]));
      normal = mul(normal, 1 / length(normal));
      for (int j = 0; j < 3; j++) {
        const int a = t[j], b = t[(j + 1) % 3];
        const Edge edge{uint64_t(std::min(a, b)), uint64_t(std::max(a, b))};
        const auto found = normals.find(edge);
        if (found == normals.end()) {
          normals.emplace(edge, normal);
        }
        else {
          const double angle = std::acos(std::clamp(dot(normal, found->second), -1.0, 1.0));
          if (angle > .1 && radius * 4 * angle > length(sub(host.vertices[a], host.vertices[b]))) {
            throw std::runtime_error(
                "Blend rejected at high curvature, narrow boundary or sharp host corner");
          }
        }
      }
    }
  }
}

static double node_value(const Graph &graph, const int node, const Vec3 &point)
{
  return evaluate_to(*graph.impl, point, node).value[0];
}

static Vec3 node_gradient(const Graph &graph, const int node, const Vec3 &p, const double h)
{
  Vec3 result;
  for (int axis = 0; axis < 3; axis++) {
    Vec3 a = p, b = p;
    a[axis] += h;
    b[axis] -= h;
    result[axis] = (node_value(graph, node, a) - node_value(graph, node, b)) / (2 * h);
  }
  return result;
}

/* Conforming edge splits share midpoint identities with adjacent coarse faces.
 * Project only the smooth blend patch, with a displacement and triangle guard.
 * Projecting a cap or a min/max crease can collapse several vertices onto a
 * different material sheet, even when the field residual decreases. */
static void refine_material(const Graph &graph, Mesh &mesh, Control &control)
{
  const CompiledNode *blend = nullptr;
  for (const auto &node : graph.impl->nodes) {
    if (node.specification.op == Op::RoundUnion && node.specification.parameters[0] > 0) {
      blend = &node;
      break;
    }
  }
  if (!blend) {
    return;
  }
  const double radius = blend->specification.parameters[0];
  const double target = std::min(mesh.step, radius / 4);
  const auto active = [&](const Vec3 &p) {
    const double a = node_value(graph, blend->inputs[0], p);
    const double b = node_value(graph, blend->inputs[1], p);
    return a > radius * .02 && b > radius * .02 && a < radius * .98 && b < radius * .98;
  };
  for (int iteration = 0; iteration < 6; iteration++) {
    std::unordered_map<Edge, int, EdgeHash> splits;
    for (const Triangle &triangle : mesh.triangles) {
      control.check();
      const Vec3 center = mul(add(add(mesh.vertices[triangle[0]], mesh.vertices[triangle[1]]),
                                  mesh.vertices[triangle[2]]),
                              1.0 / 3);
      if (!active(center)) {
        continue;
      }
      for (int edge = 0; edge < 3; edge++) {
        const int a = triangle[edge], b = triangle[(edge + 1) % 3];
        if (length(sub(mesh.vertices[a], mesh.vertices[b])) > target * 1.01) {
          splits.emplace(Edge{uint64_t(std::min(a, b)), uint64_t(std::max(a, b))}, -1);
        }
      }
    }
    if (splits.empty()) {
      break;
    }
    uint64_t triangle_count = mesh.triangles.size();
    for (const Triangle &tri : mesh.triangles) {
      for (int j = 0; j < 3; j++) {
        const int a = tri[j], b = tri[(j + 1) % 3];
        triangle_count += splits.count({uint64_t(std::min(a, b)), uint64_t(std::max(a, b))});
      }
    }
    if ((mesh.vertices.size() + splits.size()) * 100ULL + triangle_count * sizeof(Triangle) >
            control.max_bytes ||
        triangle_count > control.max_triangles)
    {
      throw std::runtime_error(
          "Local blend refinement exceeded the mesh budget; previous result retained");
    }
    for (auto &[edge, index] : splits) {
      control.check();
      index = int(mesh.vertices.size());
      mesh.vertices.push_back(mul(add(mesh.vertices[edge.a], mesh.vertices[edge.b]), .5));
    }
    std::vector<Triangle> triangles;
    triangles.reserve(triangle_count);
    for (const Triangle &tri : mesh.triangles) {
      int mid[3] = {-1, -1, -1}, count = 0;
      for (int i = 0; i < 3; i++) {
        const int a = tri[i], b = tri[(i + 1) % 3];
        const auto found = splits.find({uint64_t(std::min(a, b)), uint64_t(std::max(a, b))});
        if (found != splits.end()) {
          mid[i] = found->second;
          count++;
        }
      }
      if (count == 0) {
        triangles.push_back(tri);
      }
      else if (count == 3) {
        triangles.insert(triangles.end(),
                         {{tri[0], mid[0], mid[2]},
                          {mid[0], tri[1], mid[1]},
                          {mid[2], mid[1], tri[2]},
                          {mid[0], mid[1], mid[2]}});
      }
      else {
        int i = 0;
        while (!(mid[i] >= 0 && (count == 1 || mid[(i + 1) % 3] >= 0))) {
          i++;
        }
        const int a = tri[i], b = tri[(i + 1) % 3], c = tri[(i + 2) % 3];
        if (count == 1) {
          triangles.insert(triangles.end(), {{a, mid[i], c}, {mid[i], b, c}});
        }
        else {
          const int m = mid[i], n = mid[(i + 1) % 3];
          triangles.insert(triangles.end(), {{b, n, m}, {a, m, c}, {m, n, c}});
        }
      }
    }
    mesh.statistics.locally_refined_edges += splits.size();
    mesh.triangles = std::move(triangles);
  }
  /* A projected face mask introduces medial-axis and termination creases. Keep
   * the conforming refinement there, but retain the extracted surface instead
   * of projecting vertices across nearby material sheets. Its radius remains
   * a measured approximation at the extraction tolerance. */
  if (material_node(graph, "skin_mask") >= 0 ||
      std::any_of(graph.definition.nodes.begin(),
                  graph.definition.nodes.end(),
                  [](const Node &n) { return n.op == Op::MeshDistance; }))
  {
    return;
  }
  std::vector<std::vector<int>> incident(mesh.vertices.size());
  for (int i = 0; i < int(mesh.triangles.size()); i++) {
    for (const int v : mesh.triangles[i]) {
      incident[v].push_back(i);
    }
  }
  const std::vector<Vec3> original = mesh.vertices;
  for (int iteration = 0; iteration < 12; iteration++) {
    for (int v = 0; v < int(mesh.vertices.size()); v++) {
      if (v % 256 == 0) {
        control.check();
      }
      const Vec3 p = mesh.vertices[v];
      if (!active(p)) {
        continue;
      }
      double shortest = mesh.step;
      for (const int face : incident[v]) {
        for (const int j : mesh.triangles[face]) {
          if (j != v) {
            shortest = std::min(shortest, length(sub(p, mesh.vertices[j])));
          }
        }
      }
      const double value = graph.evaluate(p).value[0];
      const Vec3 gradient = graph.gradient(p);
      const double squared = dot(gradient, gradient);
      if (squared < 1e-12 || std::abs(value) > radius * .2) {
        continue;
      }
      Vec3 delta = mul(gradient, -value / squared);
      delta = mul(delta, std::min(1.0, shortest * .15 / std::max(length(delta), 1e-20)));
      for (int trial = 0; trial < 8; trial++, delta = mul(delta, .5)) {
        const Vec3 candidate = add(p, delta);
        bool valid = length(sub(candidate, original[v])) < mesh.step * .2;
        for (const int face : incident[v]) {
          const Triangle &t = mesh.triangles[face];
          const Vec3 old_normal = cross(sub(mesh.vertices[t[1]], mesh.vertices[t[0]]),
                                        sub(mesh.vertices[t[2]], mesh.vertices[t[0]]));
          Vec3 q[3];
          for (int j = 0; j < 3; j++) {
            q[j] = t[j] == v ? candidate : mesh.vertices[t[j]];
          }
          const Vec3 new_normal = cross(sub(q[1], q[0]), sub(q[2], q[0]));
          valid &= dot(new_normal, old_normal) > .5 * dot(old_normal, old_normal);
        }
        if (valid) {
          mesh.vertices[v] = candidate;
          mesh.statistics.vertex_adjustment_error = std::max(
              mesh.statistics.vertex_adjustment_error, length(sub(candidate, original[v])));
          break;
        }
      }
    }
  }
}

/* Fit actual mesh vertices in the normal section of the two operand surfaces.
 * The radius is an output of the least-squares circle, never a fitted constant.
 * Reject ill-conditioned short arcs and vertices on extraction-domain caps. */
static bool material_radius(const Graph &graph,
                            const Mesh &mesh,
                            const CompiledNode &blend,
                            const std::vector<std::vector<int>> &neighbors,
                            const int vertex,
                            const Vec3 &u,
                            const Vec3 &v,
                            double &radius)
{
  const Vec3 &p = mesh.vertices[vertex];
  const double r = blend.specification.parameters[0];
  std::vector<int> patch = {vertex};
  for (int ring = 0, begin = 0; ring < 2; ring++) {
    const int end = int(patch.size());
    for (int i = begin; i < end; i++) {
      for (const int j : neighbors[patch[i]]) {
        if (std::find(patch.begin(), patch.end(), j) == patch.end()) {
          patch.push_back(j);
        }
      }
    }
    begin = end;
  }
  double system[3][4] = {}, low = 1e30, high = -1e30;
  int samples = 0;
  for (const int j : patch) {
    const Vec3 &q = mesh.vertices[j];
    const double a = node_value(graph, blend.inputs[0], q);
    const double b = node_value(graph, blend.inputs[1], q);
    const double field = std::max(std::min(a, b), r) - std::hypot(r - a, r - b);
    if (a < .02 * r || b < .02 * r || a > .98 * r || b > .98 * r || std::abs(field) > .01 * r) {
      continue;
    }
    const Vec3 delta = sub(q, p);
    const double x = dot(delta, u) / r, y = dot(delta, v) / r;
    if (x * x + y * y > .5) {
      continue;
    }
    low = std::min(low, x - y);
    high = std::max(high, x - y);
    const double row[3] = {2 * x, 2 * y, 1}, rhs = x * x + y * y;
    for (int k = 0; k < 3; k++) {
      for (int l = 0; l < 3; l++) {
        system[k][l] += row[k] * row[l];
      }
      system[k][3] += row[k] * rhs;
    }
    samples++;
  }
  if (samples < 6 || high - low < .12) {
    return false;
  }
  for (int col = 0; col < 3; col++) {
    int pivot = col;
    for (int row = col + 1; row < 3; row++) {
      if (std::abs(system[row][col]) > std::abs(system[pivot][col])) {
        pivot = row;
      }
    }
    if (std::abs(system[pivot][col]) < 1e-10) {
      return false;
    }
    for (int j = 0; j < 4; j++) {
      std::swap(system[col][j], system[pivot][j]);
    }
    const double divisor = system[col][col];
    for (int j = col; j < 4; j++) {
      system[col][j] /= divisor;
    }
    for (int row = 0; row < 3; row++) {
      if (row != col) {
        const double factor = system[row][col];
        for (int j = col; j < 4; j++) {
          system[row][j] -= factor * system[col][j];
        }
      }
    }
  }
  const double squared = system[2][3] + system[0][3] * system[0][3] + system[1][3] * system[1][3];
  radius = std::sqrt(std::max(0.0, squared)) * r;
  return std::isfinite(radius) && squared > 0;
}

static void material_risks(const Graph &graph,
                           const Mesh &mesh,
                           const Surface &surface,
                           MaterialReport &report,
                           Control &control)
{
  if (mesh.triangles.size() * 100ULL + mesh.vertices.size() * 32ULL > control.max_bytes) {
    throw std::runtime_error("Material face risk inspection exceeded memory budget");
  }
  report.triangle_risks.assign(mesh.triangles.size(), 16);
  report.triangle_wall.assign(mesh.triangles.size(), -1);
  std::vector<Vec3> normals(mesh.triangles.size());
  std::unordered_map<Edge, int, EdgeHash> edges;
  std::vector<int> parent(mesh.vertices.size());
  std::iota(parent.begin(), parent.end(), 0);
  const auto root = [&](int v) {
    while (parent[v] != v) {
      parent[v] = parent[parent[v]];
      v = parent[v];
    }
    return v;
  };
  for (int f = 0; f < int(mesh.triangles.size()); f++) {
    if (f % 256 == 0) {
      control.check();
    }
    const Triangle &t = mesh.triangles[f];
    Vec3 normal = cross(sub(mesh.vertices[t[1]], mesh.vertices[t[0]]),
                        sub(mesh.vertices[t[2]], mesh.vertices[t[0]]));
    normals[f] = mul(normal, 1 / std::max(length(normal), 1e-20));
    for (int j = 0; j < 3; j++) {
      const int a = t[j], b = t[(j + 1) % 3];
      parent[root(a)] = root(b);
      const Edge edge{uint64_t(std::min(a, b)), uint64_t(std::max(a, b))};
      const auto [found, inserted] = edges.emplace(edge, f);
      if (!inserted && dot(normals[f], normals[found->second]) < .5) {
        report.triangle_risks[f] |= 2;
        report.triangle_risks[found->second] |= 2;
      }
    }
  }
  std::unordered_map<int, double> volumes;
  for (const Triangle &t : mesh.triangles) {
    volumes[root(t[0])] += dot(mesh.vertices[t[0]],
                               cross(mesh.vertices[t[1]], mesh.vertices[t[2]])) /
                           6;
  }
  int largest = -1;
  double volume = 0;
  for (const auto &[component, value] : volumes) {
    if (value > volume) {
      largest = component;
      volume = value;
    }
  }
  const int host = material_node(graph, "host_distance"), mask = material_node(graph, "skin_mask");
  const int fill = material_node(graph, "fill");
  report.risk_wall_reference = graph.definition.minimum_feature * .5;
  const double epsilon = std::max(
      length(sub(graph.definition.maximum, graph.definition.minimum)) * 1e-7, 1e-9);
  const size_t stride = std::max(size_t(1), (mesh.triangles.size() + 4095) / 4096);
  for (size_t f = 0; f < mesh.triangles.size(); f++) {
    if (f % 256 == 0) {
      control.check();
    }
    int &flags = report.triangle_risks[f];
    const Triangle &t = mesh.triangles[f];
    const int component = root(t[0]);
    if (component != largest && volumes[component] > 0) {
      flags |= 8;
    }
    if (f % stride == 0) {
      report.risk_samples++;
      flags &= ~16;
      const Vec3 p = mul(add(add(mesh.vertices[t[0]], mesh.vertices[t[1]]), mesh.vertices[t[2]]),
                         1.0 / 3);
      const Vec3 start = sub(p, mul(normals[f], epsilon));
      const auto hits = surface.ray_hits(start, mul(normals[f], -1));
      if (hits.empty() || !surface.inside(start)) {
        flags |= 32;
        report.unresolved_wall_samples++;
      }
      else {
        report.triangle_wall[f] = hits[0] + epsilon;
        if (hits[0] + epsilon - 2 * mesh.step < report.risk_wall_reference) {
          flags |= 1;
        }
      }
      /* An exposed core end on an unselected host face is a dangling-end
       * candidate. This geometric classification does not certify support or
       * strength, which depend on build direction and physical loads. */
      if (host >= 0 && mask >= 0 && fill >= 0 &&
          std::abs(node_value(graph, host, p)) < 2 * mesh.step &&
          node_value(graph, mask, p) > mesh.step && node_value(graph, fill, p) <= mesh.step)
      {
        const Vec3 hn = node_gradient(graph, host, p, std::max(mesh.step * .01, 1e-7));
        if (dot(normals[f], hn) > .866 * length(hn)) {
          flags |= 4;
        }
      }
    }
    report.thin_faces += bool(flags & 1);
    report.sharp_faces += bool(flags & 2);
    report.open_core_end_faces += bool(flags & 4);
    report.isolated_faces += bool(flags & 8);
  }
}

MaterialReport inspect_material(const Graph &graph,
                                const Mesh &mesh,
                                const int void_resolution,
                                const std::vector<Vec3> &ports,
                                Control &control)
{
  if (void_resolution < 8 || void_resolution > 96 || ports.size() > 64 || mesh.triangles.empty()) {
    throw std::runtime_error("Invalid material inspection resolution, mesh or ports");
  }
  MaterialReport result;
  result.host_position_allowance = mesh.step * std::sqrt(3.0) +
                                   graph.statistics.source_position_error;
  result.topology = mesh_topology(mesh, control);
  const Surface surface(mesh.vertices, mesh.triangles, &control);
  int host = material_node(graph, "host_distance"), fill = material_node(graph, "fill");
  const int mask = material_node(graph, "skin_mask");
  const CompiledNode *blend = nullptr;
  for (const auto &node : graph.impl->nodes) {
    if (node.specification.op == Op::RoundUnion && node.specification.parameters[0] > 0) {
      blend = &node;
      result.radius = node.specification.parameters[0];
      result.blend_width = 2 * result.radius;
      result.blend_status = "BLEND_APPROXIMATE";
      break;
    }
  }
  std::vector<std::vector<int>> neighbors(mesh.vertices.size());
  for (const Triangle &tri : mesh.triangles) {
    for (int i = 0; i < 3; i++) {
      neighbors[tri[i]].push_back(tri[(i + 1) % 3]);
      neighbors[tri[i]].push_back(tri[(i + 2) % 3]);
    }
  }
  const double h = std::max(mesh.step * .01, 1e-7);
  const int depth = material_node(graph, "shell_depth");
  for (size_t i = 0; i < mesh.vertices.size(); i++) {
    if (i % 256 == 0) {
      control.check();
    }
    const Vec3 &p = mesh.vertices[i];
    if (host >= 0) {
      const double hd = node_value(graph, host, p);
      result.host_deviation_max = std::max(result.host_deviation_max, hd);
      result.outside_host_vertices += hd > result.host_position_allowance;
      if (i % std::max(size_t(1), mesh.vertices.size() / 1024) == 0 && std::abs(hd) < mesh.step &&
          depth >= 0 && (mask < 0 || node_value(graph, mask, p) < -mesh.step))
      {
        Vec3 n = node_gradient(graph, host, p, h);
        n = mul(n, 1 / std::max(length(n), 1e-20));
        const Vec3 start = add(sub(p, mul(n, hd)), mul(n, mesh.step));
        const Vec3 q = sub(start, mul(n, mesh.step));
        const double requested = node_value(graph, depth, p);
        const bool isolated_skin = fill < 0 || node_value(graph, fill, sub(q, mul(n, requested))) >
                                                   mesh.step * 2;
        const auto hits = surface.ray_hits(start, mul(n, -1));
        if (isolated_skin && hits.size() >= 2 && hits[0] < mesh.step * 2) {
          const double thickness = hits[1] - hits[0];
          result.skin_min = result.skin_samples ? std::min(result.skin_min, thickness) : thickness;
          result.skin_max = std::max(result.skin_max, thickness);
          result.skin_samples++;
        }
        if (fill >= 0) {
          const double thickness = node_value(graph, depth, p);
          double lo = 0, hi = thickness;
          if (node_value(graph, fill, sub(q, mul(n, hi))) < 0) {
            for (int j = 0; j < 24; j++) {
              const double t = (lo + hi) * .5;
              if (node_value(graph, fill, sub(q, mul(n, t))) < 0) {
                hi = t;
              }
              else {
                lo = t;
              }
            }
            const double overlap = thickness - hi;
            result.overlap_min = result.overlap_samples ? std::min(result.overlap_min, overlap) :
                                                          overlap;
            result.overlap_max = std::max(result.overlap_max, overlap);
            result.overlap_samples++;
          }
        }
      }
    }
    if (!blend || i % std::max(size_t(1), (mesh.vertices.size() + 4095) / 4096) != 0) {
      continue;
    }
    const double r = result.radius, a = node_value(graph, blend->inputs[0], p);
    const double b = node_value(graph, blend->inputs[1], p);
    if (a <= r * .1 || b <= r * .1 || a >= r * .9 || b >= r * .9) {
      continue;
    }
    /* Domain and host caps are not the blend surface, even if both operands
     * happen to lie inside the blend interval at those vertices. */
    const double rounded = std::max(std::min(a, b), r) - std::hypot(r - a, r - b);
    if (std::abs(rounded) > std::max(r * .02, mesh.step * .05)) {
      continue;
    }
    bool cap = false;
    for (int axis = 0; axis < 3; axis++) {
      cap |= p[axis] - graph.definition.minimum[axis] < 2 * mesh.step ||
             graph.definition.maximum[axis] - p[axis] < 2 * mesh.step;
    }
    if (cap) {
      continue;
    }
    result.blend_samples++;
    result.circle_residual_max = std::max(result.circle_residual_max,
                                          std::abs(std::hypot(r - a, r - b) - r));
    Vec3 na = node_gradient(graph, blend->inputs[0], p, h);
    Vec3 nb = node_gradient(graph, blend->inputs[1], p, h);
    na = mul(na, 1 / std::max(length(na), 1e-20));
    nb = mul(nb, 1 / std::max(length(nb), 1e-20));
    if (std::abs(dot(na, nb)) > .15) {
      result.nonorthogonal_samples++;
      continue; /* The circular-distance construction is exact only for orthogonal operands. */
    }
    nb = sub(nb, mul(na, dot(na, nb)));
    nb = mul(nb, 1 / std::max(length(nb), 1e-20));
    double measured;
    if (material_radius(graph, mesh, *blend, neighbors, int(i), na, nb, measured)) {
      const double residual = std::abs(measured - r);
      result.radius_residual_max = std::max(result.radius_residual_max, residual);
      result.radius_residual_mean += residual;
      result.radius_samples++;
    }
    else {
      result.unresolved_radius_samples++;
    }
  }
  if (result.radius_samples) {
    result.radius_residual_mean /= result.radius_samples;
    if (result.radius_samples >= 8 && result.radius_samples >= result.blend_samples * .9 &&
        result.radius_residual_max <= result.radius * .25 &&
        result.circle_residual_max <= result.radius * .1 && result.outside_host_vertices == 0 &&
        result.topology.closed() && result.topology.material_components == 1)
    {
      result.blend_status = "BLEND_MEASURED";
    }
  }
  material_risks(graph, mesh, surface, result, control);
  /* Six-connected void classification on the actual mesh, with an exterior halo.
   * Mesh cavity shells remain authoritative for cavities smaller than a voxel. */
  Vec3 low, step;
  const int n = void_resolution + 2;
  uint64_t count = uint64_t(n) * n * n;
  if (count > control.max_points || count * 16 > control.max_bytes) {
    throw std::runtime_error("Void inspection budget exceeded");
  }
  for (int a = 0; a < 3; a++) {
    step[a] = (graph.definition.maximum[a] - graph.definition.minimum[a]) / void_resolution;
    low[a] = graph.definition.minimum[a] - step[a] * .5;
  }
  result.void_step = length(step);
  std::vector<int> labels(count, -1);
  threading::parallel_for(IndexRange(n), 1, [&](IndexRange range) {
    for (const int z : range) {
      control.check();
      for (int y = 0; y < n; y++) {
        for (int x = 0; x < n; x++) {
          const Vec3 p{low[0] + x * step[0], low[1] + y * step[1], low[2] + z * step[2]};
          labels[(size_t(z) * n + y) * n + x] = surface.inside(p) ? -2 : -1;
        }
      }
    }
  });
  std::vector<uint64_t> queue;
  for (uint64_t start = 0; start < count; start++) {
    if (labels[start] != -1) {
      continue;
    }
    control.check();
    const int component = result.void_components++;
    bool exterior = false;
    queue.clear();
    queue.push_back(start);
    labels[start] = component;
    for (size_t q = 0; q < queue.size(); q++) {
      if (q % 4096 == 0) {
        control.check();
      }
      const uint64_t index = queue[q];
      const int p[3] = {int(index % n), int(index / n % n), int(index / (n * n))};
      for (int a = 0; a < 3; a++) {
        exterior |= p[a] == 0 || p[a] == n - 1;
        for (int d : {-1, 1}) {
          int v[3] = {p[0], p[1], p[2]};
          v[a] += d;
          if (v[a] < 0 || v[a] >= n) {
            continue;
          }
          const uint64_t next = (uint64_t(v[2]) * n + v[1]) * n + v[0];
          if (labels[next] == -1) {
            labels[next] = component;
            queue.push_back(next);
          }
        }
      }
    }
    result.exterior_voids += exterior;
    result.closed_voids += !exterior;
    if (exterior) {
      result.exterior_components.push_back(component);
    }
  }
  for (const Vec3 &port : ports) {
    if (!finite(port)) {
      throw std::runtime_error("Nonfinite material port position");
    }
    int p[3];
    bool inside = true;
    for (int a = 0; a < 3; a++) {
      p[a] = int(std::round((port[a] - low[a]) / step[a]));
      inside &= p[a] >= 0 && p[a] < n;
    }
    result.port_components.push_back(inside ? labels[(size_t(p[2]) * n + p[1]) * n + p[0]] : -3);
  }
  return result;
}
