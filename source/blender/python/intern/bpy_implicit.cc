/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <thread>
#include <unordered_map>

#include "BLI_task.hh"
#include "GEO_implicit_field.hh"

namespace {
namespace field = blender::geometry::implicit;

constexpr const char *graph_name = "blender.implicit.Graph.v1";
constexpr const char *job_name = "blender.implicit.Job.v1";
using Handle = std::shared_ptr<field::Graph>;

struct Job {
  field::Control control;
  std::thread thread;
  std::atomic<bool> done{false};
  Handle graph;
  std::unique_ptr<field::Mesh> mesh;
  std::unique_ptr<field::MeshComparison> comparison;
  std::unique_ptr<field::MaterialReport> material;
  std::string error;
  std::chrono::steady_clock::time_point created = std::chrono::steady_clock::now();
  double dispatch_seconds = 0, worker_seconds = 0;
  ~Job()
  {
    control.cancelled = true;
    if (thread.joinable()) {
      thread.join();
    }
  }
};

static PyObject *member(PyObject *object, const char *name, bool required = true)
{
  if (!PyDict_Check(object)) {
    throw std::runtime_error("Expected an implicit graph dictionary");
  }
  PyObject *value = PyDict_GetItemString(object, name);
  if (!value && required) {
    throw std::runtime_error(std::string("Missing implicit field: ") + name);
  }
  return value;
}
static std::string string(PyObject *value)
{
  if (!value || !PyUnicode_Check(value)) {
    throw std::runtime_error("Expected implicit text value");
  }
  const char *text = PyUnicode_AsUTF8(value);
  if (!text) {
    throw std::runtime_error("Invalid implicit UTF-8 text");
  }
  return text;
}
static double number(PyObject *value)
{
  const double result = PyFloat_AsDouble(value);
  if (PyErr_Occurred()) {
    throw std::runtime_error("Expected implicit numeric value");
  }
  if (!std::isfinite(result)) {
    throw std::runtime_error("Nonfinite implicit numeric value");
  }
  return result;
}
static std::vector<double> numbers(PyObject *value, const int maximum = 16)
{
  PyObject *sequence = PySequence_Fast(value, "Expected implicit numeric sequence");
  if (!sequence) {
    throw std::runtime_error("Expected implicit numeric sequence");
  }
  const Py_ssize_t size = PySequence_Fast_GET_SIZE(sequence);
  if (size > maximum) {
    Py_DECREF(sequence);
    throw std::runtime_error("Implicit numeric sequence too long");
  }
  std::vector<double> result;
  try {
    for (Py_ssize_t i = 0; i < size; i++) {
      result.push_back(number(PySequence_Fast_GET_ITEM(sequence, i)));
    }
  }
  catch (...) {
    Py_DECREF(sequence);
    throw;
  }
  Py_DECREF(sequence);
  return result;
}
static field::Vec3 vector3(PyObject *value)
{
  const auto values = numbers(value, 3);
  if (values.size() != 3) {
    throw std::runtime_error("Expected XYZ vector");
  }
  return {values[0], values[1], values[2]};
}
template<typename T> static std::vector<T> buffer(PyObject *object, size_t maximum_bytes)
{
  Py_buffer view{};
  if (PyObject_GetBuffer(object, &view, PyBUF_CONTIG_RO) != 0) {
    throw std::runtime_error("Expected packed contiguous native numeric buffer");
  }
  if (view.len < 0 || size_t(view.len) > maximum_bytes || size_t(view.len) % sizeof(T) != 0) {
    PyBuffer_Release(&view);
    throw std::runtime_error("Invalid implicit buffer size or memory budget");
  }
  std::vector<T> result(size_t(view.len) / sizeof(T));
  std::memcpy(result.data(), view.buf, size_t(view.len));
  PyBuffer_Release(&view);
  return result;
}
static field::Definition definition(PyObject *object)
{
  static const std::unordered_map<std::string, field::Type> types = {
      {"SCALAR", field::Type::Scalar},
      {"LENGTH", field::Type::Length},
      {"VECTOR", field::Type::Vector},
      {"TENSOR", field::Type::Tensor},
      {"REGION", field::Type::Region},
      {"DISTANCE", field::Type::Distance}};
  static const std::unordered_map<std::string, field::Op> operations = {
      {"CONSTANT", field::Op::Constant},
      {"POSITION", field::Op::Position},
      {"COMPONENT", field::Op::Component},
      {"ADD", field::Op::Add},
      {"SUBTRACT", field::Op::Subtract},
      {"MULTIPLY", field::Op::Multiply},
      {"DIVIDE", field::Op::Divide},
      {"RATIO", field::Op::Ratio},
      {"REGION_FROM_SCALAR", field::Op::RegionFromScalar},
      {"NEGATE", field::Op::Negate},
      {"ABS", field::Op::Absolute},
      {"SIN", field::Op::Sine},
      {"COS", field::Op::Cosine},
      {"SQRT", field::Op::SquareRoot},
      {"MIN", field::Op::Minimum},
      {"ROUND_UNION", field::Op::RoundUnion},
      {"SKIN_MASK", field::Op::SkinMask},
      {"MAX", field::Op::Maximum},
      {"MIX", field::Op::Mix},
      {"SPHERE", field::Op::Sphere},
      {"BOX", field::Op::Box},
      {"CYLINDER", field::Op::Cylinder},
      {"GYROID", field::Op::Gyroid},
      {"SCHWARZ_P", field::Op::SchwarzP},
      {"SCHWARZ_D", field::Op::SchwarzD},
      {"DIAMOND", field::Op::SchwarzD},
      {"LIDINOID", field::Op::Lidinoid},
      {"NEOVIUS", field::Op::Neovius},
      {"SPLIT_P", field::Op::SplitP},
      {"PLANE", field::Op::Plane},
      {"PARAMETER_MAP", field::Op::ParameterMap},
      {"SHEET", field::Op::Sheet},
      {"LOOKUP", field::Op::Lookup},
      {"CYLINDRICAL_TPMS", field::Op::CylindricalTPMS},
      {"SPHERICAL_TPMS", field::Op::SphericalTPMS},
      {"MAPPED_DOMAIN", field::Op::MappedDomain},
      {"BEAM_NETWORK", field::Op::BeamNetwork},
      {"GRID", field::Op::Grid},
      {"MESH_DISTANCE", field::Op::MeshDistance},
      {"SURFACE_DISTANCE", field::Op::SurfaceDistance}};
  field::Definition result;
  if (!PyLong_CheckExact(member(object, "schema_version")) ||
      number(member(object, "schema_version")) != 1)
  {
    throw std::runtime_error("Unsupported implicit graph version");
  }
  result.version = 1;
  result.id = string(member(object, "graph_id"));
  result.root = string(member(object, "root"));
  result.minimum = vector3(member(object, "minimum"));
  result.maximum = vector3(member(object, "maximum"));
  result.millimeters_per_unit = number(member(object, "millimeters_per_unit"));
  if (auto *value = member(object, "minimum_feature", false)) {
    result.minimum_feature = number(value);
  }
  if (auto *value = member(object, "clip", false)) {
    result.clip = PyObject_IsTrue(value) != 0;
  }
  PyObject *nodes = member(object, "nodes");
  if (!PyList_Check(nodes) || PyList_GET_SIZE(nodes) > 192) {
    throw std::runtime_error("Implicit graph needs at most 192 nodes");
  }
  for (Py_ssize_t i = 0; i < PyList_GET_SIZE(nodes); i++) {
    PyObject *source = PyList_GET_ITEM(nodes, i);
    field::Node node;
    node.id = string(member(source, "id"));
    const auto type = types.find(string(member(source, "type")));
    const auto op = operations.find(string(member(source, "op")));
    if (type == types.end() || op == operations.end()) {
      throw std::runtime_error("Unknown implicit node type or operation");
    }
    node.type = type->second;
    node.op = op->second;
    if (auto *parameters = member(source, "parameters", false)) {
      const auto values = numbers(parameters);
      std::copy(values.begin(), values.end(), node.parameters.begin());
    }
    if (auto *inputs = member(source, "inputs", false)) {
      if (!PyList_Check(inputs) || PyList_GET_SIZE(inputs) > 3) {
        throw std::runtime_error("Invalid implicit node inputs");
      }
      for (Py_ssize_t j = 0; j < PyList_GET_SIZE(inputs); j++) {
        node.inputs.push_back(string(PyList_GET_ITEM(inputs, j)));
      }
    }
    if (auto *key = member(source, "source_key", false)) {
      node.source_key = string(key);
    }
    if (node.op == field::Op::Lookup) {
      node.curve = numbers(member(source, "curve"), 2050);
    }
    if (node.op == field::Op::BeamNetwork) {
      PyObject *points = member(source, "vertices"), *edges = member(source, "edges");
      if (!PyList_Check(points) || !PyList_Check(edges) || PyList_GET_SIZE(points) > 100000 ||
          PyList_GET_SIZE(edges) > 200000)
      {
        throw std::runtime_error("Network requires bounded vertex/edge lists");
      }
      for (Py_ssize_t i = 0; i < PyList_GET_SIZE(points); i++)
        node.vertices.push_back(vector3(PyList_GET_ITEM(points, i)));
      for (Py_ssize_t i = 0; i < PyList_GET_SIZE(edges); i++) {
        const auto edge = numbers(PyList_GET_ITEM(edges, i), 2);
        if (edge.size() != 2 || edge[0] < 0 || edge[1] < 0 || edge[0] >= node.vertices.size() ||
            edge[1] >= node.vertices.size() || edge[0] != std::floor(edge[0]) ||
            edge[1] != std::floor(edge[1]))
          throw std::runtime_error("Invalid network edge indices");
        node.edges.push_back({int(edge[0]), int(edge[1])});
      }
    }
    if (node.op == field::Op::Grid) {
      auto *source_grid = member(source, "grid");
      auto grid = std::make_shared<field::Grid>();
      grid->origin = vector3(member(source_grid, "origin"));
      grid->step = vector3(member(source_grid, "step"));
      const field::Vec3 size = vector3(member(source_grid, "size"));
      grid->channels = node.type == field::Type::Vector ? 3 :
                       node.type == field::Type::Tensor ? 6 :
                                                          1;
      uint64_t count = grid->channels;
      for (int axis = 0; axis < 3; axis++) {
        if (size[axis] < 2 || size[axis] > 512 || size[axis] != int(size[axis]) ||
            grid->step[axis] <= 0)
        {
          throw std::runtime_error("Invalid sampled grid size or step");
        }
        grid->size[axis] = int(size[axis]);
        count *= grid->size[axis];
      }
      grid->values = buffer<float>(member(source_grid, "values"), 256ULL * 1024 * 1024);
      if (count != grid->values.size()) {
        throw std::runtime_error("Sampled field buffer/shape mismatch");
      }
      if (auto *periodic = member(source_grid, "periodic", false)) {
        grid->periodic = PyObject_IsTrue(periodic) != 0;
      }
      node.grid = std::move(grid);
    }
    if (node.op == field::Op::MeshDistance || node.op == field::Op::SkinMask) {
      node.vertices = buffer<field::Vec3>(member(source, "vertices"), 128ULL * 1024 * 1024);
      node.triangles = buffer<field::Triangle>(member(source, "triangles"), 128ULL * 1024 * 1024);
      if (node.op == field::Op::SkinMask) {
        node.face_indices = buffer<int>(member(source, "face_indices"), 16ULL * 1024 * 1024);
      }
      for (const auto &vertex : node.vertices) {
        for (double coordinate : vertex) {
          if (!std::isfinite(coordinate)) {
            throw std::runtime_error("Nonfinite host vertex");
          }
        }
      }
    }
    result.nodes.push_back(std::move(node));
  }
  return result;
}
static Handle handle(PyObject *capsule)
{
  auto *value = static_cast<Handle *>(PyCapsule_GetPointer(capsule, graph_name));
  if (!value) {
    throw std::runtime_error("Invalid implicit graph handle");
  }
  return *value;
}
static PyObject *capsule(Handle value)
{
  return PyCapsule_New(new Handle(std::move(value)), graph_name, [](PyObject *object) {
    delete static_cast<Handle *>(PyCapsule_GetPointer(object, graph_name));
  });
}
static PyObject *error(const std::exception &exception)
{
  if (!PyErr_Occurred()) {
    PyErr_SetString(PyExc_ValueError, exception.what());
  }
  return nullptr;
}
static PyObject *statistics(const field::Statistics &s)
{
  return Py_BuildValue("{s:i,s:i,s:i,s:i,s:K,s:K,s:K,s:K,s:d,s:d,s:d,s:d,s:d,s:d,s:d,s:d,s:s,s:s}",
                       "nodes",
                       s.nodes,
                       "reused_nodes",
                       s.reused_nodes,
                       "grids_built",
                       s.grids_built,
                       "grids_reused",
                       s.grids_reused,
                       "evaluated_points",
                       (unsigned long long)s.evaluated_points,
                       "skipped_blocks",
                       (unsigned long long)s.skipped_blocks,
                       "empty_cells",
                       (unsigned long long)s.empty_cells,
                       "grid_bytes",
                       (unsigned long long)s.grid_bytes,
                       "compile_seconds",
                       s.compile_seconds,
                       "distance_seconds",
                       s.distance_seconds,
                       "sample_seconds",
                       s.sample_seconds,
                       "mesh_seconds",
                       s.mesh_seconds,
                       "lipschitz",
                       s.lipschitz,
                       "source_position_error_estimate",
                       s.source_position_error,
                       "sampled_material_fraction",
                       s.sampled_material_fraction,
                       "vertex_adjustment_error",
                       s.vertex_adjustment_error,
                       "signature",
                       s.signature.c_str(),
                       "topology_signature",
                       s.topology_signature.c_str());
}
static PyObject *mesh_result(const field::Mesh &mesh)
{
  PyObject *result = PyDict_New();
  PyObject *vertices = PyBytes_FromStringAndSize(
      reinterpret_cast<const char *>(mesh.vertices.data()),
      mesh.vertices.size() * sizeof(field::Vec3));
  PyObject *triangles = PyBytes_FromStringAndSize(
      reinterpret_cast<const char *>(mesh.triangles.data()),
      mesh.triangles.size() * sizeof(field::Triangle));
  PyObject *stats = statistics(mesh.statistics);
  PyObject *refined = PyLong_FromUnsignedLongLong(mesh.statistics.locally_refined_edges);
  PyDict_SetItemString(stats, "locally_refined_edges", refined);
  Py_DECREF(refined);
  PyDict_SetItemString(result, "vertices", vertices);
  PyDict_SetItemString(result, "triangles", triangles);
  PyDict_SetItemString(result, "statistics", stats);
  PyObject *step = PyFloat_FromDouble(mesh.step);
  PyDict_SetItemString(result, "step", step);
  Py_DECREF(step);
  Py_DECREF(vertices);
  Py_DECREF(triangles);
  Py_DECREF(stats);
  return result;
}
static PyObject *topology_result(const field::MeshTopology &topology)
{
  PyObject *euler = PyList_New(topology.component_euler.size());
  for (size_t i = 0; i < topology.component_euler.size(); i++) {
    PyList_SET_ITEM(euler, i, PyLong_FromLongLong(topology.component_euler[i]));
  }
  PyObject *result = Py_BuildValue("{s:K,s:K,s:K,s:K,s:K,s:d,s:O,s:O}",
                                   "boundary_edges",
                                   (unsigned long long)topology.boundary_edges,
                                   "nonmanifold_edges",
                                   (unsigned long long)topology.nonmanifold_edges,
                                   "orientation_conflicts",
                                   (unsigned long long)topology.orientation_conflicts,
                                   "degenerate_faces",
                                   (unsigned long long)topology.degenerate_faces,
                                   "unused_vertices",
                                   (unsigned long long)topology.unused_vertices,
                                   "signed_volume",
                                   topology.signed_volume,
                                   "component_euler",
                                   euler,
                                   "closed_edge_manifold",
                                   topology.closed() ? Py_True : Py_False);
  Py_DECREF(euler);
  PyObject *materials = PyLong_FromLong(topology.material_components);
  PyObject *cavities = PyLong_FromLong(topology.cavity_shells);
  PyDict_SetItemString(result, "material_components", materials);
  PyDict_SetItemString(result, "cavity_shells", cavities);
  Py_DECREF(materials);
  Py_DECREF(cavities);
  return result;
}
static PyObject *comparison_result(const field::MeshComparison &comparison)
{
  PyObject *coarse = topology_result(comparison.coarse), *fine = topology_result(comparison.fine);
  PyObject *result = Py_BuildValue("{s:O,s:O,s:d,s:d,s:d,s:d,s:d,s:i,s:O,s:O}",
                                   "coarse",
                                   coarse,
                                   "fine",
                                   fine,
                                   "coarse_step",
                                   comparison.coarse_step,
                                   "fine_step",
                                   comparison.fine_step,
                                   "sampled_position_error",
                                   comparison.sampled_position_error,
                                   "volume_delta_percent",
                                   comparison.volume_delta_percent,
                                   "seconds",
                                   comparison.seconds,
                                   "samples_per_direction",
                                   comparison.samples_per_direction,
                                   "topology_stable",
                                   comparison.topology_stable ? Py_True : Py_False,
                                   "continuous_error_certified",
                                   Py_False);
  Py_DECREF(coarse);
  Py_DECREF(fine);
  PyObject *coarse_stats = statistics(comparison.coarse_statistics);
  PyDict_SetItemString(result, "coarse_statistics", coarse_stats);
  Py_DECREF(coarse_stats);
  return result;
}
static PyObject *compile_graph(PyObject *, PyObject *args)
{
  PyObject *source, *previous = Py_None;
  if (!PyArg_ParseTuple(args, "O|O:compile", &source, &previous)) {
    return nullptr;
  }
  try {
    auto spec = definition(source);
    auto old = previous == Py_None ? Handle{} : handle(previous);
    field::Control control;
    Handle graph;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      graph = field::compile(std::move(spec), old, control);
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty())
    {
      throw std::runtime_error(failure);
    }
    return capsule(std::move(graph));
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *query(PyObject *, PyObject *args)
{
  PyObject *object, *points;
  int gradients = 0;
  if (!PyArg_ParseTuple(args, "OO|p:query", &object, &points, &gradients)) {
    return nullptr;
  }
  try {
    auto graph = handle(object);
    auto positions = buffer<field::Vec3>(points, 128ULL * 1024 * 1024);
    std::vector<field::Sample> samples;
    std::vector<field::Vec3> derivatives;
    std::vector<double> values;
    std::vector<unsigned char> valid;
    field::Control control;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      samples = graph->evaluate(positions, control);
      values.resize(samples.size() * 6);
      valid.resize(samples.size());
      if (gradients) {
        derivatives.resize(samples.size());
      }
      blender::threading::parallel_for(
          blender::IndexRange(samples.size()), 1024, [&](blender::IndexRange range) {
            control.check();
            for (const int64_t i : range) {
              std::copy(samples[i].value.begin(), samples[i].value.end(), values.begin() + i * 6);
              valid[i] = samples[i].valid;
              if (gradients) {
                derivatives[i] = graph->gradient(positions[i]);
                for (double component : derivatives[i]) {
                  valid[i] = valid[i] && std::isfinite(component);
                }
              }
            }
          });
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty())
    {
      throw std::runtime_error(failure);
    }
    return Py_BuildValue("{s:y#,s:y#,s:y#}",
                         "values",
                         values.data(),
                         Py_ssize_t(values.size() * sizeof(double)),
                         "valid",
                         valid.data(),
                         Py_ssize_t(valid.size()),
                         "gradients",
                         derivatives.empty() ? static_cast<const void *>("") : derivatives.data(),
                         Py_ssize_t(derivatives.size() * sizeof(field::Vec3)));
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *stats(PyObject *, PyObject *object)
{
  try {
    return statistics(handle(object)->statistics);
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *shader(PyObject *, PyObject *object)
{
  try {
    const auto graph = handle(object);
    const auto parameters = graph->shader_parameters();
    const auto grids = graph->shader_grids();
    PyObject *list = PyList_New(grids.size());
    for (size_t i = 0; i < grids.size(); i++) {
      const auto &grid = *grids[i];
      PyObject *value = Py_BuildValue("{s:s,s:(iii),s:O,s:y#}",
                                      "key",
                                      grid.source_key.c_str(),
                                      "size",
                                      grid.size[0],
                                      grid.size[1],
                                      grid.size[2],
                                      "periodic",
                                      grid.periodic ? Py_True : Py_False,
                                      "values",
                                      grid.values.data(),
                                      Py_ssize_t(grid.values.size() * sizeof(float)));
      PyList_SET_ITEM(list, i, value);
    }
    const std::string source = graph->shader_source();
    PyObject *result = Py_BuildValue("{s:s,s:y#,s:O}",
                                     "source",
                                     source.c_str(),
                                     "parameters",
                                     parameters.data(),
                                     Py_ssize_t(parameters.size() * sizeof(float)),
                                     "grids",
                                     list);
    Py_DECREF(list);
    return result;
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *mesh(PyObject *, PyObject *args)
{
  PyObject *object;
  double step;
  if (!PyArg_ParseTuple(args, "Od:mesh", &object, &step)) {
    return nullptr;
  }
  try {
    const auto graph = handle(object);
    field::Control control;
    field::Mesh result;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      result = field::extract_mesh(*graph, step, control);
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty())
    {
      throw std::runtime_error(failure);
    }
    return mesh_result(result);
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *ray(PyObject *, PyObject *args)
{
  PyObject *object, *origin, *direction;
  double tolerance = 0.001, max_distance = 1e6;
  if (!PyArg_ParseTuple(
          args, "OOO|dd:ray_cast", &object, &origin, &direction, &tolerance, &max_distance))
  {
    return nullptr;
  }
  try {
    const auto graph = handle(object);
    const auto o = vector3(origin), d = vector3(direction);
    field::Vec3 point, normal;
    field::Control control;
    bool hit = false;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      hit = field::ray_cast(*graph, o, d, tolerance, max_distance, point, normal, control);
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty())
    {
      throw std::runtime_error(failure);
    }
    if (!hit) {
      Py_RETURN_NONE;
    }
    return Py_BuildValue(
        "((ddd)(ddd))", point[0], point[1], point[2], normal[0], normal[1], normal[2]);
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *submit(PyObject *, PyObject *args)
{
  PyObject *source, *previous = Py_None, *port_data = Py_None;
  int inspect = false;
  double step = 0, timeout = 300, comparison_step = 0;
  unsigned long long bytes = 1024ULL * 1024 * 1024, triangles = 4'000'000;
  if (!PyArg_ParseTuple(args,
                        "O|OddKKdpO:submit",
                        &source,
                        &previous,
                        &step,
                        &timeout,
                        &bytes,
                        &triangles,
                        &comparison_step,
                        &inspect,
                        &port_data))
  {
    return nullptr;
  }
  try {
    auto spec = definition(source);
    auto old = previous == Py_None ? Handle{} : handle(previous);
    const auto ports = port_data == Py_None ?
                           std::vector<field::Vec3>{} :
                           buffer<field::Vec3>(port_data, 64 * sizeof(field::Vec3));
    if (!std::isfinite(step) || step < 0 || !std::isfinite(timeout) || timeout <= 0 ||
        timeout > 3600 || bytes < 1024 || triangles < 1 || !std::isfinite(comparison_step) ||
        comparison_step < 0 || (comparison_step > 0 && (step <= 0 || comparison_step <= step)))
    {
      throw std::runtime_error("Invalid implicit task budget");
    }
    auto job = std::make_unique<Job>();
    job->control.deadline = std::chrono::steady_clock::now() +
                            std::chrono::milliseconds(int64_t(timeout * 1000));
    job->control.max_bytes = bytes;
    job->control.max_triangles = triangles;
    Job *pointer = job.get();
    pointer->thread = std::thread([pointer,
                                   spec = std::move(spec),
                                   old = std::move(old),
                                   step,
                                   comparison_step,
                                   inspect,
                                   ports]() mutable {
      const auto started = std::chrono::steady_clock::now();
      pointer->dispatch_seconds =
          std::chrono::duration<double>(started - pointer->created).count();
      try {
        pointer->graph = field::compile(std::move(spec), old, pointer->control);
        if (step > 0) {
          pointer->mesh = std::make_unique<field::Mesh>(
              field::extract_mesh(*pointer->graph, step, pointer->control));
          if (comparison_step > 0) {
            const field::Mesh coarse = field::extract_mesh(
                *pointer->graph, comparison_step, pointer->control);
            pointer->comparison = std::make_unique<field::MeshComparison>(
                field::compare_meshes(coarse, *pointer->mesh, 512, pointer->control));
          }
          if (inspect) {
            pointer->material = std::make_unique<field::MaterialReport>(field::inspect_material(
                *pointer->graph, *pointer->mesh, 32, ports, pointer->control));
          }
        }
      }
      catch (const std::exception &exception) {
        pointer->error = exception.what();
      }
      pointer->worker_seconds =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      pointer->done.store(true, std::memory_order_release);
    });
    return PyCapsule_New(job.release(), job_name, [](PyObject *object) {
      delete static_cast<Job *>(PyCapsule_GetPointer(object, job_name));
    });
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}
static PyObject *material_result(const field::MaterialReport &report);
static PyObject *poll(PyObject *, PyObject *object)
{
  Job *job = static_cast<Job *>(PyCapsule_GetPointer(object, job_name));
  if (!job) {
    return nullptr;
  }
  if (!job->done.load(std::memory_order_acquire)) {
    Py_RETURN_NONE;
  }
  if (!job->error.empty()) {
    return Py_BuildValue("{s:s}", "error", job->error.c_str());
  }
  PyObject *result = Py_BuildValue("{s:d,s:d}",
                                   "dispatch_seconds",
                                   job->dispatch_seconds,
                                   "worker_seconds",
                                   job->worker_seconds);
  PyObject *graph = capsule(job->graph);
  PyDict_SetItemString(result, "graph", graph);
  Py_DECREF(graph);
  if (job->mesh) {
    PyObject *value = mesh_result(*job->mesh);
    PyDict_SetItemString(result, "mesh", value);
    Py_DECREF(value);
  }
  if (job->comparison) {
    PyObject *value = comparison_result(*job->comparison);
    PyDict_SetItemString(result, "comparison", value);
    Py_DECREF(value);
  }
  if (job->material) {
    PyObject *value = material_result(*job->material);
    PyDict_SetItemString(result, "material", value);
    Py_DECREF(value);
  }
  return result;
}
static PyObject *cancel(PyObject *, PyObject *object)
{
  Job *job = static_cast<Job *>(PyCapsule_GetPointer(object, job_name));
  if (!job) {
    return nullptr;
  }
  job->control.cancelled = true;
  Py_RETURN_NONE;
}
static PyObject *finished(PyObject *, PyObject *object)
{
  Job *job = static_cast<Job *>(PyCapsule_GetPointer(object, job_name));
  if (!job) {
    return nullptr;
  }
  return PyBool_FromLong(job->done.load(std::memory_order_acquire));
}

static PyObject *calibration(PyObject *, PyObject *args)
{
  PyObject *object;
  int resolution = 40, knots = 129;
  if (!PyArg_ParseTuple(args, "O|ii:calibrate", &object, &resolution, &knots)) {
    return nullptr;
  }
  try {
    const auto graph = handle(object);
    field::Control control;
    std::vector<double> table;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      table = field::calibrate(*graph, resolution, knots, control);
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty())
    {
      throw std::runtime_error(failure);
    }
    PyObject *result = PyList_New(table.size());
    for (size_t i = 0; i < table.size(); i++) {
      PyList_SET_ITEM(result, i, PyFloat_FromDouble(table[i]));
    }
    return result;
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}

static PyObject *network(PyObject *, PyObject *args)
{
  int kind, count, seed = 0;
  double cell, spacing = .1;
  if (!PyArg_ParseTuple(args, "idi|id:network", &kind, &cell, &count, &seed, &spacing))
    return nullptr;
  try {
    if (kind < 0 || kind > 2)
      throw std::runtime_error("Unknown native lattice network kind");
    field::Control control;
    field::Network data;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      data = kind == 2 ? field::voronoi_network(seed, count, cell, spacing, control) :
                         field::beam_network(kind, cell, count, control);
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty()) throw std::runtime_error(failure);
    PyObject *result = PyDict_New();
    auto points = [](const std::vector<field::Vec3> &values) {
      PyObject *list = PyList_New(values.size());
      for (size_t i = 0; i < values.size(); i++)
        PyList_SET_ITEM(list, i, Py_BuildValue("[ddd]", values[i][0], values[i][1], values[i][2]));
      return list;
    };
    PyObject *vertices = points(data.vertices), *sites = points(data.sites),
             *edges = PyList_New(data.edges.size());
    for (size_t i = 0; i < data.edges.size(); i++)
      PyList_SET_ITEM(edges, i, Py_BuildValue("[ii]", data.edges[i][0], data.edges[i][1]));
    PyDict_SetItemString(result, "vertices", vertices);
    PyDict_SetItemString(result, "edges", edges);
    PyDict_SetItemString(result, "sites", sites);
    Py_DECREF(vertices);
    Py_DECREF(edges);
    Py_DECREF(sites);
    return result;
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}

static PyObject *material_limits(PyObject *, PyObject *args)
{
  double skin, overlap, feature, radius;
  if (!PyArg_ParseTuple(args, "dddd:material_limits", &skin, &overlap, &feature, &radius)) {
    return nullptr;
  }
  if (!std::isfinite(skin) || !std::isfinite(overlap) || !std::isfinite(feature) ||
      !std::isfinite(radius) || skin < 0 || overlap < 0 || feature < 0 || radius < 0)
  {
    PyErr_SetString(PyExc_ValueError, "Material lengths must be finite nonnegative millimeters");
    return nullptr;
  }
  const double limit = std::min({skin, overlap, feature * .5});
  if (radius > limit + 1e-12) {
    PyErr_SetString(PyExc_ValueError,
                    "Blend radius exceeds skin thickness, overlap or half the minimum feature; "
                    "previous result retained");
    return nullptr;
  }
  return Py_BuildValue("{s:d,s:s}", "safe_radius_mm", limit, "units", "mm");
}

static PyObject *inspect_material(PyObject *, PyObject *args)
{
  PyObject *object, *source, *port_data = Py_None;
  int resolution = 32;
  if (!PyArg_ParseTuple(args, "OO|iO:inspect_material", &object, &source, &resolution, &port_data))
  {
    return nullptr;
  }
  try {
    const auto graph = handle(object);
    field::Mesh mesh;
    mesh.vertices = buffer<field::Vec3>(member(source, "vertices"), 256ULL * 1024 * 1024);
    mesh.triangles = buffer<field::Triangle>(member(source, "triangles"), 128ULL * 1024 * 1024);
    mesh.step = number(member(source, "step"));
    for (const auto &p : mesh.vertices) {
      for (const double value : p) {
        if (!std::isfinite(value)) {
          throw std::runtime_error("Nonfinite material inspection vertex");
        }
      }
    }
    for (const auto &tri : mesh.triangles) {
      for (const int index : tri) {
        if (index < 0 || index >= int(mesh.vertices.size())) {
          throw std::runtime_error("Invalid material inspection triangle");
        }
      }
    }
    if (!std::isfinite(mesh.step) || mesh.step <= 0) {
      throw std::runtime_error("Invalid material inspection step");
    }
    std::vector<field::Vec3> ports;
    if (port_data != Py_None) {
      ports = buffer<field::Vec3>(port_data, 64 * sizeof(field::Vec3));
    }
    field::Control control;
    field::MaterialReport report;
    std::string failure;
    Py_BEGIN_ALLOW_THREADS
    try {
      report = field::inspect_material(*graph, mesh, resolution, ports, control);
    }
    catch (const std::exception &exception) {
      failure = exception.what();
    }
    Py_END_ALLOW_THREADS if (!failure.empty())
    {
      throw std::runtime_error(failure);
    }
    return material_result(report);
  }
  catch (const std::exception &exception) {
    return error(exception);
  }
}

static PyObject *material_result(const field::MaterialReport &report)
{
  PyObject *result = Py_BuildValue(
      "{s:s,s:d,s:d,s:d,s:d,s:d,s:i,s:i,s:i,s:d,s:d,s:i,s:d,s:d,s:i,s:i,s:i,s:i,s:d,s:d,s:d}",
      "blend_status",
      report.blend_status.c_str(),
      "target_radius",
      report.radius,
      "radius_residual_max",
      report.radius_residual_max,
      "radius_residual_mean",
      report.radius_residual_mean,
      "circle_residual_max",
      report.circle_residual_max,
      "blend_region_width",
      report.blend_width,
      "blend_samples",
      report.blend_samples,
      "radius_samples",
      report.radius_samples,
      "outside_host_vertices",
      report.outside_host_vertices,
      "skin_min",
      report.skin_min,
      "skin_max",
      report.skin_max,
      "skin_samples",
      report.skin_samples,
      "overlap_min",
      report.overlap_min,
      "overlap_max",
      report.overlap_max,
      "overlap_samples",
      report.overlap_samples,
      "void_components",
      report.void_components,
      "closed_voids",
      report.closed_voids,
      "exterior_voids",
      report.exterior_voids,
      "void_position_allowance",
      report.void_step,
      "host_deviation_max",
      report.host_deviation_max,
      "host_position_allowance",
      report.host_position_allowance);
  PyObject *topology = topology_result(report.topology);
  PyDict_SetItemString(result, "topology", topology);
  Py_DECREF(topology);
  PyObject *port_list = PyList_New(report.port_components.size());
  for (size_t i = 0; i < report.port_components.size(); i++) {
    PyList_SET_ITEM(port_list, i, PyLong_FromLong(report.port_components[i]));
  }
  PyDict_SetItemString(result, "port_components", port_list);
  Py_DECREF(port_list);
  PyObject *exterior = PyList_New(report.exterior_components.size());
  for (size_t i = 0; i < report.exterior_components.size(); i++) {
    PyList_SET_ITEM(exterior, i, PyLong_FromLong(report.exterior_components[i]));
  }
  PyDict_SetItemString(result, "exterior_components", exterior);
  Py_DECREF(exterior);
  PyObject *risk = Py_BuildValue("{s:i,s:i,s:i,s:i,s:i,s:i,s:d,s:i,s:i}",
                                 "samples",
                                 report.risk_samples,
                                 "unresolved_wall_samples",
                                 report.unresolved_wall_samples,
                                 "thin_faces",
                                 report.thin_faces,
                                 "sharp_faces",
                                 report.sharp_faces,
                                 "open_core_end_faces",
                                 report.open_core_end_faces,
                                 "isolated_faces",
                                 report.isolated_faces,
                                 "wall_reference",
                                 report.risk_wall_reference,
                                 "nonorthogonal_radius_samples",
                                 report.nonorthogonal_samples,
                                 "unresolved_radius_samples",
                                 report.unresolved_radius_samples);
  PyDict_SetItemString(result, "risks", risk);
  Py_DECREF(risk);
  PyObject *flags = PyBytes_FromStringAndSize(
      reinterpret_cast<const char *>(report.triangle_risks.data()),
      report.triangle_risks.size() * sizeof(int));
  PyDict_SetItemString(result, "triangle_risk_flags", flags);
  Py_DECREF(flags);
  PyObject *wall = PyBytes_FromStringAndSize(
      reinterpret_cast<const char *>(report.triangle_wall.data()),
      report.triangle_wall.size() * sizeof(double));
  PyDict_SetItemString(result, "triangle_wall", wall);
  Py_DECREF(wall);
  return result;
}

static PyMethodDef methods[] = {
    {"material_limits",
     material_limits,
     METH_VARARGS,
     "Validate the common millimeter material contract."},
    {"inspect_material",
     inspect_material,
     METH_VARARGS,
     "Measure actual material mesh radii, skin and void connectivity."},
    {"network",
     network,
     METH_VARARGS,
     "Build deterministic BCC/Octet or clipped Voronoi edge topology in C++."},
    {"compile",
     compile_graph,
     METH_VARARGS,
     "Compile typed immutable field graph, reusing unchanged resources."},
    {"query",
     query,
     METH_VARARGS,
     "Query packed XYZ doubles; returns values, validity, optional gradients."},
    {"calibrate",
     calibration,
     METH_VARARGS,
     "Build deterministic inverse volume-fraction calibration from native midpoint samples."},
    {"statistics", stats, METH_O, "Return compile/cache and error statistics."},
    {"shader",
     shader,
     METH_O,
     "Generate bounded display field program, parameter buffer and distance textures."},
    {"mesh",
     mesh,
     METH_VARARGS,
     "Extract material boundary with global shared edges and explicit budgets."},
    {"ray_cast", ray, METH_VARARGS, "Pick a bounded implicit field without generating its mesh."},
    {"submit",
     submit,
     METH_VARARGS,
     "Compile/extract on an owned cancellable native task, without bpy access."},
    {"poll",
     poll,
     METH_O,
     "Retrieve completed task; caller validates graph revision before publication."},
    {"cancel", cancel, METH_O, "Cancel native task while retaining previously published graph."},
    {"finished",
     finished,
     METH_O,
     "Test task completion without transferring discarded mesh data."},
    {nullptr, nullptr, 0, nullptr}};
static PyModuleDef module = {PyModuleDef_HEAD_INIT,
                             "_bpy_implicit",
                             nullptr,
                             -1,
                             methods,
                             nullptr,
                             nullptr,
                             nullptr,
                             nullptr};
}  // namespace

namespace blender {
PyObject *BPyInit_implicit()
{
  return PyModule_Create(&module);
}
}  // namespace blender
