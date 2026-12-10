/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <cmath>
#include <memory>
#include <stdexcept>
#include <tuple>

#include "GEO_packaging_closure.hh"
#include "GEO_packaging_collision.hh"
#include "GEO_packaging_folding.hh"
#include "GEO_packaging_pouch.hh"

namespace {
namespace packaging = blender::geometry::packaging;

struct PyRelease {
  void operator()(PyObject *object) const
  {
    Py_XDECREF(object);
  }
};
using PyOwner = std::unique_ptr<PyObject, PyRelease>;

class AllowThreads {
  PyThreadState *state_ = PyEval_SaveThread();

 public:
  ~AllowThreads()
  {
    PyEval_RestoreThread(state_);
  }
};

PyOwner sequence(PyObject *object)
{
  if (!object) {
    throw std::invalid_argument("PACKAGING_SEQUENCE_MISSING");
  }
  PyOwner result(PySequence_Fast(object, "Expected packaging coordinate/index sequence"));
  if (!result) {
    throw std::invalid_argument("PACKAGING_SEQUENCE_INVALID");
  }
  return result;
}

double number(PyObject *object)
{
  if (!object || PyBool_Check(object)) {
    throw std::invalid_argument("PACKAGING_NUMBER_INVALID");
  }
  const double value = PyFloat_AsDouble(object);
  if (PyErr_Occurred() || !std::isfinite(value)) {
    throw std::invalid_argument("PACKAGING_NUMBER_INVALID");
  }
  return value;
}

packaging::Point point(PyObject *object)
{
  const PyOwner values = sequence(object);
  if (PySequence_Fast_GET_SIZE(values.get()) != 3) {
    throw std::invalid_argument("PACKAGING_POINT_INVALID");
  }
  return {number(PySequence_Fast_GET_ITEM(values.get(), 0)),
          number(PySequence_Fast_GET_ITEM(values.get(), 1)),
          number(PySequence_Fast_GET_ITEM(values.get(), 2))};
}

std::vector<packaging::Point> points(PyObject *object, const Py_ssize_t budget = 4096)
{
  const PyOwner values = sequence(object);
  const Py_ssize_t size = PySequence_Fast_GET_SIZE(values.get());
  if (size > budget) {
    throw std::invalid_argument("PACKAGING_VERTEX_BUDGET_EXCEEDED");
  }
  std::vector<packaging::Point> result;
  result.reserve(size);
  for (Py_ssize_t i = 0; i < size; i++) {
    result.push_back(point(PySequence_Fast_GET_ITEM(values.get(), i)));
  }
  return result;
}

packaging::ConvexSolid solid(PyObject *object, const double tolerance)
{
  if (!PyDict_Check(object)) {
    throw std::invalid_argument("PACKAGING_SOLID_EXPECTED");
  }
  const auto vertices = points(PyDict_GetItemString(object, "vertices"));
  const PyOwner items = sequence(PyDict_GetItemString(object, "faces"));
  const Py_ssize_t size = PySequence_Fast_GET_SIZE(items.get());
  if (size > 4096) {
    throw std::invalid_argument("PACKAGING_FACE_BUDGET_EXCEEDED");
  }
  std::vector<std::vector<int>> faces;
  for (Py_ssize_t i = 0; i < size; i++) {
    const PyOwner face = sequence(PySequence_Fast_GET_ITEM(items.get(), i));
    std::vector<int> indices;
    const Py_ssize_t count = PySequence_Fast_GET_SIZE(face.get());
    if (count > 4096) {
      throw std::invalid_argument("PACKAGING_FACE_VERTEX_BUDGET_EXCEEDED");
    }
    for (Py_ssize_t j = 0; j < count; j++) {
      PyObject *item = PySequence_Fast_GET_ITEM(face.get(), j);
      if (!PyLong_Check(item) || PyBool_Check(item)) {
        throw std::invalid_argument("PACKAGING_INDEX_INVALID");
      }
      const long index = PyLong_AsLong(item);
      if (PyErr_Occurred() || index < 0 || size_t(index) >= vertices.size()) {
        throw std::invalid_argument("PACKAGING_INDEX_INVALID");
      }
      indices.push_back(int(index));
    }
    faces.push_back(std::move(indices));
  }
  return packaging::make_solid(vertices, faces, tolerance);
}

PyObject *contact_object(const packaging::Contact &value)
{
  if (value.kind == packaging::ContactKind::Separated) {
    Py_RETURN_NONE;
  }
  PyOwner vertices(PyList_New(Py_ssize_t(value.points.size())));
  if (!vertices) {
    return nullptr;
  }
  for (size_t i = 0; i < value.points.size(); i++) {
    const auto &p = value.points[i];
    PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
    if (!item) {
      return nullptr;
    }
    PyList_SET_ITEM(vertices.get(), Py_ssize_t(i), item);
  }
  return Py_BuildValue("{s:s,s:d,s:(ddd),s:O}",
                       "kind",
                       value.kind == packaging::ContactKind::Penetration ? "PENETRATION" :
                                                                           "TOUCHING",
                       "depth_mm",
                       value.depth_mm,
                       "axis",
                       value.axis[0],
                       value.axis[1],
                       value.axis[2],
                       "points",
                       vertices.get());
}

PyObject *contacts(PyObject * /*self*/, PyObject *args)
{
  PyObject *objects;
  double tolerance = 1e-6;
  if (!PyArg_ParseTuple(args, "O|d:contacts", &objects, &tolerance)) {
    return nullptr;
  }
  try {
    const PyOwner items = sequence(objects);
    const Py_ssize_t count = PySequence_Fast_GET_SIZE(items.get());
    if (count > 256) {
      throw std::invalid_argument("PACKAGING_PANEL_BUDGET_EXCEEDED");
    }
    std::vector<packaging::ConvexSolid> solids;
    for (Py_ssize_t i = 0; i < count; i++) {
      solids.push_back(solid(PySequence_Fast_GET_ITEM(items.get(), i), tolerance));
    }
    std::vector<std::tuple<Py_ssize_t, Py_ssize_t, packaging::Contact>> overlaps;
    {
      AllowThreads allow_threads;
      for (Py_ssize_t i = 0; i < count; i++) {
        for (Py_ssize_t j = i + 1; j < count; j++) {
          packaging::Contact overlap = packaging::contact(solids[i], solids[j], tolerance);
          if (overlap.kind != packaging::ContactKind::Separated) {
            overlaps.emplace_back(i, j, std::move(overlap));
          }
        }
      }
    }
    PyOwner result(PyList_New(0));
    if (!result) {
      return nullptr;
    }
    for (const auto &[i, j, overlap] : overlaps) {
      PyOwner value(contact_object(overlap));
      PyOwner entry(value ? Py_BuildValue("(nnO)", i, j, value.get()) : nullptr);
      if (!entry || PyList_Append(result.get(), entry.get()) < 0) {
        return nullptr;
      }
    }
    return result.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *translation_sweep(PyObject * /*self*/, PyObject *args)
{
  PyObject *fixed_objects, *moving_objects, *displacement_object;
  double tolerance = 0.0001;
  if (!PyArg_ParseTuple(args,
                        "OOO|d:translation_sweep",
                        &fixed_objects,
                        &moving_objects,
                        &displacement_object,
                        &tolerance))
  {
    return nullptr;
  }
  try {
    const PyOwner fixed_items = sequence(fixed_objects), moving_items = sequence(moving_objects);
    const Py_ssize_t fixed_count = PySequence_Fast_GET_SIZE(fixed_items.get());
    const Py_ssize_t moving_count = PySequence_Fast_GET_SIZE(moving_items.get());
    if (fixed_count < 1 || moving_count < 1 || fixed_count + moving_count > 256) {
      throw std::invalid_argument("PACKAGING_TRANSLATION_PANEL_BUDGET");
    }
    const packaging::Point displacement = point(displacement_object);
    std::vector<packaging::ConvexSolid> fixed, moving;
    for (Py_ssize_t i = 0; i < fixed_count; i++) {
      fixed.push_back(solid(PySequence_Fast_GET_ITEM(fixed_items.get(), i), tolerance));
    }
    for (Py_ssize_t i = 0; i < moving_count; i++) {
      moving.push_back(solid(PySequence_Fast_GET_ITEM(moving_items.get(), i), tolerance));
    }
    std::vector<std::tuple<Py_ssize_t, Py_ssize_t, packaging::TranslationSweep>> hits;
    {
      AllowThreads allow_threads;
      for (Py_ssize_t i = 0; i < fixed_count; i++) {
        for (Py_ssize_t j = 0; j < moving_count; j++) {
          const auto hit = packaging::translation_sweep(
              fixed[i], moving[j], displacement, tolerance);
          if (hit.penetration) {
            hits.emplace_back(i, j, hit);
          }
        }
      }
    }
    PyOwner result(PyList_New(0));
    if (!result) {
      return nullptr;
    }
    for (const auto &[i, j, hit] : hits) {
      PyOwner value(Py_BuildValue("(nnddd)",
                                  i,
                                  j,
                                  hit.interval_start,
                                  hit.interval_end,
                                  (hit.interval_start + hit.interval_end) / 2));
      if (!value || PyList_Append(result.get(), value.get()) < 0) {
        return nullptr;
      }
    }
    return result.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *hinge_band(PyObject * /*self*/, PyObject *args)
{
  PyObject *vertices, *start, *end;
  double radius, tolerance = 1e-6;
  if (!PyArg_ParseTuple(
          args, "OOOd|d:inside_hinge_band", &vertices, &start, &end, &radius, &tolerance))
  {
    return nullptr;
  }
  try {
    return PyBool_FromLong(packaging::inside_hinge_band(
        points(vertices), point(start), point(end), radius, tolerance));
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *matrix_objects(const std::vector<packaging::Matrix4> &matrices)
{
  PyOwner result(PyList_New(Py_ssize_t(matrices.size())));
  if (!result) {
    return nullptr;
  }
  for (size_t i = 0; i < matrices.size(); i++) {
    PyOwner rows(PyTuple_New(4));
    if (!rows) {
      return nullptr;
    }
    for (int j = 0; j < 4; j++) {
      const auto &r = matrices[i][j];
      PyObject *row = Py_BuildValue("(dddd)", r[0], r[1], r[2], r[3]);
      if (!row) {
        return nullptr;
      }
      PyTuple_SET_ITEM(rows.get(), j, row);
    }
    PyList_SET_ITEM(result.get(), Py_ssize_t(i), rows.release());
  }
  return result.release();
}

PyObject *point_objects(const std::vector<packaging::Point> &points)
{
  PyOwner result(PyList_New(Py_ssize_t(points.size())));
  if (!result) {
    return nullptr;
  }
  for (size_t i = 0; i < points.size(); i++) {
    const auto &p = points[i];
    PyObject *value = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
    if (!value) {
      return nullptr;
    }
    PyList_SET_ITEM(result.get(), Py_ssize_t(i), value);
  }
  return result.release();
}

std::vector<packaging::FiniteCreaseStep> finite_steps(PyObject *objects)
{
  const PyOwner items = sequence(objects);
  const Py_ssize_t count = PySequence_Fast_GET_SIZE(items.get());
  if (count > 24) {
    throw std::invalid_argument("PACKAGING_FINITE_CREASE_BUDGET_EXCEEDED");
  }
  std::vector<packaging::FiniteCreaseStep> steps;
  for (Py_ssize_t i = 0; i < count; i++) {
    const PyOwner entry = sequence(PySequence_Fast_GET_ITEM(items.get(), i));
    if (PySequence_Fast_GET_SIZE(entry.get()) != 8) {
      throw std::invalid_argument("PACKAGING_FINITE_CREASE_STEP_INVALID");
    }
    PyObject *parent = PySequence_Fast_GET_ITEM(entry.get(), 0);
    PyObject *side = PySequence_Fast_GET_ITEM(entry.get(), 3);
    if (!PyLong_Check(parent) || PyBool_Check(parent) || !PyLong_Check(side) || PyBool_Check(side))
    {
      throw std::invalid_argument("PACKAGING_FINITE_CREASE_INDEX_INVALID");
    }
    const long parent_index = PyLong_AsLong(parent), child_side = PyLong_AsLong(side);
    if (PyErr_Occurred() || parent_index < 0 || parent_index > i ||
        (child_side != -1 && child_side != 1))
    {
      throw std::invalid_argument("PACKAGING_FINITE_CREASE_INDEX_INVALID");
    }
    steps.push_back({int(parent_index),
                     point(PySequence_Fast_GET_ITEM(entry.get(), 1)),
                     point(PySequence_Fast_GET_ITEM(entry.get(), 2)),
                     int(child_side),
                     number(PySequence_Fast_GET_ITEM(entry.get(), 4)),
                     number(PySequence_Fast_GET_ITEM(entry.get(), 5)),
                     number(PySequence_Fast_GET_ITEM(entry.get(), 6)),
                     number(PySequence_Fast_GET_ITEM(entry.get(), 7))});
  }
  return steps;
}

PyObject *finite_crease_tree(PyObject * /*self*/, PyObject *args)
{
  PyObject *objects;
  int segments = 8;
  if (!PyArg_ParseTuple(args, "O|i:finite_crease_tree", &objects, &segments)) {
    return nullptr;
  }
  try {
    const auto steps = finite_steps(objects);
    packaging::FiniteCreaseResult evaluated;
    {
      AllowThreads allow_threads;
      evaluated = packaging::finite_crease_tree(steps, segments);
    }
    PyOwner matrices(matrix_objects(evaluated.matrices));
    PyOwner pieces(PyList_New(0));
    if (!matrices || !pieces) {
      return nullptr;
    }
    for (const auto &piece : evaluated.pieces) {
      PyOwner vertices(point_objects(piece.vertices)), flat(point_objects(piece.flat_source));
      PyOwner entry(vertices && flat ? Py_BuildValue("{s:i,s:O,s:O}",
                                                     "step",
                                                     piece.step,
                                                     "vertices",
                                                     vertices.get(),
                                                     "flat_source",
                                                     flat.get()) :
                                       nullptr);
      if (!entry || PyList_Append(pieces.get(), entry.get()) < 0) {
        return nullptr;
      }
    }
    return Py_BuildValue("{s:O,s:O,s:d}",
                         "matrices",
                         matrices.get(),
                         "pieces",
                         pieces.get(),
                         "max_attachment_error_mm",
                         evaluated.max_attachment_error_mm);
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *finite_crease_sweep(PyObject * /*self*/, PyObject *args)
{
  PyObject *objects, *ends, *parts, *requested;
  int segments = 8, max_intervals = 20000;
  double tolerance = 1e-4;
  if (!PyArg_ParseTuple(args,
                        "OOOO|idi:finite_crease_sweep",
                        &objects,
                        &ends,
                        &parts,
                        &requested,
                        &segments,
                        &tolerance,
                        &max_intervals))
  {
    return nullptr;
  }
  try {
    const auto steps = finite_steps(objects);
    const PyOwner angle_items = sequence(ends), panel_items = sequence(parts),
                  pairs_items = sequence(requested);
    const Py_ssize_t n = PySequence_Fast_GET_SIZE(angle_items.get());
    const Py_ssize_t panel_count = PySequence_Fast_GET_SIZE(panel_items.get());
    const Py_ssize_t pair_count = PySequence_Fast_GET_SIZE(pairs_items.get());
    if (size_t(n) != steps.size() || panel_count < 1 || panel_count > 128 || pair_count > 4096) {
      throw std::invalid_argument("PACKAGING_SWEEP_INPUT_OR_BUDGET_INVALID");
    }
    std::vector<double> angles;
    for (Py_ssize_t i = 0; i < n; i++) {
      angles.push_back(number(PySequence_Fast_GET_ITEM(angle_items.get(), i)));
    }
    std::vector<packaging::SweepPanel> panels;
    for (Py_ssize_t i = 0; i < panel_count; i++) {
      PyObject *item = PySequence_Fast_GET_ITEM(panel_items.get(), i);
      const auto validated = solid(item, tolerance);
      PyObject *owner = PyDict_GetItemString(item, "node");
      if (!owner || !PyLong_Check(owner) || PyBool_Check(owner)) {
        throw std::invalid_argument("PACKAGING_SWEEP_OWNER_INVALID");
      }
      const long node = PyLong_AsLong(owner);
      if (PyErr_Occurred() || node < 0 || node > n) {
        throw std::invalid_argument("PACKAGING_SWEEP_OWNER_INVALID");
      }
      packaging::SweepPanel panel{int(node), validated.vertices, {}};
      const PyOwner faces = sequence(PyDict_GetItemString(item, "faces"));
      for (Py_ssize_t j = 0; j < PySequence_Fast_GET_SIZE(faces.get()); j++) {
        const PyOwner face = sequence(PySequence_Fast_GET_ITEM(faces.get(), j));
        std::vector<int> indices;
        for (Py_ssize_t k = 0; k < PySequence_Fast_GET_SIZE(face.get()); k++) {
          indices.push_back(int(PyLong_AsLong(PySequence_Fast_GET_ITEM(face.get(), k))));
        }
        panel.faces.push_back(std::move(indices));
      }
      panels.push_back(std::move(panel));
    }
    std::vector<std::pair<int, int>> pairs;
    for (Py_ssize_t i = 0; i < pair_count; i++) {
      const PyOwner pair = sequence(PySequence_Fast_GET_ITEM(pairs_items.get(), i));
      if (PySequence_Fast_GET_SIZE(pair.get()) != 2) {
        throw std::invalid_argument("PACKAGING_SWEEP_PAIR_INVALID");
      }
      int ids[2];
      for (int j = 0; j < 2; j++) {
        PyObject *value = PySequence_Fast_GET_ITEM(pair.get(), j);
        if (!PyLong_Check(value) || PyBool_Check(value)) {
          throw std::invalid_argument("PACKAGING_SWEEP_PAIR_INVALID");
        }
        const long id = PyLong_AsLong(value);
        if (PyErr_Occurred() || id < 0 || id >= panel_count + n * segments) {
          throw std::invalid_argument("PACKAGING_SWEEP_PAIR_INVALID");
        }
        ids[j] = int(id);
      }
      pairs.emplace_back(ids[0], ids[1]);
    }
    std::vector<packaging::SweepPairResult> result;
    {
      AllowThreads allow_threads;
      result = packaging::finite_crease_sweep(
          steps, angles, panels, pairs, segments, tolerance, max_intervals);
    }
    PyOwner rows(PyList_New(0));
    if (!rows) {
      return nullptr;
    }
    for (const auto &row : result) {
      const char *status = row.status == packaging::SweepStatus::Proven      ? "PROVEN" :
                           row.status == packaging::SweepStatus::Penetration ? "PENETRATION" :
                                                                               "UNRESOLVED";
      PyOwner value(Py_BuildValue("{s:i,s:i,s:s,s:d,s:d,s:d,s:d,s:i}",
                                  "first",
                                  row.first,
                                  "second",
                                  row.second,
                                  "status",
                                  status,
                                  "interval_start",
                                  row.interval_start,
                                  "interval_end",
                                  row.interval_end,
                                  "witness",
                                  row.witness,
                                  "depth_mm",
                                  row.depth_mm,
                                  "intervals",
                                  row.intervals));
      if (!value || PyList_Append(rows.get(), value.get()) < 0) {
        return nullptr;
      }
    }
    return rows.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

packaging::SurfacePatches surface_patches(PyObject *object)
{
  const PyOwner items = sequence(object);
  const Py_ssize_t count = PySequence_Fast_GET_SIZE(items.get());
  if (count < 1 || count > 128) {
    throw std::invalid_argument("PACKAGING_LAYER_PATCH_BUDGET_INVALID");
  }
  packaging::SurfacePatches result;
  for (Py_ssize_t i = 0; i < count; i++) {
    auto patch = points(PySequence_Fast_GET_ITEM(items.get(), i));
    if (patch.size() < 3 || patch.size() > 64) {
      throw std::invalid_argument("PACKAGING_LAYER_FACE_SIZE_INVALID");
    }
    result.push_back(std::move(patch));
  }
  return result;
}

PyObject *measure_layer_contact(PyObject * /*self*/, PyObject *args)
{
  PyObject *source, *target;
  double nominal_gap = 0.0, tolerance = 1e-4;
  if (!PyArg_ParseTuple(
          args, "OO|dd:measure_layer_contact", &source, &target, &nominal_gap, &tolerance))
  {
    return nullptr;
  }
  try {
    const auto source_patches = surface_patches(source), target_patches = surface_patches(target);
    packaging::LayerContactResult result;
    {
      AllowThreads allow_threads;
      result = packaging::measure_layer_contact(
          source_patches, target_patches, nominal_gap, tolerance);
    }
    return Py_BuildValue("{s:d,s:d,s:d,s:d,s:O,s:O}",
                         "min_signed_gap_mm",
                         result.min_signed_gap_mm,
                         "max_signed_gap_mm",
                         result.max_signed_gap_mm,
                         "opposed_normal_dot",
                         result.opposed_normal_dot,
                         "max_gap_residual_mm",
                         result.max_gap_residual_mm,
                         "projected_inside_target",
                         result.projected_inside_target ? Py_True : Py_False,
                         "geometric_contact_passed",
                         result.passed ? Py_True : Py_False);
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *fold_tree(PyObject * /*self*/, PyObject *object)
{
  try {
    const PyOwner items = sequence(object);
    const Py_ssize_t count = PySequence_Fast_GET_SIZE(items.get());
    if (count > 256) {
      throw std::invalid_argument("PACKAGING_FOLD_STEP_BUDGET_EXCEEDED");
    }
    std::vector<packaging::HingeStep> steps;
    for (Py_ssize_t i = 0; i < count; i++) {
      const PyOwner entry = sequence(PySequence_Fast_GET_ITEM(items.get(), i));
      if (PySequence_Fast_GET_SIZE(entry.get()) != 4) {
        throw std::invalid_argument("PACKAGING_FOLD_STEP_INVALID");
      }
      PyObject *parent = PySequence_Fast_GET_ITEM(entry.get(), 0);
      if (!PyLong_Check(parent) || PyBool_Check(parent)) {
        throw std::invalid_argument("PACKAGING_FOLD_PARENT_INVALID");
      }
      const long index = PyLong_AsLong(parent);
      if (PyErr_Occurred() || index < 0 || index > i) {
        throw std::invalid_argument("PACKAGING_FOLD_PARENT_ORDER_INVALID");
      }
      steps.push_back({int(index),
                       point(PySequence_Fast_GET_ITEM(entry.get(), 1)),
                       point(PySequence_Fast_GET_ITEM(entry.get(), 2)),
                       number(PySequence_Fast_GET_ITEM(entry.get(), 3))});
    }
    std::vector<packaging::Matrix4> matrices;
    {
      AllowThreads allow_threads;
      matrices = packaging::fold_tree(steps);
    }
    return matrix_objects(matrices);
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *pouch_preview(PyObject * /*self*/, PyObject *args)
{
  PyObject *w, *h, *s, *amount = nullptr;
  int across = 48, height = 48, condition = 0;
  if (!PyArg_ParseTuple(
          args, "OOO|iiiO:pouch_preview", &w, &h, &s, &across, &height, &condition, &amount))
  {
    return nullptr;
  }
  try {
    const auto result = packaging::pouch_preview(
        number(w), number(h), number(s), across, height, condition, amount ? number(amount) : 0);
    PyOwner vertices(PyList_New(0)), source(PyList_New(0)), faces(PyList_New(0));
    PyOwner owners(PyList_New(0)), masks(PyList_New(0)), xs(PyList_New(0)), ys(PyList_New(0));
    PyOwner triangles(PyList_New(0));
    if (!vertices || !source || !faces || !owners || !masks || !xs || !ys || !triangles) {
      return nullptr;
    }
    const auto append = [](PyOwner &list, PyObject *item) {
      PyOwner owned(item);
      return owned && PyList_Append(list.get(), item) == 0;
    };
    for (size_t i = 0; i < result.vertices.size(); i++) {
      const auto &p = result.vertices[i];
      const auto &uv = result.source_mm[i];
      if (!append(vertices, Py_BuildValue("(ddd)", p[0], p[1], p[2])) ||
          !append(source, Py_BuildValue("(dd)", uv[0], uv[1])))
      {
        return nullptr;
      }
    }
    for (size_t i = 0; i < result.faces.size(); i++) {
      const auto &face = result.faces[i];
      if (!append(faces, Py_BuildValue("(iiii)", face[0], face[1], face[2], face[3])) ||
          !append(owners, PyLong_FromLong(result.owners[i])) ||
          !append(masks, PyLong_FromLong(result.seal_masks[i])))
      {
        return nullptr;
      }
    }
    for (const double value : result.grid_x) {
      if (!append(xs, PyFloat_FromDouble(value))) {
        return nullptr;
      }
    }
    for (const double value : result.grid_y) {
      if (!append(ys, PyFloat_FromDouble(value))) {
        return nullptr;
      }
    }
    for (const auto &tri : result.triangles) {
      if (!append(triangles, Py_BuildValue("(iii)", tri[0], tri[1], tri[2]))) {
        return nullptr;
      }
    }
    return Py_BuildValue("{s:O,s:O,s:O,s:O,s:O,s:O,s:O,s:O,s:i}",
                         "vertices",
                         vertices.get(),
                         "source_mm",
                         source.get(),
                         "faces",
                         faces.get(),
                         "owners",
                         owners.get(),
                         "seal_masks",
                         masks.get(),
                         "grid_x",
                         xs.get(),
                         "grid_y",
                         ys.get(),
                         "triangles",
                         triangles.get(),
                         "self_intersections",
                         result.self_intersections);
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *pouch_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *w, *h, *s, *samples, *amount = nullptr;
  int side, condition = 0;
  if (!PyArg_ParseTuple(
          args, "OOOiO|iO:pouch_points", &w, &h, &s, &side, &samples, &condition, &amount))
  {
    return nullptr;
  }
  try {
    const double width = number(w), height = number(h), seal = number(s);
    const auto input = points(samples);
    PyOwner result(PyList_New(Py_ssize_t(input.size())));
    if (!result) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::pouch_point(width,
                                            height,
                                            seal,
                                            side,
                                            input[i][0],
                                            input[i][1],
                                            condition,
                                            amount ? number(amount) : 0);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(result.get(), Py_ssize_t(i), item);
    }
    return result.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

struct SoftBagInput {
  int variant, condition;
  double width, height, gusset, seal, amount;
  explicit SoftBagInput(PyObject *object)
  {
    if (!PyDict_Check(object)) {
      throw std::invalid_argument("SOFTBAG_CONFIGURATION_EXPECTED");
    }
    const auto get = [object](const char *key) {
      return number(PyDict_GetItemString(object, key));
    };
    const double v = get("variant"), c = get("condition");
    if (v != std::floor(v) || c != std::floor(c) || v < 0 || v > 2 || c < 0 || c > 2) {
      throw std::invalid_argument("SOFTBAG_CONFIGURATION_ENUM");
    }
    variant = int(v);
    condition = int(c);
    width = get("width");
    height = get("height");
    gusset = get("gusset");
    seal = get("seal");
    amount = get("amount");
  }
};

PyObject *softbag_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *config, *samples;
  int owner;
  if (!PyArg_ParseTuple(args, "OiO:softbag_points", &config, &owner, &samples)) {
    return nullptr;
  }
  try {
    const SoftBagInput in(config);
    const auto input = points(samples);
    PyOwner result(PyList_New(Py_ssize_t(input.size())));
    if (!result) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::softbag_point(in.variant,
                                              in.width,
                                              in.height,
                                              in.gusset,
                                              in.seal,
                                              owner,
                                              input[i][0],
                                              input[i][1],
                                              in.condition,
                                              in.amount);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(result.get(), Py_ssize_t(i), item);
    }
    return result.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *softbag_preview(PyObject * /*self*/, PyObject *args)
{
  PyObject *config;
  int segments = 24;
  if (!PyArg_ParseTuple(args, "O|i:softbag_preview", &config, &segments)) {
    return nullptr;
  }
  try {
    const SoftBagInput in(config);
    packaging::SoftBagPreview result;
    {
      AllowThreads allow_threads;
      result = packaging::softbag_preview(
          in.variant, in.width, in.height, in.gusset, in.seal, segments, in.condition, in.amount);
    }
    PyOwner vertices(PyList_New(0)), source(PyList_New(0)), faces(PyList_New(0));
    PyOwner owners(PyList_New(0)), masks(PyList_New(0)), back_owners(PyList_New(0)),
        back_uv(PyList_New(0));
    if (!vertices || !source || !faces || !owners || !masks || !back_owners || !back_uv) {
      return nullptr;
    }
    const auto append = [](PyOwner &list, PyObject *item) {
      PyOwner owned(item);
      return owned && PyList_Append(list.get(), item) == 0;
    };
    for (size_t i = 0; i < result.vertices.size(); i++) {
      const auto &p = result.vertices[i];
      const auto &uv = result.source_mm[i];
      if (!append(vertices, Py_BuildValue("(ddd)", p[0], p[1], p[2])) ||
          !append(source, Py_BuildValue("(dd)", uv[0], uv[1])))
      {
        return nullptr;
      }
    }
    for (size_t i = 0; i < result.faces.size(); i++) {
      const auto &f = result.faces[i];
      const auto &uv = result.back_source_mm[i];
      if (!append(faces, Py_BuildValue("(iii)", f[0], f[1], f[2])) ||
          !append(owners, PyLong_FromLong(result.owners[i])) ||
          !append(masks, PyLong_FromLong(result.seal_masks[i])) ||
          !append(back_owners, PyLong_FromLong(result.back_owners[i])) ||
          !append(
              back_uv,
              Py_BuildValue(
                  "((dd)(dd)(dd))", uv[0][0], uv[0][1], uv[1][0], uv[1][1], uv[2][0], uv[2][1])))
      {
        return nullptr;
      }
    }
    PyOwner pairs(PyList_New(0));
    if (!pairs) {
      return nullptr;
    }
    for (const auto &pair : result.intersection_pairs) {
      if (!append(pairs, Py_BuildValue("(ii)", pair[0], pair[1]))) {
        return nullptr;
      }
    }
    return Py_BuildValue("{s:O,s:O,s:O,s:O,s:O,s:O,s:O,s:d,s:d,s:i,s:O}",
                         "vertices",
                         vertices.get(),
                         "source_mm",
                         source.get(),
                         "faces",
                         faces.get(),
                         "owners",
                         owners.get(),
                         "seal_masks",
                         masks.get(),
                         "back_owners",
                         back_owners.get(),
                         "back_source_mm",
                         back_uv.get(),
                         "max_stretch_ratio",
                         result.max_stretch_ratio,
                         "max_compression_ratio",
                         result.max_compression_ratio,
                         "self_intersections",
                         result.self_intersections,
                         "intersection_pairs",
                         pairs.get());
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *softbag_intersections(PyObject * /*self*/, PyObject *args)
{
  PyObject *vertices_object, *faces_object;
  int details = 0;
  if (!PyArg_ParseTuple(
          args, "OO|p:softbag_intersections", &vertices_object, &faces_object, &details))
  {
    return nullptr;
  }
  try {
    const auto vertices = points(vertices_object, 100000);
    const PyOwner rows = sequence(faces_object);
    const Py_ssize_t count = PySequence_Fast_GET_SIZE(rows.get());
    if (count > 100000) {
      throw std::invalid_argument("SOFTBAG_TRIANGLE_BUDGET");
    }
    std::vector<std::array<int, 3>> faces;
    for (Py_ssize_t i = 0; i < count; i++) {
      const PyOwner row = sequence(PySequence_Fast_GET_ITEM(rows.get(), i));
      if (PySequence_Fast_GET_SIZE(row.get()) != 3) {
        throw std::invalid_argument("SOFTBAG_TRIANGLE_EXPECTED");
      }
      std::array<int, 3> face;
      for (int j = 0; j < 3; j++) {
        PyObject *item = PySequence_Fast_GET_ITEM(row.get(), j);
        if (!PyLong_Check(item) || PyBool_Check(item)) {
          throw std::invalid_argument("SOFTBAG_TRIANGLE_INDEX");
        }
        const long index = PyLong_AsLong(item);
        if (PyErr_Occurred() || index < 0 || size_t(index) >= vertices.size()) {
          throw std::invalid_argument("SOFTBAG_TRIANGLE_INDEX");
        }
        face[j] = int(index);
      }
      faces.push_back(face);
    }
    int result;
    std::vector<std::array<int, 2>> pairs;
    {
      AllowThreads allow_threads;
      result = packaging::softbag_intersections(vertices, faces, details ? &pairs : nullptr);
    }
    if (details) {
      PyOwner rows(PyList_New(Py_ssize_t(pairs.size())));
      if (!rows) {
        return nullptr;
      }
      for (size_t i = 0; i < pairs.size(); i++) {
        PyObject *item = Py_BuildValue("(ii)", pairs[i][0], pairs[i][1]);
        if (!item) {
          return nullptr;
        }
        PyList_SET_ITEM(rows.get(), Py_ssize_t(i), item);
      }
      return Py_BuildValue("{s:i,s:O}", "count", result, "first_pairs", rows.get());
    }
    return PyLong_FromLong(result);
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *subtract_cutouts(PyObject *args, const bool polygon_cutouts)
{
  PyObject *patches_object, *rectangles_object;
  if (!PyArg_ParseTuple(args,
                        polygon_cutouts ? "OO:subtract_polygons" : "OO:subtract_rectangles",
                        &patches_object,
                        &rectangles_object))
  {
    return nullptr;
  }
  try {
    auto patches = surface_patches(patches_object);
    const PyOwner rows = sequence(rectangles_object);
    if (PySequence_Fast_GET_SIZE(rows.get()) > 64) {
      throw std::invalid_argument("PACKAGING_CUTOUT_BUDGET_EXCEEDED");
    }
    std::vector<std::array<double, 4>> rectangles;
    for (Py_ssize_t i = 0; !polygon_cutouts && i < PySequence_Fast_GET_SIZE(rows.get()); i++) {
      const PyOwner row = sequence(PySequence_Fast_GET_ITEM(rows.get(), i));
      if (PySequence_Fast_GET_SIZE(row.get()) != 4) {
        throw std::invalid_argument("PACKAGING_CUTOUT_RECTANGLE_INVALID");
      }
      rectangles.push_back({number(PySequence_Fast_GET_ITEM(row.get(), 0)),
                            number(PySequence_Fast_GET_ITEM(row.get(), 1)),
                            number(PySequence_Fast_GET_ITEM(row.get(), 2)),
                            number(PySequence_Fast_GET_ITEM(row.get(), 3))});
    }
    packaging::SurfacePatches result;
    const auto polygons = polygon_cutouts && PySequence_Fast_GET_SIZE(rows.get()) > 0 ?
                              surface_patches(rectangles_object) :
                              packaging::SurfacePatches{};
    {
      AllowThreads allow_threads;
      result = polygon_cutouts ? packaging::subtract_polygons(patches, polygons) :
                                 packaging::subtract_rectangles(patches, rectangles);
    }
    PyOwner output(PyList_New(Py_ssize_t(result.size())));
    if (!output) {
      return nullptr;
    }
    for (size_t i = 0; i < result.size(); i++) {
      PyOwner ring(PyList_New(Py_ssize_t(result[i].size())));
      if (!ring) {
        return nullptr;
      }
      for (size_t j = 0; j < result[i].size(); j++) {
        const auto &p = result[i][j];
        PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
        if (!item) {
          return nullptr;
        }
        PyList_SET_ITEM(ring.get(), Py_ssize_t(j), item);
      }
      PyList_SET_ITEM(output.get(), Py_ssize_t(i), ring.release());
    }
    return output.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *subtract_rectangles(PyObject * /*self*/, PyObject *args)
{
  return subtract_cutouts(args, false);
}

PyObject *subtract_polygons(PyObject * /*self*/, PyObject *args)
{
  return subtract_cutouts(args, true);
}

PyObject *roll_top_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *config, *samples;
  int mode;
  if (!PyArg_ParseTuple(args, "OiO:roll_top_points", &config, &mode, &samples)) {
    return nullptr;
  }
  try {
    if (!PyDict_Check(config)) {
      throw std::invalid_argument("ROLL_CONFIGURATION_OBJECT_REQUIRED");
    }
    const auto get = [config](const char *key) {
      return number(PyDict_GetItemString(config, key));
    };
    const packaging::RollTopConfig c = {get("width"),
                                        get("height"),
                                        get("seal"),
                                        get("zone_height_mm"),
                                        get("core_radius_mm"),
                                        get("radial_pitch_mm"),
                                        get("turns"),
                                        get("wire_offset_mm"),
                                        get("wire_width_mm"),
                                        get("wire_thickness_mm"),
                                        get("end_extension_mm"),
                                        get("end_bend_radius_mm"),
                                        get("progress")};
    c.validate();
    const auto input = points(samples, 65536);
    PyOwner result(PyList_New(Py_ssize_t(input.size())));
    if (!result) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::roll_top_point(c, mode, input[i]);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(result.get(), Py_ssize_t(i), item);
    }
    return Py_BuildValue("{s:O,s:d,s:d,s:d}",
                         "points",
                         result.get(),
                         "required_arc_mm",
                         c.arc(c.target_angle()),
                         "rolled_arc_mm",
                         c.arc(c.angle()),
                         "angle_rad",
                         c.angle());
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *spout_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *config, *samples;
  int mode;
  if (!PyArg_ParseTuple(args, "OiO:spout_points", &config, &mode, &samples)) {
    return nullptr;
  }
  try {
    if (!PyDict_Check(config)) {
      throw std::invalid_argument("SPOUT_CONFIGURATION_OBJECT_REQUIRED");
    }
    const auto get = [config](const char *key) {
      return number(PyDict_GetItemString(config, key));
    };
    const packaging::SpoutConfig c = {get("width"),
                                      get("height"),
                                      get("seal"),
                                      get("inner_radius"),
                                      get("outer_radius"),
                                      get("clearance"),
                                      get("flange_radius"),
                                      get("flange_thickness"),
                                      get("length"),
                                      get("depth"),
                                      get("margin")};
    c.validate();
    const auto input = points(samples, 65536);
    PyOwner output(PyList_New(Py_ssize_t(input.size())));
    if (!output) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::spout_point(c, mode, input[i]);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(output.get(), Py_ssize_t(i), item);
    }
    return output.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *zipper_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *config, *samples;
  int mode;
  if (!PyArg_ParseTuple(args, "OiO:zipper_points", &config, &mode, &samples)) {
    return nullptr;
  }
  try {
    if (!PyDict_Check(config)) {
      throw std::invalid_argument("ZIPPER_CONFIGURATION_OBJECT_REQUIRED");
    }
    const auto get = [config](const char *key) {
      return number(PyDict_GetItemString(config, key));
    };
    const packaging::ZipperConfig c = {get("width"),
                                       get("height"),
                                       get("seal"),
                                       get("scale"),
                                       get("margin"),
                                       get("end"),
                                       get("progress")};
    c.validate();
    const auto input = points(samples, 65536);
    PyOwner output(PyList_New(Py_ssize_t(input.size())));
    PyOwner sections(PyList_New(8));
    if (!output || !sections) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::zipper_point(c, mode, input[i]);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(output.get(), Py_ssize_t(i), item);
    }
    const auto rows = packaging::zipper_sections();
    for (size_t i = 0; i < rows.size(); i++) {
      const auto &r = rows[i];
      PyObject *item = Py_BuildValue("(idddd)", int(r[0]), r[1], r[2], r[3], r[4]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(sections.get(), Py_ssize_t(i), item);
    }
    PyOwner profiles(PyList_New(2));
    if (!profiles) {
      return nullptr;
    }
    const auto outlines = packaging::zipper_profiles();
    for (size_t i = 0; i < outlines.size(); i++) {
      PyOwner ring(PyList_New(Py_ssize_t(outlines[i].size())));
      if (!ring) {
        return nullptr;
      }
      for (size_t j = 0; j < outlines[i].size(); j++) {
        const auto &p = outlines[i][j];
        PyObject *item = Py_BuildValue("(idd)", int(p[0]), p[1], p[2]);
        if (!item) {
          return nullptr;
        }
        PyList_SET_ITEM(ring.get(), Py_ssize_t(j), item);
      }
      PyList_SET_ITEM(profiles.get(), Py_ssize_t(i), ring.release());
    }
    return Py_BuildValue("{s:O,s:O,s:O}",
                         "points",
                         output.get(),
                         "sections",
                         sections.get(),
                         "profiles",
                         profiles.get());
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *single_web_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *w, *h, *lap, *seal, *samples;
  if (!PyArg_ParseTuple(args, "OOOOO:single_web_points", &w, &h, &lap, &seal, &samples)) {
    return nullptr;
  }
  try {
    const double width = number(w), height = number(h), l = number(lap), s = number(seal);
    packaging::single_web_point(width, height, l, s, {0, 0, 0});
    const auto input = points(samples, 65536);
    PyOwner result(PyList_New(Py_ssize_t(input.size())));
    if (!result) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::single_web_point(width, height, l, s, input[i]);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(result.get(), Py_ssize_t(i), item);
    }
    return result.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *arc_bottom_points(PyObject * /*self*/, PyObject *args)
{
  PyObject *w, *h, *g, *s, *r, *owner, *samples;
  if (!PyArg_ParseTuple(args, "OOOOOOO:arc_bottom_points", &w, &h, &g, &s, &r, &owner, &samples)) {
    return nullptr;
  }
  try {
    const double width = number(w), height = number(h), gusset = number(g), seal = number(s),
                 rise = number(r);
    if (!PyLong_Check(owner) || PyBool_Check(owner)) {
      throw std::invalid_argument("ARC_BOTTOM_OWNER_INVALID");
    }
    const long side = PyLong_AsLong(owner);
    if (PyErr_Occurred() || side < 0 || side > 2) {
      throw std::invalid_argument("ARC_BOTTOM_OWNER_INVALID");
    }
    packaging::arc_bottom_point(
        width, height, gusset, seal, rise, int(side), {width / 2, rise, 0.});
    const auto input = points(samples, 65536);
    PyOwner result(PyList_New(Py_ssize_t(input.size())));
    if (!result) {
      return nullptr;
    }
    for (size_t i = 0; i < input.size(); i++) {
      const auto p = packaging::arc_bottom_point(
          width, height, gusset, seal, rise, side, input[i]);
      PyObject *item = Py_BuildValue("(ddd)", p[0], p[1], p[2]);
      if (!item) {
        return nullptr;
      }
      PyList_SET_ITEM(result.get(), Py_ssize_t(i), item);
    }
    return result.release();
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyMethodDef methods[] = {
    {"spout_points",
     spout_points,
     METH_VARARGS,
     "Map reference films and an open flanged spout on its planar installation pad."},
    {"zipper_points",
     zipper_points,
     METH_VARARGS,
     "Fixed single-track profile and appearance mapping."},
    {"arc_bottom_points",
     arc_bottom_points,
     METH_VARARGS,
     "Map the independent arc-bottom reference films."},
    {"single_web_points",
     single_web_points,
     METH_VARARGS,
     "Single-web lap and bottom-seal appearance."},
    {"roll_top_points",
     roll_top_points,
     METH_VARARGS,
     "Native neutral-arc roll and tin-tie mapping."},
    {"softbag_preview",
     softbag_preview,
     METH_VARARGS,
     "Create a multi-film uncalibrated appearance with explicit two-sided weld UVs."},
    {"softbag_points",
     softbag_points,
     METH_VARARGS,
     "Map immutable multi-film reference points into the same native appearance."},
    {"softbag_intersections",
     softbag_intersections,
     METH_VARARGS,
     "Count proper crossings and positive-area coplanar overlaps of discrete triangles."},
    {"subtract_polygons",
     subtract_polygons,
     METH_VARARGS,
     "Subtract convex planar XY through-cuts, retaining finite material bridges in mm."},
    {"subtract_rectangles",
     subtract_rectangles,
     METH_VARARGS,
     "Subtract finite rectangular through-cuts from convex planar XY patches in mm."},
    {"pouch_preview",
     pouch_preview,
     METH_VARARGS,
     "Create an uncalibrated two-film appearance with welded bands and an open top in mm."},
    {"pouch_points",
     pouch_points,
     METH_VARARGS,
     "Map paired film reference points to the same uncalibrated appearance surface."},
    {"finite_crease_sweep",
     finite_crease_sweep,
     METH_VARARGS,
     "Conservatively certify requested finite-crease solid sweeps or report "
     "penetration/unresolved."},
    {"measure_layer_contact",
     measure_layer_contact,
     METH_VARARGS,
     "Measure layer face gaps, orientation and coverage over finite patch unions in mm."},
    {"finite_crease_tree",
     finite_crease_tree,
     METH_VARARGS,
     "Integrate finite compressed crease strips and their attached rigid tree in mm."},
    {"fold_tree",
     fold_tree,
     METH_O,
     "Evaluate an immutable parent-ordered rigid hinge tree in mm."},
    {"contacts",
     contacts,
     METH_VARARGS,
     "Validate closed convex solids and batch SAT/edge clipping in mm."},
    {"translation_sweep",
     translation_sweep,
     METH_VARARGS,
     "Check every cross-object convex pair continuously under pure translation in mm."},
    {"inside_hinge_band",
     hinge_band,
     METH_VARARGS,
     "Check every contact point against a finite crease band."},
    {nullptr, nullptr, 0, nullptr},
};
PyModuleDef module = {PyModuleDef_HEAD_INIT,
                      "_bpy_packaging",
                      nullptr,
                      -1,
                      methods,
                      nullptr,
                      nullptr,
                      nullptr,
                      nullptr};
}  // namespace

namespace blender {
PyObject *BPyInit_packaging()
{
  return PyModule_Create(&module);
}
}  // namespace blender
