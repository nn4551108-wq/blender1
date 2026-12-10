/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <cmath>
#include <memory>

#include "GEO_paper_model.hh"
#include "GEO_paper_model_layout.hh"
#include "GEO_paper_model_texture.hh"

namespace {
namespace paper = blender::geometry::paper_model;
struct Release {
  void operator()(PyObject *p) const
  {
    Py_XDECREF(p);
  }
};
using Owned = std::unique_ptr<PyObject, Release>;

Owned sequence(PyObject *p, Py_ssize_t limit)
{
  Owned result(PySequence_Fast(p, "PAPER_SEQUENCE_EXPECTED"));
  if (!result || PySequence_Fast_GET_SIZE(result.get()) > limit) {
    throw paper::InputError("PAPER_INPUT_BUDGET");
  }
  return result;
}
int integer(PyObject *p)
{
  if (!PyLong_Check(p) || PyBool_Check(p)) {
    throw paper::InputError("PAPER_INDEX_INVALID");
  }
  const long v = PyLong_AsLong(p);
  if (PyErr_Occurred() || v < 0 || v > 100000) {
    throw paper::InputError("PAPER_INDEX_INVALID");
  }
  return int(v);
}
double number(PyObject *p)
{
  if (PyBool_Check(p)) {
    throw paper::InputError("PAPER_NUMBER_INVALID");
  }
  const double v = PyFloat_AsDouble(p);
  if (PyErr_Occurred() || !std::isfinite(v)) {
    throw paper::InputError("PAPER_NUMBER_INVALID");
  }
  return v;
}
PyObject *item(const Owned &p, Py_ssize_t i)
{
  return PySequence_Fast_GET_ITEM(p.get(), i);
}
void append(Owned &list, PyObject *value)
{
  Owned owned(value);
  if (!owned || PyList_Append(list.get(), value) < 0) {
    throw paper::InputError("PAPER_PYTHON_ALLOCATION");
  }
}
PyObject *matrix(const paper::Matrix4 &m)
{
  return Py_BuildValue("((dddd)(dddd)(dddd)(dddd))",
                       m[0][0],
                       m[0][1],
                       m[0][2],
                       m[0][3],
                       m[1][0],
                       m[1][1],
                       m[1][2],
                       m[1][3],
                       m[2][0],
                       m[2][1],
                       m[2][2],
                       m[2][3],
                       m[3][0],
                       m[3][1],
                       m[3][2],
                       m[3][3]);
}

PyObject *unfold(PyObject *, PyObject *args)
{
  PyObject *vs, *fs, *ks, *root, *tol = nullptr;
  if (!PyArg_ParseTuple(args, "OOOO|O:unfold", &vs, &fs, &ks, &root, &tol)) {
    return nullptr;
  }
  try {
    const auto vertices = sequence(vs, 4096), faces = sequence(fs, 4096),
               kept = sequence(ks, 16384);
    std::vector<paper::Point> points;
    std::vector<std::vector<int>> rings;
    std::vector<paper::Edge> edges;
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(vertices.get()); i++) {
      const auto p = sequence(item(vertices, i), 3);
      if (PySequence_Fast_GET_SIZE(p.get()) != 3) {
        throw paper::InputError("PAPER_POINT_SIZE");
      }
      points.push_back({number(item(p, 0)), number(item(p, 1)), number(item(p, 2))});
    }
    size_t corners = 0;
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(faces.get()); i++) {
      const auto ring = sequence(item(faces, i), 64);
      corners += PySequence_Fast_GET_SIZE(ring.get());
      if (corners > 16384) {
        throw paper::InputError("PAPER_CORNER_BUDGET");
      }
      rings.emplace_back();
      for (Py_ssize_t j = 0; j < PySequence_Fast_GET_SIZE(ring.get()); j++) {
        rings.back().push_back(integer(item(ring, j)));
      }
    }
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(kept.get()); i++) {
      const auto edge = sequence(item(kept, i), 2);
      if (PySequence_Fast_GET_SIZE(edge.get()) != 2) {
        throw paper::InputError("PAPER_EDGE_SIZE");
      }
      edges.push_back({integer(item(edge, 0)), integer(item(edge, 1))});
    }
    const int root_index = integer(root);
    const double tolerance = tol ? number(tol) : 1e-4;
    paper::UnfoldResult result;
    PyThreadState *state = PyEval_SaveThread();
    try {
      result = paper::unfold(points, rings, edges, root_index, tolerance);
    }
    catch (...) {
      PyEval_RestoreThread(state);
      throw;
    }
    PyEval_RestoreThread(state);
    Owned placements(PyList_New(0)), closures(PyList_New(0));
    if (!placements || !closures) {
      return nullptr;
    }
    for (const auto &p : result.faces) {
      Owned xy(PyList_New(0)), to_flat(matrix(p.to_flat)), to_source(matrix(p.to_source));
      if (!xy || !to_flat || !to_source) {
        return nullptr;
      }
      for (const auto &v : p.flat_mm) {
        append(xy, Py_BuildValue("(dd)", v[0], v[1]));
      }
      append(placements,
             Py_BuildValue("{s:i,s:i,s:(ii),s:O,s:O,s:O}",
                           "component",
                           p.component,
                           "parent",
                           p.parent,
                           "parent_edge",
                           p.parent_edge[0],
                           p.parent_edge[1],
                           "flat_mm",
                           xy.get(),
                           "to_flat",
                           to_flat.get(),
                           "to_source",
                           to_source.get()));
    }
    for (const auto &c : result.closure_errors) {
      append(closures,
             Py_BuildValue("{s:(ii),s:(ii),s:d}",
                           "edge",
                           c.edge[0],
                           c.edge[1],
                           "faces",
                           c.faces[0],
                           c.faces[1],
                           "residual_mm",
                           c.residual_mm));
    }
    return Py_BuildValue("{s:O,s:O,s:i,s:d,s:d,s:d,s:O}",
                         "faces",
                         placements.get(),
                         "closure_errors",
                         closures.get(),
                         "components",
                         result.components,
                         "max_edge_error_mm",
                         result.max_edge_error_mm,
                         "max_closure_error_mm",
                         result.max_closure_error_mm,
                         "max_roundtrip_error_mm",
                         result.max_roundtrip_error_mm,
                         "isometric",
                         result.isometric ? Py_True : Py_False);
  }
  catch (const paper::InputError &error) {
    if (!PyErr_Occurred()) {
      Owned exception(PyObject_CallFunction(PyExc_ValueError, "s", error.what()));
      Owned edge(Py_BuildValue("(ii)", error.edge[0], error.edge[1]));
      Owned face(PyLong_FromLong(error.face));
      if (exception && edge && face &&
          PyObject_SetAttrString(exception.get(), "edge", edge.get()) == 0 &&
          PyObject_SetAttrString(exception.get(), "face", face.get()) == 0)
      {
        PyErr_SetObject(PyExc_ValueError, exception.get());
      }
    }
    return nullptr;
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_RuntimeError, error.what());
    }
    return nullptr;
  }
}

paper::Point2 point2(PyObject *value)
{
  const auto p = sequence(value, 2);
  if (PySequence_Fast_GET_SIZE(p.get()) != 2) {
    throw paper::InputError("PAPER_POINT_SIZE");
  }
  return {number(item(p, 0)), number(item(p, 1))};
}

PyObject *tab(PyObject *, PyObject *args)
{
  PyObject *a, *b, *width;
  if (!PyArg_ParseTuple(args, "OOO:tab", &a, &b, &width)) {
    return nullptr;
  }
  try {
    Owned result(PyList_New(0));
    if (!result) {
      return nullptr;
    }
    for (const auto &p : paper::make_tab(point2(a), point2(b), number(width))) {
      append(result, Py_BuildValue("(dd)", p[0], p[1]));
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

PyObject *check_layout(PyObject *, PyObject *args)
{
  PyObject *ps, *pgs, *gap;
  if (!PyArg_ParseTuple(args, "OOO:check_layout", &ps, &pgs, &gap)) {
    return nullptr;
  }
  try {
    std::vector<paper::Patch> patches;
    std::vector<paper::Page> pages;
    const auto patch_rows = sequence(ps, 8192), page_rows = sequence(pgs, 64);
    size_t corners = 0;
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(patch_rows.get()); i++) {
      const auto row = sequence(item(patch_rows, i), 3);
      if (PySequence_Fast_GET_SIZE(row.get()) != 3) {
        throw paper::InputError("PAPER_PATCH_SIZE");
      }
      paper::Patch p;
      p.piece = integer(item(row, 0));
      p.page = integer(item(row, 1));
      const auto vertices = sequence(item(row, 2), 64);
      corners += PySequence_Fast_GET_SIZE(vertices.get());
      if (corners > 65536) {
        throw paper::InputError("PAPER_CORNER_BUDGET");
      }
      for (Py_ssize_t j = 0; j < PySequence_Fast_GET_SIZE(vertices.get()); j++) {
        p.vertices.push_back(point2(item(vertices, j)));
      }
      patches.push_back(std::move(p));
    }
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(page_rows.get()); i++) {
      const auto row = sequence(item(page_rows, i), 3);
      if (PySequence_Fast_GET_SIZE(row.get()) != 3) {
        throw paper::InputError("PAPER_PAGE_SIZE");
      }
      pages.push_back({number(item(row, 0)), number(item(row, 1)), number(item(row, 2))});
    }
    const double gap_mm = number(gap);
    std::vector<paper::LayoutIssue> issues;
    PyThreadState *state = PyEval_SaveThread();
    try {
      issues = paper::check_layout(patches, pages, gap_mm);
    }
    catch (...) {
      PyEval_RestoreThread(state);
      throw;
    }
    PyEval_RestoreThread(state);
    Owned result(PyList_New(0));
    if (!result) {
      return nullptr;
    }
    for (const auto &issue : issues) {
      append(result,
             Py_BuildValue("{s:s,s:i,s:i,s:d,s:d}",
                           "code",
                           issue.code.c_str(),
                           "first",
                           issue.first,
                           "second",
                           issue.second,
                           "area_mm2",
                           issue.area_mm2,
                           "distance_mm",
                           issue.distance_mm));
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

std::vector<paper::Point2> points2(PyObject *value)
{
  const auto rows = sequence(value, 64);
  std::vector<paper::Point2> result;
  for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(rows.get()); i++) {
    result.push_back(point2(item(rows, i)));
  }
  return result;
}

PyObject *texture_coverage(PyObject *, PyObject *args)
{
  PyObject *poly, *widths;
  if (!PyArg_ParseTuple(args, "OO:texture_coverage", &poly, &widths)) {
    return nullptr;
  }
  try {
    const auto rows = sequence(widths, 64);
    std::vector<double> distances;
    for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(rows.get()); i++) {
      distances.push_back(number(item(rows, i)));
    }
    const auto coverage = paper::texture_coverage(points2(poly), distances);
    Owned result(PyList_New(0));
    if (!result) {
      return nullptr;
    }
    for (const auto &p : coverage) {
      append(result, Py_BuildValue("(dd)", p[0], p[1]));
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

PyObject *texture_uv(PyObject *, PyObject *args)
{
  PyObject *poly, *uv, *point;
  int clamp = 0;
  if (!PyArg_ParseTuple(args, "OOO|p:texture_uv", &poly, &uv, &point, &clamp)) {
    return nullptr;
  }
  try {
    const auto p = paper::texture_uv(points2(poly), points2(uv), point2(point), clamp);
    return Py_BuildValue("(dd)", p[0], p[1]);
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyObject *raster_texture(PyObject *, PyObject *args)
{
  PyObject *poly, *uv, *cover, *pixels, *iw, *ih, *ppm;
  if (!PyArg_ParseTuple(
          args, "OOOOOOO:raster_texture", &poly, &uv, &cover, &pixels, &iw, &ih, &ppm))
  {
    return nullptr;
  }
  try {
    const auto polygon = points2(poly), mapping = points2(uv), coverage = points2(cover);
    const int width = integer(iw), height = integer(ih);
    const double resolution = number(ppm);
    if (!PyBytes_Check(pixels) || width < 1 || height < 1 || int64_t(width) * height > 16777216 ||
        PyBytes_GET_SIZE(pixels) != int64_t(width) * height * 4)
    {
      throw paper::InputError("PAPER_TEXTURE_IMAGE_BUFFER");
    }
    const auto *image = reinterpret_cast<const uint8_t *>(PyBytes_AS_STRING(pixels));
    paper::TextureRaster result;
    PyThreadState *state = PyEval_SaveThread();
    try {
      result = paper::raster_texture(polygon, mapping, coverage, image, width, height, resolution);
    }
    catch (...) {
      PyEval_RestoreThread(state);
      throw;
    }
    PyEval_RestoreThread(state);
    Owned buffer(PyBytes_FromStringAndSize(reinterpret_cast<const char *>(result.rgba.data()),
                                           result.rgba.size()));
    if (!buffer) {
      return nullptr;
    }
    return Py_BuildValue("{s:i,s:i,s:(dddd),s:O}",
                         "width",
                         result.width,
                         "height",
                         result.height,
                         "bounds_mm",
                         result.bounds[0],
                         result.bounds[1],
                         result.bounds[2],
                         result.bounds[3],
                         "rgba",
                         buffer.get());
  }
  catch (const std::exception &error) {
    if (!PyErr_Occurred()) {
      PyErr_SetString(PyExc_ValueError, error.what());
    }
    return nullptr;
  }
}

PyMethodDef methods[] = {
    {"texture_coverage", texture_coverage, METH_VARARGS, "Convex print-only edge offsets in mm."},
    {"texture_uv",
     texture_uv,
     METH_VARARGS,
     "Corner-fan face UV, optionally clamped to the face edge."},
    {"raster_texture",
     raster_texture,
     METH_VARARGS,
     "Raster face texture and bleed into top-down RGBA8."},
    {"tab", tab, METH_VARARGS, "Outward convex paper tab in mm; no width adjustment."},
    {"check_layout",
     check_layout,
     METH_VARARGS,
     "Check page bounds, convex patch overlaps and piece clearance."},
    {"unfold",
     unfold,
     METH_VARARGS,
     "Pure millimetre R3-1 unfolding; no page or packaging semantics."},
    {nullptr, nullptr, 0, nullptr},
};
PyModuleDef module = {PyModuleDef_HEAD_INIT,
                      "_bpy_papermodel",
                      nullptr,
                      -1,
                      methods,
                      nullptr,
                      nullptr,
                      nullptr,
                      nullptr};
}  // namespace

namespace blender {
PyObject *BPyInit_papermodel()
{
  return PyModule_Create(&module);
}
}  // namespace blender
