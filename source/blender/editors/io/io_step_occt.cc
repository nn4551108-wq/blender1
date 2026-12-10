/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editor/io
 *
 * STEP/IGES through OpenCASCADE. Faces become trimmed NURBS via the same
 * ON_Brep path as 3DM import. Files store meters (unit label and numbers).
 * Blender units are those meters divided by Scene.unit.scale_length.
 */

#ifndef NOMINMAX
#  define NOMINMAX
#endif
#ifdef WIN32
#  ifndef WNT
#    define WNT
#  endif
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_path_utils.hh"
#include "BLI_string.hh"
#include "BLI_utildefines.hh"

#include "BKE_appdir.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_main.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph_build.hh"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "opennurbs.h"

#include "io_rhino_import.h"
#include "io_step_occt.h"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <Bnd_Box.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <DESTEP_Parameters.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2dConvert_ApproxCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <GeomConvert_ApproxSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Line.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Vec.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <IGESData_IGESModel.hxx>
#include <Interface_Static.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_Array2.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <StepData_StepModel.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Wire.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Solid.hxx>
#include <UnitsMethods.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>


namespace blender {
namespace {

/* BKE_bspline_basis_eval indexes stacks of length NURBS_MAX_ORDER by the degree.
 * Degree 9 is order 10 and is the last value that stays inside those arrays. */
constexpr int kBlenderMaxDegree = 9;

/* Millimeters in one meter. SetSystemLengthUnit / SetCasCadeLengthUnit take
 * millimeters per cascade unit; UnitsMethods_LengthUnit_Meter is 1000. */
constexpr double MM_PER_METER = 1000.0;

/* Import: blender = cascade_coord * (cascade_mm / 1000) / scale_length.
 * When cascade_mm is scale_length * 1000, OCCT already emitted Blender units
 * and this factor is 1. It is not applied on top of that conversion. */
double import_to_blender = 1.0;
/* Export builds meters. STEP then writes them unchanged. The IGES writer
 * keeps its cascade unit at 1 mm and divides by 1000 when the file unit is
 * metres, so IGES control points are scaled by an extra 1000 first. */
double export_coord_scale = 1.0;

struct ResetDouble {
  double &slot;
  explicit ResetDouble(double &slot) : slot(slot) {}
  ~ResetDouble()
  {
    slot = 1.0;
  }
};

double scene_scale_length(const Scene *scene)
{
  const double scale = (scene != nullptr) ? double(scene->unit.scale_length) : 1.0;
  return (scale > 0.0) ? scale : 1.0;
}

void set_import_to_blender(const double cascade_mm, const double scale_length)
{
  const double mm = (cascade_mm > 0.0) ? cascade_mm : 1.0;
  const double scale = (scale_length > 0.0) ? scale_length : 1.0;
  import_to_blender = (mm / MM_PER_METER) / scale;
}

struct KnotSpan {
  std::vector<double> value;
  std::vector<int> mult;
};

void set_env(const char *key, const char *value)
{
#ifdef _WIN32
  _putenv_s(key, value);
#else
  setenv(key, value, 1);
#endif
}

void set_env_child(const char *key, const char *root, const char *child)
{
  char path[FILE_MAX];
  BLI_path_join(path, root, child);
  set_env(key, path);
}

bool resource_root(char *r_path, const size_t maxlen)
{
  char exe[FILE_MAX];
  BLI_strncpy(exe, BKE_appdir_program_path(), sizeof(exe));
  BLI_path_parent_dir(exe);
  BLI_path_join({r_path, int64_t(maxlen)}, exe, "blender.shared", "occt");
  char probe[FILE_MAX];
  BLI_path_join(probe, r_path, "XSTEPResource");
  if (BLI_exists(probe)) {
    return true;
  }
#ifdef OCCT_RESOURCE_PATH
  BLI_strncpy(r_path, OCCT_RESOURCE_PATH, maxlen);
  BLI_path_join(probe, r_path, "XSTEPResource");
  return BLI_exists(probe);
#else
  return false;
#endif
}

void prepare_resources()
{
  char root[FILE_MAX];
  if (!resource_root(root, sizeof(root))) {
    return;
  }
  set_env_child("CSF_XSMessage", root, "XSMessage");
  set_env_child("CSF_SHMessage", root, "SHMessage");
  set_env_child("CSF_STEPDefaults", root, "XSTEPResource");
  set_env_child("CSF_IGESDefaults", root, "XSTEPResource");
  set_env_child("CSF_StandardDefaults", root, "StdResource");
  set_env_child("CSF_PluginDefaults", root, "StdResource");
}

bool is_iges_path(const char *path)
{
  return BLI_path_extension_check(path, ".igs") || BLI_path_extension_check(path, ".iges");
}

bool is_step_path(const char *path)
{
  return BLI_path_extension_check(path, ".stp") || BLI_path_extension_check(path, ".step");
}

void file_stem(const char *filepath, char *r_stem, const size_t maxlen)
{
  BLI_path_split_file_part(filepath, {r_stem, int64_t(maxlen)});
  char *ext = const_cast<char *>(BLI_path_extension(r_stem));
  if (ext != nullptr) {
    *ext = '\0';
  }
  if (r_stem[0] == '\0') {
    BLI_strncpy(r_stem, "CAD", maxlen);
  }
}

template<typename SetKnot>
bool on_knots_from_sequence(const NCollection_Array1<double> &seq,
                            const int on_count,
                            const SetKnot &set_knot)
{
  const int occt_count = seq.Length();
  int first = seq.Lower();
  int last = seq.Upper();
  if (occt_count == on_count + 2) {
    first += 1;
    last -= 1;
  }
  else if (occt_count != on_count) {
    return false;
  }
  int knot_index = 0;
  for (int i = first; i <= last; i++, knot_index++) {
    if (!set_knot(knot_index, seq.Value(i))) {
      return false;
    }
  }
  return knot_index == on_count;
}

Handle(Geom_BSplineCurve) limit_curve_degree(Handle(Geom_BSplineCurve) bs)
{
  if (bs.IsNull() || bs->Degree() <= kBlenderMaxDegree) {
    return bs;
  }
  const int from = bs->Degree();
  const double f = bs->FirstParameter();
  const double l = bs->LastParameter();
  gp_Pnt a, b;
  try {
    a = bs->Value(f);
    b = bs->Value(l);
  }
  catch (...) {
    return nullptr;
  }
  const double tol = std::max(1.0e-6, a.Distance(b) * 1.0e-4);
  const int max_seg = std::min(64, std::max(8, bs->NbPoles()));
  try {
    GeomConvert_ApproxCurve approx(bs, tol, GeomAbs_C1, max_seg, kBlenderMaxDegree);
    if (!approx.IsDone() && !approx.HasResult()) {
      return nullptr;
    }
    Handle(Geom_BSplineCurve) out = approx.Curve();
    if (out.IsNull() || out->Degree() > kBlenderMaxDegree || out->NbPoles() < 2) {
      return nullptr;
    }
    if (out->IsPeriodic()) {
      out->SetNotPeriodic();
    }
    fprintf(stderr, "CURVE_DEGREE %d -> %d poles %d\n", from, out->Degree(), out->NbPoles());
    fflush(stderr);
    return out;
  }
  catch (...) {
    return nullptr;
  }
}

Handle(Geom2d_BSplineCurve) limit_curve2d_degree(Handle(Geom2d_BSplineCurve) bs)
{
  if (bs.IsNull() || bs->Degree() <= kBlenderMaxDegree) {
    return bs;
  }
  const double f = bs->FirstParameter();
  const double l = bs->LastParameter();
  gp_Pnt2d a, b;
  try {
    a = bs->Value(f);
    b = bs->Value(l);
  }
  catch (...) {
    return nullptr;
  }
  const double tol = std::max(1.0e-8, a.Distance(b) * 1.0e-4);
  const int max_seg = std::min(64, std::max(8, bs->NbPoles()));
  try {
    Geom2dConvert_ApproxCurve approx(bs, tol, GeomAbs_C1, max_seg, kBlenderMaxDegree);
    if (!approx.IsDone() && !approx.HasResult()) {
      return nullptr;
    }
    Handle(Geom2d_BSplineCurve) out = approx.Curve();
    if (out.IsNull() || out->Degree() > kBlenderMaxDegree || out->NbPoles() < 2) {
      return nullptr;
    }
    if (out->IsPeriodic()) {
      out->SetNotPeriodic();
    }
    return out;
  }
  catch (...) {
    return nullptr;
  }
}

Handle(Geom_BSplineCurve) rational_arc_from_curve(const Handle(Geom_Curve) & curve);
Handle(Geom2d_BSplineCurve) rational_arc_from_curve2d(const Handle(Geom2d_Curve) & curve);
Handle(Geom_BSplineSurface) rebuild_arc_surface(const Handle(Geom_BSplineSurface) & surface);

Handle(Geom_BSplineCurve) curve_to_bspline(const Handle(Geom_Curve) & curve, const bool reverse)
{
  if (curve.IsNull()) {
    return nullptr;
  }
  /* CurveToBSplineCurve and SetNotPeriodic throw Standard_Failure for some analytic curves. */
  try {
    Handle(Geom_Curve) working = curve;
    if (reverse) {
      working = new Geom_TrimmedCurve(curve, curve->FirstParameter(), curve->LastParameter(), true);
      working->Reverse();
    }
    Handle(Geom_BSplineCurve) arc = rational_arc_from_curve(working);
    if (!arc.IsNull()) {
      return arc;
    }
    Handle(Geom_BSplineCurve) bs = Handle(Geom_BSplineCurve)::DownCast(working);
    if (bs.IsNull()) {
      bs = GeomConvert::CurveToBSplineCurve(working);
    }
    else {
      bs = Handle(Geom_BSplineCurve)::DownCast(bs->Copy());
    }
    if (!bs.IsNull() && bs->IsPeriodic()) {
      bs->SetNotPeriodic();
    }
    return limit_curve_degree(bs);
  }
  catch (const Standard_Failure &) {
    return nullptr;
  }
  catch (...) {
    return nullptr;
  }
}

Handle(Geom2d_BSplineCurve) curve2d_to_bspline(const Handle(Geom2d_Curve) & curve, const bool reverse)
{
  if (curve.IsNull()) {
    return nullptr;
  }
  try {
    Handle(Geom2d_Curve) working = curve;
    if (reverse) {
      working = new Geom2d_TrimmedCurve(
          curve, curve->FirstParameter(), curve->LastParameter(), true);
      working->Reverse();
    }
    Handle(Geom2d_BSplineCurve) bs = Handle(Geom2d_BSplineCurve)::DownCast(working);
    if (bs.IsNull()) {
      bs = Geom2dConvert::CurveToBSplineCurve(working);
    }
    else {
      bs = Handle(Geom2d_BSplineCurve)::DownCast(bs->Copy());
    }
    if (!bs.IsNull() && bs->IsPeriodic()) {
      bs->SetNotPeriodic();
    }
    Handle(Geom2d_BSplineCurve) arc = rational_arc_from_curve2d(working);
    if (!arc.IsNull()) {
      return arc;
    }
    return limit_curve2d_degree(bs);
  }
  catch (const Standard_Failure &) {
    return nullptr;
  }
  catch (...) {
    return nullptr;
  }
}

ON_NurbsCurve *on_curve_from_bspline(const Handle(Geom_BSplineCurve) & bs)
{
  if (bs.IsNull() || bs->NbPoles() < 2) {
    return nullptr;
  }
  const int degree = bs->Degree();
  const int order = degree + 1;
  const int count = bs->NbPoles();
  if (order < 2 || count < order) {
    return nullptr;
  }
  const bool rational = bs->IsRational();
  ON_NurbsCurve *crv = ON_NurbsCurve::New(3, rational, order, count);
  if (crv == nullptr) {
    return nullptr;
  }
  for (int i = 1; i <= count; i++) {
    const gp_Pnt p = bs->Pole(i);
    const double w = rational ? bs->Weight(i) : 1.0;
    const double s = import_to_blender;
    crv->SetCV(i - 1, ON_4dPoint(p.X() * w * s, p.Y() * w * s, p.Z() * w * s, w));
  }
  const bool knots = on_knots_from_sequence(bs->KnotSequence(), crv->KnotCount(), [&](int index, double value) {
    return crv->SetKnot(index, value);
  });
  if (!knots) {
    delete crv;
    return nullptr;
  }
  return crv;
}

ON_NurbsCurve *on_curve_from_bspline2d(const Handle(Geom2d_BSplineCurve) & bs)
{
  if (bs.IsNull() || bs->NbPoles() < 2) {
    return nullptr;
  }
  const int degree = bs->Degree();
  const int order = degree + 1;
  const int count = bs->NbPoles();
  if (order < 2 || count < order) {
    return nullptr;
  }
  const bool rational = bs->IsRational();
  ON_NurbsCurve *crv = ON_NurbsCurve::New(2, rational, order, count);
  if (crv == nullptr) {
    return nullptr;
  }
  for (int i = 1; i <= count; i++) {
    const gp_Pnt2d p = bs->Pole(i);
    const double w = rational ? bs->Weight(i) : 1.0;
    crv->SetCV(i - 1, ON_4dPoint(p.X() * w, p.Y() * w, 0.0, w));
  }
  const bool knots = on_knots_from_sequence(bs->KnotSequence(), crv->KnotCount(), [&](int index, double value) {
    return crv->SetKnot(index, value);
  });
  if (!knots) {
    delete crv;
    return nullptr;
  }
  return crv;
}

ON_NurbsSurface *on_surface_from_bspline(const Handle(Geom_BSplineSurface) & bs)
{
  if (bs.IsNull() || bs->NbUPoles() < 2 || bs->NbVPoles() < 2) {
    return nullptr;
  }
  const int u_order = bs->UDegree() + 1;
  const int v_order = bs->VDegree() + 1;
  const int u_count = bs->NbUPoles();
  const int v_count = bs->NbVPoles();
  if (u_order < 2 || v_order < 2 || u_count < u_order || v_count < v_order) {
    return nullptr;
  }
  const bool rational = bs->IsURational() || bs->IsVRational();
  ON_NurbsSurface *surf = ON_NurbsSurface::New(3, rational, u_order, v_order, u_count, v_count);
  if (surf == nullptr) {
    return nullptr;
  }
  for (int j = 1; j <= v_count; j++) {
    for (int i = 1; i <= u_count; i++) {
      const gp_Pnt p = bs->Pole(i, j);
      const double w = rational ? bs->Weight(i, j) : 1.0;
      const double s = import_to_blender;
      surf->SetCV(i - 1, j - 1, ON_4dPoint(p.X() * w * s, p.Y() * w * s, p.Z() * w * s, w));
    }
  }
  const bool u_knots = on_knots_from_sequence(
      bs->UKnotSequence(), surf->KnotCount(0), [&](int index, double value) {
        return surf->SetKnot(0, index, value);
      });
  const bool v_knots = on_knots_from_sequence(
      bs->VKnotSequence(), surf->KnotCount(1), [&](int index, double value) {
        return surf->SetKnot(1, index, value);
      });
  if (!u_knots || !v_knots) {
    delete surf;
    return nullptr;
  }
  return surf;
}

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kHalfPi = 1.57079632679489661923;

struct FaceSkip {
  std::string type;
  std::string why;
  int count = 0;
};

std::vector<FaceSkip> g_face_skips;

void note_face_skip(const char *type, const std::string &why)
{
  const char *name = (type != nullptr && type[0] != '\0') ? type : "unknown";
  for (FaceSkip &row : g_face_skips) {
    if (row.type == name && row.why == why) {
      row.count++;
      return;
    }
  }
  FaceSkip row;
  row.type = name;
  row.why = why;
  row.count = 1;
  g_face_skips.push_back(row);
}

void report_face_skips()
{
  if (g_face_skips.empty()) {
    return;
  }
  fprintf(stderr, "NURBS 曲面未转换:\n");
  for (const FaceSkip &row : g_face_skips) {
    fprintf(stderr, "  %d x %s: %s\n", row.count, row.type.c_str(), row.why.c_str());
  }
  fflush(stderr);
  g_face_skips.clear();
}

const char *surface_type_name(const Handle(Geom_Surface) & surf)
{
  if (surf.IsNull()) {
    return "null";
  }
  const char *name = surf->DynamicType()->Name();
  return (name != nullptr && name[0] != '\0') ? name : "unknown";
}

std::string failure_message(const Standard_Failure &err)
{
  const char *msg = err.GetMessageString();
  if (msg != nullptr && msg[0] != '\0') {
    return std::string(msg);
  }
  return "Standard_Failure";
}

Handle(Geom_Surface) unwrap_basis(const Handle(Geom_Surface) & surf)
{
  Handle(Geom_Surface) basis = surf;
  for (int guard = 0; guard < 8 && !basis.IsNull(); guard++) {
    Handle(Geom_RectangularTrimmedSurface) rect =
        Handle(Geom_RectangularTrimmedSurface)::DownCast(basis);
    if (rect.IsNull() || rect->BasisSurface().IsNull()) {
      break;
    }
    basis = rect->BasisSurface();
  }
  return basis;
}

bool knot_sequence_ok(const int poles, const int degree, const int seq_len)
{
  if (poles < 2 || degree < 1 || seq_len < 2) {
    return false;
  }
  const int on_count = poles + degree - 1;
  return seq_len == on_count || seq_len == on_count + 2;
}

bool knots_compatible(const Handle(Geom_BSplineSurface) & bs)
{
  if (bs.IsNull() || bs->NbUPoles() < 2 || bs->NbVPoles() < 2) {
    return false;
  }
  return knot_sequence_ok(bs->NbUPoles(), bs->UDegree(), bs->UKnotSequence().Length()) &&
         knot_sequence_ok(bs->NbVPoles(), bs->VDegree(), bs->VKnotSequence().Length());
}

void make_nonperiodic(const Handle(Geom_BSplineSurface) & bs)
{
  if (bs.IsNull()) {
    return;
  }
  if (bs->IsUPeriodic()) {
    bs->SetUNotPeriodic();
  }
  if (bs->IsVPeriodic()) {
    bs->SetVNotPeriodic();
  }
}

bool face_domain(const TopoDS_Face &face,
                 const Handle(Geom_Surface) & basis,
                 double &u0,
                 double &u1,
                 double &v0,
                 double &v1)
{
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  if (!(std::isfinite(u0) && std::isfinite(u1) && std::isfinite(v0) && std::isfinite(v1) &&
        u1 > u0 && v1 > v0))
  {
    basis->Bounds(u0, u1, v0, v1);
  }
  if (!(std::isfinite(u0) && std::isfinite(u1) && std::isfinite(v0) && std::isfinite(v1))) {
    return false;
  }
  if (u1 - u0 > 1.0e6 || v1 - v0 > 1.0e6) {
    return false;
  }
  double bu0 = 0.0, bu1 = 0.0, bv0 = 0.0, bv1 = 0.0;
  basis->Bounds(bu0, bu1, bv0, bv1);
  auto fit = [](double &a, double &b, const double lo, const double hi, const bool periodic, const double period) {
    if (!(b > a)) {
      return false;
    }
    if (periodic && period > 0.0) {
      if (b - a > period) {
        b = a + period;
      }
      return b > a;
    }
    if (std::isfinite(lo) && a < lo) {
      a = lo;
    }
    if (std::isfinite(hi) && b > hi) {
      b = hi;
    }
    return b > a + 1.0e-15;
  };
  const bool uper = basis->IsUPeriodic();
  const bool vper = basis->IsVPeriodic();
  return fit(u0, u1, bu0, bu1, uper, uper ? basis->UPeriod() : 0.0) &&
         fit(v0, v1, bv0, bv1, vper, vper ? basis->VPeriod() : 0.0);
}

struct KnotVec {
  int degree = 1;
  std::vector<double> value;
  std::vector<int> mult;
};

struct CircleArc {
  KnotVec knots;
  std::vector<double> cx;
  std::vector<double> cy;
  std::vector<double> w;
};

int knot_sum(const KnotVec &knots)
{
  int sum = 0;
  for (const int mult : knots.mult) {
    sum += mult;
  }
  return sum;
}

CircleArc build_arc(const double a0, const double a1)
{
  CircleArc arc;
  const double span = a1 - a0;
  if (!(span > 1.0e-12)) {
    return arc;
  }
  int spans = int(std::ceil(span / kHalfPi - 1.0e-9));
  if (spans < 1) {
    spans = 1;
  }
  while (span / double(spans) > kHalfPi + 1.0e-8 && spans < 16) {
    spans++;
  }
  arc.knots.degree = 2;
  arc.knots.value.push_back(a0);
  arc.knots.mult.push_back(3);
  const double c0 = std::cos(a0);
  const double s0 = std::sin(a0);
  arc.cx.push_back(c0);
  arc.cy.push_back(s0);
  arc.w.push_back(1.0);
  for (int span_i = 0; span_i < spans; span_i++) {
    const double t0 = a0 + span * (double(span_i) / double(spans));
    const double t1 = a0 + span * (double(span_i + 1) / double(spans));
    const double delta = t1 - t0;
    const double tangent = std::tan(delta * 0.5);
    const double ct = std::cos(t0);
    const double st = std::sin(t0);
    arc.cx.push_back(ct - st * tangent);
    arc.cy.push_back(st + ct * tangent);
    arc.w.push_back(std::cos(delta * 0.5));
    arc.cx.push_back(std::cos(t1));
    arc.cy.push_back(std::sin(t1));
    arc.w.push_back(1.0);
    arc.knots.value.push_back(t1);
    arc.knots.mult.push_back(2);
  }
  if (!arc.knots.mult.empty()) {
    arc.knots.mult.back() = 3;
  }
  return arc;
}

KnotVec linear_knots(const double a0, const double a1)
{
  KnotVec knots;
  knots.degree = 1;
  knots.value.push_back(a0);
  knots.value.push_back(a1);
  knots.mult.push_back(2);
  knots.mult.push_back(2);
  return knots;
}

Handle(Geom_BSplineSurface) bspline_from_grid(const int nu,
                                              const int nv,
                                              const int udeg,
                                              const int vdeg,
                                              const std::vector<gp_Pnt> &poles,
                                              const std::vector<double> &weights,
                                              const KnotVec &uk,
                                              const KnotVec &vk)
{
  if (nu < 2 || nv < 2 || int(poles.size()) != nu * nv || uk.degree != udeg || vk.degree != vdeg) {
    return nullptr;
  }
  if (knot_sum(uk) - udeg - 1 != nu || knot_sum(vk) - vdeg - 1 != nv) {
    return nullptr;
  }
  if (udeg > Geom_BSplineSurface::MaxDegree() || vdeg > Geom_BSplineSurface::MaxDegree()) {
    return nullptr;
  }
  NCollection_Array2<gp_Pnt> pole_arr(1, nu, 1, nv);
  NCollection_Array2<double> weight_arr(1, nu, 1, nv);
  bool rational = false;
  for (int j = 0; j < nv; j++) {
    for (int i = 0; i < nu; i++) {
      const int index = j * nu + i;
      double weight = (index < int(weights.size())) ? weights[size_t(index)] : 1.0;
      if (!(weight > 1.0e-12) || !std::isfinite(weight)) {
        weight = 1.0;
      }
      if (std::abs(weight - 1.0) > 1.0e-8) {
        rational = true;
      }
      pole_arr.SetValue(i + 1, j + 1, poles[size_t(index)]);
      weight_arr.SetValue(i + 1, j + 1, weight);
    }
  }
  NCollection_Array1<double> uknots(1, int(uk.value.size()));
  NCollection_Array1<double> vknots(1, int(vk.value.size()));
  NCollection_Array1<int> umult(1, int(uk.mult.size()));
  NCollection_Array1<int> vmult(1, int(vk.mult.size()));
  for (int i = 0; i < int(uk.value.size()); i++) {
    uknots.SetValue(i + 1, uk.value[size_t(i)]);
    umult.SetValue(i + 1, uk.mult[size_t(i)]);
  }
  for (int i = 0; i < int(vk.value.size()); i++) {
    vknots.SetValue(i + 1, vk.value[size_t(i)]);
    vmult.SetValue(i + 1, vk.mult[size_t(i)]);
  }
  if (rational) {
    return new Geom_BSplineSurface(
        pole_arr, weight_arr, uknots, vknots, umult, vmult, udeg, vdeg, false, false);
  }
  return new Geom_BSplineSurface(pole_arr, uknots, vknots, umult, vmult, udeg, vdeg, false, false);
}

bool surface_matches(const Handle(Geom_Surface) & reference,
                     const Handle(Geom_BSplineSurface) & bs,
                     const double u0,
                     const double u1,
                     const double v0,
                     const double v1,
                     const double rel_tol)
{
  if (reference.IsNull() || !knots_compatible(bs)) {
    return false;
  }
  gp_Pnt corner_a, corner_b;
  try {
    corner_a = reference->Value(u0, v0);
    corner_b = reference->Value(u1, v1);
  }
  catch (...) {
    return false;
  }
  const double diag = std::max(1.0e-6, corner_a.Distance(corner_b));
  const double tol = std::max(1.0e-7, diag * rel_tol);
  double max_err = 0.0;
  for (int iv = 0; iv <= 4; iv++) {
    for (int iu = 0; iu <= 4; iu++) {
      const double u = u0 + (u1 - u0) * (double(iu) / 4.0);
      const double v = v0 + (v1 - v0) * (double(iv) / 4.0);
      try {
        const gp_Pnt a = reference->Value(u, v);
        const gp_Pnt b = bs->Value(u, v);
        max_err = std::max(max_err, a.Distance(b));
      }
      catch (...) {
        return false;
      }
    }
  }
  return max_err <= tol;
}

gp_Pnt circle_point(const gp_Pnt &origin,
                    const gp_Dir &xaxis,
                    const gp_Dir &yaxis,
                    const double radius,
                    const double cx,
                    const double cy)
{
  return gp_Pnt(origin.X() + radius * (cx * xaxis.X() + cy * yaxis.X()),
                origin.Y() + radius * (cx * xaxis.Y() + cy * yaxis.Y()),
                origin.Z() + radius * (cx * xaxis.Z() + cy * yaxis.Z()));
}

Handle(Geom_BSplineSurface) build_plane(const Handle(Geom_Plane) & plane,
                                        const double u0,
                                        const double u1,
                                        const double v0,
                                        const double v1)
{
  /* Row-major j * nu + i, nu = 2: (u0,v0), (u1,v0), (u0,v1), (u1,v1). */
  const std::vector<gp_Pnt> poles = {
      plane->Value(u0, v0), plane->Value(u1, v0), plane->Value(u0, v1), plane->Value(u1, v1)};
  return bspline_from_grid(
      2, 2, 1, 1, poles, {}, linear_knots(u0, u1), linear_knots(v0, v1));
}

Handle(Geom_BSplineSurface) build_ruled_circle(const gp_Pnt &origin,
                                               const gp_Dir &xaxis,
                                               const gp_Dir &yaxis,
                                               const gp_Dir &zaxis,
                                               const CircleArc &arc,
                                               const double u_unused0,
                                               const double v0,
                                               const double v1,
                                               const double radius0,
                                               const double radius1,
                                               const double axis0,
                                               const double axis1)
{
  (void)u_unused0;
  const int nu = int(arc.cx.size());
  if (nu < 3) {
    return nullptr;
  }
  std::vector<gp_Pnt> poles;
  std::vector<double> weights;
  poles.reserve(size_t(nu) * 2);
  weights.reserve(size_t(nu) * 2);
  const double radius[2] = {radius0, radius1};
  const double along[2] = {axis0, axis1};
  const double vv[2] = {v0, v1};
  (void)vv;
  for (int row = 0; row < 2; row++) {
    const gp_Pnt center(origin.X() + along[row] * zaxis.X(),
                        origin.Y() + along[row] * zaxis.Y(),
                        origin.Z() + along[row] * zaxis.Z());
    for (int i = 0; i < nu; i++) {
      poles.push_back(circle_point(center, xaxis, yaxis, radius[row], arc.cx[size_t(i)], arc.cy[size_t(i)]));
      weights.push_back(arc.w[size_t(i)]);
    }
  }
  return bspline_from_grid(nu, 2, arc.knots.degree, 1, poles, weights, arc.knots, linear_knots(v0, v1));
}

Handle(Geom_BSplineSurface) build_tensor_arc(const gp_Pnt &origin,
                                             const gp_Dir &xaxis,
                                             const gp_Dir &yaxis,
                                             const gp_Dir &zaxis,
                                             const CircleArc &u_arc,
                                             const CircleArc &v_arc,
                                             const double major_radius,
                                             const double minor_radius,
                                             const bool torus)
{
  const int nu = int(u_arc.cx.size());
  const int nv = int(v_arc.cx.size());
  if (nu < 3 || nv < 3) {
    return nullptr;
  }
  std::vector<gp_Pnt> poles;
  std::vector<double> weights;
  poles.reserve(size_t(nu) * size_t(nv));
  weights.reserve(size_t(nu) * size_t(nv));
  for (int j = 0; j < nv; j++) {
    const double vx = v_arc.cx[size_t(j)];
    const double vy = v_arc.cy[size_t(j)];
    const double radial = torus ? (major_radius + minor_radius * vx) : (minor_radius * vx);
    const double height = minor_radius * vy;
    const gp_Pnt center(origin.X() + height * zaxis.X(),
                        origin.Y() + height * zaxis.Y(),
                        origin.Z() + height * zaxis.Z());
    for (int i = 0; i < nu; i++) {
      poles.push_back(
          circle_point(center, xaxis, yaxis, radial, u_arc.cx[size_t(i)], u_arc.cy[size_t(i)]));
      weights.push_back(u_arc.w[size_t(i)] * v_arc.w[size_t(j)]);
    }
  }
  return bspline_from_grid(
      nu, nv, u_arc.knots.degree, v_arc.knots.degree, poles, weights, u_arc.knots, v_arc.knots);
}

int g_arc_curves = 0;
int g_arc_short = 0;
int g_arc_surfs = 0;
bool g_face_reparam = false;

struct ArcFrame {
  bool ok = false;
  gp_Pnt origin;
  gp_Dir xaxis;
  gp_Dir yaxis;
  double radius = 0.0;
  double a0 = 0.0;
  double a1 = 0.0;
  double err = 0.0;
};

ArcFrame fit_arc_frame(const std::vector<gp_Pnt> &points, const double abs_tol, const double rel_tol)
{
  ArcFrame arc;
  std::vector<gp_Pnt> pts = points;
  if (pts.size() < 5) {
    return arc;
  }
  const double scale = std::max(1.0e-9, pts.front().Distance(pts[pts.size() / 2]));
  const bool closed = pts.front().Distance(pts.back()) <= std::max(1.0e-6, 1.0e-4 * scale);
  if (closed) {
    pts.pop_back();
  }
  if (pts.size() < 5) {
    return arc;
  }
  const gp_Pnt &a = pts.front();
  const gp_Pnt &b = pts[pts.size() / 2];
  const gp_Pnt &c = pts.back();
  const gp_Vec va(a, b);
  const gp_Vec vb(a, c);
  const gp_Vec vc = va.Crossed(vb);
  const double c2 = vc.SquareMagnitude();
  if (c2 < 1.0e-20) {
    return arc;
  }
  const double a2 = va.SquareMagnitude();
  const double b2 = vb.SquareMagnitude();
  const gp_Vec cross = (vb * a2 - va * b2).Crossed(vc);
  const gp_Pnt center(a.X() + cross.X() / (2.0 * c2),
                      a.Y() + cross.Y() / (2.0 * c2),
                      a.Z() + cross.Z() / (2.0 * c2));
  const double radius = center.Distance(a);
  if (!(radius > 1.0e-8)) {
    return arc;
  }
  double err = 0.0;
  for (const gp_Pnt &p : pts) {
    err = std::max(err, std::abs(center.Distance(p) - radius));
  }
  if (err > std::max(abs_tol, rel_tol * radius)) {
    return arc;
  }
  const gp_Dir zdir(vc);
  const gp_Dir xdir(gp_Vec(center, a));
  gp_Dir ydir(gp_Vec(zdir).Crossed(gp_Vec(xdir)));
  auto angles_of = [&](const gp_Dir &yd) {
    std::vector<double> angs;
    angs.reserve(pts.size());
    double prev = 0.0;
    for (size_t i = 0; i < pts.size(); i++) {
      const gp_Vec d(center, pts[i]);
      double t = std::atan2(d.Dot(gp_Vec(yd)), d.Dot(gp_Vec(xdir)));
      if (i > 0) {
        while (t - prev > kHalfPi * 2.0) {
          t -= kTwoPi;
        }
        while (prev - t > kHalfPi * 2.0) {
          t += kTwoPi;
        }
      }
      prev = t;
      angs.push_back(t);
    }
    return angs;
  };
  std::vector<double> angs = angles_of(ydir);
  int back = 0;
  for (size_t i = 1; i < angs.size(); i++) {
    if (angs[i] + 1.0e-3 < angs[i - 1]) {
      back++;
    }
  }
  if (back > 0) {
    ydir = gp_Dir(-ydir.X(), -ydir.Y(), -ydir.Z());
    angs = angles_of(ydir);
    back = 0;
    for (size_t i = 1; i < angs.size(); i++) {
      if (angs[i] + 1.0e-3 < angs[i - 1]) {
        back++;
      }
    }
  }
  if (back > 1) {
    return arc;
  }
  double span = angs.back() - angs.front();
  if (closed && span > kHalfPi) {
    span = kTwoPi;
    angs.back() = angs.front() + kTwoPi;
  }
  if (!(span > 0.08 && span < kTwoPi + 0.05)) {
    return arc;
  }
  arc.ok = true;
  arc.origin = center;
  arc.xaxis = xdir;
  arc.yaxis = ydir;
  arc.radius = radius;
  arc.a0 = angs.front();
  arc.a1 = angs.front() + span;
  arc.err = err;
  return arc;
}

Handle(Geom_BSplineCurve) bspline_from_arc_frame(const ArcFrame &arc)
{
  if (!arc.ok || !(arc.a1 > arc.a0)) {
    return nullptr;
  }
  const CircleArc built = build_arc(arc.a0, arc.a1);
  const int count = int(built.cx.size());
  const int knot_count = int(built.knots.value.size());
  if (count < 3 || knot_count < 2 || built.knots.degree != 2) {
    return nullptr;
  }
  NCollection_Array1<gp_Pnt> poles(1, count);
  NCollection_Array1<double> weights(1, count);
  for (int i = 0; i < count; i++) {
    poles.SetValue(i + 1,
                   circle_point(arc.origin, arc.xaxis, arc.yaxis, arc.radius, built.cx[size_t(i)], built.cy[size_t(i)]));
    weights.SetValue(i + 1, built.w[size_t(i)]);
  }
  NCollection_Array1<double> knots(1, knot_count);
  NCollection_Array1<int> mults(1, knot_count);
  for (int i = 0; i < knot_count; i++) {
    knots.SetValue(i + 1, built.knots.value[size_t(i)]);
    mults.SetValue(i + 1, built.knots.mult[size_t(i)]);
  }
  try {
    return new Geom_BSplineCurve(poles, weights, knots, mults, 2, false);
  }
  catch (...) {
    return nullptr;
  }
}

std::vector<gp_Pnt> sample_curve_pts(const Handle(Geom_Curve) &curve, const int n)
{
  std::vector<gp_Pnt> pts;
  if (curve.IsNull() || n < 2) {
    return pts;
  }
  const double f = curve->FirstParameter();
  const double l = curve->LastParameter();
  if (!(l > f)) {
    return pts;
  }
  pts.reserve(size_t(n));
  for (int i = 0; i < n; i++) {
    pts.push_back(curve->Value(f + (l - f) * (double(i) / double(n - 1))));
  }
  return pts;
}

Handle(Geom_BSplineCurve) rational_arc_from_curve(const Handle(Geom_Curve) & curve)
{
  if (curve.IsNull() || !Handle(Geom_Line)::DownCast(curve).IsNull()) {
    return nullptr;
  }
  if (Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve);
      !trimmed.IsNull() && !Handle(Geom_Line)::DownCast(trimmed->BasisCurve()).IsNull())
  {
    return nullptr;
  }
  int src_poles = 0;
  int src_rat = 1;
  Handle(Geom_BSplineCurve) existing = Handle(Geom_BSplineCurve)::DownCast(curve);
  if (existing.IsNull()) {
    if (Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve)) {
      existing = Handle(Geom_BSplineCurve)::DownCast(trimmed->BasisCurve());
    }
  }
  if (!existing.IsNull()) {
    src_poles = existing->NbPoles();
    src_rat = existing->IsRational() ? 1 : 0;
    if (existing->IsRational() && existing->Degree() <= 2) {
      return nullptr;
    }
  }
  const ArcFrame arc = fit_arc_frame(sample_curve_pts(curve, 16), 2.0e-5, 0.002);
  Handle(Geom_BSplineCurve) built = bspline_from_arc_frame(arc);
  if (built.IsNull()) {
    return nullptr;
  }
  g_arc_curves++;
  if (src_rat == 0 && src_poles > 0 && src_poles < 8) {
    g_arc_short++;
  }
  return built;
}

Handle(Geom2d_BSplineCurve) rational_arc_from_curve2d(const Handle(Geom2d_Curve) & curve)
{
  if (curve.IsNull() || !Handle(Geom2d_Line)::DownCast(curve).IsNull()) {
    return nullptr;
  }
  if (Handle(Geom2d_TrimmedCurve) trimmed = Handle(Geom2d_TrimmedCurve)::DownCast(curve);
      !trimmed.IsNull() && !Handle(Geom2d_Line)::DownCast(trimmed->BasisCurve()).IsNull())
  {
    return nullptr;
  }
  Handle(Geom2d_BSplineCurve) existing = Handle(Geom2d_BSplineCurve)::DownCast(curve);
  if (!existing.IsNull() && existing->IsRational() && existing->Degree() <= 2) {
    return nullptr;
  }
  const double f = curve->FirstParameter();
  const double l = curve->LastParameter();
  if (!(l > f)) {
    return nullptr;
  }
  std::vector<gp_Pnt> pts;
  pts.reserve(16);
  for (int i = 0; i < 16; i++) {
    const gp_Pnt2d p = curve->Value(f + (l - f) * (double(i) / 15.0));
    pts.push_back(gp_Pnt(p.X(), p.Y(), 0.0));
  }
  const ArcFrame arc = fit_arc_frame(pts, 1.0e-4, 0.002);
  if (!arc.ok) {
    return nullptr;
  }
  const CircleArc built = build_arc(arc.a0, arc.a1);
  const int count = int(built.cx.size());
  const int knot_count = int(built.knots.value.size());
  if (count < 3 || knot_count < 2) {
    return nullptr;
  }
  NCollection_Array1<gp_Pnt2d> poles(1, count);
  NCollection_Array1<double> weights(1, count);
  for (int i = 0; i < count; i++) {
    const gp_Pnt p = circle_point(
        arc.origin, arc.xaxis, arc.yaxis, arc.radius, built.cx[size_t(i)], built.cy[size_t(i)]);
    poles.SetValue(i + 1, gp_Pnt2d(p.X(), p.Y()));
    weights.SetValue(i + 1, built.w[size_t(i)]);
  }
  NCollection_Array1<double> knots(1, knot_count);
  NCollection_Array1<int> mults(1, knot_count);
  for (int i = 0; i < knot_count; i++) {
    knots.SetValue(i + 1, built.knots.value[size_t(i)]);
    mults.SetValue(i + 1, built.knots.mult[size_t(i)]);
  }
  try {
    return new Geom2d_BSplineCurve(poles, weights, knots, mults, 2, false);
  }
  catch (...) {
    return nullptr;
  }
}

bool arc_patch_close(const Handle(Geom_BSplineSurface) &built, const Handle(Geom_BSplineSurface) &orig)
{
  if (built.IsNull() || orig.IsNull()) {
    return false;
  }
  auto cloud = [](const Handle(Geom_BSplineSurface) &surf, const int n) {
    std::vector<gp_Pnt> pts;
    double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
    surf->Bounds(u0, u1, v0, v1);
    if (!(u1 > u0 && v1 > v0) || n < 2) {
      return pts;
    }
    for (int iv = 0; iv < n; iv++) {
      for (int iu = 0; iu < n; iu++) {
        pts.push_back(surf->Value(u0 + (u1 - u0) * (double(iu) / double(n - 1)),
                                  v0 + (v1 - v0) * (double(iv) / double(n - 1))));
      }
    }
    return pts;
  };
  const std::vector<gp_Pnt> from_built = cloud(built, 5);
  const std::vector<gp_Pnt> from_orig = cloud(orig, 7);
  if (from_built.empty() || from_orig.empty()) {
    return false;
  }
  auto max_near = [](const std::vector<gp_Pnt> &from, const std::vector<gp_Pnt> &to) {
    double worst = 0.0;
    for (const gp_Pnt &p : from) {
      double best = 1.0e300;
      for (const gp_Pnt &q : to) {
        best = std::min(best, p.Distance(q));
      }
      worst = std::max(worst, best);
    }
    return worst;
  };
  /* 7x7 samples on a 90 degree fillet sit about 0.4 mm apart. A wrong quadrant is millimetres away. */
  return max_near(from_built, from_orig) < 8.0e-4 && max_near(from_orig, from_built) < 8.0e-4;
}

Handle(Geom_BSplineSurface) rebuild_arc_surface(const Handle(Geom_BSplineSurface) & surface)
{
  if (surface.IsNull() || surface->IsURational() || surface->IsVRational()) {
    return nullptr;
  }
  if (surface->UDegree() > 5 || surface->VDegree() > 5 || surface->NbUPoles() > 8 ||
      surface->NbVPoles() > 8)
  {
    return nullptr;
  }
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  surface->Bounds(u0, u1, v0, v1);
  if (!(u1 > u0 && v1 > v0)) {
    return nullptr;
  }
  std::vector<gp_Pnt> samples;
  samples.reserve(49);
  for (int iv = 0; iv <= 6; iv++) {
    for (int iu = 0; iu <= 6; iu++) {
      samples.push_back(surface->Value(u0 + (u1 - u0) * (double(iu) / 6.0),
                                       v0 + (v1 - v0) * (double(iv) / 6.0)));
    }
  }
  auto stations = [&](const bool along_u) {
    std::vector<ArcFrame> fits;
    for (int s = 0; s < 5; s++) {
      const double station = double(s) / 4.0;
      std::vector<gp_Pnt> pts;
      for (int i = 0; i <= 12; i++) {
        const double t = double(i) / 12.0;
        const double u = along_u ? (u0 + (u1 - u0) * t) : (u0 + (u1 - u0) * station);
        const double v = along_u ? (v0 + (v1 - v0) * station) : (v0 + (v1 - v0) * t);
        pts.push_back(surface->Value(u, v));
      }
      fits.push_back(fit_arc_frame(pts, 2.0e-5, 0.002));
    }
    return fits;
  };
  const std::vector<ArcFrame> ufits = stations(true);
  const std::vector<ArcFrame> vfits = stations(false);
  auto summarize = [](const std::vector<ArcFrame> &fits, double &mean, double &sd, bool &all) {
    all = true;
    mean = 0.0;
    int n = 0;
    for (const ArcFrame &fit : fits) {
      if (!fit.ok) {
        all = false;
      }
      else {
        mean += fit.radius;
        n++;
      }
    }
    mean = (n > 0) ? mean / double(n) : 0.0;
    sd = 0.0;
    if (n > 0) {
      for (const ArcFrame &fit : fits) {
        if (fit.ok) {
          const double d = fit.radius - mean;
          sd += d * d;
        }
      }
      sd = std::sqrt(sd / double(n));
    }
  };
  double umean = 0.0, usd = 0.0, vmean = 0.0, vsd = 0.0;
  bool uok = false, vok = false;
  summarize(ufits, umean, usd, uok);
  summarize(vfits, vmean, vsd, vok);
  const bool section_u = uok && (!vok || usd <= vsd);
  const std::vector<ArcFrame> &section = section_u ? ufits : vfits;
  const bool section_ok = section_u ? uok : vok;
  if (section_ok) {
    std::vector<gp_Pnt> centers;
    double minor = 0.0;
    for (const ArcFrame &fit : section) {
      centers.push_back(fit.origin);
      minor += fit.radius;
    }
    minor /= double(section.size());
    const ArcFrame major = fit_arc_frame(centers, 2.0e-5, 0.01);
    if (major.ok && major.radius > minor * 0.2) {
      const gp_Dir zdir(gp_Vec(major.xaxis).Crossed(gp_Vec(major.yaxis)));
      double umin = 1.0e300, umax = -1.0e300, vmin = 1.0e300, vmax = -1.0e300;
      double torus_err = 0.0;
      for (const gp_Pnt &p : samples) {
        const gp_Vec d(major.origin, p);
        const double height = d.Dot(gp_Vec(zdir));
        const gp_Vec radial = d - gp_Vec(zdir) * height;
        const double rxy = radial.Magnitude();
        torus_err = std::max(torus_err, std::abs(std::hypot(rxy - major.radius, height) - minor));
        double u = std::atan2(radial.Dot(gp_Vec(major.yaxis)), radial.Dot(gp_Vec(major.xaxis)));
        while (u < major.a0 - 0.2) {
          u += kTwoPi;
        }
        while (u > major.a1 + 0.2) {
          u -= kTwoPi;
        }
        const double v = std::atan2(height, rxy - major.radius);
        umin = std::min(umin, u);
        umax = std::max(umax, u);
        vmin = std::min(vmin, v);
        vmax = std::max(vmax, v);
      }
      if (torus_err < 1.0e-4 && umax > umin + 0.05 && vmax > vmin + 0.05) {
        Handle(Geom_BSplineSurface) built = build_tensor_arc(major.origin,
                                                             major.xaxis,
                                                             major.yaxis,
                                                             zdir,
                                                             build_arc(umin, umax),
                                                             build_arc(vmin, vmax),
                                                             major.radius,
                                                             minor,
                                                             true);
        if (arc_patch_close(built, surface)) {
          g_arc_surfs++;
          return built;
        }
      }
    }
  }
  double ntn[4][4] = {{0.0}};
  double ntb[4] = {0.0, 0.0, 0.0, 0.0};
  for (const gp_Pnt &p : samples) {
    const double row[4] = {2.0 * p.X(), 2.0 * p.Y(), 2.0 * p.Z(), -1.0};
    const double rhs = p.X() * p.X() + p.Y() * p.Y() + p.Z() * p.Z();
    for (int i = 0; i < 4; i++) {
      ntb[i] += row[i] * rhs;
      for (int j = 0; j < 4; j++) {
        ntn[i][j] += row[i] * row[j];
      }
    }
  }
  double aug[4][5];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      aug[i][j] = ntn[i][j];
    }
    aug[i][4] = ntb[i];
  }
  auto solve4 = [](double m[4][5]) {
    for (int col = 0; col < 4; col++) {
      int piv = col;
      for (int row = col + 1; row < 4; row++) {
        if (std::abs(m[row][col]) > std::abs(m[piv][col])) {
          piv = row;
        }
      }
      if (!(std::abs(m[piv][col]) > 1.0e-12)) {
        return false;
      }
      if (piv != col) {
        for (int c = col; c < 5; c++) {
          std::swap(m[piv][c], m[col][c]);
        }
      }
      const double div = m[col][col];
      for (int c = col; c < 5; c++) {
        m[col][c] /= div;
      }
      for (int row = 0; row < 4; row++) {
        if (row == col) {
          continue;
        }
        const double factor = m[row][col];
        for (int c = col; c < 5; c++) {
          m[row][c] -= factor * m[col][c];
        }
      }
    }
    return true;
  };
  if (!solve4(aug)) {
    return nullptr;
  }
  const gp_Pnt center(aug[0][4], aug[1][4], aug[2][4]);
  const double r2 = center.XYZ().SquareModulus() - aug[3][4];
  if (!(r2 > 1.0e-12)) {
    return nullptr;
  }
  const double radius = std::sqrt(r2);
  double sphere_err = 0.0;
  for (const gp_Pnt &p : samples) {
    sphere_err = std::max(sphere_err, std::abs(center.Distance(p) - radius));
  }
  if (sphere_err > 1.0e-4) {
    return nullptr;
  }
  const gp_Pnt mid = surface->Value(0.5 * (u0 + u1), 0.5 * (v0 + v1));
  const gp_Vec radial(center, mid);
  if (radial.Magnitude() < 1.0e-8) {
    return nullptr;
  }
  const gp_Dir xdir(radial);
  gp_Vec aux(0.0, 0.0, 1.0);
  if (std::abs(xdir.Z()) > 0.9) {
    aux = gp_Vec(0.0, 1.0, 0.0);
  }
  const gp_Dir zdir(gp_Vec(xdir).Crossed(aux));
  const gp_Dir ydir(gp_Vec(zdir).Crossed(gp_Vec(xdir)));
  double umin = 1.0e300, umax = -1.0e300, vmin = 1.0e300, vmax = -1.0e300;
  double prev_u = 0.0;
  bool have_u = false;
  for (const gp_Pnt &p : samples) {
    const gp_Vec d(center, p);
    const double x = d.Dot(gp_Vec(xdir));
    const double y = d.Dot(gp_Vec(ydir));
    const double z = d.Dot(gp_Vec(zdir));
    double u = std::atan2(y, x);
    if (have_u) {
      while (u - prev_u > kHalfPi * 2.0) {
        u -= kTwoPi;
      }
      while (prev_u - u > kHalfPi * 2.0) {
        u += kTwoPi;
      }
    }
    prev_u = u;
    have_u = true;
    const double v = std::atan2(z, std::hypot(x, y));
    umin = std::min(umin, u);
    umax = std::max(umax, u);
    vmin = std::min(vmin, v);
    vmax = std::max(vmax, v);
  }
  if (!(umax > umin + 0.05 && vmax > vmin + 0.05)) {
    return nullptr;
  }
  Handle(Geom_BSplineSurface) built = build_tensor_arc(
      center, xdir, ydir, zdir, build_arc(umin, umax), build_arc(vmin, vmax), 0.0, radius, false);
  if (!arc_patch_close(built, surface)) {
    return nullptr;
  }
  g_arc_surfs++;
  return built;
}

KnotVec knots_from_curve(const Handle(Geom_BSplineCurve) & curve)
{
  KnotVec knots;
  if (curve.IsNull()) {
    return knots;
  }
  knots.degree = curve->Degree();
  const int count = curve->NbKnots();
  knots.value.reserve(size_t(count));
  knots.mult.reserve(size_t(count));
  for (int i = 1; i <= count; i++) {
    knots.value.push_back(curve->Knot(i));
    knots.mult.push_back(curve->Multiplicity(i));
  }
  return knots;
}

Handle(Geom_BSplineSurface) build_extrusion(const Handle(Geom_SurfaceOfLinearExtrusion) & ext,
                                            const double u0,
                                            const double u1,
                                            const double v0,
                                            const double v1)
{
  Handle(Geom_Curve) basis = ext->BasisCurve();
  if (basis.IsNull()) {
    return nullptr;
  }
  Handle(Geom_TrimmedCurve) trimmed = new Geom_TrimmedCurve(basis, u0, u1, true);
  Handle(Geom_BSplineCurve) curve = curve_to_bspline(trimmed, false);
  if (curve.IsNull()) {
    return nullptr;
  }
  const KnotVec uk = knots_from_curve(curve);
  const int nu = curve->NbPoles();
  const gp_Dir dir = ext->Direction();
  std::vector<gp_Pnt> poles;
  std::vector<double> weights;
  const double vv[2] = {v0, v1};
  for (int row = 0; row < 2; row++) {
    for (int i = 1; i <= nu; i++) {
      const gp_Pnt p = curve->Pole(i);
      poles.push_back(gp_Pnt(p.X() + vv[row] * dir.X(),
                             p.Y() + vv[row] * dir.Y(),
                             p.Z() + vv[row] * dir.Z()));
      weights.push_back(curve->IsRational() ? curve->Weight(i) : 1.0);
    }
  }
  return bspline_from_grid(nu, 2, uk.degree, 1, poles, weights, uk, linear_knots(v0, v1));
}

bool revolution_frame(const Handle(Geom_SurfaceOfRevolution) & rev,
                      const double v0,
                      const double v1,
                      gp_Pnt &origin,
                      gp_Dir &xaxis,
                      gp_Dir &yaxis,
                      gp_Dir &zaxis)
{
  const gp_Ax1 axis = rev->Axis();
  origin = axis.Location();
  zaxis = axis.Direction();
  const double probes[3] = {v0, 0.5 * (v0 + v1), v1};
  gp_Vec radial(0.0, 0.0, 0.0);
  double probe_v = probes[0];
  for (const double probe : probes) {
    const gp_Pnt point = rev->Value(0.0, probe);
    gp_Vec off(origin, point);
    const double height = gp_Vec(zaxis).Dot(off);
    off -= gp_Vec(zaxis) * height;
    if (off.Magnitude() > radial.Magnitude()) {
      radial = off;
      probe_v = probe;
    }
  }
  if (radial.Magnitude() <= 1.0e-9) {
    return false;
  }
  xaxis = gp_Dir(radial);
  yaxis = gp_Dir(gp_Vec(zaxis).Crossed(gp_Vec(xaxis)));
  const gp_Pnt p0 = rev->Value(0.0, probe_v);
  const gp_Pnt p1 = rev->Value(1.0e-4, probe_v);
  if (gp_Vec(p0, p1).Dot(gp_Vec(yaxis)) < 0.0) {
    yaxis = gp_Dir(-yaxis.X(), -yaxis.Y(), -yaxis.Z());
  }
  return true;
}

Handle(Geom_BSplineSurface) build_revolution(const Handle(Geom_SurfaceOfRevolution) & rev,
                                             const double u0,
                                             const double u1,
                                             const double v0,
                                             const double v1)
{
  Handle(Geom_Curve) basis = rev->BasisCurve();
  if (basis.IsNull()) {
    return nullptr;
  }
  gp_Pnt origin;
  gp_Dir xaxis, yaxis, zaxis;
  if (!revolution_frame(rev, v0, v1, origin, xaxis, yaxis, zaxis)) {
    return nullptr;
  }
  Handle(Geom_TrimmedCurve) trimmed = new Geom_TrimmedCurve(basis, v0, v1, true);
  Handle(Geom_BSplineCurve) curve = curve_to_bspline(trimmed, false);
  const CircleArc arc = build_arc(u0, u1);
  if (curve.IsNull() || arc.cx.size() < 3) {
    return nullptr;
  }
  const KnotVec vk = knots_from_curve(curve);
  const int nu = int(arc.cx.size());
  const int nv = curve->NbPoles();
  std::vector<gp_Pnt> poles;
  std::vector<double> weights;
  for (int j = 1; j <= nv; j++) {
    const gp_Pnt cv = curve->Pole(j);
    const double curve_w = curve->IsRational() ? curve->Weight(j) : 1.0;
    gp_Vec off(origin, cv);
    const double height = gp_Vec(zaxis).Dot(off);
    const gp_Vec radial = off - gp_Vec(zaxis) * height;
    const double lx = radial.Dot(gp_Vec(xaxis));
    const double ly = radial.Dot(gp_Vec(yaxis));
    const gp_Vec radial0 = gp_Vec(xaxis) * lx + gp_Vec(yaxis) * ly;
    const gp_Vec radial90 = gp_Vec(xaxis) * (-ly) + gp_Vec(yaxis) * lx;
    for (int i = 0; i < nu; i++) {
      const gp_Vec placed = gp_Vec(origin.X(), origin.Y(), origin.Z()) + gp_Vec(zaxis) * height +
                            radial0 * arc.cx[size_t(i)] + radial90 * arc.cy[size_t(i)];
      poles.push_back(gp_Pnt(placed.X(), placed.Y(), placed.Z()));
      weights.push_back(curve_w * arc.w[size_t(i)]);
    }
  }
  return bspline_from_grid(nu, nv, arc.knots.degree, vk.degree, poles, weights, arc.knots, vk);
}

Handle(Geom_BSplineSurface) build_bezier(const Handle(Geom_BezierSurface) & bezier)
{
  const int nu = bezier->NbUPoles();
  const int nv = bezier->NbVPoles();
  const int udeg = bezier->UDegree();
  const int vdeg = bezier->VDegree();
  std::vector<gp_Pnt> poles;
  std::vector<double> weights;
  for (int j = 1; j <= nv; j++) {
    for (int i = 1; i <= nu; i++) {
      poles.push_back(bezier->Pole(i, j));
      weights.push_back(bezier->Weight(i, j));
    }
  }
  KnotVec uk;
  KnotVec vk;
  uk.degree = udeg;
  vk.degree = vdeg;
  uk.value = {0.0, 1.0};
  vk.value = {0.0, 1.0};
  uk.mult = {udeg + 1, udeg + 1};
  vk.mult = {vdeg + 1, vdeg + 1};
  return bspline_from_grid(nu, nv, udeg, vdeg, poles, weights, uk, vk);
}

Handle(Geom_Surface) offset_equivalent(const Handle(Geom_OffsetSurface) & offset)
{
  Handle(Geom_Surface) basis = unwrap_basis(offset->BasisSurface());
  const double dist = offset->Offset();
  if (Handle(Geom_Plane) plane = Handle(Geom_Plane)::DownCast(basis); !plane.IsNull()) {
    gp_Ax3 axes = plane->Position();
    gp_Pnt loc = axes.Location();
    loc.Translate(gp_Vec(axes.Direction()) * dist);
    return new Geom_Plane(gp_Ax3(loc, axes.Direction(), axes.XDirection()));
  }
  if (Handle(Geom_CylindricalSurface) cyl = Handle(Geom_CylindricalSurface)::DownCast(basis);
      !cyl.IsNull())
  {
    const double radius = cyl->Radius() + dist;
    if (radius <= Precision::Confusion()) {
      return nullptr;
    }
    return new Geom_CylindricalSurface(cyl->Position(), radius);
  }
  if (Handle(Geom_SphericalSurface) sphere = Handle(Geom_SphericalSurface)::DownCast(basis);
      !sphere.IsNull())
  {
    const double radius = sphere->Radius() + dist;
    if (radius <= Precision::Confusion()) {
      return nullptr;
    }
    return new Geom_SphericalSurface(sphere->Position(), radius);
  }
  if (Handle(Geom_ToroidalSurface) torus = Handle(Geom_ToroidalSurface)::DownCast(basis);
      !torus.IsNull())
  {
    const double minor = torus->MinorRadius() + dist;
    if (minor <= Precision::Confusion() || torus->MajorRadius() < 0.0) {
      return nullptr;
    }
    return new Geom_ToroidalSurface(torus->Position(), torus->MajorRadius(), minor);
  }
  return nullptr;
}

Handle(Geom_BSplineSurface) build_elementary(const Handle(Geom_Surface) & surf,
                                             const double u0,
                                             const double u1,
                                             const double v0,
                                             const double v1)
{
  if (Handle(Geom_Plane) plane = Handle(Geom_Plane)::DownCast(surf); !plane.IsNull()) {
    return build_plane(plane, u0, u1, v0, v1);
  }
  if (Handle(Geom_CylindricalSurface) cyl = Handle(Geom_CylindricalSurface)::DownCast(surf);
      !cyl.IsNull())
  {
    const gp_Ax3 axes = cyl->Position();
    return build_ruled_circle(axes.Location(),
                              axes.XDirection(),
                              axes.YDirection(),
                              axes.Direction(),
                              build_arc(u0, u1),
                              u0,
                              v0,
                              v1,
                              cyl->Radius(),
                              cyl->Radius(),
                              v0,
                              v1);
  }
  if (Handle(Geom_ConicalSurface) cone = Handle(Geom_ConicalSurface)::DownCast(surf); !cone.IsNull()) {
    const gp_Ax3 axes = cone->Position();
    const double angle = cone->SemiAngle();
    const double ref = cone->RefRadius();
    return build_ruled_circle(axes.Location(),
                              axes.XDirection(),
                              axes.YDirection(),
                              axes.Direction(),
                              build_arc(u0, u1),
                              u0,
                              v0,
                              v1,
                              ref + v0 * std::sin(angle),
                              ref + v1 * std::sin(angle),
                              v0 * std::cos(angle),
                              v1 * std::cos(angle));
  }
  if (Handle(Geom_SphericalSurface) sphere = Handle(Geom_SphericalSurface)::DownCast(surf);
      !sphere.IsNull())
  {
    const gp_Ax3 axes = sphere->Position();
    return build_tensor_arc(axes.Location(),
                            axes.XDirection(),
                            axes.YDirection(),
                            axes.Direction(),
                            build_arc(u0, u1),
                            build_arc(v0, v1),
                            0.0,
                            sphere->Radius(),
                            false);
  }
  if (Handle(Geom_ToroidalSurface) torus = Handle(Geom_ToroidalSurface)::DownCast(surf);
      !torus.IsNull())
  {
    const gp_Ax3 axes = torus->Position();
    return build_tensor_arc(axes.Location(),
                            axes.XDirection(),
                            axes.YDirection(),
                            axes.Direction(),
                            build_arc(u0, u1),
                            build_arc(v0, v1),
                            torus->MajorRadius(),
                            torus->MinorRadius(),
                            true);
  }
  if (Handle(Geom_SurfaceOfLinearExtrusion) ext =
          Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(surf);
      !ext.IsNull())
  {
    return build_extrusion(ext, u0, u1, v0, v1);
  }
  if (Handle(Geom_SurfaceOfRevolution) rev = Handle(Geom_SurfaceOfRevolution)::DownCast(surf);
      !rev.IsNull())
  {
    return build_revolution(rev, u0, u1, v0, v1);
  }
  if (Handle(Geom_BezierSurface) bezier = Handle(Geom_BezierSurface)::DownCast(surf); !bezier.IsNull()) {
    return build_bezier(bezier);
  }
  return nullptr;
}

void remap_knots(const Handle(Geom_BSplineSurface) & bs,
                 const bool is_u,
                 const double from0,
                 const double from1,
                 const double to0,
                 const double to1)
{
  if (!(std::abs(from1 - from0) > 1.0e-15)) {
    return;
  }
  const double scale = std::max(1.0, std::abs(to1 - to0));
  if (std::abs(from0 - to0) <= 1.0e-9 * scale && std::abs(from1 - to1) <= 1.0e-9 * scale) {
    return;
  }
  const int knot_count = is_u ? bs->NbUKnots() : bs->NbVKnots();
  std::vector<double> kvals;
  kvals.resize(static_cast<size_t>(knot_count));
  for (int i = 1; i <= knot_count; i++) {
    const double src = is_u ? bs->UKnot(i) : bs->VKnot(i);
    kvals[static_cast<size_t>(i - 1)] = to0 + (src - from0) * (to1 - to0) / (from1 - from0);
  }
  const double old_first = is_u ? bs->UKnot(1) : bs->VKnot(1);
  if (kvals.front() <= old_first) {
    for (int i = 1; i <= knot_count; i++) {
      const double value = kvals[static_cast<size_t>(i - 1)];
      if (is_u) {
        bs->SetUKnot(i, value);
      }
      else {
        bs->SetVKnot(i, value);
      }
    }
  }
  else {
    for (int i = knot_count; i >= 1; i--) {
      const double value = kvals[static_cast<size_t>(i - 1)];
      if (is_u) {
        bs->SetUKnot(i, value);
      }
      else {
        bs->SetVKnot(i, value);
      }
    }
  }
}

Handle(Geom_BSplineSurface) approximate_surface(const Handle(Geom_Surface) & basis,
                                                const double u0,
                                                const double u1,
                                                const double v0,
                                                const double v1)
{
  Handle(Geom_RectangularTrimmedSurface) rect =
      new Geom_RectangularTrimmedSurface(basis, u0, u1, v0, v1, true, true);
  gp_Pnt a = basis->Value(u0, v0);
  gp_Pnt b = basis->Value(u1, v1);
  const double tol = std::max(1.0e-5, a.Distance(b) * 1.0e-4);
  GeomConvert_ApproxSurface approx(rect, tol, GeomAbs_C1, GeomAbs_C1, 8, 8, 16, 0);
  if (!approx.IsDone() && !approx.HasResult()) {
    return nullptr;
  }
  Handle(Geom_BSplineSurface) bs = approx.Surface();
  if (bs.IsNull()) {
    return nullptr;
  }
  make_nonperiodic(bs);
  double bu0 = 0.0, bu1 = 0.0, bv0 = 0.0, bv1 = 0.0;
  bs->Bounds(bu0, bu1, bv0, bv1);
  remap_knots(bs, true, bu0, bu1, u0, u1);
  remap_knots(bs, false, bv0, bv1, v0, v1);
  return bs;
}

Handle(Geom_BSplineSurface) convert_trimmed(const Handle(Geom_Surface) & basis,
                                            const double u0,
                                            const double u1,
                                            const double v0,
                                            const double v1)
{
  Handle(Geom_RectangularTrimmedSurface) rect =
      new Geom_RectangularTrimmedSurface(basis, u0, u1, v0, v1, true, true);
  Handle(Geom_BSplineSurface) bs = GeomConvert::SurfaceToBSplineSurface(rect);
  if (!bs.IsNull()) {
    make_nonperiodic(bs);
  }
  return bs;
}

Handle(Geom_BSplineSurface) analytic_surface(const Handle(Geom_Surface) & reference,
                                             const Handle(Geom_Surface) & surf,
                                             const double u0,
                                             const double u1,
                                             const double v0,
                                             const double v1)
{
  try {
    Handle(Geom_BSplineSurface) built = build_elementary(surf, u0, u1, v0, v1);
    if (surface_matches(reference, built, u0, u1, v0, v1, 1.0e-5)) {
      return built;
    }
    if (Handle(Geom_OffsetSurface) offset = Handle(Geom_OffsetSurface)::DownCast(surf);
        !offset.IsNull())
    {
      Handle(Geom_Surface) equiv = offset_equivalent(offset);
      if (!equiv.IsNull()) {
        built = build_elementary(equiv, u0, u1, v0, v1);
        if (surface_matches(reference, built, u0, u1, v0, v1, 1.0e-4)) {
          return built;
        }
      }
    }
  }
  catch (const Standard_Failure &) {
    return nullptr;
  }
  catch (...) {
    return nullptr;
  }
  return nullptr;
}

double knot_min_span_ratio(const Handle(Geom_BSplineSurface) &bs, const bool is_u)
{
  const int n = is_u ? bs->NbUKnots() : bs->NbVKnots();
  if (n < 2) {
    return 0.0;
  }
  const double first = is_u ? bs->UKnot(1) : bs->VKnot(1);
  const double last = is_u ? bs->UKnot(n) : bs->VKnot(n);
  const double dom = std::abs(last - first);
  if (!(dom > 0.0)) {
    return 0.0;
  }
  double min_span = dom;
  for (int i = 2; i <= n; i++) {
    const double prev = is_u ? bs->UKnot(i - 1) : bs->VKnot(i - 1);
    const double cur = is_u ? bs->UKnot(i) : bs->VKnot(i);
    min_span = std::min(min_span, cur - prev);
  }
  return min_span / dom;
}

double cv_over_sample_ratio(const Handle(Geom_BSplineSurface) &bs,
                            const double u0,
                            const double u1,
                            const double v0,
                            const double v1)
{
  double cmin[3] = {1.0e300, 1.0e300, 1.0e300};
  double cmax[3] = {-1.0e300, -1.0e300, -1.0e300};
  for (int j = 1; j <= bs->NbVPoles(); j++) {
    for (int i = 1; i <= bs->NbUPoles(); i++) {
      const gp_Pnt p = bs->Pole(i, j);
      cmin[0] = std::min(cmin[0], p.X());
      cmin[1] = std::min(cmin[1], p.Y());
      cmin[2] = std::min(cmin[2], p.Z());
      cmax[0] = std::max(cmax[0], p.X());
      cmax[1] = std::max(cmax[1], p.Y());
      cmax[2] = std::max(cmax[2], p.Z());
    }
  }
  double smin[3] = {1.0e300, 1.0e300, 1.0e300};
  double smax[3] = {-1.0e300, -1.0e300, -1.0e300};
  for (int iv = 0; iv <= 6; iv++) {
    for (int iu = 0; iu <= 6; iu++) {
      try {
        const gp_Pnt p = bs->Value(u0 + (u1 - u0) * (double(iu) / 6.0),
                                   v0 + (v1 - v0) * (double(iv) / 6.0));
        smin[0] = std::min(smin[0], p.X());
        smin[1] = std::min(smin[1], p.Y());
        smin[2] = std::min(smin[2], p.Z());
        smax[0] = std::max(smax[0], p.X());
        smax[1] = std::max(smax[1], p.Y());
        smax[2] = std::max(smax[2], p.Z());
      }
      catch (...) {
        return 1.0e6;
      }
    }
  }
  const double cd = std::sqrt((cmax[0] - cmin[0]) * (cmax[0] - cmin[0]) +
                              (cmax[1] - cmin[1]) * (cmax[1] - cmin[1]) +
                              (cmax[2] - cmin[2]) * (cmax[2] - cmin[2]));
  const double sd = std::sqrt((smax[0] - smin[0]) * (smax[0] - smin[0]) +
                              (smax[1] - smin[1]) * (smax[1] - smin[1]) +
                              (smax[2] - smin[2]) * (smax[2] - smin[2]));
  if (!(sd > 1.0e-15)) {
    return 1.0e6;
  }
  return cd / sd;
}

/* Degree 10 (order 11) writes past BKE_bspline_basis_eval's NURBS_MAX_ORDER stacks.
 * A degree-9 fit of these rational patches keeps tiny knot spans and control points
 * several millimetres off the sheet. A degree-3 C0 fit stays within 1e-5 m and
 * keeps the control cage on the same scale as the surface. Parameter domain is
 * copied back so trim curves still match. */
Handle(Geom_BSplineSurface) limit_degree(Handle(Geom_BSplineSurface) bs)
{
  if (bs.IsNull()) {
    return nullptr;
  }
  make_nonperiodic(bs);
  if (bs->UDegree() <= kBlenderMaxDegree && bs->VDegree() <= kBlenderMaxDegree) {
    return bs;
  }
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  bs->Bounds(u0, u1, v0, v1);
  if (!(u1 > u0 && v1 > v0)) {
    return nullptr;
  }
  const int from_u = bs->UDegree();
  const int from_v = bs->VDegree();
  gp_Pnt pa, pb;
  try {
    pa = bs->Value(u0, v0);
    pb = bs->Value(u1, v1);
  }
  catch (...) {
    return nullptr;
  }
  const double diag = std::max(1.0e-6, pa.Distance(pb));
  struct Attempt {
    int degree;
    GeomAbs_Shape cont;
    double tol;
    int segs;
  };
  /* 48 segments is enough for these patches. 96 segments reintroduced
   * knot gaps below 1e-6 of the domain and the float basis spikes on those. */
  const Attempt attempts[3] = {
      {3, GeomAbs_C0, std::max(1.0e-6, diag * 1.0e-5), 48},
      {5, GeomAbs_C0, std::max(1.0e-5, diag * 1.0e-4), 48},
      {kBlenderMaxDegree, GeomAbs_C0, std::max(1.0e-5, diag * 1.0e-3), 32},
  };
  const double err_limit = std::max(5.0e-5, diag * 2.0e-3);
  Handle(Geom_BSplineSurface) fallback;
  double fallback_err = 1.0e300;
  double fallback_span = -1.0;
  for (const Attempt &attempt : attempts) {
    try {
      GeomConvert_ApproxSurface approx(bs,
                                       attempt.tol,
                                       attempt.cont,
                                       attempt.cont,
                                       attempt.degree,
                                       attempt.degree,
                                       attempt.segs,
                                       0);
      if (!approx.IsDone() && !approx.HasResult()) {
        continue;
      }
      Handle(Geom_BSplineSurface) out = approx.Surface();
      if (out.IsNull() || out->UDegree() > kBlenderMaxDegree || out->VDegree() > kBlenderMaxDegree) {
        continue;
      }
      make_nonperiodic(out);
      double bu0 = 0.0, bu1 = 0.0, bv0 = 0.0, bv1 = 0.0;
      out->Bounds(bu0, bu1, bv0, bv1);
      remap_knots(out, true, bu0, bu1, u0, u1);
      remap_knots(out, false, bv0, bv1, v0, v1);
      if (!knots_compatible(out)) {
        continue;
      }
      double max_err = 0.0;
      bool eval_ok = true;
      for (int iv = 0; iv <= 8 && eval_ok; iv++) {
        for (int iu = 0; iu <= 8; iu++) {
          const double u = u0 + (u1 - u0) * (double(iu) / 8.0);
          const double v = v0 + (v1 - v0) * (double(iv) / 8.0);
          try {
            max_err = std::max(max_err, bs->Value(u, v).Distance(out->Value(u, v)));
          }
          catch (...) {
            eval_ok = false;
            break;
          }
        }
      }
      if (!eval_ok) {
        continue;
      }
      const double ratio = cv_over_sample_ratio(out, u0, u1, v0, v1);
      const double span_u = knot_min_span_ratio(out, true);
      const double span_v = knot_min_span_ratio(out, false);
      const bool tame = max_err <= err_limit && ratio <= 2.5 && span_u >= 1.0e-4 && span_v >= 1.0e-4;
      fprintf(stderr,
              "DEGREE_LIMIT try %d %s err %.6g ratio %.3g span %.3g %.3g poles %d %d\n",
              attempt.degree,
              tame ? "keep" : "skip",
              max_err,
              ratio,
              span_u,
              span_v,
              out->NbUPoles(),
              out->NbVPoles());
      fflush(stderr);
      const double span = std::min(span_u, span_v);
      const bool better_span = span > fallback_span + 1.0e-6 && max_err <= err_limit;
      const bool better_err = max_err < fallback_err && !(fallback_span >= 1.0e-4 && span < 1.0e-4);
      if (fallback.IsNull() || better_span || better_err) {
        fallback = out;
        fallback_err = max_err;
        fallback_span = span;
      }
      if (!tame) {
        continue;
      }
      fprintf(stderr,
              "DEGREE_LIMIT %d %d -> %d %d poles %d %d err %.6g ratio %.3g\n",
              from_u,
              from_v,
              out->UDegree(),
              out->VDegree(),
              out->NbUPoles(),
              out->NbVPoles(),
              max_err,
              ratio);
      fflush(stderr);
      return out;
    }
    catch (const Standard_Failure &) {
    }
    catch (...) {
    }
  }
  if (!fallback.IsNull()) {
    fprintf(stderr,
            "DEGREE_LIMIT %d %d -> %d %d poles %d %d err %.6g fallback\n",
            from_u,
            from_v,
            fallback->UDegree(),
            fallback->VDegree(),
            fallback->NbUPoles(),
            fallback->NbVPoles(),
            fallback_err);
    fflush(stderr);
    return fallback;
  }
  fprintf(stderr, "DEGREE_LIMIT failed %d %d\n", from_u, from_v);
  fflush(stderr);
  return nullptr;
}

/* GeomConvert::SurfaceToBSplineSurface throws Standard_Failure "infinite surface"
 * on Geom_Plane / cylinder / cone. The face trim is not stored on the surface;
 * it is the pcurve UV box from BRepTools::UVBounds. */
Handle(Geom_BSplineSurface) face_bspline(const TopoDS_Face &face)
{
  const char *type_name = "unknown";
  std::string why = "no converter";
  g_face_reparam = false;
  try {
    Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
    if (surf.IsNull()) {
      note_face_skip("null", "no surface");
      return nullptr;
    }
    Handle(Geom_Surface) basis = unwrap_basis(surf);
    type_name = surface_type_name(basis);
    Handle(Geom_BSplineSurface) native = Handle(Geom_BSplineSurface)::DownCast(basis);
    if (!native.IsNull()) {
      Handle(Geom_BSplineSurface) copied = Handle(Geom_BSplineSurface)::DownCast(native->Copy());
      copied = limit_degree(copied);
      Handle(Geom_BSplineSurface) arched = rebuild_arc_surface(copied);
      if (!arched.IsNull() && knots_compatible(arched)) {
        g_face_reparam = true;
        return arched;
      }
      if (knots_compatible(copied)) {
        return copied;
      }
      why = "native knot vector";
    }
    double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
    if (!face_domain(face, basis, u0, u1, v0, v1)) {
      note_face_skip(type_name, "no finite UV domain");
      return nullptr;
    }
    /* Quarter-circle rational arcs (weight sqrt(2)/2, 9 poles on a full turn)
     * before GeomConvert, which uses three 120 degree spans. */
    Handle(Geom_BSplineSurface) built = analytic_surface(basis, basis, u0, u1, v0, v1);
    if (!built.IsNull()) {
      return built;
    }
    try {
      Handle(Geom_BSplineSurface) converted = limit_degree(convert_trimmed(basis, u0, u1, v0, v1));
      if (knots_compatible(converted)) {
        return converted;
      }
      why = "trimmed knot vector";
    }
    catch (const Standard_Failure &err) {
      why = failure_message(err);
    }
    try {
      Handle(Geom_BSplineSurface) approx = approximate_surface(basis, u0, u1, v0, v1);
      if (surface_matches(basis, approx, u0, u1, v0, v1, 1.0e-3)) {
        return approx;
      }
      if (!approx.IsNull()) {
        why = "approximation outside tolerance";
      }
    }
    catch (const Standard_Failure &err) {
      why = failure_message(err);
    }
    note_face_skip(type_name, why);
    return nullptr;
  }
  catch (const Standard_Failure &err) {
    note_face_skip(type_name, failure_message(err));
    return nullptr;
  }
  catch (...) {
    note_face_skip(type_name, "unknown exception");
    return nullptr;
  }
}

ON_NurbsCurve *line_curve(const ON_3dPoint &a, const ON_3dPoint &b)
{
  ON_NurbsCurve *crv = ON_NurbsCurve::New(3, false, 2, 2);
  if (crv == nullptr) {
    return nullptr;
  }
  crv->SetCV(0, a);
  crv->SetCV(1, b);
  crv->SetKnot(0, 0.0);
  crv->SetKnot(1, 1.0);
  return crv;
}

bool curve_is_short(const ON_NurbsCurve *crv, const double tol)
{
  if (crv == nullptr) {
    return true;
  }
  const ON_Interval dom = crv->Domain();
  ON_3dPoint a, b;
  if (!crv->EvPoint(dom.Min(), a) || !crv->EvPoint(dom.Max(), b)) {
    return true;
  }
  double length = 0.0;
  ON_3dPoint prev = a;
  for (int i = 1; i <= 8; i++) {
    ON_3dPoint p;
    const double t = dom.Min() + dom.Length() * (double(i) / 8.0);
    if (!crv->EvPoint(t, p)) {
      continue;
    }
    length += p.DistanceTo(prev);
    prev = p;
  }
  return length <= tol;
}

bool pcurve_is_domain_side(const ON_NurbsCurve *crv, const ON_Interval &du, const ON_Interval &dv)
{
  if (crv == nullptr) {
    return false;
  }
  const double tu = std::max(1.0e-8, 1.0e-6 * du.Length());
  const double tv = std::max(1.0e-8, 1.0e-6 * dv.Length());
  double u_min = 1.0e300, u_max = -1.0e300, v_min = 1.0e300, v_max = -1.0e300;
  const ON_Interval dom = crv->Domain();
  for (int i = 0; i <= 6; i++) {
    ON_3dPoint p;
    const double t = dom.Min() + dom.Length() * (double(i) / 6.0);
    if (!crv->EvPoint(t, p)) {
      return false;
    }
    u_min = std::min(u_min, p.x);
    u_max = std::max(u_max, p.x);
    v_min = std::min(v_min, p.y);
    v_max = std::max(v_max, p.y);
  }
  const bool iso_u = (u_max - u_min) <= tu;
  const bool iso_v = (v_max - v_min) <= tv;
  if (iso_u && (std::abs(u_min - du.Min()) <= tu || std::abs(u_min - du.Max()) <= tu)) {
    return true;
  }
  if (iso_v && (std::abs(v_min - dv.Min()) <= tv || std::abs(v_min - dv.Max()) <= tv)) {
    return true;
  }
  return false;
}

struct TrimSeg {
  ON_NurbsCurve *c2 = nullptr;
  ON_NurbsCurve *c3 = nullptr;
  ON_BrepTrim::TYPE type = ON_BrepTrim::boundary;
};

/* Full turn is four 90 degree spans: 9 poles, interior weights cos(pi/4). */
Handle(Geom2d_BSplineCurve) bspline_from_circle2d(const Handle(Geom2d_Curve) & curve)
{
  if (curve.IsNull()) {
    return nullptr;
  }
  Handle(Geom2d_Curve) basis = curve;
  double f = curve->FirstParameter();
  double l = curve->LastParameter();
  if (Handle(Geom2d_TrimmedCurve) trimmed = Handle(Geom2d_TrimmedCurve)::DownCast(curve)) {
    basis = trimmed->BasisCurve();
    f = trimmed->FirstParameter();
    l = trimmed->LastParameter();
  }
  Handle(Geom2d_Circle) circ = Handle(Geom2d_Circle)::DownCast(basis);
  if (circ.IsNull() || !(l > f)) {
    return nullptr;
  }
  if (l - f > kTwoPi) {
    l = f + kTwoPi;
  }
  const CircleArc arc = build_arc(f, l);
  const int count = int(arc.cx.size());
  const int knot_count = int(arc.knots.value.size());
  if (count < 3 || knot_count < 2 || arc.knots.degree != 2) {
    return nullptr;
  }
  const gp_Circ2d gp_circ = circ->Circ2d();
  const gp_Pnt2d origin = gp_circ.Location();
  const gp_Dir2d xdir = gp_circ.XAxis().Direction();
  const gp_Dir2d ydir = gp_circ.YAxis().Direction();
  const double radius = gp_circ.Radius();
  NCollection_Array1<gp_Pnt2d> poles(1, count);
  NCollection_Array1<double> weights(1, count);
  for (int i = 0; i < count; i++) {
    const double cx = arc.cx[size_t(i)];
    const double cy = arc.cy[size_t(i)];
    poles.SetValue(i + 1,
                   gp_Pnt2d(origin.X() + radius * (cx * xdir.X() + cy * ydir.X()),
                            origin.Y() + radius * (cx * xdir.Y() + cy * ydir.Y())));
    weights.SetValue(i + 1, arc.w[size_t(i)]);
  }
  NCollection_Array1<double> knots(1, knot_count);
  NCollection_Array1<int> mults(1, knot_count);
  for (int i = 0; i < knot_count; i++) {
    knots.SetValue(i + 1, arc.knots.value[size_t(i)]);
    mults.SetValue(i + 1, arc.knots.mult[size_t(i)]);
  }
  try {
    return new Geom2d_BSplineCurve(poles, weights, knots, mults, 2, false);
  }
  catch (...) {
    return nullptr;
  }
}

gp_Pnt circle_point_at(const gp_Circ & circ, const double t)
{
  const gp_Ax2 ax = circ.Position();
  const double radius = circ.Radius();
  const gp_Dir xdir = ax.XDirection();
  const gp_Dir ydir = ax.YDirection();
  const gp_Pnt origin = ax.Location();
  const double ct = std::cos(t);
  const double st = std::sin(t);
  return gp_Pnt(origin.X() + radius * (ct * xdir.X() + st * ydir.X()),
                origin.Y() + radius * (ct * xdir.Y() + st * ydir.Y()),
                origin.Z() + radius * (ct * xdir.Z() + st * ydir.Z()));
}

bool uv_samples_collinear(const std::vector<gp_Pnt2d> & pts)
{
  if (pts.size() < 3) {
    return true;
  }
  const gp_Pnt2d & a = pts.front();
  const gp_Pnt2d & b = pts.back();
  const double dx = b.X() - a.X();
  const double dy = b.Y() - a.Y();
  const double len = std::hypot(dx, dy);
  if (len < 1.0e-12) {
    return true;
  }
  double max_d = 0.0;
  for (const gp_Pnt2d & p : pts) {
    const double d = std::abs((p.X() - a.X()) * dy - (p.Y() - a.Y()) * dx) / len;
    max_d = std::max(max_d, d);
  }
  return max_d <= std::max(1.0e-6, 1.0e-4 * len);
}

/* A circular 3D edge whose pcurve is a short polyline. Iso-lines on a cylinder
 * stay collinear in UV and are left alone. A hole drawn as a chord is resampled. */
Handle(Geom2d_BSplineCurve) project_circle_pcurve(const TopoDS_Face & face,
                                                 const Handle(Geom_Surface) & surf,
                                                 const Handle(Geom_Curve) & curve3d,
                                                 const double f3,
                                                 const double l3,
                                                 const bool reversed)
{
  if (curve3d.IsNull() || surf.IsNull() || !(l3 > f3)) {
    return nullptr;
  }
  Handle(Geom_Curve) basis = curve3d;
  if (Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve3d)) {
    basis = trimmed->BasisCurve();
  }
  Handle(Geom_Circle) circ = Handle(Geom_Circle)::DownCast(basis);
  if (circ.IsNull()) {
    return nullptr;
  }
  double a0 = f3;
  double a1 = l3;
  if (a1 - a0 > kTwoPi) {
    a1 = a0 + kTwoPi;
  }
  const double span = a1 - a0;
  if (!(span > 0.2)) {
    return nullptr;
  }
  int samples = int(std::ceil(span / (kTwoPi / 16.0)));
  if (samples < 4) {
    samples = 4;
  }
  if (samples > 64) {
    samples = 64;
  }
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  if (!(u1 > u0 && v1 > v0)) {
    surf->Bounds(u0, u1, v0, v1);
  }
  if (!(std::isfinite(u0) && std::isfinite(u1) && std::isfinite(v0) && std::isfinite(v1) && u1 > u0 &&
        v1 > v0))
  {
    return nullptr;
  }
  const double pad_u = 0.05 * (u1 - u0);
  const double pad_v = 0.05 * (v1 - v0);
  const gp_Circ gp_circ = circ->Circ();
  std::vector<gp_Pnt2d> uvs;
  uvs.reserve(size_t(samples) + 1);
  try {
    for (int i = 0; i <= samples; i++) {
      const double t = reversed ? (a1 - span * (double(i) / double(samples))) :
                                  (a0 + span * (double(i) / double(samples)));
      const gp_Pnt point = circle_point_at(gp_circ, t);
      GeomAPI_ProjectPointOnSurf proj(point, surf, u0 - pad_u, u1 + pad_u, v0 - pad_v, v1 + pad_v, 1.0e-6);
      if (!proj.IsDone() || proj.NbPoints() < 1) {
        return nullptr;
      }
      double u = 0.0, v = 0.0;
      proj.LowerDistanceParameters(u, v);
      if (!(std::isfinite(u) && std::isfinite(v))) {
        return nullptr;
      }
      uvs.push_back(gp_Pnt2d(u, v));
    }
  }
  catch (...) {
    return nullptr;
  }
  if (uv_samples_collinear(uvs)) {
    return nullptr;
  }
  NCollection_Array1<gp_Pnt2d> arr(1, int(uvs.size()));
  for (int i = 0; i < int(uvs.size()); i++) {
    arr.SetValue(i + 1, uvs[size_t(i)]);
  }
  try {
    Geom2dAPI_PointsToBSpline fit(arr, 2, 3, GeomAbs_C1, 1.0e-5);
    if (!fit.IsDone() || fit.Curve().IsNull()) {
      return nullptr;
    }
    return limit_curve2d_degree(fit.Curve());
  }
  catch (...) {
    return nullptr;
  }
}

void free_segs(std::vector<TrimSeg> &segs)
{
  for (TrimSeg &seg : segs) {
    delete seg.c2;
    delete seg.c3;
    seg.c2 = nullptr;
    seg.c3 = nullptr;
  }
  segs.clear();
}

bool wire_segments(const TopoDS_Face &face,
                   const TopoDS_Wire &wire,
                   const Handle(Geom_Surface) & surf,
                   const ON_NurbsSurface *domain_surf,
                   std::vector<TrimSeg> &r_segs)
{
  const ON_Interval du = domain_surf->Domain(0);
  const ON_Interval dv = domain_surf->Domain(1);
  for (BRepTools_WireExplorer exp(wire, face); exp.More(); exp.Next()) {
    ON_NurbsCurve *uv = nullptr;
    ON_NurbsCurve *xyz = nullptr;
    try {
      const TopoDS_Edge edge = exp.Current();
      const bool reversed = edge.Orientation() == TopAbs_REVERSED;
      double f2 = 0.0, l2 = 0.0;
      Handle(Geom2d_Curve) c2 = BRep_Tool::CurveOnSurface(edge, face, f2, l2);
      if (c2.IsNull() || l2 <= f2) {
        continue;
      }
      Handle(Geom2d_TrimmedCurve) trimmed2d = new Geom2d_TrimmedCurve(c2, f2, l2, true);
      Handle(Geom2d_BSplineCurve) bs2 = bspline_from_circle2d(trimmed2d);
      if (!bs2.IsNull()) {
        if (reversed) {
          bs2->Reverse();
        }
      }
      else {
        bs2 = curve2d_to_bspline(trimmed2d, reversed);
      }
      double f3 = 0.0, l3 = 0.0;
      Handle(Geom_Curve) c3 = BRep_Tool::Curve(edge, f3, l3);
      if (!bs2.IsNull() && bs2->Degree() <= 1 && bs2->NbPoles() < 16 && !c3.IsNull() && l3 > f3) {
        Handle(Geom2d_BSplineCurve) dense = project_circle_pcurve(face, surf, c3, f3, l3, reversed);
        if (!dense.IsNull()) {
          bs2 = dense;
        }
      }
      uv = on_curve_from_bspline2d(bs2);
      if (uv == nullptr) {
        continue;
      }
      if (!c3.IsNull() && l3 > f3) {
        Handle(Geom_TrimmedCurve) trimmed3d = new Geom_TrimmedCurve(c3, f3, l3, true);
        xyz = on_curve_from_bspline(curve_to_bspline(trimmed3d, reversed));
      }
      if (xyz == nullptr) {
        ON_3dPoint a, b;
        uv->EvPoint(uv->Domain().Min(), a);
        uv->EvPoint(uv->Domain().Max(), b);
        const gp_Pnt pa = surf->Value(a.x, a.y);
        const gp_Pnt pb = surf->Value(b.x, b.y);
        const double s = import_to_blender;
        xyz = line_curve(ON_3dPoint(pa.X() * s, pa.Y() * s, pa.Z() * s),
                         ON_3dPoint(pb.X() * s, pb.Y() * s, pb.Z() * s));
      }
      if (xyz == nullptr) {
        delete uv;
        uv = nullptr;
        continue;
      }
      TrimSeg seg;
      seg.c2 = uv;
      seg.c3 = xyz;
      if (BRep_Tool::Degenerated(edge) || curve_is_short(seg.c3, 1.0e-7)) {
        seg.type = ON_BrepTrim::singular;
      }
      else if (pcurve_is_domain_side(seg.c2, du, dv)) {
        seg.type = ON_BrepTrim::seam;
      }
      else {
        seg.type = ON_BrepTrim::boundary;
      }
      r_segs.push_back(seg);
      uv = nullptr;
      xyz = nullptr;
    }
    catch (const Standard_Failure &) {
      delete uv;
      delete xyz;
    }
    catch (...) {
      delete uv;
      delete xyz;
    }
  }
  return !r_segs.empty();
}

void add_loop(ON_Brep *brep,
              const int face_index,
              const ON_BrepLoop::TYPE loop_type,
              std::vector<TrimSeg> &segs)
{
  const int loop_index = brep->NewLoop(loop_type, brep->m_F[face_index]).m_loop_index;
  for (TrimSeg &seg : segs) {
    ON_3dPoint a, b;
    seg.c3->EvPoint(seg.c3->Domain().Min(), a);
    seg.c3->EvPoint(seg.c3->Domain().Max(), b);
    const int c3i = brep->AddEdgeCurve(seg.c3);
    const int c2i = brep->AddTrimCurve(seg.c2);
    seg.c2 = nullptr;
    seg.c3 = nullptr;
    ON_BrepVertex &v0 = brep->NewVertex(a, 1.0e-6);
    ON_BrepVertex &v1 = brep->NewVertex(b, 1.0e-6);
    ON_BrepEdge &edge = brep->NewEdge(v0, v1, c3i, nullptr, 1.0e-6);
    ON_BrepTrim &trim = brep->NewTrim(edge, false, brep->m_L[loop_index], c2i);
    trim.m_type = seg.type;
    trim.m_iso = ON_Surface::not_iso;
    trim.m_tolerance[0] = 0.0;
    trim.m_tolerance[1] = 0.0;
  }
  segs.clear();
}

struct TrimSegOwner {
  std::vector<TrimSeg> segs;
  ~TrimSegOwner()
  {
    free_segs(segs);
  }
};

int import_faces(bContext *C,
                 ReportList *reports,
                 RhinoImport *session,
                 const TopoDS_Shape &shape,
                 const char *stem,
                 const char *kind)
{
  int created = 0;
  int skipped = 0;
  int index = 0;
  double bb_min[3] = {1.0e300, 1.0e300, 1.0e300};
  double bb_max[3] = {-1.0e300, -1.0e300, -1.0e300};
  for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next(), index++) {
    ON_NurbsSurface *ns = nullptr;
    ON_Brep *brep = nullptr;
    bool brep_owns_surface = false;
    try {
      const TopoDS_Face face = TopoDS::Face(it.Current());
      Handle(Geom_BSplineSurface) bs = face_bspline(face);
      ns = on_surface_from_bspline(bs);
      if (ns == nullptr) {
        if (!bs.IsNull()) {
          note_face_skip("Geom_BSplineSurface", "OpenNURBS knot count");
        }
        skipped++;
        continue;
      }
      Handle(Geom_Surface) located = BRep_Tool::Surface(face);
      brep = ON_Brep::New();
      const int si = brep->AddSurface(ns);
      brep_owns_surface = true;
      const int face_index = brep->NewFace(si).m_face_index;
      const TopoDS_Wire outer = BRepTools::OuterWire(face);
      /* A rebuilt fillet is already the face patch in torus/sphere angles.
       * Old pcurves are in the polynomial UV and would clip that patch. */
      if (!g_face_reparam) {
      for (TopExp_Explorer wires(face, TopAbs_WIRE); wires.More(); wires.Next()) {
        const TopoDS_Wire wire = TopoDS::Wire(wires.Current());
        TrimSegOwner owned;
        if (!wire_segments(face, wire, located, ns, owned.segs)) {
          continue;
        }
        const ON_BrepLoop::TYPE loop_type = (!outer.IsNull() && wire.IsSame(outer)) ?
                                                ON_BrepLoop::outer :
                                                ON_BrepLoop::inner;
        add_loop(brep, face_index, loop_type, owned.segs);
      }
      }
      char name[64];
      BLI_snprintf(name, sizeof(name), "%s_%d", stem, index);
      for (int v = 0; v < ns->CVCount(1); v++) {
        for (int u = 0; u < ns->CVCount(0); u++) {
          ON_3dPoint cv;
          if (!ns->GetCV(u, v, cv)) {
            continue;
          }
          bb_min[0] = std::min(bb_min[0], cv.x);
          bb_min[1] = std::min(bb_min[1], cv.y);
          bb_min[2] = std::min(bb_min[2], cv.z);
          bb_max[0] = std::max(bb_max[0], cv.x);
          bb_max[1] = std::max(bb_max[1], cv.y);
          bb_max[2] = std::max(bb_max[2], cv.z);
        }
      }
      fprintf(stderr,
              "NURBS %s order %d %d pts %d %d rational %d\n",
              name,
              ns->Order(0),
              ns->Order(1),
              ns->CVCount(0),
              ns->CVCount(1),
              int(ns->IsRational()));
      fprintf(stderr,
              "FACE_CV %d bbox %.6g %.6g %.6g %.6g %.6g %.6g\n",
              index,
              bb_min[0],
              bb_min[1],
              bb_min[2],
              bb_max[0],
              bb_max[1],
              bb_max[2]);
      fflush(stderr);
      const bool has_loop = brep->m_F[face_index].LoopCount() > 0;
      Object *ob = import_nurbs_surface(C,
                                        reports,
                                        ns,
                                        has_loop ? brep : nullptr,
                                        has_loop ? &brep->m_F[face_index] : nullptr,
                                        name);
      delete brep;
      brep = nullptr;
      ns = nullptr;
      if (ob == nullptr) {
        skipped++;
        continue;
      }
      /* Few knot spans are a circle or a fillet arc. 16 segments shows the arc.
       * Surfaces that already have many spans keep resolution 8. */
      {
        Curve *cu = id_cast<Curve *>(ob->data);
        Nurb *bnu = (cu != nullptr) ? static_cast<Nurb *>(cu->nurb.first()) : nullptr;
        if (bnu != nullptr) {
          const auto densify = [](const int pnts, const int order) -> short {
            const int spans = std::max(1, pnts - std::max(order, 2) + 1);
            return short((spans <= 8) ? 16 : 8);
          };
          bnu->resolu = densify(bnu->pntsu, bnu->orderu);
          bnu->resolv = densify(bnu->pntsv, bnu->orderv);
          /* A 16x16 grid turns a hole thinner than one cell into a triangle.
           * Give the smallest interior trim about 12 cells across its narrow side. */
          float min_feat = 1.0f;
                    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(bnu->trims)) {
            NurbTrim * nt = &nt_ref;
            if (nt->type != CU_TRIM_INTERIOR) {
              continue;
            }
            float umin = 1.0e9f, umax = -1.0e9f, vmin = 1.0e9f, vmax = -1.0e9f;
            int count = 0;
                        for (Nurb &tn_ref : listbase_typed<Nurb>(nt->nurb_list)) {
              Nurb * tn = &tn_ref;
              if (tn->bp == nullptr) {
                continue;
              }
              for (int k = 0; k < tn->pntsu; k++) {
                umin = std::min(umin, tn->bp[k].vec[0]);
                umax = std::max(umax, tn->bp[k].vec[0]);
                vmin = std::min(vmin, tn->bp[k].vec[1]);
                vmax = std::max(vmax, tn->bp[k].vec[1]);
                count++;
              }
            }
            if (count < 3) {
              continue;
            }
            const float feat = std::min(umax - umin, vmax - vmin);
            if (feat > 1.0e-5f) {
              min_feat = std::min(min_feat, feat);
            }
          }
          if (min_feat < 1.0f) {
            int need = int(std::ceil(12.0f / min_feat));
            if (need < 16) {
              need = 16;
            }
            if (need > 192) {
              need = 192;
            }
            if (bnu->resolu < need) {
              bnu->resolu = short(need);
            }
            if (bnu->resolv < need) {
              bnu->resolv = short(need);
            }
          }
          /* A fillet arc that occupies only a sliver of this face's UV is drawn with
           * the same grid as the whole face. Give that sliver about 8 cells, capped
           * so a large face does not become thousands of quads. */
          float min_arc = 1.0f;
                    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(bnu->trims)) {
            NurbTrim * nt = &nt_ref;
                        for (Nurb &tn_ref : listbase_typed<Nurb>(nt->nurb_list)) {
              Nurb * tn = &tn_ref;
              if (tn->bp == nullptr || tn->pntsu < 3 || tn->orderu < 3) {
                continue;
              }
              bool curved = tn->orderu >= 3;
              float umin = 1.0e9f, umax = -1.0e9f, vmin = 1.0e9f, vmax = -1.0e9f;
              for (int k = 0; k < tn->pntsu; k++) {
                if (std::abs(tn->bp[k].vec[3] - 1.0f) > 1.0e-4f) {
                  curved = true;
                }
                umin = std::min(umin, tn->bp[k].vec[0]);
                umax = std::max(umax, tn->bp[k].vec[0]);
                vmin = std::min(vmin, tn->bp[k].vec[1]);
                vmax = std::max(vmax, tn->bp[k].vec[1]);
              }
              if (!curved) {
                continue;
              }
              const float span = std::max(umax - umin, vmax - vmin);
              if (span > 1.0e-5f) {
                min_arc = std::min(min_arc, span);
              }
            }
          }
          if (min_arc < 1.0f) {
            int need = int(std::ceil(8.0f / min_arc));
            if (need < 8) {
              need = 8;
            }
            if (need > 192) {
              need = 192;
            }
            if (bnu->resolu < need) {
              bnu->resolu = short(need);
            }
            if (bnu->resolv < need) {
              bnu->resolv = short(need);
            }
          }
          const auto arc_resol = [](const int pnts, const int order, const short current) -> short {
            if (order != 3 || pnts < 3) {
              return current;
            }
            const int spans = std::max(1, pnts - order + 1);
            const int need = std::max(8, (8 + spans - 1) / spans);
            return short(std::max(int(current), std::min(need, 32)));
          };
          bnu->resolu = arc_resol(bnu->pntsu, bnu->orderu, bnu->resolu);
          bnu->resolv = arc_resol(bnu->pntsv, bnu->orderv, bnu->resolv);
          cu->resolu = bnu->resolu;
          cu->resolv = bnu->resolv;
                    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(bnu->trims)) {
            NurbTrim * nt = &nt_ref;
                        for (Nurb &tn_ref : listbase_typed<Nurb>(nt->nurb_list)) {
              Nurb * tn = &tn_ref;
              if (tn->pntsu <= 12) {
                tn->resolu = 16;
              }
            }
          }
        }
      }
      rhino_import_adopt(session, ob, nullptr, kind);
      created++;
      fprintf(stderr, "FACE_OK %d created=%d\n", index, created);
      fflush(stderr);
    }
    catch (const Standard_Failure &err) {
      if (brep != nullptr) {
        delete brep;
      }
      else if (!brep_owns_surface) {
        delete ns;
      }
      note_face_skip("face", failure_message(err));
      skipped++;
    }
    catch (...) {
      if (brep != nullptr) {
        delete brep;
      }
      else if (!brep_owns_surface) {
        delete ns;
      }
      note_face_skip("face", "unknown exception");
      skipped++;
    }
  }
  if (skipped > 0) {
    BKE_reportf(reports, RPT_WARNING, "跳过了 %d 张不能转成 NURBS 的面", skipped);
  }
  report_face_skips();
  fprintf(stderr, "IMPORT_FACES created=%d skipped=%d\n", created, skipped);
  fprintf(stderr,
          "ARC_CONVERT curves=%d short_nonrational=%d surfaces=%d\n",
          g_arc_curves,
          g_arc_short,
          g_arc_surfs);
  fflush(stderr);
  return created;
}

int import_free_curves(bContext *C,
                       ReportList *reports,
                       RhinoImport *session,
                       const TopoDS_Shape &shape,
                       const char *stem)
{
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> used;
  for (TopExp_Explorer faces(shape, TopAbs_FACE); faces.More(); faces.Next()) {
    for (TopExp_Explorer edges(faces.Current(), TopAbs_EDGE); edges.More(); edges.Next()) {
      used.Add(edges.Current());
    }
  }
  int created = 0;
  int skipped = 0;
  int index = 0;
  for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next()) {
    ON_NurbsCurve *crv = nullptr;
    try {
      const TopoDS_Edge edge = TopoDS::Edge(it.Current());
      if (used.Contains(edge) || BRep_Tool::Degenerated(edge)) {
        continue;
      }
      double f = 0.0, l = 0.0;
      Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, f, l);
      if (curve.IsNull() || l <= f) {
        continue;
      }
      Handle(Geom_TrimmedCurve) trimmed = new Geom_TrimmedCurve(curve, f, l, true);
      crv = on_curve_from_bspline(
          curve_to_bspline(trimmed, edge.Orientation() == TopAbs_REVERSED));
      if (crv == nullptr) {
        skipped++;
        continue;
      }
      char name[64];
      BLI_snprintf(name, sizeof(name), "%s_curve_%d", stem, index++);
      Object *ob = import_nurbs_curve(C, reports, crv, name);
      delete crv;
      crv = nullptr;
      if (ob == nullptr) {
        skipped++;
        continue;
      }
      rhino_import_adopt(session, ob, nullptr, "step");
      created++;
    }
    catch (const Standard_Failure &) {
      delete crv;
      skipped++;
    }
    catch (...) {
      delete crv;
      skipped++;
    }
  }
  if (skipped > 0) {
    BKE_reportf(reports, RPT_WARNING, "跳过了 %d 条不能转成 NURBS 的曲线", skipped);
  }
  return created;
}

bool read_cad_shape(const char *filepath,
                    ReportList *reports,
                    TopoDS_Shape &r_shape,
                    const double scale_length)
{
  prepare_resources();
  if (is_step_path(filepath)) {
    DESTEP_Parameters params;
    params.ReadBSplineContinuity = DESTEP_Parameters::ReadMode_BSplineContinuity_C0;
    params.ReadPrecisionMode = DESTEP_Parameters::ReadMode_Precision_File;
    params.ReadSameParamMode = true;
    STEPControl_Reader reader;
    const IFSelect_ReturnStatus status = reader.ReadFile(filepath, params);
    if (status != IFSelect_RetDone) {
      BKE_reportf(reports, RPT_ERROR, "读 STEP 失败: %s", filepath);
      return false;
    }
    /* Millimeters per Blender unit. Transfer then yields scene units. */
    reader.SetSystemLengthUnit(scale_length * MM_PER_METER);
    set_import_to_blender(reader.SystemLengthUnit(), scale_length);
    if (reader.TransferRoots() <= 0) {
      BKE_reportf(reports, RPT_ERROR, "STEP 里没有可转换的形状: %s", filepath);
      return false;
    }
    r_shape = reader.OneShape();
    return !r_shape.IsNull();
  }
  if (is_iges_path(filepath)) {
    /* The cascade-unit static is a named enum. GlobalSection::Init copies it
     * through PrepareForTransfer, so an arbitrary scale_length does not survive
     * inside OCCT. "M" asks for meters; the residual below is applied once. */
    IGESControl_Controller::Init();
    Interface_Static::SetCVal("xstep.cascade.unit", "M");
    IGESControl_Reader reader;
    reader.SetReadVisible(false);
    Interface_Static::SetIVal("read.iges.bspline.continuity", 0);
    const IFSelect_ReturnStatus status = reader.ReadFile(filepath);
    if (status != IFSelect_RetDone) {
      BKE_reportf(reports, RPT_ERROR, "读 IGES 失败: %s", filepath);
      return false;
    }
    const Handle(IGESData_IGESModel) model = reader.IGESModel();
    const double cascade_mm = model.IsNull() ? 1.0 : model->GlobalSection().CascadeUnit();
    set_import_to_blender(cascade_mm, scale_length);
    if (reader.TransferRoots() <= 0) {
      BKE_reportf(reports, RPT_ERROR, "IGES 里没有可转换的形状: %s", filepath);
      return false;
    }
    r_shape = reader.OneShape();
    return !r_shape.IsNull();
  }
  BKE_report(reports, RPT_ERROR, "扩展名必须是 .stp、.step、.igs 或 .iges");
  return false;
}

bool compress_knots(const float *knots, const int count, const int degree, KnotSpan &r_span)
{
  r_span.value.clear();
  r_span.mult.clear();
  if (knots == nullptr || count < 2 || degree < 1) {
    return false;
  }
  const double tol = 1.0e-7;
  for (int i = 0; i < count; i++) {
    const double value = double(knots[i]);
    if (r_span.value.empty() || std::abs(value - r_span.value.back()) > tol) {
      r_span.value.push_back(value);
      r_span.mult.push_back(1);
    }
    else {
      r_span.mult.back()++;
    }
  }
  int sum = 0;
  for (int i = 0; i < int(r_span.mult.size()); i++) {
    const bool end = (i == 0 || i + 1 == int(r_span.mult.size()));
    const int limit = degree + (end ? 1 : 0);
    if (r_span.mult[i] < 1 || r_span.mult[i] > limit) {
      return false;
    }
    if (i > 0 && !(r_span.value[i] > r_span.value[i - 1])) {
      return false;
    }
    sum += r_span.mult[i];
  }
  return sum == count && int(r_span.value.size()) >= 2;
}

struct CvRow {
  std::vector<gp_Pnt> pnt;
  std::vector<gp_Pnt2d> uv;
  std::vector<double> weight;
  bool rational = false;
  bool is_2d = false;
};

void push_cv(CvRow &row, const double x, const double y, const double z, double w, const bool as_2d)
{
  if (!(w > 1.0e-12)) {
    w = 1.0;
  }
  if (std::abs(w - 1.0) > 1.0e-6) {
    row.rational = true;
  }
  row.weight.push_back(w);
  row.is_2d = as_2d;
  if (as_2d) {
    row.uv.push_back(gp_Pnt2d(x, y));
  }
  else {
    row.pnt.push_back(gp_Pnt(x, y, z));
  }
}

bool row_from_curve(const Nurb *nu,
                    const blender::float4x4 *xform,
                    const double u0,
                    const double u1,
                    const double v0,
                    const double v1,
                    const bool uv_space,
                    CvRow &r_row,
                    KnotSpan &r_knots)
{
  if (nu == nullptr || nu->type != CU_NURBS || nu->bp == nullptr || nu->pntsu < 2 || nu->orderu < 2 ||
      nu->knotsu == nullptr)
  {
    return false;
  }
  const int degree = int(nu->orderu) - 1;
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const int extra = cyclic ? degree : 0;
  const int knot_count = KNOTSU(nu);
  if (!compress_knots(nu->knotsu, knot_count, degree, r_knots)) {
    return false;
  }
  const int expected = (nu->pntsu + extra) + degree + 1;
  int sum = 0;
  for (int m : r_knots.mult) {
    sum += m;
  }
  if (sum != expected && knot_count != expected) {
    return false;
  }
  auto emit = [&](const int i) {
    const BPoint &bp = nu->bp[i];
    double x = bp.vec[0];
    double y = bp.vec[1];
    double z = bp.vec[2];
    if (uv_space) {
      x = u0 + x * (u1 - u0);
      y = v0 + y * (v1 - v0);
      z = 0.0;
    }
    else if (xform != nullptr) {
      const blender::float3 p = blender::math::transform_point(
          *xform, blender::float3(float(x), float(y), float(z)));
      x = double(p.x) * export_coord_scale;
      y = double(p.y) * export_coord_scale;
      z = double(p.z) * export_coord_scale;
    }
    else {
      x *= export_coord_scale;
      y *= export_coord_scale;
      z *= export_coord_scale;
    }
    push_cv(r_row, x, y, z, bp.vec[3], uv_space);
  };
  for (int i = 0; i < nu->pntsu; i++) {
    emit(i);
  }
  for (int i = 0; i < extra; i++) {
    emit(i);
  }
  const int poles = int(r_row.weight.size());
  return sum - degree - 1 == poles;
}

Handle(Geom_BSplineCurve) make_curve_3d(const CvRow &row, const KnotSpan &knots, const int degree)
{
  const int n = int(row.pnt.size());
  const int k = int(knots.value.size());
  NCollection_Array1<gp_Pnt> poles(1, n);
  NCollection_Array1<double> weights(1, n);
  NCollection_Array1<double> uknots(1, k);
  NCollection_Array1<int> mults(1, k);
  for (int i = 0; i < n; i++) {
    poles.SetValue(i + 1, row.pnt[i]);
    weights.SetValue(i + 1, row.weight[i]);
  }
  for (int i = 0; i < k; i++) {
    uknots.SetValue(i + 1, knots.value[i]);
    mults.SetValue(i + 1, knots.mult[i]);
  }
  if (degree > Geom_BSplineCurve::MaxDegree()) {
    return nullptr;
  }
  if (row.rational) {
    return new Geom_BSplineCurve(poles, weights, uknots, mults, degree, false);
  }
  return new Geom_BSplineCurve(poles, uknots, mults, degree, false);
}

Handle(Geom2d_BSplineCurve) make_curve_2d(const CvRow &row, const KnotSpan &knots, const int degree)
{
  const int n = int(row.uv.size());
  const int k = int(knots.value.size());
  NCollection_Array1<gp_Pnt2d> poles(1, n);
  NCollection_Array1<double> weights(1, n);
  NCollection_Array1<double> uknots(1, k);
  NCollection_Array1<int> mults(1, k);
  for (int i = 0; i < n; i++) {
    poles.SetValue(i + 1, row.uv[i]);
    weights.SetValue(i + 1, row.weight[i]);
  }
  for (int i = 0; i < k; i++) {
    uknots.SetValue(i + 1, knots.value[i]);
    mults.SetValue(i + 1, knots.mult[i]);
  }
  if (degree > Geom2d_BSplineCurve::MaxDegree()) {
    return nullptr;
  }
  if (row.rational) {
    return new Geom2d_BSplineCurve(poles, weights, uknots, mults, degree, false);
  }
  return new Geom2d_BSplineCurve(poles, uknots, mults, degree, false);
}

bool surface_domain(const Nurb *nu, double &u0, double &u1, double &v0, double &v1)
{
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    return false;
  }
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  u0 = nu->knotsu[nu->orderu - 1];
  u1 = cyc_u ? nu->knotsu[nu->pntsu + nu->orderu - 1] : nu->knotsu[nu->pntsu];
  v0 = nu->knotsv[nu->orderv - 1];
  v1 = cyc_v ? nu->knotsv[nu->pntsv + nu->orderv - 1] : nu->knotsv[nu->pntsv];
  return std::abs(u1 - u0) > 1.0e-12 && std::abs(v1 - v0) > 1.0e-12;
}

Handle(Geom_BSplineSurface) make_surface(const Nurb *nu, const blender::float4x4 &xform)
{
  if (nu->pntsv < 2 || nu->orderv < 2 || nu->knotsu == nullptr || nu->knotsv == nullptr) {
    return nullptr;
  }
  const int u_degree = int(nu->orderu) - 1;
  const int v_degree = int(nu->orderv) - 1;
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  const int u_extra = cyc_u ? u_degree : 0;
  const int v_extra = cyc_v ? v_degree : 0;
  const int u_count = nu->pntsu + u_extra;
  const int v_count = nu->pntsv + v_extra;
  KnotSpan u_knots, v_knots;
  if (!compress_knots(nu->knotsu, KNOTSU(nu), u_degree, u_knots) ||
      !compress_knots(nu->knotsv, KNOTSV(nu), v_degree, v_knots))
  {
    return nullptr;
  }
  int u_sum = 0, v_sum = 0;
  for (int m : u_knots.mult) {
    u_sum += m;
  }
  for (int m : v_knots.mult) {
    v_sum += m;
  }
  if (u_sum - u_degree - 1 != u_count || v_sum - v_degree - 1 != v_count) {
    return nullptr;
  }
  if (u_degree > Geom_BSplineSurface::MaxDegree() || v_degree > Geom_BSplineSurface::MaxDegree()) {
    return nullptr;
  }
  NCollection_Array2<gp_Pnt> poles(1, u_count, 1, v_count);
  NCollection_Array2<double> weights(1, u_count, 1, v_count);
  bool rational = false;
  for (int j = 0; j < v_count; j++) {
    const int src_j = (j < nu->pntsv) ? j : (j - nu->pntsv);
    for (int i = 0; i < u_count; i++) {
      const int src_i = (i < nu->pntsu) ? i : (i - nu->pntsu);
      const BPoint &bp = nu->bp[src_j * nu->pntsu + src_i];
      double w = bp.vec[3];
      if (!(w > 1.0e-12)) {
        w = 1.0;
      }
      if (std::abs(w - 1.0) > 1.0e-6) {
        rational = true;
      }
      const blender::float3 p = blender::math::transform_point(
          xform, blender::float3(bp.vec[0], bp.vec[1], bp.vec[2]));
      poles.SetValue(i + 1,
                     j + 1,
                     gp_Pnt(double(p.x) * export_coord_scale,
                            double(p.y) * export_coord_scale,
                            double(p.z) * export_coord_scale));
      weights.SetValue(i + 1, j + 1, w);
    }
  }
  NCollection_Array1<double> uk(1, int(u_knots.value.size()));
  NCollection_Array1<double> vk(1, int(v_knots.value.size()));
  NCollection_Array1<int> um(1, int(u_knots.mult.size()));
  NCollection_Array1<int> vm(1, int(v_knots.mult.size()));
  for (int i = 0; i < int(u_knots.value.size()); i++) {
    uk.SetValue(i + 1, u_knots.value[i]);
    um.SetValue(i + 1, u_knots.mult[i]);
  }
  for (int i = 0; i < int(v_knots.value.size()); i++) {
    vk.SetValue(i + 1, v_knots.value[i]);
    vm.SetValue(i + 1, v_knots.mult[i]);
  }
  if (rational) {
    return new Geom_BSplineSurface(poles, weights, uk, vk, um, vm, u_degree, v_degree, false, false);
  }
  return new Geom_BSplineSurface(poles, uk, vk, um, vm, u_degree, v_degree, false, false);
}

TopoDS_Wire wire_from_trim(const NurbTrim *trim,
                           const Handle(Geom_Surface) & surface,
                           const double u0,
                           const double u1,
                           const double v0,
                           const double v1)
{
  BRepBuilderAPI_MakeWire maker;
  std::vector<TopoDS_Edge> edges;
    for (const Nurb &nu_ref : listbase_typed<const Nurb>(trim->nurb_list)) {
    const Nurb * nu = &nu_ref;
    Nurb *owned = nullptr;
    const Nurb *src = nu;
    if (nu->knotsu == nullptr) {
      owned = BKE_nurb_duplicate(nu);
      BKE_nurb_knot_calc_u(owned);
      src = owned;
    }
    CvRow row;
    KnotSpan knots;
    const bool ok = row_from_curve(src, nullptr, u0, u1, v0, v1, true, row, knots);
    if (owned != nullptr) {
      BKE_nurb_free(owned);
    }
    if (!ok) {
      continue;
    }
    Handle(Geom2d_BSplineCurve) c2 = make_curve_2d(row, knots, int(nu->orderu) - 1);
    if (c2.IsNull()) {
      continue;
    }
    BRepBuilderAPI_MakeEdge edge(c2, surface);
    if (!edge.IsDone()) {
      continue;
    }
    edges.push_back(edge.Edge());
    maker.Add(edges.back());
  }
  if (edges.empty()) {
    return TopoDS_Wire();
  }
  TopoDS_Wire wire;
  if (maker.IsDone()) {
    wire = maker.Wire();
  }
  else {
    BRep_Builder builder;
    builder.MakeWire(wire);
    for (const TopoDS_Edge &edge : edges) {
      builder.Add(wire, edge);
    }
  }
  BRepBuilderAPI_MakeFace probe(surface, Precision::Confusion());
  if (probe.IsDone()) {
    Handle(ShapeFix_Wire) fixer = new ShapeFix_Wire(wire, probe.Face(), 1.0e-5);
    fixer->FixReorder();
    fixer->FixConnected(1.0e-4);
    fixer->FixClosed(1.0e-4);
    fixer->Perform();
    if (!fixer->Wire().IsNull()) {
      wire = fixer->Wire();
    }
  }
  return wire;
}

TopoDS_Face face_from_nurb(const Nurb *nu, const blender::float4x4 &xform, bool *r_trimmed)
{
  *r_trimmed = false;
  Nurb *owned = nullptr;
  const Nurb *src = nu;
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    owned = BKE_nurb_duplicate(nu);
    if (owned->knotsu == nullptr) {
      BKE_nurb_knot_calc_u(owned);
    }
    if (owned->knotsv == nullptr) {
      BKE_nurb_knot_calc_v(owned);
    }
    src = owned;
  }
  Handle(Geom_BSplineSurface) surface = make_surface(src, xform);
  if (surface.IsNull()) {
    if (owned != nullptr) {
      BKE_nurb_free(owned);
    }
    return TopoDS_Face();
  }
  double u0 = 0.0, u1 = 1.0, v0 = 0.0, v1 = 1.0;
  const bool domain = surface_domain(src, u0, u1, v0, v1);
  std::vector<TopoDS_Wire> outers, holes, islands;
  if (domain) {
    /* Sheet loops are cached as trims flagged CU_TRIM_FROM_SHEET and travel with the face. */
        for (const NurbTrim &trim_ref : listbase_typed<const NurbTrim>(src->trims)) {
      const NurbTrim * trim = &trim_ref;
      TopoDS_Wire wire = wire_from_trim(trim, surface, u0, u1, v0, v1);
      if (wire.IsNull()) {
        continue;
      }
      if (trim->type == CU_TRIM_INTERIOR) {
        holes.push_back(wire);
      }
      else if (trim->type == CU_TRIM_ISLAND) {
        islands.push_back(wire);
      }
      else {
        outers.push_back(wire);
      }
    }
  }
  TopoDS_Face face;
  if (outers.empty() && islands.empty()) {
    BRepBuilderAPI_MakeFace maker(surface, Precision::Confusion());
    if (!maker.IsDone()) {
      if (owned != nullptr) {
        BKE_nurb_free(owned);
      }
      return TopoDS_Face();
    }
    face = maker.Face();
    for (const TopoDS_Wire &hole : holes) {
      BRepBuilderAPI_MakeFace add(face);
      add.Add(hole);
      if (add.IsDone()) {
        face = add.Face();
        *r_trimmed = true;
      }
    }
  }
  else {
    const TopoDS_Wire &outer = outers.empty() ? islands.front() : outers.front();
    BRepBuilderAPI_MakeFace maker(surface, outer, true);
    if (!maker.IsDone()) {
      if (owned != nullptr) {
        BKE_nurb_free(owned);
      }
      return TopoDS_Face();
    }
    face = maker.Face();
    *r_trimmed = true;
    if (!outers.empty()) {
      for (const TopoDS_Wire &hole : holes) {
        BRepBuilderAPI_MakeFace add(face);
        add.Add(hole);
        if (add.IsDone()) {
          face = add.Face();
        }
      }
    }
  }
  if (!face.IsNull() && *r_trimmed) {
    Handle(ShapeFix_Face) fixer = new ShapeFix_Face(face);
    fixer->Perform();
    if (!fixer->Face().IsNull()) {
      face = fixer->Face();
    }
  }
  if (owned != nullptr) {
    BKE_nurb_free(owned);
  }
  return face;
}

bool point_on_surface(const TopoDS_Face &face, const gp_Pnt &point, const double tol)
{
  Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull()) {
    return false;
  }
  try {
    GeomAPI_ProjectPointOnSurf proj(point, surf);
    return proj.IsDone() && proj.NbPoints() >= 1 && proj.LowerDistance() <= tol;
  }
  catch (...) {
    return false;
  }
}

bool point_inside_face(const TopoDS_Face &face, const gp_Pnt &point, const double tol)
{
  Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull()) {
    return false;
  }
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  if (!(u1 > u0 && v1 > v0)) {
    return false;
  }
  const double pad_u = 0.02 * (u1 - u0);
  const double pad_v = 0.02 * (v1 - v0);
  try {
    GeomAPI_ProjectPointOnSurf proj(
        point, surf, u0 - pad_u, u1 + pad_u, v0 - pad_v, v1 + pad_v, tol);
    if (!proj.IsDone() || proj.NbPoints() < 1 || proj.LowerDistance() > tol) {
      return false;
    }
    double u = 0.0, v = 0.0;
    proj.LowerDistanceParameters(u, v);
    BRepClass_FaceClassifier cls(face, gp_Pnt2d(u, v), 1.0e-7);
    return cls.State() == TopAbs_IN;
  }
  catch (...) {
    return false;
  }
}

bool face_sample_inside(const TopoDS_Face &face, gp_Pnt &point)
{
  double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull() || !(u1 > u0 && v1 > v0)) {
    return false;
  }
  const double samples[5] = {0.5, 0.25, 0.75, 0.35, 0.65};
  for (const double su : samples) {
    for (const double sv : samples) {
      const double u = u0 + (u1 - u0) * su;
      const double v = v0 + (v1 - v0) * sv;
      try {
        BRepClass_FaceClassifier cls(face, gp_Pnt2d(u, v), 1.0e-7);
        if (cls.State() != TopAbs_IN) {
          continue;
        }
        point = surf->Value(u, v);
        return true;
      }
      catch (...) {
      }
    }
  }
  return false;
}

/* AP242 files often carry the solid plus extra open shells (Fill/Split) of the
 * same faces. Those sheets sit on the solid and hide its trims. Keep the solid.
 * An open-shell face that does not lie on the solid is a real extra surface. */
TopoDS_Shape drop_sheets_on_solid(const TopoDS_Shape &shape)
{
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> solid_faces;
  int solids = 0;
  for (TopExp_Explorer solids_it(shape, TopAbs_SOLID); solids_it.More(); solids_it.Next()) {
    solids++;
    for (TopExp_Explorer faces(solids_it.Current(), TopAbs_FACE); faces.More(); faces.Next()) {
      solid_faces.Add(faces.Current());
    }
  }
  if (solids == 0 || solid_faces.Extent() == 0) {
    return shape;
  }
  std::vector<TopoDS_Face> solid_list;
  std::vector<gp_Pnt> solid_samples;
  std::vector<Bnd_Box> solid_boxes;
  solid_list.reserve(size_t(solid_faces.Extent()));
  solid_samples.reserve(size_t(solid_faces.Extent()));
  solid_boxes.reserve(size_t(solid_faces.Extent()));
  for (int i = 1; i <= solid_faces.Extent(); i++) {
    const TopoDS_Face face = TopoDS::Face(solid_faces.FindKey(i));
    gp_Pnt sample;
    if (!face_sample_inside(face, sample)) {
      continue;
    }
    solid_list.push_back(face);
    solid_samples.push_back(sample);
    Bnd_Box box;
    BRepBndLib::Add(face, box);
    solid_boxes.push_back(box);
  }
  BRep_Builder builder;
  TopoDS_Compound kept;
  builder.MakeCompound(kept);
  for (TopExp_Explorer solids_it(shape, TopAbs_SOLID); solids_it.More(); solids_it.Next()) {
    builder.Add(kept, solids_it.Current());
  }
  int dropped = 0;
  int kept_extra = 0;
  for (TopExp_Explorer faces(shape, TopAbs_FACE); faces.More(); faces.Next()) {
    if (solid_faces.Contains(faces.Current())) {
      continue;
    }
    const TopoDS_Face extra = TopoDS::Face(faces.Current());
    gp_Pnt sample;
    bool covered = false;
    if (face_sample_inside(extra, sample)) {
      Bnd_Box extra_box;
      BRepBndLib::Add(extra, extra_box);
      extra_box.Enlarge(1.0e-4);
      for (size_t i = 0; i < solid_list.size(); i++) {
        if (solid_boxes[i].IsOut(extra_box) && !point_inside_face(extra, solid_samples[i], 1.0e-5)) {
          continue;
        }
        /* Extra face sits in a solid trim, or it is a larger sheet of the same
         * surface covering that trim (its own sample can fall outside the trim). */
        if (point_inside_face(solid_list[i], sample, 1.0e-5) ||
            (point_inside_face(extra, solid_samples[i], 1.0e-5) &&
             point_on_surface(solid_list[i], sample, 1.0e-5)))
        {
          covered = true;
          break;
        }
      }
    }
    if (covered) {
      dropped++;
      continue;
    }
    builder.Add(kept, extra);
    kept_extra++;
  }
  fprintf(stderr, "SKIP_SHEET dropped %d kept_extra %d solids %d\n", dropped, kept_extra, solids);
  fflush(stderr);
  return kept;
}

}  // namespace

int occt_import_cad(bContext *C, ReportList *reports, const char *filepath)
{
  const double scale_length = scene_scale_length(CTX_data_scene(C));
  ResetDouble reset_import(import_to_blender);
  TopoDS_Shape shape;
  if (!read_cad_shape(filepath, reports, shape, scale_length)) {
    return 0;
  }
  shape = drop_sheets_on_solid(shape);
  char stem[64];
  file_stem(filepath, stem, sizeof(stem));
  RhinoImport *session = rhino_import_session_begin(C, reports, nullptr);
  const int surfaces = import_faces(
      C, reports, session, shape, stem, is_iges_path(filepath) ? "iges" : "step");
  const int curves = import_free_curves(C, reports, session, shape, stem);
  rhino_import_session_end(session);
  DEG_relations_tag_update(CTX_data_main(C));
  if (surfaces == 0 && curves == 0) {
    BKE_reportf(reports, RPT_ERROR, "没有从 %s 转出 NURBS", filepath);
    return 0;
  }
  BKE_reportf(reports, RPT_INFO, "导入了 %d 个 NURBS 曲面、%d 条曲线", surfaces, curves);
  return surfaces + curves;
}

int occt_export_cad(bContext *C, ReportList *reports, const char *filepath)
{
  if (!is_step_path(filepath) && !is_iges_path(filepath)) {
    BKE_report(reports, RPT_ERROR, "扩展名必须是 .stp、.step、.igs 或 .iges");
    return 0;
  }
  prepare_resources();
  const double scale_length = scene_scale_length(CTX_data_scene(C));
  ResetDouble reset_export(export_coord_scale);
  /* IGESControl_Writer("M") divides 3D coordinates by 1000 because its
   * global section cascade unit stays 1 mm. Premultiply so the file numbers
   * are still meters. STEP writes the meter numbers unchanged. */
  export_coord_scale = scale_length * (is_iges_path(filepath) ? MM_PER_METER : 1.0);
  BRep_Builder builder;
  TopoDS_Compound compound;
  builder.MakeCompound(compound);
  int written = 0;
  int skipped = 0;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (!ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF)) {
      continue;
    }
    const Curve *cu = id_cast<const Curve *>(ob->data);
    const blender::float4x4 &xform = ob->object_to_world();
        for (const Nurb &nu_ref : listbase_typed<const Nurb>(cu->nurb)) {
      const Nurb * nu = &nu_ref;
      if (nu->type != CU_NURBS || nu->bp == nullptr) {
        skipped++;
        continue;
      }
      if (ob->type == OB_SURF && nu->pntsv > 1) {
        bool trimmed = false;
        TopoDS_Face face = face_from_nurb(nu, xform, &trimmed);
        if (face.IsNull()) {
          skipped++;
          continue;
        }
        builder.Add(compound, face);
        if (trimmed) {
          /* Islands after the first exterior are separate faces on the same surface. */
          Nurb *owned = nullptr;
          const Nurb *src = nu;
          if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
            owned = BKE_nurb_duplicate(nu);
            if (owned->knotsu == nullptr) {
              BKE_nurb_knot_calc_u(owned);
            }
            if (owned->knotsv == nullptr) {
              BKE_nurb_knot_calc_v(owned);
            }
            src = owned;
          }
          Handle(Geom_BSplineSurface) surface = make_surface(src, xform);
          double u0, u1, v0, v1;
          bool first_outer = true;
          if (!surface.IsNull() && surface_domain(src, u0, u1, v0, v1)) {
                        for (const NurbTrim &trim_ref : listbase_typed<const NurbTrim>(src->trims)) {
              const NurbTrim * trim = &trim_ref;
              if (trim->type != CU_TRIM_ISLAND && trim->type != CU_TRIM_EXTERIOR) {
                continue;
              }
              if (trim->type == CU_TRIM_EXTERIOR && first_outer) {
                first_outer = false;
                continue;
              }
              if (trim->type == CU_TRIM_EXTERIOR) {
                first_outer = false;
              }
              TopoDS_Wire wire = wire_from_trim(trim, surface, u0, u1, v0, v1);
              if (wire.IsNull()) {
                continue;
              }
              BRepBuilderAPI_MakeFace extra(surface, wire, true);
              if (extra.IsDone()) {
                builder.Add(compound, extra.Face());
                written++;
              }
            }
          }
          if (owned != nullptr) {
            BKE_nurb_free(owned);
          }
        }
        written++;
        continue;
      }
      Nurb *owned = nullptr;
      const Nurb *src = nu;
      if (nu->knotsu == nullptr) {
        owned = BKE_nurb_duplicate(nu);
        BKE_nurb_knot_calc_u(owned);
        src = owned;
      }
      CvRow row;
      KnotSpan knots;
      const bool ok = row_from_curve(src, &xform, 0.0, 1.0, 0.0, 1.0, false, row, knots);
      Handle(Geom_BSplineCurve) curve = ok ? make_curve_3d(row, knots, int(src->orderu) - 1) :
                                             nullptr;
      if (owned != nullptr) {
        BKE_nurb_free(owned);
      }
      if (curve.IsNull()) {
        skipped++;
        continue;
      }
      BRepBuilderAPI_MakeEdge edge(curve);
      if (!edge.IsDone()) {
        skipped++;
        continue;
      }
      builder.Add(compound, edge.Edge());
      written++;
    }
  }
  CTX_DATA_END;
  if (written == 0) {
    BKE_report(reports, RPT_ERROR, "没有选中可导出的 NURBS 曲线或曲面");
    return 0;
  }
  IFSelect_ReturnStatus status = IFSelect_RetError;
  if (is_iges_path(filepath)) {
    IGESControl_Writer writer("M", 1);
    if (!writer.AddShape(compound)) {
      BKE_report(reports, RPT_ERROR, "IGES 写入形状失败");
      return 0;
    }
    writer.ComputeModel();
    status = writer.Write(filepath) ? IFSelect_RetDone : IFSelect_RetError;
  }
  else {
    DESTEP_Parameters params;
    params.WriteSchema = DESTEP_Parameters::WriteMode_StepSchema_AP242DIS;
    params.WriteUnit = UnitsMethods_LengthUnit_Meter;
    params.WriteSurfaceCurMode = true;
    params.WriteModelType = STEPControl_AsIs;
    STEPControl_Writer writer;
    const Handle(StepData_StepModel) step_model = writer.Model();
    if (!step_model.IsNull()) {
      /* Geometry above is already meters, so do not scale it again. */
      step_model->SetLocalLengthUnit(MM_PER_METER);
    }
    status = writer.Transfer(compound, STEPControl_AsIs, params);
    if (status == IFSelect_RetDone) {
      status = writer.Write(filepath);
    }
  }
  if (status != IFSelect_RetDone) {
    BKE_reportf(reports, RPT_ERROR, "写出失败: %s", filepath);
    return 0;
  }
  if (skipped > 0) {
    BKE_reportf(reports, RPT_WARNING, "跳过了 %d 段不是 NURBS 或节点不合法的样条", skipped);
  }
  BKE_reportf(reports, RPT_INFO, "导出了 %d 个 NURBS 形状", written);
  return written;
}
}  // namespace blender
