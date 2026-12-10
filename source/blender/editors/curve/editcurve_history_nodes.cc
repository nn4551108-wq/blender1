/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Construction history to a node tree in one go (M4 of GN1 in memo/geometry_nodes_port_plan.md,
 * §3.4). The steps that build a sheet body become a chain of sheet nodes in a geometry nodes
 * modifier on the body's own object. The object keeps no body of its own, since its first step
 * builds it; the history moves to a hidden copy of the object. A replay says what the steps
 * give, and the evaluated tree has to give the same, or everything is put back as it was.
 *
 * Tools of a Boolean stay objects of their own, with their own history: the tree reads their
 * bodies. Converted (GN1, GN7): sketch features, pulls, Booleans, fillets of constant radius,
 * offsets, drafts, shells, geometric face deletions, mirrors of the body itself, wraps, rings
 * and imprints. A step's expression becomes a driver on its socket; a dimension with a name, an
 * input of the group, on the modifier. A sketch with named dimensions comes through a Sketch node
 * whose dimensions are inputs of the group too (GN9). When the tree does not give what the replay
 * gives, a bisection says the first step where they part.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_modifier_types.h"
#include "DNA_node_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_text_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_set.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_geometry_set.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_main_invariants.hh"
#include "BKE_modifier.hh"
#include "BKE_node.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_sheet_kernel.hh"
#include "BKE_sketch.hh"

#include "BLT_translation.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"

#include "ED_curve.hh"
#include "ED_object.hh"

#include "MOD_nodes.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "GEO_sheet.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_op.hh"
#include "GEO_sheet_surface.hh"

#include "BKE_fcurve.hh"
#include "BKE_fcurve_driver.h"
#include "BKE_text.h"

#include "DNA_anim_types.h"

#include "ED_keyframing.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_prototypes.hh"

#include "curve_intern.hh"

namespace blender {

/* -------------------------------------------------------------------- */
/** \name Sameness of two bodies
 * \{ */

/** What a converted body is checked by (§3.4): its counts, its exact volume, its tag rows. */
struct BodyRecord {
  int faces = 0;
  int loops = 0;
  int edges = 0;
  int verts = 0;
  double volume = 0.0;
  bool has_bounds = false;
  float3 bounds_min = float3(0.0f);
  float3 bounds_max = float3(0.0f);
  /** Each row without its element ids, which a body built another way numbers otherwise. */
  Vector<std::array<int, 10>> tags;
};

static BodyRecord body_record(const Curve &cu,
                              const float4x4 &to_world,
                              const int generation_step = 0)
{
  if (BLI_listbase_is_empty(&cu.sheet_faces) && !BLI_listbase_is_empty(&cu.nurb)) {
    Curve *copy = sheet_surface_body_copy(cu, to_world, generation_step);
    if (!BLI_listbase_is_empty(&copy->sheet_faces)) {
      const BodyRecord record = body_record(*copy, to_world);
      BKE_id_free(nullptr, copy);
      return record;
    }
    BKE_id_free(nullptr, copy);
  }
  BodyRecord r;
  r.faces = BLI_listbase_count(&cu.sheet_faces);
  r.loops = BLI_listbase_count(&cu.sheet_loops);
  r.edges = BLI_listbase_count(&cu.sheet_edges);
  r.verts = BLI_listbase_count(&cu.sheet_verts);
  for (const CurveSheetVertex &vertex : cu.sheet_verts) {
    const float3 point = math::transform_point(
        to_world, float3(float(vertex.p[0]), float(vertex.p[1]), float(vertex.p[2])));
    if (!r.has_bounds) {
      r.bounds_min = r.bounds_max = point;
      r.has_bounds = true;
    }
    else {
      r.bounds_min = math::min(r.bounds_min, point);
      r.bounds_max = math::max(r.bounds_max, point);
    }
  }
  /* The mass is measured on a copy: the curve may be evaluated data. */
  Curve *copy = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &cu.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  EdSheetMass mass;
  if (copy != nullptr && ED_curve_sheet_mass(copy, &mass)) {
    r.volume = std::abs(mass.volume) * std::abs(double(math::determinant(to_world)));
  }
  if (copy != nullptr) {
    BKE_id_free(nullptr, copy);
  }
  for (const CurveSheetTag &t : listbase_typed<CurveSheetTag>(cu.sheet_tags)) {
    r.tags.append({t.elem_kind,
                   t.role,
                   t.step_id,
                   t.source_kind,
                   t.source_key,
                   t.sub_depth,
                   t.sub_path[0],
                   t.sub_path[1],
                   t.sub_path[2],
                   t.sub_path[3]});
  }
  std::sort(r.tags.begin(), r.tags.end());
  return r;
}

static std::string format_str(const char *fmt, ...) ATTR_PRINTF_FORMAT(1, 2);
static std::string format_str(const char *fmt, ...)
{
  char buf[512];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  return buf;
}

/**
 * Whether `b` is the body `a` is, as the gate counts it: the same counts, the volume within a
 * relative 1e-4 and, with `tags`, the same tag rows. `r_why` says the first difference.
 */
static bool body_same(const BodyRecord &a,
                      const BodyRecord &b,
                      const bool tags,
                      std::string &r_why)
{
  if (a.faces != b.faces || a.loops != b.loops || a.edges != b.edges || a.verts != b.verts) {
    r_why = format_str("faces %d and %d, loops %d and %d, edges %d and %d, vertices %d and %d",
                       a.faces,
                       b.faces,
                       a.loops,
                       b.loops,
                       a.edges,
                       b.edges,
                       a.verts,
                       b.verts);
    return false;
  }
  if (std::abs(a.volume - b.volume) > 1.0e-4 * std::max(std::abs(a.volume), std::abs(b.volume))) {
    r_why = format_str("volume %.6g and %.6g", a.volume, b.volume);
    return false;
  }
  if (a.has_bounds != b.has_bounds) {
    r_why = "world-space geometry bounds are missing";
    return false;
  }
  if (a.has_bounds) {
    const float size = std::max(math::length(a.bounds_max - a.bounds_min),
                                math::length(b.bounds_max - b.bounds_min));
    const float tolerance = std::max(1e-7f, size * 1e-4f);
    const float minimum_error = math::distance(a.bounds_min, b.bounds_min);
    const float maximum_error = math::distance(a.bounds_max, b.bounds_max);
    if (!std::isfinite(minimum_error) || !std::isfinite(maximum_error) ||
        minimum_error > tolerance || maximum_error > tolerance)
    {
      r_why = format_str("world-space bounds differ by %.6g (tolerance %.6g)",
                         std::max(minimum_error, maximum_error),
                         tolerance);
      return false;
    }
  }
  if (tags && a.tags != b.tags) {
    int same = 0;
    for (const int i : IndexRange(std::min(a.tags.size(), b.tags.size()))) {
      same += a.tags[i] == b.tags[i] ? 1 : 0;
    }
    r_why = format_str(
        "%d and %d tag rows, %d of them the same", int(a.tags.size()), int(b.tags.size()), same);
    return false;
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The steps of a body
 * \{ */

struct HistEntry {
  /** The curve the step is kept on. */
  Curve *cu;
  CurveHistStep *step;
};

/** The steps whose result is `ob`, wherever they are kept, in the order a replay runs them. */
static Vector<HistEntry> body_steps(Main *bmain, const Object *ob)
{
  Vector<HistEntry> steps;
  for (Curve &cu : listbase_typed<Curve>(bmain->curves)) {
    /* As the replay: the curve of a deleted object stays until the file is saved again. */
    if (ID_REAL_USERS(&cu.id) <= 0) {
      continue;
    }
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu.hist_steps)) {
      if (step.out_surf == ob) {
        steps.append({&cu, &step});
      }
    }
  }
  std::stable_sort(steps.begin(), steps.end(), [](const HistEntry &a, const HistEntry &b) {
    return a.step->step_id < b.step->step_id;
  });
  return steps;
}

static const char *step_kind_name(const int type)
{
  switch (type) {
    case CU_HIST_BOOLEAN:
      return "Surface Boolean";
    case CU_HIST_FILLET:
      return "Surface Fillet";
    case CU_HIST_SHEET_PATCH:
      return "Sheet Patch";
    case CU_HIST_SHEET_STONES:
      return "Stones";
    case CU_HIST_SHEET_PRONG:
      return "Prongs";
    case CU_HIST_SHEET_BEZEL:
      return "Bezel";
    case CU_HIST_SHEET_ENGRAVE:
      return "Engrave";
    case CU_HIST_SHEET_FLOW:
      return "Flow";
    case CU_HIST_SHEET_DEFORM:
      return "Deform";
    case CU_HIST_SHEET_PILLOW:
      return "Pillow";
    case CU_HIST_SHEET_FADE:
      return "Fade";
    case CU_HIST_BIRAIL:
      return "Birail";
    case CU_HIST_TRIRAIL:
      return "Trirail";
    case CU_HIST_PIPE:
      return "Pipe";
    case CU_HIST_SQUARE:
      return "Square";
    case CU_HIST_XNURBS:
      return "XNurbs";
    case CU_HIST_CONSTRAINED:
      return "Constrained";
    case CU_HIST_CORNER_PATCH:
      return "CornerPatch";
    case CU_HIST_CENTER_FILL:
      return "CenterFill";
    case CU_HIST_OFFSET_SURFACE:
      return "OffsetSurface";
    case CU_HIST_FIT_MESH:
      return "FitMesh";
    case CU_HIST_PLANAR_CURVES:
      return "Planar Curves";
    case CU_HIST_SHEET_GEM:
      return "Gem";
    case CU_HIST_TPMS_RECONSTRUCT:
      return "TPMS";
    case CU_HIST_LOFT:
      return "Loft";
    case CU_HIST_SWEEP:
      return "Sweep";
    case CU_HIST_EXTRUDE:
      return "Extrude Curve";
    case CU_HIST_REVOLVE:
      return "Revolve";
    case CU_HIST_PATCH:
      return "Patch Fill";
    case CU_HIST_MATCH:
      return "Match";
    case CU_HIST_BLEND:
      return "Blend";
    case CU_HIST_FLANGE:
      return "Flange";
    case CU_HIST_HEM:
      return "Hem";
    case CU_HIST_SHEET_FEATURE:
      return "Sketch Feature";
    case CU_HIST_SHEET_PULL:
      return "Pull";
    case CU_HIST_SHEET_BOOLEAN:
      return "Boolean";
    case CU_HIST_SHEET_FILLET:
      return "Fillet";
    case CU_HIST_SHEET_OFFSET_FACE:
      return "Offset";
    case CU_HIST_SHEET_DRAFT:
      return "Draft";
    case CU_HIST_SHEET_THICKEN:
      return "Shell";
    case CU_HIST_SHEET_EXTEND:
      return "Extend";
    case CU_HIST_SHEET_TOPOLOGY:
      return "Topology Edit";
    case CU_HIST_SHEET_ARRAY:
      return "Body Array";
    case CU_HIST_SHEET_DELETE_FACE:
      return "Delete Face";
    case CU_HIST_SHEET_MIRROR:
      return "Mirror";
    case CU_HIST_SHEET_WRAP:
      return "Wrap";
    case CU_HIST_SHEET_RING:
      return "Ring";
    case CU_HIST_SHEET_IMPRINT:
      return "Imprint";
    case CU_HIST_SHEET_PLANAR:
      return "Planar";
  }
  return "Step";
}

/** The four dimensions a step may keep, with a name and an expression each. */
enum StepDim { DIM_RADIUS = 0, DIM_DEPTH = 1, DIM_ANGLE = 2, DIM_COUNT = 3 };

static const char *dim_expression(const CurveHistStep &step, const int dim)
{
  switch (dim) {
    case DIM_RADIUS:
      return step.expr_radius;
    case DIM_DEPTH:
      return step.expr_depth;
    case DIM_ANGLE:
      return step.expr_angle;
  }
  return step.expr_count;
}

static const char *dim_name(const CurveHistStep &step, const int dim)
{
  switch (dim) {
    case DIM_RADIUS:
      return step.name_radius;
    case DIM_DEPTH:
      return step.name_depth;
    case DIM_ANGLE:
      return step.name_angle;
  }
  return step.name_count;
}

/**
 * The input of the node for a step of `type` that the step's dimension `dim` sets, as the replay
 * of the step reads that dimension; null when no input does.
 */
static const char *dim_socket(const int type, const int dim)
{
  switch (type) {
    case CU_HIST_SHEET_STONES:
      return dim == DIM_RADIUS ? "Diameter" :
             dim == DIM_DEPTH  ? "Depth" :
             dim == DIM_ANGLE  ? "Gap" :
                                 "Count";
    case CU_HIST_SHEET_PRONG:
    case CU_HIST_SHEET_BEZEL:
      return dim == DIM_RADIUS                               ? "Height" :
             dim == DIM_DEPTH                                ? "Thickness" :
             dim == DIM_ANGLE && type == CU_HIST_SHEET_PRONG ? "Lean" :
             dim == DIM_COUNT && type == CU_HIST_SHEET_PRONG ? "Count" :
                                                               nullptr;
    case CU_HIST_SHEET_ENGRAVE:
      return dim == DIM_RADIUS ? "Depth" : nullptr;
    case CU_HIST_SHEET_EXTEND:
      return dim == DIM_RADIUS ? "Distance" : nullptr;
    case CU_HIST_SHEET_TOPOLOGY:
      return dim == DIM_RADIUS ? "Distance" : nullptr;
    case CU_HIST_MATCH:
      return dim == DIM_RADIUS ? "Tangent Scale" :
             dim == DIM_ANGLE  ? "Range Start" :
                                 (dim == DIM_DEPTH ? "Range End" : nullptr);
    case CU_HIST_BLEND:
      return dim == DIM_RADIUS ? "Tangent Scale" : (dim == DIM_COUNT ? "Count" : nullptr);
    case CU_HIST_PATCH:
    case CU_HIST_XNURBS:
    case CU_HIST_FIT_MESH:
    case CU_HIST_CORNER_PATCH:
    case CU_HIST_CENTER_FILL:
      return dim == DIM_RADIUS ? "Tangent Scale" : nullptr;
    case CU_HIST_SHEET_GEM:
      return dim == DIM_RADIUS ? "Diameter" : nullptr;
    case CU_HIST_TPMS_RECONSTRUCT:
      return dim == DIM_RADIUS ? "Tolerance" : nullptr;
    case CU_HIST_PIPE:
      return dim == DIM_RADIUS ? "Radius" : nullptr;
    case CU_HIST_OFFSET_SURFACE:
      return dim == DIM_RADIUS ? "Distance" : nullptr;
    case CU_HIST_EXTRUDE:
      return dim == DIM_DEPTH ? "Depth" : nullptr;
    case CU_HIST_REVOLVE:
      return dim == DIM_ANGLE ? "Angle" : nullptr;
    case CU_HIST_LOFT:
    case CU_HIST_SWEEP:
      return dim == DIM_ANGLE ? "Tangent Scale" :
                                (dim == DIM_COUNT && type == CU_HIST_LOFT ? "Count" : nullptr);
    case CU_HIST_FLANGE:
      return dim == DIM_RADIUS ? "Length" : (dim == DIM_ANGLE ? "Angle" : nullptr);
    case CU_HIST_HEM:
      return dim == DIM_RADIUS ? "Length" :
             dim == DIM_DEPTH  ? "Thickness" :
             dim == DIM_ANGLE  ? "Angle" :
                                 (dim == DIM_COUNT ? "Count" : nullptr);
    case CU_HIST_SHEET_FEATURE:
      return dim == DIM_DEPTH ? "Depth" : (dim == DIM_ANGLE ? "Draft" : nullptr);
    case CU_HIST_SHEET_PULL:
    case CU_HIST_SHEET_OFFSET_FACE:
      return dim == DIM_RADIUS ? "Distance" : nullptr;
    case CU_HIST_FILLET:
    case CU_HIST_SHEET_FILLET:
    case CU_HIST_SHEET_WRAP:
      return dim == DIM_RADIUS ? "Radius" : nullptr;
    case CU_HIST_SHEET_DRAFT:
      return dim == DIM_ANGLE ? "Angle" : nullptr;
    case CU_HIST_SHEET_THICKEN:
      return dim == DIM_DEPTH ? "Thickness" : nullptr;
    case CU_HIST_SHEET_RING:
      return dim == DIM_RADIUS ? "Inner Radius" : (dim == DIM_DEPTH ? "Thickness" : nullptr);
  }
  return nullptr;
}

/** A step that builds its body from nothing: its node takes no sheet in. */
static bool step_builds_body(const CurveHistStep &step)
{
  return (step.type == CU_HIST_SHEET_FEATURE && step.param_operation == 0) ||
         (step.type == CU_HIST_SHEET_MIRROR && step.param_operation == 0 && step.inputs.first() &&
          step.inputs.first()->ob != step.out_surf) ||
         ELEM(step.type, CU_HIST_SHEET_RING, CU_HIST_SHEET_PLANAR) ||
         sheet_surface_is_constructor(step.type);
}

/** A face deletion that names a feature: the feature's node is muted, it has none of its own. */
static bool step_deletes_feature(const CurveHistStep &step)
{
  return step.type == CU_HIST_SHEET_DELETE_FACE && step.param_count != 0;
}

/** Why `step` of `target` cannot become a node yet; null when it can. */
static const char *step_refusal(const CurveHistStep &step, const Object *target)
{
  if (step.type == CU_HIST_SHEET_ARRAY) {
    return "body arrays own multiple independent output objects";
  }
  for (const int dim : {DIM_RADIUS, DIM_DEPTH, DIM_ANGLE, DIM_COUNT}) {
    if (dim_expression(step, dim)[0] != '\0' && dim_socket(step.type, dim) == nullptr) {
      return "an expression drives a dimension the node has no input for";
    }
  }
  if (sheet_surface_is_constructor(step.type)) {
    if (BLI_listbase_is_empty(&step.inputs)) {
      return "its construction inputs are gone";
    }
    for (const CurveHistInput &input : step.inputs) {
      if (input.ob == nullptr || input.ob == target ||
          (input.ob->data == nullptr && input.ob->type != OB_EMPTY) ||
          !ELEM(input.ob->type, OB_SURF, OB_CURVES_LEGACY, OB_MESH, OB_EMPTY))
      {
        return "a construction input is gone or depends on its own output";
      }
    }
    return nullptr;
  }
  switch (step.type) {
    case CU_HIST_SHEET_STONES:
      return step.inputs.first() && step.inputs.first()->ob ? nullptr : "the stone path is gone";
    case CU_HIST_SHEET_PRONG:
    case CU_HIST_SHEET_BEZEL:
    case CU_HIST_SHEET_ENGRAVE:
      return nullptr;
    case CU_HIST_SHEET_PATCH:
    case CU_HIST_SHEET_PILLOW:
      return BLI_listbase_is_empty(&step.refs) ? "it names no boundary or face" : nullptr;
    case CU_HIST_SHEET_FLOW:
    case CU_HIST_SHEET_FADE:
      return BLI_listbase_is_empty(&step.refs) || BLI_listbase_is_empty(&step.inputs) ?
                 "its source or face is gone" :
                 nullptr;
    case CU_HIST_SHEET_FEATURE: {
      const CurveHistInput *in = step.inputs.first();
      if (in == nullptr || in->ob == nullptr || in->ob->data == nullptr ||
          !BKE_sketch_id_has(in->ob->data))
      {
        return "its sketch is gone";
      }
      if (BLI_listbase_is_empty(&step.regions)) {
        return "it was recorded without its sketch regions";
      }
      return nullptr;
    }
    case CU_HIST_SHEET_PULL:
      if (BLI_listbase_is_empty(&step.refs)) {
        return "it names no face";
      }
      return nullptr;
    case CU_HIST_SHEET_BOOLEAN:
      if (step.param_operation == 4 || (step.param_operation == 3 && step.param_profile != 0)) {
        return "finite Slice and Trim do not have a matching node yet";
      }
      if (BLI_listbase_is_empty(&step.inputs)) {
        return "it has no tool body";
      }
      for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
        if (in.role == ED_HIST_ROLE_SHEET_INSIDE) {
          continue;
        }
        if (in.ob == nullptr || in.ob == target || in.ob->type != OB_SURF ||
            in.ob->data == nullptr)
        {
          return "a tool body is gone";
        }
      }
      return nullptr;
    case CU_HIST_SHEET_FILLET: {
      if (BLI_listbase_is_empty(&step.refs)) {
        return "it names no edge";
      }
      return nullptr;
    }
    case CU_HIST_SHEET_OFFSET_FACE:
      return BLI_listbase_is_empty(&step.refs) ? "it names no face" : nullptr;
    case CU_HIST_SHEET_DRAFT:
      return BLI_listbase_count(&step.refs) < 2 ? "it names no neutral and drafted faces" :
                                                  nullptr;
    case CU_HIST_SHEET_THICKEN:
      return (step.param_operation == 1 && BLI_listbase_is_empty(&step.refs)) ?
                 "it names no face to open the shell at" :
                 nullptr;
    case CU_HIST_SHEET_DELETE_FACE:
      return (step.param_count == 0 && BLI_listbase_is_empty(&step.refs)) ? "it names no face" :
                                                                            nullptr;
    case CU_HIST_SHEET_MIRROR: {
      const CurveHistInput *in = step.inputs.first();
      return in == nullptr || in->ob == nullptr || in->ob->type != OB_SURF ?
                 "the body to mirror is gone" :
                 nullptr;
    }
    case CU_HIST_SHEET_WRAP:
    case CU_HIST_SHEET_RING:
      return nullptr;
    case CU_HIST_SHEET_IMPRINT: {
      if (step.flag & CU_HIST_IMPRINT_CURVE) {
        return "projected curve imprint does not have a matching node yet";
      }
      const CurveHistInput *in = step.inputs.first();
      if (in == nullptr || in->ob == nullptr || in->ob->data == nullptr ||
          !BKE_sketch_id_has(in->ob->data))
      {
        return "its sketch is gone";
      }
      return BLI_listbase_is_empty(&step.refs) ? "it names no face" : nullptr;
    }
    case CU_HIST_SHEET_PLANAR: {
      const CurveHistInput *in = step.inputs.first();
      if (in == nullptr || in->ob == nullptr || in->ob->data == nullptr ||
          !BKE_sketch_id_has(in->ob->data))
      {
        return "its sketch is gone";
      }
      return BLI_listbase_is_empty(&step.regions) ? "it was recorded without its sketch regions" :
                                                    nullptr;
    }
    case CU_HIST_SHEET_EXTEND:
      return BLI_listbase_is_empty(&step.refs) ? "it names no open edge" : nullptr;
    case CU_HIST_SHEET_TOPOLOGY:
      return BLI_listbase_is_empty(&step.refs) ?
                 "it names no face, edge or vertex" :
                 "local CurveSheet topology edits do not have a Geometry Nodes equivalent yet";
    case CU_HIST_SHEET_DEFORM:
      return "UVN surface deformation does not have a matching Geometry Nodes operation yet";
  }
  return "this kind of step is not converted yet";
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The tree
 * \{ */

static bNodeSocket &node_input(bNode &node, const UString name)
{
  return *bke::node_find_socket(node, SOCK_IN, name);
}

static void set_float(bNode &node, const UString name, const float value)
{
  node_input(node, name).default_value_typed<bNodeSocketValueFloat>()->value = value;
}

static void set_bool(bNode &node, const UString name, const bool value)
{
  node_input(node, name).default_value_typed<bNodeSocketValueBoolean>()->value = value;
}

static void set_int(bNode &node, const UString name, const int value)
{
  node_input(node, name).default_value_typed<bNodeSocketValueInt>()->value = value;
}

static void set_menu(bNode &node, const UString name, const int value)
{
  node_input(node, name).default_value_typed<bNodeSocketValueMenu>()->value = value;
}

static void set_vector(bNode &node, const UString name, const float3 &value)
{
  copy_v3_v3(node_input(node, name).default_value_typed<bNodeSocketValueVector>()->value, value);
}

static void set_object(bNode &node, const UString name, Object *ob)
{
  node_input(node, name).default_value_typed<bNodeSocketValueObject>()->value = ob;
  id_us_plus(&ob->id);
}

static bool storage_node(const bNode &node)
{
  return node.typeinfo != nullptr && node.typeinfo->storagename == "NodeGeometrySheet";
}

/** Copy the list `src` into `dst` of a node's storage. */
template<typename T> static void storage_list_set(ListBaseT<T> &dst, const ListBaseT<T> &src)
{
  BLI_freelistN(&dst);
  for (const T &item : listbase_typed<const T>(src)) {
    T *copy = MEM_callocN<T>(__func__);
    *copy = item;
    copy->next = nullptr;
    copy->prev = nullptr;
    BLI_addtail(&dst, copy);
  }
}

/** The storage of a sheet node: its step id, the elements and the regions of `step`. */
static void set_sheet_storage(bNode &node, const CurveHistStep &step)
{
  NodeGeometrySheet &storage = *static_cast<NodeGeometrySheet *>(node.storage);
  storage.step_id = step.step_id;
  storage_list_set(storage.refs, step.refs);
  storage_list_set(storage.regions, step.regions);
}

static void keep_construction(bNode &node, const CurveHistStep &step)
{
  NodeGeometrySheet &storage = *static_cast<NodeGeometrySheet *>(node.storage);
  CurveHistStep *kept = MEM_callocN<CurveHistStep>(__func__);
  *kept = step;
  kept->next = kept->prev = nullptr;
  kept->out_surf = nullptr;
  BLI_listbase_clear(&kept->inputs);
  BLI_listbase_clear(&kept->refs);
  BLI_listbase_clear(&kept->regions);
  storage_list_set(kept->inputs, step.inputs);
  storage_list_set(kept->regions, step.regions);
  storage_list_set(kept->refs, step.refs);
  for (CurveHistInput &input : kept->inputs) {
    input.ob = nullptr;
  }
  storage.construction = kept;
}

/** The numerical construction settings; object ownership stays with normal node sockets. */
static bNode *surface_step_node(
    bContext *C, Main *bmain, bNodeTree &tree, const CurveHistStep &step, const float x)
{
  const char *idname = nullptr;
  switch (step.type) {
    case CU_HIST_FILLET:
      idname = "GeometryNodeSheetSurfaceFillet";
      break;
    case CU_HIST_BOOLEAN:
      idname = "GeometryNodeSheetSurfaceBoolean";
      break;
    case CU_HIST_LOFT:
      idname = "GeometryNodeSheetLoft";
      break;
    case CU_HIST_SWEEP:
      idname = "GeometryNodeSheetSweep";
      break;
    case CU_HIST_EXTRUDE:
      idname = "GeometryNodeSheetExtrudeCurve";
      break;
    case CU_HIST_REVOLVE:
      idname = "GeometryNodeSheetRevolve";
      break;
    case CU_HIST_PATCH:
      idname = "GeometryNodeSheetPatchFill";
      break;
    case CU_HIST_MATCH:
      idname = "GeometryNodeSheetMatch";
      break;
    case CU_HIST_BLEND:
      idname = "GeometryNodeSheetBlend";
      break;
    case CU_HIST_FLANGE:
      idname = "GeometryNodeSheetFlange";
      break;
    case CU_HIST_HEM:
      idname = "GeometryNodeSheetHem";
      break;
    case CU_HIST_BIRAIL:
      idname = "GeometryNodeSheetBirail";
      break;
    case CU_HIST_TRIRAIL:
      idname = "GeometryNodeSheetTrirail";
      break;
    case CU_HIST_PIPE:
      idname = "GeometryNodeSheetPipe";
      break;
    case CU_HIST_SQUARE:
      idname = "GeometryNodeSheetSquare";
      break;
    case CU_HIST_XNURBS:
      idname = "GeometryNodeSheetXNurbs";
      break;
    case CU_HIST_CONSTRAINED:
      idname = "GeometryNodeSheetConstrained";
      break;
    case CU_HIST_CORNER_PATCH:
      idname = "GeometryNodeSheetCornerPatch";
      break;
    case CU_HIST_CENTER_FILL:
      idname = "GeometryNodeSheetCenterFill";
      break;
    case CU_HIST_OFFSET_SURFACE:
      idname = "GeometryNodeSheetOffsetSurface";
      break;
    case CU_HIST_FIT_MESH:
      idname = "GeometryNodeSheetFitMesh";
      break;
    case CU_HIST_PLANAR_CURVES:
      idname = "GeometryNodeSheetPlanarCurves";
      break;
    case CU_HIST_SHEET_GEM:
      idname = "GeometryNodeSheetGem";
      break;
    case CU_HIST_TPMS_RECONSTRUCT:
      idname = "GeometryNodeSheetTPMS";
      break;
  }
  if (idname == nullptr) {
    return nullptr;
  }
  bNode *node = bke::node_add_node(C, tree, UString(idname));
  keep_construction(*node, step);
  Vector<Object *> objects;
  for (const CurveHistInput &input : step.inputs) {
    objects.append(input.ob);
  }
  set_object(*node, "Object"_ustr, objects.first());
  for (int i = int(objects.size()) - 1; i >= 1; i--) {
    bNode *input = bke::node_add_node(C, tree, "GeometryNodeInputObject"_ustr);
    input->id = &objects[i]->id;
    id_us_plus(input->id);
    input->location[0] = x - 160.0f;
    input->location[1] = -120.0f * float(i);
    bke::node_add_link(tree,
                       *input,
                       *bke::node_find_socket(*input, SOCK_OUT, "Object"_ustr),
                       *node,
                       node_input(*node, "Objects"_ustr));
  }
  const float frame = float(CTX_data_scene(C)->r.cfra);
  const float radius = ed_curve_history_radius(bmain, &step, frame);
  const float depth = ed_curve_history_depth(&step, frame);
  const float angle = ed_curve_history_angle(&step, frame);
  if (step.type == CU_HIST_BOOLEAN) {
    set_bool(*node, "Difference"_ustr, step.param_operation == CU_TRIM_INTERIOR);
  }
  if (step.type == CU_HIST_FILLET) {
    set_float(*node, "Radius"_ustr, radius);
    set_bool(*node, "Chamfer"_ustr, step.param_profile == 1);
    set_bool(*node, "Reverse"_ustr, step.param_reverse != 0);
  }
  if (step.type == CU_HIST_EXTRUDE) {
    set_float(*node, "Depth"_ustr, depth);
    set_vector(*node, "Direction"_ustr, float3(step.extrude_dir));
  }
  if (step.type == CU_HIST_REVOLVE) {
    set_float(*node, "Angle"_ustr, angle);
    set_vector(*node, "Axis"_ustr, float3(step.revolve_axis));
    set_vector(*node, "Center"_ustr, float3(step.revolve_center));
  }
  if (ELEM(step.type, CU_HIST_LOFT, CU_HIST_SWEEP)) {
    if (step.type == CU_HIST_LOFT) {
      set_float(*node, "Count"_ustr, ed_curve_history_count(&step, frame));
      set_int(*node, "Guides"_ustr, std::max(0, step.param_operation));
    }
    else {
      set_bool(*node, "Use Guides"_ustr, step.param_operation > 0);
    }
    set_int(*node, "Start Clamp"_ustr, step.param_profile);
    set_int(*node,
            "End Clamp"_ustr,
            step.param_clamp_end > 0 ? step.param_clamp_end - 1 : step.param_profile);
    set_float(*node, "Tangent Scale"_ustr, step.param_angle > 0 ? step.param_angle : 1.0f);
  }
  if (ELEM(step.type, CU_HIST_PATCH, CU_HIST_XNURBS, CU_HIST_FIT_MESH)) {
    set_int(*node, "Degree"_ustr, step.patch_degree);
    set_int(*node, "Points U"_ustr, step.patch_points_u);
    set_int(*node, "Points V"_ustr, step.patch_points_v);
    set_float(*node, "Tension"_ustr, step.patch_tension);
    set_int(*node, "UV Flow"_ustr, step.patch_uv_flow);
    set_int(*node, "Energy"_ustr, step.patch_energy);
    set_bool(*node, "Quad Corners"_ustr, step.patch_quad_corners);
    set_bool(*node, "Planar"_ustr, step.patch_planar);
    set_float(*node, "G0 Tolerance"_ustr, step.patch_tol_g0);
    set_float(*node, "G1 Tolerance"_ustr, step.patch_tol_g1);
    set_float(*node, "Tangent Scale"_ustr, step.param_radius);
  }
  if (step.type == CU_HIST_PIPE) {
    set_float(*node, "Radius"_ustr, radius);
  }
  if (step.type == CU_HIST_SHEET_GEM) {
    set_float(*node, "Diameter"_ustr, step.param_radius);
  }
  if (step.type == CU_HIST_TPMS_RECONSTRUCT) {
    set_float(*node, "Tolerance"_ustr, step.param_radius);
    set_bool(*node, "Require Solid"_ustr, step.param_depth > 0.5f);
  }
  if (ELEM(step.type, CU_HIST_SQUARE, CU_HIST_CONSTRAINED)) {
    set_int(*node, "Points"_ustr, step.patch_points_u);
  }
  if (ELEM(step.type, CU_HIST_CORNER_PATCH, CU_HIST_CENTER_FILL)) {
    set_int(*node, "Continuity"_ustr, step.param_profile);
    set_float(*node, "Tangent Scale"_ustr, radius);
    if (step.type == CU_HIST_CORNER_PATCH) {
      set_int(*node, "Edge A"_ustr, step.param_operation);
      set_int(*node, "Edge B"_ustr, step.param_reverse);
      set_int(*node, "Edge C"_ustr, step.edge_id);
    }
  }
  if (step.type == CU_HIST_OFFSET_SURFACE) {
    set_float(*node, "Distance"_ustr, radius);
  }
  if (ELEM(step.type, CU_HIST_MATCH, CU_HIST_BLEND)) {
    set_int(*node, "Edge"_ustr, step.param_operation);
    set_int(
        *node, "Target Edge"_ustr, step.type == CU_HIST_MATCH ? step.param_reverse : step.edge_id);
    set_int(*node, "Continuity"_ustr, step.param_profile);
    set_float(*node, "Tangent Scale"_ustr, step.param_radius > 0 ? step.param_radius : 1.0f);
    set_bool(*node, "Flip"_ustr, step.patch_uv_flow);
    if (step.type == CU_HIST_MATCH) {
      set_float(*node, "Range Start"_ustr, step.param_angle);
      set_float(*node, "Range End"_ustr, step.param_depth);
      set_bool(*node, "Preserve Opposite"_ustr, step.patch_quad_corners);
      set_bool(*node, "Geometric"_ustr, step.patch_energy);
    }
    else {
      set_int(*node, "Target Continuity"_ustr, step.param_reverse);
      set_float(*node, "Count"_ustr, step.param_count > 0 ? step.param_count : 16);
      set_int(*node, "Spans"_ustr, std::max<int>(1, step.patch_points_u));
      set_float(*node, "Bulge"_ustr, step.param_angle);
      set_float(*node, "Bias"_ustr, step.param_depth);
      set_bool(*node, "Use Guides"_ustr, step.patch_quad_corners);
      set_bool(*node, "Trim Walls"_ustr, step.patch_energy != 0);
    }
  }
  if (ELEM(step.type, CU_HIST_FLANGE, CU_HIST_HEM)) {
    set_int(*node, "Edge"_ustr, step.param_operation);
    set_float(*node, "Length"_ustr, radius);
    set_float(*node, "Angle"_ustr, angle);
    set_int(*node, "Direction Mode"_ustr, step.param_profile);
    set_vector(*node, "Direction"_ustr, float3(step.extrude_dir));
    if (step.type == CU_HIST_HEM) {
      set_float(*node, "Thickness"_ustr, depth);
      set_float(*node, "Return Length"_ustr, step.patch_tension);
      set_float(*node, "Count"_ustr, ed_curve_history_count(&step, frame));
      set_bool(*node, "Flip"_ustr, step.param_reverse);
    }
  }
  return node;
}

/**
 * One node for `step`, its parameters as the replay of the step reads them now. Tools of a
 * Boolean are Sheet Body nodes below it.
 */
static bNode *step_node(
    bContext *C, Main *bmain, bNodeTree &tree, const CurveHistStep &step, const float x)
{
  const float frame = float(CTX_data_scene(C)->r.cfra);
  bNode *node = nullptr;
  if (sheet_surface_is_constructor(step.type)) {
    node = surface_step_node(C, bmain, tree, step, x);
  }
  switch (step.type) {
    case CU_HIST_SHEET_STONES: {
      node = bke::node_add_node(C, tree, "GeometryNodeSheetStones"_ustr);
      keep_construction(*node, step);
      set_object(*node, "Path Object"_ustr, step.inputs.first()->ob);
      set_float(*node, "Count"_ustr, ed_curve_history_count(&step, frame));
      set_float(*node, "Diameter"_ustr, ed_curve_history_radius(bmain, &step, frame));
      set_float(*node, "Gap"_ustr, step.param_angle);
      set_float(*node, "Depth"_ustr, ed_curve_history_depth(&step, frame));
      set_float(*node, "Density"_ustr, step.patch_tension > 0 ? step.patch_tension : 15);
      set_vector(*node, "Direction"_ustr, float3(step.extrude_dir));
      set_float(*node, "Start"_ustr, step.revolve_center[0]);
      set_float(*node, "Span"_ustr, step.revolve_center[1]);
      const auto *props = IDP_GetProperties(&step.out_surf->id);
      const auto *session_prop = props ? IDP_GetPropertyTypeFromGroup(
                                             props, "stone_session", IDP_INT) :
                                         nullptr;
      const int session = session_prop ? IDP_int_get(session_prop) : 0;
      int gem_index = 0;
      for (Object &object : bmain->objects) {
        const auto *gem_props = IDP_GetProperties(&object.id);
        const auto *gem_session = gem_props ? IDP_GetPropertyTypeFromGroup(
                                                  gem_props, "stone_session", IDP_INT) :
                                              nullptr;
        if (object.type != OB_EMPTY || !gem_session || IDP_int_get(gem_session) != session) {
          continue;
        }
        bNode *input = bke::node_add_node(C, tree, "GeometryNodeInputObject"_ustr);
        input->id = &object.id;
        id_us_plus(input->id);
        input->location[0] = x - 120;
        input->location[1] = -220 - 100 * gem_index++;
        bke::node_add_link(
            tree, *input, *input->outputs.first(), *node, node_input(*node, "Gems"_ustr));
      }
      break;
    }
    case CU_HIST_SHEET_PRONG:
    case CU_HIST_SHEET_BEZEL: {
      node = bke::node_add_node(C,
                                tree,
                                step.type == CU_HIST_SHEET_PRONG ? "GeometryNodeSheetProngs"_ustr :
                                                                   "GeometryNodeSheetBezel"_ustr);
      auto integer = [](ID &id, const char *name, int fallback) {
        const IDProperty *props = IDP_GetProperties(&id);
        const IDProperty *value = props ? IDP_GetPropertyTypeFromGroup(props, name, IDP_INT) :
                                          nullptr;
        return value ? IDP_int_get(value) : fallback;
      };
      Object *seat = nullptr;
      const int session = integer(step.out_surf->id, "stone_session", 0);
      for (Object &object : bmain->objects) {
        if (object.type == OB_EMPTY && integer(object.id, "stone_session", -1) == session &&
            integer(object.id, "stone_index", -1) == step.param_profile)
        {
          seat = &object;
          break;
        }
      }
      set_object(*node, "Seat Object"_ustr, seat);
      set_float(*node, "Height"_ustr, ed_curve_history_radius(bmain, &step, frame));
      set_float(*node, "Thickness"_ustr, ed_curve_history_depth(&step, frame));
      if (step.type == CU_HIST_SHEET_PRONG) {
        set_float(*node, "Count"_ustr, ed_curve_history_count(&step, frame));
        set_float(*node, "Lean"_ustr, ed_curve_history_angle(&step, frame));
      }
      break;
    }
    case CU_HIST_SHEET_ENGRAVE: {
      node = bke::node_add_node(C, tree, "GeometryNodeSheetEngrave"_ustr);
      if (const CurveHistInput *input = step.inputs.first()) {
        if (input->ob && input->ob->type == OB_FONT) {
          set_object(*node, "Font Object"_ustr, input->ob);
        }
      }
      STRNCPY(node_input(*node, "Text"_ustr).default_value_typed<bNodeSocketValueString>()->value,
              step.name_count);
      set_float(*node, "Depth"_ustr, ed_curve_history_radius(bmain, &step, frame));
      break;
    }
    case CU_HIST_SHEET_PATCH: {
      node = bke::node_add_node(C, tree, "GeometryNodeSheetPatch"_ustr);
      keep_construction(*node, step);
      const sheet_op::PatchParams p = sheet_op::patch_params_from_step(step);
      set_int(*node, "Smoothness"_ustr, p.smoothness);
      set_int(*node, "Preference"_ustr, p.preference);
      set_int(*node, "Topology"_ustr, p.topology);
      set_int(*node, "G1 Mode"_ustr, p.g1_mode);
      set_int(*node, "G2 Mode"_ustr, p.g2_mode);
      set_float(*node, "Tolerance"_ustr, p.tol);
      break;
    }
    case CU_HIST_SHEET_FLOW: {
      node = bke::node_add_node(C, tree, "GeometryNodeSheetFlow"_ustr);
      keep_construction(*node, step);
      set_object(*node, "Target Object"_ustr, step.inputs.first()->ob);
      const ReliefFlowParams p = sheet_op::flow_params_from_step(step);
      set_vector(*node, "Anchor"_ustr, float3(p.anchor.x, p.anchor.y, 0));
      set_float(*node, "Angle"_ustr, p.angle);
      set_float(*node, "Scale"_ustr, p.scale);
      set_float(*node, "Height Scale"_ustr, p.height);
      set_int(*node, "Center"_ustr, p.center);
      set_float(*node, "Overlap"_ustr, p.overlap);
      const Scene *scene = CTX_data_scene(C);
      set_float(*node, "Unit Scale"_ustr, scene->unit.system ? scene->unit.scale_length : 0.0f);
      break;
    }
    case CU_HIST_SHEET_PILLOW:
    case CU_HIST_SHEET_FADE: {
      node = bke::node_add_node(C,
                                tree,
                                step.type == CU_HIST_SHEET_PILLOW ?
                                    "GeometryNodeSheetPillow"_ustr :
                                    "GeometryNodeSheetFade"_ustr);
      keep_construction(*node, step);
      if (step.type == CU_HIST_SHEET_FADE) {
        set_object(*node, "Sketch"_ustr, step.inputs.first()->ob);
      }
      const SheetReliefParams p = ed_curve_history_relief_read(&step);
      set_float(*node, "Height"_ustr, p.rise);
      set_float(*node, "Width"_ustr, p.width);
      set_int(*node, "Profile"_ustr, p.profile);
      set_int(*node, "Source"_ustr, p.source);
      set_float(*node, "Blur"_ustr, p.blur);
      set_float(*node, "Base"_ustr, p.base);
      set_bool(*node, "Invert"_ustr, p.invert);
      set_vector(*node, "Image Direction"_ustr, float3(p.image_x));
      STRNCPY(node_input(*node, "Image"_ustr).default_value_typed<bNodeSocketValueString>()->value,
              p.image);
      STRNCPY(node_input(*node, "Image Base"_ustr)
                  .default_value_typed<bNodeSocketValueString>()
                  ->value,
              p.image_base);
      break;
    }
    case CU_HIST_SHEET_FEATURE: {
      node = bke::node_add_node(C, tree, "GeometryNodeSheetSketchFeature"_ustr);
      const CurveHistInput *in = step.inputs.first();
      set_object(*node, "Sketch"_ustr, in->ob);
      set_menu(*node, "Operation"_ustr, step.param_operation);
      /* #ed_sheet_feature_history_exec: the recorded direction is a unit vector. */
      set_float(*node, "Depth"_ustr, ed_curve_history_depth(&step, frame));
      set_vector(*node, "Direction"_ustr, float3(step.extrude_dir));
      set_float(*node, "Start"_ustr, step.param_radius);
      set_bool(*node, "Through All"_ustr, step.param_profile != 0);
      set_bool(*node, "Symmetric"_ustr, step.param_reverse != 0);
      set_float(*node, "Draft"_ustr, ed_curve_history_angle(&step, frame));
      set_int(*node, "Section"_ustr, step.param_clamp_end);
      const SheetReliefParams pillow = ed_curve_history_relief_read(&step);
      set_float(*node, "Cap Height"_ustr, pillow.rise);
      set_float(*node, "Cap Width"_ustr, pillow.width);
      set_int(*node, "Cap Profile"_ustr, pillow.profile);
      set_int(*node, "Cap Source"_ustr, pillow.source);
      set_float(*node, "Cap Blur"_ustr, pillow.blur);
      set_float(*node, "Cap Base"_ustr, pillow.base);
      set_bool(*node, "Cap Invert"_ustr, pillow.invert);
      set_int(*node, "Face"_ustr, step.edge_id);
      set_float(*node, "Face From"_ustr, step.patch_tol_g0);
      set_float(*node, "Face To"_ustr, step.patch_tol_g1);
      if (in->next && in->next->ob != step.out_surf) {
        set_object(*node, "Face Object"_ustr, in->next->ob);
      }
      STRNCPY(
          node_input(*node, "Cap Image"_ustr).default_value_typed<bNodeSocketValueString>()->value,
          pillow.image);
      STRNCPY(node_input(*node, "Image Base"_ustr)
                  .default_value_typed<bNodeSocketValueString>()
                  ->value,
              pillow.image_base);
      break;
    }
    case CU_HIST_SHEET_PULL: {
      /* The parameters as the replay reads them (#ed_sheet_pull_history_exec). */
      const sheet_op::PullParams p = sheet_op::pull_params_from_step(
          step, ed_curve_history_radius(bmain, &step, frame));
      node = bke::node_add_node(C, tree, "GeometryNodeSheetPull"_ustr);
      set_float(*node, "Distance"_ustr, p.distance);
      set_vector(*node, "Move Direction"_ustr, p.move_dir);
      break;
    }
    case CU_HIST_SHEET_EXTEND: {
      const sheet_op::ExtendParams p = sheet_op::extend_params_from_step(
          step, ed_curve_history_radius(bmain, &step, frame));
      node = bke::node_add_node(C, tree, "GeometryNodeSheetExtend"_ustr);
      set_float(*node, "Distance"_ustr, p.distance);
      set_int(*node, "Side"_ustr, p.side_plus_one);
      break;
    }
    case CU_HIST_SHEET_BOOLEAN: {
      const sheet_op::BooleanParams p = sheet_op::boolean_params_from_step(step);
      node = bke::node_add_node(C, tree, "GeometryNodeSheetBoolean"_ustr);
      set_menu(*node, "Operation"_ustr, p.operation);
      set_float(*node, "Tolerance"_ustr, std::max(p.tolerance, 0.0f));
      Vector<Object *> tools;
      for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
        if (in.role != ED_HIST_ROLE_SHEET_INSIDE) {
          tools.append(in.ob);
        }
      }
      /* A multi-input takes its last link first: link the tools from the last one. */
      for (int i = tools.size() - 1; i >= 0; i--) {
        bNode *body = bke::node_add_node(C, tree, "GeometryNodeSheetBody"_ustr);
        set_object(*body, "Object"_ustr, tools[i]);
        body->location[0] = x - 120.0f;
        body->location[1] = -220.0f - 140.0f * float(i);
        bke::node_add_link(tree,
                           *body,
                           *bke::node_find_socket(*body, SOCK_OUT, "Sheet"_ustr),
                           *node,
                           node_input(*node, "Tools"_ustr));
      }
      break;
    }
    case CU_HIST_SHEET_OFFSET_FACE: {
      const sheet_op::OffsetParams p = sheet_op::offset_params_from_step(
          step, ed_curve_history_radius(bmain, &step, frame));
      node = bke::node_add_node(C, tree, "GeometryNodeSheetOffset"_ustr);
      set_float(*node, "Distance"_ustr, p.distance);
      set_bool(*node, "Tangent"_ustr, p.with_tangent);
      set_bool(*node, "Grow Radius"_ustr, p.radius_grows);
      break;
    }
    case CU_HIST_SHEET_DRAFT:
      node = bke::node_add_node(C, tree, "GeometryNodeSheetDraft"_ustr);
      set_float(*node, "Angle"_ustr, ed_curve_history_angle(&step, frame));
      break;
    case CU_HIST_SHEET_THICKEN:
      /* #ed_sheet_thicken_history_exec: the mode is the operation, the wall the depth. */
      node = bke::node_add_node(C, tree, "GeometryNodeSheetShell"_ustr);
      set_menu(*node, "Mode"_ustr, step.param_operation);
      set_float(*node, "Thickness"_ustr, ed_curve_history_depth(&step, frame));
      break;
    case CU_HIST_SHEET_DELETE_FACE:
      node = bke::node_add_node(C, tree, "GeometryNodeSheetDeleteFace"_ustr);
      break;
    case CU_HIST_SHEET_MIRROR: {
      const sheet_op::MirrorParams p = sheet_op::mirror_params_from_step(step);
      node = bke::node_add_node(C, tree, "GeometryNodeSheetMirror"_ustr);
      set_vector(*node, "Origin"_ustr, p.origin);
      set_vector(*node, "Normal"_ustr, p.normal);
      set_bool(*node, "Join"_ustr, p.unite);
      set_bool(*node, "Local Plane"_ustr, true);
      if (const CurveHistInput *input = step.inputs.first()) {
        if (input->ob != step.out_surf) {
          set_object(*node, "Source Object"_ustr, input->ob);
        }
      }
      break;
    }
    case CU_HIST_SHEET_WRAP:
      node = bke::node_add_node(C, tree, "GeometryNodeSheetWrap"_ustr);
      set_float(*node, "Radius"_ustr, ed_curve_history_radius(bmain, &step, frame));
      set_float(*node, "Overlap"_ustr, sheet_op::wrap_overlap_from_step(step));
      break;
    case CU_HIST_SHEET_RING: {
      const sheet_op::RingParams p = sheet_op::ring_params_from_step(
          step,
          ed_curve_history_radius(bmain, &step, frame),
          ed_curve_history_depth(&step, frame));
      node = bke::node_add_node(C, tree, "GeometryNodeSheetRing"_ustr);
      set_float(*node, "Inner Radius"_ustr, p.inner);
      set_float(*node, "Thickness"_ustr, p.thickness);
      set_float(*node, "Width"_ustr, p.width);
      set_float(*node, "Shank"_ustr, p.shank);
      set_float(*node, "Cavity"_ustr, p.cavity);
      break;
    }
    case CU_HIST_SHEET_IMPRINT:
      node = bke::node_add_node(C, tree, "GeometryNodeSheetImprint"_ustr);
      set_object(*node, "Sketch"_ustr, step.inputs.first()->ob);
      break;
    case CU_HIST_SHEET_PLANAR:
      node = bke::node_add_node(C, tree, "GeometryNodeSheetPlanar"_ustr);
      set_object(*node, "Sketch"_ustr, step.inputs.first()->ob);
      break;
    case CU_HIST_SHEET_FILLET: {
      const sheet_op::FilletParams p = sheet_op::fillet_params_from_step(
          step, ed_curve_history_radius(bmain, &step, frame));
      node = bke::node_add_node(C, tree, "GeometryNodeSheetFillet"_ustr);
      set_float(*node, "Radius"_ustr, p.radius);
      set_bool(*node, "Chamfer"_ustr, p.chamfer);
      set_float(*node, "Second Distance"_ustr, p.distance_b);
      set_bool(*node, "Tangent Chain"_ustr, p.tangent_chain);
      set_float(*node, "Setback"_ustr, p.setback);
      set_bool(*node, "Numeric"_ustr, p.numeric);
      set_float(*node, "End Radius"_ustr, p.radius_end);
      set_vector(*node, "Radius Direction"_ustr, p.law_dir);
      break;
    }
  }
  if (node == nullptr) {
    return nullptr;
  }
  /* A test sets this to a step id to see the bisection find a tree that parts from the replay
   * at that step. */
  if (const char *skew = getenv("SHEET_CONVERT_SKEW_STEP")) {
    if (atoi(skew) == step.step_id) {
      for (const int dim : {DIM_RADIUS, DIM_DEPTH, DIM_ANGLE}) {
        if (const char *socket = dim_socket(step.type, dim)) {
          node_input(*node, UString(socket)).default_value_typed<bNodeSocketValueFloat>()->value +=
              0.05f;
          break;
        }
      }
    }
  }
  if (storage_node(*node)) {
    set_sheet_storage(*node, step);
  }
  SNPRINTF(node->label, "%s %d", step_kind_name(step.type), step.step_id);
  node->location[0] = x;
  return node;
}

/**
 * `expr` with the step's own dimensions in it as numbers, as the replay evaluates it
 * (#ed_curve_history_eval_expr): only `frame` is left to the driver.
 */
static std::string driver_expression(const CurveHistStep &step, const char *expr)
{
  const float stored[4] = {
      (step.flag & CU_HIST_DIM_RADIUS) ? step.dim_radius : step.param_radius,
      (step.flag & CU_HIST_DIM_DEPTH) ? step.dim_depth : step.param_depth,
      (step.flag & CU_HIST_DIM_ANGLE) ? step.dim_angle : step.param_angle,
      float((step.flag & CU_HIST_DIM_COUNT) ? step.dim_count : step.param_count)};
  const char *names[4] = {"radius", "depth", "angle", "count"};
  std::string out;
  const std::string in = expr;
  size_t i = 0;
  while (i < in.size()) {
    if (std::isalpha(uchar(in[i])) || in[i] == '_') {
      size_t j = i;
      while (j < in.size() && (std::isalnum(uchar(in[j])) || in[j] == '_')) {
        j++;
      }
      const std::string word = in.substr(i, j - i);
      bool replaced = false;
      for (int k = 0; k < 4; k++) {
        if (word == names[k]) {
          out += format_str("(%.9g)", stored[k]);
          replaced = true;
        }
      }
      if (!replaced) {
        out += word;
      }
      i = j;
      continue;
    }
    out += in[i++];
  }
  return out;
}

/** Whether the group has an input named `name`. */
static bool group_input_taken(const bNodeTree &tree, const StringRef name)
{
  bool taken = false;
  tree.tree_interface.foreach_item([&](const bNodeTreeInterfaceItem &item) {
    if (item.item_type == NodeTreeInterfaceItemType::Socket) {
      const auto &have = reinterpret_cast<const bNodeTreeInterfaceSocket &>(item);
      taken |= (have.flag & NODE_INTERFACE_SOCKET_INPUT) && have.name() == name;
    }
    return true;
  });
  return taken;
}

/**
 * A float input of the group named `label`, or `other_label` when the group has one of that name
 * already, of `socket_type`, starting at the value of `socket` and linked to it.
 */
static void link_group_input(Main *bmain,
                             bNodeTree &tree,
                             bNode &group_in,
                             const std::string &label,
                             const std::string &other_label,
                             const StringRef socket_type,
                             bNode &node,
                             bNodeSocket &socket)
{
  bNodeTreeInterfaceSocket *io = tree.tree_interface.add_socket(
      group_input_taken(tree, label) ? other_label : label,
      "",
      socket_type,
      NODE_INTERFACE_SOCKET_INPUT,
      nullptr);
  if (io == nullptr) {
    return;
  }
  static_cast<bNodeSocketValueFloat *>(io->socket_data)->value =
      socket.default_value_typed<bNodeSocketValueFloat>()->value;
  BKE_main_ensure_invariants(*bmain, tree.id);
  if (bNodeSocket *from = bke::node_find_socket(group_in, SOCK_OUT, UString(io->identifier))) {
    bke::node_add_link(tree, group_in, *from, node, socket);
  }
}

/**
 * The dimensions of `step` on its node: an expression drives its input, a name makes it an
 * input of the group (and so of the modifier).
 */
static void step_dims(bContext *C,
                      Main *bmain,
                      bNodeTree &tree,
                      bNode &group_in,
                      bNode &node,
                      const CurveHistStep &step)
{
  for (const int dim : {DIM_RADIUS, DIM_DEPTH, DIM_ANGLE, DIM_COUNT}) {
    const char *socket_name = dim_socket(step.type, dim);
    if (socket_name == nullptr) {
      continue;
    }
    bNodeSocket *socket = bke::node_find_socket(node, SOCK_IN, UString(socket_name));
    if (socket == nullptr) {
      continue;
    }
    const char *expr = dim_expression(step, dim);
    if (expr[0] != '\0') {
      char name_esc[MAX_NAME * 2];
      BLI_str_escape(name_esc, node.name);
      const std::string path = format_str(
          "nodes[\"%s\"].inputs[%d].default_value", name_esc, BLI_findindex(&node.inputs, socket));
      if (ANIM_add_driver(nullptr, &tree.id, path.c_str(), -1, 0, DRIVER_TYPE_PYTHON) > 0) {
        if (FCurve *fcu = BKE_fcurve_find(&tree.adt->drivers, path.c_str(), 0)) {
          const std::string driven = driver_expression(step, expr);
          STRNCPY(fcu->driver->expression, driven.c_str());
          BKE_driver_invalidate_expression(fcu->driver, true, false);
        }
      }
      continue;
    }
    const char *name = dim_name(step, dim);
    if (name[0] == '\0') {
      continue;
    }
    /* Two steps may name a dimension alike: the later one says which step it is. */
    link_group_input(bmain,
                     tree,
                     group_in,
                     name,
                     format_str("%s %d", name, step.step_id),
                     "NodeSocketFloat",
                     node,
                     *socket);
  }
  UNUSED_VARS(C);
}

/** The sketch kept on `ob`, read: the caller frees it. Null when it has none. */
static ::Sketch *object_sketch(const Object *ob)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) ||
      !BKE_sketch_id_has(static_cast<const ID *>(ob->data)))
  {
    return nullptr;
  }
  return BKE_sketch_read_id(static_cast<const ID *>(ob->data), nullptr);
}

/**
 * The Sketch node's own sync of its dimensions with its sketch (#nodes::sketch_node_sync),
 * through RNA as Python calls it: the curve editor does not link the nodes module.
 */
static bool sketch_node_sync(bContext *C, bNodeTree &tree, bNode &node)
{
  PointerRNA ptr = RNA_pointer_create_discrete(&tree.id, RNA_Node, &node);
  FunctionRNA *func = RNA_struct_find_function(ptr.type, "sketch_sync");
  if (func == nullptr) {
    return false;
  }
  ParameterList list;
  RNA_parameter_list_create(&list, &ptr, func);
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE);
  RNA_function_call(C, &reports, &ptr, func, &list);
  void *result = nullptr;
  RNA_parameter_get_lookup(&list, "result", &result);
  const bool ok = result != nullptr && *static_cast<const bool *>(result);
  RNA_parameter_list_free(&list);
  BKE_reports_free(&reports);
  return ok;
}

/**
 * The sketch of each of `users` (sketch features and imprints) comes through a Sketch node when
 * it has named dimensions (GN9): one node for each sketch. Its dimensions are inputs of the
 * group, but the ones an expression drives: those are left to follow the dimensions they name,
 * as they do in the sketch.
 */
static void sketch_dims(
    bContext *C, Main *bmain, bNodeTree &tree, bNode &group_in, const Span<bNode *> users)
{
  Map<const Object *, bNode *> sketch_nodes;
  for (bNode *user : users) {
    bNodeSocket *ob_socket = bke::node_find_socket(*user, SOCK_IN, "Sketch"_ustr);
    bNodeSocket *geometry_socket = bke::node_find_socket(*user, SOCK_IN, "Sketch Geometry"_ustr);
    if (ob_socket == nullptr || geometry_socket == nullptr) {
      continue;
    }
    Object *ob = ob_socket->default_value_typed<bNodeSocketValueObject>()->value;
    if (!sketch_nodes.contains(ob)) {
      bNode *sketch = nullptr;
      if (::Sketch *sk = object_sketch(ob)) {
        sketch = bke::node_add_node(C, tree, "GeometryNodeSketch"_ustr);
        set_object(*sketch, "Sketch"_ustr, ob);
        sketch->location[0] = user->location[0] - 120.0f;
        sketch->location[1] = 260.0f;
        const NodeGeometrySketch &storage = *static_cast<NodeGeometrySketch *>(sketch->storage);
        if (!sketch_node_sync(C, tree, *sketch) || storage.items_num == 0) {
          bke::node_remove_node(bmain, tree, *sketch, true);
          sketch = nullptr;
        }
        else {
          BKE_main_ensure_invariants(*bmain, tree.id);
          for (const NodeGeometrySketchDimension &item : Span(storage.items, storage.items_num)) {
            const std::string identifier = "Dimension_" + std::to_string(item.identifier);
            bNodeSocket *socket = bke::node_find_socket(*sketch, SOCK_IN, UString(identifier));
            if (socket == nullptr) {
              continue;
            }
            bool driven = false;
            for (int i = 0; i < sk->constraints_num && sk->names != nullptr; i++) {
              driven |= STREQLEN(sk->names + size_t(i) * 64, item.name, 64) &&
                        sk->constraints[i].expression[0] != '\0';
            }
            if (driven) {
              continue;
            }
            link_group_input(bmain,
                             tree,
                             group_in,
                             item.name,
                             format_str("%s %s", item.name, ob->id.name + 2),
                             socket->idname,
                             *sketch,
                             *socket);
          }
        }
        BKE_sketch_free(sk);
      }
      sketch_nodes.add(ob, sketch);
    }
    if (bNode *sketch = sketch_nodes.lookup(ob)) {
      bke::node_add_link(tree,
                         *sketch,
                         *bke::node_find_socket(*sketch, SOCK_OUT, "Sketch"_ustr),
                         *user,
                         *geometry_socket);
    }
  }
}

/**
 * The chain of `steps`, from the group input to the output. A suppressed step, or one after the
 * rollback stop, is a muted node.
 */
static bNodeTree *history_tree(bContext *C,
                               Main *bmain,
                               const Object &target,
                               const Span<HistEntry> steps,
                               const bool limited,
                               const int stop,
                               const bool live_input = false)
{
  bNodeTree *tree = bke::node_tree_add_tree(
      bmain, std::string(target.id.name + 2) + " History", "GeometryNodeTree");
  tree->tree_interface.add_socket(
      "Geometry", "", "NodeSocketGeometry", NODE_INTERFACE_SOCKET_OUTPUT, nullptr);
  tree->tree_interface.add_socket(
      "Geometry", "", "NodeSocketGeometry", NODE_INTERFACE_SOCKET_INPUT, nullptr);
  bNode *group_in = bke::node_add_static_node(C, *tree, NODE_GROUP_INPUT);
  bNode *group_out = bke::node_add_static_node(C, *tree, NODE_GROUP_OUTPUT);
  BKE_main_ensure_invariants(*bmain, tree->id);
  group_in->location[0] = -240.0f;
  bNode *prev = group_in;
  bNodeSocket *prev_out = group_in->outputs.first();
  if (!live_input && !steps.is_empty() &&
      (!step_builds_body(*steps.first().step) || (steps.first().step->flag & CU_HIST_SUPPRESSED)))
  {
    /* A saved base can be an unsewn legacy surface. Body performs the same explicit conversion
     * as Object inputs rather than expecting the tessellated Group Input to contain Sheet. */
    prev = bke::node_add_node(C, *tree, "GeometryNodeSheetBody"_ustr);
    prev->location[0] = -240.0f;
    group_in->location[0] = -480.0f;
    prev_out = bke::node_find_socket(*prev, SOCK_OUT, "Sheet"_ustr);
  }
  float x = 0.0f;
  Map<int, bNode *> node_of_step;
  bNode *last_stones = nullptr;
  for (const HistEntry &entry : steps) {
    const CurveHistStep &step = *entry.step;
    if (step_deletes_feature(step)) {
      continue;
    }
    bNode *node = step_node(C, bmain, *tree, step, x);
    if (node == nullptr) {
      continue;
    }
    node_of_step.add(step.step_id, node);
    if (step.type == CU_HIST_SHEET_STONES) {
      last_stones = node;
    }
    if (last_stones && ELEM(step.type, CU_HIST_SHEET_PRONG, CU_HIST_SHEET_BEZEL)) {
      set_object(*node, "Seat Object"_ustr, nullptr);
      set_int(*node, "Stone Index"_ustr, step.param_profile);
      bke::node_add_link(*tree,
                         *last_stones,
                         *bke::node_find_socket(*last_stones, SOCK_OUT, "Seats"_ustr),
                         *node,
                         node_input(*node, "Seats"_ustr));
    }
    if (step.type == CU_HIST_SHEET_BOOLEAN && step.param_operation == 3) {
      const std::string label = "Split " + std::to_string(step.step_id) + " Inside";
      const auto *socket = tree->tree_interface.add_socket(
          label, "", "NodeSocketGeometry", NODE_INTERFACE_SOCKET_OUTPUT, nullptr);
      BKE_main_ensure_invariants(*bmain, tree->id);
      bke::node_add_link(*tree,
                         *node,
                         *bke::node_find_socket(*node, SOCK_OUT, "Inside"_ustr),
                         *group_out,
                         *bke::node_find_socket(*group_out, SOCK_IN, UString(socket->identifier)));
    }
    if (step.type == CU_HIST_FILLET || (step.type == CU_HIST_BLEND && step.patch_energy != 0)) {
      for (const char *wall : {"Wall A", "Wall B"}) {
        const std::string label = "Transition " + std::to_string(step.step_id) + " " + wall;
        const auto *socket = tree->tree_interface.add_socket(
            label, "", "NodeSocketGeometry", NODE_INTERFACE_SOCKET_OUTPUT, nullptr);
        BKE_main_ensure_invariants(*bmain, tree->id);
        bke::node_add_link(
            *tree,
            *node,
            *bke::node_find_socket(*node, SOCK_OUT, UString(wall)),
            *group_out,
            *bke::node_find_socket(*group_out, SOCK_IN, UString(socket->identifier)));
      }
    }
    /* A step that builds the body takes nothing in: the body is built anew. */
    if (!step_builds_body(step)) {
      bke::node_add_link(*tree, *prev, *prev_out, *node, node_input(*node, "Sheet"_ustr));
    }
    if ((step.flag & CU_HIST_SUPPRESSED) != 0 || (limited && step.step_id > stop)) {
      node->flag |= NODE_MUTED;
    }
    prev = node;
    prev_out = bke::node_find_socket(*node, SOCK_OUT, "Sheet"_ustr);
    x += 240.0f;
  }
  /* A face deletion naming a feature, as the replay skips that feature (#sheet_history_deleted):
   * its node is muted. */
  for (const HistEntry &entry : steps) {
    const CurveHistStep &step = *entry.step;
    if (step_deletes_feature(step) && (step.flag & CU_HIST_SUPPRESSED) == 0 &&
        !(limited && step.step_id > stop))
    {
      if (bNode *deleted = node_of_step.lookup_default(step.param_count, nullptr)) {
        deleted->flag |= NODE_MUTED;
      }
    }
  }
  BKE_main_ensure_invariants(*bmain, tree->id);
  /* Expressions and names, now that the nodes have their names. */
  Vector<bNode *> sketch_users;
  for (const HistEntry &entry : steps) {
    if (bNode *node = node_of_step.lookup_default(entry.step->step_id, nullptr)) {
      step_dims(C, bmain, *tree, *group_in, *node, *entry.step);
      if (ELEM(entry.step->type,
               CU_HIST_SHEET_FEATURE,
               CU_HIST_SHEET_IMPRINT,
               CU_HIST_SHEET_PLANAR))
      {
        sketch_users.append(node);
      }
    }
  }
  sketch_dims(C, bmain, *tree, *group_in, sketch_users);
  group_out->location[0] = x;
  bke::node_add_link(*tree, *prev, *prev_out, *group_out, *group_out->inputs.first());
  BKE_main_ensure_invariants(*bmain, tree->id);
  return tree;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The operator
 * \{ */

/** What the conversion changed, so that a failed check can put it back. */
struct Conversion {
  Object *target = nullptr;
  Object *backup = nullptr;
  bNodeTree *tree = nullptr;
  ModifierData *md = nullptr;
  BodyRecord expected;
  Text *report = nullptr;
  /** Split side histories consume their parent's live output, never a stored initial body. */
  bool live_input = false;
  /** The body the object had, after it is given an empty one. */
  Curve *body = nullptr;
  /** The target's steps taken off the curve they were kept on. */
  Vector<HistEntry> taken;
  /** The steps the backup's copy of the curve had for other bodies: they are not its. */
  Vector<CurveHistStep *> dropped;
};

/** Hidden tools still have a body. Evaluate the active target while checking the conversion. */
class ConversionVisibility {
  Object &object_;
  bool hidden_;

 public:
  explicit ConversionVisibility(Object &object) : object_(object)
  {
    hidden_ = (object_.visibility_flag & OB_HIDE_VIEWPORT) != 0;
    if (hidden_) {
      object_.visibility_flag &= ~OB_HIDE_VIEWPORT;
      DEG_id_tag_update(&object_.id, ID_RECALC_SYNC_TO_EVAL);
    }
  }
  ~ConversionVisibility()
  {
    if (hidden_) {
      object_.visibility_flag |= OB_HIDE_VIEWPORT;
      DEG_id_tag_update(&object_.id, ID_RECALC_SYNC_TO_EVAL);
    }
  }
};

static void conversion_undo(bContext *C, wmOperator *op, Conversion &conv)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Curve *cu = id_cast<Curve *>(conv.target->data);
  if (conv.md != nullptr) {
    ed::object::modifier_remove(op->reports, bmain, scene, conv.target, conv.md);
  }
  if (conv.body != nullptr) {
    BKE_curve_sheet_swap(cu, conv.body);
    ed_sheet_delta_reset(cu);
    BKE_id_free(nullptr, conv.body);
    conv.body = nullptr;
  }
  Curve *backup_cu = conv.backup ? id_cast<Curve *>(conv.backup->data) : nullptr;
  for (const HistEntry &entry : conv.taken) {
    BLI_addtail(&entry.cu->hist_steps, entry.step);
  }
  conv.taken.clear();
  for (CurveHistStep *step : conv.dropped) {
    BKE_curve_hist_step_free(step);
  }
  conv.dropped.clear();
  if (conv.backup != nullptr) {
    BKE_id_delete(bmain, conv.backup);
    if (backup_cu != nullptr) {
      BKE_id_delete(bmain, backup_cu);
    }
  }
  if (conv.tree != nullptr) {
    BKE_id_delete(bmain, conv.tree);
  }
  ed_curve_history_cache_invalidate(conv.target);
  DEG_relations_tag_update(bmain);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&conv.target->id, ID_RECALC_GEOMETRY);
}

/**
 * Give the history to a hidden copy of `conv.target`, the object an empty body and a modifier
 * with `conv.tree`.
 */
static bool conversion_apply(bContext *C,
                             wmOperator *op,
                             Conversion &conv,
                             const Span<HistEntry> steps)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *target = conv.target;
  Curve *cu = id_cast<Curve *>(target->data);

  /* The backup: the object as it is, its curve with the steps of this body only. The copy
   * already points them to the backup. */
  conv.backup = BKE_object_duplicate(bmain, target, USER_DUP_SURF, 0);
  BKE_collection_object_add_from(bmain, scene, target, conv.backup);
  BKE_id_rename(*bmain, conv.backup->id, std::string(target->id.name + 2) + " History");
  conv.backup->visibility_flag |= OB_HIDE_VIEWPORT | OB_HIDE_RENDER;
  Curve *backup_cu = id_cast<Curve *>(conv.backup->data);
  for (CurveHistStep &step : listbase_typed<CurveHistStep>(backup_cu->hist_steps).items_mutable())
  {
    if (!ELEM(step.out_surf, target, conv.backup)) {
      BLI_remlink(&backup_cu->hist_steps, &step);
      conv.dropped.append(&step);
      continue;
    }
    step.out_surf = conv.backup;
    for (CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs).items_mutable()) {
      if (in.ob == target) {
        in.ob = conv.backup;
      }
    }
  }
  /* The steps come off the curves they were on. Kept, those on another curve go to the backup;
   * those on this one the backup has copies of. */
  for (const HistEntry &entry : steps) {
    BLI_remlink(&entry.cu->hist_steps, entry.step);
    conv.taken.append(entry);
  }
  /* Constructors start empty; destructive first steps consume their immutable saved base. */
  conv.body = BKE_id_new_nomain<Curve>(nullptr);
  BKE_curve_sheet_swap(cu, conv.body);
  if (!conv.live_input && !steps.is_empty() &&
      (!step_builds_body(*steps.first().step) || (steps.first().step->flag & CU_HIST_SUPPRESSED)))
  {
    Curve *base = ed_curve_history_base_read(bmain, target);
    if (!base) {
      return false;
    }
    BKE_curve_sheet_swap(cu, base);
    BKE_id_free(nullptr, base);
  }
  ed_sheet_delta_reset(cu);
  ed_curve_history_cache_invalidate(target);

  conv.md = ed::object::modifier_add(
      op->reports, bmain, scene, target, DATA_("History"), eModifierType_Nodes);
  if (conv.md == nullptr) {
    return false;
  }
  NodesModifierData *nmd = reinterpret_cast<NodesModifierData *>(conv.md);
  nmd->node_group = conv.tree;
  id_us_plus(&conv.tree->id);
  MOD_nodes_update_interface(*bmain, target, nmd);
  DEG_relations_tag_update(bmain);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&target->id, ID_RECALC_GEOMETRY);
  return true;
}

/** The body the object shows now, including an explicit empty Sheet result.
 * A missing component is still a failed evaluation, not proof of an empty result. */
static bool evaluated_record(bContext *C, Object *ob, BodyRecord &r_record)
{
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  const Object *ob_eval = DEG_get_evaluated(depsgraph, ob);
  if (ob_eval == nullptr) {
    return false;
  }
  const bke::GeometrySet geometry = bke::object_get_evaluated_geometry_set(*ob_eval);
  const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
  if (sheet && sheet->bodies_num() == 0 && !sheet->empty_paths.is_empty()) {
    r_record = {};
    return true;
  }
  if (sheet == nullptr || sheet->is_empty() || sheet->bodies_num() != 1) {
    return false;
  }
  /* The body's matrix takes it into the object's space. */
  r_record = body_record(*sheet->get(), ob_eval->object_to_world() * sheet->transform());
  return true;
}

/**
 * What the history gives up to step `stop` (inclusive), by a replay of the target's steps with
 * a rollback stop there; the body is put back after. False when the replay fails.
 */
#include "editcurve_history_inputs_restore.inc"

static bool replay_prefix(
    bContext *C, wmOperator *op, Object *target, CurveHistStep &stop, BodyRecord &r_record)
{
  Curve *cu = id_cast<Curve *>(target->data);
  const int had_flag = stop.flag;
  stop.flag |= CU_HIST_ROLLBACK_STOP;
  Curve *saved = ed_sheet_snapshot_copy(target);
  ConversionTransformRestore target_transform(target);
  ConversionInputRestore input_restore(body_steps(CTX_data_main(C), target));
  Vector<std::pair<Object *, Curve *>> side_outputs;
  for (const HistEntry &entry : body_steps(CTX_data_main(C), target)) {
    for (const CurveHistInput &input : entry.step->inputs) {
      if (input.role == ED_HIST_ROLE_SHEET_INSIDE && input.ob && input.ob != target &&
          input.ob->data && input.ob->type == OB_SURF)
      {
        bool have = false;
        for (const auto &output : side_outputs) {
          have |= output.first == input.ob;
        }
        if (!have) {
          side_outputs.append({input.ob, ed_sheet_snapshot_copy(input.ob)});
        }
      }
    }
  }
  const wmOperatorStatus replayed = ed_curve_history_replay_owner(C, op, target);
  r_record = body_record(
      *cu, target->object_to_world(), stop.type == CU_HIST_BOOLEAN ? stop.step_id : 0);
  ed_sheet_snapshot_restore(target, saved);
  BKE_id_free(nullptr, saved);
  for (const auto &[object, snapshot] : side_outputs) {
    ed_sheet_snapshot_restore(object, snapshot);
    BKE_id_free(nullptr, snapshot);
    ed_curve_history_cache_invalidate(object);
    DEG_id_tag_update(static_cast<ID *>(object->data), ID_RECALC_GEOMETRY);
  }
  stop.flag = had_flag;
  ed_curve_history_cache_invalidate(target);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  return replayed == OPERATOR_FINISHED;
}

/**
 * What the tree of `steps` gives up to step `stop`, on a mesh object placed as `target` that
 * only exists for the measure: the tree builds its body from its first step, so it needs none
 * of the target's.
 */
static bool tree_prefix(bContext *C,
                        Main *bmain,
                        Object *target,
                        const Span<HistEntry> steps,
                        const int stop,
                        BodyRecord &r_record)
{
  Scene *scene = CTX_data_scene(C);
  bNodeTree *tree = history_tree(C, bmain, *target, steps, true, stop);
  Curve *base = ed_curve_history_base_read(bmain, target);
  Object *probe = BKE_object_add(
      bmain, scene, CTX_data_view_layer(C), base ? OB_SURF : OB_MESH, "SheetBisect");
  if (base) {
    BKE_curve_sheet_swap(id_cast<Curve *>(probe->data), base);
    BKE_id_free(nullptr, base);
  }
  BKE_object_apply_mat4(probe, target->object_to_world().ptr(), false, false);
  ModifierData *md = BKE_modifier_new(eModifierType_Nodes);
  BLI_addtail(&probe->modifiers, md);
  reinterpret_cast<NodesModifierData *>(md)->node_group = tree;
  id_us_plus(&tree->id);
  DEG_relations_tag_update(bmain);
  DEG_id_tag_update(&probe->id, ID_RECALC_GEOMETRY | ID_RECALC_TRANSFORM);
  const bool ok = evaluated_record(C, probe, r_record);
  ID *mesh = static_cast<ID *>(probe->data);
  BKE_id_delete(bmain, probe);
  if (mesh != nullptr) {
    BKE_id_delete(bmain, mesh);
  }
  BKE_id_delete(bmain, tree);
  DEG_relations_tag_update(bmain);
  return ok;
}

/**
 * The first of `steps` after which the tree and the history part, by bisection on prefixes:
 * the step the conversion would get wrong. Null when every prefix agrees, or one cannot be
 * measured. `r_why` says how they part there.
 */
static const CurveHistStep *bisect_first_difference(bContext *C,
                                                    wmOperator *op,
                                                    Main *bmain,
                                                    Object *target,
                                                    const Span<HistEntry> steps,
                                                    const int last,
                                                    std::string &r_why)
{
  auto differs = [&](const int i, std::string &why) {
    BodyRecord replay, nodes;
    if (!replay_prefix(C, op, target, *steps[i].step, replay)) {
      why = "the replay fails there";
      return true;
    }
    if (!tree_prefix(C, bmain, target, steps, steps[i].step->step_id, nodes)) {
      why = "the tree gives no body there";
      return true;
    }
    return !body_same(replay, nodes, true, why);
  };
  int lo = 0;
  int hi = last;
  std::string why;
  if (!differs(hi, why)) {
    return nullptr;
  }
  r_why = why;
  while (lo < hi) {
    const int mid = (lo + hi) / 2;
    std::string mid_why;
    if (differs(mid, mid_why)) {
      hi = mid;
      r_why = mid_why;
    }
    else {
      lo = mid + 1;
    }
  }
  return steps[lo].step;
}

static bool history_to_node_group_poll(bContext *C)
{
  const Object *ob = CTX_data_active_object(C);
  return ob != nullptr && ob->type == OB_SURF && ob->data != nullptr &&
         CTX_data_edit_object(C) == nullptr;
}

/** Object sockets need an acyclic object graph, including histories not converted yet. */
#include "editcurve_history_dependencies.inc"

static bool conversion_has_cycle(Main *bmain, const Object *target)
{
  Set<const Object *> visited;
  std::function<bool(const Object *)> reads_target;
  reads_target = [&](const Object *object) {
    if (!object) {
      return false;
    }
    if (object == target) {
      return true;
    }
    if (!visited.add(object)) {
      return false;
    }
    for (const ConversionDependency &edge : conversion_dependencies(bmain, object)) {
      if (reads_target(edge.object)) {
        return true;
      }
    }
    return false;
  };
  for (const ConversionDependency &edge : conversion_dependencies(bmain, target)) {
    if (reads_target(edge.object)) {
      return true;
    }
  }
  return false;
}

/** Kept diagnostics are useful even when conversion refuses before creating a graph. */
class ConversionLog {
  Text *text_;
  bool complete_ = false;

 public:
  ConversionLog(Main *bmain, Object *target, const Span<HistEntry> steps)
  {
    const std::string name = std::string(target->id.name + 2) + " GN Conversion Report";
    text_ = BKE_text_add(bmain, name.c_str());
    std::string rows = "Step\tType\tKind\tSupport\tReason\n";
    for (const HistEntry &entry : steps) {
      const char *why = step_refusal(*entry.step, target);
      rows += std::to_string(entry.step->step_id) + "\t" + std::to_string(entry.step->type) +
              "\t" + step_kind_name(entry.step->type) + "\t" + (why ? "REFUSED" : "SUPPORTED") +
              "\t" + (why ? why : "") + "\n";
    }
    BKE_text_write(text_, rows.c_str(), rows.size());
    IDProperty *props = IDP_EnsureProperties(&target->id);
    if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sheet_conversion_report")) {
      IDP_FreeFromGroup(props, old);
    }
    IDP_AddToGroup(props,
                   bke::idprop::create("sheet_conversion_report", text_->id.name + 2).release());
  }
  void validated(const bNodeTree &tree)
  {
    std::string rows = "\nValidated nodes\nStep\tNode\tState\n";
    for (const bNode &node : tree.nodes) {
      if (node.storage && node.typeinfo->storagename == "NodeGeometrySheet") {
        const auto &storage = *static_cast<const NodeGeometrySheet *>(node.storage);
        rows += std::to_string(storage.step_id) + "\t" + node.name + "\t" +
                ((node.flag & NODE_MUTED) ? "MUTED" : "PASS") + "\n";
      }
    }
    rows += "Final: geometry and provenance validated against history replay\n";
    BKE_text_write(text_, rows.c_str(), rows.size());
    complete_ = true;
  }
  Text *text() const
  {
    return text_;
  }
  ~ConversionLog()
  {
    if (!complete_) {
      const char *line =
          "\nFinal: refused or rolled back; see the operator error for the validation reason\n";
      BKE_text_write(text_, line, strlen(line));
    }
  }
};

/** Seed an inside object's own history from a live output of the same parent group. */
static bool split_branch_tree(bContext *C,
                              Main *bmain,
                              Conversion &branch,
                              const Span<HistEntry> steps,
                              Conversion &parent,
                              const int step)
{
  branch.live_input = true;
  branch.tree = history_tree(C, bmain, *branch.target, steps, false, 0, true);
  bNodeTree &tree = *branch.tree;
  bNode *input = bke::node_add_node(C, tree, "GeometryNodeGroup"_ustr);
  input->id = &parent.tree->id;
  id_us_plus(input->id);
  input->location[0] = -480;
  BKE_main_ensure_invariants(*bmain, tree.id);
  const std::string name = "Split " + std::to_string(step) + " Inside";
  bNodeSocket *source = nullptr;
  for (bNodeSocket &socket : input->outputs) {
    if (name == socket.name) {
      source = &socket;
    }
  }
  if (!source) {
    return false;
  }
  Vector<bNodeLink *> links;
  for (bNodeLink &link : tree.links) {
    if (STREQ(link.fromnode->idname, "NodeGroupInput") && link.fromsock->type == SOCK_GEOMETRY) {
      links.append(&link);
    }
  }
  for (bNodeLink *link : links) {
    bNode *to = link->tonode;
    bNodeSocket *socket = link->tosock;
    bke::node_remove_link(&tree, *link);
    bke::node_add_link(tree, *input, *source, *to, *socket);
  }
  /* Share the parent's modifier dimensions, including later edits to its exposed parameters. */
  for (bNodeSocket &socket : input->inputs) {
    if (socket.type != SOCK_FLOAT) {
      continue;
    }
    const std::string path = format_str("nodes[\"%s\"].inputs[%d].default_value",
                                        input->name,
                                        BLI_findindex(&input->inputs, &socket));
    if (ANIM_add_driver(nullptr, &tree.id, path.c_str(), -1, 0, DRIVER_TYPE_PYTHON) > 0) {
      FCurve *fcu = BKE_fcurve_find(&tree.adt->drivers, path.c_str(), 0);
      STRNCPY(fcu->driver->expression, "value");
      DriverVar *var = driver_add_new_variable(fcu->driver);
      driver_change_variable_type(var, DVAR_TYPE_SINGLE_PROP);
      STRNCPY(var->name, "value");
      var->targets[0].id = &parent.target->id;
      var->targets[0].idtype = ID_OB;
      char escaped[sizeof(parent.md->name) * 2];
      BLI_str_escape(escaped, parent.md->name);
      var->targets[0].rna_path = BLI_sprintfN(
          "modifiers[\"%s\"].properties.inputs.%s.value", escaped, socket.identifier);
    }
  }
  BKE_main_ensure_invariants(*bmain, tree.id);
  return true;
}

static void conversion_finish(bContext *C, Conversion &conv)
{
  Curve *cu = id_cast<Curve *>(conv.target->data);
  Curve *backup = id_cast<Curve *>(conv.backup->data);
  for (const HistEntry &entry : conv.taken) {
    if (entry.cu == cu) {
      BKE_curve_hist_step_free(entry.step);
    }
    else {
      entry.step->out_surf = conv.backup;
      BLI_addtail(&backup->hist_steps, entry.step);
    }
  }
  conv.taken.clear();
  for (CurveHistStep *step : conv.dropped) {
    BKE_curve_hist_step_free(step);
  }
  conv.dropped.clear();
  BKE_id_free(nullptr, conv.body);
  conv.body = nullptr;
  IDProperty *props = IDP_EnsureProperties(&conv.target->id);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sheet_history_backup")) {
    IDP_FreeFromGroup(props, old);
  }
  IDP_AddToGroup(props,
                 bke::idprop::create("sheet_history_backup", conv.backup->id.name + 2).release());
  UNUSED_VARS(C);
}

static wmOperatorStatus history_to_node_group_convert(bContext *C,
                                                      wmOperator *op,
                                                      Object *target,
                                                      Vector<Conversion> *pending = nullptr)
{
  Main *bmain = CTX_data_main(C);
  Curve *cu = id_cast<Curve *>(target->data);
  if (ID_IS_LINKED(target) || ID_IS_LINKED(cu) || ID_REAL_USERS(&cu->id) > 1) {
    BKE_report(op->reports, RPT_ERROR, "The object and its data must be local and its own");
    return OPERATOR_CANCELLED;
  }
  if (!BLI_listbase_is_empty(&target->modifiers)) {
    BKE_report(op->reports, RPT_ERROR, "The object already has modifiers");
    return OPERATOR_CANCELLED;
  }
  const Vector<HistEntry> steps = body_steps(bmain, target);
  if (steps.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "No construction step builds this body");
    return OPERATOR_CANCELLED;
  }
  ConversionLog conversion_log(bmain, target, steps);

  ConversionVisibility visibility(*target);

  /* 1. What the steps are, and that nothing else needs the object's own body. */
  for (const HistEntry &entry : steps) {
    if (const char *why = step_refusal(*entry.step, target)) {
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "Step %d (%s, type %d) is not converted: %s",
                  entry.step->step_id,
                  step_kind_name(entry.step->type),
                  entry.step->type,
                  why);
      return OPERATOR_CANCELLED;
    }
  }
  const CurveHistStep &first = *steps.first().step;
  Curve *base = ed_curve_history_base_read(bmain, target);
  const bool has_base = base != nullptr;
  if (base) {
    BKE_id_free(nullptr, base);
  }
  if ((!step_builds_body(first) || (first.flag & CU_HIST_SUPPRESSED) != 0) && !has_base) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "The first step (%d) does not build the body, and the body before it is not kept",
                first.step_id);
    return OPERATOR_CANCELLED;
  }
  if (conversion_has_cycle(bmain, target)) {
    BKE_report(op->reports,
               RPT_ERROR,
               "An input depends on this body: converting it would create a dependency cycle");
    return OPERATOR_CANCELLED;
  }
  bool limited = false;
  int stop = 0;
  for (Curve &other : listbase_typed<Curve>(bmain->curves)) {
    if (ID_REAL_USERS(&other.id) <= 0) {
      continue;
    }
    for (const CurveHistStep &step : listbase_typed<CurveHistStep>(other.hist_steps)) {
      if (step.flag & CU_HIST_ROLLBACK_STOP) {
        stop = limited ? std::min(stop, step.step_id) : step.step_id;
        limited = true;
      }
      if (step.out_surf == target) {
        continue;
      }
      for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
        if (in.ob == target && (step.type == CU_HIST_FILLET ||
                                (step.type == CU_HIST_BLEND && step.patch_energy != 0)))
        {
          BKE_reportf(op->reports,
                      RPT_ERROR,
                      "Step %d edits this body as an input: its original surface is needed",
                      step.step_id);
          return OPERATOR_CANCELLED;
        }
      }
    }
  }

  struct SplitOutput {
    Object *object;
    int step;
    Curve *saved;
    BodyRecord expected;
    Vector<HistEntry> steps;
  };
  Vector<SplitOutput> split_outputs;
  for (const HistEntry &entry : steps) {
    const auto &step = *entry.step;
    if (step.type != CU_HIST_SHEET_BOOLEAN || step.param_operation != 3 ||
        (step.flag & CU_HIST_SUPPRESSED) || (limited && step.step_id > stop))
    {
      continue;
    }
    for (const CurveHistInput &input : step.inputs) {
      Object *inside = input.ob;
      if (input.role != ED_HIST_ROLE_SHEET_INSIDE || !inside || inside == target) {
        continue;
      }
      bool found = false;
      for (auto &output : split_outputs) {
        if (output.object == inside) {
          output.step = step.step_id;
          found = true;
        }
      }
      if (!found) {
        if (!inside->data || inside->type != OB_SURF || ID_IS_LINKED(inside) ||
            ID_IS_LINKED(inside->data) || ID_REAL_USERS(static_cast<ID *>(inside->data)) > 1 ||
            !BLI_listbase_is_empty(&inside->modifiers))
        {
          BKE_report(op->reports,
                     RPT_ERROR,
                     "Split inside output must have local, independent data and no modifiers");
          return OPERATOR_CANCELLED;
        }
        auto own_steps = body_steps(bmain, inside);
        for (const auto &own : own_steps) {
          if (const char *why = step_refusal(*own.step, inside)) {
            BKE_reportf(op->reports,
                        RPT_ERROR,
                        "Inside step %d cannot convert: %s",
                        own.step->step_id,
                        why);
            return OPERATOR_CANCELLED;
          }
        }
        split_outputs.append(
            {inside,
             step.step_id,
             nullptr,
             body_record(*id_cast<Curve *>(inside->data), inside->object_to_world()),
             std::move(own_steps)});
      }
    }
  }
  for (auto &output : split_outputs) {
    output.saved = ed_sheet_snapshot_copy(output.object);
  }
  /* 2. What the steps give: a replay, measured and taken back, including Split's side output. */
  const float4x4 to_world = target->object_to_world();
  Curve *saved = ed_sheet_snapshot_copy(target);
  const int generation_step = first.type == CU_HIST_BOOLEAN ? first.step_id : 0;
  const BodyRecord saved_record = body_record(*cu, to_world, generation_step);
  wmOperatorStatus replayed;
  BodyRecord replay_record;
  {
    ConversionTransformRestore target_transform(target);
    ConversionInputRestore input_restore(steps);
    replayed = ed_curve_history_replay_owner(C, op, target);
    replay_record = body_record(*cu, to_world, generation_step);
  }
  ed_sheet_snapshot_restore(target, saved);
  BKE_id_free(nullptr, saved);
  for (auto &output : split_outputs) {
    ed_sheet_snapshot_restore(output.object, output.saved);
    BKE_id_free(nullptr, output.saved);
    output.saved = nullptr;
    DEG_id_tag_update(&output.object->id, ID_RECALC_GEOMETRY);
  }
  ed_curve_history_cache_invalidate(target);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  std::string why;
  if (replayed != OPERATOR_FINISHED) {
    BKE_report(op->reports,
               RPT_ERROR,
               "A replay of the history fails: the tree would not give this body");
    return OPERATOR_CANCELLED;
  }
  if (!body_same(saved_record, replay_record, false, why)) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "A replay of the history does not give the body as it is (%s): replay it first",
                why.c_str());
    return OPERATOR_CANCELLED;
  }

  /* 3. The tree; 4. the object driven by it; 5. the same body, or all of it back. */
  Conversion conv;
  conv.target = target;
  conv.expected = replay_record;
  conv.tree = history_tree(C, bmain, *target, steps, limited, stop);
  if (!conversion_apply(C, op, conv, steps)) {
    conversion_undo(C, op, conv);
    BKE_report(op->reports, RPT_ERROR, "Could not add the geometry nodes modifier");
    return OPERATOR_CANCELLED;
  }
  BodyRecord node_record;
  if (!evaluated_record(C, target, node_record)) {
    std::string warning;
    PointerRNA modifier_ptr = RNA_pointer_create_discrete(&target->id, RNA_NodesModifier, conv.md);
    RNA_BEGIN (&modifier_ptr, item, "node_warnings") {
      std::string message(RNA_string_length(&item, "message") + 1, '\0');
      RNA_string_get(&item, "message", message.data());
      message.pop_back();
      if (!warning.empty()) {
        warning += "; ";
      }
      warning += message;
    }
    RNA_END;
    conversion_undo(C, op, conv);
    BKE_reportf(op->reports,
                RPT_ERROR,
                "The node tree gives no body (%s); nothing was changed",
                warning.empty() ? "no node diagnostic" : warning.c_str());
    return OPERATOR_CANCELLED;
  }
  /* A test puts this in the environment to see a failed check put everything back. */
  const bool forced = getenv("SHEET_CONVERT_FAIL_CHECK") != nullptr;
  if (forced || !body_same(replay_record, node_record, true, why)) {
    if (forced) {
      why = "forced by SHEET_CONVERT_FAIL_CHECK";
    }
    conversion_undo(C, op, conv);
    /* Which step: the history is back on its curves, so its prefixes can be replayed. */
    int last = int(steps.size()) - 1;
    while (last > 0 && limited && steps[last].step->step_id > stop) {
      last--;
    }
    std::string at_why;
    const CurveHistStep *at = forced ? nullptr :
                                       bisect_first_difference(
                                           C, op, bmain, target, steps, last, at_why);
    if (at != nullptr) {
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "The node tree does not give the body the history gives (%s); they part at "
                  "step %d (%s): %s. Nothing was changed",
                  why.c_str(),
                  at->step_id,
                  step_kind_name(at->type),
                  at_why.c_str());
    }
    else {
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "The node tree does not give the body the history gives (%s); nothing was "
                  "changed",
                  why.c_str());
    }
    return OPERATOR_CANCELLED;
  }

  Vector<Conversion> branches;
  for (const auto &output : split_outputs) {
    branches.append({});
    Conversion &branch = branches.last();
    branch.target = output.object;
    branch.expected = output.expected;
    const bool made = split_branch_tree(C, bmain, branch, output.steps, conv, output.step) &&
                      conversion_apply(C, op, branch, output.steps);
    BodyRecord record;
    ConversionVisibility branch_visibility(*output.object);
    if (!made || !evaluated_record(C, output.object, record) ||
        !body_same(output.expected, record, true, why))
    {
      for (int i = branches.size() - 1; i >= 0; i--) {
        conversion_undo(C, op, branches[i]);
      }
      conversion_undo(C, op, conv);
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "Split inside output %s failed validation (%s); all outputs were restored",
                  output.object->id.name + 2,
                  why.c_str());
      return OPERATOR_CANCELLED;
    }
  }

  /* Kept. The report first, while the steps are there to read. */
  conversion_log.validated(*conv.tree);
  conv.report = conversion_log.text();
  for (const HistEntry &entry : steps) {
    BKE_reportf(op->reports,
                RPT_INFO,
                "Step %d: %s node%s",
                entry.step->step_id,
                step_kind_name(entry.step->type),
                (entry.step->flag & CU_HIST_SUPPRESSED) ? ", muted" : "");
  }
  if (!pending && WM_operatortype_find("NODE_OT_sheet_gizmos_add", true)) {
    WM_operator_name_call(
        C, "NODE_OT_sheet_gizmos_add", wm::OpCallContext::ExecDefault, nullptr, nullptr);
  }

  BKE_reportf(op->reports,
              RPT_INFO,
              "%d steps are now the node group \"%s\"; the history is kept on \"%s\"",
              int(steps.size()),
              conv.tree->id.name + 2,
              conv.backup->id.name + 2);
  WM_event_add_notifier(C, NC_OBJECT | ND_MODIFIER, target);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, nullptr);
  if (pending) {
    for (Conversion &branch : branches) {
      pending->append(std::move(branch));
    }
    pending->append(std::move(conv));
  }
  else {
    for (Conversion &branch : branches) {
      conversion_finish(C, branch);
    }
    conversion_finish(C, conv);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus history_to_node_group_exec(bContext *C, wmOperator *op)
{
  Object *target = CTX_data_active_object(C);
  const bool recursive = RNA_boolean_get(op->ptr, "recursive_inputs");
  const bool freeze_cycles = RNA_boolean_get(op->ptr, "freeze_cycle_inputs");
  if (!recursive) {
    if (freeze_cycles) {
      BKE_report(op->reports, RPT_ERROR, "Frozen cycle inputs require recursive conversion");
      return OPERATOR_CANCELLED;
    }
    return history_to_node_group_convert(C, op, target);
  }
  /* No history is finalized until every reachable body's strict comparison has passed. */
  CTX_data_ensure_evaluated_depsgraph(C);
  ConversionDependencyPlan plan(C);
  std::string error;
  if (!plan.build(target, freeze_cycles, error)) {
    plan.restore_history({});
    BKE_reportf(op->reports, RPT_ERROR, "Recursive conversion refused: %s", error.c_str());
    return OPERATOR_CANCELLED;
  }
  if (plan.order.is_empty()) {
    plan.restore_history({});
    BKE_report(op->reports, RPT_ERROR, "No construction step builds this body or its inputs");
    return OPERATOR_CANCELLED;
  }
  Vector<Conversion> pending;
  for (Object *object : plan.order) {
    /* A Split side output may already have been converted with its parent. */
    bool handled = false;
    for (const Conversion &conversion : pending) {
      handled |= conversion.target == object;
    }
    if (handled) {
      continue;
    }
    const char *forced_target = getenv("SHEET_CONVERT_FAIL_OBJECT");
    const bool forced = forced_target && STREQ(forced_target, object->id.name + 2);
    if (forced || history_to_node_group_convert(C, op, object, &pending) != OPERATOR_FINISHED) {
      plan.restore_history(pending);
      for (int i = int(pending.size()) - 1; i >= 0; i--) {
        conversion_undo(C, op, pending[i]);
        if (pending[i].report) {
          const char *line =
              "\nFinal recursive transaction: ROLLED BACK; no converted body kept\n";
          BKE_text_write(pending[i].report, line, strlen(line));
        }
      }
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "Recursive conversion failed at %s%s; all converted inputs were restored",
                  object->id.name + 2,
                  forced ? " (forced validation failure)" : "");
      return OPERATOR_CANCELLED;
    }
  }
  /* A later conversion may affect an already checked shared input: check the complete DAG. */
  for (Conversion &conversion : pending) {
    BodyRecord record;
    ConversionVisibility visibility(*conversion.target);
    if (!evaluated_record(C, conversion.target, record) ||
        !body_same(conversion.expected, record, true, error))
    {
      plan.restore_history(pending);
      for (int i = int(pending.size()) - 1; i >= 0; i--) {
        conversion_undo(C, op, pending[i]);
        if (pending[i].report) {
          const char *line =
              "\nFinal recursive transaction: ROLLED BACK; no converted body kept\n";
          BKE_text_write(pending[i].report, line, strlen(line));
        }
      }
      BKE_reportf(op->reports,
                  RPT_ERROR,
                  "Recursive final graph failed validation (%s); all bodies were restored",
                  error.c_str());
      return OPERATOR_CANCELLED;
    }
  }
  plan.restore_history(pending);
  for (Conversion &conversion : pending) {
    conversion_finish(C, conversion);
    if (conversion.report) {
      const std::string line =
          "\nFinal recursive transaction: COMMITTED; frozen boundary inputs: " +
          std::to_string(plan.snapshots_num()) + "\n";
      BKE_text_write(conversion.report, line.c_str(), line.size());
    }
  }
  plan.keep();
  BKE_reportf(op->reports,
              RPT_INFO,
              "Converted %d bodies atomically; %d explicitly frozen cycle inputs do not "
              "follow upstream edits",
              int(pending.size()),
              plan.snapshots_num());
  return OPERATOR_FINISHED;
}

void SURFACE_OT_history_to_node_group(wmOperatorType *ot)
{
  ot->name = "Convert History to Node Group";
  ot->idname = "SURFACE_OT_history_to_node_group";
  ot->description =
      "Turn the construction steps that build the active sheet body into a geometry node tree "
      "on the object, keeping the history on a hidden copy. The tree is checked against a replay "
      "first";
  ot->exec = history_to_node_group_exec;
  ot->poll = history_to_node_group_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_boolean(ot->srna,
                  "recursive_inputs",
                  false,
                  "Recursive Inputs",
                  "Convert all reachable input histories once, leaf first, or restore all bodies");
  RNA_def_boolean(ot->srna,
                  "freeze_cycle_inputs",
                  false,
                  "Freeze Cycle Inputs",
                  "Explicitly break history back-edges with independent current raw geometry "
                  "snapshots; frozen inputs no longer follow upstream edits");
}

/** \} */

}  // namespace blender
