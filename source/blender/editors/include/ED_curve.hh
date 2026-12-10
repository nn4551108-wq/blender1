/* SPDX-FileCopyrightText: 2009 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

#include "DNA_listBase.h"
#include "DNA_windowmanager_enums.h"

namespace blender {

struct BPoint;
struct Base;
struct BezTriple;
struct Curve;
struct EditNurb;
struct KeyBlock;
struct IDProperty;
struct Main;
struct Nurb;
struct Object;
struct Scene;
struct SelectPick_Params;
struct Text;
struct UndoType;
struct View3D;
struct ViewLayer;
struct bContext;
struct wmKeyConfig;
struct wmOperator;
struct ReportList;

/* `curve_ops.cc` */

void ED_operatortypes_curve();
/** The view chips of construction history (`view_chip.cc`), for the 3D view. */
void ED_curve_view_chips_register(struct wmGizmoMapType *gzmap_type);
/** Handles on the selected sheet face or edge (`editcurve_sheet_gizmo.cc`), for the 3D view. */
void ED_curve_sheet_handles_register(struct wmGizmoMapType *gzmap_type);
/** Change the scene selection domain, clearing element selections on all its sheet owners. */
void ED_curve_sheet_selection_mode_set(Scene &scene, int mode);
bool ED_curve_sheet_selection_owner_matches(const Scene &scene,
                                            const ViewLayer &view_layer,
                                            const Object &ob);
/** An element command owns this object's input and suppresses its object transform gizmos. */
bool ED_curve_sheet_fillet_session_active(const Object *ob);
/** An element command owns the object's interaction and hides object transform handles. */
bool ED_curve_sheet_tool_session_active(const Object *ob);

/** Native transform bridge. Four world-space affine probes per complete component; all probes
 * have the same component pivot. Positions never alias the editable geometry. */
struct SheetTransformGroup {
  Object *owner = nullptr;
  float3 center;
  float3 bounds_min, bounds_max;
  float3 positions[4];
};
struct SheetElementTransform;
SheetElementTransform *ED_curve_sheet_transform_begin(bContext *C, ReportList *reports);
MutableSpan<SheetTransformGroup> ED_curve_sheet_transform_groups(SheetElementTransform *session);
bool ED_curve_sheet_transform_update(bContext *C, SheetElementTransform *session);
bool ED_curve_sheet_transform_end(bContext *C,
                                  SheetElementTransform *session,
                                  bool cancel,
                                  ReportList *reports);
void ED_curve_sheet_transform_free(SheetElementTransform *session);
bool ED_curve_sheet_transform_active(const Object *ob);

/**
 * Mass properties of a sheet solid in the local space of its curve, for unit density: computed
 * from the faces (`editcurve_sheet_mass.inc`), not from the display mesh. `volume` is signed
 * and positive when the faces point out of the body. `inertia` is about the centroid:
 * xx, yy, zz, xy, yz, zx.
 */
struct EdSheetMass {
  double volume;
  double area;
  double centroid[3];
  double inertia[6];
  bool closed;
  int faces;
  /** Faces with a boundary curve that is neither a line nor a circle: sampled, not exact. */
  int sampled_faces;
  /** Faces that could not be integrated and are left out of the sums. */
  int failed_faces;
  /** Why the first of them failed, or null. */
  const char *failure;
};

/** False when a face is left out; the sums over the others are still filled in. */
bool ED_curve_sheet_mass(Curve *cu, EdSheetMass *r_mass);

/**
 * Smallest distance between two sheet bodies in world space, zero when they touch or overlap,
 * with the closest points. False when either has no faces.
 */
bool ED_curve_sheet_distance(Object *a, Object *b, double *r_distance, float r_a[3], float r_b[3]);

/**
 * Volume shared by two sheet solids in world space, measured by intersecting a copy of the first
 * with the second: neither changes. False with `r_msg` when the overlap cannot be measured.
 */
bool ED_curve_sheet_interference(Object *a, Object *b, double *r_volume, const char **r_msg);
void ED_operatormacros_curve();
void ED_keymap_curve(wmKeyConfig *keyconf);

/* `editcurve.cc` */

ListBaseT<Nurb> *object_editcurve_get(Object *ob);

KeyBlock *ED_curve_get_edit_shape_key(const Curve *cu);

/**
 * Load editNurb in object.
 */
struct ARegion;

void ED_curve_editnurb_load(Main *bmain, Object *obedit);
/**
 * Make copy in `cu->editnurb`.
 */
void ED_curve_editnurb_make(Object *obedit);
void ED_curve_editnurb_free(Object *obedit);

/**
 * \param dist_px: Maximum distance to pick (in pixels).
 */
bool ED_curve_editnurb_select_pick(bContext *C,
                                   const int mval[2],
                                   int dist_px,
                                   const SelectPick_Params &params);

Nurb *ED_curve_add_nurbs_primitive(
    bContext *C, Object *obedit, float mat[4][4], int type, int newob);

bool ED_curve_nurb_select_check(const View3D *v3d, const Nurb *nu);
int ED_curve_nurb_select_count(const View3D *v3d, const Nurb *nu);
bool ED_curve_nurb_select_all(const Nurb *nu);
bool ED_curve_nurb_deselect_all(Nurb *nu);
void ED_curve_propagate_selected_pts_to_flag2(Curve *cu);
/** Rebuild dependent NURBS edge rows stored in the Curve "surf_link" property. */
void ED_curve_continuity_propagate(Main *bmain, Object *edited);

/**
 * This is used externally, by #OBJECT_OT_join.
 * TODO: shape keys - as with meshes.
 */
wmOperatorStatus ED_curve_join_objects_exec(bContext *C, wmOperator *op);

/* `editcurve_select.cc` */

bool ED_curve_select_check(const View3D *v3d, const EditNurb *editnurb);
bool ED_curve_deselect_all(EditNurb *editnurb);
bool ED_curve_deselect_all_multi_ex(Span<Base *> bases);
bool ED_curve_deselect_all_multi(bContext *C);
bool ED_curve_select_all(EditNurb *editnurb);
bool ED_curve_select_swap(EditNurb *editnurb, bool hide_handles);
int ED_curve_select_count(const View3D *v3d, const EditNurb *editnurb);

/* `editcurve_undo.cc` */

/** Export for ED_undo_sys */
void ED_curve_undosys_type(UndoType *ut);

/* `editfont.cc` */

void ED_curve_editfont_load(Object *obedit);
void ED_curve_editfont_make(Object *obedit);
void ED_curve_editfont_free(Object *obedit);

void ED_text_to_object(bContext *C, const Text *text, bool split_lines);

void ED_curve_beztcpy(EditNurb *editnurb, BezTriple *dst, BezTriple *src, int count);
void ED_curve_bpcpy(EditNurb *editnurb, BPoint *dst, BPoint *src, int count);

/**
 * Return 0 if animation data wasn't changed, 1 otherwise.
 */
int ED_curve_updateAnimPaths(Main *bmain, Curve *cu);

bool ED_curve_active_center(Curve *cu, float center[3]);

/**
 * Text box selection.
 *
 * \return True when pick finds an element or the selection changed.
 */
bool ED_curve_editfont_select_pick(bContext *C,
                                   const int mval[2],
                                   const SelectPick_Params &params);

/* `editfont_undo.cc` */

/** Export for ED_undo_sys. */
void ED_font_undosys_type(UndoType *ut);

/* `editcurve_sketch.cc` */

/**
 * While an interactive sketch is open, undo and redo step through the sketch's own history
 * instead of the file's, which would reload the objects the session is drawing on.
 * \return True when a sketch session took the step.
 */
bool ED_curve_sketch_session_undo(bContext *C, bool redo);

/**
 * Called when an interactive sketch session ends, with the stored sketch (the group
 * #BKE_sketch_write_id writes) as it was when the session started, after each step kept in its
 * history, and as it is now; only the first when nothing changed. Another editor that refers to
 * the sketch's edges, such as a garment piece, follows the edits through these steps.
 */
using SketchSessionEndFn = void (*)(bContext *C, Object *ob, Span<const IDProperty *> states);
void ED_curve_sketch_session_end_listen(SketchSessionEndFn fn);
/** The object of the open sketch session, or null. */
Object *ED_curve_sketch_session_object();

/**
 * Drop the history-replay cache and patch scratch buffers.
 * Call while the file is still alive: on exit, undo, and when another file is read.
 */
void ED_curve_caches_exit();

#if 0
/* debug only */
void printknots(Object *obedit);
#endif

}  // namespace blender
