/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 * 
 * NURBS Surface Boolean Operations
 * 
 * This implements mesh-based boolean operations for NURBS surfaces.
 * Workflow: NURBS → Mesh → Boolean → Result Mesh
 */

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_displist.h"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_curve.hh"
#include "ED_object.hh"
#include "ED_screen.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"

#include "BLI_vector.hh"
#include "BLI_array.hh"

#include "GEO_mesh_boolean.hh"

using blender::Array;
using blender::Vector;

/* -------------------------------------------------------------------- */
/** \name NURBS Surface Boolean Operator
 * \{ */


#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

namespace blender {
enum eSurfaceBooleanOperation {
  SURFACE_BOOLEAN_UNION = 0,
  SURFACE_BOOLEAN_INTERSECT = 1,
  SURFACE_BOOLEAN_DIFFERENCE = 2,
};

static const EnumPropertyItem surface_boolean_operation_items[] = {
    {SURFACE_BOOLEAN_UNION, "UNION", 0, "Union", "Combine two surfaces"},
    {SURFACE_BOOLEAN_INTERSECT, "INTERSECT", 0, "Intersect", "Keep only overlapping region"},
    {SURFACE_BOOLEAN_DIFFERENCE, "DIFFERENCE", 0, "Difference", "Subtract second surface from first"},
    {0, nullptr, 0, nullptr, nullptr},
};

/**
 * Convert NURBS surface to high-resolution mesh
 */
static Mesh *nurbs_surface_to_mesh(Main *bmain, Object *ob, int resolution_u, int resolution_v)
{
  if (ob->type != OB_SURF) {
    return nullptr;
  }

  Curve *cu = id_cast<Curve *>(ob->data);
  
  /* Temporarily set resolution */
  short old_resolu = cu->resolu;
  short old_resolv = cu->resolv;
  cu->resolu = resolution_u;
  cu->resolv = resolution_v;
  
  /* Generate displist */
  BKE_displist_make_curveTypes(bmain->eval_ctx.depsgraph, bmain->curscene, ob, false);
  
  /* Convert to mesh */
  Mesh *mesh = BKE_mesh_new_from_object_to_bmain(bmain, ob, true);
  
  /* Restore original resolution */
  cu->resolu = old_resolu;
  cu->resolv = old_resolv;
  
  return mesh;
}

/**
 * Get the second selected surface object (not the active one)
 */
static Object *get_other_selected_surface(bContext *C, Object *active_ob)
{
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (ob != active_ob && ob->type == OB_SURF) {
      return ob;
    }
  }
  CTX_DATA_END;
  
  return nullptr;
}

static int surface_boolean_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  
  /* Get operation parameters */
  eSurfaceBooleanOperation operation = static_cast<eSurfaceBooleanOperation>(
      RNA_enum_get(op->ptr, "operation"));
  int resolution_u = RNA_int_get(op->ptr, "resolution_u");
  int resolution_v = RNA_int_get(op->ptr, "resolution_v");
  
  /* Get active and second selected surface */
  Object *ob_active = CTX_data_active_object(C);
  if (!ob_active || ob_active->type != OB_SURF) {
    BKE_report(op->reports, RPT_ERROR, "Active object must be a NURBS surface");
    return OPERATOR_CANCELLED;
  }
  
  Object *ob_other = get_other_selected_surface(C, ob_active);
  if (!ob_other) {
    BKE_report(op->reports, RPT_ERROR, "Select two NURBS surfaces");
    return OPERATOR_CANCELLED;
  }
  
  /* Convert both surfaces to mesh */
  Mesh *mesh_a = nurbs_surface_to_mesh(bmain, ob_active, resolution_u, resolution_v);
  Mesh *mesh_b = nurbs_surface_to_mesh(bmain, ob_other, resolution_u, resolution_v);
  
  if (!mesh_a || !mesh_b) {
    BKE_report(op->reports, RPT_ERROR, "Failed to convert surfaces to mesh");
    if (mesh_a) BKE_id_free(bmain, mesh_a);
    if (mesh_b) BKE_id_free(bmain, mesh_b);
    return OPERATOR_CANCELLED;
  }
  
  /* Prepare for boolean operation */
  Vector<const Mesh *> meshes = {mesh_a, mesh_b};
  Vector<float4x4> transforms = {ob_active->object_to_world(), ob_other->object_to_world()};
  
  /* Material remaps (simple case: no remapping) */
  Vector<Array<short>> material_remaps;
  material_remaps.append(Array<short>(mesh_a->totcol));
  material_remaps.append(Array<short>(mesh_b->totcol));
  for (int i = 0; i < mesh_a->totcol; i++) {
    material_remaps[0][i] = i;
  }
  for (int i = 0; i < mesh_b->totcol; i++) {
    material_remaps[1][i] = i;
  }
  
  /* Set up boolean parameters */
  blender::geometry::boolean::BooleanOpParameters bool_params;
  switch (operation) {
    case SURFACE_BOOLEAN_UNION:
      bool_params.boolean_mode = blender::geometry::boolean::Operation::Union;
      break;
    case SURFACE_BOOLEAN_INTERSECT:
      bool_params.boolean_mode = blender::geometry::boolean::Operation::Intersect;
      break;
    case SURFACE_BOOLEAN_DIFFERENCE:
      bool_params.boolean_mode = blender::geometry::boolean::Operation::Difference;
      break;
  }
  bool_params.no_self_intersections = true;
  bool_params.watertight = true;
  bool_params.no_nested_components = true;
  
  /* Perform boolean operation */
  blender::geometry::boolean::BooleanError error = blender::geometry::boolean::BooleanError::NoError;
  Mesh *result_mesh = blender::geometry::boolean::mesh_boolean(
      meshes,
      transforms,
      material_remaps,
      bool_params,
      blender::geometry::boolean::Solver::Float,
      nullptr,
      &error);
  
  /* Clean up temporary meshes */
  BKE_id_free(bmain, mesh_a);
  BKE_id_free(bmain, mesh_b);
  
  if (!result_mesh) {
    BKE_report(op->reports, RPT_ERROR, "Boolean operation failed");
    return OPERATOR_CANCELLED;
  }
  
  if (error != blender::geometry::boolean::BooleanError::NoError) {
    BKE_report(op->reports, RPT_WARNING, "Boolean operation completed with warnings");
  }
  
  /* Create result object */
  Object *ob_result = BKE_object_add_only_object(bmain, OB_MESH, "BooleanResult");
  ob_result->data = id_cast<ID *>(result_mesh);
  ob_result->loc[0] = ob_active->loc[0];
  ob_result->loc[1] = ob_active->loc[1];
  ob_result->loc[2] = ob_active->loc[2];
  
  /* Add to scene */
  BKE_collection_object_add_from(bmain, scene, ob_active, ob_result);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  
  /* Select result */
  BKE_view_layer_base_deselect_all(scene, view_layer);
  Base *base_result = BKE_view_layer_base_find(view_layer, ob_result);
  if (base_result) {
    BKE_view_layer_base_select_and_set_active(view_layer, base_result);
  }
  
  /* Notify */
  DEG_id_tag_update(&ob_result->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob_result);
  
  BKE_reportf(op->reports, RPT_INFO, "Boolean operation completed: %d vertices, %d faces",
              result_mesh->verts_num, result_mesh->faces_num);
  
  return OPERATOR_FINISHED;
}

static int surface_boolean_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  /* Check if we have two surfaces selected */
  Object *ob_active = CTX_data_active_object(C);
  if (!ob_active || ob_active->type != OB_SURF) {
    BKE_report(op->reports, RPT_ERROR, "Active object must be a NURBS surface");
    return OPERATOR_CANCELLED;
  }
  
  Object *ob_other = get_other_selected_surface(C, ob_active);
  if (!ob_other) {
    BKE_report(op->reports, RPT_ERROR, "Select two NURBS surfaces");
    return OPERATOR_CANCELLED;
  }
  
  return surface_boolean_exec(C, op);
}

void SURFACE_OT_boolean_mesh(wmOperatorType *ot)
{
  /* identifiers */
  ot->name = "Boolean (Mesh)";
  ot->description = "Tessellate two NURBS surfaces and boolean the meshes. The result is a mesh object";
  ot->idname = "SURFACE_OT_boolean_mesh";
  
  /* api callbacks */
  ot->invoke = surface_boolean_invoke;
  ot->exec = surface_boolean_exec;
  ot->poll = ED_operator_editsurfcurve;
  
  /* flags */
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  
  /* properties */
  RNA_def_enum(ot->srna,
               "operation",
               surface_boolean_operation_items,
               SURFACE_BOOLEAN_UNION,
               "Operation",
               "Boolean operation to perform");
  
  RNA_def_int(ot->srna,
              "resolution_u",
              16,
              4,
              64,
              "Resolution U",
              "Tessellation resolution in U direction",
              4,
              64);
  
  RNA_def_int(ot->srna,
              "resolution_v",
              16,
              4,
              64,
              "Resolution V",
              "Tessellation resolution in V direction",
              4,
              64);
}

/** \} */

}  // namespace blender
