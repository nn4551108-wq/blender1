/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Sheet body on a #Curve: faces are the surface splines, loops are their
 * boundaries, and a laminar edge is an unshared side. Sewing, patching,
 * fillets, and thickening all edit that one object.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_modifier_types.h"
#include "DNA_node_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_path_utils.hh"
#include "BLI_rect.hh"
#include "BLI_serialize.hh"
#include "BLI_set.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_duplilist.hh"
#include "BKE_geometry_set.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_global.hh"
#include "BKE_main.hh"
#include "BKE_main_invariants.hh"
#include "BKE_mesh.hh"
#include "BKE_node.hh"
#include "BKE_node_tree_update.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_view3d_runtime.hh"
#include "BKE_report.hh"
#include "BKE_sheet_kernel.hh"
#include "BKE_sketch.hh"
#include "BKE_vfont.hh"
#include "BLI_string_utf8.hh"
#include "DNA_vfont_types.h"

#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "GPU_immediate.hh"
#include "GPU_immediate_util.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "BKE_collection.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_scene.hh"
#include "BKE_scene_runtime.hh"
#include "BKE_screen.hh"
#include "BKE_unit.hh"

#include "BLF_api.hh"
#include "BLI_time.hh"
#include "BLT_translation.hh"

#include "ED_curve.hh"
#include "ED_numinput.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include <fmt/format.h>

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_prototypes.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"

/* Sheet kernel declarations currently depend on the editor declarations above. */
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_op.hh"
#include "GEO_sheet_query.hh"

#include "editcurve_sheet_nodes_edit.hh"

#include "ED_object.hh"
#include "ED_select_utils.hh"
#include "ED_view3d.hh"

namespace blender {

/* These implementation fragments depend on declarations in earlier fragments. */
// clang-format off
#include "editcurve_sheet_state_ed.inc"
#include "editcurve_sheet_body_core_ed.inc"
#include "editcurve_sheet_delta_ed.inc"
#include "editcurve_sheet_body_rebuild_ed.inc"
#include "editcurve_sheet_body_patch_build_ed.inc"
#include "editcurve_sheet_body_guides_ed.inc"
#include "editcurve_sheet_body_patch_ops_ed.inc"
#include "editcurve_sheet_nodes_edit.inc"
#include "editcurve_sheet_body_ops_ed.inc"
#include "editcurve_sheet_body_fillet_ed.inc"
#include "editcurve_sheet_body_register.inc"
#include "editcurve_sheet_body_pick.inc"
#include "editcurve_sheet_shell_ed.inc"
#include "editcurve_sheet_chain_ed.inc"
#include "editcurve_sheet_kind_ed.inc"
#include "editcurve_sheet_modal.inc"
#include "editcurve_sheet_body_ray_ed.inc"
#include "editcurve_sheet_body_outline_ed.inc"
#include "editcurve_sheet_body_feature_ed.inc"
#include "editcurve_sheet_extract.inc"
#include "editcurve_sheet_selection_query.inc"
#include "editcurve_sheet_selection_box.inc"
#include "editcurve_sheet_transform.inc"
#include "editcurve_sheet_boolean_modal.inc"
#include "editcurve_sheet_mass_ed.inc"
#include "editcurve_sheet_offset_ed.inc"
#include "editcurve_sheet_patch_map_op.inc"
#include "editcurve_sheet_kernel_ed.inc"
#include "editcurve_sheet_history_ed.inc"
#include "editcurve_sheet_array_ed.inc"
#include "editcurve_sheet_mirror_modal_ed.inc"
#include "editcurve_sheet_topology_ed.inc"
#include "editcurve_sheet_ring_ed.inc"
#include "editcurve_sheet_relief_ed.inc"
#include "editcurve_sheet_deform_ed.inc"
#include "editcurve_sheet_relief_ops_ed.inc"
#include "editcurve_sheet_relief_mesh.inc"
#include "editcurve_sheet_tpms_ed.inc"
// clang-format on

}  // namespace blender
