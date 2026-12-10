/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The sheet kernel: a body on a #Curve, its faces the surface splines, its loops their
 * boundaries, and what is done to it (sewing, Booleans, fillets, local edits, reliefs, jewelry).
 * No context, window manager or interface: the operators are in editors/curve/editcurve_sheet.cc, and what they
 * use of this is in GEO_sheet_kernel.hh (GN3 of memo/geometry_nodes_port_plan.md).
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_path_utils.hh"
#include "BLI_rect.hh"
#include "BLI_set.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_string.hh"
#include "BLI_threads.hh"
#include "BLI_vector.hh"

#include "BKE_main.hh"
#include "BKE_curve.hh"
#include "BKE_vfont.hh"
#include "DNA_vfont_types.h"
#include "BLI_string_utf8.hh"
#include "BKE_global.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_mesh.hh"
#include "BKE_attribute.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_sheet_kernel.hh"
#include "BKE_sketch.hh"
#include "BKE_report.hh"

#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"

#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_unit.hh"

#include "BLI_time.hh"

#include <fmt/format.h>

#include "GEO_sheet_op.hh"

#include "GEO_sheet.hh"
#include "GEO_sheet_construct.hh"
#include "GEO_sheet_imprint.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_nodes.hh"
#include "GEO_sheet_planar.hh"
#include "GEO_sheet_query.hh"
#include "GEO_sheet_surface_trim.hh"

namespace blender {

#include "sheet_state.inc"
#include "sheet_body_core.inc"
#include "sheet_delta.inc"
#include "sheet_curve.inc"
#include "sheet_ref.inc"
#include "sheet_body_edges.inc"
#include "sheet_body_sew.inc"
#include "sheet_body_rebuild.inc"
#include "sheet_body_patch_build.inc"
#include "sheet_body_guides.inc"
#include "sheet_body_patch_ops.inc"
#include "sheet_body_offset.inc"
#include "sheet_body_ops.inc"
#include "sheet_body_fillet.inc"
#include "sheet_arrangement.inc"
#include "sheet_local.inc"
#include "sheet_shell.inc"
#include "sheet_roll.inc"
#include "sheet_chain.inc"
#include "sheet_kind.inc"
#include "sheet_corner.inc"
#include "sheet_validate.inc"
#include "sheet_body_ray.inc"
#include "sheet_body_outline.inc"
#include "sheet_body_feature.inc"
#include "sheet_edge_curve.inc"
#include "sheet_planar.inc"
#include "sheet_mass.inc"
#include "sheet_query.inc"
#include "sheet_offset.inc"
#include "sheet_kernel.inc"
#include "sheet_op.inc"
#include "sheet_op_local.inc"
#include "sheet_op_transform.inc"
#include "sheet_history.inc"
#include "sheet_ring.inc"
#include "sheet_relief.inc"
#include "sheet_relief_image.inc"
#include "sheet_relief_raise.inc"
#include "sheet_relief_ops.inc"
#include "sheet_tpms.inc"
#include "sheet_nodes.inc"

}  // namespace blender
