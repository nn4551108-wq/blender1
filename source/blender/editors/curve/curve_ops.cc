/* SPDX-FileCopyrightText: 2009 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 */

#include <cstdlib>

#include "RNA_access.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_curve.hh"
#include "ED_screen.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"
#include "editcurve_sheet_nodes_edit.hh"
#include "view_chip.hh"

namespace blender {

/************************* registration ****************************/

void ED_operatortypes_curve()
{
  WM_operatortype_append(FONT_OT_text_insert);
  WM_operatortype_append(FONT_OT_line_break);

  WM_operatortype_append(FONT_OT_case_toggle);
  WM_operatortype_append(FONT_OT_case_set);
  WM_operatortype_append(FONT_OT_style_toggle);
  WM_operatortype_append(FONT_OT_style_set);

  WM_operatortype_append(FONT_OT_select_all);

  WM_operatortype_append(FONT_OT_text_copy);
  WM_operatortype_append(FONT_OT_text_cut);
  WM_operatortype_append(FONT_OT_text_paste);
  WM_operatortype_append(FONT_OT_text_paste_from_file);
  WM_operatortype_append(FONT_OT_text_insert_unicode);

  WM_operatortype_append(FONT_OT_selection_set);
  WM_operatortype_append(FONT_OT_select_word);

  WM_operatortype_append(FONT_OT_move);
  WM_operatortype_append(FONT_OT_move_select);
  WM_operatortype_append(FONT_OT_delete);

  WM_operatortype_append(FONT_OT_change_character);
  WM_operatortype_append(FONT_OT_change_spacing);

  WM_operatortype_append(FONT_OT_open);
  WM_operatortype_append(FONT_OT_unlink);

  WM_operatortype_append(FONT_OT_textbox_add);
  WM_operatortype_append(FONT_OT_textbox_remove);

  WM_operatortype_append(CURVE_OT_hide);
  WM_operatortype_append(CURVE_OT_reveal);

  WM_operatortype_append(CURVE_OT_separate);
  WM_operatortype_append(CURVE_OT_split);
  WM_operatortype_append(CURVE_OT_duplicate);
  WM_operatortype_append(CURVE_OT_delete);
  WM_operatortype_append(CURVE_OT_dissolve_verts);

  WM_operatortype_append(CURVE_OT_spline_type_set);
  WM_operatortype_append(CURVE_OT_radius_set);
  WM_operatortype_append(CURVE_OT_spline_weight_set);
  WM_operatortype_append(CURVE_OT_handle_type_set);
  WM_operatortype_append(CURVE_OT_normals_make_consistent);
  WM_operatortype_append(CURVE_OT_decimate);
  WM_operatortype_append(CURVE_OT_shade_smooth);
  WM_operatortype_append(CURVE_OT_shade_flat);
  WM_operatortype_append(CURVE_OT_tilt_clear);

  WM_operatortype_append(CURVE_OT_primitive_bezier_curve_add);
  WM_operatortype_append(CURVE_OT_primitive_bezier_circle_add);
  WM_operatortype_append(CURVE_OT_primitive_nurbs_curve_add);
  WM_operatortype_append(CURVE_OT_primitive_nurbs_circle_add);
  WM_operatortype_append(CURVE_OT_primitive_nurbs_path_add);
  WM_operatortype_append(CURVE_OT_sketch_add);
  WM_operatortype_append(CURVE_OT_sketch_solve);
  WM_operatortype_append(CURVE_OT_sketch_edit);
  WM_operatortype_append(CURVE_OT_sketch_enter);
  WM_operatortype_append(CURVE_OT_sketch_constrain);
  WM_operatortype_append(CURVE_OT_sketch_snap_filter);
  WM_operatortype_append(CURVE_OT_sketch_select_mode);
  WM_operatortype_append(CURVE_OT_sketch_transform);
  WM_operatortype_append(CURVE_OT_sketch_surface);
  WM_operatortype_append(CURVE_OT_sketch_auto_update);
  WM_operatortype_append(CURVE_OT_sketch_toggle_constraints);
  WM_operatortype_append(CURVE_OT_sketch_ref_style);
  WM_operatortype_append(CURVE_OT_sketch_auto_ref);
  WM_operatortype_append(CURVE_OT_sketch_text);
  WM_operatortype_append(CURVE_OT_sketch_parameter_edit);
  WM_operatortype_append(CURVE_OT_sketch_pattern_edit);
  WM_operatortype_append(CURVE_OT_sketch_region_pick);
  WM_operatortype_append(CURVE_OT_sketch_extrude);
  WM_operatortype_append(CURVE_OT_sketch_planar);
  WM_operatortype_append(CURVE_OT_sketch_plane_from_face);
  WM_operatortype_append(CURVE_OT_sketch_use_face_edges);
  WM_operatortype_append(CURVE_OT_sketch_use_sheet_refs);
  WM_operatortype_append(CURVE_OT_sketch_refresh_links);
  WM_operatortype_append(CURVE_OT_sketch_offset);
  WM_operatortype_append(CURVE_OT_sketch_imprint_on_face);
  WM_operatortype_append(CURVE_OT_sketch_relief_displace);
  WM_operatortype_append(CURVE_OT_sketch_selftest);
  WM_operatortype_append(CURVE_OT_continuity_query);
  WM_operatortype_append(CURVE_OT_circle_two_point);
  WM_operatortype_append(CURVE_OT_circle_three_point);
  WM_operatortype_append(CURVE_OT_circle_tangent);
  WM_operatortype_append(CURVE_OT_arc_center);
  WM_operatortype_append(CURVE_OT_arc_three_point);
  WM_operatortype_append(CURVE_OT_arc_tangent);
  WM_operatortype_append(CURVE_OT_polygon_regular);
  WM_operatortype_append(CURVE_OT_ellipse);
  WM_operatortype_append(CURVE_OT_spiral);
  WM_operatortype_append(CURVE_OT_rectangle_corner);
  WM_operatortype_append(CURVE_OT_rectangle_center);
  WM_operatortype_append(CURVE_OT_rectangle_three_point);
  WM_operatortype_append(CURVE_OT_bridge_curve);
  WM_operatortype_append(CURVE_OT_curve_trim);
  WM_operatortype_append(CURVE_OT_insert_cv);
  WM_operatortype_append(CURVE_OT_bridge);
  WM_operatortype_append(CURVE_OT_bridge_edge);
  WM_operatortype_append(CURVE_OT_bridge_vertex);
  WM_operatortype_append(CURVE_OT_cut_curve);
  WM_operatortype_append(CURVE_OT_fillet_curve);
  WM_operatortype_append(CURVE_OT_extend_curve);
  WM_operatortype_append(CURVE_OT_offset_curve);
  WM_operatortype_append(CURVE_OT_offset_region);
  WM_operatortype_append(CURVE_OT_slot);
  WM_operatortype_append(CURVE_OT_slide_cv);
  WM_operatortype_append(CURVE_OT_align_vertex);
  WM_operatortype_append(CURVE_OT_deform_curve);
  WM_operatortype_append(CURVE_OT_project_outline);
  WM_operatortype_append(CURVE_OT_project_curve);
  WM_operatortype_append(CURVE_OT_copy_with_placement);
  WM_operatortype_append(CURVE_OT_paste_with_placement);
  WM_operatortype_append(CURVE_OT_place);
  WM_operatortype_append(CURVE_OT_dimension);
  WM_operatortype_append(CURVE_OT_measure_radius);

  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_curve_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_circle_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_surface_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_cylinder_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_sphere_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_torus_add);
  WM_operatortype_append(SURFACE_OT_primitive_nurbs_surface_trim_add);
  /* Trim creation operators */
  WM_operatortype_append(SURFACE_OT_trim_add_square);
  WM_operatortype_append(SURFACE_OT_trim_add_circle);
  WM_operatortype_append(SURFACE_OT_loft);
  WM_operatortype_append(SURFACE_OT_sweep_rail);
  WM_operatortype_append(SURFACE_OT_birail);
  WM_operatortype_append(SURFACE_OT_trirail);
  WM_operatortype_append(SURFACE_OT_revolve);
  WM_operatortype_append(SURFACE_OT_extrude_curve);
  WM_operatortype_append(SURFACE_OT_offset);
  WM_operatortype_append(SURFACE_OT_rebuild);
  WM_operatortype_append(SURFACE_OT_elevate_order);
  WM_operatortype_append(SURFACE_OT_insert_knot);
  WM_operatortype_append(SURFACE_OT_smooth_interior);
  WM_operatortype_append(SURFACE_OT_quality_check);
  WM_operatortype_append(SURFACE_OT_role_set);
  WM_operatortype_append(SURFACE_OT_seam_check);
  WM_operatortype_append(SURFACE_OT_select_boundary_row);
  WM_operatortype_append(SURFACE_OT_row_slide);
  WM_operatortype_append(SURFACE_OT_row_align);
  WM_operatortype_append(SURFACE_OT_symmetry_plane_rows);
  WM_operatortype_append(SURFACE_OT_analysis_light);
  WM_operatortype_append(SURFACE_OT_differential_geometry);
  WM_operatortype_append(SURFACE_OT_flange);
  WM_operatortype_append(SURFACE_OT_hem);
  WM_operatortype_append(SURFACE_OT_gap);
  ED_surface_gap_draw_register();
  ED_surface_rows_draw_register();
  WM_operatortype_append(SURFACE_OT_trim_by_curve);
  WM_operatortype_append(SURFACE_OT_trim_by_surface);
  WM_operatortype_append(SURFACE_OT_split_by_intersection);
  WM_operatortype_append(SURFACE_OT_intersection_curve);
  WM_operatortype_append(SURFACE_OT_untrim);
  WM_operatortype_append(SURFACE_OT_split);
  WM_operatortype_append(SURFACE_OT_fillet);
  WM_operatortype_append(SURFACE_OT_boolean);
  WM_operatortype_append(SURFACE_OT_match);
  WM_operatortype_append(SURFACE_OT_blend);
  WM_operatortype_append(SURFACE_OT_center_fill);
  WM_operatortype_append(SURFACE_OT_continuity_check);
  WM_operatortype_append(SURFACE_OT_match_blend_tweak);
  WM_operatortype_append(SURFACE_OT_fit_mesh);
  WM_operatortype_append(SURFACE_OT_fillet_variable);
  WM_operatortype_append(SURFACE_OT_corner_patch);
  WM_operatortype_append(SURFACE_OT_patch_fill);
  WM_operatortype_append(SURFACE_OT_sheet_sew);
  WM_operatortype_append(SURFACE_OT_sheet_boolean);
  WM_operatortype_append(SURFACE_OT_sheet_edge_fillet);
  WM_operatortype_append(SURFACE_OT_sheet_extend);
  WM_operatortype_append(SURFACE_OT_sheet_check);
  WM_operatortype_append(SURFACE_OT_sheet_thicken);
  WM_operatortype_append(SURFACE_OT_sheet_hollow);
  WM_operatortype_append(SURFACE_OT_sheet_measure);
  WM_operatortype_append(SURFACE_OT_sheet_edge_set);
  WM_operatortype_append(SURFACE_OT_sheet_select);
  WM_operatortype_append(SURFACE_OT_sheet_select_mode);
  WM_operatortype_append(SURFACE_OT_sheet_select_box);
  WM_operatortype_append(SURFACE_OT_sheet_transform);
  WM_operatortype_append(SURFACE_OT_sheet_duplicate);
  WM_operatortype_append(SURFACE_OT_sheet_duplicate_project);
  WM_operatortype_append(SURFACE_OT_sheet_pull_face);
  WM_operatortype_append(SURFACE_OT_sheet_offset_face);
  WM_operatortype_append(SURFACE_OT_sheet_repatch);
  WM_operatortype_append(SURFACE_OT_sheet_draft_face);
  WM_operatortype_append(SURFACE_OT_sheet_delete_face);
  WM_operatortype_append(SURFACE_OT_sheet_faces_change);
  WM_operatortype_append(SURFACE_OT_sheet_local_last);
  WM_operatortype_append(SURFACE_OT_sheet_blend_set);
  WM_operatortype_append(SURFACE_OT_sheet_blends_fix);
  WM_operatortype_append(SURFACE_OT_sheet_body_hollow);
  WM_operatortype_append(SURFACE_OT_sheet_shell);
  WM_operatortype_append(SURFACE_OT_sheet_stones);
  WM_operatortype_append(SURFACE_OT_sheet_wrap);
  WM_operatortype_append(SURFACE_OT_sheet_flow);
  WM_operatortype_append(SURFACE_OT_sheet_deform);
  WM_operatortype_append(SURFACE_OT_sheet_relief_raise);
  WM_operatortype_append(SURFACE_OT_sheet_relief_mesh);
  WM_operatortype_append(SURFACE_OT_sheet_relief_layer);
  WM_operatortype_append(SURFACE_OT_sheet_ring);
  WM_operatortype_append(SURFACE_OT_sheet_ring_size);
  WM_operatortype_append(SURFACE_OT_sheet_prongs);
  WM_operatortype_append(SURFACE_OT_sheet_bezel);
  WM_operatortype_append(SURFACE_OT_sheet_gem);
  WM_operatortype_append(SURFACE_OT_sheet_engrave);
  WM_operatortype_append(SURFACE_OT_sheet_mirror);
  WM_operatortype_append(SURFACE_OT_sheet_mirror_confirm);
  WM_operatortype_append(SURFACE_OT_sheet_array);
  WM_operatortype_append(SURFACE_OT_sheet_array_instance_suppress);
  WM_operatortype_append(SURFACE_OT_sheet_array_dissolve);
  WM_operatortype_append(SURFACE_OT_sheet_split_plane);
  WM_operatortype_append(SURFACE_OT_sheet_slice);
  WM_operatortype_append(SURFACE_OT_sheet_trim);
  WM_operatortype_append(SURFACE_OT_sheet_imprint_curve);
  WM_operatortype_append(SURFACE_OT_sheet_split_face);
  WM_operatortype_append(SURFACE_OT_sheet_topology);
  WM_operatortype_append(SURFACE_OT_sheet_radius_law);
  WM_operatortype_append(SURFACE_OT_sheet_move_face);
  WM_operatortype_append(SURFACE_OT_continuity_link);
  WM_operatortype_append(SURFACE_OT_curve_on_surf_project);
  WM_operatortype_append(SURFACE_OT_curve_on_surf_pull);
  WM_operatortype_append(SURFACE_OT_curve_on_surf_offset);
  WM_operatortype_append(SURFACE_OT_curve_on_surf_blend);
  WM_operatortype_append(SURFACE_OT_shared_edge_add);
  WM_operatortype_append(SURFACE_OT_history_replay);
  WM_operatortype_append(SURFACE_OT_history_suppress);
  WM_operatortype_append(SURFACE_OT_history_rollback);
  WM_operatortype_append(SURFACE_OT_history_dimension);
  WM_operatortype_append(SURFACE_OT_history_to_node_group);
  WM_operatortype_append(SURFACE_OT_sheet_node_pick);
  WM_operatortype_append(SURFACE_OT_sheet_node_rollback);
  WM_operatortype_append(SURFACE_OT_history_chip);
  WM_operatortype_append(SURFACE_OT_box_corner);
  WM_operatortype_append(SURFACE_OT_box_center);
  WM_operatortype_append(SURFACE_OT_box_three_point);
  WM_operatortype_append(SURFACE_OT_pipe);
  WM_operatortype_append(SURFACE_OT_square);
  WM_operatortype_append(SURFACE_OT_xnurbs);
  WM_operatortype_append(SURFACE_OT_constrained);
  WM_operatortype_append(SURFACE_OT_draft_face);
  WM_operatortype_append(SURFACE_OT_thicken_face);
  WM_operatortype_append(SURFACE_OT_delete_face);
  WM_operatortype_append(SURFACE_OT_remove_fillets);
  WM_operatortype_append(SURFACE_OT_unjoin_faces);
  WM_operatortype_append(SURFACE_OT_isoparam);
  WM_operatortype_append(SURFACE_OT_unwrap_face);
  WM_operatortype_append(SURFACE_OT_find_boundary);
  WM_operatortype_append(SURFACE_OT_complete_edge);

  WM_operatortype_append(CURVE_OT_smooth);
  WM_operatortype_append(CURVE_OT_smooth_weight);
  WM_operatortype_append(CURVE_OT_smooth_radius);
  WM_operatortype_append(CURVE_OT_smooth_tilt);

  WM_operatortype_append(CURVE_OT_de_select_first);
  WM_operatortype_append(CURVE_OT_de_select_last);
  WM_operatortype_append(CURVE_OT_select_all);
  WM_operatortype_append(CURVE_OT_select_linked);
  WM_operatortype_append(CURVE_OT_select_linked_pick);
  WM_operatortype_append(CURVE_OT_select_row);
  WM_operatortype_append(CURVE_OT_select_next);
  WM_operatortype_append(CURVE_OT_select_previous);
  WM_operatortype_append(CURVE_OT_select_more);
  WM_operatortype_append(CURVE_OT_select_less);
  WM_operatortype_append(CURVE_OT_select_random);
  WM_operatortype_append(CURVE_OT_select_nth);
  WM_operatortype_append(CURVE_OT_select_similar);
  WM_operatortype_append(CURVE_OT_select_loop);
  WM_operatortype_append(CURVE_OT_shortest_path_pick);

  WM_operatortype_append(CURVE_OT_switch_direction);
  WM_operatortype_append(CURVE_OT_subdivide);
  WM_operatortype_append(CURVE_OT_make_segment);
  WM_operatortype_append(CURVE_OT_spin);
  WM_operatortype_append(CURVE_OT_vertex_add);
  WM_operatortype_append(CURVE_OT_draw);
  WM_operatortype_append(CURVE_OT_pen);
  WM_operatortype_append(CURVE_OT_extrude);
  WM_operatortype_append(CURVE_OT_cyclic_toggle);

  WM_operatortype_append(CURVE_OT_match_texture_space);
  WM_operatortype_append(CURVE_OT_nurbs_diagnose);
  WM_operatortype_append(CURVE_OT_math_visualization_fit_nurbs);
  WM_operatortype_append(SURFACE_OT_tpms_patch_network_import);
  WM_operatortype_append(SURFACE_OT_tpms_patch_network_publish);
}

void ED_operatormacros_curve()
{
  wmOperatorType *ot;
  wmOperatorTypeMacro *otmacro;

  ot = WM_operatortype_append_macro("CURVE_OT_duplicate_move",
                                    "Add Duplicate",
                                    "Duplicate curve and move",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  WM_operatortype_macro_define(ot, "CURVE_OT_duplicate");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);

  ot = WM_operatortype_append_macro("CURVE_OT_extrude_move",
                                    "Extrude Curve and Move",
                                    "Extrude curve and move result",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  WM_operatortype_macro_define(ot, "CURVE_OT_extrude");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
  RNA_boolean_set(otmacro->ptr, "mirror", false);

  /* Shift+D on a sheet with something selected on it duplicates that selection. The poll of the
   * duplicate fails without a selection, and Shift+D duplicates the objects. */
  ot = WM_operatortype_append_macro(
      "SURFACE_OT_sheet_duplicate_move",
                                    "Duplicate Sheet Elements",
                                    "Copy the selected sheet edges, faces and vertices and move them",
                                    OPTYPE_UNDO | OPTYPE_REGISTER);
  WM_operatortype_macro_define(ot, "SURFACE_OT_sheet_duplicate");
  otmacro = WM_operatortype_macro_define(ot, "TRANSFORM_OT_translate");
  RNA_boolean_set(otmacro->ptr, "use_proportional_edit", false);
}

void ED_keymap_curve(wmKeyConfig *keyconf)
{
  /* only set in editmode font, by space_view3d listener */
  wmKeyMap *keymap = WM_keymap_ensure(keyconf, "Font", SPACE_EMPTY, RGN_TYPE_WINDOW);
  keymap->poll = ED_operator_editfont;

  /* only set in editmode curve, by space_view3d listener */
  keymap = WM_keymap_ensure(keyconf, "Curve", SPACE_EMPTY, RGN_TYPE_WINDOW);
  keymap->poll = ED_operator_editsurfcurve;

  curve_pen_modal_keymap(keyconf);
  sketch_edit_modal_keymap(keyconf);
}

}  // namespace blender
