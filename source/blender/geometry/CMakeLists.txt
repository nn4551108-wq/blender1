# SPDX-FileCopyrightText: 2006 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  PUBLIC .
  PUBLIC xpbd
  PUBLIC sheet
  ../makesrna
  ../../../intern/eigen
  ../draw/intern
  ../gpu
)

set(INC_SYS
)

set(SRC
  intern/add_curves_on_mesh.cc
  intern/curve_constraints.cc
  intern/curves_remove_and_split.cc
  intern/extend_curves.cc
  intern/extract_elements.cc
  intern/fillet_curves.cc
  intern/fit_curves.cc
  intern/foreach_geometry.cc
  intern/interpolate_curves.cc
  intern/implicit_field.cc
  intern/implicit_network.cc
  intern/join_geometries.cc
  intern/merge_curves.cc
  intern/merge_layers.cc
  intern/mesh_bevel.cc
  intern/mesh_boolean.cc
  intern/mesh_boolean_manifold.cc
  intern/mesh_copy_selection.cc
  intern/mesh_from_bmesh_operator.cc
  intern/mesh_merge_verts.cc
  intern/mesh_primitive_cuboid.cc
  intern/mesh_primitive_cylinder_cone.cc
  intern/mesh_primitive_grid.cc
  intern/mesh_primitive_line.cc
  intern/mesh_primitive_uv_sphere.cc
  intern/mesh_primitive_ico_sphere.cc
  intern/mesh_selection.cc
  intern/mesh_split_edges.cc
  intern/mesh_to_curve_convert.cc
  intern/mesh_to_volume.cc
  intern/mesh_triangulate.cc
  intern/mix_geometries.cc
  intern/packaging_collision.cc
  intern/packaging_folding.cc
  intern/packaging_pouch.cc
  intern/packaging_closure.cc
  intern/packaging_sweep.cc
  intern/paper_model.cc
  intern/paper_model_layout.cc
  intern/paper_model_texture.cc
  intern/point_merge.cc
  intern/points_to_volume.cc
  intern/randomize.cc
  intern/realize_instances.cc
  intern/reorder.cc
  intern/resample_curves.cc
  intern/reverse_uv_sampler.cc
  intern/separate_geometry.cc
  intern/set_curve_type.cc
  intern/simplify_curves.cc
  intern/smooth_curves.cc
  intern/subdivide_curves.cc
  intern/transform.cc
  intern/trim_curves.cc
  intern/uv_pack.cc
  intern/uv_parametrizer.cc
  intern/volume_grid_resample.cc

  xpbd/intern/xpbd_constraint_coloring.cc
  sheet/intern/sheet_imprint.cc
  sheet/intern/sheet_construct.cc
  sheet/intern/sheet_surface.cc
  sheet/intern/sheet_surface_trim.cc
  sheet/intern/sheet_surface_boolean.cc
  sheet/intern/sheet_surface_fillet.cc
  sheet/intern/sheet_transition.cc
  sheet/intern/sheet_surface_network.cc
  sheet/intern/sheet_kernel.cc
  sheet/intern/sheet_surface_match.cc
  sheet/intern/sheet_surface_flange.cc
  sheet/intern/sheet_match.cc
  sheet/intern/sheet_match_deriv.cc
  sheet/intern/sheet_patch_fill.cc
  sheet/intern/sheet_planar.cc
  sheet/intern/sheet_sketch_feature.cc
  sheet/intern/sheet_evaluate.cc
  sheet/intern/sheet_curve_metrics.cc
  sheet/intern/sheet_ssi.cc

  GEO_add_curves_on_mesh.hh
  GEO_curve_constraints.hh
  GEO_curves_remove_and_split.hh
  GEO_extend_curves.hh
  GEO_extract_elements.hh
  GEO_fillet_curves.hh
  GEO_fit_curves.hh
  GEO_foreach_geometry.hh
  GEO_grid_samplers.hh
  GEO_interpolate_curves.hh
  GEO_implicit_field.hh
  GEO_join_geometries.hh
  GEO_merge_curves.hh
  GEO_merge_layers.hh
  GEO_mesh_bevel.hh
  GEO_mesh_boolean.hh
  GEO_mesh_copy_selection.hh
  GEO_mesh_from_bmesh_operator.hh
  GEO_mesh_merge_verts.hh
  GEO_mesh_primitive_cuboid.hh
  GEO_mesh_primitive_cylinder_cone.hh
  GEO_mesh_primitive_grid.hh
  GEO_mesh_primitive_line.hh
  GEO_mesh_primitive_ico_sphere.hh
  GEO_mesh_primitive_uv_sphere.hh
  GEO_packaging_collision.hh
  GEO_packaging_folding.hh
  GEO_packaging_pouch.hh
  GEO_packaging_closure.hh
  GEO_paper_model.hh
  GEO_paper_model_layout.hh
  GEO_paper_model_texture.hh
  GEO_mesh_selection.hh
  GEO_mesh_split_edges.hh
  GEO_mesh_to_curve.hh
  GEO_mesh_to_volume.hh
  GEO_mesh_triangulate.hh
  GEO_mix_geometries.hh
  GEO_point_merge.hh
  GEO_points_to_volume.hh
  GEO_randomize.hh
  GEO_realize_instances.hh
  GEO_reorder.hh
  GEO_resample_curves.hh
  GEO_reverse_uv_sampler.hh
  GEO_separate_geometry.hh
  GEO_set_curve_type.hh
  GEO_simplify_curves.hh
  GEO_smooth_curves.hh
  GEO_subdivide_curves.hh
  GEO_transform.hh
  GEO_trim_curves.hh
  GEO_uv_pack.hh
  GEO_uv_parametrizer.hh
  GEO_volume_grid_resample.hh

  sheet/GEO_sheet.hh
  sheet/GEO_sheet_imprint.hh
  sheet/GEO_sheet_construct.hh
  sheet/GEO_sheet_surface.hh
  sheet/GEO_sheet_surface_trim.hh
  sheet/GEO_sheet_surface_boolean.hh
  sheet/GEO_sheet_surface_fillet.hh
  sheet/GEO_sheet_transition.hh
  sheet/GEO_sheet_surface_network.hh
  sheet/GEO_sheet_kernel.hh
  sheet/GEO_sheet_surface_match.hh
  sheet/GEO_sheet_surface_flange.hh
  sheet/GEO_sheet_match.hh
  sheet/GEO_sheet_nodes.hh
  sheet/GEO_sheet_op.hh
  sheet/GEO_sheet_patch_fill.hh
  sheet/GEO_sheet_planar.hh
  sheet/GEO_sheet_query.hh
  sheet/GEO_sheet_sketch_feature.hh
  sheet/GEO_sheet_ssi.hh
  xpbd/GEO_xpbd_constraint_align_rotations.hh
  xpbd/GEO_xpbd_constraint_collision_edge.hh
  xpbd/GEO_xpbd_constraint_collision_face.hh
  xpbd/GEO_xpbd_constraint_coloring.hh
  xpbd/GEO_xpbd_constraint_coloring_utils.hh
  xpbd/GEO_xpbd_constraint_damping_angular.hh
  xpbd/GEO_xpbd_constraint_damping_linear.hh
  xpbd/GEO_xpbd_constraint_distance.hh
  xpbd/GEO_xpbd_constraint_friction_edge.hh
  xpbd/GEO_xpbd_constraint_friction_face.hh
  xpbd/GEO_xpbd_constraint_math.hh
  xpbd/GEO_xpbd_constraint_pin_position.hh
  xpbd/GEO_xpbd_constraint_pin_rotation.hh
  xpbd/GEO_xpbd_constraint_rod_bend_twist.hh
  xpbd/GEO_xpbd_constraint_rod_stretch_shear.hh
  xpbd/GEO_xpbd_constraint_set.hh
  xpbd/GEO_xpbd_constraint_set_params.hh
  xpbd/GEO_xpbd_constraint_set_templated.hh
  xpbd/GEO_xpbd_geometry_ref.hh
  xpbd/GEO_xpbd_updater_gauss_seidel.hh
  xpbd/GEO_xpbd_updater_velocity.hh

  intern/mesh_boolean_intern.hh
  intern/mesh_boolean_manifold.hh
)

set(LIB
  PRIVATE bf::blenkernel
  PRIVATE bf::blenlib
  PRIVATE bf::blentranslation
  PRIVATE bf::bmesh
  PRIVATE bf::dna
  PRIVATE bf::functions
  PRIVATE bf::imbuf
  PRIVATE bf::nodes
  PRIVATE bf::intern::guardedalloc
  PRIVATE bf::intern::profile
  PRIVATE bf::extern::curve_fit_nd
  PRIVATE bf::dependencies::optional::manifold
  PRIVATE bf::dependencies::optional::gmp
)

if(WITH_UV_SLIM)
  list(APPEND INC
    ../../../intern/slim
  )
  add_definitions(-DWITH_UV_SLIM)
endif()

if(WITH_MANIFOLD)
  add_definitions(-DWITH_MANIFOLD)
endif()

blender_add_lib(bf_geometry "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")
add_library(bf::geometry ALIAS bf_geometry)

if(WITH_GTESTS)
  set(TEST_INC
  )
  set(TEST_SRC
    tests/GEO_grid_samplers_test.cc
    tests/GEO_interpolate_curves_test.cc
    tests/GEO_merge_curves_test.cc
    tests/GEO_rasterize_points_test.cc
    tests/GEO_realize_instances_test.cc

    tests/GEO_test_utils.hh
  )
  set(TEST_LIB
    PRIVATE bf::intern::clog
  )
  blender_add_test_suite_lib(bf_geometry_tests "${TEST_SRC}" "${INC};${TEST_INC}" "${INC_SYS}" "${LIB};${TEST_LIB}")
endif()
