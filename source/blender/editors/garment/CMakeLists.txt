# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  ../include
  ../../makesrna

  # RNA_prototypes.hh
  ${CMAKE_BINARY_DIR}/source/blender/makesrna
)

set(INC_SYS
)

set(SRC
  garment_ops.cc
  garment_arrangement.cc
  garment_edit_ops.cc
  garment_board_draw.cc
  garment_board_zones.cc
  garment_draw_tool.cc
  garment_mirror_ops.cc
  garment_tee_ops.cc
  garment_piece_edit.cc
  garment_notch_tool.cc
  garment_allowance_tool.cc
  garment_dart_tool.cc
  garment_grain_tool.cc
  garment_dxf_import_ops.cc
  garment_inspect_panel.cc
  garment_board_pick.cc
  garment_seam_edit.cc
  garment_sew_tool.cc
  garment_seam_draw.cc
  garment_build.cc
  garment_cache.cc
  garment_carry.cc
  garment_init.cc
  garment_ui.cc
  garment_workspace.cc

  garment_intern.hh
)

set(LIB
  PRIVATE bf::blenfont
  PRIVATE bf::blenkernel
  PRIVATE bf::blenlib
  PRIVATE bf::blentranslation
  PRIVATE bf::depsgraph
  PRIVATE bf::dna
  PRIVATE bf::gpu
  PRIVATE bf::intern::guardedalloc
  PRIVATE bf::windowmanager
)

blender_add_lib(bf_editor_garment "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")
add_dependencies(bf_editor_garment bf_rna)
