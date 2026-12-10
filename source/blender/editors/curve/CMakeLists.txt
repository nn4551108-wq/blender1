# SPDX-FileCopyrightText: 2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  ../include
  ../../makesrna
  ../../modifiers
  ../../nodes
  # RNA_prototypes.hh
  ${CMAKE_BINARY_DIR}/source/blender/makesrna
)

set(INC_SYS
)

set(SRC
  curve_ops.cc
  editcurve.cc
  editcurve_add.cc
  editcurve_skin.cc
  editcurve_history_nodes.cc
  editcurve_match.cc
  editcurve_patch.cc
  view_chip.cc
  editcurve_sheet_gizmo.cc
  editcurve_sheet.cc
  editcurve_link.cc
  editcurve_ssi.cc
  editcurve_diagnose.cc
  editcurve_quality.cc
  editcurve_analysis.cc
  editcurve_differential.cc
  editcurve_math_visualization.cc
  editcurve_flange.cc
  editcurve_rows.cc
  editcurve_seam.cc
  editcurve_paint.cc
  editcurve_pen.cc
  editcurve_query.cc
  editcurve_select.cc
  editcurve_sketch.cc
  editcurve_align.cc
  editcurve_undo.cc
  editfont.cc
  editfont_undo.cc
  surf_tess.cpp
  editcurve_trim.cc

  curve_intern.hh
  editcurve_match.hh
  editcurve_sheet_nodes_edit.hh
  surf_tess.h
)

set(LIB
  PRIVATE bf::blenfont
  PRIVATE bf::blenkernel
  PRIVATE bf::animrig
  PRIVATE bf::blenlib
  PRIVATE bf::blentranslation
  PRIVATE bf::depsgraph
  PRIVATE bf::dna
  PRIVATE bf::extern::curve_fit_nd
  PRIVATE bf::gpu
  PRIVATE bf::geometry
  PRIVATE bf::imbuf
  PRIVATE bf::intern::clog
  PRIVATE bf::intern::guardedalloc
  PRIVATE bf::windowmanager
)

if(WITH_INPUT_IME)
  add_definitions(-DWITH_INPUT_IME)
endif()

blender_add_lib(bf_editor_curve "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")

# RNA_prototypes.hh
add_dependencies(bf_editor_curve bf_rna)
