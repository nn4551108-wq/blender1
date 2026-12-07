# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  .
  ../common
  ../../editors/include
  ../../makesrna
  ${CMAKE_BINARY_DIR}/source/blender/makesrna
)

set(INC_SYS
)

set(SRC
  IO_fbx.cc
  exporter/fbx_export.cc
  exporter/fbx_export_anim.cc
  exporter/fbx_export_material.cc
  exporter/fbx_export_mesh.cc
  exporter/fbx_export_scene.cc
  exporter/fbx_export_skin.cc
  exporter/fbx_export_transform.cc
  exporter/fbx_export_util.cc
  importer/fbx_import.cc
  importer/fbx_import_anim.cc
  importer/fbx_import_armature.cc
  importer/fbx_import_material.cc
  importer/fbx_import_mesh.cc
  importer/fbx_import_util.cc

  IO_fbx.hh
  exporter/fbx_export.hh
  exporter/fbx_export_anim.hh
  exporter/fbx_export_material.hh
  exporter/fbx_export_mesh.hh
  exporter/fbx_export_scene.hh
  exporter/fbx_export_skin.hh
  exporter/fbx_export_transform.hh
  exporter/fbx_export_util.hh
  importer/fbx_import.hh
  importer/fbx_import_anim.hh
  importer/fbx_import_armature.hh
  importer/fbx_import_material.hh
  importer/fbx_import_mesh.hh
  importer/fbx_import_util.hh
)

set(LIB
  PRIVATE bf::animrig
  PRIVATE bf::blenkernel
  PRIVATE bf::blenlib
  PRIVATE bf::blentranslation
  PRIVATE bf::bmesh
  PRIVATE bf::depsgraph
  PRIVATE bf::dna
  PRIVATE bf::geometry
  PRIVATE bf::nodes
  PRIVATE bf::imbuf
  PRIVATE bf::intern::clog
  PRIVATE bf::intern::guardedalloc
  bf_io_common
  PRIVATE bf::extern::ufbx
  PRIVATE bf::extern::ufbx_write
  PRIVATE bf::extern::xxhash
)

blender_add_lib(bf_io_fbx "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")

add_dependencies(bf_io_fbx bf_rna)
