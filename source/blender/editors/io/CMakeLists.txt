# SPDX-FileCopyrightText: 2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  ../include
  ../../io/alembic
  ../../io/common
  ../../io/fbx
  ../../io/grease_pencil
  ../../io/otio
  ../../io/ply
  ../../io/spz
  ../../io/stl
  ../../io/usd
  ../../io/wavefront_obj
  ../../makesrna
  ../../windowmanager
  ../../../../intern/guardedalloc
  ${CMAKE_BINARY_DIR}/source/blender/makesrna
)

set(INC_SYS
  ../../../../extern/opennurbs
)

set(SRC
  io_alembic.cc
  io_cache.cc
  io_drop_import_file.cc
  io_fbx_ops.cc
  io_grease_pencil.cc
  io_obj.cc
  io_ops.cc
  io_otio_ops.cc
  io_ply_ops.cc
  io_spz_ops.cc
  io_stl_ops.cc
  io_usd.cc
  io_utils.cc

  io_rhino_ops.cc
  io_rhino_sheet_export.inc
  io_step_ops.cc
  io_rhino_export.h
  io_rhino_import.h
  io_alembic.hh
  io_cache.hh
  io_drop_import_file.hh
  io_fbx_ops.hh
  io_grease_pencil.hh
  io_obj.hh
  io_ops.hh
  io_otio_ops.hh
  io_ply_ops.hh
  io_spz_ops.hh
  io_stl_ops.hh
  io_usd.hh
  io_utils.hh
)

set(LIB
  PRIVATE bf::blenkernel
  extern_opennurbs
  PRIVATE bf::blenlib
  PRIVATE bf::blentranslation
  PRIVATE bf::bmesh
  PRIVATE bf::depsgraph
  PRIVATE bf::geometry
  PRIVATE bf::dna
  PRIVATE bf::intern::guardedalloc
  PRIVATE bf::intern::clog
  PRIVATE bf::sequencer
  PRIVATE bf::windowmanager
)

if(WITH_IO_WAVEFRONT_OBJ)
  list(APPEND LIB
    bf_io_wavefront_obj
  )
  add_definitions(-DWITH_IO_WAVEFRONT_OBJ)
endif()

if(WITH_IO_PLY)
  list(APPEND LIB
    bf_io_ply
  )
  add_definitions(-DWITH_IO_PLY)
endif()

if(WITH_IO_SPZ)
  list(APPEND LIB
    bf_io_spz
  )
  add_definitions(-DWITH_IO_SPZ)
endif()

if(WITH_IO_STL)
  list(APPEND LIB
    bf_io_stl
  )
  add_definitions(-DWITH_IO_STL)
endif()

if(WITH_IO_FBX)
  list(APPEND LIB
    bf_io_fbx
  )
  add_definitions(-DWITH_IO_FBX)
endif()

if(WITH_IO_GREASE_PENCIL)
  list(APPEND LIB
    bf_io_grease_pencil
  )
  add_definitions(-DWITH_IO_GREASE_PENCIL)
endif()

if(WITH_ALEMBIC)
  list(APPEND LIB
    bf_io_alembic
  )
  add_definitions(-DWITH_ALEMBIC)
endif()

if(WITH_USD)
  list(APPEND LIB
    bf_io_usd
    PRIVATE bf::dependencies::optional::usd
  )
  add_definitions(-DWITH_USD)
endif()

if(WITH_OPENTIMELINEIO)
  list(APPEND LIB
    bf_io_otio
  )
  add_definitions(-DWITH_OPENTIMELINEIO)
endif()

if(WITH_PUGIXML)
  add_definitions(-DWITH_PUGIXML)
endif()

if(WITH_HARU)
  add_definitions(-DWITH_HARU)
endif()

if(WITH_OPENCASCADE)
  list(APPEND SRC
    io_step_occt.cc
    io_step_occt.h
  )
  list(APPEND INC_SYS
    ${OPENCASCADE_INCLUDE_DIR}
  )
  list(APPEND LIB
    ${OPENCASCADE_LIBRARIES}
  )
  add_definitions(-DWITH_OPENCASCADE)
  if(WIN32)
    add_definitions(-DWNT)
  endif()
  file(TO_CMAKE_PATH "${OPENCASCADE_RESOURCE_DIR}" _occt_resource_dir)
  add_definitions("-DOCCT_RESOURCE_PATH=\"${_occt_resource_dir}\"")
  if(MSVC)
    set_source_files_properties(io_step_occt.cc PROPERTIES COMPILE_OPTIONS "/bigobj")
  endif()
endif()

blender_add_lib(bf_editor_io "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")
