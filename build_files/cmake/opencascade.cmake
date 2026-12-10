# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

# OpenCASCADE is optional. A missing install turns the option off so the rest
# of Blender still configures. The shipped Windows build is Release-only.

if(NOT WITH_OPENCASCADE)
  return()
endif()

set(_occt_config "${OPENCASCADE_ROOT}/cmake/OpenCASCADEConfig.cmake")
if(NOT EXISTS "${_occt_config}")
  message(STATUS "OpenCASCADE not found at ${OPENCASCADE_ROOT}, disabling WITH_OPENCASCADE")
  set(WITH_OPENCASCADE OFF CACHE BOOL "Import and export IGES/STEP NURBS with OpenCASCADE" FORCE)
  return()
endif()

set(OPENCASCADE_INCLUDE_DIR "${OPENCASCADE_ROOT}/inc")
set(OPENCASCADE_RESOURCE_DIR "${OPENCASCADE_ROOT}/src")
get_filename_component(OPENCASCADE_PARENT "${OPENCASCADE_ROOT}" DIRECTORY)
set(OPENCASCADE_3RDPARTY "${OPENCASCADE_PARENT}/3rdparty-vc14-64")

# Include the imported targets directly. OpenCASCADEConfig.cmake also appends
# UNICODE / HAVE_VTK style definitions to the current directory, which would
# leak into every Blender target.
set(_occt_target_files
  FoundationClasses
  ModelingData
  ModelingAlgorithms
  Visualization
  ApplicationFramework
  DataExchange
)
foreach(_mod ${_occt_target_files})
  include("${OPENCASCADE_ROOT}/cmake/OpenCASCADE${_mod}Targets.cmake")
endforeach()

set(OPENCASCADE_LIBRARIES TKDESTEP TKDEIGES)
foreach(_tk ${OPENCASCADE_LIBRARIES} TKDE TKXSBase TKXCAF TKLCAF TKCAF TKCDF TKVCAF TKService TKV3d TKernel TKMath TKG2d TKG3d TKGeomBase TKGeomAlgo TKBRep TKTopAlgo TKPrim TKBO TKBool TKShHealing TKMesh TKHLR)
  if(TARGET ${_tk})
    set_target_properties(${_tk} PROPERTIES
      MAP_IMPORTED_CONFIG_DEBUG Release
      MAP_IMPORTED_CONFIG_RELWITHDEBINFO Release
      MAP_IMPORTED_CONFIG_MINSIZEREL Release
    )
  endif()
endforeach()

if(WIN32)
  set(_occt_bin "${OPENCASCADE_ROOT}/win64/vc14/bin")
  set(_occt_runtime_dlls
    TKBO TKBool TKBRep TKCAF TKCDF TKDE TKDEIGES TKDESTEP TKernel
    TKG2d TKG3d TKGeomAlgo TKGeomBase TKHLR TKLCAF TKMath TKMesh TKPrim
    TKService TKShHealing TKTopAlgo TKV3d TKVCAF TKXCAF TKXSBase
  )
  foreach(_name ${_occt_runtime_dlls})
    list(APPEND PLATFORM_BUNDLED_LIBRARIES "${_occt_bin}/${_name}.dll")
  endforeach()
  list(APPEND PLATFORM_BUNDLED_LIBRARIES
    "${OPENCASCADE_3RDPARTY}/ffmpeg-3.3.4-64/bin/avcodec-57.dll"
    "${OPENCASCADE_3RDPARTY}/ffmpeg-3.3.4-64/bin/avformat-57.dll"
    "${OPENCASCADE_3RDPARTY}/ffmpeg-3.3.4-64/bin/avutil-55.dll"
    "${OPENCASCADE_3RDPARTY}/ffmpeg-3.3.4-64/bin/swscale-4.dll"
    "${OPENCASCADE_3RDPARTY}/freeimage-3.18.0-x64/bin/FreeImage.dll"
    "${OPENCASCADE_3RDPARTY}/freetype-2.13.3-x64/bin/freetype.dll"
    "${OPENCASCADE_3RDPARTY}/jemalloc-vc14-64/bin/jemalloc.dll"
    "${OPENCASCADE_3RDPARTY}/openvr-1.14.15-64/bin/win64/openvr_api.dll"
  )
  # Release TKernel imports tbb12.dll. Debug Blender already ships tbb12_debug.dll
  # under a different file name, so the Debug assembly also needs Blender's own
  # release tbb12.dll. Do not substitute OpenCASCADE's copy.
  if(EXISTS "${LIBDIR}/tbb/bin/tbb12.dll")
    list(APPEND PLATFORM_BUNDLED_LIBRARIES
      DEBUG "${LIBDIR}/tbb/bin/tbb12.dll"
    )
  endif()
  foreach(_res XSTEPResource XSMessage SHMessage StdResource)
    install(DIRECTORY "${OPENCASCADE_RESOURCE_DIR}/${_res}"
      DESTINATION "blender.shared/occt"
    )
  endforeach()
endif()

message(STATUS "OpenCASCADE: ${OPENCASCADE_ROOT}")
