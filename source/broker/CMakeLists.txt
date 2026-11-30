# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

find_program(CARGO_EXECUTABLE cargo HINTS "$ENV{CARGO_HOME}/bin" "$ENV{HOME}/.cargo/bin")
if(NOT CARGO_EXECUTABLE)
  message(FATAL_ERROR "WITH_BLENDER_BROKER requires 'cargo' (see https://rustup.rs)")
endif()

set(BROKER_CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/cargo)
set(BROKER_CARGO_PROFILE $<IF:$<CONFIG:Debug>,dev,release>)
set(BROKER_CARGO_PROFILE_DIR $<IF:$<CONFIG:Debug>,debug,release>)

add_custom_target(blender-broker ALL
  COMMAND ${CARGO_EXECUTABLE} clippy
    --manifest-path ${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml
    --target-dir ${BROKER_CARGO_TARGET_DIR}
    --profile ${BROKER_CARGO_PROFILE}
    --all-targets
    --locked
    --offline
  COMMAND ${CARGO_EXECUTABLE} build
    --manifest-path ${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml
    --target-dir ${BROKER_CARGO_TARGET_DIR}
    --profile ${BROKER_CARGO_PROFILE}
    # All dependencies should be vendored instead of downloading on demand.
    --locked
    --offline
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    ${BROKER_CARGO_TARGET_DIR}/${BROKER_CARGO_PROFILE_DIR}/blender-broker
    $<TARGET_FILE_DIR:blender>/blender-broker
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Building blender-broker with Cargo"
  USES_TERMINAL
  VERBATIM
)

if(WITH_INSTALL_PORTABLE)
  set(BROKER_INSTALL_DIR ".")
else()
  set(BROKER_INSTALL_DIR "./bin")
endif()

install(
  PROGRAMS $<TARGET_FILE_DIR:blender>/blender-broker
  DESTINATION ${BROKER_INSTALL_DIR}
)
