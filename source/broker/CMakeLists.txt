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

set(BROKER_CARGO_ARGS
  --manifest-path ${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml
  --target-dir ${BROKER_CARGO_TARGET_DIR}
  --profile ${BROKER_CARGO_PROFILE}
  # Dependencies are downloaded on demand. `Cargo.lock` pins their exact versions and checksums,
  # `--locked` makes the build fail instead of updating it.
  --locked
)

add_custom_target(blender-broker ALL
  COMMAND ${CARGO_EXECUTABLE} clippy ${BROKER_CARGO_ARGS} --all-targets
  COMMAND ${CARGO_EXECUTABLE} build ${BROKER_CARGO_ARGS}
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    ${BROKER_CARGO_TARGET_DIR}/${BROKER_CARGO_PROFILE_DIR}/blender-broker
    $<TARGET_FILE_DIR:blender>/blender-broker
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Building blender-broker with Cargo"
  USES_TERMINAL
  VERBATIM
)

if(WITH_GTESTS)
  add_test(
    NAME blender_broker_test
    COMMAND ${CARGO_EXECUTABLE} test ${BROKER_CARGO_ARGS}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

if(WITH_INSTALL_PORTABLE)
  set(BROKER_INSTALL_DIR ".")
else()
  set(BROKER_INSTALL_DIR "./bin")
endif()

install(
  PROGRAMS $<TARGET_FILE_DIR:blender>/blender-broker
  DESTINATION ${BROKER_INSTALL_DIR}
)
