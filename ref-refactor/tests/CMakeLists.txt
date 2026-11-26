file(GLOB TEST_SOURCES "*.cpp")
list(FILTER TEST_SOURCES EXCLUDE REGEX ".*\\.expected\\.cpp$")
list(FILTER TEST_SOURCES EXCLUDE REGEX "test_type_filter\\.cpp$")
list(FILTER TEST_SOURCES EXCLUDE REGEX "test_const_write_through\\.cpp$")
list(FILTER TEST_SOURCES EXCLUDE REGEX "test_override_external\\.cpp$")

find_package(Python3 COMPONENTS Interpreter REQUIRED)
message(STATUS "Python3_EXECUTABLE: ${Python3_EXECUTABLE}")

foreach(test_source ${TEST_SOURCES})
  get_filename_component(test_name ${test_source} NAME_WE)
  set(expected_file "${CMAKE_CURRENT_SOURCE_DIR}/${test_name}.expected.cpp")

  if(NOT EXISTS ${expected_file})
    continue()
  endif()

  set(config_arg "")
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${test_name}.diff")
    set(config_arg "${CMAKE_CURRENT_SOURCE_DIR}/${test_name}.diff")
  elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${test_name}.txt")
    set(config_arg "${CMAKE_CURRENT_SOURCE_DIR}/${test_name}.txt")
  elseif(test_name STREQUAL "test_interface")
    set(config_arg "${CMAKE_CURRENT_SOURCE_DIR}/test_interface_config.txt")
  endif()

  add_test(NAME ${test_name}
    COMMAND python3 "${CMAKE_CURRENT_SOURCE_DIR}/run_test.py"
            "$<TARGET_FILE:ref_refactor>"
            "${test_source}"
            "${expected_file}"
            "${CMAKE_CURRENT_SOURCE_DIR}"
            "${config_arg}"
  )
endforeach()

add_test(NAME test_type_filter
  COMMAND ${CMAKE_COMMAND} -E env "ANALYZE_ARGS=--type=Foo"
          python3 "${CMAKE_CURRENT_SOURCE_DIR}/run_test.py"
          "$<TARGET_FILE:ref_refactor>"
          "${CMAKE_CURRENT_SOURCE_DIR}/test_type_filter.cpp"
          "${CMAKE_CURRENT_SOURCE_DIR}/test_type_filter.expected.cpp"
          "${CMAKE_CURRENT_SOURCE_DIR}"
)

add_test(NAME test_const_write_through
  COMMAND ${CMAKE_COMMAND} -E env "ANALYZE_ARGS=--const-only"
          python3 "${CMAKE_CURRENT_SOURCE_DIR}/run_test.py"
          "$<TARGET_FILE:ref_refactor>"
          "${CMAKE_CURRENT_SOURCE_DIR}/test_const_write_through.cpp"
          "${CMAKE_CURRENT_SOURCE_DIR}/test_const_write_through.expected.cpp"
          "${CMAKE_CURRENT_SOURCE_DIR}"
)

add_test(NAME test_override_external
  COMMAND ${CMAKE_COMMAND} -E env "ANALYZE_ARGS=--const-only"
          python3 "${CMAKE_CURRENT_SOURCE_DIR}/run_test.py"
          "$<TARGET_FILE:ref_refactor>"
          "${CMAKE_CURRENT_SOURCE_DIR}/test_override_external.cpp"
          "${CMAKE_CURRENT_SOURCE_DIR}/test_override_external.expected.cpp"
          "${CMAKE_CURRENT_SOURCE_DIR}"
)

add_test(NAME test_multi_file
  COMMAND python3 "${CMAKE_CURRENT_SOURCE_DIR}/test_multi_file.py"
)
