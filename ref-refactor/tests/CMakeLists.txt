file(GLOB TEST_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
list(FILTER TEST_SOURCES EXCLUDE REGEX "\\.expected\\.cpp$")

foreach(test_source ${TEST_SOURCES})
  get_filename_component(test_name ${test_source} NAME_WE)
  add_test(NAME ${test_name}
    COMMAND python3 "${CMAKE_CURRENT_SOURCE_DIR}/run_test.py"
            "$<TARGET_FILE:ref_refactor>"
            "${CMAKE_CURRENT_SOURCE_DIR}"
            "${test_name}"
  )
endforeach()
