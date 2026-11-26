cmake_minimum_required(VERSION 3.16)
project(ref_refactor C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Clang REQUIRED CONFIG)
find_package(LLVM REQUIRED CONFIG)

# Resource directory of the matching clang, for builtin headers.
execute_process(
  COMMAND clang -print-resource-dir
  OUTPUT_VARIABLE CLANG_RESOURCE_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
)

add_executable(ref_refactor
  src/extract.cc
  src/main.cc
  src/solve.cc
  src/extract.hh
  src/facts.hh
  src/solve.hh
)
target_include_directories(ref_refactor SYSTEM PRIVATE ${CLANG_INCLUDE_DIRS} ${LLVM_INCLUDE_DIRS})
target_compile_definitions(ref_refactor PRIVATE ${LLVM_DEFINITIONS}
  RR_CLANG_RESOURCE_DIR="${CLANG_RESOURCE_DIR}")
target_compile_options(ref_refactor PRIVATE -fno-rtti -Wall)
target_link_libraries(ref_refactor PRIVATE clang-cpp LLVM)

enable_testing()
add_subdirectory(tests)
