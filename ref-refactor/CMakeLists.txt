cmake_minimum_required(VERSION 3.10)
project(ref_refactor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Clang REQUIRED CONFIG)
find_package(LLVM REQUIRED CONFIG)

include_directories(${CLANG_INCLUDE_DIRS} ${LLVM_INCLUDE_DIRS})
link_directories(${CLANG_LIBRARY_DIRS} ${LLVM_LIBRARY_DIRS})
add_definitions(${CLANG_DEFINITIONS} ${LLVM_DEFINITIONS})

add_executable(ref_refactor ref_refactor.cpp)

# Link against shared libraries
target_link_libraries(ref_refactor
  PRIVATE
  clang-cpp
  LLVM
)

enable_testing()
add_subdirectory(tests)
