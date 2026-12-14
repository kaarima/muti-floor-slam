cmake_minimum_required(VERSION 3.16)
project(mfslam_core CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(mfslam_core
  src/version.cpp
  src/se2.cpp
  src/scan.cpp
  src/kdtree2d.cpp
  src/synthetic.cpp
  src/icp.cpp
  src/pose_graph2d.cpp
  src/synthetic_graph.cpp
  src/optimizer2d.cpp
  src/scan_context.cpp
  src/occupancy_grid.cpp
  src/slam2d.cpp
  src/pose4d.cpp
  src/pose_graph4d.cpp
  src/optimizer4d.cpp
  src/floor_tracker.cpp
  src/multi_floor_slam.cpp
  src/floor_identifier.cpp
)
target_include_directories(mfslam_core PUBLIC include)
target_link_libraries(mfslam_core PUBLIC Eigen3::Eigen)
target_compile_options(mfslam_core PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS tests/test_*.cpp)
foreach(src ${TEST_SOURCES})
  get_filename_component(name ${src} NAME_WE)
  add_executable(${name} ${src})
  target_link_libraries(${name} PRIVATE mfslam_core)
  add_test(NAME ${name} COMMAND ${name})
endforeach()

# Command-line tools
add_executable(mfslam_optimize_g2o tools/optimize_g2o.cpp)
target_link_libraries(mfslam_optimize_g2o PRIVATE mfslam_core)

# Benchmark datasets (scripts/fetch_datasets.sh); the test skips without them.
target_compile_definitions(test_g2o_datasets PRIVATE MFSLAM_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../data")
set_tests_properties(test_g2o_datasets PROPERTIES SKIP_RETURN_CODE 77)
