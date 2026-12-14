cmake_minimum_required(VERSION 3.16)
project(mfslam_ros CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosgraph_msgs REQUIRED)

# The ROS-free core library from this repository (tests and tools are not
# built when it is embedded).
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../core ${CMAKE_CURRENT_BINARY_DIR}/mfslam_core)

add_executable(mfslam_node src/mfslam_node.cpp src/conversions.cpp)
target_include_directories(mfslam_node PRIVATE include)
target_compile_options(mfslam_node PRIVATE -Wall -Wextra)
target_link_libraries(mfslam_node mfslam_core)
ament_target_dependencies(mfslam_node rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs tf2 tf2_ros)

# Simulator node (core multi-floor simulator replayed as ROS topics).
add_executable(mfslam_sim_node src/sim_node.cpp src/conversions.cpp)
target_include_directories(mfslam_sim_node PRIVATE include)
target_compile_options(mfslam_sim_node PRIVATE -Wall -Wextra)
target_link_libraries(mfslam_sim_node mfslam_core)
ament_target_dependencies(mfslam_sim_node rclcpp sensor_msgs nav_msgs geometry_msgs rosgraph_msgs tf2 tf2_ros)

install(TARGETS mfslam_node mfslam_sim_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/trajectory_recorder.py DESTINATION lib/${PROJECT_NAME})

ament_package()
