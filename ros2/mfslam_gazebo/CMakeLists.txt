cmake_minimum_required(VERSION 3.16)
project(mfslam_gazebo NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/tour.py DESTINATION lib/${PROJECT_NAME})

ament_package()
