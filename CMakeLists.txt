cmake_minimum_required(VERSION 3.8)
project(wrs2025_robot_template)

find_package(ament_cmake REQUIRED)
find_package(choreonoid REQUIRED)

set(CMAKE_CXX_STANDARD ${CHOREONOID_CXX_STANDARD})

add_subdirectory(controller)

install(DIRECTORY model project DESTINATION share/${PROJECT_NAME})

ament_package()
