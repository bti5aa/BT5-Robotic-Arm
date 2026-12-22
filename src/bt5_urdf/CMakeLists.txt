cmake_minimum_required(VERSION 3.8)
project(bt5_urdf)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    urdf
    meshes
    launch
    rviz
    worlds
  DESTINATION
    share/${PROJECT_NAME}/
)

install(
  PROGRAMS
    scripts/draw_shapes.py
    scripts/square_trajectory.py
    scripts/circle_trajectory.py
    scripts/ymh_trajectory.py
  DESTINATION
    lib/${PROJECT_NAME}
)

ament_package()
