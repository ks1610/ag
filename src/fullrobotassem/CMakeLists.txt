cmake_minimum_required(VERSION 3.8)
project(fullrobotassem)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    launch
    meshes
    urdf
    worlds
    maps
  DESTINATION share/${PROJECT_NAME}
)

if(POLICY CMP0009)
  cmake_policy(SET CMP0009 NEW)
endif()

find_package(rclpy REQUIRED)

install(
  PROGRAMS 
    scripts/bluetooth_teleop.py 
    scripts/upper_body_panel.py
    scripts/box_picker_node.py
    scripts/request_pick.py
    scripts/pick_place_mission.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
