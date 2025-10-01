cmake_minimum_required(VERSION 3.5)
project(hermit)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(urdf REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
# find_package(rosidl_default_generators REQUIRED)
find_package(hermit_msg REQUIRED)

# find_package(kdl_parser REQUIRED)
# find_package(orocos_kdl REQUIRED)

# add include directories
include_directories(
  ${PROJECT_SOURCE_DIR}/include
  ${ament_cmake_INCLUDE_DIRS} 
  # ${rosidl_default_runtime_INCLUDE_DIRS}
)

# generate messages
# rosidl_generate_interfaces(${PROJECT_NAME}
#   "msg/LegTipPos.msg"
#   "msg/LegTipPosArray.msg"
#   DEPENDENCIES geometry_msgs
#   DEPENDENCIES std_msgs
# )

# ament_export_dependencies(rosidl_default_runtime)


# add executables
# TRAJ NODE
add_executable(trajectory_node src/trajectory.cpp)
ament_target_dependencies(trajectory_node 
  rclcpp
  geometry_msgs
  urdf
  hermit_msg
)
# rosidl_target_interfaces(trajectory_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
# rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
# target_link_libraries(trajectory_node "${cpp_typesupport_target}")


# IK NODE
add_executable(ik_node src/ik.cpp)
ament_target_dependencies(ik_node 
  rclcpp
  tf2 
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
  sensor_msgs
  urdf
  hermit_msg
)
# rosidl_target_interfaces(ik_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

# humble and future
# rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
# target_link_libraries(test_sensor_msgs "${cpp_typesupport_target}")

# install executables
install(TARGETS
  ik_node 
  trajectory_node
  DESTINATION lib/${PROJECT_NAME}
)

# install python scripts
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/controller.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY 
  launch
  urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
