cmake_minimum_required(VERSION 3.8)
project(kimm_mcs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/UgvCtrlCmd.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

include_directories(
  include
)

add_executable(kimm_mcs_node src/kimm_mcs.cpp)

ament_target_dependencies(kimm_mcs_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  rosidl_default_runtime
)

rosidl_target_interfaces(kimm_mcs_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
  
install(TARGETS
  kimm_mcs_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
