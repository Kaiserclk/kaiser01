cmake_minimum_required(VERSION 3.8)
project(chassis_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ArmJointConfig.srv"
  "srv/ArmConfigStatus.srv"
  "srv/ArmJointRaw.srv"
  "srv/ArmSetZero.srv"
  "srv/ArmZero.srv"
)

set(CHASSIS_DRIVER_DEPS
  rclcpp
  rclcpp_action
  builtin_interfaces
  control_msgs
  diagnostic_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_srvs
  tf2_ros
)

add_executable(chassis_driver_node
  src/main.cpp
  src/chassis_driver_node.cpp
  src/board_client.cpp
  src/serial_link.cpp
  third_party/rrc_protocol/protocol.c
)

target_include_directories(chassis_driver_node PRIVATE
  include
  third_party/rrc_protocol
)

ament_target_dependencies(chassis_driver_node ${CHASSIS_DRIVER_DEPS})

# 同一包里自定义的 srv
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(chassis_driver_node "${cpp_typesupport_target}")

install(TARGETS chassis_driver_node
  DESTINATION lib/${PROJECT_NAME}
)

# launch 已迁移到 robot_bringup(chassis_driver.launch.py), 本包不再安装 launch
install(DIRECTORY config scripts tools
  DESTINATION share/${PROJECT_NAME}
)

# `ros2 run chassis_driver arm_limit_test --raw`
install(PROGRAMS scripts/arm_limit_test
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()