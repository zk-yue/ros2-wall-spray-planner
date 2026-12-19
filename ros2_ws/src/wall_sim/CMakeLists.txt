cmake_minimum_required(VERSION 3.16)
project(wall_sim)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "srv/RobotMoveServerOrder.srv")
ament_export_dependencies(rosidl_default_runtime)

set(share share/${PROJECT_NAME})
add_library(wall_livox SHARED
  src/livox.cpp
  vendor/livox/src/livox_ode_multiray_shape.cpp
)
target_compile_features(wall_livox PRIVATE cxx_std_17)
target_include_directories(wall_livox PRIVATE vendor/livox/include)
ament_target_dependencies(wall_livox gazebo_dev gazebo_ros rclcpp sensor_msgs)
install(TARGETS wall_livox LIBRARY DESTINATION lib)

install(DIRECTORY assets/ DESTINATION ${share})
install(DIRECTORY launch config DESTINATION ${share} PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/capture.py DESTINATION lib/${PROJECT_NAME} RENAME capture)
install(PROGRAMS scripts/verify.py DESTINATION lib/${PROJECT_NAME} RENAME verify)
install(PROGRAMS scripts/motion.py DESTINATION lib/${PROJECT_NAME} RENAME motion)
ament_package()
