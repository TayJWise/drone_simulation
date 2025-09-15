cmake_minimum_required(VERSION 3.8)
project(two_drones_pkg)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED) 
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(frames_publisher_node src/frames_publisher_node.cpp)
ament_target_dependencies(frames_publisher_node rclcpp tf2 tf2_ros visualization_msgs)

add_executable(plots_publisher_node src/plots_publisher_node.cpp)
ament_target_dependencies(plots_publisher_node rclcpp tf2 tf2_ros visualization_msgs)

add_executable(teleop_keyboard_node src/teleop_keyboard_node.cpp)
ament_target_dependencies(teleop_keyboard_node rclcpp geometry_msgs)

install(TARGETS
  teleop_keyboard_node
  frames_publisher_node
  plots_publisher_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config mesh
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

ament_package()
