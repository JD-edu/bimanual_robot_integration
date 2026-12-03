cmake_minimum_required(VERSION 3.8)
project(so101_arm_moveit)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

add_executable(plan_and_execute src/plan_and_execute.cpp)
ament_target_dependencies(plan_and_execute
  rclcpp moveit_ros_planning_interface moveit_msgs geometry_msgs shape_msgs)
target_compile_features(plan_and_execute PUBLIC cxx_std_17)

add_executable(add_world_obstacles src/add_world_obstacles.cpp)
ament_target_dependencies(add_world_obstacles
  rclcpp moveit_ros_planning_interface moveit_msgs geometry_msgs shape_msgs)
target_compile_features(add_world_obstacles PUBLIC cxx_std_17)

install(TARGETS plan_and_execute add_world_obstacles DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
