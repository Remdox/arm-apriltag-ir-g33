cmake_minimum_required(VERSION 3.8)
project(group33_assignment_1)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_lint_auto REQUIRED)
find_package(group33_assignment_1_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(camera src/camera.cpp)
ament_target_dependencies(camera
  rclcpp
  rclcpp_action
  group33_assignment_1_interfaces
  geometry_msgs tf2_geometry_msgs)

add_executable(robot src/robot.cpp)
ament_target_dependencies(robot
  rclcpp
  rclcpp_action
  group33_assignment_1_interfaces
  sensor_msgs geometry_msgs tf2_geometry_msgs nav2_msgs)

install(TARGETS
  camera
  robot
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  config/tags_36h11.yaml
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
