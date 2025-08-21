cmake_minimum_required(VERSION 3.8)
project(micro_ros_testing)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(example_node src/example_node.cpp)
target_include_directories(example_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_node rclcpp::rclcpp)

install(TARGETS example_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(led_publisher_node src/led_publisher_node.cpp)
target_include_directories(led_publisher_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(led_publisher_node rclcpp std_msgs)

install(TARGETS led_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)
install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
