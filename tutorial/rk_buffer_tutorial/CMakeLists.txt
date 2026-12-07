cmake_minimum_required(VERSION 3.20)
project(rk_buffer_tutorial)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rk_buffer REQUIRED)

add_library(rk_image_publisher_component SHARED src/rk_image_publisher.cpp)
target_link_libraries(rk_image_publisher_component
  rclcpp::rclcpp
  rclcpp_components::component
  rk_buffer::rk_buffer
  rosidl_runtime_cpp::rosidl_runtime_cpp
  ${sensor_msgs_TARGETS}
)
rclcpp_components_register_nodes(rk_image_publisher_component "RkImagePublisher")

add_library(rk_image_subscriber_component SHARED src/rk_image_subscriber.cpp)
target_link_libraries(rk_image_subscriber_component
  rclcpp::rclcpp
  rclcpp_components::component
  rk_buffer::rk_buffer
  rosidl_runtime_cpp::rosidl_runtime_cpp
  ${sensor_msgs_TARGETS}
)
rclcpp_components_register_nodes(rk_image_subscriber_component "RkImageSubscriber")

install(TARGETS
  rk_image_publisher_component
  rk_image_subscriber_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
