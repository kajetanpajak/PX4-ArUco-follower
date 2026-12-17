cmake_minimum_required(VERSION 3.8)
project(object_follower)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(aruco_opencv_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(object_follower src/object_follower.cpp)
target_link_libraries(object_follower PUBLIC
  Eigen3::Eigen
  px4_ros2_cpp::px4_ros2_cpp
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${aruco_opencv_msgs_TARGETS}
  ${px4_msgs_TARGETS})

install(TARGETS object_follower DESTINATION lib/${PROJECT_NAME})

ament_package()
