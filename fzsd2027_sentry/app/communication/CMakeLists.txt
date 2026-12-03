cmake_minimum_required(VERSION 3.16)
project(neupan_communication_probe LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
add_executable(subscribe_readonly
  subscribe_readonly.cpp
  vendor/handover_subscribe_test/cpp/subscribe2nav.cpp)
target_include_directories(subscribe_readonly PRIVATE vendor/handover_subscribe_test/cpp)
target_compile_features(subscribe_readonly PRIVATE cxx_std_17)
target_compile_options(subscribe_readonly PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(subscribe_readonly rclcpp geometry_msgs)
add_executable(tj_subscribe_readonly
  subscribe_readonly.cpp
  vendor/tj_vision/io/ros2/subscribe2nav.cpp)
target_include_directories(tj_subscribe_readonly PRIVATE vendor/tj_vision/io/ros2)
target_compile_features(tj_subscribe_readonly PRIVATE cxx_std_17)
ament_target_dependencies(tj_subscribe_readonly rclcpp geometry_msgs)
