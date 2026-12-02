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
