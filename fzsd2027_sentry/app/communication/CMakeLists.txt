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
set(TJ_VISION_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor/tj_vision" CACHE PATH
  "Read-only tj_vision source tree whose actual navigation subscriber is tested")
if(NOT EXISTS "${TJ_VISION_SOURCE_DIR}/io/ros2/subscribe2nav.cpp" OR
   NOT EXISTS "${TJ_VISION_SOURCE_DIR}/io/ros2/subscribe2nav.hpp")
  message(FATAL_ERROR "TJ_VISION_SOURCE_DIR must contain io/ros2/subscribe2nav.cpp and .hpp")
endif()
message(STATUS "Read-only tj_vision subscriber: ${TJ_VISION_SOURCE_DIR}")
add_executable(tj_subscribe_readonly
  subscribe_readonly.cpp
  "${TJ_VISION_SOURCE_DIR}/io/ros2/subscribe2nav.cpp")
target_include_directories(tj_subscribe_readonly PRIVATE "${TJ_VISION_SOURCE_DIR}/io/ros2")
target_compile_features(tj_subscribe_readonly PRIVATE cxx_std_17)
ament_target_dependencies(tj_subscribe_readonly rclcpp geometry_msgs)
