// Read the original subscriber; never include, instantiate or write a serial port.
#include <chrono>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "subscribe2nav.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  double seconds = 5.;
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  for (size_t i = 1; i < args.size(); ++i) {
    if (args[i] == "--seconds" && i + 1 < args.size()) {
      seconds = std::stod(args[++i]);
    } else {
      std::cerr << "usage: subscribe_readonly [--seconds 5] [--ros-args -r TOPIC:=PREVIEW]\n";
      rclcpp::shutdown();
      return 1;
    }
  }
  if (!std::isfinite(seconds) || seconds <= 0. || seconds > 300.) {
    std::cerr << "seconds must be finite, positive and <= 300\n";
    rclcpp::shutdown();
    return 1;
  }
  auto original = std::make_shared<io::Subscribe2Nav>();
  auto monitor = std::make_shared<rclcpp::Node>("neupan_comm_rx_monitor");
  size_t frames = 0, reads = 0;
  geometry_msgs::msg::Twist last;
  std::vector<std::array<double, 3>> values_seen;
  bool values_truncated = false;
  // The original has_msg_ never expires. Count actual callbacks separately from
  // repeated reads of its cached message; use the same topic, QoS and remapping.
  auto subscription = monitor->create_subscription<geometry_msgs::msg::Twist>(
    "/red_standard_robot1/cmd_vel", rclcpp::SensorDataQoS(),
    [&frames](geometry_msgs::msg::Twist::ConstSharedPtr) { ++frames; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(original);
  executor.add_node(monitor);
  const auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count() < seconds) {
    executor.spin_some();
    if (original->sub2nav(last)) {
      ++reads;
      const std::array<double, 3> value{last.linear.x, last.linear.y, last.angular.z};
      if (values_seen.empty() || values_seen.back() != value) {
        if (values_seen.size() < 128) { values_seen.push_back(value); }
        else { values_truncated = true; }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - start).count();
  std::cout << std::setprecision(9)
    << "{\"readonly\":true,\"serial_opened\":false,\"topic\":\""
    << subscription->get_topic_name() << "\",\"seconds\":" << elapsed
    << ",\"observed_frames\":" << frames
    << ",\"successful_original_reads\":" << reads
    << ",\"last_original\":{\"vx\":" << last.linear.x
    << ",\"vy\":" << last.linear.y << ",\"wz\":" << last.angular.z
    << "},\"original_values_seen\":[";
  for (size_t i = 0; i < values_seen.size(); ++i) {
    if (i) { std::cout << ','; }
    std::cout << "{\"vx\":" << values_seen[i][0]
      << ",\"vy\":" << values_seen[i][1] << ",\"wz\":" << values_seen[i][2] << '}';
  }
  std::cout << "],\"original_values_truncated\":"
    << (values_truncated ? "true" : "false") << "}\n";
  rclcpp::shutdown();
  return frames && reads ? 0 : 2;
}
