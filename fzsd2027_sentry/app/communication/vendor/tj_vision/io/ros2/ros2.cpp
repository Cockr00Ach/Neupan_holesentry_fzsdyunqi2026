#include "ros2.hpp"

namespace io
{
ROS2::ROS2()
{
  rclcpp::init(0, nullptr);

  publish2nav_ = std::make_shared<Publish2Nav>();
  subscribe2nav_ = std::make_shared<Subscribe2Nav>();
  publish_spin_thread_ = std::make_unique<std::thread>([this]() { publish2nav_->start(); });
  subscribe_spin_thread_ = std::make_unique<std::thread>([this]() { subscribe2nav_->start(); });
}

ROS2::~ROS2()
{
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  if (publish_spin_thread_ && publish_spin_thread_->joinable()) {
    publish_spin_thread_->join();
  }
  if (subscribe_spin_thread_ && subscribe_spin_thread_->joinable()) {
    subscribe_spin_thread_->join();
  }
}

void ROS2::pub2nav(const vision_interfaces::msg::AutoAim & msg) { publish2nav_->pub2nav(msg); }

void ROS2::pub2nav(
  float aim_yaw, float aim_pitch, bool fire, bool tracking, float vx, float vy, float wz)
{
  publish2nav_->pub2nav(aim_yaw, aim_pitch, fire, tracking, vx, vy, wz);
}

bool ROS2::sub2nav(geometry_msgs::msg::Twist & msg) const
{
  return subscribe2nav_->sub2nav(msg);
}

geometry_msgs::msg::Twist ROS2::sub2nav() const
{
  return subscribe2nav_->sub2nav();
}

void ROS2::publish(const Eigen::Vector4d & target_info)
{
  publish2nav_->send_data(target_info);
}

}  // namespace io
