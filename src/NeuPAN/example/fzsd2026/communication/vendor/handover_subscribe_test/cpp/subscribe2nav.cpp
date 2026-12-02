#include "subscribe2nav.hpp"

namespace io
{

Subscribe2Nav::Subscribe2Nav() : Node("nav_subscriber")
{
  subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/red_standard_robot1/cmd_vel", rclcpp::SensorDataQoS(),
    std::bind(&Subscribe2Nav::callback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "subscriber for /red_standard_robot1/cmd_vel initialized.");
}

Subscribe2Nav::~Subscribe2Nav()
{
  RCLCPP_INFO(this->get_logger(), "subscriber for /red_standard_robot1/cmd_vel shutting down.");
}

void Subscribe2Nav::callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_msg_ = *msg;
  has_msg_ = true;
}

bool Subscribe2Nav::sub2nav(geometry_msgs::msg::Twist & msg) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_msg_) {
    return false;
  }
  msg = latest_msg_;
  return true;
}

geometry_msgs::msg::Twist Subscribe2Nav::sub2nav() const
{
  geometry_msgs::msg::Twist msg;
  sub2nav(msg);
  return msg;
}

command Subscribe2Nav::nav_command()
{
  command res;
  geometry_msgs::msg::Twist msg= sub2nav();
  res.vx=msg.linear.x;
  res.vy=msg.linear.y;
  res.wz=msg.angular.z;
  return res;
}
void Subscribe2Nav::start()
{
  RCLCPP_INFO(
    this->get_logger(), "subscriber for /red_standard_robot1/cmd_vel starting to spin...");
  rclcpp::spin(this->shared_from_this());
}

}  // namespace io
