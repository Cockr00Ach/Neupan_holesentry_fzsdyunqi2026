#ifndef IO__SUBSCRIBE2NAV_HPP
#define IO__SUBSCRIBE2NAV_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <mutex>

namespace io
{
struct command
{
  float vx;
  float vy;
  float wz;
};
class Subscribe2Nav : public rclcpp::Node
{
public:
  Subscribe2Nav();
  ~Subscribe2Nav();

  void start();

  bool sub2nav(geometry_msgs::msg::Twist & msg) const;

  geometry_msgs::msg::Twist sub2nav() const;

  command nav_command();
private:
  void callback(const geometry_msgs::msg::Twist::SharedPtr msg);

  mutable std::mutex mutex_;
  geometry_msgs::msg::Twist latest_msg_;
  bool has_msg_{false};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};
}  // namespace io

#endif  // IO__SUBSCRIBE2NAV_HPP
