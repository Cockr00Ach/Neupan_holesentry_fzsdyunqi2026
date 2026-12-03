#include "publish2nav.hpp"

#include <thread>

namespace io
{

Publish2Nav::Publish2Nav() : Node("auto_aim_target_pos_publisher")
{
  publisher_ = this->create_publisher<vision_interfaces::msg::AutoAim>(
    "/serial_driver/aim_target", rclcpp::SensorDataQoS());

  RCLCPP_INFO(this->get_logger(), "publisher for /serial_driver/aim_target initialized.");
}

Publish2Nav::~Publish2Nav()
{
  RCLCPP_INFO(this->get_logger(), "publisher for /serial_driver/aim_target shutting down.");
}

void Publish2Nav::pub2nav(const vision_interfaces::msg::AutoAim & msg)
{
  publisher_->publish(msg);
}

void Publish2Nav::pub2nav(
  float aim_yaw, float aim_pitch, bool fire, bool tracking, float vx, float vy, float wz)
{
  vision_interfaces::msg::AutoAim msg;
  msg.aim_yaw = aim_yaw;
  msg.aim_pitch = aim_pitch;
  msg.fire = fire;
  msg.tracking = tracking;
  msg.vx = vx;
  msg.vy = vy;
  msg.wz = wz;
  pub2nav(msg);
}

void Publish2Nav::send_data(const Eigen::Vector4d & target_info)
{
  const bool tracking = target_info[2] != 0.0;
  const float target_id = static_cast<float>(target_info[3]);
  pub2nav(
    static_cast<float>(target_info[0]), static_cast<float>(target_info[1]), false, tracking, 0.0F,
    0.0F, target_id);
}

void Publish2Nav::start()
{
  RCLCPP_INFO(this->get_logger(), "publisher for /serial_driver/aim_target starting to spin...");
  rclcpp::spin(this->shared_from_this());
}

}  // namespace io
