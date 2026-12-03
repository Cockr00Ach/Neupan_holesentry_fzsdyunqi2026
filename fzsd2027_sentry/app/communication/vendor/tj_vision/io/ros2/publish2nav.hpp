#ifndef IO__PUBLISH2NAV_HPP
#define IO__PUBLISH2NAV_HPP

#include <Eigen/Dense>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "vision_interfaces/msg/auto_aim.hpp"

namespace io
{
class Publish2Nav : public rclcpp::Node
{
public:
  Publish2Nav();
  ~Publish2Nav();

  void start();

  void pub2nav(const vision_interfaces::msg::AutoAim & msg);
  void pub2nav(
    float aim_yaw, float aim_pitch, bool fire, bool tracking, float vx = 0.0F, float vy = 0.0F,
    float wz = 0.0F);

  // Compatibility with the existing target-info call site.
  void send_data(const Eigen::Vector4d & target_info);

private:
  rclcpp::Publisher<vision_interfaces::msg::AutoAim>::SharedPtr publisher_;
};

}  // namespace io

#endif  // IO__PUBLISH2NAV_HPP
