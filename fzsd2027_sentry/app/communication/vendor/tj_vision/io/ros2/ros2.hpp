#ifndef IO__ROS2_HPP
#define IO__ROS2_HPP

#include <thread>

#include "publish2nav.hpp"
#include "subscribe2nav.hpp"

namespace io
{
class ROS2
{
public:
  ROS2();
  ~ROS2();

  void pub2nav(const vision_interfaces::msg::AutoAim & msg);
  void pub2nav(
    float aim_yaw, float aim_pitch, bool fire, bool tracking, float vx = 0.0F, float vy = 0.0F,
    float wz = 0.0F);
  bool sub2nav(geometry_msgs::msg::Twist & msg) const;
  geometry_msgs::msg::Twist sub2nav() const;

  // Existing call-site compatibility.
  void publish(const Eigen::Vector4d & target_info);

  template <typename T>
  std::shared_ptr<rclcpp::Publisher<T>> create_publisher(
    const std::string & node_name, const std::string & topic_name, size_t queue_size)
  {
    auto node = std::make_shared<rclcpp::Node>(node_name);

    auto publisher = node->create_publisher<T>(topic_name, queue_size);

    // 运行一个单独的线程来 spin 这个节点，确保消息可以被正确发布
    std::thread([node]() { rclcpp::spin(node); }).detach();

    return publisher;
  }

private:
  std::shared_ptr<Publish2Nav> publish2nav_;
  std::shared_ptr<Subscribe2Nav> subscribe2nav_;

  std::unique_ptr<std::thread> publish_spin_thread_;
  std::unique_ptr<std::thread> subscribe_spin_thread_;
};

}  // namespace io
#endif
