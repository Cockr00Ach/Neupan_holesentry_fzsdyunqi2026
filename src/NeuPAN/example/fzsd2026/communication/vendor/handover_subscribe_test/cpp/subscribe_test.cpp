#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <opencv2/opencv.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "io/ros2/ros2.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "io/serial/serial.hpp"

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{config-path c  | configs/afzsd.yaml | yaml配置文件路径 }"
  "{d display      |                   | 显示视频流       }"
  "{foxglove       |                   | 发布EKF装甲板到Foxglove }"
  "{foxglove-port  | 8765              | Foxglove WebSocket端口 }";

int main(int argc, char ** argv)
{
  //指令行参数读取
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>("config-path");
  tools::Exiter exiter;
  io::ROS2 ros2;
  io::Serial serial(config_path);

  while (!exiter.exit()) {
    geometry_msgs::msg::Twist msg;
    if (ros2.sub2nav(msg)) {
      tools::logger()->info(
        "linear.x:{} linear.y:{} angular.z:{}", msg.linear.x, msg.linear.y, msg.angular.z);
    }
    serial.send(
  false, false ,false, 0,0,0,0, msg.linear.x, msg.linear.y, msg.angular.z, false,0);
    std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  return 0;
}
