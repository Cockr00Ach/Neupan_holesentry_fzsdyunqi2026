# 导航 Twist 输出

正式入口 `./run_robot.sh` 通过 `twist_output.py` 向 **/red_standard_robot1/cmd_vel** 发布标准 **geometry_msgs/msg/Twist**，外部通信程序订阅该话题。

| 字段 | 含义 |
| --- | --- |
| linear.x | 底盘向前速度，m/s |
| linear.y | 底盘向左速度，m/s |
| angular.z | 底盘逆时针角速度，rad/s |
| 其他分量 | 固定为 0 |

默认50Hz固定发布，reliable / volatile / keep_last(depth=1)，可与对方 SensorDataQoS 的 best-effort 订阅匹配。配置见 ../../config/robot_io.yaml 的 command_topic、command_type、command_rate_hz；ROS_DOMAIN_ID 必须与订阅方一致。

导航内部仍使用 ChassisCmd，外部仅需 geometry_msgs，不必依赖内部自定义消息。输出只接受 VELOCITY；无效模式、非有限值、超限值、命令超时或传感器断流都会清空缓存并输出零。正常退出在ROS上下文关闭前短暂重复发送零；强制杀进程无法保证发出最后一帧，外部通信端仍应按最后接收时间处理失联。

本项目只发布ROS速度，不打开串口，不启动第二个串口发送者，也不向视觉控制话题发布导航命令。

```bash
cd fzsd2027_sentry
source env.sh
./run_robot.sh --with-mid360 --mapping --dry-run  # 仅预览话题
./run_robot.sh --with-mid360 --mapping            # 正式Twist话题
ros2 topic info /red_standard_robot1/cmd_vel --verbose
ros2 topic echo /red_standard_robot1/cmd_vel geometry_msgs/msg/Twist --qos-reliability best_effort
```

`--dry-run` 使用 /fzsd2027_sentry/preview/cmd_vel。`velocity_preview.py` 保留为旧诊断入口的薄兼容层，省略 --output-topic 时仍默认 /neupan_comm_preview/cmd_vel；核心逻辑仅保留在 twist_output.py。

只读验证不打开设备：

```bash
source env.sh
ROS_DOMAIN_ID=48 python3 runtime/verify_twist_output.py
```

该测试在隔离ROS domain的正式同名话题上验证三轴正负速度、发布频率、best-effort接收、命令/传感器超时及退出归零。测试中的合成速度不是实车速度验收结果。

用户原始通信文件、来源SHA及只读C++订阅器仍保留在vendor/，历史资料见 ../../docs/TJ_VISION_COMMUNICATION.md 和 ../validation/2026-12-02/communication/package_audit.md。
