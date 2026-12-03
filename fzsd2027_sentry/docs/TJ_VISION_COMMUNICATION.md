# tj_vision 通信接口核对

2026-12-04 用户最终确认：新导航负责向 /red_standard_robot1/cmd_vel 发布 geometry_msgs/msg/Twist，由对方订阅。以 config/robot_io.yaml 为准，正式输出50Hz。接收方只需标准 geometry_msgs；以下归档恢复说明属于来源记录，不是发布速度的前置条件。

输入 `/home/baymaxwish/Downloads/tj_vision.tar.xz` 当前为 25,374,720 字节，XZ 流截断于 Git pack 中，无法正常解出工作树。其仓库地址目前不可访问。本次从残留 pack 恢复 Git 对象，并逐一匹配归档 Git index 的 blob SHA，读取了已索引的通信代码；不能据此保证归档中未提交的工作树修改也已读取。

归档 main 为 `38acbcd5ddad3ca996abc1543c3c9946a25f01a3`。只读通信副本和来源哈希在 `app/communication/vendor/tj_vision/`。需要完整压缩包才能进一步完成整包核对。

## 导航输出已匹配

`io/ros2/subscribe2nav.cpp`：

| 项目 | tj_vision 接口 | 新导航 |
| --- | --- | --- |
| 话题 | `/red_standard_robot1/cmd_vel` | `config/robot_io.yaml` 的 command_topic，相同 |
| 类型 | `geometry_msgs/msg/Twist` | 同类型 |
| 字段 | linear.x / linear.y / angular.z | 底盘 vx / vy / wz，m/s、rad/s |
| QoS | SensorDataQoS / best effort | reliable publisher 可与 best effort subscriber 匹配，已实测 |

正式发布由 app/communication/twist_output.py 完成，内部模式消息不会直接暴露为外部速度协议。`--dry-run` 仍隔离至 `/fzsd2027_sentry/preview/cmd_vel`；正式入口才发实际话题。两端 ROS_DOMAIN_ID 必须相同。

恢复的 `src/aaa_fzsd.cpp` 确实读取 sub2nav 并使用这些底盘速度；其他视觉入口不能一概视为都已接通。tj_vision 自行管理其通信设备，本项目不另启动串口写入者。

## 消息包

已将归档中 vision_interfaces 的原始 `AutoAim.msg` 和 `Robot.msg` 作为源码加入 `src/vision_interfaces`，随 `./setup.sh --robot` / `--interfaces-only` 构建；不使用归档里的已编译 .so 或 Python 缓存。

`publish2nav.cpp` 向 `/serial_driver/aim_target` 发布 `vision_interfaces/msg/AutoAim`。这是视觉侧发布通道，不能因消息中也有 vx/vy/wz 字段，就把它当作导航速度接收话题。新导航不向该话题发布控制消息，也不修改其控制字段。

```bash
source env.sh
ros2 interface show vision_interfaces/msg/AutoAim
ros2 interface show vision_interfaces/msg/Robot
ros2 topic info /red_standard_robot1/cmd_vel --verbose
```

fzsd_rm_interfaces 和 rmoss_interfaces 仍保留作旧工作区兼容/导航内部接口；tj_vision 的匹配消息包是 vision_interfaces，不是旧 CRC 串口驱动的替代品。

## 可复现 ROS 接收验证

```bash
source env.sh
cmake -S app/communication -B run/tj_communication_build -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build run/tj_communication_build --target tj_subscribe_readonly -j2
ROS_DOMAIN_ID=46 python3 app/communication/test_ros_roundtrip.py \
  --subscriber run/tj_communication_build/tj_subscribe_readonly \
  --output verification/tj_communication
```

该程序编译恢复的原始订阅器，重映射到隔离测试话题，验证正负方向、速度值、拒绝错误模式和命令超时归零；从不打开串口。结果见 verification/tj_communication.json。原始 Subscribe2Nav 会长期缓存最后命令，因此不能把发送端停止等同于通信进程必然归零；原接收端断流行为仍需完整源码与实际电控联合验证。
