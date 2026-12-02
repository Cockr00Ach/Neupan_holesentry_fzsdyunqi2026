# 通信包隔离诊断

这里保留用户通信包四个原文件及 SHA-256 清单，并编译其中原始 `Subscribe2Nav`。
诊断代码只收发 ROS 消息，不包含 `Serial`，不打开串口，不运行原包的发送例程。

原包订阅 `/red_standard_robot1/cmd_vel`（Twist），当前 NeuPAN 输出
`/red_standard_robot1/robot_base/chassis_cmd`（ChassisCmd）。两者类型不同，需要适配。
本工具只接受 `VELOCITY`，原样保留底盘坐标的 vx/vy/wz；拒绝 FOLLOW_GIMBAL
等模式，避免丢掉模式及其参考系。

```bash
cd /home/baymaxwish/fzsd2026/src/NeuPAN/example/fzsd2026
source /opt/ros/humble/setup.bash
source /home/baymaxwish/fzsd2026/install/setup.bash
cmake -S communication -B communication/build
cmake --build communication/build -j2
```

两个终端分别运行（均需上述 ROS 环境）：

```bash
python3 communication/velocity_preview.py --seconds 8
```

```bash
communication/build/subscribe_readonly --seconds 5 --ros-args \
  -r /red_standard_robot1/cmd_vel:=/neupan_comm_preview/cmd_vel
```

输出默认是隔离的 `/neupan_comm_preview/cmd_vel`，不要改成模拟器/实车的
`/red_standard_robot1/cmd_vel`；该话题本身也是底盘控制输入，会与现有控制竞争。
可用 `--input-topic`、`--output-topic` 指定专用测试话题。适配器收到合法输入时立即
发布，随后以 50 Hz 更新；输入按单调墙钟超过 0.25 秒立即置零，即使仿真时间暂停。
未知类型、非有限值、非平面分量和超限值均立即清掉旧指令并输出零。
默认 5 m/s、5 rad/s 是诊断输入有效范围，不代表实车安全速度。

原始订阅器缓存不会失效，因此 C++ 输出分别报告真正旁路 callback 的
`observed_frames` 和调用原 `sub2nav` 成功的 `successful_original_reads`。
两者不能当成同一个计数。程序默认墙钟 5 秒自动退出，未收到消息时返回码为 2。

```bash
python3 -m pytest -q communication/test_velocity_preview.py
```

2026-12-02 实测：实时仿真导航输出为 19.998 Hz，原 `cmd_vel` 无发布者。
经隔离适配后，原 C++ 订阅代码在 5 秒内真实收到 350 帧（当时车辆停车，值为零）。
独立测试话题注入三组正负 vx/vy/wz，包括 2.5 m/s 的合成值，原订阅接口均逐项读到；
FOLLOW、NaN、未知模式均输出零，断流后 **0.2546 墙钟秒**归零。2.5 是软件测试值，
这项通信测试不代表车辆达到该实际速度。日志与 JSON 在上述 validation 目录。

```bash
python3 communication/test_ros_roundtrip.py
```

适配器的超时只在其进程正常运行时有效；原发送例程本身没有超时保护。
真实硬件接入前仍需补齐原串口接收端/下位机的失联行为，不能把此诊断器当完整实车驱动。

完整审查见 `../validation/2026-12-02/communication/package_audit.md`。
真实串口联通尚需匹配的 `io::Serial` 实现、`configs/afzsd.yaml`、帧头/校验/字节序
定义及实际设备。归档中的 `serial.hpp` 只声明协议结构，不能据此确认线协议。
