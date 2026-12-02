# subscribe_test 通信包只读审查

审查日期：2026-12-02。归档：`/home/baymaxwish/Downloads/subscribe_test.tar.gz`。归档仅包含四个普通 C++ 源文件，无脚本指令、符号链接或构建配置。未运行发送例程，未打开硬件设备。

## 与当前导航接口的连接

| 项目 | 通信包 | 当前 NeuPAN bridge |
| --- | --- | --- |
| ROS 话题 | `/red_standard_robot1/cmd_vel` | `/red_standard_robot1/robot_base/chassis_cmd` |
| 类型 | `geometry_msgs/msg/Twist` | `rmoss_interfaces/msg/ChassisCmd` |
| QoS | `rclcpp::SensorDataQoS()`，best effort/volatile，depth 5 | publisher depth 10，默认 reliable/volatile |
| 坐标 | 包未说明 Twist 的参考系、单位 | VELOCITY 的线速度为底盘坐标；FOLLOW_GIMBAL 的线速度为云台 yaw 相对坐标 |

订阅类型与话题都不同，不能仅靠话题 remap 接上。best-effort 订阅可接 reliable 发布，QoS 不是这里的主要断点。需要语义明确的适配器或在 bridge 增加明确的硬件输出模式。FOLLOW_GIMBAL 不能只丢掉 type 后裸发 twist：它需要真实云台相对角和下位机对应的跟随模式；当前串口头文件没有明确提供与 ChassisCmd FOLLOW_GIMBAL 一一对应的模式位。直接往模拟器 `/cmd_vel` 发转换结果还会切掉模拟器 follow_mode，不能与现有底盘控制并行重复发布。

## 原发送例程的具体问题

- `subscribe_test.cpp` 每 500 微秒循环一次（名义 2000 Hz），无论 `ros2.sub2nav(msg)` 是否成功，均调用 `serial.send(...)`；首次无消息时 Twist 默认是零，收到消息后则会无限复用最后一帧。
- `Subscribe2Nav::has_msg_` 一旦为 true 就不再失效；没有接收时间、失联超时、停机发送、NaN/Inf 检查和速度上限。上游退出后旧非零速度仍可被持续发送。
- 例程调用 `send(false,false,false,0,0,0,0,vx,vy,wz,false,0)`，其中第三个 false 对应 `vel_control=0`；按头文件注释是“位置控制”，与发送导航速度的意图不一致。实际含义必须以缺失的 serial 实现和下位机协议核实，不能擅自改成 true 后接实机。
- `tracking` 字段是 uint8，注释列 0/1/2，但第一个 `send` 重载参数是 bool，无法表示 2。虽然当前例程传 false 且不开火，仍说明该重载与结构说明不完全一致。
- `msg` 是未带 Header 的 Twist，既无源时间戳也无 frame_id；接收方只能记录本机到达时间做超时。单位和参考系无法由消息本身核验。

## 缺少的文件与本机已有工程

归档缺 `CMakeLists.txt`、`package.xml`、`serial` 类实现、`configs/afzsd.yaml`（设备名/波特率/协议配置）、`io/ros2/ros2.hpp` 及实现、tools/exiter、logger、thread_safe_queue，以及 Eigen/OpenCV/serial/rclcpp 等依赖声明。原包不能单独构建或确认串口线协议。

本机 `/home/baymaxwish/sp_vision_25` 有同名 ROS2 封装，但为另一版 API：其 `Subscribe2Nav` 收 enemy_status/autoaim_target，`ROS2` 不含本例调用的 `sub2nav`，且没有本包所需的 afzsd.yaml 和 Serial 实现。不能直接覆盖该工程同名文件来拼接。

工作区另有 `fzsd_vision_serial_driver`，它具有独立的 CRC/packet_typedef 协议，不能据此推断与本归档的裸结构相兼容。

## 结构布局（当前 Linux/GCC 常见 ABI，float=4、int=4，packed）

`SerialToVision` 共 60 字节，`VisionToSerial` 共 38 字节。原代码只断言 <=64，没有断言精确大小。下表只是内存布局，不代表已确认线协议；帧头数值、大小端、CRC、重同步规则、串口速率均未知。

| SerialToVision 字段 | 字节偏移/大小 |
| --- | --- |
| head | 0 / 2 |
| mode, foeColor | 2 / 1；3 / 1 |
| yaw, pitch, bullet_speed, bigYaw | 4 / 4；8 / 4；12 / 4；16 / 4 |
| current_robot_quantity, blood_warn_state, game_process | 20 / 4；24 / 4；28 / 4 |
| current_state_left_time | 32 / 4 |
| is_success_ourpreempt, is_success_enemypreempt | 36 / 1；37 / 1 |
| q[4]（注释 wxyz） | 38 / 16 |
| bullet_count | 54 / 2 |
| time | 56 / 4 |

| VisionToSerial 字段 | 字节偏移/大小 |
| --- | --- |
| head | 0 / 2 |
| fire, tracking, vel_control | 2 / 1；3 / 1；4 / 1 |
| yaw, pitch, pitch_vel, yaw_vel | 5 / 4；9 / 4；13 / 4；17 / 4 |
| vx, vy, wz | 21 / 4；25 / 4；29 / 4 |
| gyroscope | 33 / 1 |
| time | 34 / 4 |

结论：可立即用独立只读 ROS 订阅器确认当前导航命令实际输出，再进行内存/虚拟串口适配验证。真实收发需完整串口实现、匹配配置和实际设备；目前四个文件不足以证明实机链路已通。

## 本次软件诊断准备结果

`communication/` 新目录已安全提取四个原文件并记录归档及逐文件 SHA-256，原文未修改。CMake 成功编译原 `subscribe2nav.cpp` + 只读 wrapper；不依赖、不链接 io::Serial。wrapper 同时以独立只读旁路 callback 统计真实帧数，防止把原订阅缓存的重复读取当成新帧。

新增 VELOCITY-only ROS 适配器默认输出隔离 `/neupan_comm_preview/cmd_vel`，单调墙钟 0.25 秒输入超时清零，未知/FOLLOW 类型、NaN/Inf、非平面分量、超诊断范围立即清掉缓存并输出零。4 项纯逻辑测试通过（2026-12-02）。这些是软件验证结果，不代表硬件已连接。

root 只读 ROS 图检查发现原 `/red_standard_robot1/cmd_vel` 发布者 0、robot_base 订阅者 1；它与 `robot_base/chassis_cmd` 是同一底盘的两个可替代输入。因此诊断必须 remap 原订阅器到隔离 preview，不能同时往原 cmd_vel 发布。root 后续负责真实在跑的命令输入及隔离向量收包测试，结果另存；本报告未预先宣称通过。
