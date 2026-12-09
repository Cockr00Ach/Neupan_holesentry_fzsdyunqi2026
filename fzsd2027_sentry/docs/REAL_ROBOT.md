# 实车接入

## 使用随包 MID360 与里程计

先读 [MID360 配置与启动](MID360.md)。`./setup.sh --robot` 现在会构建 Livox、Point-LIO、坐标适配器、rmoss_interfaces 和 fzsd_rm_interfaces；`./run_robot.sh --with-mid360 --mapping --dry-run` 可联启本目录传感器和导航。单雷达 IP 为 192.168.1.3，主机为 192.168.1.50；实车安装 roll=-45°，从 `mid360_gimbal_calibrated.urdf` 读取完整云台链；XY 来自旧车模型，Z 经现场地面校准，仍须现场核对机械尺寸。

已有地图通过 `--map` 载入，并用 `/initialpose` 或已确认 map←odom 配置完成对齐；不是把原生 `/aft_mapped_to_init` 简单改名。联启不启动 Gazebo、旧 Nav2 或串口。

## 使用外部 ROS 输入

省略 `--with-mid360` 时保持现有外部输入方式，编辑 `config/robot.yaml`：

- `odom_topic` 为本车云台参考的 `nav_msgs/Odometry`，child_frame_id 应为 gimbal_navigation_base；pose 已在所用 PGM 的 map 坐标。若外部输入提供底盘轴方向，必须同时改回匹配的 navigation_reference、base_frame 和 command_reference，不能混用。bridge 直接使用 pose，不另查 TF，因此外部定位栈必须先完成 map 对齐。
- `points_topic` 为 `sensor_msgs/PointCloud2`，XYZ 单位米，保留采集时间；其坐标应与桥接期望的底盘对齐传感器一致。倾斜原始 MID360 点云须先经过本项目适配器或等价变换；不能直接使用 world/map 中的 cloud_registered。
- Odometry reliable，点云 best effort；相同系统时钟，use_sim_time=false。旧时间戳或设备断流会被输出门禁拒绝。
- 名义 .506m 虚拟点云高度和 .6×.6×.5m 规划模型使用现场最终外廓（已含余量和旋转范围），不再重复扩大；虚拟高度与真实安装 xyz 的区别见 MID360 文档。

外部定位栈负责 TF；bridge 的 TF 发布/转发保持关闭。不要同时让不同节点为同一个 TF 子坐标系发布冲突变换。

## 通信输出与消息包

默认 `/red_standard_robot1/cmd_vel` 为 geometry_msgs/msg/Twist，由对方通信程序订阅；以200Hz固定发布，QoS为reliable/volatile/keep_last:1，可兼容SensorDataQoS订阅。云台前向参考 vx/vy/wz，单位 m/s、rad/s。内部 `/fzsd2027_sentry/chassis_cmd` 为 rmoss_interfaces/ChassisCmd，适配器仅接受 VELOCITY，不将云台跟随模式当成速度。

当前实车按 fzsd2025 的已用输出约定配置 `command_linear_sign: -1`：内部 vx/vy 前/左为正，外部输出 vx/vy 后/右为正，wz 不变。世界到云台参考的旋转已由 NeuPAN 完成，输出端仅反转平移坐标。切换接收端约定时修改 config/robot_io.yaml 后重启。

当前通信对象 tj_vision 的 Twist 订阅话题已匹配，vision_interfaces 已纳入构建，详见 [tj_vision 接口](TJ_VISION_COMMUNICATION.md)。旧通信接口包的8类原始消息也保留在 src/fzsd_rm_interfaces，说明及查看命令见 [通信消息说明](COMMUNICATION_MSGS.md)。旧串口发布的 serial/robot_motion 只有速度，不是位姿里程计。

适配器在命令超过 .25s、Odometry/点云超过 .35s、源时间异常或非有限数据时输出零并清缓存。普通新鲜度超时恢复后等待新命令；源时间连续性锁定必须重启 LIO/适配器并重新地图对齐，详见 [漂移恢复](DRIFT_RECOVERY_20261209.md)。停止脚本先取消规划并发送零，只停止本目录登记的进程。独立传感器用 `./stop_mid360.sh`，联启用 `./stop_robot.sh`。

`--dry-run` 将速度发至 `/fzsd2027_sentry/preview/cmd_vel`；只有显式 `--with-mid360` 才启动随包传感器。正式入口等待网页目标/开始按钮，只有 `--mapping --auto` 请求自主探索。

用户给的 subscribe_test 原文件和 SHA 保留在 app/communication；它仍缺匹配的 Serial 实现与配置。optional/legacy_serial_driver 是另一套 CRC 协议，不作其替代，也不自动启动。当前未连接真实电控，不因 ROS 消息发布成功宣称串口已通。

导航点云重处理默认12Hz，缓存最多12帧，每周期选最新且可对齐位姿的一帧，保持原始Header与有界位姿插值；原始MID360/LIO和录包不降频。网页 `pointcloud_source_age` 可查实际已处理源时间年龄；过期仍停车，不能通过改新Header绕过。配置 `robot.yaml:pointcloud_processing_rate`。
