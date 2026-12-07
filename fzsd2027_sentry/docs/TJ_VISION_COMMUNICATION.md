# tj_vision 通信接口核对

> 当前导航速度参考已改为云台前向，保留现场 200Hz 与 -1 平移；下文原现场记录不替代新坐标约定。见 [云台导航修正](GIMBAL_NAVIGATION_20261207.md)。tj_vision 本身未修改。

> 以下“当前机器”记录来自 2026-12-07 返回的实车代码包，路径 `/home/rm/...` 指原实车电脑；不是本机新做的设备实测。当前默认通信配置以 `config/robot_io.yaml` 为准（200Hz、平移取反）。历史 50Hz 结果仅代表当时配置。

## 当前机器对接（2026-12-06）

实际目标为 `/home/rm/Desktop/tj/tj_vision`，下述接入仅修改导航工作区，不修改或在该目录内构建。已读取实际的 `io/ros2/subscribe2nav.cpp`、`ros2.cpp`、`src/aaa_yq.cpp` 和 `src/aaa_fzsd.cpp`，不再仅依据归档副本判断接口。

链路：导航规划 → `/fzsd2027_sentry/chassis_cmd` → `twist_output.py` → `/red_standard_robot1/cmd_vel` → tj_vision 的 `io::ROS2::sub2nav()` → `serial.send()`。实际 `aaa_yq` 和 `aaa_fzsd` 都传入 `linear.x`、`linear.y`、`angular.z`，无需新增消息转换或另开串口。

2026-12-06 后续核对本机 fzsd2025：其 fake_vel_transform 在世界到车体旋转后，将 vx、vy 取反以匹配电控“后/右为正”的约定；wz 不取反，初始自旋为 0。当前 NeuPAN 已有世界到车体旋转，因此只在 twist_output 输出端补上 `command_linear_sign: -1`（config/robot_io.yaml），保留导航内部的“前/左为正”。该变更需要重新启动导航才生效；本次没有自动启动实车、改动 fzsd2025 或 tj_vision，也没有验证车辆恢复运动。此前已经观测到非零速度到达视觉端，不能仅凭坐标修正判定完全不动的故障已解决。

在两个终端使用相同的 `ROS_DOMAIN_ID`（以下为 0），保持相同 RMW 和网络发现配置。先按视觉侧现有部署方式运行支持导航订阅的入口，例如：

```bash
cd /home/rm/Desktop/tj/tj_vision
source ./setup.bash
export ROS_DOMAIN_ID=0
./build/aaa_yq -c=configs/afzsd.yaml
```

再在本导航工作区启动：

```bash
./setup.sh --robot  # 首次使用 --with-mid360 时构建雷达、Point-LIO 和全部消息包
export ROS_DOMAIN_ID=0
./run_tj_nav.sh --with-mid360 --mapping --check
./run_tj_nav.sh --with-mid360 --mapping
# 已有地图导航使用：./run_tj_nav.sh --with-mid360 --map /绝对路径/map.yaml
```

`run_tj_nav.sh` 复用正式实车入口并固定正确的通信话题；传感器、地图和网页参数仍由原入口处理。省略 `--with-mid360` 可接已有 `/robot/odometry` 和 `/robot/lidar/points`。加 `--check` 只检查依赖和配置；加 `--dry-run` 仍输出到隔离预览话题。停止导航用 `./stop_robot.sh`，视觉进程按其现有方式管理。

只读确认运行中的连接：

```bash
source env.sh
ROS_DOMAIN_ID=0 ros2 topic info /red_standard_robot1/cmd_vel --verbose
```

应出现 `geometry_msgs/msg/Twist`、导航发布者和 `nav_subscriber`，订阅 QoS 为 best effort。导航输出默认 200Hz，`vx/vy` 单位 m/s，`wz` 单位 rad/s。

速度话题只能由当前选定的控制源发布。`run_robot.sh` / `run_tj_nav.sh` 启动时会检查已有发布者；若发现旧 `fake_vel_transform`、手柄节点或另一套导航占用该话题，会列出节点并拒绝启动，避免两路速度交替覆盖。视觉侧 `nav_subscriber` 是订阅者，可保持运行。若需要导航与手柄切换，应由速度仲裁节点统一输出到此话题，各控制源使用独立输入话题。

复现对**实际 tj_vision 源码**的无设备验证：

```bash
./setup.sh --interfaces-only
./verify_tj_communication.sh
# 也可指定其他只读源码目录：./verify_tj_communication.sh /path/to/tj_vision
```

`--interfaces-only` 仅构建通信消息包，不能代替 `--with-mid360` 所需的 `./setup.sh --robot`。若启动时报 `No module named 'livox_ros_driver2'`，先完成硬件构建，再重试上述 `--check`。

构建产物仅写入本工作区 `run/tj_external_build`，实际订阅器在 ROS domain 46 的 `/neupan_comm_test/cmd_vel` 上接收测试速度；结果为 `verification/tj_external/roundtrip.json`。此验证不运行完整视觉程序，不打开相机或串口。传感器门禁及正式输出话题可另运行 `ROS_DOMAIN_ID=48 python3 runtime/verify_twist_output.py`。ROS 接收成功不代表电控或实车运动已验收。

实际接收器会缓存最后一帧且无接收超时；导航正常运行时会因命令/传感器超时持续发零，正常停止也发送零，但导航被强杀或 ROS 链路中断后的接收侧归零无法在禁止修改 tj_vision 的条件下补上。

本次验证：实际 C++ 订阅器收到 469 帧，三轴值、模式拒绝及命令超时测试通过；正式 Twist 输出的 27 项检查通过，实测 49.98Hz。`verification/tj_external/source_audit.json` 记录实际源码 SHA256、测试二进制 SHA256 以及目标目录 1874 个文件的大小/修改时间核对结果：源码和配置未发生变化，观察期间有两个已有运行日志更新（`debug/aim_test2026-12-06_20-35-23-896.csv`、`logs/2026-12-06_20-35-23.log`）。本次任务没有向 tj_vision 目录写入文件或启动完整视觉程序。`navigation_check.log` 为新对接入口的 `--check` 结果。没有进行实车运动验收。

## 历史归档记录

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
