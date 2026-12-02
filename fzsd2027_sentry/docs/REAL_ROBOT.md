# 实车接入

## 输入与坐标

修改 `config/robot.yaml`：

- `odom_topic` 必须提供本车底盘姿态的 `nav_msgs/Odometry`。位置应已经处于所用 PGM 的地图坐标系；当前 bridge 直接使用该 pose，不会执行定位系到 map 的额外 TF 变换。不能直接把不同坐标系的 `/Odometry` 改名后认为完成对齐。
- `points_topic` 接收带原始采集时间的 `sensor_msgs/PointCloud2`，XYZ 单位为米、坐标轴对应刚性安装在底盘上的雷达。当前处理期望传感器坐标点；已经转到 world/map 的 `cloud_registered` 会被再次变换，不应直接接入。
- 雷达发布若是 Livox `CustomMsg`，需要现有驱动/转换节点提供 PointCloud2。这份入口不会把 CustomMsg 当作 PointCloud2，也不会自动启动第二个驱动抢设备。
- 里程计可靠性应与桥接订阅匹配（目前 reliable），点云采用 best effort；两者时间应来自同一系统时钟。`use_sim_time` 必须为 false。
- `.506 m` 雷达离地、`.076 m` 底盘偏移、`.6 × .5 × .5 m` 模型来自当前仿真车型。换传感器安装或车体时按实际标定更新；这些数值不是从实车测得。

定位栈负责 map/odom/base TF；实车配置关闭 bridge 的 TF 发布与转发。地图 YAML 的 resolution/origin 和实际 pose 必须一致。

## 控制接口

`config/robot_io.yaml` 的 `command_topic` 是现有通信节点接收的 Twist 话题。桥接内部先发布到 `/fzsd2027_sentry/chassis_cmd`，独立适配器只接收 VELOCITY，将底盘坐标 vx/vy/wz 转为 Twist；不把云台跟随模式当作普通速度。ROS 单位为 m/s、rad/s，正方向需与下位机约定一致。

适配器输入超过 .25 墙钟秒未更新就输出零，拒绝非有限值、非平面分量和超限值。退出时先取消规划并发送零，再停止本目录登记的节点。下位机/串口接收端仍应具有自己的断流归零机制，因为进程被强制终止时软件适配器无法继续发零。

用户给的 `subscribe_test` 四个原文件、诊断代码和 SHA 保存在 `app/communication/`。它缺少匹配的 `io::Serial` 实现与 `afzsd.yaml`；原示例还会无限复发缓存速度。因此交付不自动运行该发送例程，也未验证真实电控协议。

`optional/legacy_serial_driver/` 是旧工作区另一种 CRC 协议的源码，不能当作上述 38 字节协议的实现。本机没有连接到通信板，不能据 ROS 启动成功声称串口已通。

## 启动顺序

1. 在机器人上启动已配置好的雷达、定位和通信节点，确认上述输入类型、坐标和时间正确。
2. `./run_robot.sh --dry-run`，检查网页状态和 `/fzsd2027_sentry/preview/cmd_vel`；这不会向配置的实际 Twist 话题发速度。
3. `./stop_robot.sh` 后，用 `./run_robot.sh --map /path/map.yaml` 或 `./run_robot.sh --mapping` 启动正式入口。两者都等待网页目标/开始按钮；只有显式 `--mapping --auto` 会请求自主探索。
4. 停止用 `./stop_robot.sh` 或前台 Ctrl-C。不要同时运行另一个向相同底盘发布速度的 Nav2/旧控制器。

`optional/hardware_stack/` 保留现有上游 Livox、Point-LIO、定位与地图资源，但 IP、设备、外参和原上游 launch 仍需按实际机器人配置。该目录不在默认 colcon 扫描中，其包含不等于已完成整机联合验证。

