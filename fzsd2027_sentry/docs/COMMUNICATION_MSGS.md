# 对外速度接口

按用户确认，对外只需发布 `/red_standard_robot1/cmd_vel`，类型 `geometry_msgs/msg/Twist`，由对方通信程序订阅。`geometry_msgs` 是ROS标准消息包；接收速度不需要 rmoss_interfaces、fzsd_rm_interfaces 或 vision_interfaces。

`config/robot_io.yaml` 统一定义正式话题、消息类型和默认50Hz频率。正式发布入口是 app/communication/twist_output.py；--dry-run只向隔离预览话题发布。以下自定义消息保留供项目内部及旧工作区兼容，不作为对外速度协议。

# 通信消息与导航接口

`src/fzsd_rm_interfaces/` 来自旧工作区的同名包，保留原来的 8 份 `.msg` 和 MIT 许可证。只补齐 `std_msgs` 构建依赖和运行时导出，不更改消息字段或串口协议。原始归档仍在 `optional/legacy_serial_driver/`，默认构建不会扫描该归档目录。

## 导航输出

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/fzsd2027_sentry/chassis_cmd` | `rmoss_interfaces/msg/ChassisCmd` | NeuPAN 内部底盘指令，当前实车入口使用 `VELOCITY` 模式。 |
| `/red_standard_robot1/cmd_vel` | `geometry_msgs/msg/Twist` | `config/robot_io.yaml` 中默认的 `command_topic`，供外部通信节点订阅。 |
| `/fzsd2027_sentry/preview/cmd_vel` | `geometry_msgs/msg/Twist` | `run_robot.sh --dry-run` 的隔离输出，不应接实车发送器。 |

`ChassisCmd` 包含 `tid`、`type`、`pose`、`twist`、`accel`。已有的 `app/communication/twist_output.py` 只接受 `VELOCITY`，将底盘坐标下 `twist.linear.x/y` 和 `twist.angular.z` 转为 `Twist`；单位是 m/s、rad/s。`FOLLOW_GIMBAL`、`SWING`、`SPIN` 的参考系不同，不能丢掉模式后直接当普通速度发送。

输出话题可通过 `config/robot_io.yaml` 的 `command_topic` 或 `run_robot.sh --cmd-topic` 更改；外部通信节点必须订阅同一个话题。适配器的 `command_timeout` 默认 0.25 秒，仅在该适配器仍运行时提供超时归零，不能替代下位机的失联保护。

## fzsd_rm_interfaces 消息

以下字段直接来自原消息文件。`RobotStateInfo` 使用 `std_msgs/Header`；其余裁判状态消息没有 Header，接收端不能从中读取测量时间。

| 类型 | 字段与用途 |
| --- | --- |
| `Models` | 五个字符串 `chassis`、`gimbal`、`shoot`、`arm`、`custom_controller`，描述机器人部件型号。 |
| `RobotStateInfo` | `header` 和 `models`（`Models`），发布整机部件信息；没有位置或速度。 |
| `EventData` | `supply_station_front`、`supply_station_internal`、`supply_zone`、`center_gain_zone`、`small_energy`、`big_energy`、`circular_highland`、`trapezoidal_highland_3`、`trapezoidal_highland_4`、`base_virtual_shield_remaining`，表示补给、增益区、能量机关及基地护盾状态。占领常量为 `UNOCCUPIED=0`、`OCCUPIED_FRIEND=1`、`OCCUPIED_ENEMY=2`、`OCCUPIED_BOTH=3`；每个字段的适用值以原 `.msg` 注释为准。 |
| `GameRobotHP` | 红蓝双方各自的 `1/2/3/4/5/7_robot_hp`、`outpost_hp`、`base_hp`，共 16 个 `uint16` 血量字段，字段带 `red_` 或 `blue_` 前缀。 |
| `GameStatus` | `game_progress`、`stage_remain_time`（秒）；进度常量为 `NOT_START=0`、`PREPARATION=1`、`SELF_CHECKING=2`、`COUNT_DOWN=3`、`RUNNING=4`、`GAME_OVER=5`。 |
| `GroundRobotPosition` | `hero_x/y`、`engineer_x/y`、`standard_3_x/y`、`standard_4_x/y`、`standard_5_x/y`，表示地面机器人位置。消息本身没有 frame 标记，不能据此假定已与导航 PGM 对齐。 |
| `RfidStatus` | 20 个布尔字段：基地、环形高地、R3/B3 与 R4/B4 高地、能量机关、己敌飞坡前后、前哨站、补血点、己敌巡逻区、己敌大资源岛、兑换区及中心增益点。完整字段名见 `ros2 interface show`；常量为 `NOT_DETECTED=0`、`DETECTED=1`。 |
| `RobotStatus` | `robot_id`、`robot_level`、`current_hp`、`maximum_hp`、`shooter_barrel_cooling_value`、`shooter_barrel_heat_limit`、`shooter_17mm_1_barrel_heat`、`robot_pos_x/y/angle`、`armor_id`、`hp_deduction_reason`、`projectile_allowance_17mm_1`、`remaining_gold_coin`。`robot_pos_angle` 原定义为度、正北为 0，不能直接当 ROS yaw 弧度使用；扣血原因常量为 `ARMOR_HIT=0`、`SYSTEM_OFFLINE=1`、`OVER_SHOOT_SPEED=2`、`OVER_HEAT=3`、`OVER_POWER=4`、`ARMOR_COLLISION=5`。 |

原消息注释沿用裁判协议 V1.6.4。复制消息包不会把它转换为其他年份的裁判协议，也不会自动启用决策、云台或射击控制。

## 查看类型与话题

先完成本项目的机器人构建，再在 `fzsd2027_sentry` 目录下加载环境：

```bash
source ./env.sh
ros2 interface show rmoss_interfaces/msg/ChassisCmd
ros2 interface show fzsd_rm_interfaces/msg/RobotStateInfo
ros2 interface show fzsd_rm_interfaces/msg/RobotStatus
ros2 interface show fzsd_rm_interfaces/msg/RfidStatus
```

查看导航输出，或查看已经由外部通信节点发布的状态；这些命令只订阅消息：

```bash
ros2 topic echo /red_standard_robot1/cmd_vel geometry_msgs/msg/Twist --once
ros2 topic echo /serial/robot_motion geometry_msgs/msg/Twist --once
ros2 topic echo /serial/robot_state_info fzsd_rm_interfaces/msg/RobotStateInfo --once
ros2 topic echo /referee/game_status fzsd_rm_interfaces/msg/GameStatus --once
ros2 topic echo /referee/robot_status fzsd_rm_interfaces/msg/RobotStatus --once
```

上述 `/serial/*` 和 `/referee/*` 是旧 CRC 驱动无 namespace 时的话题，不是新导航会自行生成的数据；实际外部节点若使用 namespace，需相应修改话题名。没有该发布者时，`echo --once` 会继续等待。

## 外部通信驱动接线

旧工作区的 `fzsd_vision_serial_driver` 订阅相对话题 `cmd_vel`。在你们已确认电控协议、并已修复和安装该外部驱动的环境中，以下示例演示将其输入接到新导航默认输出。它是外部驱动的启动示例，本项目不会自动执行；配置中的设备名需要按实际设备修改。

```bash
ros2 run fzsd_vision_serial_driver fzsd_vision_serial_driver_node \
  --ros-args -r __node:=fzsd_vision_serial_driver \
  --params-file "$PWD/optional/legacy_serial_driver/fzsd_vision_serial_driver/config/fzsd_vision_serial_driver.yaml" \
  -r cmd_vel:=/red_standard_robot1/cmd_vel
```

`__node` 与原配置文件的节点键匹配。如果导航使用不同的 `command_topic`，将最后一行右侧同步改为该话题。命令是否能运行取决于外部驱动及其 `serial_driver`、`io_context` 等依赖是否已安装；本项目只启用消息定义，没有自动构建或启动这份旧串口驱动。

旧驱动发布的 `serial/robot_motion` 是 **Twist 速度反馈，不是 `nav_msgs/Odometry`**，既没有积分位姿也没有坐标系标记。导航需要的里程计由 MID360/Point-LIO 链路及坐标适配提供，不能只重命名这个速度话题。旧驱动的 `serial/imu` 也不是 MID360 自带 IMU；原实现沿用控制板毫秒时间戳，不能直接拿它替代 LIO 的雷达 IMU 输入。

`app/communication/vendor/handover_subscribe_test/` 中用户提供的示例使用另一套串口接口；它缺少对应的完整 `io::Serial` 实现及配置。`optional/legacy_serial_driver/` 是另一种 CRC 帧协议，不能当作缺失实现拼接使用。消息能编译、ROS 话题能互通，都不等于两个线协议兼容或真实电控已通信成功。

旧 CRC 驱动原实现还缺少可靠的指令超时和线程/收包保护；本次接入保留其源码供核对，不将其当作已完成实车验证的发送器。完整实车输入与坐标要求见 [REAL_ROBOT.md](REAL_ROBOT.md)。
