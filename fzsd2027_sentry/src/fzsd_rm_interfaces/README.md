# fzsd_rm_interfaces

来自旧 `fzsd2026` 工作区的通信消息包，保留原来的 8 份消息定义与 MIT 许可证。

- `Models`、`RobotStateInfo`：机器人部件信息。
- `EventData`、`GameRobotHP`、`GameStatus`、`GroundRobotPosition`、`RfidStatus`、`RobotStatus`：裁判状态。

本副本补齐 `RobotStateInfo` 所需的 `std_msgs` 依赖并导出 `rosidl_default_runtime`，没有改变消息字段。它不含串口节点，也不包含 `GimbalCmd`、`ShootCmd` 消息；导航内部的底盘指令使用已有 `rmoss_interfaces/ChassisCmd`，外部通信输入使用 `geometry_msgs/Twist`。

字段、话题和接线示例见 [通信消息说明](../../docs/COMMUNICATION_MSGS.md)。原始副本保留在 `optional/legacy_serial_driver/fzsd_rm_interfaces/`。
