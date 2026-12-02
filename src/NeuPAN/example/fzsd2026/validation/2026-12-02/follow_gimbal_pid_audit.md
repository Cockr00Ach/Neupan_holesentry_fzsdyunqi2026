# FOLLOW_GIMBAL fast_v1 物理失败：离线审计

本报告仅审查源码与已归档 CSV；未控制、启停、构建任何 ROS/Gazebo 进程或修改控制源码。失败轨迹 `follow_gimbal_fast_v1.*` 保留原样。

## 半角停住的确定根因：把世界头姿态误当相对关节角

`rmua19_robot_base_node.cpp` 实际连线：

- `ChassisController` 接 `gz_gimbal_encoder_->get_position_sensor()`，得到相对底盘的 yaw 关节角。
- `GimbalController` 接 `gz_gimbal_imu_->get_position_sensor()`，得到 IMU 世界姿态。其 `gimbal_state_timer_cb()` 原样发布这一 yaw 到 `/red_standard_robot1/robot_base/gimbal_state`。
- `gz_gimbal_imu.cpp::gz_imu_cb()` 从 IMU orientation 四元数求 yaw 并连续展开，没有减底盘 yaw。

因此，本仿真的 `GimbalCmd.ABSOLUTE_ANGLE` yaw 目标和 `gimbal_state.yaw` 都是世界头角；现有 bridge/验收脚本错误地把该状态当相对关节角。

设底盘世界角为 ψ，实际头世界角为 θ，测试希望的世界头角为 θ*。fast_v1 脚本却给世界角控制器发送 `θ* − ψ`。底盘跟头控制器正确地把相对角 `θ − ψ` 收敛到零，因此稳态满足 `θ = ψ`、`θ = θ* − ψ`，得到 `ψ = θ*/2`。

归档 leg_1 最后 20 个样本：

| 量 | 实测/计算 |
| --- | --- |
| 目标 θ* | −0.785398 rad |
| 底盘 ψ 均值 | −0.392660 rad |
| 原始 gimbal_state.yaw（实际世界头角）均值 θ | −0.392907 rad |
| θ − ψ 的 RMS（实际相对头角） | 0.000527 rad |
| ψ − θ*/2 的 RMS | 0.000321 rad |

原 CSV 的 `joint_yaw` 实为世界头角，`head_world_yaw=body_yaw+joint_yaw` 则是重复加了底盘角。所谓 <0.001 rad 的“实际头世界角误差”因此不是有效物理验收。底盘停住时真实相对头角已约为零，不能由此归因为力矩不足或必须提高 PID 增益。

bridge 的 body→gimbal 变换也存在同一错误：当前把世界头角 θ 当相对角 α；正确应使用 `α = wrap(θ − ψ)`。现有 C++ 跟头分支接真实关节编码器，再做 `R(+α)` 转到底盘是正确方向，无需为这一半角问题提高力矩或反转 PID。

### 下一轮最小坐标修复建议

1. 保持当前 GimbalController 的 IMU/世界角语义，bridge 显式声明 `gimbal_state_frame=world`（若支持其它硬件，可另有 `joint` 选项）。缓存原始世界头角，发布前按实际底盘角计算相对角。
2. 在 bridge 中仍先世界→底盘、滤波/PGM约束，随后用 `R(-(head_world_yaw-body_yaw))` 发 FOLLOW_GIMBAL。也可由已约束的世界速度直接用 `R(-head_world_yaw)` 得到同一 wire 速度；不能额外再减一次底盘角。
3. 状态区分 `gimbal_world_yaw` 和真正的 `gimbal_relative_yaw`，避免再次混用。
4. 验收脚本给 `GimbalCmd.ABSOLUTE_ANGLE` 直接发送渐变的世界头角；直接用 gimbal_state 作为实际世界头角，只有 `wrap(head_world-body_yaw)` 才是相对角。保持原 0.15 rad 验收阈值与失败数据，不通过放宽阈值隐藏问题。
5. 若使用跨 ±π 的长转动，注意该 IMU状态是连续展开角；目标也应选择邻近的连续分支，而非突然跳 2π。当前 ±45/60/90°测试不跨这一边界。

## 另外两个确定缺陷，应独立修复

### PID 参数读取/初始化错误

`rmoss_gz_base/src/pid.cpp`：

```cpp
// 当前错误：imax 值覆盖 imin，imax 从未读入
node->get_parameter(name + ".imax", pid_param.imin);
// 正确
node->get_parameter(name + ".imax", pid_param.imax);
```

同文件 `declare_pid_parameter(name, pid_param)` 的 `.imax` 默认值也错用 `pid_param.imin`，应改为 `pid_param.imax`。`ChassisController::chassis_pid_param_` 和 `GimbalController` 两个 `PidParam` 成员均未 value-initialize，建议使用 `{}`，或在 PidParam 定义内给出完整有效默认值。

当前 get 过程会使 imin 变为配置 imax=+1，imax 留为未初始化值。此影响不可依赖：若垃圾 imax<imin，库跳过积分限幅；若 imax>=imin，则即使 I=0，零积分项也可被夹为 +1 而形成偏置。不能断言它单独解释半角现象，但它是必须修复的未定义参数状态。

官方 math6 PID 实现中，只有 iMax>=iMin 才夹积分项，输出为 offset−P项−积分项−D项：
https://raw.githubusercontent.com/gazebosim/gz-math/ign-math6/src/PID.cc

### robot_base 未启用仿真时钟

`spawn_robots.launch.py` 的 robot_base 参数当前没有 `use_sim_time: True`，已归档参数读取也确认 false。因此 `follow_yaw_limiter.advance(node_->get_clock()->now())` 使用墙钟，不符合按仿真时间限制加速度的设计；RTF变化会改变物理仿真中的实际 slew。最小修复是在 robot_base Node parameters 中加入 `"use_sim_time": True`，再验证暂停、恢复、时钟回跳和稳态跟头。该问题不改变稳态头角方程，不能当作半角根因。

## 如何记录真正送到物理插件的执行目标

`IgnChassisActuator::set()` 实际向 Ignition Transport `/red_standard_robot1/cmd_vel` 发布 `ignition.msgs.Twist`。ROS 的 `/robot_base/chassis_cmd` 只是高层 FOLLOW 消息，其 angular.z=0 不能代表底层执行角速度。

优先使用只读 `ign topic -e -t /red_standard_robot1/cmd_vel` 捕获；消息没有 header，记录接收墙钟与最近 /clock 时间。需要与 ROS 遥测同步时，可另起单向诊断 bridge，ROS输出必须使用隔离名称：

```yaml
- ros_topic_name: /neupan_debug/red_standard_robot1/chassis_target
  gz_topic_name: /red_standard_robot1/cmd_vel
  ros_type_name: geometry_msgs/msg/Twist
  gz_type_name: ignition.msgs.Twist
  direction: GZ_TO_ROS
```

下一轮获准实测时再启动该 bridge，并同步录 `/clock`、上述执行目标、`chassis_odometry_gt`、真实 `/joint_states`（yaw joint）、世界 `gimbal_state`、高层 `chassis_cmd` 与 bridge status。不能把诊断 ROS 输出也命名成 `/red_standard_robot1/cmd_vel`：ChassisController 正订阅该 ROS 名称，反灌执行指令会调用 `cmd_vel_cb()` 取消跟头，制造新反馈环。

判断路径：若真实关节角已约零、执行 ω 约零，说明跟头本身已收敛而世界目标/观察器错了（本次证据吻合）；只有在正确世界目标下关节角仍明显非零、执行 ω 非零而实际 ω 为零时，才继续查内层速度环/摩擦/力矩。先修坐标语义、PID读取和时钟，分别留存对照，不同时盲调增益。
