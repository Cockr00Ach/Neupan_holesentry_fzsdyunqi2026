> 历史 12-07 验证记录。当前外参/外廓及运动门禁状态已由现场调整，见 [12-09 整合](FIELD_INTEGRATION_20261209.md)；时间连续性保护见 [漂移恢复](DRIFT_RECOVERY_20261209.md)。

# 云台安装、导航参考与停车修正（2026-12-07）

本轮按用户说明将“整车前向”定义为云台前向，默认生产链已经切换。没有修改 tj_vision、打开其串口或运行真实车辆；当前通过的是单测、合成 ROS 和实际 Gazebo。原始反馈来源审计保留在 [FRAME_AUDIT](FRAME_AUDIT_20261207.md)，历史现场代码整合保留在 [FIELD_INTEGRATION](FIELD_INTEGRATION_20261207.md)。

## 坐标与安装

旧 fzsd2025 模型将 MID360 固定在 gimbal_yaw，而本项目之前把它当作固定在 chassis 的雷达，且套用了另一组 yaw/平移。当前 `mid360_gimbal_navigation.urdf` 恢复旧云台链：地面到 yaw 轴 .076+.1376=.2136m；yaw 轴到 LiDAR 为 (.04541,.19059,.28)m，roll=-45°、pitch=0、yaw=0，合成离地高度 .4936m。数值来自旧源码，尚未重新实测。

`gimbal_navigation_base` 是地面中心的虚拟导航参考，X 跟云台前向。只要 yaw 转轴与底盘旋转中心共轴，LiDAR/IMU 到该参考的变换是固定的，LIO 能直接换算出该参考的位置、姿态和转动杠杆臂速度。底盘可在其下方独立旋转，不应因此让导航中心绕着雷达走圆圈。此方法不能同时恢复独立底盘 yaw；没有伪造底盘反馈，也没有读取 AutoAim 目标冒充反馈。若实物转轴不共轴、雷达改装到 pitch 架，必须更新完整机械模型与动态参考方案。

原始 CustomMsg/IMU 保持原坐标。SDK 外参仍为零；Point-LIO 的 LiDAR→内部 IMU 外参不包含车身 roll，安装补偿不重复叠加。此前 `robot_mid360.urdf` 和返回包 .20m 过滤参数分别保留在 `mid360_legacy.yaml`、`robot_body_field_20261206.yaml` 中，供追溯。

## 自身过滤与障碍

Point-LIO 输入和导航点云都使用共享车身几何。由于没有独立底盘角度，按各部件高度对其 AABB 做全 yaw 包络，保守覆盖车轮、装甲、底盘及云台运动部件。默认余量由现场的 .20m 恢复为 .02m，避免继续用大面积裁剪掩盖错误外参。按高度分层的包络仍会删除其内部的真实物体，尤其上部已有运动包络再旋转后比真实几何更保守；不能称为精确动态车身过滤。该处理在最终外接圆保护覆盖范围内，实际附件仍须核尺。

新回归以旧机械碰撞表面独立生成 35,352 个采样点，在 25 个底盘方向上验证过滤覆盖；同时检查包络外的低障碍点保留。地面拟合、4cm 最小障碍高度、.025m 地面容差及 12cm/18cm/悬空障碍测试继续保留。4cm 台面能否安全跨越仍未实车验证，没有为了跑通而当作可通行地面删除。

## 速度、路径与保护

生产 `robot.yaml`、`mid360.yaml` 和 `robot_io.yaml` 显式使用同一个 gimbal 参考，入口检查它们的模式和 base_frame；世界速度旋转到云台参考一次。外部仍为 `/red_standard_robot1/cmd_vel` 的标准 Twist、200Hz，保持返回包平移符号 -1。当前 tj_vision 只负责订阅/转发，不修改其源码。接收端须沿用现场“以云台前向为整车前向”的约定；本次未证明 MCU 的实际实现，若改收底盘轴速度，必须有实测相对角再换算一次，不能靠改正负号处理。

局部规划膨胀改为 .78m，与约 .69m 的最终保护圆及制动距离协调。转角平滑、抽稀后的整段重新检查障碍，A* 不穿对角夹角；不通过降低保护范围换取好看路线。保护导致停车时优先重规划，不触发无观测倒车逃逸。减速下限从与最大速度相同的 .6 调到 .15m/s，使接近目标和障碍时的减速真正生效。实车限速仍为 .6m/s、最大加速度 .8m/s²，尚未在车上提速验收。

新增原始陀螺与 LIO 姿态一致性门禁：.5s 窗口中，SO(3) 姿态变化不得超过原始 gyro 的角行程加 .25rad 和少量时间容差。IMU 时间覆盖不足时暂停新导航位姿；明显矛盾会锁定故障、停止导航位姿和点云，最终输出适配器沿用 .35s 输入门禁归零。没有篡改 LIO 轨迹或把漂移位姿直接拉回旧图。此检查可阻断明显异常，不能消除慢漂移、证明位置绝对正确或替代地图重定位。

## 网页与仿真

主画面支持 2D/3D/双视图、等比例场景点云和路径。导航参考轴、LiDAR 安装轴分开绘制；速度箭头先从参考体旋转到世界坐标，修复此前箭头方向不一致。实车底盘 yaw 未测量时画转动包络。仿真叠加橙色 C 底盘轴并明确标为 Gazebo 真值，不冒充 MCU/LIO。

新增 `sim_gimbal.yaml`：雷达实际挂在可独立转动的 gimbal_yaw 上，roll=-45°、侧置平移、MID360 视场与生产处理一致。`sim_gimbal_reference.py` 仅运行在本项目非零 domain 的已登记 Gazebo 中，发布明确标记的真值导航参考，并把云台参考速度换算成仿真插件要求的底盘速度；它不属于实车估计器。仿真底盘横向起步原有明显拖斜，仿真专用 PI 积分增益 x80→120、y160→500；没有修改实车电控。

历史多车仿真入口仍保留旧固定安装 profile；新云台 profile 当前只支持单个导航机器人，禁止与旧 peer exploration 混用。固定安装 profile 可以覆盖 xyz/rpy；云台 profile 必须在 URDF 修改完整参考链，避免 Gazebo 与导航处理不同步。

## 本轮验证

证据在 `verification/2026-12-07/gimbal_navigation/`：

- `core.log`：371 项核心回归通过；`geometry_tests.log`：29 项硬件几何/保护测试通过。
- `gimbal_adapter.json`：合成 ROS 动态底盘/云台姿态下，中心和速度换算误差在浮点精度内；注入原始 gyro 静止而 LIO 快转，锁定 `lio_rotation_disagrees_with_raw_imu`，新导航位姿和点云均停止。没有真实控制发布。
- `mid360_pipeline.json`：真实编译的原生 Point-LIO 处理合成 50Hz CustomMsg/200Hz IMU，通过新的安装/过滤/惯性门禁；原始时间戳、地面和断流归零检查通过。
- `twist_output.json`：标准 Twist 的 200Hz、-1 平移、QoS、无效输入、源时间与断流归零检查通过。
- `gazebo_report.json`：独立底盘旋转、云台旋转、前向/斜向平移、两段真实 Gazebo 绕障；按场景源几何独立检查 .6×.5m 外廓，无障碍重叠。场景点云在各阶段与源世界表面对照，避免仅凭“到达”或看起来不歪来通过。

最后一次实际运行：底盘旋转跨度 8.375rad，云台方向跨度 .0491rad，中心最大偏移 9.10mm；只转云台跨度 6.283rad，底盘方向跨度 .00150rad。前向 2s 位移在导航轴为 (.409,−.052)m，斜向 1.5s 为 (.208,.171)m。两段绕障分别 22.82s / 12.07s 到达，最终距目标 .268 / .282m，外廓最小分离轴间隙 .540m，无重叠采样。旋转/平移各阶段场景表面误差 p95 为 .011–.015m；LiDAR IMU 完整启动参考对齐后的方向误差 p95 为 .00273rad。单次起步侧偏仍约 5cm，不等于已经验证实车方向精度。

该仿真导航使用从世界几何生成的完整 PGM，不是新 SLAM 地图；位姿来自 Gazebo 真值，不是实车或 Gazebo 中的 Point-LIO。原生 Point-LIO 的验证是另一个合成传感器测试。二者均不能替代真实雷达运动、时间同步、电控和长期漂移验收。实际数值见 report/summary 和轨迹图，不用旧失败记录冒充新成功。

### 复现

```bash
./setup.sh --simulation
./setup.sh --robot
./verify.sh
./verify_hardware.sh   # 合成输入，所有本项目服务先停止

source env.sh
export ROS_DOMAIN_ID=67 IGN_PARTITION=fzsd2027_gimbal_repair GZ_PARTITION=fzsd2027_gimbal_repair
export NEUPAN_SPAWN_ROBOTS=red_standard_robot1
export GZ_WORLD_YAML="$PWD/verification/2026-12-07/gimbal_navigation/world.yaml"
python3 runtime/generate_perception_map.py
./run_sim.sh --world perception_test --nav-only --headless --no-bridge --wait \
  --lidar-config "$PWD/config/sim_gimbal.yaml" --web --web-port 8092
python3 runtime/verify_gimbal_simulation.py
python3 runtime/plot_gimbal_verification.py
./stop_sim.sh
```

上车前在目标机重新 `./setup.sh --robot`，核对新的 URDF、雷达 IP 和速度参考。旧错误外参建出的地图可能已经变形，不能靠一次 initialpose 修复非刚性畸变，应重新建图。

```bash
./run_robot.sh --with-mid360 --dry-run --check  # 只检查配置
./run_tj_nav.sh --with-mid360 --mapping --dry-run  # 启动雷达/LIO，控制仅预览
# 按原有流程先启动未修改的 tj_vision；确认外参和实际速度参考后：
./run_tj_nav.sh --with-mid360 --mapping
./stop_robot.sh
```

现场实测未完成项集中列在 [TASKS.md](../TASKS.md)，包括独立姿态反馈、实物尺寸、4cm 台面、长时间重定位和 RMUC 坡面。
