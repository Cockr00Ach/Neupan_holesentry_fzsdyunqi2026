# 云台安装与坐标审计（2026-12-07）

> 以下保留当时审计/整合状态。后续已切换云台导航参考并归档旧参数，当前配置与验证以 [云台导航修正](GIMBAL_NAVIGATION_20261207.md) 为准。

本次仅审查返回日志和本机旧源码，并改进网页诊断；未接通实车、未验证下位机当前速度参考轴、未用猜测角度替换生产定位。

## 已核实的差异

`/home/baymaxwish/fzsd2025/src/fzsd2025_robot_description/resource/xmacro/fzsd2025_sentry_robot.sdf.xmacro:21` 的有效配置为：

```
parent=gimbal_yaw
xyz=(.04541, .19059, .28)  # 相对云台，不是相对底盘，也不是最终离地高度
rpy=(-pi/4, 0, 0)
```

旧 Nav2 reality 配置多处以 `gimbal_yaw` 为 robot_base_frame。当前 `config/robot_mid360.urdf` 则使用 `base_footprint` 的固定关节，xyz=(.16,0,.256)、rpy=(-pi/4,0,pi/2)。这套底盘静态安装假设不能直接表示用户此次说明的可转云台安装。不同 parent 下的平移不能直接替换数值；必须先取得底盘到云台转轴的变换。

当前 adapter 将 LIO IMU 位姿用固定外参换算为 base_footprint，未接下位机姿态或云台关节状态。bridge 又用这个 yaw 将世界速度旋转成“车体”速度。输出端 `linear_sign=-1` 只改变平移符号，不能修正任意 yaw 误差或动态云台/底盘关系。

## 旧通信实际有过的姿态反馈

- fzsd2025 的 fzsd_vision_serial_driver 创建 `serial/imu`（sensor_msgs/Imu）和 `serial/gimbal_joint_state`（sensor_msgs/JointState）。publishImuData 将输入 RPY 当弧度转四元数，publishJointState 填充 gimbal_pitch_joint / gimbal_yaw_joint。字段命名并不能单独证明这台车 MCU 当前具体发的是哪块 IMU。
- `/home/baymaxwish/autoaim/autoaim/src/vision_serial_driver/src/vision_serial_driver_node.cpp:238,406` 发布 `/serial_driver/robot`，含 self_yaw/self_pitch；TF 的 yaw 由 robotYaw 乘 pi/180，pitch 还取负号，原值为度。该版本发布的是 aim_odom → aim_gimbal_link，不能直接把数值当 LIO map 下的底盘 yaw。
- 当前 tj_vision vendor 的 publish2nav 发布 `/serial_driver/aim_target`（瞄准目标），不是下位机实测姿态。依赖 vision_interfaces 已安装，不代表新导航已经订阅姿态。
- 本机 fzsd2025 fake_vel_transform 用 odometry yaw 做世界到参考体的旋转，其源文件本身没有平移取反。返回包对 `/home/rm/fzsd2025` 的比较记录则有取反：两台机器的版本不可混为同一份已验证电控定义。

## roll −45° 如何核对

roll 绕雷达/云台前向 X 轴，单独正确应用不会将 X 前向转成侧向；它会影响 Y/Z。左侧安装的位置偏移与 roll 是不同参数。必须统一旋转顺序、主动/被动变换及 parent，安装补偿只做一次。

返回包较晚一段 imu_motion 的均值加速度约 (.00294,-.73756,.66161)g，在静止重力假设下 atan2(ay,az) 约 −48°，与“约 −45° 倾斜”相符，不能据此认为应改成 +45°。该片段和导航异常片段不同时，不能拿它证明异常时刻 LIO 没有漂移。

## 日志能说明什么

`velocity_drop/samples.json` 的 14.03 秒片段里有 85 条状态：30 条 blocked，原因均为 local_obstacle_guard；介入计数从 215 增至 335，求解耗时范围 28.07–162.49ms。odom / points 分别有 3 个样本年龄超过 .35s。说明存在上游制动和输入延迟，最终速度话题升到 200Hz 不会消除这些发零条件；该历史片段本身约 48Hz，不能冒充修改到 200Hz 后的新实测。

该片段的导航参考 yaw 多次跨 ±pi，连续展开跨度约 1398.5°。这里只能说估计参考方向在大幅转动，缺少同时间的下位机/云台姿态，不能推断真实车头也转了这么多，或断言仅由固定 90° 外参造成。固定 yaw 偏差本身不能解释持续多圈旋转，LIO 姿态稳定性也需要对照。

详细统计保存于 `verification/2026-12-07/frame_review/log_analysis.json`。没有同步原始点云、LIO 与 MCU/关节角的 rosbag，不应宣称已经完成故障回放或现场定位修复。

## 修正所需的闭环

1. 分清 `map/odom`、云台 yaw 参考、底盘参考、LiDAR/内部 IMU 五类坐标；网页箭头非零不等于错误，局部地图零向与下位机绝对 yaw 必须先对齐。
2. 雷达相对云台安装按完整 RPY/平移处理；云台相对底盘用同时间反馈更新。雷达与自身 IMU 的外参仍是固定的，不重复套用车身安装。
3. 若规划/速度参考定义为云台前向，位置原点仍要明确到转轴/底盘中心；车身碰撞体积要按云台与底盘相对角计算。若下位机接收底盘速度，则最后再转换到实际底盘参考一次。
4. 需确认当前 tj_vision 的实测姿态话题及其单位/零向；当前库中的 AutoAim 目标不能替代反馈。之后做“只转底盘”“只转云台”“全车平移”对照，同时间检查点云、模型轴、世界参考路径和最终控制矢量。

## 网页已完成

3D 点云移到主画面，支持 2D/3D/双视图、拖动旋转、滚轮缩放、聚焦车周和面板收起。高度采用真实 XYZ 等比例，不再放大 1.35 倍；叠加各类路径及当前导航参考 XYZ 轴。未接入的独立云台/底盘姿态明确显示为“未接入”，不会把导航 yaw 冒充实测车头。

新增 `/neupan_scene_cloud`：按扫描时间使用已有变换，保留地面和高处回波供显示，最多4000点/5Hz；它不进入控制。原障碍点云和 MPC 输入保持原路径。网页拒绝非 map 坐标场景点，过期场景明确提示，诊断展示保护原因、计数、输入年龄、安装 RPY 和规划耗时。

隔离域 65 的页面验证只回放旧 Gazebo 采集，页面标记 offline replay；未发布任何控制。截图 `verification/2026-12-07/frame_review/web_3d.jpg` 不代表实车问题已修复。
