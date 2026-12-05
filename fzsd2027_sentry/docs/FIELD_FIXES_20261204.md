# 实车反馈后的第一轮修正

按顺序先处理安装、车体中心、自过滤、3D 建图及可配置仿真。未增加产品 ROS 节点：几何和地面处理是纯 Python 函数；复用现有适配器、bridge 和 Point-LIO 输入回调。

## 参数与来源

- 安装统一由 `config/robot_mid360.urdf` 的 `base_footprint → front_mid360` 固定关节给出；驱动 SDK 外参保持零，避免重复旋转。
- 当前旧 description 已被先前仿真调参改成居中水平；其 Git 留存 `pb2025_sentry_robot.sdf.xmacro` 是 chassis 下 `(0.16,0,0.18)`、roll 30°、yaw 90°。底盘资源定义 chassis 离 base_footprint .076m。因此本次采用 `(0.16,0,0.256)` 与旧 yaw 90°，roll 按用户明确指定改为 −45°。
- **旧文件 y 是 0，并没有确认实际非零 y 的依据。** 实车若有非零 y，需在同一 URDF 中修正；测试中的 −.12m 是故意构造的偏置参数，不是实测值。
- 自身过滤统一读取 `config/robot_body.yaml`：按旧 description 的底盘、轮、机构及云台回转体积配置 15 组车体坐标包围盒，margin=.02m。实车适配器、Point-LIO 输入和仿真 bridge 共享这份配置，避免一个大方盒误删车旁真实障碍；原始距离小于 .10m 的近场回波先单独剔除。
- cloud_height=.506 是虚拟点云参考高度，仍须与 bridge 的 lidar_height 相同；不等于实际安装高度 .256m。

## 处理顺序

1. 原始雷达数据保持原坐标、采集时间；旋转和平移各应用一次。
2. 用完整刚体逆变换将 IMU 位姿/速度换算为底盘位姿/速度，包含转动时的杠杆臂。
   LIO 原点在 IMU；建图时将首次底盘投影高度锚到 map z=0，随后保留竖直运动；手动 initialpose 时使用所给 z，避免模型悬在雷达原点高度。
3. 在真正车体坐标中过滤自身点，然后处理车体 roll/pitch，输出导航点云。原始点云话题保留，便于对照。
4. Point-LIO 输入同样剔除车体回波和非有限/超范围点，但保留下来的点仍为原始 LiDAR 坐标和逐点时间，绝不把车体坐标点当原始雷达点送给估计器。
5. bridge 使用局部鲁棒地面拟合，限制地面截距和坡度，避免把高台/物体顶面直接当地面。仅补偿缓慢地面起伏，不代表坡道通过性已验证。
6. 实车和新仿真地图需至少 3 帧障碍端点确认；未确认点保持未知，不按自由空间放行。实时避障仍保留有效低障碍的实际高度。

PGM 是二维占据图，不能保存“墙”和“矮障碍”的完整三维差别。当前 ground_clearance=.04m，地面自由证据要求高度小于 .025m，中间区域保持未知。高于门限的低障碍仍可能阻挡路线，不能因为矮就自动认定可碾过；4cm 台面在本轮仿真中仍有占据回波，未验收为可通行。若需调整最小可跨越高度，应结合实际底盘离地/通过性。

旧地图中已经积累的自身障碍不会被这次代码自动全局擦掉；检查坐标后清空在线地图重新建图，避免沿用污染结果。不要用清空任意周边区域来隐藏实际障碍。

## 仿真复用实车处理

默认 run_sim/run_mapping/run_nav 使用 `config/sim_lidar.yaml`，从实车 URDF 读取安装。可复制该 YAML，设置 xyz/rpy 覆盖值（米/弧度）：

```yaml
mount_urdf: /绝对路径/fzsd2027_sentry/config/robot_mid360.urdf
xyz: [0.16, -0.12, 0.256]
rpy: [-0.7853981633974483, 0.0, 1.5707963267948966]
```

```bash
./setup.sh --simulation
./run_mapping.sh --lidar-config /绝对路径/自己的雷达配置.yaml --rviz --gui
# 明确对照旧仿真：--lidar-config legacy
```

同一配置同时改变 Gazebo 的物理雷达安装和 bridge 的变换；SDF 用相对 chassis 的 z，处理用相对 base_footprint 的 z，两者差 .076m。新模式取消旧额外 .03m 射线原点偏移，FOV 改为 −7°…52°，不再用扩大的向下视野掩盖实车盲区。Gazebo 仍是规则射线采样，不能当作完全复现 MID360 扫描时序、噪声和 LIO 漂移。

仿真和实车使用同一 `lidar_geometry.py`；该文件与地面拟合均不依赖 ROS。Gazebo 仍用真值里程计，因此旋转仿真只能验证几何/建图，不能证明实车定位失锁已修好。

## 漂移暂缓深入

本次保留异常位姿/速度跳变的锁存保护。触发后停止向导航发新里程计和点云，速度门禁断流归零；不把异常位置截断后继续当作有效定位。修正原因后重启并重新对齐地图。原地转圈后的真实 LIO 大幅漂移根因、重定位算法及失锁恢复留待下一轮排查。

验证脚本：`runtime/verify_tilted_simulation.py`（ROS_DOMAIN_ID=47）、`runtime/verify_sensor_adapter.py`（44）、`runtime/verify_mid360_pipeline.py`（45）；结果保存在 verification，现场轮次记录在 verification/2026-12-04。
