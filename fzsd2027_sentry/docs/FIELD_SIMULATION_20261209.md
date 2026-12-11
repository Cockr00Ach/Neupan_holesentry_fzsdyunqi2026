# 左置 MID360 实车安装仿真

12-11更新：新增跟头/速度选项、单次软净空搜索及窄通道测试，取代下文历史的逐级硬净空搜索。当前复现和证据见 [导航优化记录](NAVIGATION_REFINEMENT_20261211.md)。本文件保留12-09的试验条件和结果。

## 当前入口

```bash
./setup.sh --simulation
./run_sim.sh --field --world perception_test --headless --nav-only --wait --webpage
# 用自己的PGM：加 --gmap /绝对路径/地图.yaml
./stop_sim.sh
# 在线建图：./run_mapping.sh --field --world perception_test --headless --webpage
```

`--field` 选用 `sim_mid360_field.yaml` 与实车 `robot.yaml`：LiDAR 在云台左侧 `(0.04541,.19059,.3936)m`、roll −45°；导航原点在云台转轴地面投影，云台独立转动；最终60×60cm外廓、10cm障碍阈值、地形地面过滤和 .6m/s 上限一致。普通入口仍保留历史仿真配置。不要同时运行另一套本项目仿真。

## 扫描与遮挡

传感器真实安装姿态和垂直 FOV −7°..52° 由同一配置导入 Gazebo 与桥接处理。使用200×20条固定栅格射线、50Hz，名义20万射线/秒；这只匹配名义点量与视场，尚未模拟 Livox 非重复扫描图案、反射材料、真实噪声及质量标签分布。

右近侧低物体缺少回波由倾斜视场与物理遮挡自然产生，没有补全右侧点，也没有把所有右侧高墙一刀切掉。对照试验在初始车体左右各1.2m放置18cm物理方块：左侧必须有回波，右侧不应有近处回波。只观察右侧零点不够，必须同时通过左侧阳性对照。

另修复 Gazebo 自己的光学外壳假遮挡：射线原点处在显示外壳内部，原先连左侧对照都看不见。仅把雷达自身 visual 放到独立 visibility 位，并让该雷达排除此位；摄像机仍看得到外壳，车辆车身与环境物体继续参与遮挡。没有移动光学安装点。

右盲区中没有被PGM表示、也未曾被可见侧观测的新增低物体，当前单雷达不能保证发现。完整视场或提前观测需真实传感器/机械方案；不能从这次已知PGM试验推导“右侧新增障碍也可靠”。

## 参考与跟踪

PGM始终保留 .30m 硬半径和原碰撞保护。新增 `route_preferred_clearance` 软偏好，宽处先给MPC更宽净空，瓶颈按 .1m 逐级放松，最后允许原有硬半径路线。靠近端点渐变过渡，平滑/抽稀/缓存路线重接都检查所选净空，避免先规划宽路线再抄近道切回障碍旁。

密集参考点选择改为在有限前向窗口完整查找最近点，避免把“第一个进入10cm范围的旧点”反复当作最近点；指针仍只向前，不因自交路径跳回历史段。没有改低障碍代价或取消物理保护。

另确认原始50Hz扫描全部同步重处理会挤占里程计/控制回调时间，点云年龄呈锯齿上升并周期触发 .8s 超时；第7轮记录中有109个超时停车状态帧。导航侧新增 `pointcloud_processing_rate:12`：接收保留最多12帧（50Hz下 .24s）的有界历史，每周期选择最新且可匹配位姿的一帧执行重处理，避免最新帧总在位姿之前到达导致饥饿；仍使用原始源时间，旧帧丢弃，不刷新成当前时间。原始驱动、LIO、录包频率不变，.8s门禁仍然有效。0保留历史即收即处理方式。网页停车原因和点云源年龄分别可查，验证同时检查新鲜度与是否因过期停车。

## 独立验证复现

在项目目录运行，单独使用 domain67 和专用 Gazebo partition：

```bash
source env.sh
export ROS_DOMAIN_ID=67
export IGN_PARTITION=fzsd2027_gimbal_repair GZ_PARTITION=fzsd2027_gimbal_repair
export NEUPAN_SPAWN_ROBOTS=red_standard_robot1
export GZ_WORLD_YAML="$PWD/verification/2026-12-09/field_simulation/world.yaml"
./run_sim.sh --field --world perception_test --headless --nav-only --no-bridge --wait
python3 runtime/verify_gimbal_simulation.py \
  --out verification/2026-12-09/field_simulation \
  --lidar-profile config/sim_mid360_field.yaml --probe-pair
python3 runtime/plot_gimbal_verification.py
./stop_sim.sh
```

每次重跑先停本项目仿真并重新启动世界，避免重复插入同名探针。验证内容包含底盘转而云台稳定、底盘固定而云台整圈转、前向/斜向移动、两段PGM导航、真实场景表面残差、独立物理车身SAT碰撞检查、倾斜IMU相对朝向和左右低障碍对照。场景含12cm台阶、18cm箱子、细柱、墙、低悬垂物；4cm台面与高顶独立分类，不把它们栅格化为PGM墙壁。

位姿来自仿真专用真值适配器，**并非原生 LIO 通过 Gazebo 点云定位**。本轮原生 Point-LIO 另用合成 CustomMsg/IMU 测时间异常与断流；两种结果不能互相替代。IMU只比较固定3D初始零点对齐后的相对转动，不声称测出了实车绝对yaw。

试验中途失败的报告保留为 `gazebo_report.attempt*.json`：首次生成模型失败已修复；窄参考曾卡在障碍边；.65m参考虽到达但慢；首轮盲区对照因自身外壳失败。这些失败不作为验收通过记录。最终结果以 `gazebo_report.json`、`status_samples.jsonl` 和实测轨迹图为准。


## 本轮最终结果

实际 Gazebo 验证通过。第一段目标(-1.6,2.2)耗时20.83s、实测路程10.64m；第二段(2.8,2.5)耗时12.37s、路程5.97m。保持 .6m/s 上限，与第7轮54.54s/26.23s相比，耗时约减少62%/53%；这包括调度、位姿匹配和参考修正，不能当作实车速度承诺。

两段合计451个活动状态样本中，因点云过期停车为0，已处理点云源年龄p95=.14s。物理 .6×.5m Gazebo 底盘外廓与全部 fixture 障碍的SAT重叠样本为0，最小分离轴间隔约 .534m（此数不是全场欧氏最小净空，也不用于替换规划半径）。左18cm探针启动回波10292，右探针0；整圈云台转动时世界点云表面残差p95约1.39cm。底盘转动而云台稳定时中心最大位移约 .91cm，倾斜IMU相对朝向误差也通过。

轨迹及盲区图为 `verification/2026-12-09/field_simulation/{gazebo_trajectory,blind_side}.png`。第8轮已大幅提速但仍有10个过期停车状态样本，因此最终判为失败；修复位姿跨流到达顺序后，第9轮才满足新鲜度标准。
