# 大场景 / 动态蓝车：调参记录与验收（2026-12-01 续改）

> **接手更新：第 1–8 节是上一轮的历史记录；本轮实现见第 9 节，双模式见第 10 节，当前实测汇总见第 11 节。**
> “冻结红车”“横向死区 1.0”“蓝车只能 kinematic”“LinearVelocity 是世界系”等历史结论已被本轮排查修正。

> 这份文档是给下一轮调参/接手的人看的：哪些已经验证、哪些只是临时绕法、哪些我目前解释不了或改不动。
> 第 1–8 节中“冻结红车”等原则属于当时的交接建议；当前配置和验收范围以第 9–11 节为准。

---

## 1. 当前状态（一句话）

- **红车**：大场地 + PGM 全局 A\* + 局部雷达避障这条链路已经能跑出**直线不摆、约 1.7–1.8 m/s、最小障碍距离约 2.2 m**的效果（红车单独跑，无蓝车）。
- **蓝车**：自定义 `auto_explorer.py` 和“蓝车 NeuPAN bridge + goal feeder”两套方案都仍会翻车/贴墙，**没有达到可用状态**。
- 已加入 `blue_patrol.py`（kinematic 平移）作为**稳定演示备选**，并已把 `--scene big_dynamic` 切到 `EXPLORE_MODE=patrol`，但**尚未运行验证**（上次测试被中断）。

---

## 2. 已完成的改动（红车主链路）

### 2.1 大场地与全局地图

- `big_arena_world.sdf`：40 × 30 m，primitive 外围墙 + 箱体/柱体/低 barrier；世界名保持 `default`。
- `gz_world.yaml`：`big_arena` 三车（红 `(-15,0)`、蓝 1 `(15,-5)`、蓝 2 `(15,5)`）。
- `map/big_arena.pgm/.yaml`：由 `big_arena_world.sdf` 的 static 盒/柱体栅格化生成（0.05 m，原点 `[-20,-15]`）。
- 红车 bridge 使用 `use_global_planner:=true, global_map:=map/big_arena.yaml`。

### 2.2 红车能走直的关键修复（按重要性）

1. **段末误用 final approach**：`guide_window` 每 7 m 回一次参考，`info['arrive']` 的“段结束”分支以前会调用 `_final_approach(max_speed=min_ref_speed)`；该函数固定限速 0.55 m/s，于是每 7 m 刹一次、重对准一次，看起来就是“一摆一摆/很慢”。现在只有距离终点 < 1.5 m 才调用 `_final_approach`，段末直接重建参考、下一周期全速跟随。
2. **`startup_goal` 位置错误**：`_control_loop` 里 `startup_goal` 的判断原本在 `initial_path is None` 的 early return 之后；`use_startup_waypoints=false` 时永远等不到目标。已移到 early return 之前。
3. **横向死区**：红车在直线段上实际 `y≈0`，但 NeuPAN 仍会输出 `vy=±0.5–1.5`，麦轮把横向指令变成轮组对抗力，车体看起来在摇。新增 `lateral_deadband`（红车 1.0 m/s；蓝车可 0），`|vy| < deadband` 时置 0。
4. **PID 回退为 P-only**：`MecanumDrive2` 现在是 `xPid=100, yPid=200, wPid=50`（无 D）。之前的 D 项/高 y 增益会放大横向指令，车容易抖/翻。
5. **`follow_yaw=false`**：蓝车没有命令时默认 `follow_yaw=true` 会自旋并翻车；`spawn_robots` 里强制关闭。
6. **低矮障碍感知**：Mid360 仿真模型垂直 FOV 暂时从 `-0.122..0.907` 放宽到 `-0.45..0.907`，否则 0.3 m 高的 barrier 在近距离落入盲区（见 §5.3 的真实车警告）。
7. 其它：`collision_stop: false`（去掉硬停）、命令平滑（τ=0.10 s，2.0 m/s²）、网页点云清空/密度、手绘路线、网页蓝车标记、RViz 风格配色。

### 2.3 红车当前参数 checkpoint

`planner.yaml`
```yaml
ref_speed: 2.0
collision_threshold: 0.03
collision_stop: false
adjust:
  q_s: 2.0
  p_u: 1.0
  eta: 12.0
  d_max: 0.4
  d_min: 0.04
```

`bridge_params.yaml`（关键项）
```yaml
max_linear_speed: 2.0
guide_window: 7.0
align_yaw: false
lateral_deadband: 1.0      # 代码默认值；YAML 未显式写
cmd_filter_tau: 0.10
max_linear_accel: 2.0
max_angular_accel: 8.0
use_global_planner: true   # 由 run_sim --gmap / --scene big_dynamic 注入
```

`MecanumDrive2.cc`
```cpp
xPid.Init(100, 0, 0, 0, 0, 100, -100, 0);
yPid.Init(200, 0, 0, 0, 0, 200, -200, 0);
wPid.Init(50,  0, 0, 0, 0,  80,  -80, 0);
```

### 2.4 实测（红车单独，`big_arena`，goal `(10,0)`）

```text
pose y ≈ 0.00, yaw ≈ 0.00
v = (1.70, 0.00) / (1.86, 0.00) / (1.69, 0.00) m/s
min_dist ≈ 2.2–2.4 m
```

命令：
```bash
cd ~/fzsd2026/src/NeuPAN/example/fzsd2026
./run_sim.sh --world big_arena --goal 10 0 0 --gmap map/big_arena.yaml --web --gui --nav-only
```

---

## 3. 推荐修改方案（按阶段，先不要并行改）

### Phase 0：冻结红车

- 把 §2.3 视为 checkpoint；后续调蓝车 **不要** 再改 `planner.yaml`/`bridge_params.yaml`/`MecanumDrive2` 的红车参数。
- 跑一次红车单独验收，保存日志/轨迹，作为对照。

### Phase 1：蓝车方案二选一（建议先 A）

**A. Kinematic patrol（演示优先，推荐先验证）**
- 脚本：`blue_patrol.py`（已写，未验证）。
- 用 `ign service /world/default/set_pose` 把两台蓝车模型沿两条清晰纵向通道平移：
  - blue1：x = -18.3，y 在 -8..8 往返；
  - blue2：x = 8.5，y 在 -10..10 往返。
- 蓝车不再由控制器驱动，不会翻车/撞墙；雷达/里程计仍发布，红车能看到真实移动障碍。
- 缺点：**不是自主探索**，只是确定性的动态障碍测试。
- 落地：`--scene big_dynamic` 已设 `EXPLORE_MODE=patrol`；需要先跑通并记录红车在蓝车横穿时的 `min_dist`/横向指令。

**B. 继续修蓝车 NeuPAN 控制器（研究优先）**
- 现状：`--explore-mode bridge` 会启动蓝车 bridge + `blue_goal_feeder.py`；蓝 1 会翻、蓝 2 贴北墙。
- 建议隔离变量：
  1. 只开一台蓝车、关红车（`--no-bridge`），空场地/单个障碍跑 60 s，看 `points`、`min_dist`、`v`、模型 roll；
  2. 固定 `max_linear=0.8`、`lateral_deadband=0.0`、`inflation=0.6`，先确认不翻；
  3. 再看 beacon/feeder 的 goal 是否与 odom 对应；最后加回红车。
- 需要先解释 §5 里的蓝车问题，否则继续加参数只是碰运气。

### Phase 2：红车 + 动态障碍验收

- 让蓝车（kinematic 或修好的 bridge）穿过红车走廊 `y≈0`，记录：
  - 红车 `min_dist`、横向指令 `vy`、实际轨迹；
  - 是否因 `lateral_deadband=1.0` 把必要的横向避障也清零；
  - 若红车不躲，考虑“动态障碍近距时临时降低 deadband/停车”而不是全局放开。

### Phase 3：整图与手动路线

- 红车从 (-15,0) 到 (10,0) 全程；再测 (15,0)/(-15,±) 等长路线；
- 网页“绘制路线”发送 3–5 点手绘路径，确认 `_manual_path` 暂停自动重规划；
- 记录路线可视化（A\* 层）、min_dist、速度曲线。

### Phase 4：清理/提交

- 把实验代码/参数分 directory（`auto_explorer.py`、`blue_patrol.py`、`explorer_params.yaml`）和正式路径分开；README/CHANGES 更新。
- 提交工作量较大，当前工作区有大量未提交修改；push 需要 `GITHUB_TOKEN`（当前没有）。

---

## 4. 当前不理解、需要实测确认的点

1. **红车“指令横向很大、实际 y 不变”**  
   红车实际 `y≈0`，但 NeuPAN 输出 `vy=±0.5–1.5`；是 MPC/DUNE 在推、还是底盘 yPid 在对抗、还是麦轮摩擦导致？死区只是把指令掐掉，**根因没有定位**。需要记录 `action`、`body`、实际 `twist` 三组曲线。
2. **全局路径起点偶尔对不上**  
   网页 `astar` 曾出现起点 `x=-1.1`，而车在 `x=-5.4`；全局路径/裁剪/发布是否用了旧位姿？`_path_deviation` 超过 2 m 时目前不会主动重建参考，只有 blocked/recover 才重建。需要加日志确认。
3. **蓝车 bridge 间歇 `points=0`**  
   蓝车 bridge 日志出现 `points=0`、随后 `min_dist` 很小；是雷达掉线、地面/自车过滤一次性滤空、还是局部栅格未更新？红车同一套代码没有这个问题。
4. **蓝车 goal/odom/半场对应关系**  
   蓝 1/蓝 2 模型与 feeder 目标看起来会跑到对方半场，且蓝 1 会翻。需要打印每个 bridge 的 `robot_ns`、订阅的 odom、收到的 goal、发布 cmd 的 ns，确认没有 topic 串线。
5. **蓝车翻车的物理机制**  
   P-only PID 后红车稳定，但蓝车仍翻；是横向力、碰撞、还是两台蓝车/红车互相挤？需要单蓝车、无红车、空场地复现。
6. **低矮障碍的仿真/实车差异**  
   仿真把垂直 FOV 放宽到 -0.45 rad 才看见 0.3 m barrier；真实 Mid360 是 -0.122 rad，近距离低障碍仍会盲。实车必须靠倾斜安装/额外传感器，不能把这个仿真改动当解决方案。
7. **PID/命令平滑的实车适用性**  
   当前 P-only 和 2.0 m/s²/τ=0.1 的平滑是按仿真调的；实车质量、麦轮、底盘控制器不同，需要重新标定。

---

## 5. 目前“改不太来”/暂不解决的内容

1. **蓝车自主探索的稳定性**：`auto_explorer.py`（frontier + LocalGrid + pure pursuit）和“蓝车 NeuPAN bridge + feeder”都还没稳定到能作为验收场景；kinematic patrol 只是演示绕法。
2. **红车“直线不摆”与“局部横向避障”同时满足**：`lateral_deadband=1.0` 让直线完美，但会掐掉大部分横向避障；目前没有可靠的“只在有近距动态障碍时放开 lateral”的策略。
3. **NeuPAN 自身横向抖动的根因**：q_s 1→3→2、eta 15→12、PID 500→200、加 D/去 D 都试过；没有找到既快又完全不摆的参数组合，最终靠死区。
4. **全局路径起点的 stale 问题**：目前只是观察到，未定位。
5. **低矮障碍的实车感知**：仿真 FOV 放宽是临时手段；真实车需要硬件/安装调整。
6. **推送**：没有 `GITHUB_TOKEN`，本地改动未提交。

---

## 6. 文件清单（本轮涉及）

```text
src/NeuPAN/neupan/neupan.py                         collision_stop 开关
src/NeuPAN/example/fzsd2026/
  planner.yaml                                      ref_speed/q_s/eta/collision_stop
  bridge_params.yaml                                max_linear/guide_window/align/deadband/filter/global map
  neupan_ros2_bridge.py                             startup_goal 顺序、段末 final_approach、lateral deadband、
                                                    manual path、blue markers、cloud、car-like 参数
  run_sim.sh                                        --scene big_dynamic、GLOBAL_MAP、blue bridge/feeder/patrol
  stop_sim.sh                                       清理 blue_patrol/feeder
  web/web_server.py                                 手绘 /api/path、蓝车 odom/goal、cloud 清空
  web/static/index.html                             绘制路线 UI、蓝车图层、RViz/Gazebo 风格
  auto_explorer.py                                  实验性 frontier 探索（不稳定）
  blue_goal_feeder.py                               蓝车 patrol goal feeder（bridge 用）
  blue_patrol.py                                    kinematic 蓝车巡逻（新，未验证）
  explorer_params.yaml                              实验性 explorer 参数
src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/
  resource/worlds/big_arena_world.sdf               40x30 场地
  config/gz_world.yaml                              big_arena 三车
  launch/spawn_robots.launch.py                     GZ_WORLD_NAME、follow_yaw=false、去掉 performer 调用
src/fzsd2026_robot_description/resource/models/mid360/model.sdf.xmacro
                                                   仿真垂直 FOV -0.45..0.907
src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_plugins/plugins/mecanum_drive2/MecanumDrive2.cc
                                                   P-only PID
src/NeuPAN/example/fzsd2026/map/big_arena.pgm/.yaml
                                                   由 SDF 生成的全局地图
```

---

## 7. 复现/验收命令

```bash
cd ~/fzsd2026/src/NeuPAN/example/fzsd2026

# 红车单独（推荐先跑这个作为 checkpoint）
./run_sim.sh --world big_arena --goal 10 0 0 --gmap map/big_arena.yaml --web --gui --nav-only

# 动态场景（当前设成 kinematic patrol，尚未验证）
./run_sim.sh --scene big_dynamic

# 蓝车 bridge/feeder 实验模式（不稳定）
./run_sim.sh --scene big_dynamic --explore-mode bridge

# 关闭
./stop_sim.sh
```

日志：`/tmp/neupan_run/{neupan_bridge,blue_bridge_*,feeder_*,blue_patrol}.log`

---

## 8. 建议的决策点

1. **演示优先**：先让 red + kinematic blue 跑通，确保“不翻车、不撞墙、红车看到移动障碍”；蓝车自主探索留作后续研究。
2. **研究优先**：先只开一台蓝车、关红车，按 §4 的 5 个问题逐项定位，稳定后再加第二台和红车。
3. **红车优先**：如果不急着要蓝车，先把 red-only 整图路线/手动路线验收、提交，蓝车单独开分支。

---

## 9. 本轮继续修改：PGM 约束与 NeuPAN 实时避障

### 已定位并修复的根因

1. **全向控制的非线性参数化**：原模型用速度/方向角，零速线性化时横向导数退化，正向、横向、反向起步明显不一致。新增可选 `robot.omni_control: cartesian`，使用精确的世界系 vx/vy 动力学、二维速度参考和速度模长约束。DUNE/NRMP 碰撞优化保留，旧配置默认 polar。
2. **底盘反馈被重复旋转**：Gazebo `components::LinearVelocity` 已是车体系；再次逆旋转会在 yaw≈π 时造成正反馈。`MecanumDrive2` 改为直接比较车体系反馈/目标。蓝车空闲漂移、翻倒的根因已修复；不再需要靠位姿平移来掩盖。
3. **执行指令被云台角再次旋转**：`ChassisCmd.VELOCITY` 约定车体系速度，`ChassisController` 却按云台关节角再转。出问题时云台角约 0.17 rad，导致执行方向偏约 10°。VELOCITY 分支现按契约直接传递，FOLLOW_GIMBAL 分支未改。
4. **里程计丢失真实倾斜姿态**：`MecanumDrive2::UpdateOdometry` 原来只发布 x/y 和纯 yaw 四元数，车体倾斜后观测端仍可能显示直立。现在发布真实 z 和完整 `chassisPose.Rot()`；导航仍取平面 x/y/yaw，验收另外读取 roll/pitch 检查倾覆。
5. **近墙收尾时参考窗口未覆盖最终目标**：旧刷新条件额外要求车离目标超过 3.5 m；当窗口终点仍在真实目标之前、车已进入这个距离内时，参考可能耗尽，继而停滞或反复脱困。现在以“剩余参考长度小于 3 m，且参考终点离最终目标超过 0.10 m”判断是否提前刷新，持续把参考补到真实目标。最终停车单独按实际目标距离判定。
6. **蓝车桥接节点重名与参数匹配**：两个蓝车桥接原本沿用同一个节点名，参数服务容易混淆；重命名后，原来仅匹配 `neupan_bridge` 的 YAML 又无法匹配蓝车。`run_sim.sh` 现给蓝车设置唯一节点名 `neupan_bridge_blue_standard_robot1` / `neupan_bridge_blue_standard_robot2`，共享参数文件改为 `/**: ros__parameters:`，再用各实例的命令行参数覆盖机器人名、速度和传感器话题。蓝车的目标、外部参考路径和规划状态也分别使用各自命名空间。

### 雷达自遮挡：同车位、同挡板的 A/B 证据

未入图挡板验收曾真实碰撞：机器人接近挡板时 DUNE 仍报告较大的距离，直到接触前才出现近障碍。独立订阅原始 `/red_standard_robot1/livox/lidar` 后发现，正前方约 ±45° 连地面回波也没有。原始 PointCloud2 的布局正常，桥接解码与 `sensor_msgs_py` 官方解码逐元素一致，排除了桥接过滤/解码漏掉挡板的推断。

原雷达安装位置相对 chassis 为 `(0,0,0.3)`，射线原点另有 `0.03 m` 偏移，处于云台几何附近。将安装位置提高到 `(0,0,0.4)`，射线原点相应从 chassis 的 `z=0.33` 提至 `z=0.43`。红车始终静止于 `(-3,0,yaw=0)`，挡板位置和尺寸保持一致，复采结果如下：

| 原始/过滤观测 | 安装 z=0.3 | 安装 z=0.4 |
| --- | ---: | ---: |
| 原始有限点数 | 2725 | 5283 |
| 正前方 ±45° 原始有效点 | 0 | 1275 |
| 挡板世界区域原始点 | 0 | 156 |
| 挡板世界区域过滤后点 | 0 | 79 |

挡板西侧回波恢复在世界 `x≈-0.198 m`，与实际表面一致。原始快照、布局、统计和对比图保存在 `validation/2026-12-01/sensor_mount_fixed/`；表中点数来自安装 A/B 诊断快照。

当时另将 `ground_clearance` 调至 `0.10 m`，过滤地面回波带，并用 `lidar_height: 0.0` 自动估计提高后的安装高度。后续审计确认极值标定偏高，当前 Gazebo 配置改为明确的 `0.506 m`，见第 12 节；原 6–7 cm 回波带不能全归因于 GPU 误差。安装修改位于工作区外文件 `/home/baymaxwish/fzsd2026/src/fzsd2026_robot_description/resource/xmacro/fzsd2026_sentry_robot.sdf.xmacro`，复现时也需保留。

修复后的未入图挡板局部双向复测已通过，独立几何最小净空分别为 **0.652 m / 0.625 m**，数据见 `validation/2026-12-01/sensor_mount_fixed/avoidance.json`。这是该挡板场景的局部复测；后续完整动态和建图批次见第 11 节。

### 全局与局部的分工

- PGM A* 使用净空代价、禁止对角穿角；拉直、圆角、重采样后逐段检查碰撞。仅已知自由像素可通行，未知灰度保持阻塞；非法、障碍内、未知区域目标拒绝，不再偷偷吸附到别处或回退直穿障碍。
- 全局路线按目标缓存，只将前方 7 m 交给 NeuPAN；剩余参考小于 3 m 时提前刷新，滚动窗口保留优化热启动，避免段末反复刹停；改变绕行侧时重置旧预测。
- PGM 的附近障碍边界也作为点输入 NeuPAN，弥补激光只打到高处、抽稀漏掉近角/低障碍的问题。DUNE 采用预测车体附近的点，而非固定步长抽稀。
- 小障碍/偏置障碍由 NeuPAN 直接处理。持续正中挡路、未写入 PGM 的障碍会触发短段局部选边参考，并接回原全局路线；碰撞优化和实际绕行轨迹仍由 NeuPAN 完成。
- 低点距离 PGM 占据区超过 0.20 m 时，按 0.12 m XY 体素去重后附加八方向边缘点，独立参数 `unknown_obstacle_padding=0.45 m` 提供感知/运动余量。原始三维点保留，已知墙体不扩大，控制不使用蓝车真值位姿。膨胀点同时用于堵塞触发和局部选边规划；缓存路线接回也检查同一临时融合距离场，不能只检查 PGM 后跨过新障碍。
- 取消 1.0 m/s 横向死区。保留一阶滤波和加速度限制，滤波 dt 改用仿真时钟。到点依据实际目标距离停车；激光过期时停止。
- 同目标送达重试不重复启动长地图搜索；新目标先停车并确认收到，再计算路径。

### PGM 对最终速度的约束

- `global_planner.py::constrain_velocity` 在指令滤波后检查即将下发的世界系速度，结合实测速度、反应时间和可用减速度，计算向已知障碍靠近的速度上限。检查覆盖附近占据像素的有限边界面、墙角的各个方向，以及地图边界。
- 约束只削减危险的靠近分量，保留沿墙切向运动和远离障碍的速度，因此 NeuPAN 仍能平滑侧移、绕过障碍端点并驶离墙角。有限边界面的扫掠检查也允许车驶过障碍物的末端。
- 返回的安全指令会写回滤波器状态，下一周期从实际下发值继续平滑。此约束使用车体外接圆和独立 `map_guard_margin=0.30 m` 额外余量；PGM 提供静态障碍约束，未入图障碍继续由实时点云、局部选边参考与 NeuPAN 处理。

### 当前配置

```yaml
# planner.yaml
ref_speed: 2.0
robot:
  omni_control: cartesian
  max_speed: [2.2, 2.2]
pan:
  dune_max_num: 180
  nrmp_max_num: 20
  point_selection: nearest
adjust:
  q_s: 2.0
  p_u: 1.0
  eta: 12.0
  d_max: 0.65
  d_min: 0.15

# bridge_params.yaml
control_rate: 20.0
torch_threads: 1
lidar_height: 0.506  # Gazebo sentry nominal; height audit in section 12
ground_clearance: 0.10
inflation_radius: 0.75
map_guard_margin: 0.30
unknown_obstacle_padding: 0.45
max_linear_speed: 2.0
lateral_deadband: 0.0
cmd_filter_tau: 0.10
max_linear_accel: 2.0
```

两轮优化的早期离线耗时约 45–48 ms，默认请求控制频率设为 20 Hz。最终同时运行 Gazebo GUI、RViz 与三个 NeuPAN 控制器的动态批次，求解 p95 为 62.9–73.4 ms；不能把离线耗时或请求频率当作该负载下实际稳定频率。Torch 单线程主要减少线程争用和尾延迟。

### 验收方法与迭代记录

- 新增 `test_sim_arena.py`，按仿真时间统计到点、停车、路程、巡航速度、指令反转、求解时间；使用真实 SDF 几何和旋转车体轮廓独立计算净空，不把 DUNE 的距离当碰撞真值。
- 记录实际 roll/pitch 并检查侧倾；Gazebo 里程计改为发布完整姿态，避免翻车后仍报告纯 yaw。
- 新增 `test_omni_cartesian.py` 和 `test_global_guidance.py`，覆盖四向控制、默认 polar 兼容、负档方向、带实际避障的闭环、全图与近墙 PGM 路径、临时障碍融合。
- 第一轮六段约 134.7 m 全到达，无碰撞/指令反转，但最小净空仅 0.196 m，未作为最终验收。
- 第二轮在 `(-15,-10)→(15,10)` 的 box_02 附近被独立几何检查判定擦碰。没有把“到点”或“DUNE 仍报正距离”作为通过。由此补查并修复执行端重复旋转、加入 PGM 边界点和更可靠的采样。
- 较早的离线记录：`smoke_test_irsim.py` 76 步到点，最近障碍 0.599 m；当时 38 项离线回归通过。
- `unit_tests.log` 存档的四组离线回归共 **84 项通过**：全向控制 9 项、PGM 全局约束 43 项、自主前沿选择 19 项、保守建图融合 13 项。离线通过与完整动态/建图实测分别记录，自主建图流程结果已补于第 11 节，阶段动态结果及后续窄隙回归已补于第 11 节，最终实现的静态与统一回归结果见第 11 节，最终动态与保存地图导航也已通过。

### 修改文件与构建

NeuPAN 仓库内的主要修改是 `neupan/robot/robot.py`、`neupan/blocks/initial_path.py`、`neupan/blocks/pan.py`、`neupan/neupan.py`，以及本示例的 `global_planner.py`、`neupan_ros2_bridge.py`、`planner.yaml`、`bridge_params.yaml` 和 `run_sim.sh`；验收入口为 `check_arena.sh`、`test_sim_arena.py`、`test_omni_cartesian.py`、`test_global_guidance.py` 和 `plot_navigation_run.py`。

还有四处位于本示例及 NeuPAN 仓库之外的工作区修改，需要一并保留；其中两处 C++ 需要重新构建：

- `/home/baymaxwish/fzsd2026/src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_plugins/plugins/mecanum_drive2/MecanumDrive2.cc`：修正车体系速度反馈，发布完整真实姿态和 z。
- `/home/baymaxwish/fzsd2026/src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_base/src/chassis_controller.cpp`：`VELOCITY` / `cmd_vel` 直接传递车体系线速度，取消额外云台角旋转。
- `/home/baymaxwish/fzsd2026/src/fzsd2026_robot_description/resource/xmacro/fzsd2026_sentry_robot.sdf.xmacro`：Livox 安装提高 0.10 m，避开云台自遮挡。
- `/home/baymaxwish/fzsd2026/src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/launch/spawn_robots.launch.py`：支持 `NEUPAN_SPAWN_ROBOTS` 可选过滤，建图模式只生成红车。

在工作区根目录执行构建：

```bash
cd /home/baymaxwish/fzsd2026
source /opt/ros/humble/setup.bash
colcon build --packages-select rmoss_gz_plugins rmoss_gz_base --symlink-install
source install/setup.bash
```

构建后重新启动仿真和底盘节点，运行中的旧进程才会加载新库。机器人描述和 launch 在本工作区通过 symlink 指向源码，仍需确认 install 解析到修改后的资源。单独更新 NeuPAN 示例目录不会包含以上执行端、安装和生成配置修复。

### 复现

```bash
cd ~/fzsd2026
source /opt/ros/humble/setup.bash
colcon build --packages-select rmoss_gz_plugins rmoss_gz_base --symlink-install
source install/setup.bash
cd src/NeuPAN/example/fzsd2026

# 静态全图：PGM 全局约束，等待网页目标
./run_sim.sh --world big_arena --gmap map/big_arena.yaml --wait --web --nav-only
python3 test_sim_arena.py --route coverage --output /tmp/neupan_coverage
python3 test_sim_arena.py --route perimeter --output /tmp/neupan_perimeter
python3 plot_navigation_run.py /tmp/neupan_coverage.csv /tmp/neupan_perimeter.csv

# 完整批次：全图、近墙、未入图障碍、双蓝车物理动态场景
./check_arena.sh validation/2026-12-01

# 双蓝车使用物理底盘 + NeuPAN，非 kinematic 平移
./run_sim.sh --scene big_dynamic --wait
# 性能验收可加 --headless，仍保留网页

python3 -m pytest -q test_omni_cartesian.py test_global_guidance.py
python3 smoke_test_irsim.py
```

实车的雷达视场、安装高度与执行器仍须另做标定；本轮结论针对当前 Gazebo 场地及所记录的路线，不把有限场景验收等同于任意场景保证。

---

## 10. 建图/导航分离

### 两个入口与数据流

- **建图 `/mapping`**：启动 `./run_mapping.sh`，网页地址为 `http://127.0.0.1:8088/mapping`；加 `--auto` 会立即开始自主探索。此模式只生成红车，避免把停着的蓝车固化进静态地图；不读取既有 PGM，且拒绝与 `--gmap` 混用。
- **导航 `/nav`**：启动 `./run_nav.sh --map map/generated/big_arena_mapping_latest.yaml`，网页地址为 `http://127.0.0.1:8088/nav`。此时明确加载所指定 YAML/PGM，已知地图负责全局引导与静态约束，实时点云和 NeuPAN 负责实际避障。

建图数据流为“实时滤波点云＋里程计 → `GridMapper` 在线占据栅格 → `autonomous_mapper.py` 选择前沿与参考路径 → NeuPAN 驾驶 → 新观测更新地图”。`autonomous_mapper.py` 使用在线 OccupancyGrid 和里程计，只发布参考路径、取消与保存请求，底盘指令仍由 NeuPAN 桥接节点生成。

外部路径每次更新都清除旧的停滞/卡住计时器与历史，避免新路径继承旧失败。外部路径的更新权交给前沿选择器或操作者：桥接不再自行插入侧向脱困路线；探索器根据已观测自由空间重新规划。取消同时清除旧 escape，保证暂停后不会继续旧脱困。

### 保守的在线射线融合

`web/map_builder.py::GridMapper.update` 按 720 个方位 bin 选取最近的投影障碍，限制同方向的自由空间清除范围。远处高回波可以保留其实际占据端点，但不能清除近处低障碍后方的地面。射线步长随分辨率和距离自适应，最长不超过半格；每帧自由格和占据端点分别去重，端点优先，避免重复 vertical ring 改变单帧权重。此过程只使用实时观测，不读取 PGM 或 SDF 先验。

`test_map_builder.py` 覆盖长射线自由格连续、近低障碍遮挡远高回波、重复点权重不变、同帧端点优先、地图边界裁剪，以及原有 PGM 保存/OccupancyGrid 行方向。

### 暂停、手动、继续与保存

1. 未加 `--auto` 时先在建图页面点击开始；自主节点随后持续选取可达前沿。
2. 点击暂停会取消当前自主任务并停车，地图保留并继续接收观测。
3. 手动发目标或绘制路线会暂停自主目标下发，由 NeuPAN 执行手动任务；点击开始/继续后，再依据当前地图选择前沿。
4. 点击停止结束自主探索并请求保存地图；确认文件已保存后再关闭仿真。建图模式也定期保存到 `map/generated/big_arena_mapping_latest.pgm/.yaml`。
5. 用 `run_nav.sh --map` 显式指定生成的 YAML，切到导航流程。

```bash
cd /home/baymaxwish/fzsd2026/src/NeuPAN/example/fzsd2026

# 建图：默认等待网页开始，或 --auto 直接开始探索
./run_mapping.sh --rviz
# ./run_mapping.sh --auto --rviz

# 在网页停止并确认保存后，加载刚生成的地图导航
./run_nav.sh --map map/generated/big_arena_mapping_latest.yaml --rviz

# 五组离线回归；先加载消息类型，此命令不启动仿真
source /opt/ros/humble/setup.bash
source /home/baymaxwish/fzsd2026/install/setup.bash
python3 -m pytest -q test_omni_cartesian.py test_global_guidance.py \
    test_autonomous_mapper.py test_map_builder.py test_bridge_handoff.py
```

早期四组离线回归为 **9＋43＋19＋13＝84 项通过**，保留在 `unit_tests.log`；加入窄隙与交接回归后的五组 **117 项通过**另存 `unit_tests_final.log`。自主建图流程已实际通过，见第 11 节；窄隙修复前的阶段动态批次已通过；最终实现的静态、动态及生成地图导航共 29 段与 117 项统一回归均已通过。


### RViz 地图与时间

`run_sim.sh --rviz` 为 RViz 传入 `use_sim_time:=true`，固定坐标系为 `map`。导航配置 `neupan.rviz` 默认显示 PGM `/neupan_global_map`；建图配置 `mapping.rviz` 默认显示在线 `/neupan_map`。两个地图发布者都使用 Reliable + Transient Local、深度 1，避免晚启动 RViz 收不到初始地图。参考、优化轨迹、滤波点云及车体模型沿用原可视化话题。实际订阅/TF/日志验证见 `validation/2026-12-01/rviz_mapping.*` 与 `rviz_navigation.*`，地图、点云、轨迹与 TF 数据链路实测正常；原生视觉验证边界见第 11 节。

---

## 11. 2026-12-01 实测证据汇总

本节记录前一版 VELOCITY 导航的真实通过结果；不能替代下文第 12 节跟头模式、严格保存图语义和完整自主探索的新验收。后续审计发现旧保存图的 free_thresh=0.25 会把 205 灰色未知像素当自由，旧三段保存图导航不能证明未知区域被阻塞。

### 窄隙回归、根因与当前整图复测

增加未知障碍余量后，必须重新验证停放车辆旁的静态窄隙，而不能只沿用动态通过结论：

| 迭代 | 实测结果 | 证据目录 |
| --- | --- | --- |
| 未知障碍 padding 0.45 m，静态 guard 额外余量 0.08 m | coverage 第二段净空降到 0.247 m，停车后约 0.236 m；未接触，但低于 0.25 m 验收线 | `static_padding_regression/` |
| guard 额外余量提高到 0.30 m，选边仍用原始点 | 净空保持 0.348 m，但第二段 100 仿真秒未到达 | `static_guard30_raw_detour/` |
| 仅局部规划使用膨胀点，触发和接回未统一 | 最小净空 0.378 m，仍卡住 100 仿真秒 | `static_partial_envelope/` |
| 触发、规划和接回统一使用膨胀后的融合场，换侧重置旧预测 | 当前 `coverage.json/.csv` 为 12/12 段到达并停车 | 当前主目录 |

漏检原因有直接离线复现：旧参考离原始点约 0.739 m，会被原始距离阈值判为未堵；但离膨胀点约 0.292 m，已进入融合禁区。缓存曲线上跨四点的接回弦线也能通过 PGM 检查，却切进融合障碍。现在 `GlobalPlanner.fused_distance()` 生成临时融合距离场，触发、局部选边及每条接回线使用同一障碍包络；没有安全接回点时不再默认用最近索引拼接。局部目标优先前方 5 m，必要时尝试 8 m；只有普通滚动窗口延续 Cartesian 热启动，换侧重建不保留旧预测。

当前实现的静态复测结果如下，原始文件为本目录的 `coverage.*`、`walls.*`、`unmapped.*`：

| 批次 | 到点并停车 | 路程 | 仿真时间 | 最小静态净空 | 各段巡航速度中位数范围 | guard 介入次数 |
| --- | --- | --- | --- | --- | --- | --- |
| coverage，12 段跨场穿越 | 12/12 | 316.28 m | 210.68 s | 0.563 m | 1.63–1.94 m/s | 4 |
| walls，6 段近墙路线 | 6/6 | 205.41 m | 139.20 s | 0.552 m | 1.43–1.88 m/s | 6 |
| 临时未入图挡板，双向穿越 | 2/2 | 63.84 m | 42.56 s | 1.005 m | 1.73–1.80 m/s | 0 |

共 **20/20 段、585.53 m / 392.44 仿真秒**，零几何碰撞、零指令反转、零侧翻。整图的最小停放车辆净空为 **1.020 m**；此前卡住的第二段改为 **10.12 s** 到达，最小静态/车间净空 **1.030 m / 1.034 m**。未入图挡板两段分别为 31.88 m / 21.79 s、31.96 m / 20.77 s，独立几何最小净空 1.005 m / 1.025 m。最终动态结果见后文；统一回归结果如下。

新增回归已覆盖膨胀触发、融合接回与热启动交接；PGM 制动回归使用 8 组方向/墙角场景，分别验证旧 0.08 m 和当前 0.30 m 余量，共 16 次连续扫掠。在当前 0.30 m 余量下，完整旋转矩形扫掠轮廓到占据像素面积的最差独立净空为 **0.388443 m**，没有通过扣除栅格误差放宽 0.25 m 标准。最终统一执行五组回归 **117 项全部通过，用时 30.27 s**：全向控制 9、PGM 约束 63、桥接交接 13、自主前沿 19、建图融合 13。日志为 `unit_tests_final.log`。当前实现的 `smoke_test_irsim.py` 也在第 **76 步**到点，最近障碍 **0.599 m**、`stopped_steps=0`，见 `irsim_final.log`。

几何审计 `physics_audit.py/.json/.txt` 独立展开 25 个真实机器人碰撞体，投影均包含在 0.6×0.5 m 验收盒内。临界点对 `box_12` 的验收净空 0.2470 m，真实碰撞体净空 0.2705 m；PGM 边界与 SDF 的 Hausdorff 距离约 0.0292 m，没有明显平移/旋转配准错误。因此这次修复针对引导一致性与静态舒适余量，而非缩小观察车体或移动地图。

### 前一配置静态整图、近墙与未入图障碍

此表为 `.45 m` 动态余量加入前的通过批次，数据已移至 `validation/2026-12-01/static_before_padding/`，含 coverage、walls、unmapped 的 JSON 与同名前缀 CSV。此表作为历史对照保留，不代表加入 0.45 m 膨胀后的当前实现；当前整图复测与失败迭代见上一节。

| 批次 | 到点并停车 | 路程 | 仿真时间 | 最小静态净空 | 各段巡航速度中位数范围 | 指令反转 |
| --- | --- | --- | --- | --- | --- | --- |
| coverage，12 段跨场穿越 | 12/12 | 314.33 m | 206.54 s | 0.502 m | 1.43–1.94 m/s | 0 |
| walls，6 段近墙路线 | 6/6 | 205.93 m | 142.51 s | 0.504 m | 1.40–1.84 m/s | 0 |
| 临时未入图挡板，双向穿越 | 2/2 | 63.09 m | 39.36 s | 0.625 m | 1.79–1.93 m/s | 0 |

共 **20 段、583.35 m、388.41 仿真秒**。净空使用 0.6×0.5 m 旋转车体轮廓与 SDF 障碍/墙的几何距离，临时挡板由验收器独立加入几何。三组均无几何碰撞；CSV 中 roll/pitch 未超过侧倾阈值。巡航速度为各段速度大于 0.3 m/s 样本的中位数，包含起步、绕行和停车的全程平均速度会低于该值。

coverage 中停放蓝车的最小车体净空为 0.392 m。静态 PGM 制动约束累计介入 3 次，walls 和挡板批次为 0；这说明静态约束能在必要时限制靠近速度，实际大部分行驶仍由 NeuPAN 输出完成。

未入图挡板的两段分别用 **19.32 s / 20.04 s** 完成 **31.47 m / 31.62 m**，最小独立几何净空 **0.625 m / 0.670 m**。PGM 本身不含该挡板，控制只能靠实时点云与 NeuPAN/短段参考绕行；此结果是在修复雷达自遮挡和地面过滤后取得。

### 最终双物理蓝车动态验收

当前批次使用 0.45 m 未入图障碍余量、0.30 m 静态 guard 额外余量，以及共享膨胀触发、融合路线接回与换侧重置预测。原始数据为 `dynamic.json`、`dynamic.csv`、`dynamic.peers.csv`；六段均到达并停车。

| 目标 | 路程 | 仿真时间 | 最小静态净空 | 最小车间净空 | 巡航速度 | 求解 p95 |
| --- | --- | --- | --- | --- | --- | --- |
| (15,0) | 31.71 m | 21.14 s | 1.303 m | 0.722 m | 1.76 m/s | 73.4 ms |
| (-15,0) | 29.82 m | 17.24 s | 2.060 m | 2.997 m | 1.94 m/s | 70.3 ms |
| (15,10) | 31.82 m | 20.46 s | 0.670 m | 2.731 m | 1.85 m/s | 68.3 ms |
| (-15,-10) | 40.80 m | 30.66 s | 0.569 m | 0.749 m | 1.75 m/s | 65.8 ms |
| (15,-10) | 30.95 m | 20.97 s | 0.519 m | 0.634 m | 1.91 m/s | 62.9 ms |
| (-15,10) | 40.33 m | 28.64 s | 0.579 m | 1.755 m | 1.79 m/s | 67.9 ms |

最终实现的双物理蓝车六段 **6/6 到达并停车**：红车 **205.43 m / 139.11 仿真秒**，最小车间几何净空 **0.634 m**、静态净空 **0.519 m**，各段巡航 **1.75–1.94 m/s**，零指令反转、零侧翻。两台蓝车由各自 NeuPAN 和真实物理底盘驾驶，分别行驶 **109.590 m / 108.190 m**，各自最小静态净空 **0.567 m / 0.586 m**，蓝车间净空 **6.303 m**。本批次同时运行 Gazebo GUI、RViz 与三个 NeuPAN 控制器，求解 p95 **62.9–73.4 ms**，不能将请求频率 20 Hz 当成该负载下的实际稳定频率。证据为 `dynamic.json/.csv/.peers.csv`。

静态与动态合计 **26/26 段、790.96 m / 531.55 仿真秒**。控制只使用 PGM、实时点云与本车里程计；蓝车真值位姿仅供独立验收观察，不进入红车避障控制。

历史记录分别保留：`dynamic_before_padding/dynamic.json` 的六段到达但最小车间净空仅 0.104 m；`dynamic_padding_only/dynamic.json` 加入 0.45 m 余量后达到 207.47 m / 138.95 仿真秒、最小车间净空 0.562 m、静态净空 0.443 m，但尚未包含后续窄隙一致性修复。当前表不混入这些阶段数据。

### 自主建图完整过程验收

原始数据见 `validation/2026-12-01/mapping.json`、`mapping.csv`，轨迹/速度/净空图见 `mapping.png`。启动时不读 PGM，只靠在线占据栅格与里程计；验收器独立使用 SDF 检查碰撞。建图以 50 m 探索作为观察门槛，随后逐项验证交互，不以整图覆盖完成作为此批次的停止条件。

| 阶段 | 实测结果 |
| --- | --- |
| 自主探索 | 行驶 50.00 m，25 个前沿目标；已知面积从 63.665 增到 737.835 m²，增长 674.17 m² |
| 暂停 | 自主状态变为 paused，实际速度降到验收停车阈值 |
| 手动接管 | 前沿下发保持暂停，手动目标到达并停车 |
| 恢复 | 自主状态恢复 exploring，继续行驶 3.01 m |
| 停止与保存 | 状态 idle、停车；PGM/YAML 实际写出后才确认成功 |
| 全流程 | 54.25 m / 135.11 仿真秒，累计 27 个前沿目标，最小静态几何净空 0.414 m |
| 运动与计算 | 巡航速度 0.74 m/s，求解 p95 55.7 ms；零指令反转、零侧翻 |
| 最终地图 | 已知面积 770.123 m²，占 40×30 m 栅格的 64.177% |

保存文件为 `map/generated/mapping_validation_d2be6c0a.yaml/.pgm`。该比例是已知格面积占矩形地图总面积，不等同于可通行区域覆盖率；此批次验证自主探索和人工接管/保存流程，**尚未宣称整图建图完成**。在保存地图上导航仅允许已知自由像素，未知区域保持阻塞。

### 保存地图后的导航复测

最终实现加载 `map/generated/mapping_validation_d2be6c0a.yaml` 重启导航，目标依次为 `(7,-1)`、`(0,-9)`、`(-13,0)`。`generated_map_navigation.json` 中三段全部到达并停车：

| 目标 | 路程 | 仿真时间 | 最小静态净空 | 最小车间净空 | 巡航速度 | 求解 p95 |
| --- | --- | --- | --- | --- | --- | --- |
| (7,-1) | 21.95 m | 14.23 s | 1.358 m | 8.322 m | 1.80 m/s | 64.9 ms |
| (0,-9) | 12.57 m | 10.23 s | 0.693 m | 8.321 m | 1.57 m/s | 63.2 ms |
| (-13,0) | 15.58 m | 10.68 s | 0.755 m | 14.805 m | 1.82 m/s | 65.2 ms |

共 **50.10 m / 35.14 仿真秒**，最小静态几何净空 **0.693 m**、车间净空 **8.321 m**，各段巡航 **1.57–1.82 m/s**，求解 p95 **63.2–65.2 ms**。静态 guard 总计介入 14 次，零指令反转、零侧翻；图为 `validation/2026-12-01/generated_map_navigation.png`。此批次证明保存/加载后的已知区域可用于导航，未将未建图区域当作自由通道。旧 guard 0.08 m 时的 50.03 m / 0.590 m 记录已移至 `generated_map_before_guard30/`，不与当前结果混用。

最终导航合计 **29/29 段、841.06 m / 566.69 仿真秒**：静态 20 段 585.53 m，动态 6 段 205.43 m，保存地图导航 3 段 50.10 m。所有段均到点并停车，零独立几何碰撞、零指令反转、零侧翻。自主建图 54.25 m 过程另记，不混入导航段数或宣称整图建图已完成。

### Gazebo 与 RViz 实际链路核验

Gazebo server、GUI 查看器及 RViz 均已实际启动。`rviz_navigation.json` 的晚加入订阅者在 **0.059 s** 内收到 `/neupan_global_map`：600×800 共 **480000 格**，与上述保存 PGM 转换结果逐格一致、metadata 一致。RViz `use_sim_time`、固定坐标系 map、TF 链和 Reliable + Transient Local 地图 QoS 已核验。

导航观察报告末尾与下一场景启动重叠，时钟重置；晚加入地图的内容比对有效，但末尾图谱/频率快照不作为稳定运行频率证据。最终动态的实际链路报告为 `rviz_dynamic_final.*`：晚加入订阅者约 0.070 s 收到 PGM，480000 格与 `big_arena.pgm` 转换结果逐格匹配、metadata 一致，时钟未重置，全部输入链路检查均通过。RViz 配置现默认关闭原始 Livox 和 2D LaserScan，显示 map 帧 NeuPAN Obstacles，并将其作为 Time 同步源。原生窗口像素未目视确认，日志仍有 indexed-map shader 首次链接报错；上游 [RViz issue #463](https://github.com/ros2/rviz/issues/463) 有相同日志记录。上游部分报告称仍可显示地图，不能据此推断本机视觉显示已通过。


## 12. 后续审计：保存图语义、完整探索与跟头

### 已复现的问题与修复范围

- 保存器使用 205 表示未知，却写 `free_thresh: 0.25`。其占据概率约 0.196078，重新加载会误判自由。现在保存阈值为 0.196，旧生成图和实验 SLAM 图元数据已修正，原始元数据/PGM 备份及迁移清单在 `validation/2026-12-01/saved_map_threshold/`。旧部分建图文件本身并未因此变成完整可靠地图。
- 旧 `known()` 把弱正占据证据也输出为自由；现在仅 logodds < -0.6 为确认自由、> 0.6 为占据，其余未知。真实保存再加载的回归覆盖这条契约。
- 旧三维投影射线会在高回波越过低障碍时清除障碍内部。旧保存图在独立真值障碍内缩 0.10 m 后仍有 1.5575 m² 被标成自由。现在建图默认只消费 `/neupan_mapping_observations` 的原子分类端点：实际地面端点确认自由、障碍端点确认占据，同帧障碍优先；不沿三维斜射线清空平面。地面端点先排除未抽稀障碍周围 0.10 m，并记录实际车身内切 0.20 m 足迹；不会凭空清除一米启动盲区。NeuPAN 仍使用原实时障碍输入，建图观测支路不改变导航障碍云。
- 搜索预算耗尽不能报告 `complete`；无信息的成功目标不能在 A/B 间无限循环。现在分开预算失败、实际局部观测增益、无增益冷却和真实前沿耗尽；reset 显式清除累计知识。
- 端点地面观测的最近距离约 1.03 m，确有近场盲环。新增一次性有界近场探测：目标必须是实际确认自由的连续地面段，距离 1.0–1.3 m、已知障碍净空至少 0.75 m；收到硬限速确认后才交给 NeuPAN，速度不超过 0.30 m/s，有时间、里程和进展预算，未知地图仍保持未知。
- 初版薄环支持阈值 65% 在实际地面环中无候选（最大仅 51.72%）；修为实际连续自由段至少六格、跨度至少 0.20 m，仍拒绝孤点。`exploration_complete_v1*` 保存了未移动、未误报完成的失败记录。
- 第二版探测发出了约 0.19 m/s 的底盘指令，但车辆仅移动约 0.07 m 后停止。19.105 kg 车体、轮胎 µ=0.2 的静摩擦约 37.5 N，而横向 P=200 的指令力约 38 N，P-only 控制存在低速死区。`exploration_complete_v2*` 和 `exploration_v2_low_speed_stall/` 保留此失败；正在加入有界、抗饱和、零指令清除的积分闭环，不能提高最低速度掩盖。
- 车头跟头不能等同于车头朝运动方向。新增明确 `chassis_mode=velocity|follow_gimbal`，跟头保留侧移/倒退，世界→底盘→约束→云台速度转换与底盘执行保持一致；普通到达保留跟头、显式取消停止所有轴。跟头角速度和斜率限制为 2 rad/s、4 rad/s²。旧 VELOCITY 29 段不能替代跟头验收。
- 底盘转动时，自车过滤必须在原底盘轴判断；雷达还须按采集时间插值本车位姿，不能用最新朝向转旧点云。新增旋转自车过滤和时间对齐回归。

### RViz shader 的确定根因和项目内修复

OGRE 1.12 在材质上传 sampler 单元之前验证 shader，默认 sampler2D 和 sampler1D 同指向单元 0，触发首次日志。`run_rviz.sh`/`rviz_resources.py` 仅为该 RViz 进程准备资源覆盖，使用显式 binding=0/1；支持性预检失败时保留系统资源，不隐藏日志、不修改 `/opt`。同硬件 GL3.3 实际 RViz 已加载 800×600 地图且不再报该错误，输入链路与 480000 格内容比对通过；独立离屏 EGL 的 256 索引、1024 RGBA 字节与原程序正确输出完全一致。证据 `rviz_shader_followup*`。原生窗口仍未作人工目视确认，不能把离屏像素等价说成原生截图验收。

### 新一轮验收状态

新完整探索观察器 `test_sim_exploration.py` 要求：不加载先验 PGM、自主到 `complete`、可达真值自由区域覆盖至少 95%、内缩实体内部错误自由面积为零、实际车身净空至少 0.25 m，并在真实停车位保存/加载后能规划并实际驶往已经过的安全位置。真值 PGM/SDF 仅由验收观察器读取。完整探索第三版结果及随后配置修复见下文；修复后的完整探索与跟头场景仍待实际验收，未预填通过结果。

### 2026-12-02 第三版探索失败与雷达高度修复

`validation/2026-12-02/exploration_complete_v3.json/.csv/.map.npz` 是端点建图、真实低速底盘积分闭环之后的一轮失败记录：无先验 PGM，行驶 **169.59 m / 599.97 仿真秒**，82 个前沿目标，最小独立静态车身净空 **0.487 m**，零指令反转、零侧翻。最终已知面积 **761.648 m²**，真值可达自由区域的确认自由覆盖率 **66.498%**；实体内缩 0.10 m 后的错误自由面积始终为 **0 m²**。但多次停在 `waiting_for_safe_free_space`，最后未达到 `complete`，因此 `passed=false`，不能称整图建图通过，也没有执行后续保存图导航验收。

只读审计在 498.3–511.3 仿真秒捕获 40 帧原始点云、全姿态底盘里程计与 TF，独立用 SDF 只对观测结果分组，不向控制器提供任何先验地图。实际底盘离地 **0.075802 m**；雷达原点为 chassis + **0.400 m** 安装高度 + **0.030 m** sensor-local pose，因此实际离地 **0.505802 m**。PointCloud header 写 `front_mid360`，它的 TF 只有 +0.400 m；原始坐标仍从实际 sensor 原点起算。这项 0.030 m 的 frame 语义差异需要知悉，但不足以解释现标定值 **0.557 m**；底部 0.5% 极值会受远距地面高度散布影响，不能代表地面中心。

115720 个独立确认的开阔地面返回，其 raw_z 中位数 **−0.504582 m**、2 mm 直方图众数 **−0.501 m**、底部 0.5% 分位数 **−0.542992 m**；8–12 m 返回的中位数 **−0.519862 m**、底部 0.5% **−0.562131 m**。前十个向下扫描环的点云 elevation 与配置角度误差小于 1e−7 rad，未发现环索引/坐标投影方向错误；仍存在随距离增大的 GPU 地面返回散布，不能仅凭本观察确定渲染器内部的具体成因。旧 .557 标定比实际高约 **0.0512 m**，把地面中心抬到 **+0.0524 m**，其中 **200/115720 点**超过 .10 m 被误判占据；同一静止位置的异常返回具有持续性，不能期待简单时间平均消除。

最小修复仅针对当前 Gazebo sentry 配置：`run_sim.sh` 红、蓝桥接与 `bridge_params.yaml` 明确使用 **lidar_height=0.506 m**。世界地面的绝对 z 不改变这一离地净高；没有加载 PGM 推导高度。通用 `neupan_ros2_bridge.py` 的默认 0.0/自动接口保持兼容，`ground_clearance` 仍为 **0.10 m**。对该明确配置的独立回放中，地面高度中位数为 **+0.001418 m**，误占据 **0 点**，约 **1.35%** 远距地面低于 −.03 m 被丢弃，40 帧端点 free 侵入实体内缩 .10 m 的计数为 **0**。本次没有修改通用标定算法、重启进程或开展修复后物理测试。

离线探索了更稳健的自动标定候选：仅用 XY range 0.7–2.5 m 的 raw 点，1 cm 直方图主簇 ±2 cm 的中位数得到 **0.504638 m**（2122 点、24/24 方位扇区、XY 跨度 4.18×4.18 m）；昨晚另一视点得到 **0.505074 m**。但完全遮住地面的低平台也是宽阔水平面，不能仅用点数/水平性声称安全。因此这只是候选验证，未替换生产算法；若以后接入通用 auto，需可信名义高度 .506±.03 m 窗口、至少 200 点、至少 12/24 扇区、双轴跨度至少 1.5 m、平面倾角小于 5°、拟合绝对残差 P99 小于 .025 m，不满足时拒绝校准。

对应离线压力回放共 **61 个案例全部符合预期**：40 帧真实地面接受；隐藏真地面、整体抬高 .04/.06/.10/.12/.30 m 的平台拒绝；仍可见地面并加入四倍平台点时保持正确估值；只有 3/6/9 扇区或 30/100/199 点时拒绝，12/18/24 扇区及 200/500 点时接受。候选高度将本批地面误占据从 **200 降为 0**，约 **1.45%** 远距地面低于 −.03 m 被丢弃，不会改为占据。原/新高度的现有端点 guard 回放均未出现 free 侵入 SDF 实体内缩 .10 m 的区域；未内缩边界的 free 点每帧由 1 增为 5，仍需实跑检查边界质量。详见 `validation/2026-12-02/lidar_height_audit.py/.json/.npz/.md`，JSON 包含全部压力案例。**修复后仍须从空图重跑完整探索、确认完成并验证保存图导航；本批离线结果不能代替这些验收。**

离线复现（只读取已保存的数据，不连接控制或重启仿真）：

```bash
source /opt/ros/humble/setup.bash
source /home/baymaxwish/fzsd2026/install/setup.bash
python3 validation/2026-12-02/lidar_height_audit.py --offline
bash -n run_sim.sh
```

### 跟头坐标审计补充（尚未验收）

`validation/2026-12-02/follow_gimbal_fast_v1*` 的实际测试未通过。随后审查确认，当前模拟器的 `GimbalController` 接 IMU 世界姿态，`gimbal_state.yaw` 和绝对角命令都是世界角；bridge 和测试曾把它误当关节相对角，造成重复减底盘角，最终底盘收敛在目标的一半。该失败不能归因于角速度力矩不够，也不能把旧测试中“body + state”为头世界角的计算当正确测量。另发现 PID `imax` 读入 `imin`、参数未初始化与 `robot_base use_sim_time=false` 的独立缺陷。详见 `validation/2026-12-02/follow_gimbal_pid_audit.md`。本轮优先处理探索，跟头坐标/参数修复与重新物理验收仍是未完成项。

## 13. 2026-12-02 探索主动性与效率

用户反馈探索不主动找未知且速度慢。本轮比较保持在线空图启动，控制不读取真值 PGM；验收器独立读取 PGM/SDF 检查覆盖、错误自由和车身净空。

- 仅修正雷达高度、保持旧选择器/1.0 m/s 的 180 仿真秒基准：70.14 m、已知面积491.098 m²、可达真值自由区域确认自由覆盖43.262%、最小车身净空.644 m；43.16%时间速度低于.12 m/s，时间平均速度.3898 m/s。`exploration_height_baseline_180*` 是有意限时的比较基准，未完成整图，其 `passed=false` 保留。
- 选点改为3.5 m半径的可见未知面积，已知障碍遮挡后的区域不算收益；多方向/不同前沿代表进入候选，按观测收益与行程代价选择，软抑制反复1米短目标，保留小范围目标回退。不改变已知通路与障碍膨胀条件。
- 目标调度1秒改为.25秒；有实际新观测的到达可同轮接续。提前接续要求原路安全、剩余不超过1.2 m、已经取得新观测、真实速度与位移方向有效，下一条路线至少2 m、目标至少分开1.5 m、首段不反向；尝试不超过1 Hz，probe不接续。仍保留至少1秒间隔的前沿耗尽投票。
- 探索参考/硬限速1.0→1.8 m/s，加速度1.8 m/s²；近场盲区probe仍≤.30 m/s及原里程/时间预算。净空不足持续15秒将明确失败并停车，新的有效观测可在期限内恢复，不会无状态地无限原地等待。
- 在线地图1.5秒改为.5秒发布。480000格消息使用typed int8 buffer，字段与CDR往返逐格相同；本机赋值中位耗时53.506→.055 ms，属于消息生成微基准，不能替代闭环速度实测。CDR填充字节不用于相等性判定。
- 地面端点不再在底盘坐标按.05 m提前合并，只去重完全相同XY，保留转换后会落入不同世界格的真实观测。实际.20 m半径足迹采样改为.025 m，未扩大半径；世界格仍每帧去重、障碍优先，未沿三维投影射线清空。40帧离线回放多保留9.21%的实际已测世界格，尚不能表述为整图实测增益。
- 网页显示当前目标的预计未知观测面积、连续接续次数和中文状态，帮助识别正在去探索边缘还是等待/失败。

修改后全套258项回归通过，最终直通路径优化后相关122项定向回归通过；最终源码清单、单元日志与地图消息微基准在 `validation/2026-12-02/exploration_speed/`。

### v1晚期失败与第二轮修复

`exploration_optimized_v1*` 实际未通过：行驶254.05 m、巡航1.35 m/s、最小独立车身净空.441 m，19次连续接续；确认自由覆盖89.544%、错误自由核心面积0，但约450秒后误进入 `occupancy_map_stale` 暂停且不会自动恢复。900秒截止仍未完成，保存图导航未执行。独立观察器收到1801张地图，约.5秒一张，排除了MapBuilder停止发布；这不能当作整图探索通过。

晚期同图同位置离线生产选点11.317秒，其中7次A*共421343格展开、6.766秒，8328次线段校验4.362秒。正常远目标计算就足以阻塞单线程回调超过8秒期限。现在大图候选共享同源最短路树，仍使用相同8邻域/禁止角穿越/目的格净空权重；线段supercover仅替换为等价scalar DDA。晚期同图选点降为.756秒，目标/收益相同，格路径等代价并保留完整路径安全检查。显式低预算仍走原有有界A*；临时图/前驱树批次结束释放。

地图/里程计改用源时间判定新鲜度，拒绝过期/重复/倒序/明显未来帧。自动传感器等待和用户暂停分开：缺流立即取消停车；仅数据恢复、取消已确认且车辆停稳后重新选点，绝不恢复旧路线。用户pause/manual/stop/reset和时间回退清除自动恢复资格。新17项freshness、9项批量routing和5项线段校验回归通过；本轮最终153项定向回归通过，记录为 `exploration_speed/v2_targeted_tests.log`。

v1地图还有独立的采样孔问题：严格.75m未知阻塞后，实际停车位距未知仅.206m，其.75m内78个未知格均属很小组件；静止约489秒仍未消失，不是发布延迟。该图不能宣称已经可整场导航。审计见 `exploration_speed/saved_map_endpoint_audit.*`；后续只能通过真实观测补测提高可用性，不能直接填灰洞或放宽未知阻塞。

`exploration_optimized_v2*` 从空图重新跑1000秒上限，继续要求95%可达自由覆盖、零核心错误自由、实际车身净空.25m及保存后实际导航。每15秒保留原桥接/探索/建图日志，地图记录源stamp，持续暂停30秒会提前报告失败。当前仍在实际运行，结果以JSON为准。
