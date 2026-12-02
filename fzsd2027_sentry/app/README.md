> 历史说明：当前交付入口与验证以 [新项目说明](../README.md) 和 [交付状态](../docs/DELIVERY_STATUS.md) 为准。

# fzsd2026 哨兵机器人 · NeuPAN 3D 局部规划

> **2026-12-01 更新：**大场地使用 PGM 全局约束、Cartesian 全向 NeuPAN 和物理蓝车；建图与导航有独立入口。
> 最终静态、动态及保存地图导航共 29 段全部通过，117 项统一回归和自主建图的暂停/接管/恢复/保存流程均已通过；实现、失败迭代与实测范围见 [TUNING_NOTES.md 第 9–11 节](TUNING_NOTES.md#9-本轮继续修改pgm-约束与-neupan-实时避障)。

本目录把 [NeuPAN](https://github.com/hanruihua/neupan) 局部规划器接到 fzsd2026 哨兵机器人上，
并用一个 ROS 2 节点把它和 RoboMaster Gazebo 仿真（`rmul_2025` 场地）打通：

```
  静态地图 / A*（可选）          里程计 odom                  3D 激光 livox/lidar
        │                            │                              │
        ▼                            ▼                              ▼
  ┌──────────────────────────────────────────────────────────────────────┐
  │ neupan_ros2_bridge.py                                                │
  │   · 点云 → “地面坐标系”（z=0 为地面），滤地面/滤自车                        │
  │   · 滚动占据栅格（可选 A* 参考路径 / 卡死时侧向绕行）                      │
  │   · NeuPAN 3D 盒模型 (0.6×0.5×0.5 m)，20 Hz 控制                         │
  │   · 发布 chassis_cmd、参考/优化轨迹、DUNE/NRMP 采样点、滤波后点云、TF        │
  └──────────────────────────────────────────────────────────────────────┘
        │                            │                              │
        ▼                            ▼                              ▼
  <robot_ns>/robot_base/chassis_cmd   /neupan_*  话题（RViz）      map→odom→base_footprint
        │                            │
        │                            └──────────► web/web_server.py ──► 浏览器
        │                                         （JSON + SSE）        http://127.0.0.1:8088/
        ▼                                                                 ▲
  rmoss_gz_base（底盘控制器） → Gazebo MecanumDrive2 → 机器人运动          │
        └──────────── /goal_pose /neupan_cancel ◄─────────────────────────┘
```

目录结构：

```
example/fzsd2026/
├── neupan_ros2_bridge.py     ROS 2 桥接节点（雷达→NeuPAN→底盘，核心）
├── planner.yaml              3D 盒模型 NeuPAN 配置
├── bridge_params.yaml        桥接节点参数
├── web/                      网页端（web_server.py + static/index.html）
├── model/                    3D DUNE 训练权重
├── map/                      扫描出的仿真地图（实验性）
├── img/                      README 用的截图
├── run_sim.sh / stop_sim.sh  一键启动 / 关闭仿真 + 桥接 + 网页
├── run_web.sh                只启动网页端
├── check_all.sh              验收脚本（4 个场景）
├── smoke_test_irsim.py       irsim 离线回归
├── test_sim_goal.py          仿真单目标点验收
├── test_sim_dynamic.py       仿真动态绕障验收
├── local_grid.py             滚动占据栅格 + A*
├── global_planner.py         静态地图 A*
└── run_demo*.py              irsim 可视化演示
```

> 改动记录 / 最近都改了什么：见 **[CHANGES.md](CHANGES.md)**（按主题整理，含排查过程与实测数据）。

![RViz 中的 NeuPAN 规划结果](img/rviz_neupan.png)

*RViz（`map` 坐标系）：橙色为桥接节点送给 NeuPAN 的障碍点云，绿色盒子为机器人盒模型，
白线为参考路径，细线为 MPC 优化轨迹，箭头为当前目标点。*

## 1. 环境

* ROS 2 Humble + Ignition Gazebo 6（`ign gazebo 6.18`）
* 工作区：`~/fzsd2026`，已 `colcon build` 出 `install/setup.bash`
* Python 依赖：`torch`、`cvxpy`、`numpy`、`scipy`、`PyYAML`、`irsim`（仅 irsim 演示需要）
* 网页和地图需要 `Flask`、`Pillow`；整图验收及绘图还需要 `Shapely`、`pytest`、`matplotlib`。

```bash
cd ~/fzsd2026
colcon build --symlink-install            # 首次或改动 C++ 包后
source install/setup.bash
```

## 2. 一键跑起来

```bash
cd src/NeuPAN/example/fzsd2026

./run_sim.sh                 # 无界面 Gazebo + NeuPAN 桥接（自动沿 planner.yaml 路线行驶）
./run_sim.sh --rviz          # 同上，并打开 RViz（推荐：能看到点云、DUNE/NRMP 点、轨迹）
./run_sim.sh --wait          # 不自动跑 yaml 路线，等 /goal_pose
./run_sim.sh --goal 5.0 -1.0 0.0   # 启动后直接去指定目标点
./run_sim.sh --scene big_dynamic  # 40×30 m PGM 场地 + 两台物理蓝车 + 网页/GUI
# 导航 UI：已有 PGM，等待手动目标
./run_nav.sh --map map/big_arena.yaml --rviz
# 建图 UI：从空白在线地图开始，自主探索
./run_mapping.sh --auto --rviz
# 建图先等待网页点击开始：./run_mapping.sh --rviz

./stop_sim.sh                # 关掉上面启动的一切
```

浏览器分别打开 **http://127.0.0.1:8088/nav**（导航）和 **http://127.0.0.1:8088/mapping**（建图）；`/` 默认进入导航。建图页提供开始、暂停、继续、停止与保存；导航页提供 PGM 选择、目标、手绘路线和调参。

RViz 里用工具栏 **2D Goal Pose** 点一个目标点即可重新规划；`map` 为固定坐标系。
也可以通过命令行发目标：

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 5.0, y: -1.0}, orientation: {w: 1.0}}}"
```

日志在 `/tmp/neupan_run/`（可用 `NEUPAN_LOG_DIR` 改）：

| 文件 | 内容 |
| --- | --- |
| `gazebo.log` | Gazebo server |
| `spawn.log` | 机器人生成、ros_gz_bridge |
| `neupan_bridge.log` | 规划器状态（位姿、最小间距、速度、重规划事件） |

### 同时用 Gazebo GUI 和 RViz

* `./run_sim.sh --gui`：在**无界面 server** 之外再起一个 Gazebo 客户端窗口（只是查看器），
  雷达/相机照常发布（实测 10 Hz 不变）；
* `./run_sim.sh --rviz`：RViz 用 `map` 坐标系显示点云/轨迹/DUNE 点；
  导航加载 `neupan.rviz`，建图加载 `mapping.rviz`。PGM 图层订阅 `/neupan_global_map`，在线图层订阅 `/neupan_map`；
  两个 OccupancyGrid 均使用 Reliable + Transient Local，RViz 晚启动也能收到最后一张地图；
  桥接节点在仿真里会带 `use_sim_time:=true`，时间戳和 Gazebo 传感器一致，RViz 不会再丢点云；
* 原来的 `ros2 launch rmu_gazebo_simulator bringup_sim.launch.py` + nav2（`nav.sh`）那条链路没有改动，
  想用原生的 Gazebo+RViz+Nav2 也照样能跑（NeuPAN 桥接不启动就互不影响）。

> **为什么要 `-s`（无界面）启动 Gazebo？**
> 这台机器上把 GUI 和 server 放进同一个进程时，Gazebo 6 的 Sensors 系统不发布
> `livox/lidar` 与相机话题（雷达恒无数据）。用 `ign gazebo -s` 单独跑 server 时一切正常，
> 因此 `run_sim.sh` 默认无界面；需要看场景时加 `--gui`（只挂一个 viewer）或用 RViz。
> `--scene big_dynamic` 预设会自动打开 GUI 与网页；验收时可加 `--headless` 关闭查看器。

## 3. 直接只启动桥接（仿真已在运行时）

```bash
python3 example/fzsd2026/neupan_ros2_bridge.py --ros-args \
    --params-file example/fzsd2026/bridge_params.yaml
```

常用参数覆盖（`-p 名字:=值`）：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `robot_ns` | `red_standard_robot1` | 机器人命名空间（话题前缀） |
| `planner_config` | `planner.yaml` | NeuPAN 配置文件 |
| `control_rate` | `20.0` | 请求的规划/控制频率 Hz；GUI＋三控制器最终动态批次求解 p95 为 62.9–73.4 ms |
| `lidar_height` | `0.0` | 雷达离地高度 [m]；默认用地面回波自动估计 |
| `ground_clearance` | `0.10` | 去除实测约 6–7 cm 的 GPU 地面回波带 |
| `max_points` | `900` | 雷达输入上限；结合附近 PGM 边界后，DUNE 选择 180 个相关点 |
| `max_linear_speed` | `2.0` | 线速度模长上限 [m/s]（0 = 用 planner.yaml） |
| `goal_tolerance` | `0.35` | 判定到点距离 [m] |
| `use_startup_waypoints` | `true` | 是否开机就沿 `planner.yaml` 的 waypoints 走 |
| `use_local_grid` | `true` | 维护滚动占据栅格（用于绕行方向评估） |
| `use_local_planner` | `true` | 用滚动栅格 A* 生成引导窗口（默认开启；关掉退回直连参考） |
| `freeze_route` | `false` | **实验**：冻结整条 A* 路线，只刷新近端窗口；C 场景更稳，但动态绕障可能变慢 |
| `freeze_window` | `4.0` | `freeze_route=true` 时近端重规划窗口 [m] |
| `use_global_planner` | `false` | 用静态地图 A* 生成参考路径 |
| `global_map` | `''` | 地图 yaml（`use_global_planner=true` 时必填） |
| `inflation_radius` | `0.75` | PGM 全局路线净空半径 [m] |
| `map_guard_enabled` | `true` | 执行前的 PGM 制动距离约束，保留切向/远离速度 |
| `map_guard_margin` | `0.30` | 车体外接圆之外的静态制动约束余量 [m] |
| `unknown_obstacle_padding` | `0.45` | 仅对 PGM 中没有的实时低障碍点增加感知/运动余量 [m] |
| `max_detours` / `detour_step` | `4` / `0.9` | 卡死时侧向让开的次数与步长 [m] |

## 4. 网页端（把 RViz 搬到浏览器）

![网页端](img/web_ui.png)

```bash
./run_sim.sh --web            # 仿真 + 桥接 + 网页端（打印 http://127.0.0.1:8088/）
# 或者只要网页端（仿真/桥接已在跑，或上实车）：
./run_web.sh                  # http://127.0.0.1:8088/
./run_web.sh --port 8090      # 换端口
```

浏览器打开后就是一张实时俯视图，内容和 RViz 一致：

| 区域 | 内容 |
| --- | --- |
| 主画布 | 障碍点云（按高度着色）、DUNE/NRMP 采样点、参考路径（虚线）、参考状态（蓝）、MPC 优化轨迹（红）、A* 路径（绿）、机器人盒模型 + 速度箭头、目标点 |
| 右上 3D 视图 | 同一场景的高度方向投影（机器人盒子、点云高度、目标点），直观看出这是 **3D** 盒模型规划 |
| 状态条 | 状态（driving/idle/arrived/failed）、位姿、速度、最小障碍间距（<0.15 m 变红）、点数 / DUNE 点数 |
| 事件 | 最近的目标、到点、卡死绕行、急停等事件 |
| 交互 | 滚轮缩放、拖拽平移、`目标模式`（快捷键 G）后左键点地图设点、双击回中、`全览`、`跟随`（F）、`急停`（S） |
| 规划参数 | 6 个核心滑条实时调 NeuPAN：`q_s`、`p_u`、`eta`、`d_max`/`d_min`、`ref_speed`；展开 **高级参数** 还能调 `max_linear`、`max_angular`、`collision_threshold`、`goal_tolerance`、`local_inflation`、`slowdown_distance`、`min_ref_speed`、`replan_interval`、`max_path_deviation`、`speed_adapt`、`align_yaw`、`align_yaw_gain`（共 18 个）；拖动立即生效，**恢复默认**一键回到 yaml 的值 |

### PGM 全局约束与 NeuPAN 实时避障

PGM 中仅已知自由区域可用于导航，未知像素保持阻塞。已知障碍用于全局选路、附近边界点和最终指令的静态制动距离约束；NeuPAN 用实时点云优化实际轨迹，仍可以偏离参考绕行。最终静态约束只限制朝障碍靠近的危险速度分量，保留沿墙切向和远离障碍的运动。当前 `map_guard_margin=0.30 m` 加在车体外接圆之外。未入图障碍的膨胀点用于堵塞触发、局部选边规划和缓存路线接回检查，避免参考路线穿过 NeuPAN 自身拒绝的窄隙；换绕行侧时重置 MPC 旧预测，只有滚动窗口刷新保留热启动。

全局路线只提供前方的**引导窗口**：

* 参考路径仍然由栅格 A* 生成（带净空约束），但**只保留车前 `guide_window` 米**（默认 7 m）
  交给 NeuPAN；剩余参考不足 3 m 时提前补齐并保留热启动，避免每段末尾刹停。
* 想更“自由”就把窗口调小（网页滑条实时可调），想更“稳”就调大；
  `guidance_mode=true` 是更激进的“只给一个方向”（前 3 m 一条短段）：
  实测在两块板之间会绕远（58–165 m），所以**默认关闭**，可以在网页上开关对比。
* 网页上的**蓝色虚线箭头**就是当前的引导方向（`/neupan_guide`），能直观看到“全局在给什么建议”。
* 另实现了一版 **VFH 式“贪心缝隙”引导**（`guidance_mode:=true` 时启用，参数 `vfh_range` /
  `vfh_clearance` / `vfh_w_goal|clear|smooth`）：每个方向测“能走多远”，再在“朝目标 / 前方净空 /
  与当前朝向一致”之间取加权最大 —— 典型的“非最优但最合适”的实时算法。**但实测它不适合 NeuPAN**：
  NeuPAN 是跟踪型 MPC，短参考段反复重对准会让它抽搐（两块板之间 80 次反向、26 个抽搐窗口），
  所以默认仍用 `guide_window` 的软引导；VFH 保留为可选（网页开关 + 参数），供不同车型试验。

以下为早期 `rmul_2025` 调参对照，不代表本轮大场地最终验收。实测（`guide_window=7`）：`(5,0)→(-3,-2)` **5.4 s / 8.83 m（1.07×）/ 0 抽搐**；
两块板之间 `(3.66,-2.02)→(-3.64,2.02)` **13.2 s / 12.8 m（1.54×）/ 0 抽搐**；
把窗口去掉（`guide_window=0`，整条 A* 路线都交给 NeuPAN）会退化成 15–23 m。

### 实时调参（为什么有用）

障碍物很宽、偏离参考路径很大时，NeuPAN 会左右抽搐、原地打转 —— 本质是“贴路径”（`q_s`）和“避障”
（`eta` / `d_max`）两个代价在打架，加上参考路径本身穿过了一条 1.5 m 宽的缝（车宽 0.5 m，余量很小）。

早期滚动栅格模式的处理如下；当前 PGM 模式额外使用 0.75 m 全局膨胀、PGM 边界点与制动距离约束：

1. **参考路径带净空约束**（就是你说的全局约束）：在滚动占据栅格上做 A*，按 `local_inflation`（默认 0.45 m，
   可调到 0.6~0.7）膨胀，比车宽还窄的缝**不会**进参考路径；路径再做 Chaikin 平滑，避免栅格锯齿。
2. **抽搐/卡死检测与恢复**：指令在动但位移很小、或指令方向频繁反转 → 判为无进展；恢复顺序是
   “带净空重规划 → 原地倒车脱困（检查后方净空）→ 侧向绕行 → 重新锚定 → 安全停车”。
3. **参考路径抗抖动**：新规划与当前路径同方向时不替换；靠近机器人 0.8 m 内的路径点不参与“被挡”判断。

网页端的 6 个滑条就是给这套参数做在线的“手感实验”用的。以 `(3.66,-2.02) → (-3.64,2.02)`（两块板之间穿梭）
为例，同一份代码单次测量的量级（每次结果有波动，仅供对比）：

| 设置 | 到达 | 用时 | 轨迹 / 直线 | 抽搐窗口 | 现象 |
| --- | --- | --- | --- | --- | --- |
| `q_s=1`（当时默认） | 是 | 15~18 s | 23~26 m / 8.3 m（≈3×） | 0 | 绕远但稳，不再原地抽搐 |
| `q_s=4` | 多数能到 | 13~16 s | 23 m 左右 | 0~13 | 更贴路径，但在窄缝处容易挤住 |
| `q_s=10` | 否 | — | — | 0 | 太贴路径，卡在障碍前 |
| `local_inflation=0.7` | 是 | 17~18 s | 24 m | 0 | 净空更大（最近 0.12~0.26 m），路线更“保守” |
| `local_inflation=0.9` | 否 | — | — | 38 | 膨胀太大，A* 无解，回退直连后抽搐 |

当前默认为 `q_s=2`、`d_max=0.65`、`d_min=0.15`，20 Hz 控制。上表仅保留为旧场景的参数对照；调参时要重新检查到点、停车和独立几何净空。
想更贴路径可在 2~4 范围内观察是否在缝里挤住；
想更保守就把 `local_inflation` 提到 0.6~0.7（**这个是桥接参数，需要重启桥接**，网页上只有 `q_s/eta/d_max` 等）。
不合适点 **恢复默认** 立刻回到 `planner.yaml` 的值。

> 说明：这两块板之间剩下的“绕远”主要是**场景本身**——直连 8.3 m 要穿过 1.5 m 的缝，
> 而谨慎路线（绕开板子）本来就要 20 m 以上；现在机器人是稳定地走这条长路线，而不是在原地抽。
> 想压缩这段距离，就得靠上面这几个参数在“贴近缝”和“安全”之间找平衡。

实现说明：

* 后端 `web/web_server.py` 是一个 rclpy 节点 + Flask（`threaded=True`）：
  订阅 `/neupan_status`（桥接节点 20 Hz 发的 JSON 汇总）、`/neupan_obstacles`、
  `/neupan_plan`、`/neupan_ref_state`、`/neupan_initial_path`、`/neupan_global_path`、
  `/dune_point_markers`、`/nrmp_point_markers`，合成一帧 JSON 用 SSE 推给浏览器；
  点云抽稀到 350 点（`--cloud-max`）、限速 10 Hz（`--point-rate`），一帧约 10–20 KB。
* 前端是一个自包含的 HTML（无外部 CDN、无构建步骤），Canvas 2D 画俯视图和等轴测 3D 视图。
* 网页端通过 `/goal_pose`、`/initial_path`、`/neupan_cancel`、探索控制及地图/参数请求与 ROS 节点通信，不直接碰底盘，
  所以桥接不启动时它也能安全地空转。

## 5. 在线建图与保存后导航

建图模式不读取既有 PGM，只生成红车。实时 `/neupan_obstacles` 与里程计经 `web/map_builder.py` 融合成在线占据栅格；自主节点 `autonomous_mapper.py` 在已观测自由空间中选择可达前沿并发布参考路径，运动仍由 NeuPAN 完成。射线按同方向最近回波限制自由空间清除，避免高处远回波擦除近处低障碍。

```bash
# 空白地图 + 自主探索；打开 /mapping
./run_mapping.sh --auto --rviz
# 或 ./run_mapping.sh --rviz，在页面点击开始

# 暂停、手动目标接管、继续；停止后在页面另取新名称保存
# 文件输出在 map/generated/<新名称>.pgm/.yaml

# 停止仿真后，加载刚保存的地图；打开 /nav
./run_nav.sh --map map/generated/big_arena_mapping_latest.yaml --rviz
```

暂停会取消自主任务并停车；手动目标/路线会暂停自主目标下发。继续时根据当前在线地图重新选择前沿。停止会请求保存；命名保存只有在 PGM/YAML 两个文件实际写完后才报告成功，重名返回冲突，避免覆盖既有地图。建图模式还会周期保存 `map/generated/big_arena_mapping_latest.*`。

| 接口 | 说明 |
| --- | --- |
| `GET /api/map` | 当前在线或加载的地图，供浏览器绘制 |
| `GET /api/maps` | `map/` 与 `map/generated/` 中有效的 YAML/PGM 地图列表 |
| `POST /api/map/save` | `{"name":"新名称"}`，保存到 `map/generated/`，等待实际文件输出 |
| `POST /api/map/load` | `{"path":"地图列表中的路径"}`，发送加载请求；桥接状态 `global_map` 确认实际加载 |
| `POST /api/exploration` | `{"action":"start"}` / `pause` / `stop`；实际模式由探索状态回报 |
| `/neupan_map` | 在线 OccupancyGrid；大场地为 0.05 m、800×600、40×30 m |
| `/neupan_global_map` | 加载的 PGM 转换成 OccupancyGrid，用于导航 RViz 图层 |
| `/neupan_exploration_status` | 自主探索模式、已知面积、目标数、当前目标与原因 |
| `/neupan_save_map` | `String` 保存前缀；空字符串使用建图启动时指定的自动保存前缀 |
| `/neupan_reset_map` | `Empty`，清空在线地图 |

建图的前沿规划仅使用已观测可达区域；保存后导航也会阻塞 PGM 未知像素，避免路线穿过未建图区域。建图使用仿真真值里程计定位，目前没有实现真实机器人 SLAM 的回环与漂移校正。外部参考路径由前沿选择器或操作人更新；桥接不会自行侧向改写这条已验证路线，取消任务也会清除旧脱困状态。

## 6. 验证结果

2026-12-01 的大场地验收使用 `test_sim_arena.py`，按实际 SDF 障碍和旋转车体轮廓独立计算净空，并要求到点后持续低速停车；碰撞判断不使用 DUNE 的估计距离。

当前实现（未知障碍余量 0.45 m、静态 guard 额外余量 0.30 m，并统一膨胀触发与融合路线接回）完成以下复测：

| 当前静态批次 | 到达/停车 | 路程 | 仿真时间 | 最小静态净空 | 各段巡航速度 |
| --- | --- | --- | --- | --- | --- |
| 整图穿越 coverage | 12/12 | 316.28 m | 210.68 s | 0.563 m | 1.63–1.94 m/s |
| 近墙 walls | 6/6 | 205.41 m | 139.20 s | 0.552 m | 1.43–1.88 m/s |
| PGM 未包含的挡板 | 2/2 | 63.84 m | 42.56 s | 1.005 m | 1.73–1.80 m/s |

共 **20/20 段、585.53 m、392.44 仿真秒**，零几何碰撞、零指令反转、零侧翻；原始数据为 `validation/2026-12-01/coverage.*`、`walls.*`、`unmapped.*`。整图中最小停放车辆净空 1.020 m；此前卡住的第二段用 10.12 s 到达，静态/车间净空为 1.030 m / 1.034 m。静态 guard 在三组分别介入 4 / 6 / 0 次。早期 583.35 m 静态记录保存在 `static_before_padding/`，失败迭代与修复过程见 TUNING_NOTES。最终五组统一回归 **117 项全部通过（30.27 s）**，详见 `unit_tests_final.log`；IRsim 回归第 76 步到点、最近障碍 0.599 m、无 stop，详见 `irsim_final.log`。

最终实现的双物理蓝车六段 **6/6 到达并停车**：红车 **205.43 m / 139.11 仿真秒**，最小车间几何净空 **0.634 m**、静态净空 **0.519 m**，各段巡航 **1.75–1.94 m/s**，零指令反转、零侧翻。两台蓝车由各自 NeuPAN 和真实物理底盘驾驶，分别行驶 **109.590 m / 108.190 m**，各自最小静态净空 **0.567 m / 0.586 m**，蓝车间净空 **6.303 m**。本批次同时运行 Gazebo GUI、RViz 与三个 NeuPAN 控制器，求解 p95 **62.9–73.4 ms**，不能将请求频率 20 Hz 当成该负载下的实际稳定频率。证据为 `dynamic.json/.csv/.peers.csv`。

静态与动态合计 **26/26 段、790.96 m / 531.55 仿真秒**，均未发生几何碰撞。早期 0.104 m 交会批次见 `dynamic_before_padding/`，窄隙修复前的 207.47 m / 0.562 m 阶段批次见 `dynamic_padding_only/`，不与当前数据混用。

自主建图流程已实测通过：50 m 探索阶段下发 25 个前沿目标、已知面积增加 674.17 m²；完成暂停、手动接管、恢复、停止与保存后，全流程累计 54.25 m / 135.11 仿真秒、27 个目标，已知面积达到 770.123 m²（64.177%），最小几何净空 0.414 m，巡航 0.74 m/s，零指令反转和侧翻。证据见 `validation/2026-12-01/mapping.json`、`mapping.csv`、`mapping.png`，实际保存图为 `map/generated/mapping_validation_d2be6c0a.yaml`。这是建图流程验收，尚未完成整图建图。最终实现显式加载该保存地图后，三段导航也全部到达并停车：共 **50.10 m / 35.14 仿真秒**，最小静态净空 **0.693 m**、车间净空 **8.321 m**，各段巡航 **1.57–1.82 m/s**，求解 p95 **63.2–65.2 ms**；静态 guard 介入 14 次，零指令反转、零侧翻。证据为 `generated_map_navigation.json/.csv/.png`。

最终导航共 **29/29 段、841.06 m / 566.69 仿真秒**，均到达并停车，零几何碰撞、零指令反转、零侧翻；自主建图的 54.25 m 过程验收单独记录，不混入导航段数。

Gazebo 与 RViz 已实际启动，ROS 地图、点云、轨迹及 TF 数据链路已核验。导航地图的晚加入订阅者在 0.059 s 内收到 480000 格 PGM，逐格与保存图一致；RViz 的仿真时间、TF 和地图 QoS 正确。导航报告末尾跨越切场，不能用其中的频率快照宣称稳态性能；最终动态观察见 `rviz_dynamic_final.*`：晚加入订阅者约 0.070 s 收到 480000 格 PGM，逐格匹配、时钟未重置，所有输入链路检查均通过。默认关闭原始 Livox/2D LaserScan 图层，显示 map 帧的 NeuPAN Obstacles，并使用该点云作为时间同步源。原生窗口尚未目视确认，仍有首次 indexed-map shader 链接报错；上游 [RViz issue #463](https://github.com/ros2/rviz/issues/463) 记录了相同日志，但这不等于本机视觉显示通过。

以下保留早期 `rmul_2025` 场景实测，供历史对照；红方出生点为 `(-5.0, 3.0)`。

| 用例 | 命令 | 结果 |
| --- | --- | --- |
| irsim 离线回归 | `python3 example/fzsd2026/smoke_test_irsim.py` | 600 步内到点，最近障碍 0.40 m，退出码 0 |
| 栅格 A* 自检 | `python3 example/fzsd2026/local_grid.py` | 绕墙 13.33 m（直线 10 m），自检通过 |
| 仿真直行到点 | `./run_sim.sh` | `(-5,3) → (5,0)` 约 **9–10 s**，最小障碍间距 0.30 m，到点正常停车 |
| 仿真动态绕障 | `./run_sim.sh --wait` 后 `python3 example/fzsd2026/test_sim_dynamic.py` | 蓝车停在红车路径 `(3.27,-0.61)`，红车 **18–28 s** 绕行到 `(5.5,-1.5)`，两车最小中心距 **0.56–1.81 m**（多次运行），PASS |
| 仿真单目标点 | `./run_sim.sh --wait` 后 `test_sim_goal.py --goal -3 -2 0` | **5.4 s** 到点，3 s 后速度 0.000 m/s（确实停住） |
| 目标不可达（场地死角） | `test_sim_goal.py --goal 5 -4.5 0` | 尝试 4 次侧向绕行后安全停车（不撞、不顶死），打印 `still in collision after the detours` |
| SLAM 建图 + 全局规划 | `./run_sim.sh --slam --web` 扫一圈 → 保存 → `--gmap` 再跑 | 1421 个占据格（0.05 m）墙体连续；`(-5,3)→(4.5,2.5)` 走 **global A\* (map)** 的 30 点路线，13 s 到点 |
| 网页端收发 | `./run_sim.sh --web` 后浏览器/`curl` | `/api/health` 正常；网页发目标 `(-3,-3)` → 机器人 12 s 内到点；`/api/stop` → 立刻 `idle`、速度 0、目标清空 |

`test_sim_dynamic.py` 的判定：到达目标 **且** 两车中心距 > 0.55 m（对应盒模型不接触）。
四个场景可以用 `./check_all.sh` 一次性复跑（结束后自动关掉仿真）。

## 7. 测试脚本

```bash
source /opt/ros/humble/setup.bash && source ~/fzsd2026/install/setup.bash
cd ~/fzsd2026/src/NeuPAN/example/fzsd2026

python3 smoke_test_irsim.py                                  # 无需 ROS，irsim 闭环回归
python3 local_grid.py                                        # 占据栅格 + A* 自检
python3 -m pytest -q test_omni_cartesian.py test_global_guidance.py test_autonomous_mapper.py test_map_builder.py test_bridge_handoff.py
./check_arena.sh /tmp/neupan_arena_acceptance                 # 全图、近墙、未知障碍、双蓝车
python3 test_sim_goal.py --goal 5 0 0 --timeout 60           # 仿真单目标点（含停车校验）
python3 test_sim_dynamic.py --goal 5.5 -1.5 --blocker-goal 1.5 1.5

python3 test_sim_twitch.py --start 3.66 -2.02 --goal -3.64 2.02   # 两块板之间穿梭
python3 web/spawn_wall.py --x 0 --y 1.5 --length 6 --boxes 8      # 摆一面 6 m 宽的墙
python3 web/spawn_wall.py --clear                                 # 清掉
bash web/bench.sh qs4 /tmp/planner_qs4.yaml                       # 换配置跑一轮并统计
```

`test_sim_goal.py` 会把轨迹写成 CSV（`--csv`，默认 `/tmp/neupan_goal_trace.csv`），
`test_sim_dynamic.py` 打印最小中心距并给出 PASS/FAIL。

## 8. NeuPAN 3D 改造说明（相对上游 1.3）

哨兵车体近似为 0.6×0.5×0.5 m 的盒子，因此把 NeuPAN 的“2D 多边形机器人 + 2D 点云”
扩展成“3D 盒子机器人 + 3D 点云”：

| 文件 | 改动 |
| --- | --- |
| `neupan/robot/robot.py` | `robot` 新增 `height` / `z_robot`；给了 `height` 时用盒模型（`shape="box"`、`G` 为 6×3 的半空间约束） |
| `neupan/util/__init__.py` | 新增 `gen_inequal_from_box()`（6 个面：±x/±y/±z）与 `get_transform_3d()` |
| `neupan/blocks/pan.py` | 点流变换按 `G.shape[1]` 区分 2D/3D：3D 时旋转绕 z 轴、平移带 `z_robot`，得到以**盒中心**为原点的点云 |
| `neupan/blocks/dune.py` | `ObsPointNet` 输入维度改为 `G.shape[1]`（3D 时 3），不再写死 2 |
| `neupan/blocks/nrmp.py` | `fa` 取 `lam[:2]`（平面状态只有 x/y 自由度）；`fb` 在 3D 时减去 `lam_z * z_robot` |
| `neupan/blocks/dune_train.py` | 数据生成支持 3 维（`data_range` 6 元）、旋转矩阵 3×3、支持断点续训（`resume_checkpoint` / `start_epoch`，含学习率对齐） |
| `neupan/neupan.py` | `scan_to_point` 对 3D 机器人自动把 2D 扫描抬到 `scan_height`（默认 `z_robot`）；`scan_to_point_velocity` 修正传感器外参变换方向并同样支持 3D；`init_from_yaml` 允许 `dune_checkpoint` 相对配置文件目录解析 |

坐标系约定（**重要**）：送入规划器的障碍点 `z` 以**地面为 0**、`z_robot` 是盒中心离地高度
（`planner.yaml` 里 `z_robot: 0.25`）。桥接节点负责把雷达点从“雷达系”换算到该“地面系”：

```
z_ground = lidar_height + z_lidar
```

`lidar_height` 默认 `0.0`，从地面回波自动估计。仿真 Livox 安装位置已从 chassis 的 z=0.30 m 提高到 0.40 m，射线原点相应从 0.33 m 提到 0.43 m，以避开云台自遮挡。地面过滤阈值为 0.10 m；安装与过滤的 A/B 证据见 TUNING_NOTES 第 9 节。

3D DUNE 权重已训练好并随仓库提供：

```
model/fzsd2026_sentry_3d/model_2000.pth        # planner.yaml 默认使用（6×3 盒模型）
model/fzsd2026_sentry_3d_1/  _3d_2/            # 继续训练的版本（含 results.txt 曲线）
model/fzsd2026_sentry/                         # 早期 2D 版本，仅作对照
```

重新训练：

```bash
cd src/NeuPAN
PYTHONPATH=$(pwd) python3 example/fzsd2026/dune_train_fzsd2026.py
```

脚本会自动找 `model/fzsd2026_sentry_3d/` 里最大 epoch 的 `model_*.pth` 续训；
续训会写到 checkpoint 所在目录（不会新建 `xxx_1` 目录），学习率按 `start_epoch`
自动对齐。也可以显式指定输出目录（`train.model_path`，相对路径优先按当前目录解析，
其次按配置文件目录解析），例如：

```python
planner.dune_train_kwargs.update(model_path='/tmp/dune_test', data_size=400,
                                 epoch=4, save_freq=2, valid_freq=2)
planner.train_dune()
```

已用一个 3 维数据的小规模训练 + 续训烟囱测试验证过（`(32, 3)` 输入层、`model_0/2/4.pth`）。

## 9. irsim 可视化演示（不依赖 ROS）

```bash
cd src/NeuPAN
python3 example/fzsd2026/run_demo.py              # 自动驶向 env.yaml 的目标点
python3 example/fzsd2026/run_demo_interactive.py  # 右键点地图设置新目标
```

`env.yaml` 是仿真环境（障碍物、机器人初始位姿、目标点），`planner.yaml` 是规划器配置；
两个 demo 都从机器人当前位姿到 `env.yaml` 的目标点生成参考路径。

## 10. 已知限制 / 注意事项

1. **宽障碍 / 偏离路径较大时的抽搐**：桥接提供带净空参考、卡死检测、脱困与参考速度调整；当前 PGM 模式使用 0.75 m 全局膨胀，滚动栅格默认膨胀为 0.45 m，
   并且可以在网页端实时调 `q_s / eta / d_max / d_min` 观察效果（见第 4 节实测表）。仍无法通过时安全停车并报 `stuck (...)`。
2. **目标落在窄死角内时不会强行挤进去**：如 `(5.0,-4.5)`（蓝车与场地图元之间），
   机器人会尝试至多 `max_detours` 次侧向绕行，仍无法通过则安全停车并打印原因。
   发一个新目标即可重试。
3. **地图必须匹配世界坐标**：旧 `pb2025_nav_bringup/map/simulation/rmul_2025.pgm` 的原点/尺度不覆盖当前 Gazebo 世界。
   `run_nav.sh` 默认使用与 `big_arena` 一致的 `map/big_arena.yaml`；也可显式选择本轮在线保存的地图。
   不要给建图模式混入既有 PGM；地图加载后可在网页和 `/neupan_global_map` 检查范围与原点。
4. **本仿真的里程计就是世界坐标**：`/red_standard_robot1/chassis_odometry_gt` 的 x/y 与
   Gazebo 世界坐标一致；修复后的里程计包含实际 z 与完整姿态。桥接把 `map→odom` 发布成单位变换。
   实车上若 `odom` 以开机点为原点，请让定位节点发布 `map→odom`，并把
   `use_startup_waypoints` / `startup_goal` 的坐标换算到 map 系。
5. **底盘是麦轮（omni）**：`planner.yaml` 使用 Cartesian 全向控制。NeuPAN 优化世界系 `(vx,vy)`，桥接在下发前旋转到车体系一次；`rmoss_gz_base` 的 VELOCITY 分支直接执行车体系指令。
6. **重规划策略**：PGM 模式缓存全局路线并滚动刷新近端窗口；未入图障碍持续挡路时融合实时点云生成局部选边参考。无 PGM 时由滚动栅格 A* 生成引导窗口（`use_local_planner: true`），
   卡死（指令速度 > 0.25 m/s 但 1 s 内位移 < 0.05 m）、近零指令但离目标仍很远（2 s），
   或安全停车时，用滚动栅格评估左右两侧净空，插入一个侧向中间航点绕行。
   关掉 `use_local_planner` 可退回直连参考；`freeze_route: true` 会冻结整条 A* 路线、
   只刷新近端 `freeze_window` 米（实验特性：C 场景更稳，但动态绕障会变慢，默认关闭）。

## 11. 修过的仿真侧问题

* `rmoss_gz_plugins/LightBarController` 原实现在应用灯光颜色时**删除并重建** `light_bar_visual`
  实体；Gazebo 6 的 Sensors 渲染线程会并发重建同名 visual，导致 headless 模式启动机器人时
  server 段错误（`SceneManager::CreateVisual`）。现改为**原地更新 `Material` 组件**，
  headless 与 GUI 都稳定。改动在
  `src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_plugins/plugins/light_bar_controller/LightBarController.cc`，
  需要 `colcon build --packages-select rmoss_gz_plugins`。
* 如果 `colcon build --symlink-install` 对某个 Python 包报 `error: option --editable not
  recognized`（本机 2026-11-21 之后 `sdformat_tools` 就中过这个），删掉该包的
  `build/<pkg>` 和 `install/<pkg>` 再 `colcon build --packages-select <pkg>`（不加
  `--symlink-install`）即可；否则 `spawn_robots` 会报 `ModuleNotFoundError: sdformat_tools`。
* **底盘反馈和执行指令的坐标系**：Gazebo `components::LinearVelocity` 已是**车体系**，
  目标 `ChassisCmd.VELOCITY` 也是车体系，因此 PID 直接比较；重复逆旋转会在 yaw≈π 时产生正反馈。
  `ChassisController` 的 VELOCITY 分支也直接传递速度，不再按云台角额外旋转。
  NeuPAN 的 Cartesian omni 输出是**世界系** vx/vy，仅桥接下发前按 `-yaw` 转成车体系一次。
  改动后需要 `colcon build --packages-select rmoss_gz_plugins rmoss_gz_base --symlink-install`。
* **Livox 被云台挡住**：原安装位置导致前方 ±45° 无原始回波；提高到 chassis z=0.40 m 后，同挡板静止 A/B 的原始挡板回波由 0 变为 156 点。修改在 NeuPAN 仓库之外的 `src/fzsd2026_robot_description/resource/xmacro/fzsd2026_sentry_robot.sdf.xmacro`，启动时需使用修改后的机器人描述。
* **建图仅生成红车**：`src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/launch/spawn_robots.launch.py` 新增可选 `NEUPAN_SPAWN_ROBOTS` 过滤；`run_mapping.sh` 会设置它，避免将停放蓝车写入静态地图。未设置时保留原始生成列表。
* 车头朝向：加了 `align_yaw`（车头对准行进方向，默认 **关**）。打开后普通场景更“像开车”，
  但在两块板之间的窄缝里会和避障互相打架（实测能到 31 s 或干脆绕丢），所以默认关，
  需要“看起来自然”时在网页上临时开。
* `run_sim.sh` 已把 `IGN_GAZEBO_RESOURCE_PATH` 补齐到 `fzsd2026_robot_description` 的
  `resource/models`，否则 `spawn_robots` 找不到 `model://rplidar_a2/...`。

## 12. 文件清单

| 文件 | 说明 |
| --- | --- |
| `neupan_ros2_bridge.py` | ROS 2 桥接节点（核心） |
| `bridge_params.yaml` | 桥接节点参数 |
| `planner.yaml` | NeuPAN 配置（3D 盒模型、DUNE 权重、代价参数） |
| `env.yaml` / `run_demo*.py` | irsim 演示 |
| `global_planner.py` | 静态地图 A*（可选） |
| `test_sim_twitch.py` | “两块板之间穿梭/原地抽搐”回归测试 |
| `web/spawn_wall.py` | 在仿真里摆一面可调的墙（做宽障碍实验） |
| `web/map_builder.py` | SLAM-lite：把 `/neupan_obstacles` 累积成栅格地图，发布/保存 |
| `map/rmul_2025_slam.*` | 扫出来的场地地图（可直接 `--gmap` 使用） |
| `web/bench.sh` / `web/analyse_run.py` | 换参数跑一轮 + 从 rosbag 统计轨迹质量 |
| `local_grid.py` | 滚动占据栅格 + A*（卡死绕行方向评估 / 实验参考路径） |
| `run_sim.sh` / `stop_sim.sh` | 一键启动 / 关闭 |
| `run_mapping.sh` / `run_nav.sh` | 建图 / 导航独立入口 |
| `autonomous_mapper.py` / `mapping_planner.yaml` | 在线前沿探索与建图速度配置 |
| `check_arena.sh` / `test_sim_arena.py` / `test_sim_mapping.py` | 整图几何验收与建图流程验收 |
| `check_all.sh` | 四个验收场景（含网页端）一键复跑 |
| `test_sim_goal.py` / `test_sim_dynamic.py` | 仿真验收脚本 |
| `web/web_server.py` | 网页端后端（ROS 话题 ⇄ JSON/SSE/HTTP） |
| `web/static/index.html` | 网页端前端（Canvas 俯视图 + 3D 视图，自包含） |
| `run_web.sh` | 只启动网页端 |
| `neupan.rviz` / `mapping.rviz` / `img/` | 导航/建图 RViz 配置（`map` 坐标系）及截图 |
| `/neupan_guide` | 当前引导点（PoseStamped），网页上画成蓝色虚线箭头 |
| `model/` | DUNE 训练权重与训练记录 |
