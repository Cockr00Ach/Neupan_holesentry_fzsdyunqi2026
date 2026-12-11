# fzsd2026 · 最近改动说明

> 第 1–11 节为 2026-11-18 → 2026-11-30 的历史记录；第 12 节为 2026-12-01 的工作区续改。
> 历史“全部改动已推送”仅指当时的 24 个提交，本轮修改尚未提交。
> 仓库：https://github.com/Cockr00Ach/Neupan_holesentry_fzsdyunqi2026

一句话概括：**把 NeuPAN 从"2D 多边形机器人 + 2D 点云"扩展成"3D 盒模型 + 3D 点云"，
接进 Gazebo 仿真跑通闭环，补上网页端（RViz 搬浏览器）与 SLAM 栅格地图，加了 21 个运行时可调参数，
并修掉 4 个真 bug + 1 个上游 bug，把控制环从 12 Hz 拉回 40 Hz、仿真实时率从 0.68 拉到 1.0。**

---

## 1. NeuPAN 核心：2D → 3D 盒模型

哨兵车体近似 0.6 × 0.5 × 0.5 m 的盒子，所以规划器的几何从"平面多边形"换成"3D 盒"：

| 文件 | 改动 |
| --- | --- |
| `neupan/robot/robot.py` | 新增 `height` / `z_robot`；给了 `height` 就用盒模型（`G` 是 6×3 半空间，±x/±y/±z） |
| `neupan/util/__init__.py` | 新增 `gen_inequal_from_box()`、`get_transform_3d()` |
| `neupan/blocks/pan.py` | 点流变换按 `G.shape[1]` 分 2D/3D：3D 时绕 z 旋转、平移带 `z_robot`（得到以盒中心为原点的点云） |
| `neupan/blocks/dune.py`、`obs_point_net.py` | 网络输入维度跟随几何（3D 时是 3），不再写死 2 |
| `neupan/blocks/nrmp.py` | `fa` 取 `lam[:2]`（平面状态无 z 自由度）；`fb` 在 3D 时减 `lam_z · z_robot` |
| `neupan/blocks/dune_train.py` | 3 维数据生成、3×3 旋转、断点续训（`resume_checkpoint`/`start_epoch`，学习率按 epoch 对齐）、`train.model_path` 显式输出目录（续训写回 checkpoint 目录，不再新建 `xxx_1`） |
| `neupan/neupan.py` | `scan_to_point` 对 3D 机器人自动把 2D 扫描抬到 `scan_height`（默认 `z_robot`）；`scan_to_point_velocity` 修正传感器外参变换方向；`init_from_yaml` 允许 `dune_checkpoint` 相对配置文件目录解析 |

训练好的权重随仓库提供：`example/fzsd2026/model/fzsd2026_sentry_3d/model_2000.pth`（6×3 盒模型）。

**坐标系约定（重要）**：送入规划器的障碍点 `z` 以**地面为 0**，`z_robot` 是盒中心离地高度；
桥接节点负责把雷达点换算到这个"地面系"（`z_ground = lidar_height + z_lidar`）。

---

## 2. ROS 2 桥接节点 `example/fzsd2026/neupan_ros2_bridge.py`

```
雷达 /livox/lidar + 里程计  →  地面系点云（滤地面/滤自车）
   → 参考路径（栅格 A* 的"引导窗口"）
   → NeuPAN 3D 盒模型（0.1 s 步长，40 Hz 下发）
   → /<robot>/robot_base/chassis_cmd
   → Gazebo 麦轮底盘
```

* **传感器**：`sensor_msgs_py` 解 PointCloud2（本机 ROS 没有 `sensor_msgs.point_cloud2`，旧代码 import 就挂），
  再改成**直接从 raw buffer 用 numpy 解**（12k 点时省掉近半个核）；雷达离地高度默认 0.44 m，也可用点云自动标定。
* **坐标系**（踩过坑，见第 5 节）：NeuPAN 的 omni 模型在世界系积分，动作是**世界系速度**，
  下发前按 `-yaw` 转成**车体系**；TF 发布 `map→odom→base_footprint`，并把机器人命名空间里的 TF
  中继到 `/tf`（`tf_static` 用 `TRANSIENT_LOCAL`，否则收不到）。仿真里桥接带 `use_sim_time:=true`，
  时间戳和 Gazebo 传感器一致（RViz 不再丢点云）。
* **安全与恢复**：`collision_threshold` 触发停车；"指令在动但位移≈0 / 指令方向频繁反转"判为无进展，
  恢复链是 `倒车脱困 → 侧向脱困 → 带净空重规划 → 重新锚定 → 安全停车`；终点前 1.5 m 用
  ≤0.55 m/s 的阻尼趋近，避免冲过目标。`control_loop` 外面包了 try/except —— 单周期异常只记日志+停车，
  **不会再让节点死掉**。
* **21 个运行时可调参数**：核心 6 个（`q_s`、`p_u`、`eta`、`d_max`、`d_min`、`ref_speed`）+
  高级 15 个（`max_linear`、`max_angular`、`collision_threshold`、`goal_tolerance`、`local_inflation`、
  `slowdown_distance`、`min_ref_speed`、`replan_interval`、`max_path_deviation`、`speed_adapt`、
  `align_yaw`、`align_yaw_gain`、`guidance_mode`、`guide_lookahead`、`guide_window`…），
  网页上拖动即生效，「恢复默认」一键回到 yaml。

---

## 3. 参考路径 = 引导，不是铁轨

| 机制 | 说明 |
| --- | --- |
| **净空约束 A\*** | 滚动占据栅格按 `local_inflation`（默认 0.45 m）膨胀，**比车宽还窄的缝不会进参考路径**；输出再做 Chaikin 平滑 |
| **引导窗口** | 参考只取车前 `guide_window` 米（默认 7 m），更远的不进参考；车往前走窗口自动前滑 —— 全局只"指方向"，实时避障永远有最终决定权 |
| **抗抖动** | 与当前参考同方向的重规划直接忽略；机器人 0.8 m 内的路径点不参与"被挡"判断（这两个 bug 修完后 C 场景从 11.3 s 回到 6 s） |
| **VFH 贪心引导（可选）** | 72 个方向量"能走多远"，按 `朝目标 + 净空 + 朝向连续` 加权取最大，典型"非最优但最合适"的实时算法。**实测不适合 NeuPAN**（跟踪型 MPC 被短参考反复重对准：两块板之间 80 次反向、26 个抽搐窗口），所以默认关闭，保留为可切换选项 |

实测（同一份代码）：

| 场景 | 结果 |
| --- | --- |
| `(5,0) → (-3,-2)` | 5–8 s（偶发 19 s），轨迹 8.8 m ≈ 1.07× 直线，0 抽搐窗口 |
| 两块板之间 `(3.66,-2.02) → (-3.64,2.02)` | 13.2 s，12.8 m（1.54×），0 抽搐窗口 |
| 去掉窗口（整条 A\* 路线） | 退化到 15–23 m |
| 试过的反例 | 3 次 Chaikin + 0.4 m 间隔 + `ref_speed=1.7` → 15/22/30 s（更差，已回退） |

---

## 4. 网页端：把 RViz 搬进浏览器

![网页端](img/web_ui.png)

`web/web_server.py`（rclpy 节点 + Flask，SSE 推流）+ `web/static/index.html`（自包含 Canvas，无 CDN/无构建）：

* 主画布：障碍点云（按高度着色）、DUNE/NRMP 点、参考/优化轨迹、A\* 路径、**引导方向（蓝色虚线）**、
  机器人盒模型 + 速度箭头、目标点；等轴测 3D 视图显示高度维；
* 右侧：**21 个参数滑条**（核心 + 高级，含恢复默认）、图层开关、**保存地图 / 加载为全局图**、事件日志；
* 交互：滚轮缩放、拖拽平移、`目标模式`(G) 点地图发目标、`跟随`(F)、`急停`(S)；
* 接口：`GET /api/state`、`GET /api/stream`(SSE)、`POST /api/goal`、`POST /api/stop`、
  `GET|POST /api/params`、`GET /api/map`、`POST /api/map/save|load`、`GET /api/health`；
* 数据频率：状态 20 Hz、点云 12 Hz、轨迹/标记 15 Hz、SSE ~26 Hz，单帧 ~5.5 KB；页面用
  `requestAnimationFrame` 合并绘制 + 按高度分桶批量画点；4 s 无帧自动重连（带"数据 x.x s 前"提示）。

---

## 5. 排查记录：4 个真 bug + 1 个上游 bug

| # | 现象 | 根因 | 修法 |
| --- | --- | --- | --- |
| 1 | 无界面启动仿真时 Gazebo 段错误 | `LightBarController` 应用灯光颜色时**删除并重建** `light_bar_visual`，Sensors 渲染线程并发重建同名 visual（`SceneManager::CreateVisual` 崩） | 改成**原地更新 `Material` 组件** |
| 2 | 车"乱走"：yaw≈0 正常，蓝车自走/翻倒 | **2026-11-30 更正：**Gazebo `LinearVelocity` 已是车体系；重复逆旋转会在 yaw≈π 时使阻尼变成正反馈。执行端还按云台角重复旋转 VELOCITY 指令 | 反馈直接进入 PID，VELOCITY 按车体系契约直接执行；NeuPAN 世界系速度仅在 ROS 桥接下发前转车体系一次。见第 12 节 |
| 3 | "规划很烂 + 卡"：机器人冻结、页面不刷新 | `_recover()` 调用了一个已被删除的方法 → `AttributeError` **把节点打死**；另外 `_reference_blocked()` 每控制周期对 80 个路径点各做一次 400×400 距离变换（每次 ~4 ms，合计 ~300 ms/周期）→ 控制环实际只有 ~12 Hz | 恢复链重写 + `control_loop` try/except；膨胀图按 (半径, 栅格版本) **缓存** + 一次向量化 `free_mask()`（4 Hz） |
| 4 | 参考路径频繁"被挡"→ 重规划抖动 → 绕远 | 路径起点就在机器人旁边，附近观测点让路径永远"被挡"；新规划与旧规划同向时也替换 | 0.8 m 内不参与判断 + 同向不替换 |
| 5 | 网页上调 `q_s` 无效 | 上游 `nrmp.update_adjust_parameters_value()` 在 `q_s` 为标量时 `value` 未赋值（`UnboundLocalError`） | 标量分支补 `value = q_s_value` |

修正后的量化变化：控制环 12 Hz → **40 Hz**；仿真实时率 0.68 → **1.0**（配合 `--nav-only` 不带 1080p 相机）；
桥接 CPU ~120% → **<40%**；单目标场景 16 s/2.3×/2 抽搐 → **5.4 s/1.07×/0**。

---

## 6. SLAM 栅格地图

`web/map_builder.py`：订阅桥接已滤好的障碍点云 + 里程计，**射线投射 free-space carving + log-odds 累积**，
发布标准 `nav_msgs/OccupancyGrid`（0.05 m，480×480），可存成 map_server 的 `pgm/yaml`，也能**运行时加载**
（`/neupan_set_map`，网页「加载为全局图」按钮，不用重启）：

```bash
./run_sim.sh --slam --web --nav-only     # 边跑边建图，网页上实时出现
# 网页：保存地图 → 加载为全局图；或
./run_sim.sh --gmap map/rmul_2025_slam.yaml
```

实测：5 个位姿扫一遍 → 1421 个占据格、墙体连续；图上 A\* `(-3,-2)→(4.5,2.5)` 得到 9.85 m；
`--gmap` 后 `(-5,3)→(4.5,2.5)` 走 `global A* (map)` 的 30 点路线、约 13 s 到点。

---

## 7. 仿真与工具链

* **Gazebo 与 RViz 两端都可用**：`--rviz`（`map` 坐标系，点云/轨迹/DUNE 点正常）、
  `--gui`（在无界面 server 之外再开一个查看器，雷达仍 10 Hz）；原生的
  `bringup_sim.launch.py` + nav2（`nav.sh`）链路未改动。
* **性能**：`--nav-only` 生成机器人时去掉 1080p 相机（这是最大的单点开销：渲染+图像桥接约占 1.5 核，
  实时率从 0.68 回到 1.0）。
* **脚本**：`run_sim.sh`（`--web/--slam/--gmap/--nav-only/--gui/--rviz/--wait/--planner-config`）、
  `run_web.sh`、`stop_sim.sh`、`check_all.sh`（四场景验收）、`test_sim_goal/dynamic/twitch.py`、
  `web/bench.sh` + `web/analyse_run.py`（换参数跑一轮并从 rosbag 统计轨迹质量）、`web/spawn_wall.py`（摆墙做实验）、
  `push_github.sh`（把整个工作区同步并推送到 GitHub，自动排除 build/install/log、录制数据、先验点云）。

---

## 8. 验收结果（`check_all.sh`）

| 场景 | 结果 |
| --- | --- |
| A 启动路线（planner.yaml 的 waypoints） | 到点 0.11–0.12 m |
| B 动态绕障（障碍车停在路径上） | 14–21 s 到点，最小中心距 0.6–1.8 m，无碰撞 |
| C 单目标跨场 | 5–19 s 到点并停住（速度 0.000 m/s） |
| D 网页端收发 | `/api/goal` → driving；`/api/stop` → idle |

---

## 9. 已知问题 / 下一步

1. **C 场景用时波动（5–19 s）**：A\* 在"只看到部分点云"时选出的路线不同 → 建议下一步做
   **"路线冻结 + 近端窗口"**：第一次看够点云后冻结整条路线，之后只用车前一小段滚动替换，
   波动会消失，同时保留实时优先。
2. **VFH 短段引导**不适合跟踪型 MPC（数据见第 3 节），保留为可选模式。
3. **目标落在窄死角**（如两块板之间的死胡同）仍会安全停车并报 `stuck`，不会硬挤。
4. **未上实车验证**：地面系（雷达离地高度）、里程计坐标系、底盘角速度需要按实车重新标定；
   桥接的 `publish_tf` / `relay_robot_tf` 也要和实车的定位栈对齐（否则会和 map→odom 冲突）。
5. 那篇微信公众号文章因验证码没能读到，若要按它的算法实现，需要提供算法名或核心思路。

---

## 10. 2026-11-29 追加修改（本轮）

### 修掉的 bug
- **`initial_path_callback` 里混入了一段 `_update_reference_path` 的代码**：引用了未定义的
  `force` / `reason` / `source`。任何 `/initial_path` 消息都会触发 `NameError`。已删除这段
  误粘贴的代码（`_same_direction` 判断只保留在 `_update_reference_path` 里）。
- **`test_sim_goal.py` 的到达判定过于乐观**：原来只要某一帧“距离 < 容差且速度 < 0.05”就
  判到点；机器人可能正低速穿过容差圈，3 s 后仍在跑（实测 0.368 / 1.167 m/s）。现在要求
  在容差内低速**持续 0.5 s** 才判到点。

### 新增的恢复逻辑
- **近零指令停滞恢复**：参考路径结束/失效时，NeuPAN 可能输出接近 0 的速度而车离目标还很远，
  原 `_check_progress` 只检测“指令 > 0.2 m/s 但不走”，这种情况不会触发。现在增加
  “指令 < 0.12 m/s 且 2 s 内位移 < 5 cm、离目标 > max(1 m, 2×容差)”的 `stalled` 恢复，
  会走 `_recover` 的倒退/侧向/重规划链。
- **终点前 1.5 m 限速**：规划器可能在离目标 0.2 m 时仍以 1.2 m/s 到达参考路径末端，
  立即停车会让底盘惯性滑出容差圈（实测测试因此判“未到点”）。现在最后 1.5 m 按
  `min(0.55, max(0.15, 0.9×距离))` 限速，到点判定和停车都稳定了。

### 路线冻结（实验，默认关闭）
- 新增 `freeze_route` / `freeze_window` / `freeze_min_clouds`：第一次拿到足够点云的 A*
  路线后冻结整条路线，之后每个重规划周期只用车前 `freeze_window` 米的实时 A* 段替换
  近端窗口；持续 0.8 s 的阻塞会解冻并重规划。
- 冻结策略改为**保守确认**：只有连续两次 A* 的朝向（2 m 处）、终点（<0.75 m）和长度
  （<max(1.5 m, 25%)）都接近时才冻结；任何一次不一致都会清零确认计数。这样不会用第一帧
  部分点云选出的坏绕行路线把整条路锁死。
- 实测（本机，`rmul_2025`）：
  * **C 单目标**：早期“首次即冻结”3 次 `7.8 / 8.1 / 9.9 s`；保守确认版 3 次
    `10.3 / 14.8 / 24.2 s`（仍有波动，但都到点并停住）；
  * **B 动态绕障**：保守确认版 `16.0 s`、最小中心距 `3.19 m`；早期实现曾退化到 `70.3 s`，
    因此**默认关闭**，保留为实验开关；
  * **freeze off 基线**（含本轮 stall 修复）：C 三次 `9.0 / 21.6 / 9.1 s`，动态 `16.8 s`。
- `bridge_params.yaml` 与代码默认均为 `freeze_route: false`；评估时用
  `-p freeze_route:=true -p freeze_window:=4.0`。

### 配置/文档对齐
- `guidance_mode` 的**代码默认值从 `true` 改为 `false`**，与 README、`bridge_params.yaml`
  一致（VFH 短段引导不适合跟踪型 MPC，只保留为可选模式）。
- README 修正 `use_local_planner` 默认值（实际为 `true`，滚动栅格 A* 引导窗口）。
- 删除 README 中对已删除文件 `build_map_from_lidar.py` 的引用，改为
  `./run_sim.sh --slam --web --nav-only` + `web/map_builder.py` 的建图流程。

### 验证
- `python3 -m py_compile neupan_ros2_bridge.py test_sim_goal.py` 通过；
  `pyflakes` 只剩 3 个未使用 import。
- `python3 example/fzsd2026/smoke_test_irsim.py` 通过（600 步内到点，最近障碍 0.396 m）。
- `python3 local_grid.py` 自检通过（绕墙 13.33 m）。
- 仿真：C 三次全过（含停车检查）、B 动态绕障 PASS（最小中心距 1.84–4.13 m）。
  本机当前 `load average` 8+，C 的墙钟时间波动较大（16.3 / 37.1 / 28.4 s），
  但功能判定（到点 + 停住）全部通过；建议在空载机器上用 `--nav-only` 复测时间。

---

## 11. 2026-11-30 大场景 / 动态蓝车（历史 checkpoint）

> 本节保留接手时的问题与方案；其中坐标系、横向死区和 kinematic 结论已由第 12 节修正。

大场地和红车主链路已经调到一个可用 checkpoint，蓝车动态障碍仍未稳定，后续方案/未解问题/改不动的内容统一写在
[TUNING_NOTES.md](TUNING_NOTES.md)。摘要：

- **红车（已验证）**：`big_arena` 40×30 m + `map/big_arena.pgm` 全局 A\*；红车 `(-15,0) → (10,0)`
  直线段实测 `y≈0`、`yaw≈0`、`v≈1.7–1.8 m/s`、`min_dist≈2.2 m`，无线段末减速/摆头。
  关键修复：段末不再误用 0.55 m/s 的 `_final_approach`；`startup_goal` 移到 early-return 之前；
  P-only PID（100/200/50）；`lateral_deadband=1.0`；`follow_yaw=false`；低障碍仿真 FOV 放宽。
- **蓝车（未解决）**：`auto_explorer.py` 会翻车；“蓝车 NeuPAN bridge + goal feeder”会翻车/贴墙。
  新增 `blue_patrol.py`（kinematic 平移）作为稳定演示备选，`--scene big_dynamic` 已切到
  `EXPLORE_MODE=patrol`，但**尚未运行验证**。
- **未解问题**：红车横向指令与实际 y 脱节（死区是绕法）；全局路径起点偶发 stale；蓝车 bridge 间歇
  `points=0`；蓝车 goal/odom 与半场对应关系；蓝车翻车的物理机制；仿真 FOV 放宽不等于实车低障碍可感知。
- **暂不解决/改不动**：蓝车自主探索稳定性；红车“直线不摆”与“横向动态避障”同时满足；NeuPAN
  横向抖动根因；实车低矮障碍感知；推送（缺 `GITHUB_TOKEN`）。
- 推荐先冻结红车参数，再在 **kinematic patrol** 和“单蓝车隔离调试”之间二选一，不要同时改红/蓝。


---

## 12. 2026-12-01：坐标系与感知根因修复，PGM 约束及双模式

### 修复直接影响运动与感知的根因

- **全向控制改为 Cartesian vx/vy**：`planner.yaml` 显式设置 `omni_control: cartesian`，线性预测、参考速度与速度模长约束一致；保留默认 polar 行为供其它调用兼容。取消 1.0 m/s 横向死区，让侧向避障可以实际执行。
- **两处重复坐标旋转**：Gazebo `components::LinearVelocity` 已是车体系，`MecanumDrive2.cc` 直接送入 PID，避免 yaw≈π 时形成正反馈；`chassis_controller.cpp` 的 VELOCITY/cmd_vel 分支直接传递车体系速度。世界系速度只在 NeuPAN 桥接下发前旋转一次。里程计同时改为发布实际 z 和完整四元数，验收可检测翻车。
- **Livox 云台自遮挡**：机器人描述中雷达安装 z 从 0.30 提高到 0.40 m。同车位、同挡板 A/B 中，前方 ±45° 有效原始点由 0 增至 1275，挡板原始点由 0 增至 156。地面过滤改为 0.10 m，去除约 6–7 cm 的 GPU 地面回波带；雷达高度默认自动估计。
- **近墙参考耗尽**：剩余参考不足 3 m 且参考终点尚未到真实目标时提前刷新；滚动窗口刷新保留 Cartesian 热启动，绕行选边改变则重置旧预测。到点收尾按实际目标距离与制动速度处理，消除每段固定降到 0.55 m/s 的停顿。
- **蓝车目标可靠送达**：目标发送等待状态确认，发现阶段丢失则重试；蓝车使用物理底盘和 NeuPAN，`big_dynamic` 不再默认 kinematic 平移。

### PGM 知道静态障碍，NeuPAN 负责实时轨迹

`GlobalPlanner` 使用净空代价、禁止对角穿角，拉直与圆角后重新检查碰撞；PGM 未知像素保持阻塞，障碍内、未知区和地图外目标明确拒绝。全局路线缓存并只交付前方 7 m 参考，附近 PGM 边界点补充实时雷达输入；DUNE 从预测车体附近选点，降低抽稀漏掉近角的风险。

滤波后的指令还要满足 PGM 制动距离约束：只削减朝已知障碍靠近的危险分量，保留切向和远离运动。持续挡路的未入图障碍用实时点云生成短段选边参考，再接回原路线。碰撞优化、侧移及实际绕行由 NeuPAN 完成，控制不读取其它车辆真值位姿。实时云中距离 PGM 占据区超过 0.20 m 的低障碍点，经 0.12 m XY 体素去重后增加八方向虚拟边缘；独立 `unknown_obstacle_padding=0.45 m` 表示感知/运动余量，不扩大已知静态墙体。

后续静态回归发现绕停放蓝车时会挤向 `box_12`：旧静态约束额外余量仅 0.08 m，观测净空降至 0.247 m，停车后漂移到约 0.236 m；没有接触，但未满足 0.25 m 的新验收线。只增加余量或只在规划时增加点云膨胀仍会卡住。现将 `map_guard_margin` 独立设为 **0.30 m**，并统一三个环节：膨胀后的实时点用于堵塞触发和局部规划；`fused_distance()` 生成临时融合距离场；缓存路线的接回线也必须通过该场检查，全部接回失败时不再默认拼接。局部接回点先尝试前方 5 m，失败再尝试 8 m。绕行选边改变时重置旧 MPC 预测，仅滚动窗口延续热启动。

独立几何审计 `physics_audit.*` 确认 25 个真实机器人碰撞体均包含在验收用 0.6×0.5 m 盒内，PGM 与 `box_12` 的边界误差约 2.9 cm，没有明显地图配准错误。

### 建图与导航分开

- `./run_mapping.sh --auto --rviz` → `/mapping`：不加载 PGM，仅生成红车；在线射线融合、可达前沿选择、NeuPAN 驾驶，提供暂停、手动接管、恢复、停止与保存。
- `./run_nav.sh --map map/generated/big_arena_mapping_latest.yaml --rviz` → `/nav`：使用指定 PGM 全局约束，保留目标、路线、地图选择与调参。
- 保存到 `map/generated/` 的新名称，等待 PGM/YAML 实际输出后确认成功；拒绝重名覆盖。加载是否生效由桥接状态 `global_map` 确认。
- 外部参考路径刷新会重置旧停滞计时器；前沿选择器负责重新规划，桥接不再自行插入侧向改线，取消也清除脱困状态。
- RViz 按模式选择 `mapping.rviz` / `neupan.rviz`，使用仿真时间；在线 `/neupan_map` 与静态 `/neupan_global_map` 均为 Reliable + Transient Local，支持晚启动订阅。

### 已完成的验收及证据

本轮碰撞判定基于实际 SDF 和旋转车体轮廓，不用 DUNE 距离充当真值；到点还要持续低速停车。

当前实现使用 0.45 m 未入图障碍余量与 0.30 m 静态 guard 额外余量，并统一膨胀触发、融合路线接回和换侧热启动规则，完成以下静态复测：

| 当前静态批次 | 到点/停车 | 路程 | 仿真时间 | 最小静态净空 | 各段巡航速度 |
| --- | --- | --- | --- | --- | --- |
| 全图 coverage | 12/12 | 316.28 m | 210.68 s | 0.563 m | 1.63–1.94 m/s |
| 近墙 walls | 6/6 | 205.41 m | 139.20 s | 0.552 m | 1.43–1.88 m/s |
| 未入图挡板 | 2/2 | 63.84 m | 42.56 s | 1.005 m | 1.73–1.80 m/s |

共 **20/20 段、585.53 m / 392.44 仿真秒**，零几何碰撞、零指令反转和侧翻。整图车间净空至少 1.020 m，第二段瓶颈用 10.12 s 到达，静态/车间净空 1.030 m / 1.034 m。静态 guard 三组累计介入 4 / 6 / 0 次；证据为当前目录 `coverage.*`、`walls.*`、`unmapped.*`。旧 583.35 m 数据仅作为 `static_before_padding/` 历史记录，失败迭代和参数见 [TUNING_NOTES.md 第 9–11 节](TUNING_NOTES.md#9-本轮继续修改pgm-约束与-neupan-实时避障)。最终五组统一回归 **117 项全部通过（30.27 s）**：全向控制 9、PGM 约束 63、桥接交接 13、前沿探索 19、建图融合 13，见 `unit_tests_final.log`。IRsim 第 76 步到点、最近障碍 0.599 m、无 stop，见 `irsim_final.log`。

最终实现的双物理蓝车六段 **6/6 到达并停车**：红车 **205.43 m / 139.11 仿真秒**，最小车间几何净空 **0.634 m**、静态净空 **0.519 m**，各段巡航 **1.75–1.94 m/s**，零指令反转、零侧翻。两台蓝车由各自 NeuPAN 和真实物理底盘驾驶，分别行驶 **109.590 m / 108.190 m**，各自最小静态净空 **0.567 m / 0.586 m**，蓝车间净空 **6.303 m**。本批次同时运行 Gazebo GUI、RViz 与三个 NeuPAN 控制器，求解 p95 **62.9–73.4 ms**，不能将请求频率 20 Hz 当成该负载下的实际稳定频率。证据为 `dynamic.json/.csv/.peers.csv`。

当前静态与动态合计 **26/26 段、790.96 m / 531.55 仿真秒**，零几何碰撞。早期 0.104 m 交会在 `dynamic_before_padding/`，窄隙修复前 207.47 m / 0.562 m 阶段记录在 `dynamic_padding_only/`，分别保留历史。

自主建图过程验收通过 `mapping.json`：探索 50 m、25 个前沿目标、已知面积增加 674.17 m²；暂停、手动接管、恢复、停止及保存均通过。全流程 54.25 m / 135.11 仿真秒，27 个目标，已知面积最终 770.123 m²（64.177%），最小几何净空 0.414 m、巡航 0.74 m/s，零指令反转、零侧翻。`map/generated/mapping_validation_d2be6c0a.yaml/.pgm` 已实际生成；未宣称整图建图完成。最终实现显式加载该保存地图后，三段导航也全部到达并停车：共 **50.10 m / 35.14 仿真秒**，最小静态净空 **0.693 m**、车间净空 **8.321 m**，各段巡航 **1.57–1.82 m/s**，求解 p95 **63.2–65.2 ms**；静态 guard 介入 14 次，零指令反转、零侧翻。证据为 `generated_map_navigation.json/.csv/.png`。

当前静态、动态及生成地图导航合计 **29/29 段、841.06 m / 566.69 仿真秒**，零几何碰撞、零指令反转、零侧翻；建图 54.25 m 流程另记。旧保存地图导航 50.03 m / 0.590 m 记录在 `generated_map_before_guard30/`。

RViz 已运行，ROS 地图/点云/轨迹/TF 链路正常；导航地图的晚加入订阅者 0.059 s 收到 480000 格，和保存图逐格一致，仿真时间、TF 与 QoS 正确。报告末尾发生切场，因此不把该频率快照当稳态证据；最终动态报告见 `rviz_dynamic_final.*`：晚加入约 0.070 s 收到 480000 格 PGM 且逐格一致，时钟未重置，全部输入链路检查均通过。RViz 默认关闭原始 Livox 和 2D LaserScan，使用 map 帧 NeuPAN Obstacles 显示及时间同步，避免原始传感器跨切场缓存干扰。原生窗口未目视确认，初次 indexed-map shader 链接报错与上游 [RViz issue #463](https://github.com/ros2/rviz/issues/463) 记录一致，原生视觉显示暂不标为通过。

### 仿真工作区外的依赖修改

仅复制 NeuPAN 仓库无法复现这轮修复，还需保留以下工作区源文件：

- `src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_plugins/plugins/mecanum_drive2/MecanumDrive2.cc`
- `src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_base/src/chassis_controller.cpp`
- `src/fzsd2026_robot_description/resource/xmacro/fzsd2026_sentry_robot.sdf.xmacro`
- `src/fzsd2026_gazebo_simulator/rmu_gazebo_simulator/launch/spawn_robots.launch.py`（可选生成列表，建图只生成红车）

在 `~/fzsd2026` 执行 `colcon build --packages-select rmoss_gz_plugins rmoss_gz_base --symlink-install`，重新 source `install/setup.bash` 并重启仿真/底盘进程；机器人描述与 launch 也必须解析到修改后的资源。完整复现命令见 TUNING_NOTES。


## 实车反馈：2026-12-04

统一偏置/倾斜安装的纯几何处理，恢复旧 description 的车体平移参考，Point-LIO 输入与建图/避障分别剔除自体点；现有 bridge 内增加局部地面拟合和地图多帧确认。Gazebo 安装及真实FOV由同一可配置文件驱动，默认与实车URDF一致。未新增产品ROS节点。实车漂移根因与重定位暂缓，增加异常输入停车保护；详情和限制见 ../../docs/FIELD_FIXES_20261204.md。


## 正式 Twist 输出：2026-12-04

按用户最终通信约定，run_robot 通过 twist_output.py 向 /red_standard_robot1/cmd_vel 发布标准 geometry_msgs/msg/Twist，默认50Hz；对方只需标准 geometry_msgs 即可订阅。模式自定义消息保留内部，不启动串口。显式可靠/volatile/depth1 QoS、固定频率、传感器和命令看门狗、正常退出零速已在ROS domain48验证。velocity_preview.py保留为预览兼容入口。

## 云台参考与自身过滤修正（2026-12-07）

恢复 fzsd2025 的云台侧置 MID360 安装，生产使用地面中心的 gimbal_navigation_base；共享全 yaw 自身过滤、原始 gyro/LIO 一致性门禁、保护停车重规划和路径拐角检查。网页增加独立仿真底盘轴，修复速度箭头坐标。tj_vision 不修改，200Hz Twist 接口保持。完整实现、验证边界及复现见 [云台导航修正](../docs/GIMBAL_NAVIGATION_20261207.md)。


## 现场分支整合、漂移保护与盲区仿真（2026-12-09）

合入 yuguo255-cmd 的 a93f6a2：地面校准外参、最终60×60cm外廓、10cm障碍阈值、地形地面过滤、MID360质量标签与近车确认、三组实车地图、界面修复及现场证据。保留现场两项运动门禁关闭状态，不修改 tj_vision。证据归属及整合清单见 [现场整合](../docs/FIELD_INTEGRATION_20261209.md)。

从导入的逐消息JSON与内核日志重算，两次网络断流约5.7秒，恢复出现异常帧时间，原生LIO随即发散。驱动在时间窄化前拒绝跨间断帧；Point-LIO与适配器锁定时间故障，停止新位姿，状态写入网页和录包。正常帧不能自动解锁，须修复链路、重启并对齐地图。原始bag未提供，不声称原包回放，见 [漂移追查](../docs/DRIFT_RECOVERY_20261209.md)。

新增 `--field` 使用当前实车安装/外廓/FOV与0.6m/s配置。实际Gazebo左右低障碍对照验证近右盲区，排除雷达自身显示壳体的假遮挡，保留车身和场景遮挡。PGM参考优先宽净空，瓶颈逐级放松到硬半径，平滑和重接同样检查净空；修复密集参考点选择过早退出造成的跟踪滞后。进一步追到高频点云同步重处理挤占位姿/控制回调，造成约0.9秒一次的点云超时停车；新增最新帧有界调度和源时间年龄诊断，仍保留超时停车。验证与限制见 [实车安装仿真](../docs/FIELD_SIMULATION_20261209.md)。


## 常规仿真入口点云话题（2026-12-11）

修复 `--field` 常规启动时沿用实车 `/robot/lidar/points` 的问题。云台仿真入口现在同时指定 Gazebo 原始点云 `/$ROBOT/livox/lidar`，与仿真位姿及速度参考匹配；此前独立验证脚本已显式指定该话题，常规入口遗漏了它。现场配置及实车话题保持原值。RViz/网页运行中确认点云、3D场景和运动恢复。

## 跟头、窄通道、规划响应与原始bag（2026-12-11）

全局搜索改为已有SciPy编译实现，单次软净空代价替代多次硬净空搜索，通道中心保留可行路线；补齐栅格整格碰撞余量，修复仿真PGM多占相邻格的问题。已知PGM窄路按实际净空调整MPC软距离与限速。新增仿真 `--follow-travel --speed 1.2`，云台/底盘同向行进、窄口摆正、提前制动；修复Gazebo减速时旧积分推力残留。实车速度上限仍为.6m/s，控制请求10Hz、输出Twist200Hz，tj_vision不改。

网页区分圆头指令、橙色位移估计、云台前向和红色预测轨迹，增加偏角、路径耗时及局部净空诊断。原始三段实车bag只读核对，确认约5.7秒中断及CustomMsg点时间回绕；增加仅原始传感器的隔离回放和多场景Gazebo复现脚本。结果及尚未完成的实车项目见 [12-11完整记录](../docs/NAVIGATION_REFINEMENT_20261211.md)。
