# fzsd2026 · 最近改动说明

> 时间范围：2026-11-18 → 2026-11-29　｜　24 个提交　｜　全部改动已推送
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
| 2 | 车"乱走"：yaw≈0 正常，转个角度就不动/走反 | ①sim `MecanumDrive2`：`LinearVelocity` 是**世界系**，却直接和**车体系**目标做差、再把力按车体系转世界系（只在 yaw≈0 成立）；②桥接把 NeuPAN 的**世界系**动作当车体系下发 | ①实测速度先转回车体系（`RotateVectorReverse`）再进 PID；②下发前按 `-yaw` 转车体系。修完从 yaw=90° 出发、目标正前方 4 m，方向误差 2° |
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
