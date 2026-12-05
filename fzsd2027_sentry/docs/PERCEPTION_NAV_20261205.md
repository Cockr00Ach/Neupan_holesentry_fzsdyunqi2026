# 2026-12-05 自身过滤与导航复测

本轮继续沿用 `config/robot_mid360.urdf` 中的 roll −45°、x=.16m、y=0、z=.256m。y 尚不是实车实测值；−.12m 只用于独立偏置回归测试。没有连接真实雷达、底盘或串口，没有验收真实 Point-LIO 漂移或重定位。

## 修改

- `config/robot_body.yaml` 统一描述底盘、轮、机构与云台的 15 组自身体积。仿真 bridge、实车适配器和 Point-LIO 输入共用配置；原始距离 <.10m 的回波先剔除。过滤计数只统计随后被自身掩码剔除的有效回波。
- 单帧只有 1–4 个障碍点时仍进入避障；滚动局部地图先接收完整高度带点云，再为 MPC 降采样。
- 地面拟合采用每 XY 网格的低包络、确定性采样和等权网格内点拟合，降低高台顶面抬高地面的风险。
- 地面自由证据限于高度 <.025m，障碍门限为 .04m，中间保持未知。高于碰撞高度的吊顶不覆盖真实地面证据；新障碍观测立即撤销历史自由证据。
- 新增 `perception_test` Gazebo 场景、物体几何清单、主动感知演示脚本与只读导航记录器。`verify.sh` 纳入新增回归测试。

## 本次实际仿真

感知演示使用 domain 49，实收 278 帧原始点云及 278 帧分类点云。原地完整转角 6.308rad，底盘中心最大偏移 11.7mm，中心检查区域占据格为 0。12cm 台阶、18cm 低箱、5cm 细柱、墙和低吊物的几何区域均有占据回波；高顶无碰撞占据回波，其下有自由地面证据。**4cm 台面仍出现占据回波，尚未调成稳定可通行。** 这些是几何区域统计，不是语义识别。

导航先加载本场景的完整已知 PGM（从物体几何生成，**不是 SLAM 地图**），再保留实时点云和 NeuPAN 避障：

| 目标 | 到达用时（墙钟） | GT 峰速 | 实际路径 | 停稳后终点误差 | 车体包络分离距离下界 |
| --- | ---: | ---: | ---: | ---: | ---: |
| (-1.6, 2.2) | 9.56s | 1.765m/s | 11.304m | .207m | .519m |
| (2.8, 2.5) | 5.32s | 1.867m/s | 6.503m | .187m | .564m |

两段均到达并停车；.6×.5m 车体包络未与场景障碍重叠，roll/pitch 峰值 <2e-5rad。第二段有略高于 1.8m/s 命令上限的物理瞬态。未采集独立 Gazebo 接触传感器，包络统计不冒充接触日志。原目标 (-2.1,1.7) 因落在 .75m 全局膨胀区被拒绝，完整地图上同样不可达；不是在线地图稀疏的已证实故障。

证据位于 `verification/2026-12-05/`：`live_demo/report.json`、`nav_demo/fixture_pgm_leg/segments.json` 和轨迹图/回放。回放来自实际订阅的 GT，去除了停车等待，不是 Gazebo 窗口录像。Gazebo 使用真值里程计，不能以这些结果证明实车 LIO 稳定。

## 复现

先在新的终端设置同一个隔离仿真域并完成构建：

```bash
cd fzsd2027_sentry
source env.sh
export ROS_DOMAIN_ID=49
export IGN_PARTITION=fzsd2027_perception_live
export GZ_PARTITION="$IGN_PARTITION"
./setup.sh --simulation
```

感知转圈演示先隔离 bridge 的底盘输出，避免它的空闲零速度与演示脚本争抢；第二终端同样 source env.sh 并设置上述域和 partition：

```bash
NEUPAN_BRIDGE_ARGS='-r /red_standard_robot1/robot_base/chassis_cmd:=/inspection/preview/chassis_cmd' \
  ./run_mapping.sh --world perception_test --rviz --gui --web-port 8088
# 第二终端：主动控制仿真底盘，结束后停车，保留服务。
python3 runtime/show_perception_demo.py
```

导航需要恢复 bridge 的正式仿真输出；先 `./stop_sim.sh`，不带上述 remap 重新启动。完整 PGM 由脚本生成，不要求携带本机自动保存的地图：

```bash
python3 runtime/generate_perception_map.py
NEUPAN_BRIDGE_ARGS='-p max_linear_speed:=1.8 -p max_linear_accel:=1.8 -p cmd_filter_tau:=0.12 -p local_inflation:=0.6' \
  ./run_sim.sh --world perception_test --nav-only --wait --slam --web --rviz --gui \
  --planner-config "$PWD/app/mapping_planner.yaml" \
  --gmap "$PWD/app/map/generated/perception_navigation_fixture.yaml" --web-port 8088
# 另一终端先启动只读记录器，再在网页点目标或发送目标。
python3 runtime/record_nav_demo.py --duration 120 --out verification/nav_recheck
```

网页为 `http://127.0.0.1:8088/nav`。本次记录首段从 (2.554,-2.631) 出发；重新启动的车在原点，不能把不同起点的新跑结果视为逐帧复现本次记录。速度、地图和目标应以新一轮实际观测为准。

## 推送前检查

另行运行的 tj_vision 只读订阅通信往返及正式 Twist 输出合成验证均通过；未打开串口或真实底盘。

2026-12-05 的 `./verify.sh` 为 354 passed；硬件 Python 回归为 62 passed（与前者有重叠，不相加作为独立用例数），合成 sensor_adapter 检查通过。原先自身过滤测试把已由近场门限剔除的 225 个点重复计入车身过滤期望值，现已按过滤阶段修正计数，仍独立检查全部 35,352 个参考车身表面被掩码覆盖且最终无输出点。

本次 `./verify_hardware.sh` 在原生 Point-LIO 合成流水线前因本项目 Gazebo 服务正在运行而按保护规则拒绝继续；没有关闭用户正在看的仿真或绕过该检查。硬件全套命令不能记作本次完整通过；实际通过及拒绝原因均保留在 `verification/2026-12-05/push_checks/`。此前的原生流水线记录也不替代这次实车验证。
