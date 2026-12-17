# fzsd2027_sentry

2026-12-11：新增仿真云台/底盘跟随行进方向、提速及提前减速；全局搜索加速并允许实用窄通道。原始实车录包已补齐并核对时间回绕。实现、复现与本轮验收见 [导航优化记录](docs/NAVIGATION_REFINEMENT_20261211.md)。演示：`./run_nav.sh --field --follow-travel --speed 1.2 --world big_arena --rviz`，网页地址 http://127.0.0.1:8088/nav。

2026-12-09 已整合现场分支及录包解码证据。左置盲区Gazebo两段导航20.8s/12.4s、过期点云停车0次；这是仿真验证，实车仍需复测。当前修改与证据归属见 [整合记录](docs/FIELD_INTEGRATION_20261209.md)，中断后的锁定/重启流程见 [漂移追查](docs/DRIFT_RECOVERY_20261209.md)，左置雷达盲区仿真见 [实车安装仿真](docs/FIELD_SIMULATION_20261209.md)。

当前实车默认使用云台前向导航：雷达安装为云台侧置、roll −45°，定位原点移到转轴的地面投影；不再把可独立转动的底盘朝向与 LiDAR 朝向混用。完整修改、实测范围和复现命令见 [云台导航修正](docs/GIMBAL_NAVIGATION_20261207.md)，状态见 [调整任务表](TASKS.md)。

2026-12-09：按用户确认，实车使用已含余量和旋转范围的最终 **60×60cm** 外廓，自身过滤与静态保护不再重复展开；地面阈值沿用用户选择的10cm。修改、实测与当前LIO异常记录见 [最终外廓说明](docs/BODY_ENVELOPE_20261209.md)。

近车小块黑格的后续修复：补上MID360标签质量过滤，并限制近车零星命中的地图累计时间。静态实测条带黑格35→7→0，连续65秒保持0；两项运动门禁继续关闭，新增时间连续性保护保持启用，详见 [近车残留点追溯与实测](docs/NEAR_BODY_RESIDUAL_20261209.md)。

返回包中的 MID360 地址 .3、主机 .50、200Hz 标准 Twist 与平移取反继续保留。tj_vision 不修改、不额外占用串口。网页支持主画面 3D 点云、安装轴、路径与停车诊断；没有底盘反馈时显示全转角包络。

NeuPAN 哨兵导航与自主建图的独立交付目录。核心算法、权重、网页、地图、ROS 消息和修改过的仿真源码均在本目录，运行不依赖原工作区。

## 先在本机运行

环境：Ubuntu 22.04、ROS 2 Humble、Python 3.10。仿真另外需要 Ignition Gazebo Fortress 6。

```bash
cd fzsd2027_sentry
python3 -m pip install --user -r requirements.txt  # 新电脑缺 Python 依赖时执行
./setup.sh --simulation
./run_nav.sh --rviz --webpage --headless
```

打开 `http://127.0.0.1:8088/nav`，点击目标。默认等待目标，不自动跑旧路线。

```bash
./stop_sim.sh
./run_mapping.sh --auto --rviz --webpage  # 空图自主探索；不带 --auto 时在网页开始
./stop_sim.sh
./run_mapping.sh --world rmuc_2025 --rviz --gui  # RMUC 场景，等待操作
```

建图页是 `http://127.0.0.1:8088/mapping`。仿真默认 `ROS_DOMAIN_ID=42`，与默认 domain 0 的实车输入分开；日志为 `run/sim/logs/`。另开终端操作仿真 ROS 话题时先 `export ROS_DOMAIN_ID=42; source env.sh`。单独启动网页也要使用相同 domain。

## 搬到实车

xky实车内容：
先开tj_vision：

```bash
cd /home/rm/Desktop/tj/tj_vision
source ./setup.bash
export ROS_DOMAIN_ID=0
./build/aaa_yq
```

可选录包命令（在 fzsd2027_sentry 目录另开终端运行）：

```bash
export ROS_DOMAIN_ID=0
./record_robot.sh --seconds 180
```

再进入这个fzsd2027目录：

```bash
cd /home/rm/Neupan_holesentry_fzsdyunqi2026/fzsd2027_sentry
./stop_robot.sh
./stop_mid360.sh
export ROS_DOMAIN_ID=0
./run_tj_nav.sh --with-mid360 --mapping --rviz --no-web
```

`--with-mid360` 先启动雷达驱动，确认 IMU 和点云连续、实时到达至少 2 秒后，才启动 Point-LIO 和输入适配器，避免驱动初始化期间的 IMU 间断锁住定位。期间保持车体放稳，等待静止 IMU 初始化完成。建图模式自动将本轮 `/neupan_map` 接入全局规划；地图中确认的墙体持续参与规划，未知区域允许规划通过。当前正式配置限速 0.6 m/s。

`Waiting for Odometry and navigation sensor PointCloud2` 是启动器的等待提示。若持续没有车体和点云，检查 `run/robot/logs/sensors.log`；正常应出现 `MID360 streams stable` 和 `Stationary IMU initialized`。运行中真正的传感器时间断流仍会锁定并停车，需要修复数据源后重启。

界面按参数选择，建图和导航都适用：

```bash
./run_tj_nav.sh --with-mid360 --mapping                  # 不弹出窗口
./run_tj_nav.sh --with-mid360 --mapping --rviz           # 只打开 RViz
./run_tj_nav.sh --with-mid360 --mapping --webpage        # 只打开建图网页
./run_tj_nav.sh --with-mid360 --mapping --rviz --webpage # 两个都打开
./run_tj_nav.sh --with-mid360 --map /绝对路径/地图.yaml --rviz --webpage
./run_tj_nav.sh --with-mid360 --map /home/rm/Neupan_holesentry_fzsdyunqi2026/fzsd2027_sentry/1030.yaml --rviz --webpage
./run_tj_nav.sh --with-mid360 --map /home/rm/Neupan_holesentry_fzsdyunqi2026/fzsd2027_sentry/app/map/generated/mapping_20261209_031115_422.yaml --rviz --webpage
```

`--webpage` 等网页服务就绪后打开 `/mapping` 或 `/nav`；`--rviz` 使用对应显示配置。默认保留后台网页服务，便于手动访问；实车加 `--no-web` 可关闭它，不能与 `--webpage` 同用。仿真入口 `run_mapping.sh`、`run_nav.sh` 也支持这两个界面开关。

RViz 已移除会在 Humble 加载配置时触发崩溃的闲置相机插件。地图着色器修复自动检查当前显卡，并生成本机资源缓存，无需手工填写缓存路径或使用缺失的 `rviz_mapping_light.rviz`。RViz 关闭或启动失败不会退出实车导航；日志见 `run/robot/logs/rviz.log`，打开网页的日志见 `webpage.log`。需要软件渲染时可单次使用 `LIBGL_ALWAYS_SOFTWARE=1 QT_OPENGL=software ./run_tj_nav.sh ... --rviz`。

在目标电脑重新构建，不能直接复用另一架构的 `build/` 和 `install/`：

```bash
cd fzsd2027_sentry
python3 -m pip install --user -r requirements.txt
./setup.sh --robot                 # 编译 MID360、Point-LIO、适配器和通信消息；不启动设备
# 核对 config/mid360_gimbal_calibrated.urdf、config/robot.yaml 和 config/robot_io.yaml
./run_robot.sh --dry-run --check
./run_robot.sh --with-mid360 --mapping --dry-run  # 启动雷达/LIO，速度仅发隔离预览话题
```

正式导航使用自己的、已经对齐的地图：

```bash
./run_robot.sh --with-mid360 --map /绝对路径/自己的地图.yaml
# 或在线建图：./run_robot.sh --mapping
# 立即自主建图：./run_robot.sh --mapping --auto
./stop_robot.sh
```

默认实车输入为 `/robot/odometry`（`nav_msgs/Odometry`）和 `/robot/lidar/points`（`sensor_msgs/PointCloud2`），输出为 `/red_standard_robot1/cmd_vel`（`geometry_msgs/Twist`）。**必须按现有定位、雷达和通信节点修改这些话题及坐标约定**，详见 [实车接入说明](docs/REAL_ROBOT.md)。实车入口不启动 Gazebo、串口或旧 Nav2；加 `--with-mid360` 启动随包雷达和里程计。MID360 为 192.168.1.3、主机 .50，roll −45°；详见 [传感器接入](docs/MID360.md) 和 [tj_vision 通信](docs/TJ_VISION_COMMUNICATION.md)。已有地图需 initialpose 对齐，安装参考值已从旧云台模型恢复，仍待现场核尺。

实车配置固定使用 VELOCITY 模式，速度参考为云台前向，关闭仿真时钟、启动路线和重复 TF；初始速度上限 0.6 m/s，内部 MPC 限速与其匹配。仿真保留原有导航/探索速度配置。

`./export.sh` 在上一级生成可直接带走的 `fzsd2027_sentry.tar.gz` 和 SHA-256 校验文件。压缩包保留源码、权重和运行地图，排除本机编译产物、PID、缓存与日志；目标电脑解压后再执行 `./setup.sh --robot`。直接复制整个目录后，setup 也会检查位置/CPU 架构变化并重建本目录的生成产物。

## 内容与验证

| 路径 | 内容 |
| --- | --- |
| `neupan/` | 修改后的算法核心 |
| `app/` | 桥接、建图、探索、网页、权重、地图与回归测试 |
| `src/` | MID360、Point-LIO、硬件适配器、两套 ROS 消息、Gazebo 插件和机器人资源 |
| `config/` | 单独的实车 MPC、桥接和输入输出配置 |
| `runtime/` | 环境检查、实车启动、归零停止与本项目 PID 管理 |
| `optional/` | 上游雷达/定位源码、地图、SDK 和旧协议驱动参考；默认不构建/启动 |
| `verification/` | 本次迁移的实际构建、启动与测试记录 |

`./verify_hardware.sh` 检查传感器/消息链路，使用合成数据且不打开设备。`./verify.sh` 检查新目录导入路径并运行核心回归；测试附加依赖在 `requirements-dev.txt`。停止脚本只处理本目录登记的进程，不按全局进程名清理其他项目。

这是现有工作的迁移快照，**没有将未完成的坡面原型或实车串口当作已验收功能**。已知边界见 [交付状态](docs/DELIVERY_STATUS.md)；历史调参记录仍保留在 `app/TUNING_NOTES.md`。原有 ROS 包名、机器人名及训练模型名保留，以兼容现有接口。

实车点云反馈的后续修正：见 [2026-12-04 安装、自过滤和仿真处理](docs/FIELD_FIXES_20261204.md)。历史多车仿真入口保留旧底盘固定安装；复现当前实车校准安装与参数使用 `./run_sim.sh --field --world perception_test --headless --nav-only --wait`，旧云台安装可用 `--lidar-config "$PWD/config/sim_gimbal.yaml"`，完整命令见最新云台导航修正。固定安装 profile 支持 xyz/rpy，云台 profile 应编辑其 URDF，避免参考链与 Gazebo 安装不同步。

后续共享车身过滤、低障碍识别及实际 Gazebo 导航记录：见 [2026-12-05 复测与复现命令](docs/PERCEPTION_NAV_20261205.md)。4cm 台面的通行判定、实车 LIO 漂移和安装 y 实测值仍未验收。

对外通信只发布标准 `geometry_msgs/msg/Twist` 到 `/red_standard_robot1/cmd_vel`（默认200Hz），接收方无需安装内部自定义消息包。配置在 `config/robot_io.yaml`，正式入口 `app/communication/twist_output.py`；本项目不接管串口。

对接本机 `/home/rm/Desktop/tj/tj_vision` 使用 `./run_tj_nav.sh`（参数同 `run_robot.sh`）；实际订阅源码验证用 `./verify_tj_communication.sh`。两者均不修改 tj_vision，双端启动步骤见 [tj_vision 通信](docs/TJ_VISION_COMMUNICATION.md)。

## 实车表现录包

另开终端 `export ROS_DOMAIN_ID=0; ./record_robot.sh`，先录再按原流程启动导航也可以。完整雷达/IMU、LIO、点云、路径、速度和配置快照保存到 `recordings/`；异常时输入文字回车打标，Ctrl+C 结束并整理，录包退出不会停车。把整个本次目录打包发回。固定时长示例 `./record_robot.sh --seconds 180`，详见 [录包说明](docs/RECORD_ROBOT.md)。
