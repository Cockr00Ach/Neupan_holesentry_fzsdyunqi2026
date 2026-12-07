# fzsd2027_sentry

当前实车默认使用云台前向导航：雷达安装为云台侧置、roll −45°，定位原点移到转轴的地面投影；不再把可独立转动的底盘朝向与 LiDAR 朝向混用。完整修改、实测范围和复现命令见 [云台导航修正](docs/GIMBAL_NAVIGATION_20261207.md)，状态见 [调整任务表](TASKS.md)。

返回包中的 MID360 地址 .3、主机 .50、200Hz 标准 Twist 与平移取反继续保留。tj_vision 不修改、不额外占用串口。网页支持主画面 3D 点云、安装轴、路径与停车诊断；没有底盘反馈时显示全转角包络。

NeuPAN 哨兵导航与自主建图的独立交付目录。核心算法、权重、网页、地图、ROS 消息和修改过的仿真源码均在本目录，运行不依赖原工作区。

## 先在本机运行

环境：Ubuntu 22.04、ROS 2 Humble、Python 3.10。仿真另外需要 Ignition Gazebo Fortress 6。

```bash
cd fzsd2027_sentry
python3 -m pip install --user -r requirements.txt  # 新电脑缺 Python 依赖时执行
./setup.sh --simulation
./run_nav.sh --rviz --headless
```

打开 `http://127.0.0.1:8088/nav`，点击目标。默认等待目标，不自动跑旧路线。

```bash
./stop_sim.sh
./run_mapping.sh --auto --rviz       # 空图自主探索；不带 --auto 时在网页开始
./stop_sim.sh
./run_mapping.sh --world rmuc_2025 --rviz --gui  # RMUC 场景，等待操作
```

建图页是 `http://127.0.0.1:8088/mapping`。仿真默认 `ROS_DOMAIN_ID=42`，与默认 domain 0 的实车输入分开；日志为 `run/sim/logs/`。另开终端操作仿真 ROS 话题时先 `export ROS_DOMAIN_ID=42; source env.sh`。单独启动网页也要使用相同 domain。

## 搬到实车

xky实车内容：
先开tj_vision：

cd /home/rm/Desktop/tj/tj_vision
source ./setup.bash
export ROS_DOMAIN_ID=0
./build/aaa_yq

再进入这个fzsd2027跑
./stop_robot.sh
export ROS_DOMAIN_ID=0
./run_tj_nav.sh --with-mid360 --mapping


在目标电脑重新构建，不能直接复用另一架构的 `build/` 和 `install/`：

```bash
cd fzsd2027_sentry
python3 -m pip install --user -r requirements.txt
./setup.sh --robot                 # 编译 MID360、Point-LIO、适配器和通信消息；不启动设备
# 核对 config/mid360_gimbal_navigation.urdf、config/robot.yaml 和 config/robot_io.yaml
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

实车点云反馈的后续修正：见 [2026-12-04 安装、自过滤和仿真处理](docs/FIELD_FIXES_20261204.md)。历史多车仿真入口保留旧底盘固定安装；复现实车云台安装使用 `--lidar-config "$PWD/config/sim_gimbal.yaml"`，完整命令见最新云台导航修正。固定安装 profile 支持 xyz/rpy，云台 profile 应编辑其 URDF，避免参考链与 Gazebo 安装不同步。

后续共享车身过滤、低障碍识别及实际 Gazebo 导航记录：见 [2026-12-05 复测与复现命令](docs/PERCEPTION_NAV_20261205.md)。4cm 台面的通行判定、实车 LIO 漂移和安装 y 实测值仍未验收。

对外通信只发布标准 `geometry_msgs/msg/Twist` 到 `/red_standard_robot1/cmd_vel`（默认200Hz），接收方无需安装内部自定义消息包。配置在 `config/robot_io.yaml`，正式入口 `app/communication/twist_output.py`；本项目不接管串口。

对接本机 `/home/rm/Desktop/tj/tj_vision` 使用 `./run_tj_nav.sh`（参数同 `run_robot.sh`）；实际订阅源码验证用 `./verify_tj_communication.sh`。两者均不修改 tj_vision，双端启动步骤见 [tj_vision 通信](docs/TJ_VISION_COMMUNICATION.md)。

## 实车表现录包

另开终端 `export ROS_DOMAIN_ID=0; ./record_robot.sh`，先录再按原流程启动导航也可以。完整雷达/IMU、LIO、点云、路径、速度和配置快照保存到 `recordings/`；异常时输入文字回车打标，Ctrl+C 结束并整理，录包退出不会停车。把整个本次目录打包发回。固定时长示例 `./record_robot.sh --seconds 180`，详见 [录包说明](docs/RECORD_ROBOT.md)。
