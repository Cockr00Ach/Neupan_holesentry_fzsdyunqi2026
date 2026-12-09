# 实车表现录制与反馈

`record_robot.sh` 只订阅已有话题，使用标准 rosbag2 保存完整原始消息。不启动雷达、视觉、串口、导航或车辆，不发布速度、目标、急停，也不修改 tj_vision。录制和导航放在不同终端，可先录制，再启动原有导航。

## 现场直接用

```bash
cd /你的路径/fzsd2027_sentry
export ROS_DOMAIN_ID=0       # 必须与实车导航和视觉一致
./record_robot.sh --note "云台参考修正后的首次实车测试"
```

看到“只读录制已启动”后按原流程启动雷达、tj_vision 和导航；如果它们已经在运行，也可以直接开始录制。每 5 秒显示已收到的雷达、导航里程计、最终速度数量；一直为零应检查本终端的 domain 和话题，不代表车被禁止运动。

在录制终端输入“车歪了”“原地转后漂移”“停车”等文字并回车，记录时刻。测试结束按 **Ctrl+C**，等待出现“录制已结束”。这只停止录包，**不会停止车辆或导航**。需要停车时按原有控制流程操作，不能把录包的 Ctrl+C 当急停。

也可固定录制 3 分钟，结束后自动整理：

```bash
./record_robot.sh --seconds 180 --note "原地转动、平移、导航"
# 额外实测反馈若使用别的话题：
./record_robot.sh --topic /实际姿态话题 --topic /实际关节角话题
# 如需指定保存位置，必须是尚不存在的新目录：
./record_robot.sh --out /数据盘/本次测试 --seconds 180
```

## 建议这次怎么测

保持一段静止数据，然后分别记录底盘转动/云台稳定、底盘固定/云台转动、短距离前向和斜向平移、点击目标导航。按现场能安全完成的动作进行，录制工具不会主动发送这些动作。发生异常时输入事件标记，并保留异常前后的一段数据；不要立即重启覆盖故障状态。手机录像若方便可一并给出，用明显动作/事件标记对齐时间。

## 保存内容

默认 `recordings/robot_<UTC时间>/`：

- `bag/`：完整 MID360 CustomMsg、原始 PointCloud2/IMU、原生 LIO（含 input_health 时间故障状态）、换算后里程计/点云、导航状态/路径/地图、内部 ChassisCmd、最终标准 Twist、TF、目标和参数修改事件、rosout。会继续发现后出现的选定话题，不录相机视频。
- `samples.jsonl`：便于快速查看的接收时间、消息源 Header、IMU/位姿/速度/状态等；标量最多 50Hz、点云等仅 5Hz 元数据。完整点云和原速率消息在 bag 内，不能用该 JSONL 推算最终 200Hz 通信频率。
- `events.jsonl`：手工故障标记、开始和停止时刻。
- `snapshot/start`、`snapshot/end`：配置、安装 URDF、启动状态和有上限的日志尾部，带文件哈希与修改时间。启动状态文件可能是旧运行留下的，以 bag 内实际状态和 TF 为准。
- `summary.json`、`bag_info.txt`：真正写入 bag 的消息数、关键话题是否缺失、是否正常关闭；`health.json` 是录制过程快照；`endpoint_history.jsonl` 保存发布节点与 QoS，便于检查速度话题是否有多个发布者。

当前 tj_vision 没有向 ROS 发布实测底盘/关节反馈，相关候选话题缺失是预期现象，不会凭空得到 MCU 姿态。若后来有现成反馈，用 `--topic` 明确添加；自定义消息类型需已 source 对应消息包。

默认采用 sqlite3、不在导航过程中压缩，每 512MiB 分片。轻量诊断对大消息仅在采样时反序列化，减少与规划争抢 CPU；这不保证硬盘慢或 CPU 满载时无丢帧。QoS 对点云/IMU/速度使用 best effort 以兼容现有发布者；TF 静态与地图使用 transient local 保留录制前的已发布内容。剩余空间低于 1GiB 时停止录制并整理，避免把硬盘写满；可用 `--min-free-gb 2` 增大余量。不要只发最后一段 db3，所有分片和 metadata.yaml 都需要。

`recordings/` 不参与代码 Git 提交，也不会被 `export.sh` 自动混入实车代码包。录制结束后的压缩命令会打印在终端；在测试结束、允许压缩占用 CPU 后执行，例如：

```bash
tar -czf 实车记录.tar.gz -C recordings robot_实际时间
```

把该 tar.gz 发来，或发整个本次录制目录；再注明“哪个动作出现什么问题”，有录像就一起给出。不要只发截图或 samples.jsonl，否则无法回放原始点云。

本机验证：隔离 ROS domain 70 用合成数据检查完整 CustomMsg/PointCloud2 可反序列化、后出现的话题、录制前已发布的静态 TF、Ctrl+C 完整关闭、配置快照和禁止覆盖旧记录；不启动实车。复现 `source env.sh; ROS_DOMAIN_ID=70 python3 runtime/verify_record_robot.py`，结果在 `verification/2026-12-09/recording/report.json`。

历史 bag 回放请使用与实车隔离的 domain，并正确配置仿真时钟或离线分析；不要把历史速度话题直接回放到在线底盘通信所在的 domain。
