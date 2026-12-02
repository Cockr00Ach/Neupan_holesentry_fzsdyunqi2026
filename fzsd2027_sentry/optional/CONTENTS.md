# 可选源码归档清单

归档日期：2026-12-02。仅复制源码和必要运行资源，未启动上游节点、未调参、未修改旧目录。

所有复制文件逐项比较来源与副本 SHA-256 一致；细节在 `SOURCE_MANIFEST.json`。
无符号链接或文件系统外链。历史源码配置仍可能保留旧路径，见 README 的接入说明；
Manifest 的 source 字段仅记录来源，不是默认入口的运行依赖。

| 目录 | 文件数 | 字节数 | 文件内容大小 |
| --- | ---: | ---: | ---: |
| `legacy_serial_driver/fzsd_vision_serial_driver/` | 21 | 86,844 | 0.08 MiB |
| `legacy_serial_driver/fzsd_rm_interfaces/` | 14 | 10,857 | 0.01 MiB |
| `hardware_stack/` | 378 | 1,537,989,310 | 1466.74 MiB |
| `third_party/small_gicp/` | 144 | 3,829,272 | 3.65 MiB |

合计 **557 个文件（源码与运行资源），1,541,916,283 bytes（1.436 GiB）**；不含本清单和审计 JSON 自身。

## 保留的资源

- `hardware_stack/pb2025_nav_bringup/pcd/`：仿真及实地定位点云地图，完整保留。
- `hardware_stack/pb2025_nav_bringup/map/`：PGM/YAML 地图完整保留。
- `hardware_stack/odin_ros_driver/map/`：保留两份地图 `.bin`，合计 41,803,490 bytes；它们是地图，不是录制流。
- `hardware_stack/livox_ros_driver2/Livox-SDK2/`：SDK 源码及 amd64/arm64 库保留。
- `hardware_stack/odin_ros_driver/lib/`：上游 amd/arm 静态 SDK 库保留，需按目标架构选择。
- small_gicp 的源码、头文件、文档、数据样例与许可证保留。

以下是超过 100 MiB 的已保留文件：

- `hardware_stack/pb2025_nav_bringup/pcd/reality/minjinag/rmul_2025.pcd` — 172,577,949 bytes
- `hardware_stack/pb2025_nav_bringup/pcd/reality/sub1/rmul_2025.pcd` — 609,189,535 bytes
- `hardware_stack/pb2025_nav_bringup/pcd/reality/sub2/rmul_2025.pcd` — 428,051,999 bytes
- `hardware_stack/pb2025_nav_bringup/pcd/simulation/rmul_2025.pcd` — 181,221,661 bytes

## 明确排除

- `.git` 元数据、build/install/log/logs/Log、Python/pytest/IDE 缓存及 `.pyc`。
- `odin_ros_driver/recorddata/`：历史相机/IMU/位姿/OLX 录制，约 11 GiB。
- `point_lio/PCD/`：历史算法输出，约 332 MiB。
- 其他 `.bag/.db3/.mcap/.olx/.pcap/.pcapng/.log` 录制或日志。
- small_gicp 自身 build 和 Git 元数据。

复制后扫描未发现上述目录，未发现地图目录以外的二进制录制文件；没有删除来源中的任何文件。

## ROS 包目录（仅归档，不等于已构建验证）

- `cmdtreeautoaim` — `hardware_stack/cmdtreeautoaim/src/cmdtreeautoaim/`
- `setcmdtree` — `hardware_stack/cmdtreeautoaim/src/setcmdtree/`
- `fake_vel_transform` — `hardware_stack/fake_vel_transform/`
- `ign_sim_pointcloud_tool` — `hardware_stack/ign_sim_pointcloud_tool/`
- `livox_ros_driver2` — `hardware_stack/livox_ros_driver2/`
- `loam_interface` — `hardware_stack/loam_interface/`
- `nav2_command_handler` — `hardware_stack/nav2_command_handler/`
- `odin_ros_driver` — `hardware_stack/odin_ros_driver/`
- `pb2025_nav_bringup` — `hardware_stack/pb2025_nav_bringup/`
- `pb2025_sentry_nav` — `hardware_stack/pb2025_sentry_nav/`
- `pb_nav2_plugins` — `hardware_stack/pb_nav2_plugins/`
- `pb_omni_pid_pursuit_controller` — `hardware_stack/pb_omni_pid_pursuit_controller/`
- `pb_teleop_twist_joy` — `hardware_stack/pb_teleop_twist_joy/`
- `point_lio` — `hardware_stack/point_lio/`
- `pointcloud_to_laserscan` — `hardware_stack/pointcloud_to_laserscan/`
- `sensor_scan_generation` — `hardware_stack/sensor_scan_generation/`
- `small_gicp_relocalization` — `hardware_stack/small_gicp_relocalization/`
- `terrain_analysis` — `hardware_stack/terrain_analysis/`
- `fzsd_rm_interfaces` — `legacy_serial_driver/fzsd_rm_interfaces/`
- `fzsd_vision_serial_driver` — `legacy_serial_driver/fzsd_vision_serial_driver/`
- `small_gicp` — `third_party/small_gicp/`

## 许可证文件

- `hardware_stack/LICENSE`
- `hardware_stack/livox_ros_driver2/3rdparty/rapidjson/license.txt`
- `hardware_stack/livox_ros_driver2/LICENSE.txt`
- `hardware_stack/odin_ros_driver/LICENSE`
- `hardware_stack/pb_nav2_plugins/LICENSE`
- `hardware_stack/pb_omni_pid_pursuit_controller/LICENSE`
- `hardware_stack/pb_teleop_twist_joy/LICENSE`
- `hardware_stack/point_lio/LICENSE`
- `hardware_stack/point_lio/include/IKFoM/LICENSE`
- `hardware_stack/pointcloud_to_laserscan/LICENSE`
- `hardware_stack/small_gicp_relocalization/LICENSE`
- `hardware_stack/terrain_analysis/LICENSE`
- `legacy_serial_driver/fzsd_rm_interfaces/LICENSE`
- `legacy_serial_driver/fzsd_vision_serial_driver/LICENSE`
- `third_party/small_gicp/.github/workflows/license.yml`
- `third_party/small_gicp/LICENSE`

默认构建由 `optional/COLCON_IGNORE` 隔离。旧 Nav2/遥控/行为入口可能发布同一底盘命令，
不随 NeuPAN 默认启动。当前交付只接收已提供的 map-frame chassis Odometry 与原始
PointCloud2，不把本次归档或仿真运行说成 LIO/串口/整机实车验证。

已执行 `colcon list --base-paths optional`：返回码 0、包列表为空，确认默认扫描隔离生效。
