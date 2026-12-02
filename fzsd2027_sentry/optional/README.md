# 可选实车上游与旧通信源码

此目录保存现有传感器、定位、地图资源和另一套串口驱动源码。根目录的
`COLCON_IGNORE` 使默认工作区构建不会扫描这里；NeuPAN 默认启动脚本也不会启动这些节点。

- `hardware_stack/`：原 `fzsd2026_sentry_nav` 源码，包括 Livox 驱动及 SDK、
  Point-LIO、重定位、地形分析、原 Nav2 包、地图与 bringup 的 PCD 运行资源。
- `legacy_serial_driver/`：`fzsd_vision_serial_driver` 与 `fzsd_rm_interfaces`。
  该驱动使用原有 CRC/分包协议，与用户提供的 `subscribe_test.tar.gz` 中裸结构通信包
  不是同一协议，不能把它作为后者的缺失实现，也没有默认启动。
- `third_party/small_gicp/`：现有 small_gicp 源码、头文件、构建说明和许可证。

实车 NeuPAN 入口接收已经提供的 **map 坐标系底盘 Odometry** 和原始
`sensor_msgs/PointCloud2`。本次迁移不代表 LIO、重定位、传感器网络或串口到电控的
整机链路已在实车验证。这里的旧 launch/config 保留来源原貌，部分仍有旧机器路径、
设备地址、记录开关及硬件参数；启用前须按实际设备单独配置。

原 Nav2/遥控/行为控制入口可能同时发布底盘命令，会与 NeuPAN 争夺控制，不能随默认入口
一起启动。Odin 的历史配置含 `recorddata: 1`，启用时还须明确数据记录需求和输出位置。

携带的 SDK 目录同时含 amd64/arm64 库；应按目标机架构和上游构建说明选择，不能复用旧机器
的 build/install 产物。源码中的 LICENSE/COPYING 文件随对应目录保留。

已排除 Git 元数据、build/install/log、缓存、Odin 历史录制和 Point-LIO 历史 PCD 输出；
保留了 bringup 的 PCD 运行地图、PGM/YAML 地图及 Odin 地图数据。完整大小与文件校验见
[CONTENTS.md](CONTENTS.md) 和 `SOURCE_MANIFEST.json`。
