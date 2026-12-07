# NeuPAN 哨兵导航工作区

当前独立交付目录：[fzsd2027_sentry](fzsd2027_sentry/README.md)。包含导航、自主建图、网页、模型、地图、ROS 源码和实车入口。原有 src 工作区保留。

```bash
git lfs install
git lfs pull
cd fzsd2027_sentry
./setup.sh --simulation
./run_nav.sh --rviz --headless
```

实车部署请先阅读 [接入说明](fzsd2027_sentry/docs/REAL_ROBOT.md) 与 [交付状态](fzsd2027_sentry/docs/DELIVERY_STATUS.md)，使用 `./setup.sh --robot` 和 `./run_robot.sh --dry-run` 检查输入。当前已接入 MID360、Point-LIO、倾斜偏置安装、自过滤与建图处理，通过导航回归、Gazebo 双向旋转和合成 ROS 链路验证；真实电控/坡面整机未验收。

大型 PCD/BIN 地图已使用 Git LFS，克隆后需拉取 LFS 数据；[完整获取步骤](fzsd2027_sentry/docs/GIT_CHECKOUT.md)。历史说明见原 [README](README)。

正式通信仅发布标准 `geometry_msgs/msg/Twist` 到 `/red_standard_robot1/cmd_vel`，默认200Hz，由外部程序订阅；不启动串口。配置见 [robot_io.yaml](fzsd2027_sentry/config/robot_io.yaml)，接口说明见 [通信说明](fzsd2027_sentry/app/communication/README.md)。传感器和现场修正见 [MID360](fzsd2027_sentry/docs/MID360.md) 与 [2026-12-04 修正](fzsd2027_sentry/docs/FIELD_FIXES_20261204.md)。

最新共享车身过滤、低障碍处理、倾斜雷达专项场景及两段实际导航记录见 [2026-12-05 复测](fzsd2027_sentry/docs/PERCEPTION_NAV_20261205.md)。4cm 台面通行判定和实车定位漂移仍未验收。

实车返回包（雷达 .3、200Hz 及平移取反等）已整合，见 [2026-12-07 整合说明](fzsd2027_sentry/docs/FIELD_INTEGRATION_20261207.md)。

当前默认使用云台前向的地面中心导航参考，恢复侧置 MID360 的完整安装链、全转角自身过滤和陀螺/LIO 一致性门禁；tj_vision 保持不改。实现、实际 Gazebo 分离转动/绕障及合成原生 LIO 验证见 [云台导航修正](fzsd2027_sentry/docs/GIMBAL_NAVIGATION_20261207.md)。实车方向与长期漂移仍需现场验收。

实车表现记录：`cd fzsd2027_sentry; ./record_robot.sh`，完整录包、事件标记与反馈方法见 [录制说明](fzsd2027_sentry/docs/RECORD_ROBOT.md)。只读订阅，不启动或控制车辆。
