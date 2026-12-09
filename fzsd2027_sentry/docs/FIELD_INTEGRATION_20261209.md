# 2026-12-09 现场分支整合

本次接入 [yuguo255-cmd 现场分支](https://github.com/yuguo255-cmd/Neupan_holesentry_fzsdyunqi2026/commit/a93f6a2d88ea4bb77e743b935dbce6b8dc40849c)，其父提交为此前交付的 `7fd0053`。现场提交作为 Git 合并父节点保留，随后在同次交付中修复时间异常传播和仿真问题；未修改 tj_vision 或接管串口。

## 已接入内容

- 云台参考、roll −45° 不变。默认外参改用 `config/mid360_gimbal_calibrated.urdf`：转轴地面投影为导航原点，LiDAR 为 `(0.04541, 0.19059, 0.3936)m`；现场根据地面偏差把相对转轴高度从 .28m 校到 .18m。这是现场地面校准结果，不能等同于完整机械测量。
- 最终 60×60cm 外廓已含现场余量及旋转范围。共用 `robot_body_60x60.yaml`，不再二次加宽；硬半径 .30m，障碍物最低高度 .10m。保留现场的地形地面过滤、MID360 标签过滤、近车多帧确认。
- 保留三组现场 PGM/YAML、最新建图结果、点云过滤前后证据和漂移分析。移除的旧 PCD 在整合前备份中保留，不成为运行依赖。根目录无名截图改名为 `verification/2026-12-09/field_screenshot.png`。
- 保留可选 RViz/网页、RViz 显示修复、网页初始位姿操作。随后修复导航侧高频点云重处理挤占回调造成的周期性超时停车；原始传感器频率不变。标准 Twist 仍发 `/red_standard_robot1/cmd_vel`，默认 200Hz、平移符号 −1；雷达当前现场地址 .3、主机 .50。
- 现场关闭的两个运动幅度/惯性一致性门禁仍关闭。新增时间连续性保护独立工作，详见 [漂移追查和恢复](DRIFT_RECOVERY_20261209.md)。

## 证据归属

`verification/2026-12-08/` 与 `2026-12-09/{body_60x60,near_body_residual,localization_drift}` 是现场分支带回的证据；相应原文中的“本机”指现场机器。本轮没有连接真实雷达、视觉、电控。

仓库及本机均没有找到两次漂移的原始 `.db3/.mcap`，只有现场解码出的逐消息 JSON、内核日志及结果图。本轮独立重算 JSON 与内核时序，未声称回放了原始包或重新验证 CDR 解码。录包应继续保留完整 bag 分片和 metadata.yaml，参见 [录制说明](RECORD_ROBOT.md)。

`verification/2026-12-09/field_integration/` 是整合后的初始构建/428项回归记录；`drift_recheck/` 是新增异常验证；`field_simulation/` 是本轮实际 Gazebo 验证。初始 `baseline_*` 通过结果代表旧的自动恢复行为，不替代新的中断锁定验证。

整合前备份：`/home/baymaxwish/.cache/fzsd-field-integration/20261209/before_merge/`，包含路径清单。这是本机备份，不是目标车运行依赖。

最新仿真命令和验证边界见 [实车安装仿真](FIELD_SIMULATION_20261209.md)。


## 整合后的最终检查

`./setup.sh --robot`、`./verify.sh`（440项通过）、`./verify_hardware.sh`（86项单测及所有合成ROS链路通过）完成。原生LIO对长断流和1.382714923s异常点偏移锁定；正常帧/新目标不能绕过。标准Twist的配置、坐标符号、新鲜度归零、退出归零及对方只读订阅端通过。录制验证确认完整消息、晚出现话题、已发布静态TF及原生故障状态可保存，无录制端控制发布者。

本轮Gazebo两段导航20.83s/12.37s、点云过期停车0、点云源年龄p95=.14s、独立外廓无碰撞。汇总是 `verification/2026-12-09/integration_summary.json`，源文件哈希清单是同目录 `source_manifest.json`。旧日期路径中的固定输出验证脚本可能重写本机生成文件，本次对外证据统一另存12-09目录，不用旧目录名推断验证日期。
