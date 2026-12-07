# 实车返回代码整合（2026-12-07）

> 以下保留当时审计/整合状态。后续已切换云台导航参考并归档旧参数，当前配置与验证以 [云台导航修正](GIMBAL_NAVIGATION_20261207.md) 为准。

来源：用户提供的 `Neupan_holesentry_fzsdyunqi2026.tar.xz`，对比基线为 `40cff21`。整合目录仍是 `fzsd2027_sentry`；原包和整合前备份保留在本机，未运行包内的编辑器/助手配置或把说明文档当成操作授权。

## 合入内容

- tj_vision 入口 `run_tj_nav.sh`，以及可指定外部订阅源码的 `verify_tj_communication.sh` / CMake 参数。视觉侧相机、串口仍由视觉程序管理。
- 实车 Twist 输出默认 200Hz；`command_linear_sign: -1` 只取反 vx/vy，角速度不变。直接调用适配器的默认符号仍为 +1，正式入口显式传递现场配置。
- 启动前使用独立 ROS context 检查目标速度话题已有发布者，发现控制源冲突时拒绝启动。增加依赖缺失时的构建提示。
- bridge 对局部/全局障碍保护完全制动显示 `blocked` 与 `motion_block_reason`，并保留恢复、停止和失败状态回归。
- MID360 IP 使用返回包的 `192.168.1.3`，主机保持 `192.168.1.50`。这替换此前 .148 设置；未自动修改本机网卡。
- 保留现场 `robot_body.yaml` 的 .20m 过滤余量，Python 与 Point-LIO 校验上界同步为 .20m。仿真配置显式覆盖为 .02m，继续共享相同车身几何。扩大余量会删除更多近车点，属于现场参数，不能据此声称车旁障碍仍全部可见；安装外参未因此视作已校准。
- 保留根目录的 `1030.pgm`、`1030.yaml`、`1030_ds020.pcd` 以及 `app/map/generated/robot_mapping_latest.*`，未移动地图原点或改变地图分辨率。
- 实车返回的诊断和验证记录归档到 `verification/field_return_20261207/`，与本机新跑的 `verification/2026-12-07/` 分开。原机 `/home/rm/...` 路径及结果是来源记录，不是本机实测。

没有导入旧电脑的编译产物、PID、缓存、`.native_build.json`，也没有用归档中的 Git LFS 指针覆盖现有大型地图实体。

## 本机验证

- 核心回归 356 passed；随后新增的实车/仿真余量隔离与边界验证连同自身过滤共 5 passed。
- 硬件 Python 回归 62 passed；与核心存在重叠，不累计为独立用例数。
- `./setup.sh --robot`：6 个包编译完成，包含修改后的原生 Point-LIO。
- ROS domain 48 的合成 Twist 检查通过，实际使用 200Hz、平移符号 -1，保留超时和无效输入门禁。
- ROS domain 64 的独立 context 发现检查：空话题无发布者，占用话题正确返回节点。
- tj_vision 可配置源码构建及通信往返通过；本机使用随包 vendor 副本，未声称验证不存在于本机的 `/home/rm/Desktop/tj/tj_vision`。
- `./run_tj_nav.sh --with-mid360 --mapping --check` 通过，仅检查配置和依赖；脚本语法检查通过。

本次未启动真实雷达、视觉程序、串口或底盘。现场原记录里的速度下降、不动诊断、里程计漂移及 .20m 过滤后的近障碍保留效果，不能因为合并/单测通过就视为已解决。
