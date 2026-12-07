# 新 tj_vision.zip 的只读核对

用户明确要求不修改 tj_vision，本次未改动视觉原始源码、未应用视觉端补丁、未打开串口或相机。此前准备但未应用的补丁草稿已移出导航交付目录，不随仓库交付。核对哈希见 `verification/2026-12-07/tj_source_review/review.json`。

## 实际数据链

`io/serial/serial.hpp` 的 62 字节 SerialToVision 包含 yaw、yaw_vel、pitch、bigYaw 和 q[4]（wxyz）。用户确认 bigYaw 是云台角度；其相对参考和单位仍不应凭字段名猜测。

`io/serial/serial.cpp` 校验 Modbus CRC 后才写入 SerialState，并将四元数与主机 steady_clock 帧头接收时刻放入视觉插值队列。这个时刻不是 MCU 的采样时间；`Serial::state()` 本身没有返回更新时间，重复读取 state 不能证明收到新反馈。

`aaa_yq.cpp` 和 `aaa_fzsd.cpp` 均调用 `serial.q(...)` 作为当前云台姿态；接收到的导航 Twist 三轴直接送进 serial.send，没有在这些调用点将云台速度转换为底盘速度。当前 MCU 内部接收坐标轴仍需结合部署约定验证。

ROS2 代码仅创建 `/serial_driver/aim_target` 的 AutoAim 发布者和 `/red_standard_robot1/cmd_vel` 的订阅者，没有 `/serial_driver/robot` 或 sensor_msgs/Imu 实测姿态发布者。先前另一个 autoaim 工作区里的 Robot 发布逻辑不能当成这份 tj_vision 已有功能。

## 导航侧后续方案边界

可以在导航侧通过正确的 LiDAR→云台固定外参，从 LIO 求出云台方向及 yaw 轴中心；因此没有 MCU 姿态发布，并不意味着所有安装修正都无法进行。但独立底盘姿态无法从同一个云台刚体传感器唯一恢复，仍需现存底盘/关节反馈或明确保守的扫掠包络。

下一阶段应独立验证云台参考导航、旋转中心换算、未知底盘相对角下的自身过滤和保守碰撞包络。不能只改网页箭头、只改 yaw 常数，或把 AutoAim 目标/日志当实时闭环反馈。本次没有激活未验证的导航模式，也未声称实车方向问题已修复。
