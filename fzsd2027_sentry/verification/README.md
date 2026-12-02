# 本次迁移验证（2026-12-02）

- 干净环境仅source本目录，NeuPAN与ROS资源均来自本目录。
- 本目录setup成功构建7个ROS包；291项核心回归通过。
- Gazebo实际行驶3.91m到目标并停车；收到原始雷达、480000格PGM，网页与RViz启动。
- 实车入口使用合成Odom/PointCloud2、隔离domain43和预览速度话题验证，收到213帧，取消后归零，在线图产生1182个已知格并保存。没有打开串口或连接电控。
- 上述是迁移与运行检查，不是完整探索、坡面或实车整机验收。

机器可读记录为summary.json、environment.json、simulation.json、robot_io.json；源码/数据校验为source.SHA256SUMS。
