# 探索地图超时与自动恢复审计

2026-12-02。只读审计后按 root 授权，仅修改 ROS adapter、新增 pure freshness helper 与独立回归；未启动仿真、未修改 FrontierPlanner/Controller 或安全净空。

## 实际记录与可确定结论

- `exploration_optimized_v1.json` 在 435 仿真秒仍是 exploring；450 秒首次记录 `paused/occupancy_map_stale`，一直保持到 900 秒。
- 该轮行驶 254.05 m，最小车身静态净空 .441 m，巡航1.35 m/s，覆盖停在89.544%，实体内缩 .10 m 的错误自由面积为零。它没有完成，`passed=false`。
- `.map.npz` 的 `version=1801`，与900秒内.5秒地图发布节奏相符。独立验收订阅者一直收到地图，因此不能把失败表述为地图进程一直停止发布。
- 旧 adapter 将 sensor stale 直接变为普通 `engine.control('pause')`，清除活动路径，但没有新消息后的恢复分支。这是确定的永久暂停机制；用户暂停与传感器短暂等待没有区分。
- 旧 last_map/last_odom 记录回调执行时刻，并非消息源时间。迟到的旧帧可被误当新鲜；昂贵同步搜索占住 SingleThreadedExecutor 时，也可能让有效流短时不能更新 adapter。Humble 本机 `rclpy/executors.py:706–724` 先遍历 ready timers，再遍历 ready subscriptions。尚无保留的该节点日志和回调耗时，不能仅凭最终地图版本唯一证明当次暂停就是调度饥饿；晚期规划 profile 由另一任务提供。

## 实施的最小修复

`exploration_freshness.py` 负责 source 时间与自动等待资格，`autonomous_mapper.py` 的 ROS adapter 使用它：

1. map/odom 接收前检验源 stamp，拒绝超过各自原8秒/2秒期限、重复/倒序、超过.1秒未来容差的帧。格式错误地图或非有限位置不延长 freshness。没有放宽原超时。
2. 数据实际过期时立即 cancel/清除旧目标，记录独立 automatic sensor wait。新鲜两流到达后，必须收到新鲜的 bridge `idle + goal=None + measured_speed<.12` 取消确认，才重新 start；随后重新选点，不恢复旧路径。
3. 用户 pause/manual/stop/start、显式地图 reset 都撤销该自动恢复资格。普通用户暂停不会因数据恢复而被接管；时间回退清除旧 epoch 的输入、地图、路径和恢复资格。
4. 同步搜索返回后再次检查源时间；若搜索期间输入已过期，丢弃该路径并停车。若期间时钟回退，直接丢弃旧 epoch 的动作。
5. 状态增加 `automatic_sensor_wait`，可区分等待传感器与用户暂停。

## 范围与后续验收

- 本修复消除 absorbing pause 并约束 stale 结果发布，不能代替 root 对晚期全图搜索耗时的修复。若一次搜索始终超过freshness期限，应改善搜索，而不是放宽阈值让车继续执行旧地图路径。
- MapBuilder 目前每次发布都用当前时间作为地图 header。adapter 因而核验的是地图发布 source freshness，不能用此声称底层雷达观测也新鲜；bridge独立的.8秒原始点云watchdog仍会停止运动。如需显示真实最近观测年龄，可由 mapper 发布最后有效观测 stamp 或独立状态。
- 不能在 select 内递归 `spin_once` 来“先清队列”，其callback group与executor状态容易重入/死锁。最小方案保留单线程数据一致性并恢复临时等待；若未来改异步搜索，须快照 map/pose/version/用户意图 generation，返回后重新检查当前安全与意图，不能给共享 mutable planner 直接加线程。
- 回归使用 FakeNode 执行实际 adapter callbacks，不创建ROS图节点。覆盖真实断流、迟到/重复/未来帧、错误地图、正确恢复、用户暂停/手动/停止/reset禁止恢复、未停稳/旧goal/旧bridge状态拒恢复、搜索中失效、时钟回退和跨epoch路径丢弃。日志为 `freshness_tests.log`。

最终回归：freshness 17项通过；与原 Controller/handoff 合计87项通过（1.96秒）。`git diff --check` 与Python编译通过。源码已交 root 继续物理验收，不宣称本修复已完成整图验收。
