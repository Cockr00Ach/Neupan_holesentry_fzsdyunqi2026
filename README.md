# NeuPAN 哨兵导航工作区

当前独立交付目录：[fzsd2027_sentry](fzsd2027_sentry/README.md)。包含导航、自主建图、网页、模型、地图、ROS 源码和实车入口。原有 src 工作区保留。

```bash
git lfs install
git lfs pull
cd fzsd2027_sentry
./setup.sh --simulation
./run_nav.sh --rviz --headless
```

实车部署请先阅读 [接入说明](fzsd2027_sentry/docs/REAL_ROBOT.md) 与 [交付状态](fzsd2027_sentry/docs/DELIVERY_STATUS.md)，使用 `./setup.sh --robot` 和 `./run_robot.sh --dry-run` 检查输入。当前通过独立构建、291 项回归、Gazebo 运动和实车入口合成输入验证；真实电控/坡面整机未验收。

大型 PCD/BIN 地图已使用 Git LFS，克隆后需拉取 LFS 数据；[完整获取步骤](fzsd2027_sentry/docs/GIT_CHECKOUT.md)。历史说明见原 [README](README)。
