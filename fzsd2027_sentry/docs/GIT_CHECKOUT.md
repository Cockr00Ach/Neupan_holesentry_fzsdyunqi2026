# 从 Git 获取完整交付

```bash
git lfs install
git clone https://github.com/Cockr00Ach/Neupan_holesentry_fzsdyunqi2026.git
cd Neupan_holesentry_fzsdyunqi2026
git lfs pull
cd fzsd2027_sentry
./setup.sh --robot
```

PCD 定位地图和 Odin 二进制地图使用 Git LFS；普通代码、训练权重、PGM、SDK 库和验证资料均保留。源码包 tar.gz 已含实际地图，不需要 LFS；Git 克隆则须完成 `git lfs pull`。

原仓库目录保留；本次同时同步 src/NeuPAN、仿真器和机器人描述的当前工作成果。新的独立交付入口在 fzsd2027_sentry/，部署不依赖旧 src 工作区。
