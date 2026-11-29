# 仓库布局（3 仓库 + 1 配置包）

## 为什么不是一个大仓库

上游 `FAST-LIVO2` 与 `rpg_vikit` 是第三方仓库，我们只改 13 个文件（全是 Sophus 1.2 兼容的机械替换）。
把它们独立成仓库，上游更新时可以直接 `rebase`，冲突永远只落在那 13 个文件里。
其余（bringup 配置、同步板脚本、文档、构建脚本）属于“我们自己的东西”，放在工作区根仓库。

```
fast_livo_ws/                      # 根仓库（本仓库）
├── src/
│   ├── FAST-LIVO2/                # 独立仓库 A（fork of hku-mars/FAST-LIVO2）
│   ├── rpg_vikit/                 # 独立仓库 B（fork of xuankuzcr/rpg_vikit）
│   ├── fastlivo_bringup/          # 配置层（本仓库）
│   └── time_sync/                 # 同步板脚本 + run_livo.sh（本仓库）
├── thirdparty/sophus/             # setup_host.sh 生成，不入库
├── scripts/                       # setup_host.sh / build.sh / fork_init.sh
└── docs/
```

## 现状（2026-11-29）

两个算法包已经**导入成独立 git 仓库**，并且带真实上游历史：

```bash
cd src/FAST-LIVO2 && git log --oneline -2
#  <sha> team: Sophus 1.2.x 兼容适配 + MID-360/D455 配置
#  0d2c034 [Docs] update FAST-LIVO2-Dataset download link.   <- upstream/main

cd src/rpg_vikit && git log --oneline -2
#  <sha> team: Sophus 1.2.x 兼容适配
#  6c886c8 [Update] update repo introduction.                <- upstream/master
```

分支 `team/sophus12` 就是「上游某个提交 + 我们的一次提交」，可直接 rebase：

```bash
cd src/FAST-LIVO2
git fetch upstream main && git rebase upstream/main
```

> 已知网络问题：这台机器上 `git clone` 走 GitHub 会报
> `GnuTLS recv error (-110)`。加 `-c http.version=HTTP/1.1` 即可（fetch/push 同理）。

## 转成 submodule（建好远端仓库后，两条命令）

1. 在 GitHub/GitLab 建两个**空**仓库；
2. 在工作区根目录执行：

```bash
./scripts/fork_init.sh git@github.com:yourlab/FAST-LIVO2.git \
                       git@github.com:yourlab/rpg_vikit.git
```

脚本会 push `team/sophus12`、把原目录备份到 `/tmp`、再 `git submodule add`。
之后别人克隆：

```bash
git clone --recursive <根仓库>
./scripts/setup_host.sh
./scripts/build.sh
```

## 上游更新流程

```bash
# 1) 两个 fork 各自 rebase（冲突只会在附录 A 的 13 个文件里）
cd src/rpg_vikit  && git fetch upstream master && git rebase upstream/master && git push
cd ../FAST-LIVO2  && git fetch upstream main   && git rebase upstream/main   && git push

# 2) 更新根仓库里的 submodule 指针
cd ../.. && git add src/FAST-LIVO2 src/rpg_vikit && git commit -m "chore: bump FAST-LIVO2/rpg_vikit"

# 3) 重编译 + 用 bag 回放做冒烟测试（不接硬件）
./scripts/build.sh && rosbag play --clock smoke.small.bag
```

## 每次改动机器配置

只碰 `src/fastlivo_bringup/config/robots/<robot>.yaml`，不要复制 `common/` 或 `sensors/`。
两个算法的 submodule 指针在一个配置改动里不应该变化。
