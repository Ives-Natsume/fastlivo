# 仓库布局与上游同步

## 单仓库 + subtree

整个工作区就是**一个**仓库（`git@github.com:Ives-Natsume/fastlivo.git`），
两个第三方算法包以 **git subtree** 的方式放在 `src/` 下：

```
fast_livo_ws/                      # 唯一仓库
├── src/
│   ├── FAST-LIVO2/                # subtree（上游 hku-mars/FAST-LIVO2，历史完整保留）
│   ├── rpg_vikit/                 # subtree（上游 xuankuzcr/rpg_vikit，历史完整保留）
│   ├── fastlivo_bringup/          # 我们的配置层
│   └── time_sync/                 # 同步板脚本 + run_livo.sh + tools/lidar_sync_check.cpp
├── scripts/                       # set_robot.sh / setup_host.sh / build.sh / launch.sh
│                                  # record_bag.sh / check_lidar_sync.sh / gen_livox_config.py
│                                  # ensure_display.sh / trim_upstream_media.sh
├── .fastlivo_robot                # 本机当前机器人（gitignore，set_robot.sh 生成）
├── thirdparty/sophus/             # setup_host.sh 生成，不入库
└── docs/
```

为什么这么做：

- 组内只有一个小仓库，**clone 一次就能编译**，不需要再拉 submodule（少一层出错点）；
- subtree 保留了上游**完整历史**，`git log -- src/FAST-LIVO2` 能直接看到上游提交；
- 上游更新时用 `git subtree pull`，冲突只会出现在我们改过的上游文件
  （Sophus 适配、相机畸变系数修复，以及少量 config/launch）上。

## 我们对上游改了什么

只有两类，**没有一行改算法行为**：

1. **Sophus 1.2.x 适配**（13 个文件：`SE3`→`SE3d`、`rotation_matrix()`→`rotationMatrix()`、
   去掉 `using namespace Sophus;`、CMake 用 imported target + `-DSOPHUS_DISABLE_ENSURES`）
2. **一个实际 bug 修复**：`camera_loader.h` 补传第 5 个畸变系数（k3 原本被静默丢弃）

外加 MID-360 / MID-360S / D455 的配置与 launch。

## 上游更新流程

```bash
cd ~/catkin_ws/fast_livo_ws

# 拉上游（会 merge，冲突落在上面那 13 个文件里）
git subtree pull --prefix=src/FAST-LIVO2 https://github.com/hku-mars/FAST-LIVO2.git main -m "merge: FAST-LIVO2 upstream"
git subtree pull --prefix=src/rpg_vikit https://github.com/xuankuzcr/rpg_vikit.git master -m "merge: rpg_vikit upstream"

./scripts/build.sh        # 编译验证
git push
```

> 已知网络问题：这台机器上 `git clone/fetch` 走 GitHub 会报
> `GnuTLS recv error (-110)`。加 `-c http.version=HTTP/1.1` 即可。

## 想拆成 submodule（可选，不推荐）

如果以后要把两个算法包放到独立仓库，`~/backups/FAST-LIVO2.fork` 与
`~/backups/rpg_vikit.fork` 里保留了初始导入时的独立仓库（同样带上游历史），
可以直接 `git push` 到新仓库，再用 `git submodule add` 替换 `src/` 下的目录。
代价是多一层 clone 步骤，以及每次配置改动都要同时更新 submodule 指针。

## 提交约定

- 改机器人配置 → 只动 `src/fastlivo_bringup/config/robots/<robot>.yaml`
- 改算法参数 → 只动 `config/common/livo_base.yaml`
- 动上游代码 → 在提交信息里写清原因，保持一次提交只做一件事（便于下次 `subtree pull` 对齐）
- **提交信息用英文一句话**，例如 `chore: remove unnecessary media files`

## 仓库瘦身（已做）

上游仓库带着大体积媒体，与本项目无关。2026-11-29 做过一次历史裁剪：

| 移除 | 大小 |
|---|---|
| `src/FAST-LIVO2/Supplementary/LIVO2_supplementary.pdf`（论文） | 19 MB（历史里还留着 51MB/18MB 的旧版本，共 ~89 MB） |
| `pics/*.jpg`（上游演示场景照片） | ~15 MB（历史） |
| `docs/Screenshot ...png`（临时截图） | 0.9 MB |

结果：`.git` **115 MB → 11 MB**，提交历史从 86 条变 84 条（只删掉了空提交），上游提交全部保留。

保留的两个二进制：

- `src/FAST-LIVO2/pics/Framework.png`（1.7 MB）—— 上游 README 引用的框架图
- `src/time_sync/Time_syncV2_Share.zip`（6.1 MB）—— 同步板厂商资料 + 固件（本组资产，不是上游）

> `git subtree pull` 会把上游媒体重新带回来，之后再跑一次
> `./scripts/trim_upstream_media.sh` 并提交即可。

