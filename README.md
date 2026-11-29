# FAST-LIVO2 部署指南

本文面向"拿到一台新机器，从零装到能跑"。原理、踩坑的来龙去脉写在
[docs/deployment_notes.md](docs/deployment_notes.md)，配置分层的细节写在
[src/fastlivo_bringup/README.md](src/fastlivo_bringup/README.md)，这里只讲怎么做。

目前完整验证过的组合是 Jetson Orin NX 16GB（L4T R35.6.4，Ubuntu 20.04，ROS Noetic）
搭配 MID-360 和 D455。组内设备统一 noetic，所以 Jetson 要停在 JetPack 5.x；
刷成 JetPack 6（Ubuntu 22.04）的话这条链要整体重做。

## 1. 取代码

```bash
git clone git@github.com:Ives-Natsume/fastlivo.git ~/catkin_ws/fast_livo_ws
cd ~/catkin_ws/fast_livo_ws
```

FAST-LIVO2 和 rpg_vikit 已经以 subtree 的形式放在 `src/` 下，不需要再单独拉。
这个网络环境里 git 偶尔会报 `GnuTLS recv error (-110)`，在命令前加
`-c http.version=HTTP/1.1` 就能过。

## 2. 装依赖

```bash
./scripts/setup_host.sh
```

脚本做两件事：装 apt 依赖（realsense2_camera、pcl_ros、cv_bridge 等），以及把 ROS Noetic
源里的 Sophus 1.2.1 解包到 `thirdparty/sophus/install`。

上游要求的 Sophus 是已经取不到的非模板版（`git checkout a621ff`）。这里统一换成 1.2.1 的
header-only 版本，代码侧做了兼容（`SE3` → `SE3d`、`rotation_matrix()` → `rotationMatrix()`，
去掉 `using namespace Sophus`），并且编译时要带 `-DSOPHUS_DISABLE_ENSURES`——1.2.x 用机器精度
检查旋转矩阵正交性，标定值只要保留 6 位小数就会被判为非法旋转然后 abort。

离线机器需要先自己准备好 `ros-noetic-sophus` 的 deb。

同步板串口需要 dialout 权限，加完要重新登录才生效：

```bash
sudo usermod -aG dialout $USER
```

## 3. 编译

```bash
./scripts/build.sh
```

Sophus 装在 `thirdparty/sophus/install`，不在 /usr/local，所以不要直接 `catkin_make`，
脚本会带上 `CMAKE_PREFIX_PATH`。清空 build/devel 之后全新编译约 1 分 40 秒（Orin NX，-j8）。

## 4. 配置一台新机器

每台机器的差异只有几样：雷达网段、LiDAR↔Camera 外参、话题、传感器型号、启动时的 Δ。
它们集中在一个文件里，复制模板改这几项即可，不要复制 `common/` 和 `sensors/`：

```bash
cp src/fastlivo_bringup/config/robots/template.yaml \
   src/fastlivo_bringup/config/robots/lattepanda_a.yaml
```

`network.host_ip` 填主机的雷达网口 IP。当前那组 `Rcl`/`Pcl` 是按装配尺寸推算的，不是标定值，
误差约 ±5~10mm / ±1°，换机器必须重新量、并且做投影验证，不要照抄。

雷达网口是另一处配置：驱动只认自己包里的 `MID360_config.json`，和 robot yaml 是两份文件。
改了 IP 要同步过去，否则驱动会绑到一个不存在的地址上，安静地收不到任何包：

```bash
./scripts/gen_livox_config.py robot:=lattepanda_a --dry-run
./scripts/gen_livox_config.py robot:=lattepanda_a
```

算法参数在 `config/common/livo_base.yaml`，所有机器共用。改之前想清楚——这里一动，组内每台机器都跟着变。

## 5. 启动前自检

```bash
rosrun fastlivo_bringup preflight.sh robot:=orin_nx_lab
```

它检查包和二进制是否就位、主机 IP 是否真的在网卡上、`MID360_config.json` 是否和 yaml 一致、
同步板在不在、相机插没插、以及 Jetson 的功耗模式。有问题直接 FAIL，不会等到启动以后才发现没数据。

## 6. 运行

带同步板的一键启动：

```bash
ROBOT=orin_nx_lab ./src/time_sync/scripts/run_livo.sh
```

脚本会先把同步板设成 LOCAL 时基、起 MID-360 的 PPS/RMC、测一次 Δ，然后启动算法。
不想用脚本时手动等价于：

```bash
python3 src/time_sync/scripts/time_sync_board.py start
python3 src/time_sync/scripts/time_sync_board.py measure
./scripts/launch.sh robot:=orin_nx_lab img_time_offset:=0.145
```

`launch.sh` 会先跑一遍自检，再从 robot yaml 里读传感器配置传参。裸 `roslaunch` 读不到 yaml，
容易改完配置发现没生效，所以平时用这个入口。

## 7. 时间同步

没有 GNSS 时同步板工作在 LOCAL 模式，时钟由板载温补振荡器维持，长时间开会漂，不建议挂一整天。
它给 MID-360 供 PPS + RMC，雷达时间戳因此从"主机收包时刻"变成硬件时间（`time_type=2`）；
同时给 D455 供 30Hz 触发，但实测 D455 的 RGB 不跟随外部触发，只有深度响应，所以彩色流实际是自由运行的。

板子的 `TIMEMODE LOCAL <unix>` 只能整秒设置，所以板子时间和本机时间之间总有一个 0~1 秒的固定偏差 Δ，
每次开机都要重测，作为 `img_time_offset` 传进去：

```bash
python3 src/time_sync/scripts/time_sync_board.py measure
```

RGB 自由运行时 `img_time_offset` 就等于 Δ。相机这一侧还有一段没被补偿的误差：关掉 `global_time_enabled`
之后时间戳属于 librealsense 的 HARDWARE_CLOCK 域，只是近似映射到本机时间，可以这样量：

```bash
rosrun fastlivo_bringup img_time_check.py
```

## 8. 验收

接上硬件跑起来之后，四条都满足才算部署完成：

| 检查 | 期望 |
|---|---|
| 启动日志 | `Throw one image` 和 `Image need Jumps` 都是 0 |
| 静止时的点云 | `/cloud_registered` 与相机图像投影对齐（看墙角、桌沿） |
| `rostopic hz /aft_mapped_to_init` | 约 20Hz，不掉帧 |
| 连续跑 10 分钟 | RSS 平稳，不持续增长 |

## 9. 常见问题

| 现象 | 先查什么 |
|---|---|
| 进程退出码 -6，日志 `Sophus ensure failed` | 编译没带 `-DSOPHUS_DISABLE_ENSURES`，用 `./scripts/build.sh` 重编 |
| 没有 `/livox/lidar` | `preflight.sh` 会报 IP 不一致；或雷达没上电、网线不对 |
| 相机无图 | 重新插拔 D455 让 udev 规则生效；确认 `enable_color:=true` |
| `Throw one image` 持续出现 | Δ 过期了，重新 `measure` 后重启 |
| 点云整体上翘 | 安装俯角导致，确认 `uav/gravity_align_en: true` |
| 编译找不到 Sophus | 没走 `./scripts/build.sh`，缺 `CMAKE_PREFIX_PATH` |

## 10. 仓库约定

配置改动只动 `src/fastlivo_bringup/config/robots/<robot>.yaml`；算法参数改 `config/common/livo_base.yaml`；
动上游代码要在提交信息里说明原因，保持一次提交只做一件事。

上游更新用 subtree：

```bash
git subtree pull --prefix=src/FAST-LIVO2 https://github.com/hku-mars/FAST-LIVO2.git main
git subtree pull --prefix=src/rpg_vikit https://github.com/xuankuzcr/rpg_vikit.git master
./scripts/trim_upstream_media.sh   # 上游会把论文 PDF 和演示图带回来
```

提交信息用英文，简要说明做了什么。仓库布局和上游同步的细节见 [docs/fork_layout.md](docs/fork_layout.md)。
