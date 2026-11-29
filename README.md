# FAST-LIVO2 @ Jetson Orin NX（MID-360 + D455 + TimeSyncV2）

> 完整部署注意事项、踩坑记录与排查表见 **[docs/deployment_notes.md](docs/deployment_notes.md)**。

## 1. 当前状态

| 模块 | 状态 |
|---|---|
| MID-360 驱动 | ✅ `livox_ros_driver2`，`/livox/lidar` + `/livox/imu`，10Hz / 200Hz |
| 雷达时间同步 | ✅ TimeSyncV2 LOCAL 模式，PPS+RMC → `time_type=2`（硬件时间戳） |
| D455 驱动 | ✅ `realsense2_camera`（RSUSB 后端），RGB 640×480@30 |
| FAST-LIVO2 编译 | ✅ `fastlivo_mapping` |
| 纯 LiDAR（LIO） | ✅ 10Hz，无 IMU/LiDAR 不同步告警 |
| 完整 LIVO | ✅ VIO/里程计 ~20Hz，图像无积压、无丢帧告警 |
| 世界系重力对齐 | ✅ `uav/gravity_align_en: true`，消除物理 30° 俯角带来的点云倾斜 |
| 相机硬件触发 | ⚠️ D455 的 `inter_cam_sync_mode` 只作用于深度；RGB 仍 free-run（30Hz），靠时间戳对齐 |
| LiDAR↔Camera 外参 | ✅ 已填入标定值（`p_cam = Rcl * p_lidar + Pcl`），待实机投影验证 |

## 2. 工作空间

```
fast_livo_ws/
├── src/
│   ├── FAST-LIVO2/                 # 独立仓库（fork of hku-mars/FAST-LIVO2，分支 team/sophus12）
│   │   ├── config/mid360.yaml
│   │   ├── config/camera_d455.yaml
│   │   └── launch/mapping_mid360.launch
│   ├── rpg_vikit/                  # 独立仓库（fork of xuankuzcr/rpg_vikit）
│   ├── fastlivo_bringup/           # ★ 配置分层 + 启动 + 自检（换机器只加一个 robots/*.yaml）
│   │   ├── config/common|livo_base.yaml
│   │   ├── config/sensors/*.yaml
│   │   ├── config/robots/orin_nx_lab.yaml
│   │   ├── launch/bringup.launch
│   │   └── scripts/{preflight.sh,img_time_check.py}
│   └── time_sync/                  # 同步板资料 + 控制脚本
│       ├── scripts/time_sync_board.py
│       ├── scripts/run_livo.sh
│       └── README.md
├── scripts/                        # setup_host.sh（可复现 Sophus）/ build.sh / fork_init.sh / gen_livox_config.py
├── thirdparty/sophus/              # setup_host.sh 生成，不入库
├── docs/fork_layout.md             # 3 仓库布局 + submodule 迁移
├── build/  devel/
└── README.md
```

> 仓库布局见 **[docs/fork_layout.md](docs/fork_layout.md)**：
> `FAST-LIVO2` 与 `rpg_vikit` 是各自独立的 git 仓库（带真实上游历史），
> 其余属于本工作区仓库。`git clone` 走 GitHub 报 GnuTLS 错误时加 `-c http.version=HTTP/1.1`。

> `livox_ros_driver2` **不在本工作区编译**，直接复用
> `~/catkin_ws/fastlio_ws/src/livox_ros_driver2`（已编译）。
> `run_livo.sh` 会自动 `source ~/catkin_ws/fastlio_ws/devel/setup.bash`，
> 手动启动时请先 source 它。

## 3. 编译

Sophus 上游已删除旧的 `a621ff`（非模板）提交，这里改用 ROS Noetic 源的
**Sophus 1.2.1（header-only 模板版）**，放在 `thirdparty/sophus/install`，
并加了一个兼容头 `install/include/sophus/se3.h`：

```cpp
#pragma once
#include <sophus/se3.hpp>
using SE3 = Sophus::SE3d;
```

`rpg_vikit` / `FAST-LIVO2` 做了最小适配：
- `Sophus::SE3` → `Sophus::SE3d`
- `.rotation_matrix()` → `.rotationMatrix()`
- 去掉 `using namespace Sophus;`（避免与 `Eigen::Matrix/Vector` 名字冲突）
- `img_align.cpp` 显式 `using Sophus::Vector6d;`
- CMake 里 `${Sophus_LIBRARIES}` 改为 imported target `Sophus::Sophus`
- 编译加 `-DSOPHUS_DISABLE_ENSURES`：Sophus 1.2.x 用机器精度检查旋转矩阵正交性，
  标定值只保留 6 位小数（如 `0.866025`）会被误判并 abort，关闭断言避免崩溃

重新编译：

```bash
cd ~/catkin_ws/fast_livo_ws
./scripts/setup_host.sh      # 首次：装 apt 依赖 + 从 ros-noetic-sophus deb 生成 thirdparty/sophus
./scripts/build.sh           # 等价于下面三条，但自带 CMAKE_PREFIX_PATH
```

手工等价命令（了解原理时看）：

```bash
cd ~/catkin_ws/fast_livo_ws
source /opt/ros/noetic/setup.bash
export CMAKE_PREFIX_PATH=$PWD/thirdparty/sophus/install:$CMAKE_PREFIX_PATH
catkin_make -j4
```

> 每次重新编译都要带 `CMAKE_PREFIX_PATH`（Sophus 是本地安装，不会装到 /usr/local）。
> 如果以后把 `livox_ros_driver2` 放回本工作区编译，需要加 `-DROS_EDITION=ROS1`。

## 4. 运行

```bash
cd ~/catkin_ws/fast_livo_ws
./src/time_sync/scripts/run_livo.sh              # 带 rviz (robot=orin_nx_lab)
./src/time_sync/scripts/run_livo.sh rviz:=false  # 无 rviz
./src/time_sync/scripts/run_livo.sh img_en:=0    # 纯 LiDAR
ROBOT=lattepanda_a ./src/time_sync/scripts/run_livo.sh   # 换机器人配置
```

`run_livo.sh` 现在调用 `fastlivo_bringup/launch/bringup.launch`（配置分层版）。
不用一键脚本时：

```bash
rosrun fastlivo_bringup preflight.sh robot:=orin_nx_lab    # 启动前自检
roslaunch fastlivo_bringup bringup.launch robot:=orin_nx_lab img_time_offset:=0.147
rosrun fastlivo_bringup img_time_check.py        # 时间戳链路实测（默认期望 stamp-now≈0）
```

配置分层规则、新增机器步骤见 [src/fastlivo_bringup/README.md](src/fastlivo_bringup/README.md)。

脚本会依次：
1. 配置同步板：停输出 → `TIMEMODE LOCAL`（对齐本机）→ `RADAR MID360` → CAM1 30Hz
2. 测量板子-本机偏差 Δ（本次实测约 +0.14s，随 TCXO 漂移会变）
3. `roslaunch fast_livo mapping_mid360.launch img_time_offset:=Δ`
4. 相机起来后设置 `global_time_enabled=false`（D455 的 global time 在 Jetson 上不可靠）
5. Ctrl+C 时自动停掉同步板输出

单独手动启动：

```bash
# 同步板
python3 src/time_sync/scripts/time_sync_board.py start
python3 src/time_sync/scripts/time_sync_board.py measure

# 建图
roslaunch fast_livo mapping_mid360.launch img_time_offset:=0.145
```

## 5. 时间同步要点

```
同步板 LOCAL（每次 start 对齐本机时间）
  ├─ PPS+RMC(9600) → MID-360 → /livox/lidar（板子时间轴，硬件时间戳）
  └─ TRG 30Hz      → D455（RGB 实际 free-run，时间戳为本机时间）
```

- `TIMEMODE LOCAL <unix>` 只能整秒设置，板子时间与本机之间存在固定偏差 Δ，
  必须每次会话测一次，填到 `time_offset/img_time_offset`。
- 实测 Δ 会随板载 TCXO 漂移（20 分钟约 8ms，~7ppm），所以 `run_livo.sh` 每次都测。
- 相机用 `global_time_enabled=false` 后时间戳为本机时间，Δ 直接作为 `img_time_offset`。
- 若 Δ 填错超过约 0.1s，FAST-LIVO2 会持续 `Throw one image frame` 或卡住。

## 6. 待完成 / 注意

- [x] **LiDAR↔Camera 外参**：`Rcl`/`Pcl` 已填入 `config/mid360.yaml`
      （约定 `p_cam = Rcl * p_lidar + Pcl`）。
- [x] 相机内参已从 `camera_info` 写入 `config/camera_d455.yaml`（640×480）。
- [x] 点云 +30° 倾角：物理下俯安装 + 世界系=初始机体系，已开
      `uav/gravity_align_en: true` 做重力对齐（详见部署文档 §6.4）。
- [ ] 实机手持运动测试：静止场景看不出 VIO 跟踪质量，需要实际走动验证。
- [ ] 如需录包：`rosbag record /livox/lidar /livox/imu /camera/color/image_raw /aft_mapped_to_init /cloud_registered`
- [ ] D455 RGB 硬件触发暂不可用（`inter_cam_sync_mode` 只控制深度），
      如果以后换全局快门相机/IR 双目，可再启用板子触发。
- [ ] 性能：输入 30Hz、VIO ~20Hz，目前无积压；如长时间跑发现内存增长或掉帧，
      可把相机降到 15Hz 或继续调 `scale` / `patch_pyrimid_level`。

## 7. 常见问题

| 现象 | 处理 |
|---|---|
| 进程退出码 -6 / `Sophus ensure failed` | 标定矩阵 6 位小数舍入触发正交性断言；已加 `-DSOPHUS_DISABLE_ENSURES`，重编译即可 |
| `RS2_USB_STATUS_ACCESS` | udev 规则未生效，重新插拔 D455 或 `sudo udevadm control --reload-rules && sudo udevadm trigger` |
| 相机无图像 | 检查 `/camera/color/image_raw`；不要给 launch 传 `inter_cam_sync_mode`（apt 版不支持，RGB 也不跟随触发） |
| 雷达时间不是 UTC/epoch | 板子 `RADAR` 未启动或 `time_type=0`，执行 `time_sync_board.py start` |
| `Throw one image frame` | `img_time_offset` 与当前 Δ 差太多，重跑 `measure` 并更新 |
| 点云整体上翘 30° | 物理下俯安装；`uav/gravity_align_en: true` 后世界系对齐重力 |
| 编译找不到 Sophus | 重新编译时忘了 `export CMAKE_PREFIX_PATH=.../thirdparty/sophus/install` |
