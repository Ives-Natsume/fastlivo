# FAST-LIVO2 部署指南

具体配置细节在[src/fastlivo_bringup/README.md](src/fastlivo_bringup/README.md)

测试设备：Jetson Orin NX 16GB（L4T R35.6.4）/ LattePanda Sigma，Ubuntu 20.04，ROS Noetic + MID360/MID360S + D455 + TimeSyncV2

## 准备工作

### 克隆仓库

请根据需要调整路径，本仓库按照飞书文档约定进行编写（即 ros 工作区统一在 `~/catkin_ws/xxx_ws` 下）

```bash
git clone git@github.com:Ives-Natsume/fastlivo.git ~/catkin_ws/fast_livo_ws

cd ~/catkin_ws/fast_livo_ws
./scripts/setup_host.sh
```

`setup_host.sh` 将安装 realsense 相关的 apt 依赖，并把 ROS Noetic 源里的 Sophus 1.2.1 解包到 `thirdparty/sophus/install`

官方仓库要求的 Sophus 是已经取不到的非模板版（`git checkout a621ff`），因此这里统一换成 1.2.1 的 header-only 版本，并做了适配（未改动算法逻辑）

### 权限检查

同步板串口需要 dialout 权限，执行以下命令添加，添加后需要退出登录/重启后生效

```bash
sudo usermod -aG dialout $USER

# 如果生效会打印 dialout
groups | grep dialout
```

### livox 驱动

为了避免重复编译，本仓库不包含 livox 驱动，如果待部署环境内无 livox 驱动，按以下流程编译

```bash
# 编译 Livox-SDK
mkdir ~/catkin_ws/livox_ws/src
cd ~/catkin_ws/livox_ws/src
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd ./Livox-SDK2/
mkdir build
cd build
cmake .. && make -j
sudo make install

# 编译 livox_ros_driver2，请确保已激活 ros 环境
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ~/catkin_ws/livox_ws/src/livox_ros_driver2
cd ~/catkin_ws/livox_ws/src/livox_ros_driver2
./build.sh ROS1
```

## 编译

请注意路径根据具体情况调整

```bash
cd ~/catkin_ws/fast_livo_ws
./scripts/build.sh
```

Sophus 在 `thirdparty/sophus/install`，不在 /usr/local，所以无法直接 `catkin_make`，该脚本已经包含所有必要参数，无需配置

## 脚本一览

| 脚本 | 用途 |
|---|---|
| `scripts/set_robot.sh` | 设置/查看当前机器人（写 `.fastlivo_robot`） |
| `scripts/setup_host.sh` | 安装 apt 依赖，解包本地 Sophus |
| `scripts/build.sh` | 带 `CMAKE_PREFIX_PATH` 的 `catkin_make` |
| `scripts/launch.sh` | 自检 + 启动（自动处理 DISPLAY / `rviz:=false`） |
| `scripts/record_bag.sh` | 无 RViz 启动 + 录包，生成 `.meta.txt` |
| `scripts/check_lidar_sync.sh` | 校验 MID-360 / MID-360S 是否真正锁定 PPS/RMC |
| `scripts/gen_livox_config.py` | 由机器人配置生成雷达驱动网络配置（`MID360_config.json` / `MID360s_config.json`） |
| `src/time_sync/scripts/run_livo.sh` | 同步板 + 测 Δ + FAST-LIVO2 一键启动 |

## 新机器配置

不同机器的差异主要为：
 - 雷达网段
 - LiDAR/Camera 外参
 - ros topic
 - 传感器型号
 - 时间差 delta

直接复制模板根据具体情况修改即可，这里是一个例子：

```bash
cp src/fastlivo_bringup/config/robots/template.yaml \
   src/fastlivo_bringup/config/robots/my_robot.yaml
```
配置内的参数按照具体情况填写即可，填写后将其设置为当前机器人：

```bash
./scripts/set_robot.sh my_robot
```

注意雷达 IP 要和 livox_ros_driver2 中的配置一致（MID-360 用 `MID360_config.json`，
MID-360S 用 `MID360s_config.json`），否则后续的启动检查会报错；
网段变化后运行 `./scripts/gen_livox_config.py` 同步驱动配置。

livo 算法参数在 `config/common/livo_base.yaml`

### 配置指定方式

机器人配置由工作区根目录的 `.fastlivo_robot` 决定，文件内容只有一行配置名称，用法如下：

```bash
./scripts/set_robot.sh lattepanda_a   # 写入 .fastlivo_robot
./scripts/set_robot.sh --show         # 查看当前配置
./scripts/set_robot.sh --list         # 列出可用配置
```

如果想要切换配置，准备好 yaml 后重新执行 `./scripts/set_robot.sh <robot>` 即可。如果只是修改当前配置参数，无需执行任何操作

## 运行

`set_robot.sh` 之后，执行该命令做启动前检查，包括各传感器连通性、同步板状态、二进制文件等：

```bash
rosrun fastlivo_bringup preflight.sh
```

带同步板的 LOCAL 时基一键启动：

```bash
./src/time_sync/scripts/run_livo.sh
```

> SSH 没有图形转发时，RViz 会报 `qt.qpa.xcb: could not connect to display` 并以 `-6` 退出。
> `scripts/launch.sh` / `run_livo.sh` 会自动复用本机图形会话；没有可用 DISPLAY 时自动加 `rviz:=false`。
> 直接 `roslaunch` 时请显式加 `rviz:=false`，或使用 `ssh -X`。

该脚本会先把同步板设成 LOCAL 时基，开启 MID-360 / MID-360S 的 PPS/RMC 并测量时间差，然后启动算法

## 录包（无 RViz）

```bash
./scripts/record_bag.sh                  # 启动 + 录到 Ctrl+C，bag 在 ~/bags/fast_livo/
./scripts/record_bag.sh --duration 120   # 录 2 分钟
./scripts/record_bag.sh --no-launch      # 系统已在运行，只录包
./scripts/record_bag.sh --no-timesync    # 不启动同步板，仅启动驱动/算法
./scripts/record_bag.sh --raw-only       # 只录原始传感器话题
```

默认录制 `/livox/lidar`、`/livox/imu`、`/camera/color/image_raw`、`/camera/color/camera_info`、
`/tf`、`/tf_static`、`/aft_mapped_to_init`、`/cloud_registered`、`/LIVO2/imu_propagate`；`/path` 会随时间线性膨胀，默认不录制，需要时可用 `--topics` 添加。
每个 bag 旁边会生成 `.meta.txt`（含 `img_time_offset`、git commit、`rosbag info`）。

原始 RGB 图约 27 MB/s，10 分钟约 16 GB；可用 `--lz4` 压缩，`--min-space` 控制磁盘下限。

## 时间同步

没有 GNSS 时同步板工作在 LOCAL 模式，时钟源为板载温补振荡器，不建议长时间开启。
同步板给 MID-360 / MID-360S 提供 **PPS + RMC**，雷达时间戳应为 `time_type=2`。

**同步线接线**：MID-360 / MID-360S 必须同时收到有效 RMC 才会建立硬件时基。同步板板端 `LIDAR` 的
`TX` 就是 RMC 输出，要接到航插线的 `GPS`（M12 pin10 / GPS IN）；只接 `PPS` + `GND` 时
雷达侧 `time_sync_type` 仍为 0（点云和网络却正常，容易误判）。接线细节见
[`src/time_sync/README.md`](src/time_sync/README.md)。

换线或怀疑同步时，先停止 `livox_ros_driver2`，再运行：

```bash
./scripts/check_lidar_sync.sh
```

正常应看到 `time_sync_type=2`、`last_sync_time` 每秒更新；未同步时脚本会提示检查
`TX → GPS IN`、`PPS → pin8`、`GND → pin2/3`。

> 雷达型号由 `sensors.lidar` 选择：`mid360` / `mid360s`。MID-360S 会自动切换
> `msg_MID360s.launch` + `MID360s_config.json`；`run_livo.sh` 会按
> `time_offset.lidar_frame_delay` 补偿帧头延迟（MID-360S 实测 0.18s）。

同步板同时给 D455 传入 30Hz 外部流，但实际测试发现外部流只能控制深度相机，该问题为上游 realsense 驱动问题，本地无法解决

## 验证

部署后，检查以下内容：

| 检查 | 期望 |
|---|---|
| 启动日志 | `Throw one image` 和 `Image need Jumps` 均为 0 |
| 静止时的点云 | 地面水平；当前扫描帧在相机前方，`/cloud_registered` 投到图像后与桌沿/墙角对齐 |
| `rostopic hz /aft_mapped_to_init` | 约 20Hz |
| 10min 运行 | RSS 稳定 |

