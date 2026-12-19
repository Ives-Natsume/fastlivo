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
| `scripts/fetch_bag.sh` | 从采集机拉取 bag（断线续传 + md5 校验） |
| `scripts/replay_bag.sh` | 不接硬件回放 bag（自动还原录制时的 `robot` / 时间偏移） |
| `scripts/check_bag_sync.py` | 检查 bag 的时间戳断点，估算 Xsens 到 Livox IMU 的时间偏移 |
| `scripts/save_pcd.sh` | 回放并批量保存赋色 PCD（可多 offset 对比） |
| `scripts/view_pcd.sh` | 用 RViz 查看保存的赋色 PCD |
| `scripts/compare_pcd.py` | 对比多组赋色 PCD 的颜色一致性 |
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

> 当前 `lattepanda_a` 的实际配置：**MID360 @ 192.168.1.160** + **Xsens MTi-630**
> 作为 IMU（`/imu/data`）。Xsens 的驱动参数、外参、时间戳/`imu_time_offset`、
> PPS 自检和 USB 注意事项见 `docs/deployment_notes.md` §6.5。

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

## 把 bag 拉回 server

```bash
./scripts/fetch_bag.sh --host go2-edu-1@192.168.5.14 \
    --fallback go2-edu-1@10.171.252.7 \
    /home/go2-edu-1/bags/fast_livo/xxx.bag
```

单流、不压缩（`rsync --append-verify`），断线重跑会从已有字节续传；
主地址失败自动切 `--fallback`；会顺带取同名 `.meta.txt` / `.record.log` /
`.launch.log`；默认传完做 md5 校验（`--no-verify` 可关）。

> 同一 WiFi 下实测 1/2/4/8 条 SSH 流都只有 ~10 MiB/s，瓶颈在链路，
> 多线程不会更快；25.7 GB 约 46 分钟。

## 回放 bag（无硬件）

```bash
./scripts/replay_bag.sh                       # 回放 ~/bag/fast_livo 下最新的 bag
./scripts/replay_bag.sh /path/to/xxx.bag
./scripts/replay_bag.sh --rate 0.5 --rviz     # 慢放 + RViz
./scripts/replay_bag.sh --start 30 --duration 60
./scripts/replay_bag.sh --list                # 列出可用 bag
```

脚本只启动 `fastlivo_mapping`，不启动任何传感器驱动；只回放 bag 里的雷达、IMU
（话题由 `robots/<robot>.yaml` 的 `common/lid_topic` / `common/imu_topic` 决定）和
相机图像，忽略 bag 中录下的 `/aft_mapped_to_init`、`/cloud_registered`、`/tf` 等输出，
避免和新结果混在一起。

回放默认读取 `<bag>.meta.txt` 里的机器人配置和录制偏移，`--img-time-offset` /
`--imu-time-offset` 可分别覆盖。旧包缺少 `imu_time_offset` 时，用录制时的图像偏移计算
`-(img_time_offset + lidar_frame_delay)`；扫描多个图像偏移时仍用同一个录制基准。

默认 `--clock` + `use_sim_time`，RViz 时间轴与 bag 一致；没有 `DISPLAY` 时自动关闭 RViz。
bag 播完后算法默认继续运行（方便查看地图），`Ctrl+C` 退出；加 `--exit-on-end`
可在播完后自动退出。日志在 `~/.ros/replay_<时间>.log`。

回放时可以直接覆盖 VIO/LIO 权重和 XsensAid 开关，不需要改 YAML（也适用于
`launch.sh` 的 `key:=value` 透传参数）：

```bash
./scripts/replay_bag.sh --bag xxx.bag --img-point-cov 800   # 弱 VIO（默认 100）
./scripts/replay_bag.sh --bag xxx.bag --lio-only            # img_en=0，纯 LIO，不播图像
./scripts/replay_bag.sh --bag xxx.bag --dept-err 0.05 --beam-err 0.1 --min-eigen-value 0.0025
./scripts/replay_bag.sh --bag xxx.bag --xsens-attitude true --zupt true
```

对应 launch 参数：`img_en` / `lidar_en` / `img_point_cov` / `dept_err` /
`beam_err` / `min_eigen_value` / `xsens_attitude_enable` / `zupt_enable`；
留空或未传时沿用 `config/` 下 YAML 的默认值。
固定 RViz 视角/布局可用 `--rviz-config /path/fixed.rviz`（对应 launch 参数 `rviz_config`）。
需要离线分析里程计/赋色点云时加 `--record-outputs out.bag`，会同时录制
`/aft_mapped_to_init`、`/cloud_registered`、`/LIVO2/imu_propagate`。

### 检查 bag 时间同步

```bash
source /opt/ros/noetic/setup.bash
python3 scripts/check_bag_sync.py /path/to/recording.bag > sync.json
```

报告包含各话题的帧间隔、断点和时间戳回跳。两路 IMU 都存在且有足够运动时，用角速度
大小的相关性估算 `imu_time_offset_s`；窗口不足或估值不稳定时该字段为 `null`。
确认估值后可把它传给 `replay_bag.sh --imu-time-offset`。该检查只读取 bag，
时钟差统计也不能用于标定相机曝光时间。

### 导出 GS-SDF 同步 bag

```bash
./scripts/replay_bag.sh /path/to/recording.bag --no-rviz --rate 0.5 --exit-on-end \
    --gs-export-bag out/scene.bag --gs-export-period 0.1
```

每组消息使用同一个对齐后的测量时间。下游 `rosbag_to_colmap.py` 请选择：

| 参数 | 话题 |
|---|---|
| `--image_topic` | `/origin_img`（原始 BGR 图像） |
| `--image_pose_topic` | `/aft_mapped_to_init_cam`（相机光学坐标系在地图中的位姿） |
| `--point_topic` | `/cloud_registered_body`（去畸变的雷达坐标系点云） |
| `--point_pose_topic` | `/aft_mapped_to_init_lidar`（雷达坐标系在地图中的位姿） |

`/aft_mapped_to_init` 仍保留 IMU 位姿供分析。转换时用录制分辨率对应的相机内参和畸变系数；
两路传感器位姿已应用外参。导出要求启用 LiDAR 和图像，输出在节点正常结束时从
`.bag.active` 完成写入，已有输出文件不会被覆盖。

## 保存赋色点云（PCD）

FAST-LIVO2 只在节点正常退出时写一次 PCD（`pcd_save/interval < 0`）。
`save_pcd.sh` 会回放 bag、等算法排空队列、给 `fastlivo_mapping` 发 SIGINT，
再把 `all_raw_points.pcd` / `all_downsampled_points.pcd` / `lidar_poses.txt`
移到输出目录。**不会改 `livo_base.yaml`**，参数通过 launch arg 覆盖。

```bash
# 默认质量优先：dense_map_en=true、point_filter_num=1、0.02m 体素
./scripts/save_pcd.sh --bag ~/bag/fast_livo/xxx.bag --offset 0.23

# 同一个 bag 扫两个 img_time_offset（IMU 时基固定为 meta 记录的物理值）
./scripts/save_pcd.sh --offset 0.2304 --offset 0.1904

# 完全按 livo_base.yaml 的参数
./scripts/save_pcd.sh --offset 0.2304 --pcd-default

# 输出：src/FAST-LIVO2/Log/pcd_eval/<bag 名>/offset_<值>/
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--bag` | `~/bag/fast_livo` 下最新 | bag 路径 |
| `--offset` | meta 里的 `img_time_offset` | 可重复，每个值单独回放一次 |
| `--leaf` | 0.02 | `filter_size_pcd`，输出体素 |
| `--point-filter` | 1 | `preprocess/point_filter_num`，1=不抽点 |
| `--imu-offset` | 由回放读取录制偏移（旧包用录制图像偏移推算） | 没有元数据时，多 offset 对比请显式指定 |
| `--pcd-default` | 关 | 不覆盖 yaml 里的算法参数 |
| `--pcd-type` | 0 | 0=world，1=body |
| `--rate` / `--start` / `--duration` | 1.0 / 0 / 全包 | 同 `replay_bag.sh` |

> 8–9 M 点的原始 PCD 约 130 MB/组，0.02 m 降采样约 25 MB。
> 底层由 `bringup.launch` 的 `dense_map_en` / `pcd_save_en` /
> `filter_size_pcd` / `point_filter_num` 参数注入。

## 查看 / 对比 PCD

```bash
./scripts/view_pcd.sh                        # 最新一组 offset，降采样云
./scripts/view_pcd.sh --offset 0.1904 --kind raw
./scripts/view_pcd.sh --cloud /path/a.pcd --frame map
./scripts/view_pcd.sh --stop
```

`view_pcd.sh` 用 `pcl_ros/pcd_to_pointcloud` 把 PCD 发成 `/cloud_pcd`
（`sensor_msgs/PointCloud2`，frame `camera_init`），RViz 用
`src/FAST-LIVO2/rviz_cfg/pcd_view.rviz`（PointCloud2 + RGB8）。

```bash
# 体素内颜色一致性（越小越好），可选输出对比图
./scripts/compare_pcd.py DIR_A DIR_B --label 0.2304 --label 0.1904 --render
```

指标是"同一体素内各点 RGB 到体素均值的距离"，默认在 1/2/3/5 cm
四个尺度上计算，避免单一尺度受纹理本身影响；`--render` 需要 matplotlib。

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

