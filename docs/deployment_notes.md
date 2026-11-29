# FAST-LIVO2 部署与时间同步说明（MID-360 + D455 + TimeSyncV2）

> 环境：Jetson Orin NX 16GB，L4T R35.6.4（JetPack 5.1.x 线），Ubuntu 20.04，ROS Noetic
> 工作区：`~/catkin_ws/fast_livo_ws`
> 最后更新：2026-11-28

---

## 1. 系统拓扑

```
                 ┌──────────────── TimeSyncV2 (LOCAL 时基) ────────────────┐
                 │  USB CDC (/dev/ttyACM0)  ← 配置/状态                    │
                 │  LIDAR 口: TX/RX/PPS/GND → MID-360 M12 pin10/pin8/GND   │
                 │  CAMER1  : GND/TRG       → D455 9-pin pin9/pin5 (1.8V)  │
                 └─────────────────────────────────────────────────────────┘
                                      │
   MID-360 (192.168.1.160) ── eth0 (192.168.1.50) ──┐
   /livox/lidar (CustomMsg, 10Hz)                    │
   /livox/imu   (200Hz)                              ├─→ FAST-LIVO2 (fastlivo_mapping)
   D455 ── USB3 ── /camera/color/image_raw (640×480@30) ┘
```

关键角色：
- **同步板**：给 MID-360 提供 PPS + RMC，使雷达时间戳从“主机收包时刻”变成硬件时间；
  同时给 D455 提供 30Hz 触发（实测 RGB 不响应，见 §4.4）。
- **MID-360**：LiDAR + 内置 IMU，二者同一时钟、同一坐标系。
- **D455**：只使用彩色相机（VIO 用灰度），时间戳由驱动映射到本机时间。
- **FAST-LIVO2**：LIO 10Hz，VIO/里程计约 20Hz。

---

## 2. 同步板（TimeSyncV2）使用说明

### 2.1 接线与电平

| 板子端口 | 接到 | 说明 |
|---|---|---|
| `LIDAR`：`TX/RX/PPS/GND` | MID-360 M12 12P：`TX→pin10(GPS IN)`、`PPS→pin8`、`GND→pin2/3` | 3.3V LVTTL，9600 8N1；**`3V3` 不要接** |
| `CAMER1`：`GND/TRG` | D455 外部同步口：`TRG→pin5(SYNC)`、`GND→pin9` | **1.8V 逻辑** |
| `LEVEL` | 只打开 **1V8** | 两个都拨会关闭输出；不要拨 3V3（D455 同步口内部上拉到 1.8V） |

### 2.2 时间模式

- 没有 GNSS 时使用 **LOCAL**：板载 TCXO 维护连续本地日历，PPS 与 RMC 共用同一秒参考。
- `TIMEMODE LOCAL <unix>` 的秒值在**板内 PPS 边沿**生效，只能整秒设置。
- 因此板子时间与本机时间之间存在一个固定偏差 **Δ**（0~1s），且会随 TCXO 缓慢漂移
  （实测 20 分钟约 8ms，~7ppm）。
- **每次会话必须重新测 Δ**，否则 FAST-LIVO2 的图像/雷达时间切割会出错。
- 板子断电后本地日历不继续走时，下次开机要重新 `start`。

### 2.3 控制脚本

`src/time_sync/scripts/time_sync_board.py`（纯标准库，无需 pyserial）

```bash
python3 time_sync_board.py status    # 只读查询
python3 time_sync_board.py start     # 停输出 → LOCAL → RADAR MID360 → CAM1 30Hz → SAVE
python3 time_sync_board.py measure   # 测 Δ（板子时间 - 本机时间）
python3 time_sync_board.py stop      # 关相机/雷达/LINK
python3 time_sync_board.py raw "TIME"
```

`start` 的顺序很重要（板子要求改时间模式前先停输出）：

```
DISABLE → RADARARM 0 → LINKARM 0
TIMEMODE LOCAL <now+1>  (等 ~2s)
RADAR MID360 → RADARARM 1
CAMCFG 1 30000 0 100000 → CAMENABLE 1 1
SAVE
```

### 2.4 Δ 的测量原理

轮询 `TIME`（约 6ms 一次），检测 `time_now` 跳变（对应板内 PPS 边沿），
取前后两次采样的中点作为边沿时刻：

```
Δ = 跳变后的 time_now(整秒) - 边沿对应的本机时刻
```

实测 `std` 约 0.5~2.3ms。`run_livo.sh` 每次启动都会重新测 Δ，并作为
`img_time_offset` 传给 FAST-LIVO2。

### 2.5 常见坑

- **修改时间模式/日期前必须停掉所有输出**，否则返回 `ERR`。
- `CAMCFG` 会关闭该通道并清除启动请求，之后必须再发 `CAMENABLE`。
- 网页/脚本断开不会自动停止输出，必须显式 `stop`。
- 物理Level拨杆切换会清除相机启动请求，需要重新 `CAMENABLE`。
- 板子固件 `20261020_CFG1`，资料包里还有 `20261123_DPLL2`（需 ST-Link 升级，未做）。
- USB CDC 设置：115200 8N1，命令以 **CRLF** 结尾，建议开 DTR。

---

## 3. MID-360 驱动（livox_ros_driver2）

### 3.1 复用 fastlio_ws 的驱动

本工作区**不再重复编译** driver2，直接使用：

```
~/catkin_ws/fastlio_ws/src/livox_ros_driver2
~/catkin_ws/fastlio_ws/devel/lib/livox_ros_driver2/livox_ros_driver2_node
```

`run_livo.sh` 会自动 `source ~/catkin_ws/fastlio_ws/devel/setup.bash --extend`。
手动启动时必须先 source 它，否则 `$(find livox_ros_driver2)` 找不到。

### 3.2 时间戳机制（很重要）

驱动源码 `src/comm/pub_handler.cpp`：

```cpp
if (data->time_type != kTimestampTypeNoSync) is_timestamp_sync_ = true;
...
uint64_t GetEthPacketTimestamp(uint8_t type, ...) {
  if (type == PTP || type == GPS) return time.stamp;      // 用雷达硬件时间
  return std::chrono::high_resolution_clock::now()...;    // 否则用主机收到时刻
}
```

- 没有同步板时：`time_type=0`，每个 UDP 包用**主机收包时刻**打时间戳，
  逐点时间带网络到达抖动；帧切分按主机单调时钟。
- 接同步板并启动雷达后：`time_type=2`，使用雷达硬件时间，逐点时间无网络抖动，
  10Hz 帧切分落在雷达时间轴的 100ms 边界上。
- 实测对比：同步后 `/livox/lidar` 头时间与发布时刻只差约 6ms（无同步时约 145ms 且抖动）。

验证方法：直接抓 UDP 56301 包头（`time_type` 应从 0 变成 2）。

### 3.3 驱动外参

`config/MID360_config.json` 里的 `extrinsic_parameter` 全是 0，且驱动代码里：

```cpp
packet.extrinsic_enable = false;
```

所以**驱动不会对点云做任何旋转/平移补偿**。雷达的 30° 俯角是物理安装角，
在 FAST-LIVO2 里由世界系/重力对齐处理（见 §6.4），不要在驱动里加补偿，
否则会与相机外参不一致。

### 3.4 网络

- 雷达 `192.168.1.160`，主机 `eth0 = 192.168.1.50`，`MID360_config.json` 的
  `host_net_info` 必须与主机 IP 一致。
- 高负载时建议调大 UDP 接收缓冲（当前 `rmem_max=212992`）：
  ```bash
  sudo sysctl -w net.core.rmem_max=8388608
  sudo sysctl -w net.core.netdev_max_backlog=20000
  ```
  （本次测试没有丢包，但不是所有负载下都安全。）

---

## 4. RealSense D455

### 4.1 安装

```bash
sudo apt install ros-noetic-realsense2-camera ros-noetic-librealsense2 \
                 ros-noetic-ddynamic-reconfigure
```

apt 版 `librealsense2 2.50` 是 **RSUSB(libusb) 后端**（已核实 deb 只依赖 libusb，
无 v4l2 后端），正好适合 Jetson 未打 RealSense 内核补丁的环境。

**udev 规则**：apt 包里有 `/lib/udev/rules.d/60-ros-noetic-realsense2-camera.rules`，
但设备如果在装驱动之前就插着，规则不会自动生效。处理：重新插拔 D455，或

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

否则会报 `RS2_USB_STATUS_ACCESS` / `failed to set power state`。

`v4l-utils` 不是必须的。

### 4.2 启动参数

```bash
roslaunch realsense2_camera rs_camera.launch \
  enable_color:=true color_width:=640 color_height:=480 color_fps:=30 \
  enable_depth:=false align_depth:=false enable_sync:=false \
  enable_gyro:=false enable_accel:=false
```

### 4.3 时间戳与 global time

- 相机时间戳必须**近似落在本机时间轴**上，才能用 `img_time_offset = Δ` 换算到板子时间。
  注意：关掉 global time 后，戳属于 librealsense 的 **HARDWARE_CLOCK** 域（驱动只做近似映射），
  残余偏差/漂移要用 `rosrun fastlivo_bringup img_time_check.py --expect-offset <Δ>` 实测。
- D455 的 `global_time_enabled` 在 Jetson/RSUSB 上**不可靠**（曾出现时间戳比主机快数秒），
  因此 `run_livo.sh` 在相机启动后执行：
  ```bash
  rosrun dynamic_reconfigure dynparam set /camera/rgb_camera global_time_enabled false
  ```
- 关闭后日志会出现：
  ```
  [WARN] frame's time domain is HARDWARE_CLOCK. Timestamps may reset periodically.
  ```
  这是正常的；如果中途重启相机流导致时间基跳变，重启一次 `run_livo.sh` 即可。

### 4.4 硬件触发（实测限制）

- `inter_cam_sync_mode` 只出现在 `/camera/stereo_module`（深度）的
  dynamic_reconfigure 里；设成 2 后**彩色流仍以 30Hz 自由运行**，
  停掉板子 CAM1 触发彩色也不停。D455 的 RGB 外触发在当前固件/驱动组合下不可用。
- 因此当前方案：RGB 自由运行 30Hz，靠时间戳对齐；板子 CAM1 触发实际未被使用
  （保留给未来的全局快门相机/IR 双目）。
- 不要给 `rs_camera.launch` 传 `inter_cam_sync_mode`：apt 版 2.3.2 的 launch
  没有这个 arg，会报未定义参数。

### 4.5 内参

来自 `/camera/color/camera_info`（640×480）：

```
fx=385.72296  fy=385.22275  cx=324.08112  cy=246.68619
D=[-0.05501022, 0.06486291, 0.00067352, 0.00031967, -0.02090929]  # k1,k2,p1,p2,k3
```

已写入 `config/camera_d455.yaml`（vikit radtan 只用前 4 个，k3 忽略）。

---

## 5. FAST-LIVO2 编译（Sophus 兼容）

### 5.1 背景

FAST-LIVO2 上游要求 Sophus 的非模板版（`git checkout a621ff`，头文件 `sophus/se3.h`），
但 `strasdat/Sophus` 已经重写历史，**旧提交和 v1.0.0 之前的非模板代码都取不到了**。
这里改用 ROS Noetic 源里的 **Sophus 1.2.1（header-only 模板版）**，
由 `./scripts/setup_host.sh` 从 `ros-noetic-sophus` deb 解包生成（可复现），放在：

```
thirdparty/sophus/install/        # 从 ros-noetic-sophus deb 解出来的 include/share
thirdparty/sophus/install/include/sophus/se3.h   # 兼容头
```

兼容头内容：

```cpp
#pragma once
#include <sophus/se3.hpp>
using SE3 = Sophus::SE3d;
```

### 5.2 代码适配

`rpg_vikit` / `FAST-LIVO2` 做了最小修改：

1. `Sophus::SE3` → `Sophus::SE3d`（`homography.h/cpp`、`output_helper.h/cpp`）
2. `.rotation_matrix()` → `.rotationMatrix()`（`vio.cpp`、`homography.cpp`）
3. 去掉 `using namespace Sophus;`（否则 `Matrix`/`Vector` 与 Eigen 冲突）
4. `img_align.cpp` 显式 `using Sophus::Vector6d;`
5. CMake 里 `${Sophus_LIBRARIES}` 改为 imported target `Sophus::Sophus`
6. **加 `-DSOPHUS_DISABLE_ENSURES`**（FAST-LIVO2 / vikit_common / vikit_ros）

### 5.3 为什么必须关 Sophus ensure

Sophus 1.2.1 的 `SO3(Matrix3d)` 用**机器精度**检查正交性：

```cpp
return (R*R.transpose() - I).norm() < Constants<Scalar>::epsilon();  // 2.22e-16
```

标定矩阵通常只保留 6 位小数，例如 `0.866025`，其正交误差约 **9.9e-7**，
会被判为非法旋转并 `abort()`（进程退出码 -6，日志 `Sophus ensure failed ... so3.hpp:472`）。
关闭 ensure 后，后续重新标定即使只有 6 位小数也不会崩。
（同时 `mid360.yaml` 里 Rcl 的 `0.866025` 已换成精确值 `0.8660254037844386`。）

### 5.4 编译命令

```bash
cd ~/catkin_ws/fast_livo_ws
source /opt/ros/noetic/setup.bash
export CMAKE_PREFIX_PATH=$PWD/thirdparty/sophus/install:$CMAKE_PREFIX_PATH
catkin_make -j4
```

> 每次重编译都要带 `CMAKE_PREFIX_PATH`（Sophus 是本地安装，不在 /usr/local）。
> 若把 `livox_ros_driver2` 放回本工作区编译，需加 `-DROS_EDITION=ROS1`。

---

## 6. FAST-LIVO2 配置

### 6.1 `config/mid360.yaml`

| 字段 | 值 | 说明 |
|---|---|---|
| `common/img_topic` | `/camera/color/image_raw` | D455 彩色 |
| `common/lid_topic` | `/livox/lidar` | CustomMsg |
| `common/imu_topic` | `/livox/imu` | 200Hz |
| `preprocess/lidar_type` | 1 | Livox |
| `preprocess/scan_line` | 4 | `line < N_SCANS` 的过滤上界；MID-360 的 line 为 0~3，填 4 或 6 都能全过，填 <4 会丢线（与精度无关） |
| `preprocess/blind` | 0.5 | MID-360 近距盲区约 0.1m；0.5 会丢掉 0.5m 内所有点，室内近距建图建议 0.2~0.3 |
| `preprocess/point_filter_num` | 2 | 20 万点/s，抽稀降低负载 |
| `time_offset/img_time_offset` | ≈Δ（脚本自动覆盖） | 见 §2.4 |
| `uav/gravity_align_en` | **true** | 世界系重力对齐，见 §6.4 |

### 6.2 外参方向（务必确认）

- `extrin_calib/extrinsic_T/R`：**LiDAR → IMU(body)**，与 FAST-LIO 约定一致。
  MID-360 用出厂值：
  ```yaml
  extrinsic_T: [-0.011, -0.02329, 0.04412]
  extrinsic_R: [1,0,0, 0,1,0, 0,0,1]
  ```
- `extrin_calib/Rcl`、`Pcl`：**LiDAR → Camera**，即 `p_cam = Rcl * p_lidar + Pcl`。
  当前值由**装配尺寸推算**（`extrinsic_calculator.py`），不是标定值，
  误差约 ±5~10mm / ±1°，尚未做投影验证：
  ```yaml
  Rcl: [0.000000, -1.000000, 0.000000,
        -0.500000, 0.000000, -0.8660254037844386,
        0.8660254037844386, 0.000000, -0.500000]
  Pcl: [-0.011500, -0.070072, -0.079921]
  ```
- 如果标定工具给的是反方向（`p_lidar = R * p_cam + t`），需要转置/求逆后再填。
- 不要在驱动里给雷达点云加旋转补偿，否则会与这里的相机外参不一致。

### 6.3 相机内参

见 `config/camera_d455.yaml`（§4.5）。如果改用 IR 双目，需要同时换 `img_topic`
和这组内参/外参。

### 6.4 点云 +30° 仰角问题（已定位）

现象：rviz 里点云/地面看起来向上翘约 30°。

定位过程与结论：

1. **不是驱动补偿**：
   - `MID360_config.json` 的 `extrinsic_parameter.pitch` 一直是 0（git 历史可查）；
   - 驱动代码 `packet.extrinsic_enable = false`，JSON 外参根本不会作用到点云。
2. **雷达确实物理下俯约 30°**：
   静止时 `/livox/imu` 平均加速度 `[-0.494, 0, +0.865] g`，
   与雷达 +z 轴夹角 **29.76°**。
3. **真正原因**：FAST-LIVO2 默认把初始机体（雷达）系当作世界系
   （`IMU_Processing` 里 `rot_end = I`，重力向量表达在机体系），
   地面在世界系里自然呈现 +30° 倾角。
4. **修复**：`uav/gravity_align_en: true`。初始化后 `gravityAlignment()` 会把
   状态/重力旋转到世界 z 与重力对齐，日志出现：
   ```
   Gravity Alignment Starts
   Gravity Alignment Finished
   ```
   点云/地面在 rviz 中恢复水平，VIO/相机外参不受影响（外参是雷达-相机相对量）。
   若想保留“初始机体系为世界系”的行为，把该项设回 `false`。

### 6.5 launch

`launch/mapping_mid360.launch` 参数：

| arg | 默认 | 说明 |
|---|---|---|
| `rviz` | true | 是否开 rviz |
| `start_lidar_driver` | true | 启动 `/livox/*` |
| `start_camera_driver` | true | 启动 D455 |
| `img_en` | 1 | 0 = 纯 LIO |
| `lidar_en` | 1 | |
| `img_time_offset` | 0.145 | 手动启动的默认值；`run_livo.sh` 会覆盖 |

---

## 7. 运行

### 7.1 一键启动（推荐）

```bash
cd ~/catkin_ws/fast_livo_ws
./src/time_sync/scripts/run_livo.sh              # 带 rviz
./src/time_sync/scripts/run_livo.sh rviz:=false  # 无 rviz
./src/time_sync/scripts/run_livo.sh img_en:=0    # 纯 LiDAR
ROBOT=lattepanda_a ./src/time_sync/scripts/run_livo.sh   # 换机器人配置
```

脚本流程：
1. 同步板：停输出 → LOCAL → RADAR MID360 → CAM1 30Hz → SAVE
2. 测 Δ（约 5s）
3. `roslaunch fastlivo_bringup bringup.launch robot:=<ROBOT> img_time_offset:=Δ`
4. （`global_time_enabled=false` 已由 launch 在节点启动前设置，不再用 dynparam）
5. Ctrl+C 自动停止板子输出

> 2026-11-29 起改为调用 `fastlivo_bringup`（配置分层版），旧入口
> `fast_livo/launch/mapping_mid360.launch` 仍然可用。见 `src/fastlivo_bringup/README.md`。

### 7.2 手动启动

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/fastlio_ws/devel/setup.bash --extend
source ~/catkin_ws/fast_livo_ws/devel/setup.bash --extend

# 启动前自检（网口/同步板/相机/功耗模式，5 秒）
rosrun fastlivo_bringup preflight.sh robot:=orin_nx_lab

python3 src/time_sync/scripts/time_sync_board.py start
python3 src/time_sync/scripts/time_sync_board.py measure
roslaunch fastlivo_bringup bringup.launch robot:=orin_nx_lab img_time_offset:=0.145
```

### 7.3 rviz

- 从桌面终端启动时需要 `DISPLAY`/`XAUTHORITY`（X11）：
  ```bash
  export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
  ```
- 建议看 `/cloud_registered`、`/aft_mapped_to_init`、`/rgb_img`。

### 7.4 录包

```bash
rosbag record /livox/lidar /livox/imu /camera/color/image_raw \
              /aft_mapped_to_init /cloud_registered
```

---

## 8. 已验证指标

| 项目 | 结果 |
|---|---|
| 雷达时间同步 | `time_type=2`，PPS/RMC 计数持续增长 |
| 雷达帧率 / IMU | 10Hz / 200Hz |
| 纯 LIO | 10Hz，无不同步告警 |
| 完整 LIVO | 相机 29Hz、VIO/里程计约 20Hz |
| 图像切割 | `Throw one image` = 0，`Image need Jumps` = 0 |
| Δ | 0.1363 ~ 0.1484（TCXO 漂移），脚本每次重测 |
| CPU | 约 1 核（Orin NX 8 核） |
| 静止长跑 RSS | 约 300~500MB（视觉地图/缓冲，长跑需观察） |

---

## 9. 故障排查

| 现象 | 原因 | 处理 |
|---|---|---|
| 进程退出码 -6 / `Sophus ensure failed` | 标定矩阵舍入导致正交性检查失败 | 已加 `-DSOPHUS_DISABLE_ENSURES`；或把 0.866025 写成精确值 |
| `RS2_USB_STATUS_ACCESS` / `failed to set power state` | RealSense udev 规则未生效 | 重新插拔 D455，或 `udevadm trigger` |
| 相机无图像 | 触发模式/参数错误 | 不要设 `inter_cam_sync_mode`；确认 `enable_color`、`global_time=false` |
| 图像时间戳跳变数秒 | D455 global time 不可靠 | `dynparam set /camera/rgb_camera global_time_enabled false` |
| `Throw one image frame` / 卡住 | `img_time_offset` 与当前 Δ 不符 | 重新 `measure`，用新 Δ 启动 |
| 雷达时间戳像 epoch 但逐点抖动 | 没有 PPS/RMC，驱动用主机收包时刻 | 启动同步板 `RADAR MID360` |
| 点云整体上翘 30° | 物理下俯安装 + 世界系=初始机体系 | `uav/gravity_align_en: true` |
| `Event loop is already running` / rviz 打不开 | 无 DISPLAY/XAUTHORITY | 导出 `DISPLAY=:0 XAUTHORITY=...` |
| `rospack find livox_ros_driver2` 失败 | 没 source fastlio_ws | `source ~/catkin_ws/fastlio_ws/devel/setup.bash --extend` |
| 编译找不到 Sophus | 忘了 `CMAKE_PREFIX_PATH` | `export CMAKE_PREFIX_PATH=$PWD/thirdparty/sophus/install:$CMAKE_PREFIX_PATH` |
| `control_transfer ... Resource temporarily unavailable` | RSUSB 后端常见警告 | 一般可忽略；频繁出现时检查 USB 线/供电 |

---

## 10. 待办与风险

- [ ] **实机手持运动测试**：静止场景无法验证 VIO 跟踪质量；需要走动并观察
      点云-图像配准、轨迹连续性、`Throw one image`。
- [ ] 如果彩色点云投影方向不对，复核 `Rcl` 方向（`p_cam = Rcl*p_lidar + Pcl`）
      或标定工具输出约定。
- [ ] 长跑内存：若 RSS 持续线性增长，开启 `local_map/map_sliding_en: true`
      或降低图像频率（15Hz）。
- [ ] 性能：输入 30Hz、VIO ~20Hz；若需要更高 VIO 频率，可降 `scale`/`patch_pyrimid_level`
      或换 IR 双目（全局快门）。
- [ ] 可选固件升级：`20261123_DPLL2`（ST-Link，升级后核对配置）。
- [ ] `net.core.rmem_max` 调大（高负载防丢包）。
