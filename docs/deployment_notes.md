# FAST-LIVO2 部署与时间同步说明（MID-360 / MID-360S + D455 + TimeSyncV2）

> 环境：Jetson Orin NX 16GB（L4T R35.6.4）/ LattePanda Sigma，Ubuntu 20.04，ROS Noetic
> 工作区：`~/catkin_ws/fast_livo_ws`
> 最后更新：2026-12-06
>
> 本文保留了 Orin NX 时期的完整调试记录。当前配置已迁移为
> `config/common` + `config/sensors` + `config/robots/<robot>.yaml` 分层结构，
> 日常使用以根目录 README 和 `src/fastlivo_bringup/README.md` 为准。

---

## 1. 系统拓扑

```
                 ┌──────────────── TimeSyncV2 (LOCAL 时基) ────────────────┐
                 │  USB CDC (/dev/ttyACM0)  ← 配置/状态                    │
                 │  LIDAR 口: TX/RX/PPS/GND → MID-360/MID-360S M12 12P    │
                 │  CAMER1  : GND/TRG       → D455 9-pin pin9/pin5 (1.8V)  │
                 └─────────────────────────────────────────────────────────┘
                                      │
   MID-360 / MID-360S (192.168.1.103) ── enp2s0 (192.168.1.50) ──┐
   /livox/lidar (CustomMsg, 10Hz)                    │
   /livox/imu   (200Hz)                              ├─→ FAST-LIVO2 (fastlivo_mapping)
   D455 ── USB3 ── /camera/color/image_raw (1280×800@30) ┘
```

关键角色：
- **同步板**：给 MID-360 / MID-360S 提供 PPS + RMC，使雷达时间戳从“主机收包时刻”变成硬件时间；
  同时给 D455 提供 30Hz 触发（实测 RGB 不响应，见 §4.4）。
- **MID-360 / MID-360S**：LiDAR + 内置 IMU，二者同一时钟、同一坐标系。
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

> **`TX` 是 RMC 输出，必须接。** MID-360 要同时收到 PPS 和有效 RMC 才会建立硬件时基；
> 只接 `PPS` + `GND` 时雷达侧 `time_sync_type` 仍然是 0，但点云和网络都正常，很容易误判。
> 换航插线时只需要 4 根以太网 + `GPS` + `PPS` + `GND`，其中 `GPS` 就是 M12 pin10
> （GPS IN），必须接到板端 `LIDAR` 的 `TX`。

### 2.2 时间模式

- 没有 GNSS 时使用 **LOCAL**：板载 TCXO 维护连续本地日历，PPS 与 RMC 共用同一秒参考。
- `TIMEMODE LOCAL <unix>` 的秒值在**板内 PPS 边沿**生效，只能整秒设置。
- 因此板子时间与本机时间之间存在一个固定偏差 **Δ**（取决于 LOCAL 整秒对齐的相位，
  可能为负），且会随 TCXO 缓慢漂移（实测 20 分钟约 8ms，~7ppm）。
- **每次会话必须重新测 Δ**，否则 FAST-LIVO2 的图像/雷达时间切割会出错。
- 板子断电后本地日历不继续走时，下次开机要重新 `start`。

### 2.3 控制脚本

`src/time_sync/scripts/time_sync_board.py`（纯标准库，无需 pyserial）

```bash
python3 src/time_sync/scripts/time_sync_board.py status    # 只读查询
python3 src/time_sync/scripts/time_sync_board.py start     # 停输出 → LOCAL → RADAR MID360 → CAM1 30Hz → SAVE
python3 src/time_sync/scripts/time_sync_board.py measure   # 测 Δ（板子时间 - 本机时间）
python3 src/time_sync/scripts/time_sync_board.py stop      # 关相机/雷达/LINK
python3 src/time_sync/scripts/time_sync_board.py raw "TIME"
```

`start` 的顺序很重要（板子要求改时间模式前先停输出）：

```
DISABLE → RADARARM 0 → LINKARM 0
TIMEMODE LOCAL <now+1>  (等 ~2s)
RADAR MID360 → RADARARM 1
CAMCFG 1 30000 0 100000 → CAMENABLE 1 1
SAVE
```

> 板端 `RADAR` 的 profile 名固定为 `MID360`；MID-360S 也使用同一 profile，
> 不要因为型号不同去改同步板命令。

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

### 2.6 同步是否真的建立（推荐自检）

`RADAR active=1`、`pps_count/rmc_count` 增长只能证明**板子在发**，不能证明雷达收到了。
以雷达内部状态为准；先停掉 `livox_ros_driver2`（会占用同一组 UDP 端口），然后：

```bash
cd ~/catkin_ws/fast_livo_ws
./scripts/check_lidar_sync.sh
```

正常输出应包含 `time_sync_type=2`，且 `last_sync_time` 每秒更新、
`local_time_now` 是 epoch 纳秒（约 `1.79e18`）。异常时：

- `time_sync_type=0` / `last_sync_time=0`：雷达没收到 PPS/RMC。
  优先检查 `LIDAR TX → M12 pin10 (GPS IN)`，以及 `PPS → pin8`、`GND → pin2/3`。
- `time_offset` 应在几微秒以内（实测 0.6~2.4µs）；持续增大说明 PPS/RMC 质量或接线有问题。

也可以间接看 `/livox/lidar` 帧头：硬件同步时帧时间戳落在 100ms 网格
（`.000/.100/...`）；未同步时驱动回退到主机收包时刻，相位不锁定。

---

## 3. MID-360 / MID-360S 驱动（livox_ros_driver2）

### 3.1 复用 livox_ws 的驱动

本工作区**不再重复编译** driver2，直接使用：

```
~/catkin_ws/livox_ws/src/livox_ros_driver2
~/catkin_ws/livox_ws/devel/lib/livox_ros_driver2/livox_ros_driver2_node
```

`run_livo.sh` / `scripts/launch.sh` / `scripts/build.sh` 会按
`LIVOX_WS` → `~/catkin_ws/livox_ws` → `~/catkin_ws/fastlio_ws` 的顺序自动 source。
手动启动时必须先 source 它，否则 `$(find livox_ros_driver2)` 找不到。

雷达型号由 `sensors.lidar` 选择（当前 lattepanda_a 为 `mid360s`）：

| `sensors.lidar` | 驱动 launch | 网络配置 |
|---|---|---|
| `mid360` | `msg_MID360.launch` | `MID360_config.json` |
| `mid360s` | `msg_MID360s.launch` | `MID360s_config.json`（`Mid360s` + `host_net_info` 列表） |

`launch.sh` / `run_livo.sh` 会自动把 `sensor_lidar` 传给 `bringup.launch`；
`gen_livox_config.py` / `preflight.sh` 也按同一型号选择配置文件。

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
- 同步后帧时间戳落在雷达时间轴的 100ms 网格上（实测 `.000/.100/...`）；
  未同步时用主机收包时刻，帧与帧之间的相位不锁定。

验证方法：运行 `./scripts/check_lidar_sync.sh`；MID-360 读内部 `time_sync_type`，
MID-360S 自动改用点云包 `time_type`（0 = 无同步，2 = GPS/PPS）。

### 3.3 驱动外参

`config/MID360_config.json`（MID-360S 为 `MID360s_config.json`）里的
`extrinsic_parameter` 全是 0，且驱动代码里：

```cpp
packet.extrinsic_enable = false;
```

所以**驱动不会对点云做任何旋转/平移补偿**。雷达的 30° 安装倾角是物理角，
在 FAST-LIVO2 里由世界系/重力对齐处理（见 §6.4），不要在驱动里加补偿，
否则会与相机外参不一致。

### 3.4 网络

- 以 `config/robots/<robot>.yaml` 的 `network` 段为准；当前 `lattepanda_a` 为
  雷达 `192.168.1.103`、主机网口 `192.168.1.50`（`enp2s0`）。
  `MID360_config.json` 的 `host_net_info` 必须与主机 IP 一致。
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
roslaunch fast_livo d455_rgb.launch
```

两套 FAST-LIVO2 启动入口共用这个 RGB-only launch。默认 1280×800@30，关闭
`rgb_camera/enable_auto_exposure` 并在相机启动前设置 `rgb_camera/exposure=20`
（每单位 100 µs，因此是 2 ms / 1/500 s）。

### 4.3 时间戳与 global time

- 相机时间戳必须**近似落在本机时间轴**上，才能用 `img_time_offset = Δ` 换算到板子时间。
  注意：关掉 global time 后，戳属于 librealsense 的 **HARDWARE_CLOCK** 域（驱动只做近似映射），
  残余偏差/漂移要用 `rosrun fastlivo_bringup img_time_check.py --expect-offset <Δ>` 实测。
- D455 的 `global_time_enabled` 在 Jetson/RSUSB 上**不可靠**（曾出现时间戳比主机快数秒）。
  `d455_rgb.launch` 会在相机节点启动前设置 `rgb_camera/global_time_enabled=false`，
  不再使用启动后的 dynparam（避免时序竞争）。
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

默认内参来源于 go2-edu-1 的 D455（SN `263022302906`）在 1280×800 模式下的
`/camera/color/camera_info`，存于 `config/sensors/d455_rgb_1280x800.yaml`，
包含 K 和五项畸变系数。其他 D455 请核对其本机的 `camera_info`。
回放旧 640×480 图像应使用 `d455_rgb_640x480.yaml` 的对应内参。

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
（`src/FAST-LIVO2/config/mid360.yaml`（legacy）和
`config/robots/lattepanda_a.yaml` 里的 Rcl 都已用精确值 `0.8660254037844386`。）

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

### 6.1 `config/sensors/mid360.yaml` / `mid360s.yaml`

> 当前配置分层：算法参数在 `config/common/livo_base.yaml`，传感器固有参数在
> `config/sensors/*.yaml`，本机差异（网络/外参/话题）在 `config/robots/<robot>.yaml`。
> 下表是 MID-360 / MID-360S 相关字段的最终生效值；当前 `lattepanda_a` 使用 `mid360s`。

| 字段 | 值 | 说明 |
|---|---|---|
| `common/img_topic` | `/camera/color/image_raw` | D455 彩色 |
| `common/lid_topic` | `/livox/lidar` | CustomMsg |
| `common/imu_topic` | `/livox/imu`（雷达内置）/ `/imu/data`（Xsens） | 200Hz；lattepanda_a 当前用 Xsens，见 §6.5 |
| `preprocess/lidar_type` | 1 | Livox |
| `preprocess/scan_line` | 4 | `line < N_SCANS` 的过滤上界；MID-360 / MID-360S 的 line 为 0~3，填 4 或 6 都能全过，填 <4 会丢线（与精度无关） |
| `preprocess/blind` | 0.5 | MID-360 / MID-360S 近距盲区约 0.1m；0.5 会丢掉 0.5m 内所有点，室内近距建图建议 0.2~0.3 |
| `preprocess/point_filter_num` | 2 | 20 万点/s，抽稀降低负载 |
| `time_offset/img_time_offset` | ≈Δ - `lidar_frame_delay`（脚本自动算） | 见 §2.4 |
| `time_offset/lidar_frame_delay` | MID-360 0，MID-360S 0.18s | `/livox/lidar` 帧头相对相机的固定延迟 |
| `uav/gravity_align_en` | **true** | 世界系重力对齐，见 §6.4 |

### 6.2 外参方向（务必确认）

- `extrin_calib/extrinsic_T/R`：**LiDAR → IMU(body)**，与 FAST-LIO 约定一致。
  下面只是 MID-360 / MID-360S 内置 IMU 的出厂值；`lattepanda_a` 当前改用
  Xsens MTi-630，机器人 yaml 会覆盖为 §6.5 的值。回退到内置 IMU 时删除覆盖即可。
  MID-360 / MID-360S 手册同值：
  ```yaml
  extrinsic_T: [-0.011, -0.02329, 0.04412]
  extrinsic_R: [1,0,0, 0,1,0, 0,0,1]
  ```
- `extrin_calib/Rcl`、`Pcl`：**LiDAR → Camera**，即 `p_cam = Rcl * p_lidar + Pcl`。
  当前 `lattepanda_a` 为 2026-12-06 新装配（MID-360S 反装，雷达 FLU +x 背向 D455）：
  位置由 CAD 底板中心距（X=-52.476mm，Y≈0，Z=+28.709mm，距离 59.816mm）得到，
  映射为 `Pcl = [0, -28.709, -52.476] mm`；旋转为雷达反装 180°、+x 上仰 30°：
  ```yaml
  Rcl: [0.000000, 1.000000, 0.000000,
        -0.500000, 0.000000, -0.8660254037844386,
        -0.8660254037844386, 0.000000, 0.500000]
  Pcl: [0.000000, -0.028709, -0.052476]
  ```
  即 FLU 三轴在相机系中分别为：+x=(0,-0.5,-0.866)、+y=(1,0,0)、
  +z=(0,-0.866,+0.5)。静止 `/livox/imu` 实测世界“上”在雷达系约
  (+0.50,-0.02,+0.86)，与 30° 上仰一致。
  2026-12-06 复核记录：旧矩阵是当前矩阵绕雷达 +z 旋转 180° 的结果，
  会把 `/cloud_registered` 的当前扫描点投到相机背面，表现为“红色点云与 D455 朝向相反”。
  用 D455 深度图绕 +z 扫描验证，0°（当前矩阵）深度残差 0.29m、内点 33%；
  180°（旧矩阵）残差 1.00m、内点 11%。
- 如果标定工具给的是反方向（`p_lidar = R * p_cam + t`），需要转置/求逆后再填。
- 不要在驱动里给雷达点云加旋转补偿，否则会与这里的相机外参不一致。

#### 6.2.1 外参计算方法（CAD + IMU + 深度投影）

约定：

- LiDAR FLU：`+x` 前、`+y` 左、`+z` 上。
- 相机光学系：`+x` 右、`+y` 下、`+z` 前。
- `p_cam = Rcl * p_lidar + Pcl`。`Rcl` 的第 1/2/3 列分别是雷达
  `+x/+y/+z` 在相机系中的方向；`Pcl` 是雷达原点在相机系中的位置。

1. **平移 `Pcl`：用 CAD 底板中心距**
   - D455 底板中心 -> LiDAR 底板中心：`ΔX=-52.476mm`、`ΔY≈0`、
     `ΔZ=+28.709mm`，中心距 `59.816mm`。
   - CAD 的 `+X` 对应相机 `+z`（前），`+Z` 对应相机 `-y`（上），所以
     `Pcl = [0, -0.028709, -0.052476] m`。
   - 符号检查：雷达在相机后上方 -> `z` 为负；相机 `y` 向下 -> `y` 为负。
   - 注意 `50.816mm` 是 CAD 里另一个尺寸，不是两底板中心距；中心距按
     `sqrt(52.476² + 28.709²) = 59.816mm`。

2. **旋转 `Rcl`：把雷达三轴投影到相机系**
   - 雷达反装：FLU `+x` 背向 D455，且相对水平上仰 30°。
   - 相机系中“向后”是 `-z`，“向上”是 `-y`，因此
     `x_l = cos30·(0,0,-1) + sin30·(0,-1,0) = (0,-0.5,-0.8660254)`。
   - 反装 180° 后，雷达 `+y`（自身左）在相机系指向 `+x`：
     `y_l = (1,0,0)`。
   - 右手系：`z_l = x_l × y_l = (0,-0.8660254,0.5)`。
   - 按列拼成：
     ```yaml
     Rcl: [0.000000, 1.000000, 0.000000,
           -0.500000, 0.000000, -0.8660254037844386,
           -0.8660254037844386, 0.000000, 0.500000]
     ```
   - 校验：`det(Rcl)=+1`、`Rcl^T Rcl=I`；相机光轴 `(0,0,1)` 在雷达系中为
     `Rcl^T (0,0,1) = (-0.866,0,0.5)`，即“后上”，与反装一致。

3. **用 IMU 校验俯仰/横滚（不能定 yaw）**
   - 静止时 `/livox/imu` 的比力均值约等于世界“上”在雷达系的方向 `u_l`。
   - 当前装配实测 `u_l ≈ (+0.50, -0.02, +0.86)`。
   - 校验：`x_l·u_l = +0.50`（上仰 30°），`z_l·u_l = +0.866`
     （雷达 `+z` 与重力夹角 30°）。若符号相反，说明俯仰装反。
   - 绕重力方向的 yaw 不改变 `u_l`，所以 IMU **无法区分正装/反装 180°**，
     yaw 必须靠相机投影或深度确定。

4. **用深度投影定 yaw 并验收**
   - 采一帧静态 `/livox/lidar` + `/camera/aligned_depth_to_color/image_raw`。
   - 对候选 `Rcl`：`p_cam = Rcl·p_lidar + Pcl`，用相机内参 `K` 投到
     `(u,v)`，比较 `p_cam.z` 与深度图 `D(u,v)`。
   - 评分：`median(|p_cam.z - D|)` 和 `|Δ|<0.20m` 的内点率，只统计深度有效像素。
   - 本次绕雷达 `+z` 扫描：`0°` 为 `0.29m / 33%`，`180°` 为 `1.00m / 11%`，
     因此取 `0°`（当前矩阵）。
   - 没有深度时也可投到 RGB 图看墙面/窗框/家具边缘；但 360° 雷达在错误半空间
     也可能“看起来有投影”，必须结合深度、视差或多帧，不能只看单帧是否有点。

5. **更高精度的标定（可选）**
   - 用标定板 + PnP、OpenCV `calibrateHandEye` 或 Kalibr 采集多姿态优化
     `Rcl/Pcl`；或把 D455 深度点云与雷达点云做 ICP。
   - 本机当前 CAD 平移（mm 级）+ 30° 安装角 + 深度投影复核已足够；
     若后续要毫米级赋色，再做手眼标定。

### 6.3 相机内参

见 `config/sensors/d455_rgb_1280x800.yaml`（§4.5）。如果改用 IR 双目，需要同时换 `img_topic`
和这组内参/外参。

### 6.4 点云/地面约 30° 倾斜问题（已定位）

现象：rviz 里点云/地面看起来倾斜约 30°。

定位过程与结论：

1. **不是驱动补偿**：
   - `MID360_config.json` / `MID360s_config.json` 的 `extrinsic_parameter.pitch` 一直是 0（git 历史可查）；
   - 驱动代码 `packet.extrinsic_enable = false`，JSON 外参根本不会作用到点云。
2. **雷达确实物理倾斜约 30°**：
   2026-12-06 新装配静止时 `/livox/imu` 平均加速度
   `[+0.500, -0.017, +0.859] g`，世界“上”在雷达 +x 方向的分量为正，
   即雷达 +x 相对水平**上仰约 30°**（旧装配为 `[-0.494, 0, +0.865]`，下俯）。
   与雷达 +z 轴夹角约 **29.8°**。
3. **真正原因**：FAST-LIVO2 默认把初始机体（雷达）系当作世界系
   （`IMU_Processing` 里 `rot_end = I`，重力向量表达在机体系），
   地面在世界系里自然呈现约 30° 倾角。
4. **修复**：`uav/gravity_align_en: true`。初始化后 `gravityAlignment()` 会把
   状态/重力旋转到世界 z 与重力对齐，日志出现：
   ```
   Gravity Alignment Starts
   Gravity Alignment Finished
   ```
   点云/地面在 rviz 中恢复水平，VIO/相机外参不受影响（外参是雷达-相机相对量）。
   若想保留“初始机体系为世界系”的行为，把该项设回 `false`。

### 6.5 Xsens MTi-630 作为 IMU（lattepanda_a 当前配置）

> 2026-12-08 实测：实际雷达是 **MID360**（SN `47MDN7N0030560`，`dev_type=9`，
> IP `192.168.1.160`），不是 `mid360s` / `.103`。机器人 yaml 已改为
> `sensors.lidar: mid360`、`lidar_ip: 192.168.1.160`、`lidar_frame_delay: 0.0`。

#### 6.5.1 硬件与接线

- MTi-630-8A1G6 + MX-MTi Carrier，CH340 枚举为 `/dev/ttyUSB0`，921600 8N1。
- **USB 读数 + LINK PPS**：载板 H2/H4 短接 1–2，H1/H3 留空；载板 X2 与
  TimeSyncV2 X10 用六芯线直插。跳帽或线松会停流；USB 重新枚举时驱动
  **不会自动重连**（`dmesg` 里常见 `ch341-uart ... urb stopped: -32`），
  需要重启 `xsens_mti_node`，并检查 Type-C/USB 线。
- MTi 没有 GNSS/UTC，实测设备 UTC 为 **1970-01-01**；因此
  `time_option: 0`（设备 UTC）不可用，必须用 `time_option: 1`
  （SampleTimeFine + 主机初值）。设备本身已经配置为 200 Hz，
  `enable_deviceConfig` 保持 `false`，不要每次启动重配。

#### 6.5.2 驱动与启动

驱动在兄弟工作区：`~/catkin_ws/xsens_ws`（当前是“包内 devel”结构，
`run_livo.sh` / `launch.sh` 会自动查找并 source）。

新增文件：

| 文件 | 作用 |
|---|---|
| `config/drivers/xsens_mti630.yaml` | 驱动参数：`scan_for_devices=false`、`port=/dev/ttyUSB0`、`baudrate=921600`、`time_option=1`、`enable_deviceConfig=false`，只发布 `pub_imu` / `pub_status` |
| `launch/xsens_imu.launch` | 单独启动 `xsens_mti_node`；`bringup.launch` 通过 `start_imu_driver:=true` 包含它 |
| `config/sensors/xsens_aid.yaml` | XsensAid 算法参数（姿态辅助 / ZUPT）：独立加载链，仅 `sensor_imu` 为 `xsens` / `xsens_mti630` 时加载到全局 `/xsens_attitude`、`/zupt`；默认姿态辅助关闭、ZUPT 开启 |

话题：

- `/imu/data`：200 Hz，`sensor_msgs/Imu`，FAST-LIVO2 使用；
- `/status`：200 Hz，`syncin_marker` 每秒出现一次（PPS 秒标记）。

`run_livo.sh` / `launch.sh` / `replay_bag.sh` 会读 `sensors.imu: xsens_mti630`，自动传
`start_imu_driver:=true`（仅实车）和 `sensor_imu:=xsens_mti630` 以加载
`config/sensors/xsens_aid.yaml`；`record_bag.sh` 默认录 `/imu/data` 和 `/status`。

#### 6.5.3 外参（LiDAR → Xsens）

装配尺寸（2026-12-08 确认）：

```text
Xsens FLU 原点 -> D455 底板中心：
  (29.70-6.10, -46.00, 92.00-18.00) mm = (23.6, -46.0, 74.0) mm
D455 底板中心 -> LiDAR 底板中心（现有 CAD）：
  (-52.476, 0, +28.709) mm
=> Xsens -> LiDAR 原点：
  (-28.876, -46.0, +102.709) mm
```

旋转为雷达反装 180°、再上仰 30°：

```text
R = Rz(180°) * Ry(-30°)
  = [-0.8660254037844386, 0, 0.5
     0,                 -1, 0
     0.5,                0, 0.8660254037844386]
```

写在 `config/robots/lattepanda_a.yaml` 的 `extrin_calib`：

```yaml
extrinsic_T: [-0.028876, -0.046000, 0.102709]
extrinsic_R: [-0.8660254037844386, 0.0, 0.5,
              0.0, -1.0, 0.0,
              0.5, 0.0, 0.8660254037844386]
```

它会覆盖 `config/sensors/mid360.yaml` 里的“LiDAR → 雷达内置 IMU”外参；
`Rcl/Pcl`（LiDAR → D455）保持不变。

重力自检（2026-12-08）：

| 姿态 | `R*u_lidar` 与 Xsens 比力夹角 |
|---|---|
| 平放 | 1.68° |
| 左侧抬高约 14° | 1.91° |

左侧抬高时 Xsens 加速度计 y 分量为 **+0.244**（比力向上），对应重力矢量
**-0.244**，方向和大小都与 LiDAR 投影一致。两组姿态做 Procrustes 与 CAD 外参
差 **2.09°**（pitch 1.58°、yaw 1.28°）；yaw 以装配“同向”为准，当前 30°/180°
外参可用。

#### 6.5.4 时间同步（重要）

FAST-LIVO2 对 IMU 时间戳执行：

```text
stamp = msg.header.stamp - imu_time_offset
```

Xsens 驱动输出主机时间，LiDAR 在同步板 LOCAL 时基下是板子硬件时间，所以：

```text
imu_time_offset ≈ -Δ,   Δ = 板子时间 - 本机时间
```

`run_livo.sh` 每次启动测 Δ 并默认填 `-Δ`。但 Xsens 的 USB 传输延迟会让
两路 IMU 的实际时间戳差比 `-Δ` 小约 **10~50 ms**，需要精确时：

```bash
# run_livo 已经启动、两路 IMU 都在跑时，另开终端：
python3 src/time_sync/tools/measure_imu_offset.py 10
# 输出 stamp_livox - stamp_xsens，例如 -0.8662
# => imu_time_offset = +0.8662
IMU_TIME_OFFSET=0.8662 ./src/time_sync/scripts/run_livo.sh
```

PPS 自检：

```bash
rostopic echo /status     # syncin_marker 应约 1 Hz 为 true
```

如果一直是 false，按顺序检查：载板 H2/H4 跳帽、X2–X10 六芯线、MT Manager 的
Trigger Indication（In 1 / Rising Edge）、同步板 `LINKARM 1`（`LINK active=1`）。
时间偏移每次会话重新测，不要跨会话复用。

#### 6.5.5 2026-12-08 集成验证记录

- `preflight.sh`：`OK=15 WARN=0 FAIL=0`；雷达 .160 可达，`MID360_config.json`
  的 host/lidar IP 与 robot yaml 一致，Xsens 串口和驱动均正常。
- `./src/time_sync/scripts/run_livo.sh rviz:=false` 完整启动通过：
  - `/imu/data` 约 200 Hz，`/livox/imu` 约 200 Hz，D455 RGB 约 30 fps；
  - FAST-LIVO2 日志出现 `Gravity Alignment Starts/Finished`，无
    `IMU and LiDAR not synced` 警告；
  - LIO/VIO 正常处理点云和图像。
- 本次会话：`Δ=+0.1637 s`，`run_livo` 填 `imu_time_offset=-0.1637`；
  用 `measure_imu_offset.py` 实测 `stamp_livox - stamp_xsens=+0.1615 s`，
  残差约 **2 ms**。
- `/status` 的 `syncin_marker`：6 s 内 6/6 次，约 1 Hz。
- 注意：`time_sync_board.py start` 内部会先 `stop_all`（`LINKARM 0`），
  手动 `start` 后必须再执行 `raw "LINKARM 1"`；`run_livo.sh` 已经自动
  为 Xsens 补了这一步。手动 `nohup run_livo.sh &` 启动时 SIGINT 可能被
  忽略，停止请用 SIGTERM 或前台 Ctrl+C。

#### 6.5.6 回退到雷达内置 IMU

1. `config/robots/lattepanda_a.yaml`：删除 `sensors.imu`，`common.imu_topic`
   改回 `/livox/imu`；
2. 删除 `extrin_calib/extrinsic_T/R` 覆盖（恢复 `sensors/mid360.yaml` 的出厂值）；
3. `run_livo.sh` 不再传 `start_imu_driver:=true`；`imu_time_offset` 不再需要。

### 6.6 launch

> 当前推荐入口是 `fastlivo_bringup/launch/bringup.launch`（由 `scripts/launch.sh`
> 或 `run_livo.sh` 调用）。下表是 FAST-LIVO2 内旧入口 `mapping_mid360.launch` 的参数，
> 仅用于对照/快速验证。
>
> 注意：`src/FAST-LIVO2/config/mid360.yaml` 仍是旧装配外参，不要用于当前
> `lattepanda_a`；当前外参在 `config/robots/lattepanda_a.yaml`。

`src/FAST-LIVO2/launch/mapping_mid360.launch` 参数：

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
./scripts/set_robot.sh lattepanda_a              # 唯一配置入口
./src/time_sync/scripts/run_livo.sh              # 带 rviz
./src/time_sync/scripts/run_livo.sh rviz:=false  # 无 rviz
./src/time_sync/scripts/run_livo.sh img_en:=0    # 纯 LiDAR
```

脚本流程：
1. 同步板：停输出 → LOCAL → RADAR MID360 → CAM1 30Hz → SAVE
2. 测 Δ（约 5s）
3. `roslaunch fastlivo_bringup bringup.launch`（内部传入指针文件解析出的 robot 与实测 Δ）
4. （`global_time_enabled=false` 已由 launch 在节点启动前设置，不再用 dynparam）
5. Ctrl+C 自动停止板子输出

> 2026-11-29 起改为调用 `fastlivo_bringup`（配置分层版），旧入口
> `fast_livo/launch/mapping_mid360.launch` 仍然可用。见 `src/fastlivo_bringup/README.md`。

### 7.2 手动启动

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/livox_ws/devel/setup.bash --extend
source ~/catkin_ws/fast_livo_ws/devel/setup.bash --extend

# 启动前自检（网口/同步板/相机/固件，5 秒；读取 .fastlivo_robot）
rosrun fastlivo_bringup preflight.sh

python3 src/time_sync/scripts/time_sync_board.py start
DELTA="$(python3 src/time_sync/scripts/time_sync_board.py measure --seconds 5 --json \
         | tail -n1 | python3 -c 'import sys,json; print("%.4f" % json.load(sys.stdin)["delta"])')"
# 直接 roslaunch 仅用于调试，不会读取 .fastlivo_robot；
# sensor_lidar / sensor_cam 必须与 robots/<robot>.yaml 的 sensors 段一致。
# 此示例使用 MID-360S 和默认 D455 RGB 模式；雷达型号按实际机器配置。
roslaunch fastlivo_bringup bringup.launch \
  robot:=lattepanda_a sensor_lidar:=mid360s sensor_cam:=d455_rgb_1280x800 \
  img_time_offset:="$DELTA"
```

### 7.3 rviz

- 从桌面终端启动时需要 `DISPLAY`/`XAUTHORITY`（X11）：
  ```bash
  export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
  ```
- 建议看 `/cloud_registered`、`/aft_mapped_to_init`、`/rgb_img`。

### 7.4 录包

推荐用脚本（自动启动、等待话题、Ctrl+C 正常收尾）：

```bash
./scripts/record_bag.sh                 # 默认带同步板，rviz 固定关闭
./scripts/record_bag.sh --duration 120  # 录 2 分钟
./scripts/record_bag.sh --no-launch     # 系统已在跑，只录包
./scripts/record_bag.sh --raw-only      # 只录原始传感器
```

bag 默认写到 `~/bags/fast_livo/`，旁边生成 `.meta.txt`（含实测 `img_time_offset`、git commit、
`rosbag info`）。默认原始 RGB 图约 92 MB/s，长录注意磁盘；脚本默认 `--min-space 2G`，可用 `--lz4` 压缩。

手动录制等价命令：

```bash
rosbag record /livox/lidar /livox/imu /camera/color/image_raw \
              /camera/color/camera_info /tf /tf_static \
              /aft_mapped_to_init /cloud_registered
```

需要轨迹的话再手动加 `/path`（该消息会随时间线性膨胀）。

---

## 8. 已验证指标

| 项目 | 结果 |
|---|---|
| 雷达时间同步 | `time_type=2`（MID360S 点云）/`time_sync_type=2`（MID360 内部），PPS/RMC 计数持续增长 |
| 雷达帧率 / IMU | 10Hz / 200Hz |
| 纯 LIO | 10Hz，无不同步告警 |
| 完整 LIVO | 相机 29Hz、VIO/里程计约 20Hz |
| 图像切割 | `Throw one image` = 0，`Image need Jumps` = 0 |
| Δ / 帧延迟 | 每次会话实测；本次 lattepanda_a Δ=+0.2577s，MID360S `lidar_frame_delay=0.18s`，`img_time_offset=0.0777s` |
| 外参复核 | IMU 实测雷达 +x 上仰 30.2°；深度投影 0° 残差 0.29m/内点 33%，180° 为 1.00m/11%（方法见 §6.2.1） |
| CPU | 约 1 核（Orin NX 8 核 / LattePanda Sigma） |
| 静止长跑 RSS | 约 300~500MB（视觉地图/缓冲，长跑需观察） |

---

## 9. 故障排查

| 现象 | 原因 | 处理 |
|---|---|---|
| 进程退出码 -6 / `Sophus ensure failed` | 标定矩阵舍入导致正交性检查失败 | 已加 `-DSOPHUS_DISABLE_ENSURES`；或把 0.866025 写成精确值 |
| `RS2_USB_STATUS_ACCESS` / `failed to set power state` | RealSense udev 规则未生效 | 重新插拔 D455，或 `udevadm trigger` |
| 相机无图像 | 触发模式/参数错误 | 不要设 `inter_cam_sync_mode`；确认 `enable_color`、`global_time=false` |
| 图像时间戳跳变数秒 | D455 global time 不可靠 | `bringup.launch` 已在相机节点启动前设 `rgb_camera/global_time_enabled=false`；手动启动也要先设，不要启动后再 dynparam |
| `Throw one image frame` / 卡住 | `img_time_offset` 与当前 Δ 不符 | 重新 `measure`，用新 Δ 启动 |
| 雷达 `time_sync_type=0` / `last_sync_time=0`，但点云和网络正常 | 只接了 PPS，RMC(TX) 未接/接错；驱动回退主机时钟，时间戳看起来仍是 epoch | 把板端 `LIDAR TX` 接到 M12 pin10 (GPS IN)，运行 `./scripts/check_lidar_sync.sh` |
| 雷达时间戳像 epoch 但逐点抖动 | 没有 PPS/RMC，驱动用主机收包时刻 | 启动同步板 `RADAR MID360` 并确认 TX 已接 |
| 点云/地面整体倾斜约 30° | 物理安装倾角 + 世界系=初始机体系 | `uav/gravity_align_en: true` |
| `Event loop is already running` / rviz 打不开 | 无 DISPLAY/XAUTHORITY | 导出 `DISPLAY=:0 XAUTHORITY=...` |
| 点云灰白 / 颜色很淡 | D455 默认 `saturation=64`，室内灰白场景下 RGB 点云饱和度较低；或 RViz 的 `surround` 不是 RGB8 | `bringup.launch` 保持 D455 默认 `rgb_camera/saturation=64`；确认 `surround` 的 Color Transformer 为 `RGB8` |
| rviz 启动即退出，`exit code -6`，日志 `qt.qpa.xcb: could not connect to display` | SSH 会话没有 DISPLAY | 用 `ssh -X`；或直接用 `scripts/launch.sh`（会自动复用本机 `:1`，无显示则自动 `rviz:=false`） |
| `rospack find livox_ros_driver2` 失败 | 没 source livox_ws | `source ~/catkin_ws/livox_ws/devel/setup.bash --extend` |
| `check_lidar_sync.sh` 初始化失败 / 收不到雷达 | `livox_ros_driver2` 还在运行，UDP 端口冲突 | 先停掉驱动再运行 |
| 编译找不到 Sophus | 忘了 `CMAKE_PREFIX_PATH` | `export CMAKE_PREFIX_PATH=$PWD/thirdparty/sophus/install:$CMAKE_PREFIX_PATH` |
| `control_transfer ... Resource temporarily unavailable` | RSUSB 后端常见警告 | 一般可忽略；频繁出现时检查 USB 线/供电 |

---

## 10. 待办与风险

- [ ] 换线/改同步接线后，先跑 `./scripts/check_lidar_sync.sh`，确认 `time_sync_type=2` 再采数据。
- [ ] **实机手持运动测试**：静止场景无法验证 VIO 跟踪质量；需要走动并观察
      点云-图像配准、轨迹连续性、`Throw one image`。
- [ ] 如果彩色点云投影方向不对，按 §6.2.1 复核 `Rcl`：IMU 只能校验俯仰/横滚，
      yaw 要用深度投影或标定板确定；不要只看单帧 RGB 是否“有点落在图上”。
- [ ] 长跑内存：若 RSS 持续线性增长，开启 `local_map/map_sliding_en: true`
      或降低图像频率（15Hz）。
- [ ] 性能：输入 30Hz、VIO ~20Hz；若需要更高 VIO 频率，可降 `scale`/`patch_pyrimid_level`
      或换 IR 双目（全局快门）。
- [ ] 可选固件升级：`20261123_DPLL2`（ST-Link，升级后核对配置）。
- [ ] `net.core.rmem_max` 调大（高负载防丢包）。
