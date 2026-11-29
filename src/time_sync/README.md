# TimeSyncV2 同步板（无 GNSS / LOCAL 时基）

资料：`Time_syncV2_Share.zip`（产品彩页、接线图、网页控制台说明、固件）

## 1. 接线确认

| 板子端口 | 接到 | 说明 |
|---|---|---|
| `LIDAR`：`TX/RX/PPS/GND` | MID360 M12 12P：`TX→pin10(GPS IN)`、`PPS→pin8`、`GND→pin2/3` | 3.3V LVTTL，9600 8N1；**3V3 不要接** |
| `CAMER1`：`GND/TRG` | D455 9-pin 外部同步口：`TRG→pin5(SYNC)`、`GND→pin9` | **1.8V 逻辑** |
| `LEVEL` | 只打开 **1V8** | 千万不要两路同时拨（会关闭输出），也不要拨 3V3 |

## 2. 控制脚本

`python3 scripts/time_sync_board.py <命令>`（仅依赖 Python 标准库，无需 pyserial）

```bash
# 查看状态（只读）
python3 scripts/time_sync_board.py status

# 停止所有输出 -> LOCAL 时基(对齐本机) -> MID360 PPS/RMC -> CAM1 30Hz/100us
python3 scripts/time_sync_board.py start

# 只做时基 + 雷达
python3 scripts/time_sync_board.py start --no-camera

# 测量 板子时间 - 本机时间 的固定偏差（img_time_offset 基准）
python3 scripts/time_sync_board.py measure

# 停止相机/雷达/LINK
python3 scripts/time_sync_board.py stop

# 调试：发送原始命令
python3 scripts/time_sync_board.py raw "CAMERA"
```

### 时间链路

```
同步板 LOCAL（脚本每次启动时对齐本机时间）
  ├─ PPS + RMC(9600 8N1) → MID360 → /livox/lidar（板子时间轴，time_type=2）
  └─ TRG 30Hz/1.8V       → D455 → /camera/color/image_raw（本机时间戳）
```

实测结论（2026-11-28）：D455 的 `inter_cam_sync_mode` 只作用于**深度**传感器，
RGB 彩色流不受外部触发控制（停掉 CAM1 后彩色仍以 30Hz 输出）。因此当前方案是：

- 雷达：由同步板 PPS/RMC 提供硬件时间戳（`time_type=2`），这是主要收益；
- 相机：RGB 自由运行 30Hz，驱动设置 `global_time_enabled=false`，时间戳为本机时间；
- 用 `img_time_offset` 把本机时间换算到板子时间（见下）。

如果以后换成支持外部触发的全局快门相机/IR 双目，再把 CAM1 触发接到相机上。

**关键**：`TIMEMODE LOCAL <unix>` 的秒值在板内 PPS 边沿生效，只能整秒设置，
所以板子时间与本机时间会残留一个 **0~1s 的固定偏差 Δ**。必须每次会话用 `measure`
测一次，并折算进 FAST-LIVO2 的 `time_offset/img_time_offset`：

```
img_time_offset ≈ Δ - (相机触发边沿 → 图像 header.stamp 的延迟)
```

否则 FAST-LIVO2 的 `sync_packages` 会持续丢图或卡死（容忍度约 0.1s）。

## 3. 关键回读字段

| 命令 | 关注字段 |
|---|---|
| `TIME` | `mode=LOCAL`、`time_valid=1`、`time_now` 递增 |
| `RADAR` | `profile=MID360`、`active=1`、`pps_count` / `rmc_count` 递增 |
| `CAMERA` | `ch1=<mHz>,<phase_ns>,<width_ns>`、`enabled` 掩码、`engine=ACTIVE` |
| `IO` | `force1v8=1 force3v3=0` |
| `CONFIG` | `state=SAVED` |

## 4. RealSense 驱动

已通过 apt 安装（arm64，RSUSB/libusb 后端，适配 Jetson 未打补丁内核）：

```bash
sudo apt install ros-noetic-realsense2-camera ros-noetic-librealsense2 \
                 ros-noetic-ddynamic-reconfigure
```

**apt 包不带 udev 规则**，非 root 访问 USB 会失败，需要补：

```bash
sudo curl -L -o /etc/udev/rules.d/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/IntelRealSense/librealsense/master/scripts/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# 然后重新插拔 D455
```

验证（先不带触发，确认相机本身能出图）：

```bash
roslaunch realsense2_camera rs_camera.launch \
  enable_color:=true color_width:=640 color_height:=480 color_fps:=30 \
  enable_depth:=false align_depth:=false enable_sync:=false \
  enable_gyro:=false enable_accel:=false
rostopic hz /camera/color/image_raw
```

再开外部触发（注意：当前 apt 版 `realsense2_camera` 2.3.2 的 launch 没有该参数，
且 D455 的 `inter_cam_sync_mode` 只影响深度；RGB 实测不跟随触发，保持默认即可）：

```bash
roslaunch realsense2_camera rs_camera.launch \
  enable_color:=true color_width:=640 color_height:=480 color_fps:=30 \
  enable_depth:=false align_depth:=false enable_sync:=false
```

> `inter_cam_sync_mode=2` 时相机跟随板子 30Hz 触发；板子不输出触发时相机不出图，属正常。

## 5. 注意事项

- 修改 `TIMEMODE` 前必须停掉所有输出（脚本已处理）。
- 板子本地日历断电不走时，**每次开机重新 `start`**。
- 板载 TCXO 为 ppm 级，长会话建议中途复测一次 Δ。
- 可选：资料包内固件 `20261123_DPLL2` 比板上 `20261020_CFG1` 新，升级需 ST-Link，
  升级后需重新核对配置。
